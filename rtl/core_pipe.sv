// Этап 1: 5-стадийный конвейер RV32IM (IF ID EX MEM WB)
// Пробросы из MEM и WB, стопор load-use, переходы решаются в EX (штраф 2 такта).
// Это эталон: на нём проверяем тесты и обвязку, потом сравниваем с OoO-ядром.
module core_pipe #(parameter RESET_PC = 32'h0) (
  input  logic        clk,
  input  logic        rst,
  output logic [31:0] imem_addr,
  input  logic [31:0] imem_rdata,
  output logic [31:0] dmem_addr,
  output logic [31:0] dmem_wdata,
  output logic [3:0]  dmem_wstrb,
  output logic        dmem_re,
  input  logic [31:0] dmem_rdata,
  output logic        retire,      // инструкция ушла из WB в этом такте
  output logic [31:0] retire_pc
);
  localparam OP_LUI=7'b0110111, OP_AUIPC=7'b0010111, OP_JAL=7'b1101111, OP_JALR=7'b1100111,
             OP_BR=7'b1100011, OP_LD=7'b0000011, OP_ST=7'b0100011, OP_IMM=7'b0010011,
             OP_OP=7'b0110011, OP_FENCE=7'b0001111, OP_SYS=7'b1110011;
  localparam A_ADD=4'd0, A_SUB=4'd1, A_SLL=4'd2, A_SLT=4'd3, A_SLTU=4'd4, A_XOR=4'd5,
             A_SRL=4'd6, A_SRA=4'd7, A_OR=4'd8, A_AND=4'd9;

  logic [31:0] rf [0:31];

  // ---------------- IF ----------------
  logic [31:0] pc;
  assign imem_addr = pc;

  // IF/ID
  logic        fd_v;
  logic [31:0] fd_pc, fd_ir;

  // ---------------- ID ----------------
  logic [6:0] d_op;  logic [2:0] d_f3; logic [6:0] d_f7;
  logic [4:0] d_rs1, d_rs2, d_rd;
  logic [31:0] d_imm;
  logic [3:0] d_alu; logic [1:0] d_asrc; logic d_bimm;
  logic d_we, d_ld, d_st, d_br, d_jal, d_jalr, d_md, d_fencei, d_use1, d_use2;

  always_comb begin
    d_op=fd_ir[6:0]; d_f3=fd_ir[14:12]; d_f7=fd_ir[31:25];
    d_rs1=fd_ir[19:15]; d_rs2=fd_ir[24:20]; d_rd=fd_ir[11:7];
    d_imm=32'd0; d_alu=A_ADD; d_asrc=2'd0; d_bimm=1'b0;
    d_we=0; d_ld=0; d_st=0; d_br=0; d_jal=0; d_jalr=0; d_md=0; d_fencei=0; d_use1=0; d_use2=0;
    case (d_op)
      OP_LUI:   begin d_imm={fd_ir[31:12],12'd0}; d_asrc=2'd2; d_bimm=1; d_we=1; end
      OP_AUIPC: begin d_imm={fd_ir[31:12],12'd0}; d_asrc=2'd1; d_bimm=1; d_we=1; end
      OP_JAL:   begin d_imm={{12{fd_ir[31]}},fd_ir[19:12],fd_ir[20],fd_ir[30:21],1'b0}; d_jal=1; d_we=1; end
      OP_JALR:  begin d_imm={{20{fd_ir[31]}},fd_ir[31:20]}; d_jalr=1; d_we=1; d_use1=1; end
      OP_BR:    begin d_imm={{20{fd_ir[31]}},fd_ir[7],fd_ir[30:25],fd_ir[11:8],1'b0}; d_br=1; d_use1=1; d_use2=1; end
      OP_LD:    begin d_imm={{20{fd_ir[31]}},fd_ir[31:20]}; d_bimm=1; d_ld=1; d_we=1; d_use1=1; end
      OP_ST:    begin d_imm={{20{fd_ir[31]}},fd_ir[31:25],fd_ir[11:7]}; d_bimm=1; d_st=1; d_use1=1; d_use2=1; end
      OP_IMM: begin
        d_imm={{20{fd_ir[31]}},fd_ir[31:20]}; d_bimm=1; d_we=1; d_use1=1;
        case (d_f3)
          3'b000: d_alu=A_ADD;  3'b010: d_alu=A_SLT; 3'b011: d_alu=A_SLTU;
          3'b100: d_alu=A_XOR;  3'b110: d_alu=A_OR;  3'b111: d_alu=A_AND;
          3'b001: d_alu=A_SLL;  3'b101: d_alu=fd_ir[30]?A_SRA:A_SRL;
        endcase
      end
      OP_OP: begin
        d_we=1; d_use1=1; d_use2=1;
        if (d_f7==7'b0000001) d_md=1;
        else case (d_f3)
          3'b000: d_alu=fd_ir[30]?A_SUB:A_ADD; 3'b001: d_alu=A_SLL; 3'b010: d_alu=A_SLT;
          3'b011: d_alu=A_SLTU; 3'b100: d_alu=A_XOR; 3'b101: d_alu=fd_ir[30]?A_SRA:A_SRL;
          3'b110: d_alu=A_OR; 3'b111: d_alu=A_AND;
        endcase
      end
      OP_FENCE: d_fencei=(d_f3==3'b001);
      default: ;
    endcase
    if (d_rd==5'd0) d_we=0;
  end

  // ID/EX
  logic        dx_v;
  logic [31:0] dx_pc, dx_imm, dx_a, dx_b;
  logic [4:0]  dx_rs1, dx_rs2, dx_rd;
  logic [3:0]  dx_alu; logic [1:0] dx_asrc; logic dx_bimm; logic [2:0] dx_f3;
  logic dx_we, dx_ld, dx_st, dx_br, dx_jal, dx_jalr, dx_md, dx_fencei;

  // WB (нужен раньше для обхода регфайла)
  logic        mw_v, mw_we; logic [4:0] mw_rd; logic [31:0] mw_res, mw_pc;

  wire [31:0] rf1 = (d_rs1==0) ? 32'd0 : (mw_v && mw_we && mw_rd==d_rs1) ? mw_res : rf[d_rs1];
  wire [31:0] rf2 = (d_rs2==0) ? 32'd0 : (mw_v && mw_we && mw_rd==d_rs2) ? mw_res : rf[d_rs2];

  // ---------------- EX ----------------
  logic        xm_v, xm_we, xm_ld, xm_st; logic [4:0] xm_rd; logic [2:0] xm_f3;
  logic [31:0] xm_res, xm_sd, xm_pc;

  logic [31:0] fa, fb;
  always_comb begin
    fa = dx_a; fb = dx_b;
    if (dx_rs1!=0) begin
      if (xm_v && xm_we && !xm_ld && xm_rd==dx_rs1) fa = xm_res;
      else if (mw_v && mw_we && mw_rd==dx_rs1)       fa = mw_res;
    end
    if (dx_rs2!=0) begin
      if (xm_v && xm_we && !xm_ld && xm_rd==dx_rs2) fb = xm_res;
      else if (mw_v && mw_we && mw_rd==dx_rs2)       fb = mw_res;
    end
  end

  wire [31:0] opa = dx_asrc==2'd1 ? dx_pc : dx_asrc==2'd2 ? 32'd0 : fa;
  wire [31:0] opb = dx_bimm ? dx_imm : fb;
  logic [31:0] alu;
  always_comb case (dx_alu)
    A_ADD:  alu = opa + opb;
    A_SUB:  alu = opa - opb;
    A_SLL:  alu = opa << opb[4:0];
    A_SLT:  alu = {31'd0, $signed(opa) < $signed(opb)};
    A_SLTU: alu = {31'd0, opa < opb};
    A_XOR:  alu = opa ^ opb;
    A_SRL:  alu = opa >> opb[4:0];
    A_SRA:  alu = $unsigned($signed(opa) >>> opb[4:0]);
    A_OR:   alu = opa | opb;
    default:alu = opa & opb;
  endcase

  // M-расширение (пока комбинационное; в OoO-ядре будет многотактным блоком)
  wire signed [63:0] mss = $signed({{32{fa[31]}},fa}) * $signed({{32{fb[31]}},fb});
  wire        [63:0] muu = {32'd0,fa} * {32'd0,fb};
  wire signed [63:0] msu = $signed({{32{fa[31]}},fa}) * $signed({32'd0,fb});
  logic [31:0] mdr;
  always_comb begin
    case (dx_f3)
      3'd0: mdr = mss[31:0];
      3'd1: mdr = mss[63:32];
      3'd2: mdr = msu[63:32];
      3'd3: mdr = muu[63:32];
      3'd4: mdr = (fb==0) ? 32'hffffffff : (fa==32'h80000000 && fb==32'hffffffff) ? fa : $unsigned($signed(fa) / $signed(fb));
      3'd5: mdr = (fb==0) ? 32'hffffffff : fa / fb;
      3'd6: mdr = (fb==0) ? fa : (fa==32'h80000000 && fb==32'hffffffff) ? 32'd0 : $unsigned($signed(fa) % $signed(fb));
      default: mdr = (fb==0) ? fa : fa % fb;
    endcase
  end

  logic take;
  always_comb case (dx_f3)
    3'b000: take = fa == fb;
    3'b001: take = fa != fb;
    3'b100: take = $signed(fa) <  $signed(fb);
    3'b101: take = $signed(fa) >= $signed(fb);
    3'b110: take = fa <  fb;
    3'b111: take = fa >= fb;
    default: take = 1'b0;
  endcase

  wire        redirect = dx_v && ((dx_br && take) || dx_jal || dx_jalr || dx_fencei);
  wire [31:0] target   = dx_jalr ? ((fa + dx_imm) & ~32'd1) : dx_fencei ? dx_pc + 32'd4 : dx_pc + dx_imm;
  wire [31:0] xres     = (dx_jal || dx_jalr) ? dx_pc + 32'd4 : dx_md ? mdr : alu;

  wire load_use = dx_v && dx_ld && dx_rd!=0 && fd_v &&
                  ((d_use1 && dx_rd==d_rs1) || (d_use2 && dx_rd==d_rs2));

  // ---------------- MEM ----------------
  wire [1:0] bo = xm_res[1:0];
  assign dmem_addr  = {xm_res[31:2], 2'b00};
  assign dmem_re    = xm_v && xm_ld;
  assign dmem_wdata = xm_f3[1:0]==2'd0 ? {4{xm_sd[7:0]}} : xm_f3[1:0]==2'd1 ? {2{xm_sd[15:0]}} : xm_sd;
  assign dmem_wstrb = !(xm_v && xm_st) ? 4'b0 :
                      xm_f3[1:0]==2'd0 ? (4'b0001 << bo) :
                      xm_f3[1:0]==2'd1 ? (bo[1] ? 4'b1100 : 4'b0011) : 4'b1111;
  wire [31:0] sh = dmem_rdata >> {bo, 3'b000};
  logic [31:0] ldv;
  always_comb case (xm_f3)
    3'b000: ldv = {{24{sh[7]}},  sh[7:0]};
    3'b001: ldv = {{16{sh[15]}}, sh[15:0]};
    3'b100: ldv = {24'd0, sh[7:0]};
    3'b101: ldv = {16'd0, sh[15:0]};
    default: ldv = dmem_rdata;
  endcase

  assign retire = mw_v;
  assign retire_pc = mw_pc;

  integer i;
  always_ff @(posedge clk) begin
    if (rst) begin
      pc <= RESET_PC; fd_v <= 0; dx_v <= 0; xm_v <= 0; mw_v <= 0;
      for (i=0;i<32;i=i+1) rf[i] <= 32'd0;
    end else begin
      // WB
      if (mw_v && mw_we) rf[mw_rd] <= mw_res;
      // MEM -> WB
      mw_v <= xm_v; mw_we <= xm_we; mw_rd <= xm_rd; mw_pc <= xm_pc;
      mw_res <= xm_ld ? ldv : xm_res;
      // EX -> MEM
      xm_v <= dx_v; xm_we <= dx_we; xm_ld <= dx_ld; xm_st <= dx_st; xm_rd <= dx_rd;
      xm_f3 <= dx_f3; xm_res <= xres; xm_sd <= fb; xm_pc <= dx_pc;
      // фронт
      if (redirect) begin
        pc <= target; fd_v <= 0; dx_v <= 0;
      end else if (load_use) begin
        dx_v <= 0;
      end else begin
        pc <= pc + 32'd4;
        fd_v <= 1'b1; fd_pc <= pc; fd_ir <= imem_rdata;
        dx_v <= fd_v; dx_pc <= fd_pc; dx_imm <= d_imm; dx_a <= rf1; dx_b <= rf2;
        dx_rs1 <= d_use1 ? d_rs1 : 5'd0; dx_rs2 <= d_use2 ? d_rs2 : 5'd0; dx_rd <= d_rd;
        dx_alu <= d_alu; dx_asrc <= d_asrc; dx_bimm <= d_bimm; dx_f3 <= d_f3;
        dx_we <= d_we; dx_ld <= d_ld; dx_st <= d_st; dx_br <= d_br; dx_jal <= d_jal;
        dx_jalr <= d_jalr; dx_md <= d_md; dx_fencei <= d_fencei;
      end
    end
  end
endmodule
