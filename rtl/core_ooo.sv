// Этап 3: суперскалярное ядро RV32IM с внеочерёдным исполнением (out-of-order).
// Схема как у Core 2 / P6 по сути:
//   Fetch (2 инстр/такт, BTB + бимодальный предсказатель)
//   -> очередь выборки -> Decode/Rename (2/такт, RAT + физ. регфайл 64, free list битовой маской)
//   -> ROB (32) + общая станция резервирования IQ (16) + очередь памяти LSQ (16)
//   -> выдача вне очереди: 2 ALU/переходы, 1 MUL/DIV (mul 3 такта конвейерно, div 20 тактов), 1 AGU
//   -> загрузки исполняются спекулятивно, с побайтовой пересылкой из старших сохранений
//   -> отставка в порядке программы до 2/такт, сохранения пишут в память только при отставке
// Восстановление после ошибки предсказания — при отставке ветвления (откат RAT к архитектурному).
module core_ooo #(parameter RESET_PC = 32'h0, parameter HARTID = 0) (
  input  logic        clk,
  input  logic        rst,
  output logic [31:0] imem_addr,
  input  logic [63:0] imem_rdata,     // {mem[pc+4], mem[pc]}
  output logic [31:0] dmem_raddr,
  input  logic [31:0] dmem_rdata,
  output logic [31:0] dmem_waddr,
  output logic [31:0] dmem_wdata,
  output logic [3:0]  dmem_wstrb,
  output logic [2:0]  retire_cnt,
  // многоядерность
  input  logic        snoop_we,       // другое ядро пишет в память в этом такте
  input  logic [31:0] snoop_addr,
  input  logic        amo_block,      // арбитр: атомарную операцию в этом такте делать нельзя
  output logic        amo_go,         // ядро выполняет атомарную RMW в этом такте
  // общий L2: 0 — промах D$ на загрузке, 1 — промах I$, 2 — сохранение/атомарная
  output logic [3*32-1:0] l2_qa,
  output logic [2:0]  l2_qv,
  input  logic [2:0]  l2_hit,
  output logic [31:0] stat_dmiss, stat_imiss
);
  localparam NP=128, PW=7, NR=64, RW=6, NQ=32, NL=32, LW=5, NF=8, FW=3;
  localparam GH=12;   // длина глобальной истории gshare
  localparam NCK=8;   // контрольные точки переименования для раннего восстановления
  localparam MUL_LAT=3, DIV_LAT=20;
  // задержки «загрузка → зависимая команда», как у Core 2: L1 3 такта, L2 ~15, память ~180 (DDR2 на 3 ГГц)
  localparam L1_LAT=3, L2_LAT=15, MEM_LAT=180;
  localparam OP_LUI=7'b0110111, OP_AUIPC=7'b0010111, OP_JAL=7'b1101111, OP_JALR=7'b1100111,
             OP_BR=7'b1100011, OP_LD=7'b0000011, OP_ST=7'b0100011, OP_IMM=7'b0010011,
             OP_OP=7'b0110011, OP_FENCE=7'b0001111, OP_SYS=7'b1110011, OP_AMO=7'b0101111;
  localparam A_ADD=4'd0, A_SUB=4'd1, A_SLL=4'd2, A_SLT=4'd3, A_SLTU=4'd4, A_XOR=4'd5,
             A_SRL=4'd6, A_SRA=4'd7, A_OR=4'd8, A_AND=4'd9;
  localparam C_ALU=2'd0, C_MD=2'd1, C_MEM=2'd2;

  typedef struct packed {
    logic [31:0] imm;
    logic [3:0]  alu; logic [1:0] asrc; logic bimm; logic [2:0] f3;
    logic [4:0]  rs1, rs2, rd;
    logic use1, use2, we, ld, st, br, jal, jalr, md, fencei, noiq, amo;
    logic [4:0] aop;
  } dec_t;

  function automatic dec_t decode(input logic [31:0] ir);
    dec_t d;
    d = '0;
    d.f3 = ir[14:12]; d.rs1 = ir[19:15]; d.rs2 = ir[24:20]; d.rd = ir[11:7];
    case (ir[6:0])
      OP_LUI:   begin d.imm={ir[31:12],12'd0}; d.asrc=2'd2; d.bimm=1; d.we=1; end
      OP_AUIPC: begin d.imm={ir[31:12],12'd0}; d.asrc=2'd1; d.bimm=1; d.we=1; end
      OP_JAL:   begin d.imm={{12{ir[31]}},ir[19:12],ir[20],ir[30:21],1'b0}; d.jal=1; d.we=1; end
      OP_JALR:  begin d.imm={{20{ir[31]}},ir[31:20]}; d.jalr=1; d.we=1; d.use1=1; end
      OP_BR:    begin d.imm={{20{ir[31]}},ir[7],ir[30:25],ir[11:8],1'b0}; d.br=1; d.use1=1; d.use2=1; end
      OP_LD:    begin d.imm={{20{ir[31]}},ir[31:20]}; d.ld=1; d.we=1; d.use1=1; end
      OP_ST:    begin d.imm={{20{ir[31]}},ir[31:25],ir[11:7]}; d.st=1; d.use1=1; d.use2=1; end
      OP_IMM: begin
        d.imm={{20{ir[31]}},ir[31:20]}; d.bimm=1; d.we=1; d.use1=1;
        case (ir[14:12])
          3'b000: d.alu=A_ADD; 3'b010: d.alu=A_SLT; 3'b011: d.alu=A_SLTU; 3'b100: d.alu=A_XOR;
          3'b110: d.alu=A_OR;  3'b111: d.alu=A_AND; 3'b001: d.alu=A_SLL;
          default: d.alu = ir[30] ? A_SRA : A_SRL;
        endcase
      end
      OP_OP: begin
        d.we=1; d.use1=1; d.use2=1;
        if (ir[31:25]==7'b0000001) d.md=1;
        else case (ir[14:12])
          3'b000: d.alu = ir[30] ? A_SUB : A_ADD; 3'b001: d.alu=A_SLL; 3'b010: d.alu=A_SLT;
          3'b011: d.alu=A_SLTU; 3'b100: d.alu=A_XOR; 3'b101: d.alu = ir[30] ? A_SRA : A_SRL;
          3'b110: d.alu=A_OR; default: d.alu=A_AND;
        endcase
      end
      // fence и fence.i сериализуют: при отставке конвейер сбрасывается, младшие загрузки перечитываются
      OP_FENCE: begin d.fencei = 1; d.noiq=1; end
      // csrr rd, mhartid — номер ядра
      OP_SYS: if (ir[14:12]==3'b010 && ir[19:15]==5'd0 && ir[31:20]==12'hF14) begin
                d.imm = HARTID; d.asrc=2'd2; d.bimm=1; d.we=1;
              end else d.noiq=1;
      // RV32A: LR/SC/AMO — исполняются у головы ROB, неспекулятивно и атомарно
      OP_AMO: begin d.amo=1; d.aop=ir[31:27]; d.f3=3'b010; d.we=1; d.use1=1; d.use2=(ir[31:27]!=5'b00010); end
      default:  d.noiq=1;          // ecall/неизвестное — как nop
    endcase
    if (d.rd==5'd0) d.we=0;
    if (!d.use1) d.rs1=0;
    if (!d.use2) d.rs2=0;
    return d;
  endfunction

  function automatic logic [31:0] alu_f(input logic [3:0] op, input logic [31:0] a, input logic [31:0] b);
    case (op)
      A_ADD:  return a + b;
      A_SUB:  return a - b;
      A_SLL:  return a << b[4:0];
      A_SLT:  return {31'd0, $signed(a) < $signed(b)};
      A_SLTU: return {31'd0, a < b};
      A_XOR:  return a ^ b;
      A_SRL:  return a >> b[4:0];
      A_SRA:  return $unsigned($signed(a) >>> b[4:0]);
      A_OR:   return a | b;
      default:return a & b;
    endcase
  endfunction

  function automatic logic [31:0] md_f(input logic [2:0] f3, input logic [31:0] a, input logic [31:0] b);
    logic signed [63:0] ss, su; logic [63:0] uu;
    ss = $signed({{32{a[31]}},a}) * $signed({{32{b[31]}},b});
    su = $signed({{32{a[31]}},a}) * $signed({32'd0,b});
    uu = {32'd0,a} * {32'd0,b};
    case (f3)
      3'd0: return ss[31:0];
      3'd1: return ss[63:32];
      3'd2: return su[63:32];
      3'd3: return uu[63:32];
      3'd4: return (b==0) ? 32'hffffffff : (a==32'h80000000 && b==32'hffffffff) ? a : $unsigned($signed(a) / $signed(b));
      3'd5: return (b==0) ? 32'hffffffff : a / b;
      3'd6: return (b==0) ? a : (a==32'h80000000 && b==32'hffffffff) ? 32'd0 : $unsigned($signed(a) % $signed(b));
      default: return (b==0) ? a : a % b;
    endcase
  endfunction

  function automatic logic br_f(input logic [2:0] f3, input logic [31:0] a, input logic [31:0] b);
    case (f3)
      3'b000: return a == b;
      3'b001: return a != b;
      3'b100: return $signed(a) <  $signed(b);
      3'b101: return $signed(a) >= $signed(b);
      3'b110: return a <  b;
      3'b111: return a >= b;
      default: return 1'b0;
    endcase
  endfunction

  // ======================= состояние =======================
  logic [31:0] pcf;
  // предсказатель
  // BTB 512 записей; виды: 0 условный, 1 прыжок, 2 косвенный, 3 возврат (RAS), 4 вызов (кладёт в RAS)
  logic        btb_v   [0:511];
  logic [20:0] btb_tag [0:511];
  logic [31:0] btb_tgt [0:511];
  logic [2:0]  btb_k   [0:511];
  // gshare: 4096 двухбитных счётчиков, индекс = pc ^ глобальная история
  logic [1:0]  pht     [0:4095];
  logic [GH-1:0] ghr;
  // стек адресов возврата: спекулятивный и архитектурный (для восстановления)
  logic [31:0] ras [0:7], aras [0:7]; logic [2:0] ras_tp, aras_tp;
  // очередь выборки
  logic [31:0] fq_pc [0:NF-1], fq_ir [0:NF-1], fq_pn [0:NF-1];
  logic [GH-1:0] fq_gh [0:NF-1];
  logic [2:0]    fq_rtp [0:NF-1];
  logic [FW-1:0] fq_h, fq_t; logic [FW:0] fq_n;
  // переименование
  logic [PW-1:0] rat [0:31], arat [0:31];
  logic [NP-1:0] freev, rdy;
  logic [31:0]   prf [0:NP-1];
  // ROB
  logic          rb_done [0:NR-1], rb_we [0:NR-1], rb_mem [0:NR-1], rb_st [0:NR-1];
  logic          rb_amo [0:NR-1], rb_call [0:NR-1], rb_ret [0:NR-1];
  logic [GH-1:0] rb_gh [0:NR-1];
  logic [2:0]    rb_rtp [0:NR-1];
  // контрольные точки: снимок RAT после ветвления
  logic          ck_v [0:NCK-1];
  logic [RW-1:0] ck_rob [0:NCK-1];
  logic [PW-1:0] ck_rat [0:NCK*32-1];
  logic          rb_br [0:NR-1], rb_jal [0:NR-1], rb_jalr [0:NR-1], rb_tk [0:NR-1], rb_misp [0:NR-1], rb_fi [0:NR-1];
  logic [31:0]   rb_pc [0:NR-1], rb_npc [0:NR-1];
  logic [4:0]    rb_rd [0:NR-1];
  logic [PW-1:0] rb_pd [0:NR-1], rb_stale [0:NR-1];
  logic [RW-1:0] rob_h, rob_t; logic [RW:0] rob_n;
  // станция резервирования
  logic          iq_v [0:NQ-1], iq_bimm [0:NQ-1], iq_br [0:NQ-1], iq_jal [0:NQ-1], iq_jalr [0:NQ-1], iq_st [0:NQ-1];
  logic          iq_r1 [0:NQ-1], iq_r2 [0:NQ-1], iq_we [0:NQ-1];
  logic [1:0]    iq_cls [0:NQ-1], iq_asrc [0:NQ-1];
  logic [3:0]    iq_alu [0:NQ-1];
  logic [2:0]    iq_f3 [0:NQ-1];
  logic [31:0]   iq_imm [0:NQ-1], iq_pc [0:NQ-1], iq_pn [0:NQ-1];
  logic [PW-1:0] iq_p1 [0:NQ-1], iq_p2 [0:NQ-1], iq_pd [0:NQ-1];
  logic [RW-1:0] iq_rob [0:NQ-1];
  logic [2:0]    iq_ck [0:NQ-1];
  logic [LW-1:0] iq_lq [0:NQ-1];
  // очередь памяти (в порядке программы)
  logic          lq_st [0:NL-1], lq_av [0:NL-1], lq_done [0:NL-1], lq_we [0:NL-1], lq_amo [0:NL-1];
  logic [4:0]    lq_aop [0:NL-1];
  logic [31:0]   lq_addr [0:NL-1], lq_data [0:NL-1];
  logic [2:0]    lq_f3 [0:NL-1];
  logic [PW-1:0] lq_pd [0:NL-1];
  logic [RW-1:0] lq_rob [0:NL-1];
  logic          lq_iss [0:NL-1];
  logic [31:0]   lq_rdy [0:NL-1];
  logic [LW-1:0] lq_h, lq_t; logic [LW:0] lq_n;
  logic [31:0]   now;
  // MUL/DIV
  logic          m_v [0:MUL_LAT-1], m_we [0:MUL_LAT-1];
  logic [PW-1:0] m_pd [0:MUL_LAT-1]; logic [RW-1:0] m_rob [0:MUL_LAT-1]; logic [31:0] m_res [0:MUL_LAT-1];
  logic          dv_busy, dv_we; logic [5:0] dv_cnt; logic [PW-1:0] dv_pd; logic [RW-1:0] dv_rob; logic [31:0] dv_res;

  // атомарные
  logic        resv_v; logic [31:0] resv_a;
  logic [31:0] amo_new, amo_rd; logic amo_wr;

  // раннее восстановление (объявления)
  logic rec; logic [RW-1:0] rec_rob, rec_age; logic [2:0] rec_ck; logic [31:0] rec_npc; logic rec_tk;
  logic [NP-1:0] rec_free; logic [LW:0] rec_lqn;
  function automatic logic [RW-1:0] age_of(input logic [RW-1:0] r); return r - rob_h; endfunction

  // ======================= FETCH =======================
  assign imem_addr = pcf;
  logic        pt0, pt1; logic [31:0] tg0, tg1, f_pn0, f_pn1, f_next; logic [1:0] f_cnt;
  logic [GH-1:0] fgh0, fgh1, ghr_n; logic [2:0] f_rk; logic [31:0] f_rpc;   // f_rk: вид последнего взятого слота
  function automatic logic btb_hit(input logic [31:0] pc);
    return btb_v[pc[10:2]] && btb_tag[pc[10:2]] == pc[31:11];
  endfunction
  function automatic logic [11:0] gidx(input logic [31:0] pc, input logic [GH-1:0] g);
    return pc[13:2] ^ g;
  endfunction
  always_comb begin
    logic [31:0] p1; logic h0b, h1b, cond0, cond1; logic [2:0] k0, k1;
    p1  = pcf + 32'd4;
    h0b = btb_hit(pcf); k0 = btb_k[pcf[10:2]]; cond0 = h0b && k0 == 3'd0;
    h1b = btb_hit(p1);  k1 = btb_k[p1[10:2]];  cond1 = h1b && k1 == 3'd0;
    fgh0 = ghr;
    pt0 = h0b && (k0 != 3'd0 || pht[gidx(pcf, ghr)][1]);
    tg0 = (k0 == 3'd3) ? ras[ras_tp] : btb_tgt[pcf[10:2]];
    fgh1 = cond0 ? {ghr[GH-2:0], 1'b0} : ghr;
    pt1 = h1b && (k1 != 3'd0 || pht[gidx(p1, fgh1)][1]);
    tg1 = (k1 == 3'd3) ? ras[ras_tp] : btb_tgt[p1[10:2]];
    f_rk = 3'd7; f_rpc = 0;
    if (pt0) begin
      f_cnt=2'd1; f_pn0=tg0; f_pn1=32'd0; f_next=tg0;
      ghr_n = cond0 ? {ghr[GH-2:0], 1'b1} : ghr; f_rk = k0; f_rpc = pcf;
    end else if (pcf[5:2]==4'hF) begin
      f_cnt=2'd1; f_pn0=p1; f_pn1=32'd0; f_next=p1; ghr_n = fgh1;
    end else begin
      f_cnt=2'd2; f_pn0=p1; f_pn1 = pt1 ? tg1 : pcf + 32'd8; f_next=f_pn1;
      ghr_n = cond1 ? {fgh1[GH-2:0], pt1} : fgh1;
      if (pt1) begin f_rk = k1; f_rpc = p1; end
    end
  end
  // I$ 32 КБ, 8 путей, строка 64 Б
  logic ic_h, ic_h1u; logic [31:0] ic_r, ic_r1u;
  wire  ic_ok = ic_h && ic_r <= now;
  wire [31:0] ic_ft = now + (l2_hit[1] ? L2_LAT : MEM_LAT);
  cache_tags #(.SETS(64), .WAYS(8), .LB(6)) icache(.clk(clk), .rst(rst),
    .la0(pcf), .h0(ic_h), .r0(ic_r), .la1(32'd0), .h1(ic_h1u), .r1(ic_r1u),
    .f0v(!ic_h), .f0a(pcf), .f0t(ic_ft), .f1v(1'b0), .f1a(32'd0), .f1t(32'd0),
    .iv(1'b0), .ia(32'd0), .misses(stat_imiss), .accesses_unused());
  wire fetch_ok = (fq_n <= NF-2) && ic_ok;

  // ======================= DECODE / RENAME =======================
  dec_t d0, d1;
  logic [31:0] dpc0, dpc1, dpn0, dpn1, cn0, cn1;
  logic mis0, mis1;
  logic [1:0] nd;
  logic [PW-1:0] fp0, fp1, pd0, pd1, s0p1, s0p2, s1p1, s1p2, st0, st1;
  logic s0r1, s0r2, s1r1, s1r2;
  logic [$clog2(NQ)-1:0] q0, q1, qs0, qs1;
  logic [$clog2(NP):0] nfree; logic [$clog2(NQ):0] iqfree;
  logic dec_redir; logic [31:0] dec_tgt;
  logic [3:0] nck; logic [2:0] ckf0, ckf1, ck0, ck1; logic b0, b1; logic [PW-1:0] ra0 [0:31], ra1 [0:31];

  // будильник (wakeup): кто пишет результат в этом такте
  logic          wv [0:5]; logic [PW-1:0] wp [0:5]; logic [31:0] wd [0:5]; logic [RW-1:0] wr [0:5];
  function automatic logic wk(input logic [PW-1:0] p);
    logic h; h = 0;
    for (int i=0;i<6;i++) if (wv[i] && wp[i]==p) h = 1;
    return h;
  endfunction

  logic flush; logic [31:0] flush_pc;

  always_comb begin
    logic f0, f1;
    d0 = decode(fq_ir[fq_h]);      d1 = decode(fq_ir[fq_h + 3'd1]);
    dpc0 = fq_pc[fq_h];  dpn0 = fq_pn[fq_h];
    dpc1 = fq_pc[fq_h + 3'd1]; dpn1 = fq_pn[fq_h + 3'd1];
    cn0 = d0.jal ? dpc0 + d0.imm : dpc0 + 32'd4;
    cn1 = d1.jal ? dpc1 + d1.imm : dpc1 + 32'd4;
    mis0 = !(d0.br || d0.jalr) && dpn0 != cn0;
    mis1 = !(d1.br || d1.jalr) && dpn1 != cn1;
    // свободные ресурсы
    nfree = 0; for (int i=0;i<NP;i++) nfree = nfree + freev[i];
    iqfree = 0; for (int i=0;i<NQ;i++) iqfree = iqfree + !iq_v[i];
    fp0 = 0; fp1 = 0; f0 = 0; f1 = 0;
    for (int i=0;i<NP;i++) if (freev[i]) begin
      if (!f0) begin fp0 = i[PW-1:0]; f0 = 1; end else if (!f1) begin fp1 = i[PW-1:0]; f1 = 1; end
    end
    q0 = 0; q1 = 0; f0 = 0; f1 = 0;
    for (int i=0;i<NQ;i++) if (!iq_v[i]) begin
      if (!f0) begin q0 = i; f0 = 1; end else if (!f1) begin q1 = i; f1 = 1; end
    end
    if (flush) nd = 0;
    else if (fq_n>=2 && (NR-rob_n)>=2 && iqfree>=2 && (NL-lq_n)>=2 && nfree>=2 && !mis0) nd = 2;
    else if (fq_n>=1 && (NR-rob_n)>=1 && iqfree>=1 && (NL-lq_n)>=1 && nfree>=1) nd = 1;
    else nd = 0;
    dec_redir = 0; dec_tgt = 0;
    if (nd>=1 && mis0) begin dec_redir = 1; dec_tgt = cn0; end
    else if (nd==2 && mis1) begin dec_redir = 1; dec_tgt = cn1; end
    // переименование
    pd0 = d0.we ? fp0 : '0;
    pd1 = d1.we ? (d0.we ? fp1 : fp0) : '0;
    s0p1 = rat[d0.rs1]; s0p2 = rat[d0.rs2];
    s0r1 = rdy[s0p1] | wk(s0p1); s0r2 = rdy[s0p2] | wk(s0p2);
    st0 = rat[d0.rd];
    if (d0.we && d0.rd==d1.rs1 && d1.rs1!=0) begin s1p1 = pd0; s1r1 = 0; end
    else begin s1p1 = rat[d1.rs1]; s1r1 = rdy[s1p1] | wk(s1p1); end
    if (d0.we && d0.rd==d1.rs2 && d1.rs2!=0) begin s1p2 = pd0; s1r2 = 0; end
    else begin s1p2 = rat[d1.rs2]; s1r2 = rdy[s1p2] | wk(s1p2); end
    st1 = (d0.we && d0.rd==d1.rd) ? pd0 : rat[d1.rd];
    qs0 = q0; qs1 = d0.noiq ? q0 : q1;
    // контрольные точки для ветвлений
    nck = 0; ckf0 = 0; ckf1 = 0; f0 = 0; f1 = 0;
    for (int i=0;i<NCK;i++) if (!ck_v[i]) begin
      nck = nck + 1'b1;
      if (!f0) begin ckf0 = i; f0 = 1; end else if (!f1) begin ckf1 = i; f1 = 1; end
    end
    b0 = d0.br | d0.jalr; b1 = d1.br | d1.jalr;
    if (b0 && nck < 1) nd = 0;
    if (nd == 2 && b1 && nck < (b0 ? 2 : 1)) nd = 1;
    if (rec) nd = 0;
    if (nd == 0) dec_redir = 0;
    ck0 = ckf0; ck1 = b0 ? ckf1 : ckf0;
    for (int i=0;i<32;i++) begin ra0[i] = rat[i]; end
    if (d0.we) ra0[d0.rd] = pd0;
    for (int i=0;i<32;i++) begin ra1[i] = ra0[i]; end
    if (d1.we) ra1[d1.rd] = pd1;
  end

  // ======================= ISSUE / EXECUTE =======================
  logic [$clog2(NQ)-1:0] ia0, ia1, im, iw;
  logic va0, va1, vm, vw;
  always_comb begin
    logic [RW-1:0] b0, b1, bm, bw, age;
    va0=0; va1=0; vm=0; vw=0; ia0=0; ia1=0; im=0; iw=0; b0='1; b1='1; bm='1; bw='1;
    for (int i=0;i<NQ;i++) if (iq_v[i] && iq_r1[i] && iq_r2[i]) begin
      age = iq_rob[i] - rob_h;
      case (iq_cls[i])
        C_ALU: if (!va0 || age < b0) begin ia0 = i; b0 = age; va0 = 1; end
        C_MD:  if ((!iq_f3[i][2] || !dv_busy) && (!vm || age < bm)) begin im = i; bm = age; vm = 1; end
        default: if (!vw || age < bw) begin iw = i; bw = age; vw = 1; end
      endcase
    end
    for (int i=0;i<NQ;i++) if (iq_v[i] && iq_r1[i] && iq_r2[i] && iq_cls[i]==C_ALU && !(va0 && i==ia0)) begin
      age = iq_rob[i] - rob_h;
      if (!va1 || age < b1) begin ia1 = i; b1 = age; va1 = 1; end
    end
    if (flush) begin va0=0; va1=0; vm=0; vw=0; end
  end

  // два ALU-порта
  logic [31:0] xr [0:1], xnpc [0:1]; logic xtk [0:1], xmis [0:1];
  always_comb begin
    for (int k=0;k<2;k++) begin
      logic [$clog2(NQ)-1:0] e; logic [31:0] a, b, oa, ob, tgt;
      e  = k ? ia1 : ia0;
      a  = prf[iq_p1[e]]; b = prf[iq_p2[e]];
      oa = iq_asrc[e]==2'd1 ? iq_pc[e] : iq_asrc[e]==2'd2 ? 32'd0 : a;
      ob = iq_bimm[e] ? iq_imm[e] : b;
      xr[k]  = (iq_jal[e] || iq_jalr[e]) ? iq_pc[e] + 32'd4 : alu_f(iq_alu[e], oa, ob);
      xtk[k] = iq_br[e] ? br_f(iq_f3[e], a, b) : (iq_jal[e] || iq_jalr[e]);
      tgt    = iq_jalr[e] ? ((a + iq_imm[e]) & ~32'd1) : iq_pc[e] + iq_imm[e];
      xnpc[k]= xtk[k] ? tgt : iq_pc[e] + 32'd4;
      xmis[k]= xnpc[k] != iq_pn[e];
    end
  end
  // ======================= РАННЕЕ ВОССТАНОВЛЕНИЕ =======================
  // ветвление, ошибившееся в предсказании, сразу откатывает всё младшее себя по контрольной точке
  always_comb begin
    logic c0m, c1m; logic [LW-1:0] p;
    c0m = va0 && (iq_br[ia0] || iq_jalr[ia0]) && xmis[0];
    c1m = va1 && (iq_br[ia1] || iq_jalr[ia1]) && xmis[1];
    rec = 0; rec_rob = 0; rec_ck = 0; rec_npc = 0; rec_tk = 0;
    if (c0m && (!c1m || age_of(iq_rob[ia0]) < age_of(iq_rob[ia1]))) begin
      rec = 1; rec_rob = iq_rob[ia0]; rec_ck = iq_ck[ia0]; rec_npc = xnpc[0]; rec_tk = xtk[0];
    end else if (c1m) begin
      rec = 1; rec_rob = iq_rob[ia1]; rec_ck = iq_ck[ia1]; rec_npc = xnpc[1]; rec_tk = xtk[1];
    end
    if (flush) rec = 0;
    rec_age = age_of(rec_rob);
    // освобождаем физрегистры всех младших команд в ROB
    rec_free = '0;
    for (int i=0;i<NR;i++)
      if (age_of(i[RW-1:0]) > rec_age && age_of(i[RW-1:0]) < rob_n && rb_we[i]) rec_free[rb_pd[i]] = 1'b1;
    // в LSQ остаются только записи старше ветвления (они идут префиксом)
    rec_lqn = 0;
    for (int i=0;i<NL;i++) begin
      p = lq_h + i[LW-1:0];
      if (i < lq_n && age_of(lq_rob[p]) < rec_age) rec_lqn = rec_lqn + 1'b1;
    end
  end

  wire [31:0] md_res  = md_f(iq_f3[im], prf[iq_p1[im]], prf[iq_p2[im]]);
  wire [31:0] agu_adr = prf[iq_p1[iw]] + iq_imm[iw];
  wire [31:0] agu_dat = prf[iq_p2[iw]];

  // ======================= ЗАГРУЗКИ (LSQ) =======================
  // D$ 32 КБ, 8 путей, строка 64 Б. Порт 0 — загрузки, порт 1 — атомарные; заполнение 1 — сохранения/атомарные
  logic dh0, dh1; logic [31:0] dr0, dr1;
  logic li_v; logic [LW-1:0] li_e; logic [31:0] li_rdy;
  logic df1v; logic [31:0] df1a, df1t;
  logic amo_cand;
  cache_tags #(.SETS(64), .WAYS(8), .LB(6)) dcache(.clk(clk), .rst(rst),
    .la0(lq_addr[li_e]), .h0(dh0), .r0(dr0), .la1(lq_addr[lq_h]), .h1(dh1), .r1(dr1),
    .f0v(li_v && !dh0), .f0a(lq_addr[li_e]), .f0t(li_rdy), .f1v(df1v), .f1a(df1a), .f1t(df1t),
    .iv(snoop_we), .ia(snoop_addr), .misses(stat_dmiss), .accesses_unused());

  logic ld_v; logic [LW-1:0] ld_e; logic [31:0] ld_val;
  assign dmem_raddr = amo_go ? {lq_addr[lq_h][31:2], 2'b00} : {lq_addr[ld_e][31:2], 2'b00};
  always_comb begin
    logic stop, found, fi; logic [LW-1:0] p; logic [31:0] w;
    // 1) выдача загрузки в кэш: старшая, у которой известен адрес и все старшие сохранения знают адрес
    li_v = 0; li_e = 0; stop = 0; fi = 0;
    for (int i=0;i<NL;i++) begin
      p = lq_h + i[LW-1:0];
      if (i < lq_n && !stop && !fi) begin
        if (lq_amo[p]) stop = 1;
        else if (lq_st[p]) begin if (!lq_av[p]) stop = 1; end
        else if (lq_av[p] && !lq_done[p] && !lq_iss[p]) begin li_e = p; fi = 1; end
      end
    end
    li_v = fi && !flush;
    li_rdy = dh0 ? ((dr0 > now + (L1_LAT-2)) ? dr0 : now + (L1_LAT-2))
                 : now + ((l2_hit[0] ? L2_LAT : MEM_LAT) - 2);
    // 2) завершение: выданная загрузка, чьи данные доехали
    ld_v = 0; ld_e = 0; found = 0;
    for (int i=0;i<NL;i++) begin
      p = lq_h + i[LW-1:0];
      if (i < lq_n && !found && !lq_st[p] && !lq_amo[p] && lq_iss[p] && !lq_done[p] && lq_rdy[p] <= now) begin ld_e = p; found = 1; end
    end
    ld_v = found && !flush && !amo_go;
    // слияние: память + старшие по программе сохранения в тот же словo (младшие перекрывают)
    w = dmem_rdata;
    for (int i=0;i<NL;i++) begin
      p = lq_h + i[LW-1:0];
      if (i < lq_n && ((p - lq_h) < (ld_e - lq_h)) && lq_st[p] && lq_addr[p][31:2]==lq_addr[ld_e][31:2]) begin
        logic [31:0] sd; logic [3:0] sm; logic [1:0] o;
        o  = lq_addr[p][1:0];
        sd = lq_f3[p][1:0]==2'd0 ? {4{lq_data[p][7:0]}} : lq_f3[p][1:0]==2'd1 ? {2{lq_data[p][15:0]}} : lq_data[p];
        sm = lq_f3[p][1:0]==2'd0 ? (4'b0001 << o) : lq_f3[p][1:0]==2'd1 ? (o[1] ? 4'b1100 : 4'b0011) : 4'b1111;
        for (int b=0;b<4;b++) if (sm[b]) w[b*8 +: 8] = sd[b*8 +: 8];
      end
    end
    begin
      logic [31:0] sh; sh = w >> {lq_addr[ld_e][1:0], 3'b000};
      case (lq_f3[ld_e])
        3'b000: ld_val = {{24{sh[7]}},  sh[7:0]};
        3'b001: ld_val = {{16{sh[15]}}, sh[15:0]};
        3'b100: ld_val = {24'd0, sh[7:0]};
        3'b101: ld_val = {16'd0, sh[15:0]};
        default: ld_val = w;
      endcase
    end
  end

  // ======================= ОТСТАВКА =======================
  logic c0, c1; logic [RW-1:0] h0, h1; logic [LW-1:0] sidx; logic do_st;
  logic [PW-1:0] arat_n [0:31]; logic [NP-1:0] used_n, freed;
  always_comb begin
    h0 = rob_h; h1 = rob_h + 1'b1;
    c0 = rob_n >= 1 && rb_done[h0];
    c1 = c0 && rob_n >= 2 && rb_done[h1] && !rb_misp[h0] && !rb_fi[h0] && !(rb_st[h0] && rb_st[h1]);
    flush = 0; flush_pc = 0;
    if (c0 && (rb_misp[h0] || rb_fi[h0])) begin flush = 1; flush_pc = rb_fi[h0] ? rb_pc[h0] + 32'd4 : rb_npc[h0]; end
    else if (c1 && (rb_misp[h1] || rb_fi[h1])) begin flush = 1; flush_pc = rb_fi[h1] ? rb_pc[h1] + 32'd4 : rb_npc[h1]; end
    do_st = (c0 && rb_st[h0]) || (c1 && rb_st[h1]);
    sidx  = (c0 && rb_st[h0]) ? lq_h : lq_h + (rb_mem[h0] ? 1'b1 : 1'b0);
    for (int i=0;i<32;i++) arat_n[i] = arat[i];
    freed = '0;
    if (c0 && rb_we[h0]) begin arat_n[rb_rd[h0]] = rb_pd[h0]; freed[rb_stale[h0]] = 1'b1; end
    if (c1 && rb_we[h1]) begin arat_n[rb_rd[h1]] = rb_pd[h1]; freed[rb_stale[h1]] = 1'b1; end
    used_n = '0; for (int i=0;i<32;i++) used_n[arat_n[i]] = 1'b1;
    retire_cnt = {1'b0, c0} + {1'b0, c1};
  end
  // архитектурный RAS после отставки этого такта
  logic [31:0] aras_n [0:7]; logic [2:0] aras_tp_n; logic [RW-1:0] fh;
  always_comb begin
    for (int i=0;i<8;i++) aras_n[i] = aras[i];
    aras_tp_n = aras_tp;
    for (int k=0;k<2;k++) begin
      logic [RW-1:0] h; logic cc; h = k ? h1 : h0; cc = k ? c1 : c0;
      if (cc && rb_ret[h]) aras_tp_n = aras_tp_n - 1'b1;
      if (cc && rb_call[h]) begin aras_tp_n = aras_tp_n + 1'b1; aras_n[aras_tp_n] = rb_pc[h] + 32'd4; end
    end
    fh = (c0 && (rb_misp[h0] || rb_fi[h0])) ? h0 : h1;
  end
  always_comb begin
    logic [1:0] o; o = lq_addr[sidx][1:0];
    if (amo_go) begin
      dmem_waddr = {lq_addr[lq_h][31:2], 2'b00}; dmem_wdata = amo_new; dmem_wstrb = amo_wr ? 4'b1111 : 4'b0000;
    end else begin
    dmem_waddr = {lq_addr[sidx][31:2], 2'b00};
    dmem_wdata = lq_f3[sidx][1:0]==2'd0 ? {4{lq_data[sidx][7:0]}} : lq_f3[sidx][1:0]==2'd1 ? {2{lq_data[sidx][15:0]}} : lq_data[sidx];
    dmem_wstrb = !do_st ? 4'b0 : lq_f3[sidx][1:0]==2'd0 ? (4'b0001 << o) : lq_f3[sidx][1:0]==2'd1 ? (o[1] ? 4'b1100 : 4'b0011) : 4'b1111;
    end
  end

  // ======================= АТОМАРНЫЕ =======================
  always_comb begin
    logic [31:0] o, b; o = dmem_rdata; b = lq_data[lq_h];
    amo_cand = !flush && rob_n >= 1 && rb_amo[rob_h] && !rb_done[rob_h] && lq_n >= 1 && lq_amo[lq_h] && lq_av[lq_h] && !amo_block;
    amo_go = amo_cand && dh1 && dr1 <= now;   // строка должна быть в L1 (получить её в «M»)
    amo_wr = 1; amo_rd = o; amo_new = b;
    case (lq_aop[lq_h])
      5'b00010: begin amo_wr = 0; end                                                // LR
      5'b00011: begin amo_wr = resv_v && resv_a[31:2]==lq_addr[lq_h][31:2];          // SC
                      amo_rd = amo_wr ? 32'd0 : 32'd1; end
      5'b00001: amo_new = b;                                                         // AMOSWAP
      5'b00000: amo_new = o + b;                                                     // AMOADD
      5'b00100: amo_new = o ^ b;
      5'b01100: amo_new = o & b;
      5'b01000: amo_new = o | b;
      5'b10000: amo_new = ($signed(o) < $signed(b)) ? o : b;                         // MIN
      5'b10100: amo_new = ($signed(o) > $signed(b)) ? o : b;                         // MAX
      5'b11000: amo_new = (o < b) ? o : b;
      default:  amo_new = (o > b) ? o : b;
    endcase
  end

  always_comb begin
    if (amo_cand && !dh1) begin df1v = 1; df1a = lq_addr[lq_h]; end
    else begin df1v = do_st; df1a = lq_addr[sidx]; end
    df1t = now + (l2_hit[2] ? L2_LAT : MEM_LAT);
    l2_qa = {df1a, pcf, lq_addr[li_e]};
    l2_qv = {df1v, !ic_h, li_v && !dh0};
  end

  // кто пишет в регфайл в этом такте
  always_comb begin
    wv[0] = va0 && iq_we[ia0]; wp[0] = iq_pd[ia0]; wd[0] = xr[0]; wr[0] = iq_rob[ia0];
    wv[1] = va1 && iq_we[ia1]; wp[1] = iq_pd[ia1]; wd[1] = xr[1]; wr[1] = iq_rob[ia1];
    wv[2] = m_v[MUL_LAT-1] && m_we[MUL_LAT-1]; wp[2] = m_pd[MUL_LAT-1]; wd[2] = m_res[MUL_LAT-1]; wr[2] = m_rob[MUL_LAT-1];
    wv[3] = dv_busy && dv_cnt==0 && dv_we; wp[3] = dv_pd; wd[3] = dv_res; wr[3] = dv_rob;
    wv[4] = ld_v && lq_we[ld_e]; wp[4] = lq_pd[ld_e]; wd[4] = ld_val; wr[4] = lq_rob[ld_e];
    wv[5] = amo_go && lq_we[lq_h]; wp[5] = lq_pd[lq_h]; wd[5] = amo_rd; wr[5] = lq_rob[lq_h];
  end

  // ======================= ТАКТ =======================
  always_ff @(posedge clk) begin
    if (rst) begin
      pcf <= RESET_PC; fq_h <= 0; fq_t <= 0; fq_n <= 0;
      rob_h <= 0; rob_t <= 0; rob_n <= 0; lq_h <= 0; lq_t <= 0; lq_n <= 0;
      dv_busy <= 0; resv_v <= 0; now <= 0;
      for (int i=0;i<MUL_LAT;i++) m_v[i] <= 0;
      for (int i=0;i<NQ;i++) iq_v[i] <= 0;
      for (int i=0;i<512;i++) btb_v[i] <= 0;
      for (int i=0;i<4096;i++) pht[i] <= 2'b01;
      ghr <= 0; ras_tp <= 0; aras_tp <= 0;
      for (int i=0;i<NCK;i++) ck_v[i] <= 0;
      for (int i=0;i<32;i++) begin rat[i] <= i[PW-1:0]; arat[i] <= i[PW-1:0]; end
      for (int i=0;i<NP;i++) begin prf[i] <= 0; freev[i] <= (i >= 32); end
      rdy <= '1;
    end else begin
      // ---------- запись результатов ----------
      for (int k=0;k<6;k++) if (wv[k]) begin prf[wp[k]] <= wd[k]; rdy[wp[k]] <= 1'b1; end
      if (va0) begin rb_done[iq_rob[ia0]] <= 1; rb_tk[iq_rob[ia0]] <= xtk[0]; rb_npc[iq_rob[ia0]] <= xnpc[0]; rb_misp[iq_rob[ia0]] <= 0; iq_v[ia0] <= 0;
        if (iq_br[ia0] || iq_jalr[ia0]) ck_v[iq_ck[ia0]] <= 0; end
      if (va1) begin rb_done[iq_rob[ia1]] <= 1; rb_tk[iq_rob[ia1]] <= xtk[1]; rb_npc[iq_rob[ia1]] <= xnpc[1]; rb_misp[iq_rob[ia1]] <= 0; iq_v[ia1] <= 0;
        if (iq_br[ia1] || iq_jalr[ia1]) ck_v[iq_ck[ia1]] <= 0; end
      if (m_v[MUL_LAT-1]) rb_done[m_rob[MUL_LAT-1]] <= 1;
      if (dv_busy && dv_cnt==0) begin rb_done[dv_rob] <= 1; dv_busy <= 0; end
      else if (dv_busy) dv_cnt <= dv_cnt - 1'b1;
      now <= now + 1;
      if (li_v) begin lq_iss[li_e] <= 1; lq_rdy[li_e] <= li_rdy; end
      if (ld_v) begin rb_done[lq_rob[ld_e]] <= 1; lq_done[ld_e] <= 1; end
      if (amo_go) begin
        rb_done[lq_rob[lq_h]] <= 1;
        if (lq_aop[lq_h]==5'b00010) begin resv_v <= 1; resv_a <= lq_addr[lq_h]; end
        else if (lq_aop[lq_h]==5'b00011) resv_v <= 0;
      end
      if (snoop_we && snoop_addr[31:2]==resv_a[31:2] && !(amo_go && lq_aop[lq_h]==5'b00010)) resv_v <= 0;
      // будим станцию резервирования
      for (int i=0;i<NQ;i++) begin
        if (wk(iq_p1[i])) iq_r1[i] <= 1;
        if (wk(iq_p2[i])) iq_r2[i] <= 1;
      end
      // MUL конвейер
      for (int i=MUL_LAT-1;i>0;i--) begin m_v[i] <= m_v[i-1]; m_we[i] <= m_we[i-1]; m_pd[i] <= m_pd[i-1]; m_rob[i] <= m_rob[i-1]; m_res[i] <= m_res[i-1]; end
      m_v[0] <= 0;
      if (vm && !(rec && age_of(iq_rob[im]) > rec_age)) begin
        iq_v[im] <= 0;
        if (!iq_f3[im][2]) begin m_v[0] <= 1; m_we[0] <= iq_we[im]; m_pd[0] <= iq_pd[im]; m_rob[0] <= iq_rob[im]; m_res[0] <= md_res; end
        else begin dv_busy <= 1; dv_cnt <= DIV_LAT-1; dv_we <= iq_we[im]; dv_pd <= iq_pd[im]; dv_rob <= iq_rob[im]; dv_res <= md_res; end
      end
      // AGU
      if (vw) begin
        iq_v[iw] <= 0;
        lq_av[iq_lq[iw]] <= 1; lq_addr[iq_lq[iw]] <= agu_adr; lq_data[iq_lq[iw]] <= agu_dat;
        if (iq_st[iw] && !lq_amo[iq_lq[iw]]) rb_done[iq_rob[iw]] <= 1;
      end

      // ---------- отставка ----------
      for (int i=0;i<32;i++) arat[i] <= arat_n[i];
      begin
        logic [1:0] nc, nm;
        nc = {1'b0,c0} + {1'b0,c1};
        nm = {1'b0, c0 && rb_mem[h0]} + {1'b0, c1 && rb_mem[h1]};
        rob_h <= rob_h + nc; lq_h <= lq_h + nm;
        for (int i=0;i<8;i++) aras[i] <= aras_n[i];
        aras_tp <= aras_tp_n;
        // обновление предсказателя
        for (int k=0;k<2;k++) begin
          logic [RW-1:0] h; logic cc; h = k ? h1 : h0; cc = k ? c1 : c0;
          if (cc && (rb_br[h] || rb_jal[h] || rb_jalr[h])) begin
            if (rb_tk[h]) begin
              btb_v[rb_pc[h][10:2]] <= 1; btb_tag[rb_pc[h][10:2]] <= rb_pc[h][31:11];
              btb_tgt[rb_pc[h][10:2]] <= rb_npc[h];
              btb_k[rb_pc[h][10:2]] <= rb_br[h] ? 3'd0 : rb_ret[h] ? 3'd3 : rb_call[h] ? 3'd4 : rb_jal[h] ? 3'd1 : 3'd2;
            end
            if (rb_br[h]) begin
              logic [11:0] gi; gi = gidx(rb_pc[h], rb_gh[h]);
              if (rb_tk[h] && pht[gi] != 2'b11) pht[gi] <= pht[gi] + 1'b1;
              if (!rb_tk[h] && pht[gi] != 2'b00) pht[gi] <= pht[gi] - 1'b1;
            end
          end
        end

        // ---------- диспетчеризация ----------
        begin
          logic [1:0] nmem;
          nmem = 0;
          for (int k=0;k<2;k++) if (k < nd) begin
            dec_t d; logic [RW-1:0] r; logic [$clog2(NQ)-1:0] q; logic [LW-1:0] l;
            logic [PW-1:0] p1, p2, pd, st; logic r1, r2; logic [31:0] pc, pn;
            d  = k ? d1 : d0; r = rob_t + k[RW-1:0]; q = k ? qs1 : qs0;
            l  = lq_t + (k ? {{(LW-1){1'b0}}, nmem[0]} : {LW{1'b0}});
            p1 = k ? s1p1 : s0p1; p2 = k ? s1p2 : s0p2; r1 = k ? s1r1 : s0r1; r2 = k ? s1r2 : s0r2;
            pd = k ? pd1 : pd0; st = k ? st1 : st0; pc = k ? dpc1 : dpc0; pn = k ? dpn1 : dpn0;
            rb_done[r] <= d.noiq; rb_we[r] <= d.we; rb_mem[r] <= d.ld | d.st | d.amo; rb_st[r] <= d.st;
            rb_gh[r] <= k ? fq_gh[fq_h + 3'd1] : fq_gh[fq_h];
            rb_rtp[r] <= k ? fq_rtp[fq_h + 3'd1] : fq_rtp[fq_h];
            if (d.br | d.jalr) begin
              ck_v[k ? ck1 : ck0] <= 1; ck_rob[k ? ck1 : ck0] <= r;
              for (int i=0;i<32;i++) ck_rat[(k ? ck1 : ck0)*32 + i] <= k ? ra1[i] : ra0[i];
            end
            rb_call[r] <= (d.jal | d.jalr) && (d.rd == 5'd1 || d.rd == 5'd5);
            rb_ret[r]  <= d.jalr && d.rd == 5'd0 && (d.rs1 == 5'd1 || d.rs1 == 5'd5);
            rb_amo[r] <= d.amo; rb_br[r] <= d.br; rb_jal[r] <= d.jal; rb_jalr[r] <= d.jalr; rb_fi[r] <= d.fencei;
            rb_misp[r] <= 0; rb_tk[r] <= 0; rb_npc[r] <= pn;
            rb_pc[r] <= pc; rb_rd[r] <= d.rd; rb_pd[r] <= pd; rb_stale[r] <= st;
            if (d.we) begin rat[d.rd] <= pd; rdy[pd] <= 1'b0; freev[pd] <= 1'b0; end
            if (!d.noiq) begin
              iq_v[q] <= 1; iq_cls[q] <= (d.ld | d.st | d.amo) ? C_MEM : d.md ? C_MD : C_ALU;
              iq_alu[q] <= d.alu; iq_asrc[q] <= d.asrc; iq_bimm[q] <= d.bimm; iq_f3[q] <= d.f3;
              iq_imm[q] <= d.imm; iq_pc[q] <= pc; iq_pn[q] <= pn;
              iq_br[q] <= d.br; iq_jal[q] <= d.jal; iq_jalr[q] <= d.jalr; iq_st[q] <= d.st | d.amo;
              iq_p1[q] <= p1; iq_p2[q] <= p2; iq_r1[q] <= r1; iq_r2[q] <= r2;
              iq_pd[q] <= pd; iq_we[q] <= d.we; iq_rob[q] <= r; iq_lq[q] <= l; iq_ck[q] <= k ? ck1 : ck0;
            end
            if (d.ld | d.st | d.amo) begin
              lq_amo[l] <= d.amo; lq_aop[l] <= d.aop;
              lq_st[l] <= d.st; lq_av[l] <= 0; lq_done[l] <= 0; lq_iss[l] <= 0; lq_we[l] <= d.we;
              lq_f3[l] <= d.f3; lq_pd[l] <= pd; lq_rob[l] <= r;
              nmem = nmem + 1'b1;
            end
          end
          rob_t <= rob_t + nd;
          rob_n <= rob_n + nd - nc;
          lq_t  <= lq_t + nmem;
          lq_n  <= lq_n + nmem - nm;
        end
      end
      // освобождение физрегистров (после распределения: ставим 1 поверх)
      for (int i=0;i<NP;i++) if (freed[i]) freev[i] <= 1'b1;

      // ---------- выборка ----------
      begin
        logic [FW:0] pop, push;
        pop = (dec_redir) ? fq_n : nd;
        push = 0;
        if (dec_redir) begin
          pcf <= dec_tgt;
          ghr <= (nd>=1 && mis0) ? fq_gh[fq_h] : fq_gh[fq_h + 3'd1];
        end else if (fetch_ok) begin
          fq_pc[fq_t] <= pcf; fq_ir[fq_t] <= imem_rdata[31:0]; fq_pn[fq_t] <= f_pn0; fq_gh[fq_t] <= fgh0; fq_rtp[fq_t] <= ras_tp;
          if (f_cnt == 2) begin fq_pc[fq_t+3'd1] <= pcf + 32'd4; fq_ir[fq_t+3'd1] <= imem_rdata[63:32]; fq_pn[fq_t+3'd1] <= f_pn1; fq_gh[fq_t+3'd1] <= fgh1; fq_rtp[fq_t+3'd1] <= ras_tp; end
          ghr <= ghr_n;
          if (f_rk == 3'd4) begin ras_tp <= ras_tp + 1'b1; ras[ras_tp + 1'b1] <= f_rpc + 32'd4; end
          else if (f_rk == 3'd3) ras_tp <= ras_tp - 1'b1;
          push = f_cnt;
          pcf <= f_next;
        end
        if (dec_redir) begin fq_h <= 0; fq_t <= 0; fq_n <= 0; end
        else begin fq_h <= fq_h + pop[FW-1:0]; fq_t <= fq_t + push[FW-1:0]; fq_n <= fq_n + push - pop; end
      end

      // ---------- раннее восстановление после ошибки предсказания ----------
      if (rec) begin
        logic [1:0] nc2, nm2;
        nc2 = {1'b0,c0} + {1'b0,c1};
        nm2 = {1'b0, c0 && rb_mem[h0]} + {1'b0, c1 && rb_mem[h1]};
        pcf <= rec_npc;
        fq_h <= 0; fq_t <= 0; fq_n <= 0;
        ghr <= iq_br[rec_rob == iq_rob[ia0] && va0 ? ia0 : ia1] ? {rb_gh[rec_rob][GH-2:0], rec_tk} : rb_gh[rec_rob];
        ras_tp <= rb_rtp[rec_rob] + (rb_call[rec_rob] ? 3'd1 : rb_ret[rec_rob] ? 3'd7 : 3'd0);
        if (rb_call[rec_rob]) ras[rb_rtp[rec_rob] + 3'd1] <= rb_pc[rec_rob] + 32'd4;
        rob_t <= rec_rob + 1'b1;
        rob_n <= {1'b0, rec_age} + 1'b1 - nc2;
        lq_t  <= lq_h + rec_lqn[LW-1:0];
        lq_n  <= rec_lqn - nm2;
        for (int i=0;i<32;i++) rat[i] <= ck_rat[rec_ck*32 + i];
        for (int i=0;i<NP;i++) if (rec_free[i]) freev[i] <= 1'b1;
        for (int i=0;i<NQ;i++) if (iq_v[i] && age_of(iq_rob[i]) > rec_age) iq_v[i] <= 0;
        for (int i=0;i<NCK;i++) if (ck_v[i] && age_of(ck_rob[i]) > rec_age) ck_v[i] <= 0;
        ck_v[rec_ck] <= 0;
        for (int i=0;i<MUL_LAT;i++) if (m_v[i] && age_of(m_rob[i]) > rec_age) m_v[i] <= 0;
        if (dv_busy && age_of(dv_rob) > rec_age) dv_busy <= 0;
      end

      // ---------- сброс конвейера (перекрывает всё выше) ----------
      if (flush) begin
        pcf <= flush_pc;
        ghr <= rb_br[fh] ? {rb_gh[fh][GH-2:0], rb_tk[fh]} : rb_gh[fh];
        for (int i=0;i<8;i++) ras[i] <= aras_n[i];
        ras_tp <= aras_tp_n;
        fq_h <= 0; fq_t <= 0; fq_n <= 0;
        rob_t <= rob_h + ({1'b0,c0} + {1'b0,c1}); rob_n <= 0;
        lq_t <= lq_h + ({1'b0, c0 && rb_mem[h0]} + {1'b0, c1 && rb_mem[h1]}); lq_n <= 0;
        for (int i=0;i<NQ;i++) iq_v[i] <= 0;
        for (int i=0;i<MUL_LAT;i++) m_v[i] <= 0;
        dv_busy <= 0;
        for (int i=0;i<NCK;i++) ck_v[i] <= 0;
        for (int i=0;i<32;i++) rat[i] <= arat_n[i];
        freev <= ~used_n;
        rdy <= '1;
      end
    end
  end

// ---------- счётчики производительности (печатаются в конце симуляции) ----------
`ifndef SYNTHESIS
  longint st_cyc, st_br, st_misp, st_robfull, st_iqfull, st_lqfull, st_regfull, st_fqempty, st_icstall, st_redir, st_robempty;
  always_ff @(posedge clk) if (rst) begin
    st_cyc<=0; st_br<=0; st_misp<=0; st_robfull<=0; st_iqfull<=0; st_lqfull<=0; st_regfull<=0; st_fqempty<=0; st_icstall<=0; st_redir<=0; st_robempty<=0;
  end else begin
    st_cyc <= st_cyc + 1;
    st_br   <= st_br + (c0 && (rb_br[h0]||rb_jalr[h0])) + (c1 && (rb_br[h1]||rb_jalr[h1]));
    st_misp <= st_misp + flush + rec;
    if (nd < 2 && !flush) begin
      if (fq_n < 2) st_fqempty <= st_fqempty + 1;
      else if ((NR-rob_n) < 2) st_robfull <= st_robfull + 1;
      else if (iqfree < 2) st_iqfull <= st_iqfull + 1;
      else if ((NL-lq_n) < 2) st_lqfull <= st_lqfull + 1;
      else if (nfree < 2) st_regfull <= st_regfull + 1;
    end
    if (!ic_ok) st_icstall <= st_icstall + 1;
    if (dec_redir) st_redir <= st_redir + 1;
    if (rob_n == 0) st_robempty <= st_robempty + 1;
  end
  final $display("[hart %0d] тактов=%0d ветвлений=%0d промахов_предсказания=%0d (%.1f%%) | неполная выдача: очередь выборки пуста=%0d ROB полон=%0d IQ полна=%0d LSQ полна=%0d регистры=%0d | I$ стоит=%0d исправлений в декоде=%0d ROB пуст=%0d",
    HARTID, st_cyc, st_br, st_misp, 100.0*st_misp/(st_br+1), st_fqempty, st_robfull, st_iqfull, st_lqfull, st_regfull, st_icstall, st_redir, st_robempty);

`ifdef TRACE
  always @(posedge clk) if (!rst) begin
    if (c0) $display("C %h x%0d=%h", rb_pc[h0], rb_we[h0] ? rb_rd[h0] : 5'd0, rb_we[h0] ? prf[rb_pd[h0]] : 32'd0);
    if (c1) $display("C %h x%0d=%h", rb_pc[h1], rb_we[h1] ? rb_rd[h1] : 5'd0, rb_we[h1] ? prf[rb_pd[h1]] : 32'd0);
  end
`endif
`endif
endmodule
