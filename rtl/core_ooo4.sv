// Этап 4: широкое ядро RV32IMA с внеочерёдным исполнением, параметризованное по ширине W.
// Пропорции как у Core 2 (Conroe/Penryn):
//   выборка, декодирование/переименование и отставка — W=4 команды за такт
//   ROB 96 записей (массив 128, занятость ограничена 96), станция резервирования 32, LSQ 32, физрегистров 128
//   порты: NA=3 ALU (все умеют переходы), MUL/DIV, 2 AGU, 1 загрузка из L1 за такт
//   предсказание: BTB 512 + TAGE (в синтезе — малый гибрид) + стек возвратов; раннее восстановление по 16 снимкам RAT
//   машинный режим: CSR, ловушки при отставке, ecall/ebreak/mret, прерывания таймера (CLINT в обвязке)
//   кэши L1I/L1D 32 КБ (модель задержек) + общий L2, атомарные LR/SC/AMO у головы ROB
module core_ooo4 #(parameter RESET_PC = 32'h0, parameter HARTID = 0, parameter W = 4, parameter NA = 3) (
  input  logic        clk,
  input  logic        rst,
  output logic [31:0] imem_addr,
  input  logic [W*32-1:0] imem_rdata,    // W слов начиная с pc
  output logic [31:0] pw_addr,           // обход таблиц страниц: адрес PTE
  input  logic [31:0] pw_mem,            //   слово из памяти (поверх — своя грязная строка L1D)
  output logic [31:0] dmem_raddr,
  input  logic [31:0] dmem_rdata,
  output logic [31:0] dmem_waddr,
  output logic [31:0] dmem_wdata,
  output logic [3:0]  dmem_wstrb,
  output logic [2:0]  retire_cnt,
  input  logic        snoop_we,
  input  logic [31:0] snoop_addr,
  input  logic        amo_block,
  output logic        amo_go,
  output logic [3*32-1:0] l2_qa,
  output logic [2:0]  l2_qv,
  input  logic [2:0]  l2_hit,
  output logic [31:0] stat_dmiss, stat_imiss,
  input  logic        irq_timer,          // mip.MTIP: таймер CLINT (mtime >= mtimecmp)
  input  logic        irq_soft,           // mip.MSIP
  // подгрузка строк L1D: адрес строки -> её 64 байта из памяти (в том же такте)
  output logic [31:0] dl0_addr, dl1_addr,
  input  logic [511:0] dl0_data, dl1_data,
  // шина MESI: свои запросы GetS (dl0_v) / GetM (dl1_v), ответы соседа, запросы соседа (o_*), вытеснение
  output logic        dl0_v, dl1_v,
  input  logic        dl0_sh,
  input  logic        o_gs_v, input logic [31:0] o_gs_a,
  input  logic        o_gm_v, input logic [31:0] o_gm_a,
  input  logic [31:0] o_if_a,
  output logic        ps_hit, ps_m, pm_m, pi_m,
  output logic [511:0] ps_d, pm_d, pi_d,
  output logic        wb_v, output logic [31:0] wb_a, output logic [511:0] wb_d,
  // гарантия продвижения: адрес, на который я хочу GetM (pq_addr), и ответ соседа «строка у меня в пути» (o_pend);
  // сосед спрашивает меня о своём адресе (o_pq_a) — отвечаю pq_pend
  output logic [31:0] pq_addr, input logic o_pend,
  input  logic [31:0] o_pq_a, output logic pq_pend,
  // то же для GetS (загрузка, идущая в кэш): чтение тоже не отбирает у соседа строку в пути
  output logic [31:0] pq2_addr, input logic o_pend2,
  input  logic [31:0] o_pq2_a, output logic pq2_pend,
  // подгрузка строк L1I
  output logic [31:0] il_addr,
  input  logic [511:0] il_data
);
`ifdef SYNTHESIS
  // для разводки на бесплатном сервере GitHub (~7 ГБ памяти): ширина та же, окно меньше
  localparam NP=96, PW=7, NR=64, RW=6, ROBCAP=64, NQ=16, NL=16, LW=4, NF=8, FW=3;
`else
  localparam NP=128, PW=7, NR=128, RW=7, ROBCAP=96, NQ=32, NL=32, LW=5, NF=16, FW=4;
`endif
  localparam NG=2;                 // AGU-портов
`ifdef SYNTHESIS
  // для разводки: таблицы предсказателя меньше (в настоящем чипе они были бы блоками SRAM)
  localparam GH=10, PB=10, CB=8, BB=6;
`else
  // TAGE: бимодальная база 4K + 4 таблицы с метками по 1K, истории 6/14/32/64
  `define TAGE
  localparam GH=64, PB=14, CB=12, BB=9;
`endif
`ifdef SYNTHESIS
  localparam NCK=8, CW=3;
`else
  localparam NCK=16, CW=4;
`endif
  localparam MUL_LAT=3;   // деление — div_iter, 32 такта
  localparam L1_LAT=3, L2_LAT=15, MEM_LAT=180;
  localparam NWB = NA + 4;         // источников записи: ALU x NA, MUL, DIV, загрузка, атомарная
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
    logic sys, exc, fii; logic [3:0] ecode;   // fii: fence.i (стирает L1I)   // sys: CSR/mret у головы ROB; exc: ловушка при отставке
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
        // сдвиги RV32: shamt[5] и лишние биты funct7 — недопустимая команда
        if ((ir[14:12]==3'b001 && ir[31:25]!=7'd0) || (ir[14:12]==3'b101 && (ir[31:25] & 7'b1011111)!=7'd0)) begin
          d.exc=1; d.ecode=4'd2; d.noiq=1; d.we=0;
        end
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
      OP_FENCE: begin d.fencei = 1; d.noiq=1; d.fii = ir[12]; end
      OP_SYS: begin
        d.noiq = 1;
        if (ir[14:12] == 3'b000) begin
          if (ir == 32'h00000073)      begin d.exc = 1; d.ecode = 4'd11; end   // ecall: причина 8+режим — при отставке
          else if (ir == 32'h00100073) begin d.exc = 1; d.ecode = 4'd3;  end   // ebreak
          else if (ir == 32'h30200073) d.sys = 1;                               // mret
          else if (ir == 32'h10200073) d.sys = 1;                               // sret
          else if (ir == 32'h10500073) d.sys = 1;                               // wfi = nop, но TW проверяется у головы
          else if (ir[31:25] == 7'b0001001 && ir[11:7] == 5'd0) d.sys = 1;      // sfence.vma
          else begin d.exc = 1; d.ecode = 4'd2; end
        end else if (ir[14:12] == 3'b100) begin d.exc = 1; d.ecode = 4'd2; end
        else begin d.sys = 1; d.we = 1; d.use1 = !ir[14]; end                  // csrr*: исполняется у головы ROB
      end
      OP_AMO: begin d.amo=1; d.aop=ir[31:27]; d.f3=3'b010; d.we=1; d.use1=1; d.use2=(ir[31:27]!=5'b00010); end
      default:  begin d.noiq=1; d.exc=1; d.ecode=4'd2; end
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

  // один умножитель 33x33: знаковые расширения по виду команды
  function automatic logic [31:0] md_f(input logic [2:0] f3, input logic [31:0] a, input logic [31:0] b);
    logic signed [32:0] ma, mb; logic signed [65:0] p;
    ma = {(f3==3'd1 || f3==3'd2) & a[31], a};
    mb = {(f3==3'd1) & b[31], b};
    p = ma * mb;
    return f3==3'd0 ? p[31:0] : p[63:32];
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
  logic [31:0] pcf, now;
  localparam NTLB = 32, TB = 5, PWLAT = 6;   // MMU: записей TLB, тактов на уровень обхода
  logic [TB:0] it; logic f_fault, f_trok, f_dead; logic [31:0] pcp;
  logic        btb_v   [0:(1<<BB)-1];
  logic [29-BB:0] btb_tag [0:(1<<BB)-1];
  logic [31:0] btb_tgt [0:(1<<BB)-1];
  logic [2:0]  btb_k   [0:(1<<BB)-1];
  logic [1:0]  pht     [0:(1<<PB)-1];
  logic [1:0]  bim     [0:(1<<CB)-1];
  logic [1:0]  cho     [0:(1<<CB)-1];   // 1x — доверять gshare
  logic [GH-1:0] ghr;
  logic [31:0] ras [0:7], aras [0:7]; logic [2:0] ras_tp, aras_tp;
  // очередь выборки
  logic [31:0]   fq_pc [0:NF-1], fq_ir [0:NF-1], fq_pn [0:NF-1]; logic fq_pf [0:NF-1];   // fq_pf: ошибка страницы при выборке
  logic [GH-1:0] fq_gh [0:NF-1];
  logic [2:0]    fq_rtp [0:NF-1];
  logic [FW-1:0] fq_h, fq_t; logic [FW:0] fq_n;
  // переименование
  logic [PW-1:0] rat [0:31], arat [0:31];
  logic [NP-1:0] freev, rdy;
  logic [31:0]   prf [0:NP-1];
  // ROB
  logic          rb_done [0:NR-1], rb_we [0:NR-1], rb_mem [0:NR-1], rb_st [0:NR-1], rb_amo [0:NR-1];
  logic          rb_br [0:NR-1], rb_jal [0:NR-1], rb_jalr [0:NR-1], rb_tk [0:NR-1], rb_misp [0:NR-1], rb_fi [0:NR-1];
  logic          rb_call [0:NR-1], rb_ret [0:NR-1], rb_rp [0:NR-1];   // rb_rp — загрузку надо повторить
  logic          rb_sys [0:NR-1], rb_exc [0:NR-1], rb_fii [0:NR-1]; logic [3:0] rb_cause [0:NR-1];
  logic [31:0]   rb_tval [0:NR-1];   // для sys — само слово команды
  logic [PW-1:0] rb_p1 [0:NR-1];
  // машинный режим: CSR
  logic        cs_mie, cs_mpie, cs_mtie, cs_msie, cs_meie;
  logic [31:0] cs_mtvec, cs_mepc, cs_mcause, cs_mtval, cs_mscratch;
  // режимы S и U
  logic [1:0]  cs_priv, cs_mpp;            // 3 M, 1 S, 0 U
  logic        cs_sie, cs_spie, cs_spp, cs_mprv, cs_sum, cs_mxr, cs_tvm, cs_tw, cs_tsr;
  logic        cs_ssie, cs_stie, cs_seie, cs_ssip, cs_stip, cs_seip;
  logic [31:0] cs_medeleg, cs_mideleg, cs_stvec, cs_sepc, cs_scause, cs_stval, cs_sscratch, cs_satp;
  logic [2:0]  cs_mcen, cs_scen;           // mcounteren / scounteren: CY TM IR
  logic [63:0] cs_mcycle, cs_minstret;
  logic [31:0]   rb_pc [0:NR-1], rb_npc [0:NR-1];
  logic [4:0]    rb_rd [0:NR-1];
  logic [PW-1:0] rb_pd [0:NR-1], rb_stale [0:NR-1];
  logic [GH-1:0] rb_gh [0:NR-1];
  logic [2:0]    rb_rtp [0:NR-1];
  logic [RW-1:0] rob_h, rob_t; logic [RW:0] rob_n;
  // снимки RAT
  logic          ck_v [0:NCK-1];
  logic [RW-1:0] ck_rob [0:NCK-1];
  logic [NCK-1:0][32*PW-1:0] ck_rat;     // снимки RAT — обычные регистры, не память
  // станция резервирования
  logic          iq_v [0:NQ-1], iq_bimm [0:NQ-1], iq_br [0:NQ-1], iq_jal [0:NQ-1], iq_jalr [0:NQ-1], iq_st [0:NQ-1];
  logic          iq_r1 [0:NQ-1], iq_r2 [0:NQ-1], iq_we [0:NQ-1];
  logic [1:0]    iq_cls [0:NQ-1], iq_asrc [0:NQ-1];
  logic [3:0]    iq_alu [0:NQ-1];
  logic [2:0]    iq_f3 [0:NQ-1]; logic [CW-1:0] iq_ck [0:NQ-1];
  logic [31:0]   iq_imm [0:NQ-1], iq_pc [0:NQ-1], iq_pn [0:NQ-1];
  logic [PW-1:0] iq_p1 [0:NQ-1], iq_p2 [0:NQ-1], iq_pd [0:NQ-1];
  logic [RW-1:0] iq_rob [0:NQ-1];
  logic [LW-1:0] iq_lq [0:NQ-1];
  // очередь памяти
  logic          lq_st [0:NL-1], lq_av [0:NL-1], lq_done [0:NL-1], lq_we [0:NL-1], lq_amo [0:NL-1], lq_iss [0:NL-1], lq_wt [0:NL-1];
  logic [255:0]  wtab;            // загрузки, которые уже ловили на конфликте: ждут адреса сохранений
  logic [15:0]   wt_tick;
  logic [4:0]    lq_aop [0:NL-1];
  logic [31:0]   lq_addr [0:NL-1], lq_data [0:NL-1], lq_rdy [0:NL-1];
  logic [2:0]    lq_f3 [0:NL-1];
  logic [PW-1:0] lq_pd [0:NL-1];
  logic [RW-1:0] lq_rob [0:NL-1];
  logic [LW-1:0] lq_h, lq_t; logic [LW:0] lq_n;
  // MUL/DIV
  logic          m_v [0:MUL_LAT-1], m_we [0:MUL_LAT-1];
  logic [PW-1:0] m_pd [0:MUL_LAT-1]; logic [RW-1:0] m_rob [0:MUL_LAT-1]; logic [31:0] m_res [0:MUL_LAT-1];
  logic          dv_busy, dv_we, dv_ready; logic [PW-1:0] dv_pd; logic [RW-1:0] dv_rob; logic [31:0] dv_res;
  // атомарные
  logic        resv_v; logic [31:0] resv_a;
  logic [31:0] amo_new, amo_rd; logic amo_wr, amo_cand;
  // сброс и восстановление (объявления заранее)
  logic flush; logic [31:0] flush_pc;
  logic rec; logic [RW-1:0] rec_rob, rec_age; logic [CW-1:0] rec_ck; logic [31:0] rec_npc; logic rec_tk, rec_br;
  // восстановление в два такта: такт 1 — найти ошибку и запомнить (rq_*), такт 2 — откатить (rec)
  logic det; logic [RW-1:0] det_rob; logic [CW-1:0] det_ck; logic [31:0] det_npc; logic det_tk, det_br;
  // стадия исполнения ALU (выбор и исполнение — разные такты; пробуждение зависимых — в момент выбора)
  logic          xs_v [0:NA-1], xs_bimm [0:NA-1], xs_br [0:NA-1], xs_jal [0:NA-1], xs_jalr [0:NA-1], xs_we [0:NA-1];
  logic [1:0]    xs_asrc [0:NA-1]; logic [3:0] xs_alu [0:NA-1]; logic [2:0] xs_f3 [0:NA-1]; logic [CW-1:0] xs_ck [0:NA-1];
  logic [31:0]   xs_imm [0:NA-1], xs_pc [0:NA-1], xs_pn [0:NA-1];
  logic [PW-1:0] xs_p1 [0:NA-1], xs_p2 [0:NA-1], xs_pd [0:NA-1];
  logic [RW-1:0] xs_rob [0:NA-1];
  logic          xv [0:NA-1], xc [0:NA-1];   // исполнилась / отменена (операнда не оказалось — повтор из IQ)
  logic [$clog2(NQ)-1:0] xs_q [0:NA-1];
  logic          iq_iss [0:NQ-1];            // ALU-операция выдана, запись держится до подтверждения
  logic pl_v; logic [LW-1:0] pl_e;           // загрузка, которая, вероятно, завершится в следующем такте
  logic [$clog2(NQ)-1:0] ia [0:NA-1], ig [0:NG-1], im;
  logic va [0:NA-1], vg [0:NG-1], vm;
  logic fl_pend; logic [NP-1:0] used_a;  // сброс в два такта: восстановить RAT из arat следующим тактом
  always_comb begin used_a = '0; for (int i=0;i<32;i++) used_a[arat[i]] = 1'b1; end
  logic rq_v; logic [RW-1:0] rq_rob; logic [CW-1:0] rq_ck; logic [31:0] rq_npc; logic rq_tk, rq_br;
  logic [NP-1:0] rec_free; logic [LW:0] rec_lqn;
  logic [LW-1:0] lrel [0:NL-1]; logic lval [0:NL-1];
  always_comb for (int i=0;i<NL;i++) begin lrel[i] = LW'(i) - lq_h; lval[i] = {1'b0, lrel[i]} < lq_n; end
  function automatic logic [RW-1:0] age_of(input logic [RW-1:0] r); return r - rob_h; endfunction
  // запись результатов
  logic          wv [0:NWB-1]; logic [PW-1:0] wp [0:NWB-1]; logic [31:0] wd [0:NWB-1];
  function automatic logic wk(input logic [PW-1:0] p);
    logic h; h = 0;
    for (int i=0;i<NWB;i++) if (wv[i] && wp[i]==p) h = 1;
    return h;
  endfunction
  // раннее пробуждение: результат ALU, выбранной в этом такте, будет в PRF к исполнению следующей ALU-операции
  function automatic logic sw(input logic [PW-1:0] p);
    logic h; h = 0;
    for (int n=0;n<NA;n++) if (va[n] && iq_we[ia[n]] && iq_pd[ia[n]]==p) h = 1;
    if (m_v[MUL_LAT-2] && m_we[MUL_LAT-2] && m_pd[MUL_LAT-2]==p) h = 1;
    if (pl_v && lq_we[pl_e] && lq_pd[pl_e]==p) h = 1;                    // спекулятивно: загрузка, скорее всего, завершится   // умножение запишет результат в конце следующего такта
    return h;
  endfunction

  // ======================= ВЫБОРКА =======================
  assign imem_addr = pcp;
  function automatic logic btb_hit(input logic [31:0] pc);
    return btb_v[pc[BB+1:2]] && btb_tag[pc[BB+1:2]] == pc[31:BB+2];
  endfunction
`ifdef TAGE
  // ---------- TAGE ----------
  localparam NT=4, TI=10, TT=9;
  logic          t_v   [0:NT-1][0:(1<<TI)-1];
  logic [2:0]    t_ctr [0:NT-1][0:(1<<TI)-1];   // 4..7 — «переход будет»
  logic [TT-1:0] t_tag [0:NT-1][0:(1<<TI)-1];
  logic [1:0]    t_u   [0:NT-1][0:(1<<TI)-1];   // полезность
  logic [17:0]   t_tick;                         // периодический сброс полезности
  function automatic int hlen(input int i);
    case (i) 0: return 6; 1: return 14; 2: return 32; default: return 64; endcase
  endfunction
  function automatic logic [TI-1:0] fold_i(input logic [GH-1:0] h, input int len);
    logic [TI-1:0] r; r = '0;
    for (int b=0;b<GH;b++) if (b < len) r[b % TI] = r[b % TI] ^ h[b];
    return r;
  endfunction
  function automatic logic [TT-1:0] fold_t(input logic [GH-1:0] h, input int len, input int w);
    logic [TT-1:0] r; r = '0;
    for (int b=0;b<GH;b++) if (b < len) r[b % w] = r[b % w] ^ h[b];
    return r;
  endfunction
  function automatic logic [TI-1:0] tidx(input int i, input logic [31:0] pc, input logic [GH-1:0] h);
    return pc[TI+1:2] ^ pc[2*TI+1:TI+2] ^ fold_i(h, hlen(i)) ^ TI'(i * 97);
  endfunction
  function automatic logic [TT-1:0] ttag(input int i, input logic [31:0] pc, input logic [GH-1:0] h);
    return pc[TT+1:2] ^ fold_t(h, hlen(i), TT) ^ (fold_t(h, hlen(i), TT-1) << 1);
  endfunction
  function automatic logic thit(input int i, input logic [31:0] pc, input logic [GH-1:0] h);
    return t_v[i][tidx(i, pc, h)] && t_tag[i][tidx(i, pc, h)] == ttag(i, pc, h);
  endfunction
  function automatic logic pred(input logic [31:0] pc, input logic [GH-1:0] g);
    logic p; p = bim[pc[CB+1:2]][1];
    for (int i=0;i<NT;i++) if (thit(i, pc, g)) p = t_ctr[i][tidx(i, pc, g)][2];
    return p;
  endfunction
`else
  function automatic logic [PB-1:0] gidx(input logic [31:0] pc, input logic [GH-1:0] g);
    return pc[PB+1:2] ^ g;
  endfunction
  function automatic logic pred(input logic [31:0] pc, input logic [GH-1:0] g);
    return cho[pc[CB+1:2]][1] ? pht[gidx(pc, g)][1] : bim[pc[CB+1:2]][1];
  endfunction
`endif
  logic [31:0] f_pn [0:W-1]; logic [GH-1:0] f_gh [0:W-1];
  logic [31:0] f_next; logic [3:0] f_cnt; logic [GH-1:0] ghr_n; logic [2:0] f_rk; logic [31:0] f_rpc;
  always_comb begin
    logic stop; logic [GH-1:0] g; logic [31:0] pk, tgt; logic hit, tk; logic [2:0] kd;
    g = ghr; stop = 0; f_cnt = 0; f_next = pcf; f_rk = 3'd7; f_rpc = 0;
    for (int k=0;k<W;k++) begin
      pk = pcf + 32'(4*k);
      f_pn[k] = 0; f_gh[k] = g;
      if (!stop && ({1'b0, pcf[5:2]} + 5'(k)) < 5'd16) begin
        hit = btb_hit(pk); kd = btb_k[pk[BB+1:2]];
        tk  = hit && (kd != 3'd0 || pred(pk, g));
        tgt = (kd == 3'd3) ? ras[ras_tp] : btb_tgt[pk[BB+1:2]];
        if (hit && kd == 3'd0) g = {g[GH-2:0], tk};
        if (tk) begin f_pn[k] = tgt; stop = 1; f_next = tgt; f_rk = kd; f_rpc = pk; end
        else begin f_pn[k] = pk + 32'd4; f_next = pk + 32'd4; end
        f_cnt = 4'(k + 1);
      end
    end
    ghr_n = g;
  end
  // I$
  logic ic_h, ic_h1u; logic [31:0] ic_r, ic_r1u;
  wire  ic_ok = ic_h && ic_r <= now;
  wire [31:0] ic_ft = now + (l2_hit[1] ? L2_LAT : MEM_LAT);
  assign il_addr = {pcp[31:6], 6'd0};
  logic [W*32-1:0] fw;                    // W слов выборки: из строки L1I (в синтезе — прямо из памяти команд)
  logic ic_inv;                           // fence.i у отставки — стереть L1I
  logic po_m; logic [511:0] po_d;         // своя грязная строка в L1D для выборки команд
`ifdef SYNTHESIS
  assign ic_h = 1'b1; assign ic_r = 32'd0; assign stat_imiss = 32'd0;
  assign fw = imem_rdata;
`else
  logic [511:0] ic_line;
  icache_data #(.SETS(64), .WAYS(8), .LB(6)) icache(.clk(clk), .rst(rst),
    .la(pcp), .h(ic_h), .r(ic_r), .line(ic_line),
    .fv(!ic_h && f_trok && !f_fault && !f_dead), .fa(pcp), .ft(ic_ft), .fd(po_m ? po_d : il_data), .inv_all(ic_inv), .misses(stat_imiss));
  always_comb for (int k=0;k<W;k++) fw[k*32 +: 32] = ic_line[{pcf[5:2] + 4'(k), 5'd0} +: 32];
`endif
  wire fetch_ok = (fq_n <= NF-W) && !f_dead && f_trok && (f_fault || ic_ok);

  // ======================= ДЕКОД / ПЕРЕИМЕНОВАНИЕ =======================
  dec_t          dk [0:W-1];
  logic [31:0]   dpc [0:W-1], dpn [0:W-1], dcn [0:W-1], dir [0:W-1];
  logic          dmis [0:W-1];
  logic [GH-1:0] dgh [0:W-1]; logic [2:0] drtp [0:W-1];
  logic [PW-1:0] sp1 [0:W-1], sp2 [0:W-1], spd [0:W-1], sst [0:W-1];
  logic          sr1 [0:W-1], sr2 [0:W-1];
  logic [$clog2(NQ)-1:0] sq [0:W-1];
  logic [LW-1:0] sl [0:W-1];
  logic [CW-1:0] sck [0:W-1];
  logic [PW-1:0] rak [0:W*32-1];          // RAT после каждого слота (для снимков)
  logic [3:0]    nd; logic [3:0] nmem_nd;
  logic          dec_redir; logic [31:0] dec_tgt; logic [GH-1:0] dec_gh;
  // первый установленный бит из 32 — деревом: {нашёлся, номер}
  function automatic logic [5:0] ffirst(input logic [31:0] m);
    logic tv [0:31]; logic [4:0] ti [0:31];
    for (int i=0;i<32;i++) begin tv[i] = m[i]; ti[i] = 5'(i); end
    for (int st=1; st<32; st*=2)
      for (int i=0; i+st<32; i+=2*st)
        if (!tv[i] && tv[i+st]) begin tv[i] = 1; ti[i] = ti[i+st]; end
    return {tv[0], ti[0]};
  endfunction
  // LSQ: старшинство = позиция от головы; самая старая / самая молодая из маски — поворот + дерево
  function automatic logic [LW:0] lq_oldest(input logic [NL-1:0] m);
    logic [31:0] rr; logic [5:0] r; rr = '0;
    for (int j=0;j<NL;j++) rr[j] = m[lq_h + LW'(j)];
    r = ffirst(rr); return {r[5], lq_h + LW'(r[4:0])};
  endfunction
  function automatic logic [LW:0] lq_youngest(input logic [NL-1:0] m);
    logic [31:0] rr; logic [5:0] r; rr = '0;
    for (int j=0;j<NL;j++) rr[j] = m[lq_h + LW'(NL-1-j)];
    r = ffirst(rr); return {r[5], lq_h + LW'(NL-1) - LW'(r[4:0])};
  endfunction
  logic [$clog2(NP):0] nfree; logic [$clog2(NQ):0] iqfree; logic [CW:0] nck;

  always_comb begin
    logic [PW-1:0] ra [0:31]; logic [31:0] grp;
    logic [PW-1:0] fpl [0:W-1]; logic [$clog2(NQ)-1:0] iql [0:W-1]; logic [CW-1:0] ckl [0:W-1];
    int nfp, niq, nckf, cwe, ciq, cmem, cck; logic ok, seen_mis;
    for (int k=0;k<W;k++) begin
      dk[k]  = decode(fq_pf[fq_h + FW'(k)] ? 32'h00000073 : fq_ir[fq_h + FW'(k)]); dir[k] = fq_ir[fq_h + FW'(k)];
      if (fq_pf[fq_h + FW'(k)]) dk[k].ecode = 4'd12;                    // ошибка страницы при выборке
      dpc[k] = fq_pc[fq_h + FW'(k)]; dpn[k] = fq_pn[fq_h + FW'(k)];
      dgh[k] = fq_gh[fq_h + FW'(k)]; drtp[k] = fq_rtp[fq_h + FW'(k)];
      dcn[k] = dk[k].jal ? dpc[k] + dk[k].imm : dpc[k] + 32'd4;
      dmis[k] = !(dk[k].br || dk[k].jalr) && dpn[k] != dcn[k];
    end
    // свободные ресурсы: первые W физрегистров, мест в IQ, снимков
    // свободные ресурсы по банкам (номер mod W): слот k группы берёт первое свободное из банка k — деревом;
    // nfree/iqfree/nck = сколько банков не пусты; их первые свободные идут подряд (больше W за такт и не нужно)
    begin
      logic [31:0] m; logic [5:0] r; int cf, cq, cc;
      nfree = 0; iqfree = 0; nck = 0; cf = 0; cq = 0; cc = 0;
      for (int k=0;k<W;k++) begin fpl[k] = 0; iql[k] = 0; ckl[k] = 0; end
      for (int k=0;k<W;k++) begin
        m = '0; for (int j=0;j<NP/W;j++) m[j] = freev[j*W+k];
        r = ffirst(m); if (r[5]) begin fpl[cf] = PW'(r[4:0]*W + k); cf++; nfree = nfree + 1'b1; end
        m = '0; for (int j=0;j<NQ/W;j++) m[j] = !iq_v[j*W+k];
        r = ffirst(m); if (r[5]) begin iql[cq] = $clog2(NQ)'(r[4:0]*W + k); cq++; iqfree = iqfree + 1'b1; end
        m = '0; for (int j=0;j<NCK/W;j++) m[j] = !ck_v[j*W+k];
        r = ffirst(m); if (r[5]) begin ckl[cc] = CW'(r[4:0]*W + k); cc++; nck = nck + 1'b1; end
      end
    end
    // переименование всей группы (применится только первые nd)
    for (int i=0;i<32;i++) ra[i] = rat[i];
    grp = 0; cwe = 0; ciq = 0; cmem = 0; cck = 0; nd = 0; ok = 1; seen_mis = 0; nmem_nd = 0;
    for (int k=0;k<W;k++) begin
      sp1[k] = ra[dk[k].rs1]; sr1[k] = grp[dk[k].rs1] ? 1'b0 : (rdy[sp1[k]] | wk(sp1[k]));
      sp2[k] = ra[dk[k].rs2]; sr2[k] = grp[dk[k].rs2] ? 1'b0 : (rdy[sp2[k]] | wk(sp2[k]));
      sst[k] = ra[dk[k].rd];
      spd[k] = dk[k].we ? fpl[cwe] : '0;
      sq[k]  = iql[ciq];
      sl[k]  = lq_t + LW'(cmem);
      sck[k] = ckl[cck];
      if (dk[k].we) begin ra[dk[k].rd] = fpl[cwe]; grp[dk[k].rd] = 1'b1; cwe++; end
      if (!dk[k].noiq) ciq++;
      if (dk[k].ld | dk[k].st | dk[k].amo) cmem++;
      if (dk[k].br | dk[k].jalr) cck++;
      for (int i=0;i<32;i++) rak[k*32+i] = ra[i];
      // можно ли взять слоты 0..k
      if (ok && !seen_mis && k < fq_n && (rob_n + RW'(k+1)) <= ROBCAP && cwe <= nfree && ciq <= iqfree &&
          cmem <= (NL - lq_n) && cck <= nck) begin
        nd = 4'(k+1); nmem_nd = 4'(cmem);
      end else ok = 0;
      if (dmis[k]) seen_mis = 1;
    end
    if (flush || rec || fl_pend) begin nd = 0; nmem_nd = 0; end
    dec_redir = 0; dec_tgt = 0; dec_gh = 0;
    for (int k=W-1;k>=0;k--) if (k < nd && dmis[k]) begin dec_redir = 1; dec_tgt = dcn[k]; dec_gh = dgh[k]; end
  end

  // ======================= ВЫДАЧА / ИСПОЛНЕНИЕ =======================
  // самая старая из отмеченных записей IQ — деревом (глубина log2 NQ), а не цепочкой из NQ сравнений
  // возраст — регистр (относительно головы ROB прошлого такта): порядок тот же, а rob_h не разводится на выбор
  logic [RW-1:0] iq_age [0:NQ-1];
  function automatic logic [$clog2(NQ):0] oldest(input logic [NQ-1:0] m, input logic [NQ*RW-1:0] ag);
    logic tv [0:NQ-1]; logic [RW-1:0] ta [0:NQ-1]; logic [$clog2(NQ)-1:0] ti [0:NQ-1];
    for (int i=0;i<NQ;i++) begin tv[i] = m[i]; ta[i] = ag[i*RW +: RW]; ti[i] = i[$clog2(NQ)-1:0]; end
    for (int st=1; st<NQ; st*=2)
      for (int i=0; i+st<NQ; i+=2*st)
        if (tv[i+st] && (!tv[i] || ta[i+st] < ta[i])) begin tv[i] = 1; ta[i] = ta[i+st]; ti[i] = ti[i+st]; end
    return {tv[0], ti[0]};
  endfunction
  always_comb begin
    logic [NQ-1:0] picked, ma, mg, mm; logic [NQ*RW-1:0] ag; logic [$clog2(NQ):0] r;
    picked = 0;
    for (int i=0;i<NQ;i++) begin
      ag[i*RW +: RW] = iq_age[i];
      ma[i] = iq_v[i] && !iq_iss[i] && iq_r1[i] && iq_r2[i] && iq_cls[i]==C_ALU;
      mg[i] = iq_v[i] && iq_r1[i] && iq_r2[i] && iq_cls[i]==C_MEM;
      mm[i] = iq_v[i] && iq_r1[i] && iq_r2[i] && iq_cls[i]==C_MD && (!iq_f3[i][2] || !dv_busy);
    end
    for (int n=0;n<NA;n++) begin
      r = oldest(ma & ~picked, ag); ia[n] = r[$clog2(NQ)-1:0]; va[n] = r[$clog2(NQ)] && !flush;
      if (r[$clog2(NQ)]) picked[ia[n]] = 1'b1;
    end
    for (int n=0;n<NG;n++) begin
      r = oldest(mg & ~picked, ag); ig[n] = r[$clog2(NQ)-1:0]; vg[n] = r[$clog2(NQ)] && !flush;
      if (r[$clog2(NQ)]) picked[ig[n]] = 1'b1;
    end
    r = oldest(mm, ag); im = r[$clog2(NQ)-1:0]; vm = r[$clog2(NQ)] && !flush;
  end

  // ======================= MMU: Sv32 =======================
  // общий TLB (полностью ассоциативный), аппаратный обход таблиц; биты A/D — по схеме Svade:
  // A=0 или запись при D=0 — ошибка страницы, биты ставит ОС (аппаратная запись в PTE со спекулятивного пути недопустима)
  logic            tl_v [0:NTLB-1], tl_mega [0:NTLB-1];
  logic [19:0]     tl_vpn [0:NTLB-1], tl_ppn [0:NTLB-1];
  logic [7:0]      tl_p [0:NTLB-1];          // D A G U X W R V
  logic [TB-1:0]   tl_rr;                    // замена по кругу
  logic            pf_v; logic [19:0] pf_vpn; // последний обход кончился ошибкой: эта страница — ошибка страницы
  logic [1:0]      pw_st; logic [31:0] pw_va; logic [7:0] pw_cnt; logic [31:0] pw_a;
  logic            pw_m; logic [511:0] pw_d;
  logic            tlb_flush;
  function automatic logic [TB:0] tlb_look(input logic [31:0] va);
    logic [TB:0] r; r = '0;
    for (int i=0;i<NTLB;i++)
      if (tl_v[i] && (tl_mega[i] ? tl_vpn[i][19:10] == va[31:22] : tl_vpn[i] == va[31:12])) r = {1'b1, TB'(i)};
    return r;
  endfunction
  function automatic logic [31:0] tlb_pa(input logic [TB-1:0] i, input logic [31:0] va);
    return tl_mega[i] ? {tl_ppn[i][19:10], va[21:0]} : {tl_ppn[i], va[11:0]};
  endfunction
  // kind: 0 выборка, 1 чтение, 2 запись; pv: действующий режим
  function automatic logic pg_fault(input logic [7:0] p, input logic [1:0] kind, input logic [1:0] pv);
    logic f; f = !p[6];                                                   // A=0
    if (kind == 2'd0) f = f || !p[3];
    if (kind == 2'd1) f = f || !(p[1] || (cs_mxr && p[3]));
    if (kind == 2'd2) f = f || !p[2] || !p[7];                            // W, D
    if (pv == 2'd0 && !p[4]) f = 1;                                       // U-режим — только U-страницы
    if (pv == 2'd1 && p[4] && (kind == 2'd0 || !cs_sum)) f = 1;           // S-режим и U-страница
    return f;
  endfunction
  function automatic logic pf_hit(input logic [31:0] va); return pf_v && pf_vpn == va[31:12]; endfunction
  wire [1:0] d_priv = cs_mprv ? cs_mpp : cs_priv;
  wire xl_f = cs_satp[31] && cs_priv != 2'd3;
  wire xl_d = cs_satp[31] && d_priv != 2'd3;
  // выборка
  always_comb begin
    it = tlb_look(pcf);
    f_fault = xl_f && (pf_hit(pcf) || (it[TB] && pg_fault(tl_p[it[TB-1:0]], 2'd0, cs_priv)));
    f_trok  = !xl_f || it[TB] || pf_hit(pcf);
    pcp     = xl_f ? tlb_pa(it[TB-1:0], pcf) : pcf;
  end
  // данные (на AGU)
  logic [TB:0] dt [0:NG-1]; logic d_wait [0:NG-1], d_flt [0:NG-1], d_wr [0:NG-1]; logic [31:0] d_ea [0:NG-1], d_pa [0:NG-1];
  always_comb for (int n=0;n<NG;n++) begin
    logic mis;
    d_ea[n] = prf[iq_p1[ig[n]]] + iq_imm[ig[n]];
    mis = (iq_f3[ig[n]][1:0] == 2'd2 && d_ea[n][1:0] != 2'd0) || (iq_f3[ig[n]][1:0] == 2'd1 && d_ea[n][0]);
    d_wr[n] = iq_st[ig[n]] && !(lq_amo[iq_lq[ig[n]]] && lq_aop[iq_lq[ig[n]]] == 5'b00010);   // LR — чтение
    dt[n] = tlb_look(d_ea[n]);
    d_wait[n] = xl_d && !mis && !dt[n][TB] && !pf_hit(d_ea[n]);
    d_flt[n]  = xl_d && !mis && (pf_hit(d_ea[n]) || (dt[n][TB] && pg_fault(tl_p[dt[n][TB-1:0]], d_wr[n] ? 2'd2 : 2'd1, d_priv)));
    d_pa[n]   = xl_d ? tlb_pa(dt[n][TB-1:0], d_ea[n]) : d_ea[n];
  end
  // запрос обхода: сначала самая старая операция с памятью, потом выборка
  logic pw_req; logic [31:0] pw_rva;
  always_comb begin
    pw_req = 0; pw_rva = 0;
    for (int n=NG-1;n>=0;n--) if (vg[n] && d_wait[n]) begin pw_req = 1; pw_rva = d_ea[n]; end
    if (!pw_req && xl_f && !f_trok && !f_dead) begin pw_req = 1; pw_rva = pcf; end
  end
  assign pw_addr = pw_a;
  wire [31:0] pw_word = pw_m ? pw_d[{pw_a[5:2], 5'd0} +: 32] : pw_mem;
  logic [31:0] xr [0:NA-1], xnpc [0:NA-1]; logic xtk [0:NA-1], xmis [0:NA-1];
  always_comb begin
    for (int n=0;n<NA;n++) begin
      logic [31:0] a, b, oa, ob, tgt;
      xv[n] = xs_v[n] && !flush && rdy[xs_p1[n]] && rdy[xs_p2[n]];
      xc[n] = xs_v[n] && !flush && !(rdy[xs_p1[n]] && rdy[xs_p2[n]]);
      a  = prf[xs_p1[n]]; b = prf[xs_p2[n]];
      oa = xs_asrc[n]==2'd1 ? xs_pc[n] : xs_asrc[n]==2'd2 ? 32'd0 : a;
      ob = xs_bimm[n] ? xs_imm[n] : b;
      xr[n]   = (xs_jal[n] || xs_jalr[n]) ? xs_pc[n] + 32'd4 : alu_f(xs_alu[n], oa, ob);
      xtk[n]  = xs_br[n] ? br_f(xs_f3[n], a, b) : (xs_jal[n] || xs_jalr[n]);
      tgt     = xs_jalr[n] ? ((a + xs_imm[n]) & ~32'd1) : xs_pc[n] + xs_imm[n];
      xnpc[n] = xtk[n] ? tgt : xs_pc[n] + 32'd4;
      xmis[n] = (xs_br[n] || xs_jalr[n]) && xnpc[n] != xs_pn[n];
    end
  end
  wire [31:0] md_res = md_f(iq_f3[im], prf[iq_p1[im]], prf[iq_p2[im]]);
  wire dv_start = vm && iq_f3[im][2] && !(rec && age_of(iq_rob[im]) > rec_age);
  div_iter divu(.clk(clk), .start(dv_start), .a(prf[iq_p1[im]]), .b(prf[iq_p2[im]]), .f3(iq_f3[im]), .ready(dv_ready), .res(dv_res));

  // раннее восстановление: старшее из ошибившихся ветвлений
  always_comb begin
    logic [LW-1:0] p; logic [RW-1:0] best;
    det = 0; det_rob = 0; det_ck = 0; det_npc = 0; det_tk = 0; det_br = 0; best = '1;
    for (int n=0;n<NA;n++) if (xv[n] && xmis[n] && (!det || age_of(xs_rob[n]) < best)) begin
      det = 1; best = age_of(xs_rob[n]);
      det_rob = xs_rob[n]; det_ck = xs_ck[n]; det_npc = xnpc[n]; det_tk = xtk[n]; det_br = xs_br[n];
    end
    // откат по запомненному с прошлого такта
    rec = rq_v && !flush; rec_rob = rq_rob; rec_ck = rq_ck; rec_npc = rq_npc; rec_tk = rq_tk; rec_br = rq_br;
    rec_age = age_of(rec_rob);
    rec_free = '0;
    for (int i=0;i<NR;i++)
      if (age_of(RW'(i)) > rec_age && {1'b0, age_of(RW'(i))} < rob_n && rb_we[i]) rec_free[rb_pd[i]] = 1'b1;
    rec_lqn = 0;
    for (int i=0;i<NL;i++)
      if (lval[i] && age_of(lq_rob[i]) < rec_age) rec_lqn = rec_lqn + 1'b1;
  end

  // ======================= ПАМЯТЬ =======================
  logic dh0, dh1; logic [31:0] dr0, dr1;
  logic li_v; logic [LW-1:0] li_e; logic [31:0] li_rdy;
  logic df1v; logic [31:0] df1a, df1t;
  logic dhc; logic [31:0] ddc;            // данные L1D для завершающейся загрузки
  logic ld_v, ld_nack; logic [LW-1:0] ld_e; logic [31:0] ld_val;
  logic su_v; logic [31:0] su_a;          // своя запись в L1D (сохранение или AMO)
  function automatic logic cacheable(input logic [31:0] a); return a[31:28] != 4'h1 && a[31:24] != 8'h02; endfunction   // 0x1xxxxxxx и 0x02xxxxxx (CLINT) — устройства
  // ядро 1 уступает шину ядру 0: свой запрос в строку, которую ядро 0 трогает в этом такте, — повтор
  function automatic logic bus_conf(input logic [31:0] a);
    return HARTID != 0 && ((o_gs_v && o_gs_a[31:6] == a[31:6]) || (o_gm_v && o_gm_a[31:6] == a[31:6]));
  endfunction
  // запись в строку, которая у соседа ещё в пути, — подождать (pq_addr — самая старая запись: AMO у головы или первое сохранение в LSQ)
  function automatic logic gm_wait(input logic [31:0] a);
    return o_pend && pq_addr[31:6] == a[31:6];
  endfunction
  logic dh1w; logic [31:0] dd1;           // строка для AMO у головы: есть ли право записи, слово данных
  logic [3:0] st_strb;
  // запись наружу (устройства; без L1D — вся память) идёт через регистр: отставка не тянется до порта
  logic [31:0] st_a, st_d; logic sb_v; logic [31:0] sb_a, sb_d; logic [3:0] sb_m;
  assign dmem_waddr = sb_a; assign dmem_wdata = sb_d; assign dmem_wstrb = sb_v ? sb_m : 4'b0;
`ifdef SYNTHESIS
  // без L1D запросов заполнения и модели L2 нет: выходы для модели тестбенча не нужны
  assign dl0_addr = '0; assign dl1_addr = '0;
`else
  assign dl0_addr = {lq_addr[li_e][31:6], 6'd0};
  assign dl1_addr = {df1a[31:6], 6'd0};
`endif
`ifdef SYNTHESIS
  localparam WBC = 0;
  assign dh0 = 1'b1; assign dh1 = 1'b1; assign dr0 = 32'd0; assign dr1 = 32'd0; assign stat_dmiss = 32'd0;
  assign dhc = 1'b1; assign ddc = dmem_rdata; assign dh1w = 1'b1; assign dd1 = dmem_rdata;
  assign dl0_v = 0; assign dl1_v = 0; assign ps_hit = 0; assign ps_m = 0; assign pm_m = 0; assign pi_m = 0;
  assign ps_d = '0; assign pm_d = '0; assign pi_d = '0; assign wb_v = 0; assign wb_a = 0; assign wb_d = '0;
  assign pq_addr = 0; assign pq_pend = 0; assign pq2_addr = 0; assign pq2_pend = 0;
  assign pw_m = 0; assign pw_d = '0;
`else
  localparam WBC = 1;                     // L1D с обратной записью, MESI

  always_comb begin
    logic [NL-1:0] m; logic [LW:0] r;
    for (int i=0;i<NL;i++) m[i] = lval[i] && lq_st[i];
    // первое сохранение в LSQ (в порядке программы); AMO у головы ROB — важнее
    r = lq_oldest(m); pq_addr = r[LW] ? lq_addr[r[LW-1:0]] : lq_addr[lq_h];
    if (rob_n >= 1 && rb_amo[rob_h]) pq_addr = lq_addr[lq_h];
  end
  assign dl1_v = df1v && cacheable(df1a) && !bus_conf(df1a) && !gm_wait(df1a);
  assign pq2_addr = lq_addr[li_e];
  assign dl0_v = li_v && !dh0 && cacheable(lq_addr[li_e]) && !dl1_v && !bus_conf(lq_addr[li_e]) && !o_pend2;
  dcache_mesi #(.SETS(64), .WAYS(8), .LB(6)) dcache(.clk(clk), .rst(rst),
    .la0(lq_addr[li_e]), .h0(dh0), .r0(dr0), .la1(lq_addr[lq_h]), .h1(dh1), .h1w(dh1w), .r1(dr1), .d1(dd1),
    .lc(lq_addr[ld_e]), .hc(dhc), .dc(ddc),
    .f0v(dl0_v), .f0a(lq_addr[li_e]), .f0t(li_rdy), .fd0(dl0_data), .f0sh(dl0_sh),
    .f1v(dl1_v), .f1a(df1a), .f1t(df1t), .fd1(dl1_data),
    .sv(su_v), .sa(st_a), .sd(st_d), .sm(st_strb),
    .gs_v(o_gs_v), .gs_a(o_gs_a), .ps_hit(ps_hit), .ps_m(ps_m), .ps_d(ps_d),
    .gm_v(o_gm_v), .gm_a(o_gm_a), .pm_m(pm_m), .pm_d(pm_d),
    .pi_a(o_if_a), .pi_m(pi_m), .pi_d(pi_d), .po_a(il_addr), .po_m(po_m), .po_d(po_d), .pw_a(pw_a), .pw_m(pw_m), .pw_d(pw_d),
    .wb_v(wb_v), .wb_a(wb_a), .wb_d(wb_d), .now(now), .pq_a(o_pq_a), .pq_pend(pq_pend), .pq2_a(o_pq2_a), .pq2_pend(pq2_pend), .misses(stat_dmiss));
`endif

  assign dmem_raddr = amo_go ? {lq_addr[lq_h][31:2], 2'b00} : {lq_addr[ld_e][31:2], 2'b00};
  always_comb begin
    logic stop, found, fi, unk; logic [LW-1:0] p; logic [31:0] w, sh;
    li_v = 0; li_e = 0; stop = 0; fi = 0; unk = 0;
    // самая старая загрузка, готовая идти в кэш: каждая запись сравнивает свой возраст сама
    begin
      logic [NL-1:0] m; logic [LW:0] r;
      for (int j=0;j<NL;j++) begin
        logic blk, ukn;
        blk = 0; ukn = 0;
        for (int i=0;i<NL;i++) if (lval[i] && lrel[i] < lrel[j]) begin
          if (lq_amo[i]) blk = 1;
          if (lq_st[i] && !lq_av[i]) ukn = 1;
        end
        // загрузка обгоняет сохранения с неизвестным адресом, если её нет в таблице «осторожных»
        m[j] = lval[j] && !lq_st[j] && !lq_amo[j] && lq_av[j] && !lq_done[j] && !lq_iss[j] && !blk && !(ukn && lq_wt[j]);
      end
      r = lq_oldest(m); fi = r[LW]; li_e = r[LW-1:0];
    end
    li_v = fi && !flush;
    li_rdy = (dh0 || !cacheable(lq_addr[li_e])) ? ((dh0 && dr0 > now + (L1_LAT-2)) ? dr0 : now + (L1_LAT-2))
                 : now + ((l2_hit[0] ? L2_LAT : MEM_LAT) - 2);
    ld_v = 0; ld_e = 0; found = 0;
    begin
      logic [NL-1:0] m; logic [LW:0] r;
      for (int i=0;i<NL;i++) m[i] = lval[i] && !lq_st[i] && !lq_amo[i] && lq_iss[i] && !lq_done[i] && lq_rdy[i] <= now;
      r = lq_oldest(m); found = r[LW]; ld_e = r[LW-1:0];
    end
    // строку успели вытеснить или стёрла запись другого ядра — загрузка идёт в кэш заново
    ld_nack = found && !flush && !amo_go && cacheable(lq_addr[ld_e]) && !dhc;
    ld_v = found && !flush && !amo_go && !ld_nack && !(sb_v && !cacheable(lq_addr[ld_e]));   // устройство: сначала дописать
    begin
      logic [NL-1:0] m; logic [LW:0] r;
      for (int i=0;i<NL;i++) m[i] = (lval[i] && !lq_st[i] && !lq_amo[i] && !lq_done[i] && ((lq_iss[i] && lq_rdy[i] <= now + 32'd1 && !(found && ld_e == LW'(i))) || (li_v && li_e == LW'(i) && li_rdy <= now + 32'd1)));
      r = lq_oldest(m); pl_v = r[LW] && !flush; pl_e = r[LW-1:0];
    end
    // данные: из L1D, для устройств — напрямую; поверх — пересылка из старших сохранений
    w = cacheable(lq_addr[ld_e]) ? ddc : dmem_rdata;
    // сохранение, отставленное в прошлом такте, ещё в регистре записи — взять из него
    if (sb_v && sb_a[31:2] == lq_addr[ld_e][31:2] && cacheable(lq_addr[ld_e]))
      for (int b=0;b<4;b++) if (sb_m[b]) w[b*8 +: 8] = sb_d[b*8 +: 8];
    begin
      // по каждому байту — самое молодое из старших сохранений в то же слово
      logic [NL-1:0] bm [0:3]; logic [31:0] sd [0:NL-1]; logic [LW:0] r;
      for (int i=0;i<NL;i++) begin
        logic [3:0] sm; logic [1:0] o; logic hit;
        o  = lq_addr[i][1:0];
        hit = lval[i] && lrel[i] < lrel[ld_e] && lq_st[i] && lq_av[i] && lq_addr[i][31:2]==lq_addr[ld_e][31:2];
        sd[i] = lq_f3[i][1:0]==2'd0 ? {4{lq_data[i][7:0]}} : lq_f3[i][1:0]==2'd1 ? {2{lq_data[i][15:0]}} : lq_data[i];
        sm = lq_f3[i][1:0]==2'd0 ? (4'b0001 << o) : lq_f3[i][1:0]==2'd1 ? (o[1] ? 4'b1100 : 4'b0011) : 4'b1111;
        for (int b=0;b<4;b++) bm[b][i] = hit && sm[b];
      end
      for (int b=0;b<4;b++) begin r = lq_youngest(bm[b]); if (r[LW]) w[b*8 +: 8] = sd[r[LW-1:0]][b*8 +: 8]; end
    end
    sh = w >> {lq_addr[ld_e][1:0], 3'b000};
    case (lq_f3[ld_e])
      3'b000: ld_val = {{24{sh[7]}},  sh[7:0]};
      3'b001: ld_val = {{16{sh[15]}}, sh[15:0]};
      3'b100: ld_val = {24'd0, sh[7:0]};
      3'b101: ld_val = {16'd0, sh[15:0]};
      default: ld_val = w;
    endcase
  end

  always_comb begin
    logic [31:0] o, b; o = WBC ? dd1 : dmem_rdata; b = lq_data[lq_h];
    amo_cand = !flush && rob_n >= 1 && rb_amo[rob_h] && !rb_done[rob_h] && lq_n >= 1 && lq_amo[lq_h] && lq_av[lq_h] && !amo_block;
    amo_go = amo_cand && !sb_v && dh1 && dh1w && dr1 <= now && !bus_conf(lq_addr[lq_h]) && !(WBC && gm_wait(lq_addr[lq_h]));
    amo_wr = 1; amo_rd = o; amo_new = b;
    case (lq_aop[lq_h])
      5'b00010: amo_wr = 0;
      5'b00011: begin amo_wr = resv_v && resv_a[31:2]==lq_addr[lq_h][31:2]; amo_rd = amo_wr ? 32'd0 : 32'd1; end
      5'b00001: amo_new = b;
      5'b00000: amo_new = o + b;
      5'b00100: amo_new = o ^ b;
      5'b01100: amo_new = o & b;
      5'b01000: amo_new = o | b;
      5'b10000: amo_new = ($signed(o) < $signed(b)) ? o : b;
      5'b10100: amo_new = ($signed(o) > $signed(b)) ? o : b;
      5'b11000: amo_new = (o < b) ? o : b;
      default:  amo_new = (o > b) ? o : b;
    endcase
  end

  // ======================= ОТСТАВКА =======================
  logic          cm [0:W-1]; logic [RW-1:0] ch [0:W-1];
  logic [2:0]    nc, nm; logic do_st; logic [LW-1:0] sidx; logic [RW-1:0] fh;
  logic [PW-1:0] arat_n [0:31]; logic [NP-1:0] used_n, freed;
  logic [31:0]   aras_n [0:7]; logic [2:0] aras_tp_n;
  // ---- CSR у головы ROB ----
  logic        trap_go, csr_go, mret_go, sret_go, irq_take, irq_s, trap_s; logic [31:0] trap_cause, trap_tval, irq_cause;
  logic [31:0] cr_ir, cr_old, cr_new, cr_src; logic [11:0] cr_a; logic cr_wr, cr_ok, cr_csr;
  wire  [31:0] mip_v = {20'd0, 1'b0, 1'b0, cs_seip, 1'b0, irq_timer, 1'b0, cs_stip, 1'b0, irq_soft, 1'b0, cs_ssip, 1'b0};
  wire  [31:0] mie_v = {20'd0, cs_meie, 1'b0, cs_seie, 1'b0, cs_mtie, 1'b0, cs_stie, 1'b0, cs_msie, 1'b0, cs_ssie, 1'b0};
  wire  [31:0] mst_v = {9'd0, cs_tsr, cs_tw, cs_tvm, cs_mxr, cs_sum, cs_mprv, 4'd0, cs_mpp, 2'd0, cs_spp,
                        cs_mpie, 1'b0, cs_spie, 1'b0, cs_mie, 1'b0, cs_sie, 1'b0};
  localparam logic [31:0] SST_M = 32'h000C0122;   // видимое через sstatus: SIE SPIE SPP SUM MXR
  function automatic logic [31:0] pick_irq(input logic [31:0] x);   // приоритет MEI MSI MTI SEI SSI STI
    return x[11] ? 32'd11 : x[3] ? 32'd3 : x[7] ? 32'd7 : x[9] ? 32'd9 : x[1] ? 32'd1 : 32'd5;
  endfunction
  always_comb begin
    logic [31:0] pend, mp, sp; logic m_en, s_en;
    cr_ir = rb_tval[rob_h]; cr_a = cr_ir[31:20];
    cr_src = cr_ir[14] ? {27'd0, cr_ir[19:15]} : prf[rb_p1[rob_h]];
    cr_wr = cr_ir[13:12] == 2'b01 || cr_ir[19:15] != 5'd0;
    cr_csr = cr_ir[14:12] != 3'b000;
    cr_ok = 1; cr_old = 0;
    case (cr_a)
      12'h300: cr_old = mst_v;
      12'h310: cr_old = 0;                                                     // mstatush
      12'h301: cr_old = 32'h40141101;                                          // misa: RV32 I M A S U
      12'h302: cr_old = cs_medeleg;
      12'h303: cr_old = cs_mideleg;
      12'h304: cr_old = mie_v;
      12'h305: cr_old = cs_mtvec;
      12'h306: cr_old = {29'd0, cs_mcen};
      12'h340: cr_old = cs_mscratch;
      12'h341: cr_old = cs_mepc;
      12'h342: cr_old = cs_mcause;
      12'h343: cr_old = cs_mtval;
      12'h344: cr_old = mip_v;
      12'h100: cr_old = mst_v & SST_M;
      12'h104: cr_old = mie_v & cs_mideleg;
      12'h105: cr_old = cs_stvec;
      12'h106: cr_old = {29'd0, cs_scen};
      12'h140: cr_old = cs_sscratch;
      12'h141: cr_old = cs_sepc;
      12'h142: cr_old = cs_scause;
      12'h143: cr_old = cs_stval;
      12'h144: cr_old = mip_v & cs_mideleg;
      12'h180: begin cr_old = cs_satp; if (cs_priv == 2'd1 && cs_tvm) cr_ok = 0; end
      12'hF11, 12'hF12, 12'hF13, 12'hF15: cr_old = 0;
      12'hF14: cr_old = HARTID;
      12'hB00: cr_old = cs_mcycle[31:0];
      12'hB80: cr_old = cs_mcycle[63:32];
      12'hB02: cr_old = cs_minstret[31:0];
      12'hB82: cr_old = cs_minstret[63:32];
      12'hC00, 12'hC01, 12'hC02, 12'hC80, 12'hC81, 12'hC82: begin
        cr_old = cr_a[1] ? (cr_a[7] ? cs_minstret[63:32] : cs_minstret[31:0]) : (cr_a[7] ? cs_mcycle[63:32] : cs_mcycle[31:0]);
        if (cs_priv != 2'd3 && !cs_mcen[cr_a[1:0]]) cr_ok = 0;
        if (cs_priv == 2'd0 && !cs_scen[cr_a[1:0]]) cr_ok = 0;
      end
      12'h320: cr_old = 0;                                                     // mcountinhibit
      12'h7A0: cr_old = 1;                                                     // tselect: триггеров отладки нет (жёстко)
      default: cr_ok = 0;
    endcase
    if (cr_wr && cr_a[11:10] == 2'b11) cr_ok = 0;                             // запись в регистр только для чтения
    if (cr_a[9:8] > cs_priv) cr_ok = 0;                                       // регистр старшего режима
    // системные команды без CSR
    if (!cr_csr) begin
      if (cr_ir == 32'h30200073)      cr_ok = cs_priv == 2'd3;                                    // mret
      else if (cr_ir == 32'h10200073) cr_ok = cs_priv == 2'd3 || (cs_priv == 2'd1 && !cs_tsr);    // sret
      else if (cr_ir == 32'h10500073) cr_ok = cs_priv == 2'd3 || !cs_tw;                          // wfi
      else                            cr_ok = cs_priv == 2'd3 || (cs_priv == 2'd1 && !cs_tvm);    // sfence.vma
    end
    cr_new = cr_ir[13:12] == 2'b01 ? cr_src : cr_ir[13:12] == 2'b10 ? (cr_old | cr_src) : (cr_old & ~cr_src);
    // прерывания: делегированные — в S, если сейчас не M и S разрешён
    pend = mip_v & mie_v; mp = pend & ~cs_mideleg; sp = pend & cs_mideleg;
    m_en = cs_priv != 2'd3 || cs_mie; s_en = cs_priv == 2'd0 || (cs_priv == 2'd1 && cs_sie);
    irq_s = !(m_en && mp != 0) && s_en && sp != 0;
    irq_cause = 32'h80000000 | pick_irq(irq_s ? sp : mp);
    irq_take = ((m_en && mp != 0) || irq_s) && rob_n != 0 && !rb_amo[rob_h];
  end
  always_comb begin
    logic ok; int nst, nmem;
    ok = 1; nst = 0; nmem = 0; nc = 0; nm = 0; flush = 0; flush_pc = 0; do_st = 0; sidx = lq_h; fh = rob_h;
    tlb_flush = 0; trap_go = 0; csr_go = 0; mret_go = 0; sret_go = 0; trap_s = 0; trap_cause = 0; trap_tval = 0; ic_inv = 0;
    for (int i=0;i<32;i++) arat_n[i] = arat[i];
    for (int i=0;i<8;i++) aras_n[i] = aras[i];
    aras_tp_n = aras_tp; freed = '0;
    for (int k=0;k<W;k++) begin
      ch[k] = rob_h + RW'(k);
      cm[k] = 0;
      // за ветвлением, ошибку которого откатываем в этом такте, — неверный путь: не отставлять
      if (rq_v && age_of(ch[k]) > age_of(rq_rob)) ok = 0;
      if (ok && k == 0 && irq_take) begin
        // прерывание: берём перед головой ROB, она выполнится после возврата
        trap_go = 1; trap_cause = irq_cause; trap_s = irq_s;
        flush = 1; fh = ch[0]; flush_pc = irq_s ? cs_stvec : cs_mtvec; ok = 0;
      end else if (ok && RW'(k) < rob_n && (rb_exc[ch[k]] || rb_sys[ch[k]])) begin
        // исключения и системные команды — только у головы ROB, по одной
        if (k == 0) begin
          flush = 1; fh = ch[0];
          if (rb_exc[ch[0]] || !cr_ok) begin
            trap_go = 1; trap_cause = rb_exc[ch[0]] ? {28'd0, rb_cause[ch[0]]} : 32'd2;
            if (rb_exc[ch[0]] && rb_cause[ch[0]] == 4'd11) trap_cause = 32'd8 + {30'd0, cs_priv};   // ecall из U/S/M
            trap_tval = rb_tval[ch[0]];
            trap_s = cs_priv != 2'd3 && cs_medeleg[trap_cause[4:0]];
            flush_pc = trap_s ? cs_stvec : cs_mtvec;
          end else begin
            cm[0] = 1; nc = 1;
            if (rb_tval[ch[0]] == 32'h30200073) begin mret_go = 1; flush_pc = cs_mepc; end
            else if (rb_tval[ch[0]] == 32'h10200073) begin sret_go = 1; flush_pc = cs_sepc; end
            else begin csr_go = cr_csr; flush_pc = rb_pc[ch[0]] + 32'd4; end
            tlb_flush = (!cr_csr && cr_ir[31:25] == 7'b0001001) || (cr_csr && cr_wr && cr_a == 12'h180);
            if (rb_we[ch[0]]) begin arat_n[rb_rd[ch[0]]] = rb_pd[ch[0]]; freed[rb_stale[ch[0]]] = 1'b1; end
          end
        end
        ok = 0;
      end else if (ok && RW'(k) < rob_n && rb_rp[ch[k]]) begin
        // загрузка прочитала устаревшие данные: сброс и повтор с неё самой
        flush = 1; fh = ch[k]; flush_pc = rb_pc[ch[k]]; ok = 0;
      end else if (ok && RW'(k) < rob_n && rb_done[ch[k]] && !(rb_st[ch[k]] && (nst >= 1 || bus_conf(lq_addr[lq_h + LW'(nmem)]) || (WBC && cacheable(lq_addr[lq_h + LW'(nmem)]) && gm_wait(lq_addr[lq_h + LW'(nmem)]))))) begin
        cm[k] = 1; nc = nc + 1'b1;
        if (rb_st[ch[k]]) begin do_st = 1; sidx = lq_h + LW'(nmem); nst++; end
        if (rb_mem[ch[k]]) begin nmem++; nm = nm + 1'b1; end
        if (rb_we[ch[k]]) begin arat_n[rb_rd[ch[k]]] = rb_pd[ch[k]]; freed[rb_stale[ch[k]]] = 1'b1; end
        if (rb_ret[ch[k]]) aras_tp_n = aras_tp_n - 1'b1;
        if (rb_call[ch[k]]) begin aras_tp_n = aras_tp_n + 1'b1; aras_n[aras_tp_n] = rb_pc[ch[k]] + 32'd4; end
        if (rb_fii[ch[k]]) ic_inv = 1;
        if (rb_misp[ch[k]] || rb_fi[ch[k]]) begin
          flush = 1; fh = ch[k]; flush_pc = rb_fi[ch[k]] ? rb_pc[ch[k]] + 32'd4 : rb_npc[ch[k]]; ok = 0;
        end
      end else ok = 0;
    end
    used_n = '0; for (int i=0;i<32;i++) used_n[arat_n[i]] = 1'b1;
    retire_cnt = nc;
  end

  always_comb begin
    logic [1:0] o; o = lq_addr[sidx][1:0];
    if (amo_go) begin
      st_a = {lq_addr[lq_h][31:2], 2'b00}; st_d = amo_new; st_strb = amo_wr ? 4'b1111 : 4'b0000;
    end else begin
      st_a = {lq_addr[sidx][31:2], 2'b00};
      st_d = lq_f3[sidx][1:0]==2'd0 ? {4{lq_data[sidx][7:0]}} : lq_f3[sidx][1:0]==2'd1 ? {2{lq_data[sidx][15:0]}} : lq_data[sidx];
      st_strb = !do_st ? 4'b0 : lq_f3[sidx][1:0]==2'd0 ? (4'b0001 << o) : lq_f3[sidx][1:0]==2'd1 ? (o[1] ? 4'b1100 : 4'b0011) : 4'b1111;
    end
    // в память напрямую — только устройства (с обратной записью кэшируемое пишется лишь в L1D)
    su_v = (do_st || (amo_go && amo_wr)) && cacheable(st_a) && st_strb != 4'd0;
    su_a = st_a;
    if (amo_cand && (!dh1 || (WBC && !dh1w))) begin df1v = 1; df1a = lq_addr[lq_h]; end
    else if (amo_go && amo_wr) begin df1v = 1; df1a = lq_addr[lq_h]; end
    else begin df1v = do_st; df1a = lq_addr[sidx]; end
    df1t = now + (l2_hit[2] ? L2_LAT : MEM_LAT);
`ifdef SYNTHESIS
    l2_qa = {32'd0, pcp, 32'd0};
    l2_qv = {1'b0, !ic_h && f_trok && !f_fault, 1'b0};
`else
    l2_qa = {df1a, pcp, lq_addr[li_e]};
    l2_qv = {df1v, !ic_h && f_trok && !f_fault, li_v && !dh0};
`endif
  end

  always_comb begin
    for (int n=0;n<NA;n++) begin wv[n] = xv[n] && xs_we[n]; wp[n] = xs_pd[n]; wd[n] = xr[n]; end
    wv[NA]   = m_v[MUL_LAT-1] && m_we[MUL_LAT-1]; wp[NA]   = m_pd[MUL_LAT-1]; wd[NA]   = m_res[MUL_LAT-1];
    wv[NA+1] = dv_busy && dv_ready && dv_we;     wp[NA+1] = dv_pd;            wd[NA+1] = dv_res;
    wv[NA+2] = ld_v && lq_we[ld_e];               wp[NA+2] = lq_pd[ld_e];      wd[NA+2] = ld_val;
    wv[NA+3] = amo_go && lq_we[lq_h];             wp[NA+3] = lq_pd[lq_h];      wd[NA+3] = amo_rd;
  end

  // снимки RAT: каждая контрольная точка выбирает свой слот диспетчеризации (W:1)
  always_ff @(posedge clk)
    if (!rst)
      for (int c=0;c<NCK;c++)
        for (int k=0;k<W;k++)
          if (k < nd && (dk[k].br | dk[k].jalr) && sck[k] == CW'(c))
            for (int i=0;i<32;i++) ck_rat[c][i*PW +: PW] <= rak[k*32 + i];

  // ======================= ТАКТ =======================
  always_ff @(posedge clk) begin
    if (rst) begin
      pcf <= RESET_PC; now <= 0; fq_h <= 0; fq_t <= 0; fq_n <= 0;
      rob_h <= 0; rob_t <= 0; rob_n <= 0; lq_h <= 0; lq_t <= 0; lq_n <= 0;
      dv_busy <= 0; resv_v <= 0;
      for (int i=0;i<MUL_LAT;i++) m_v[i] <= 0;
      for (int i=0;i<NQ;i++) iq_v[i] <= 0;
      for (int i=0;i<NA;i++) xs_v[i] <= 0;
      for (int i=0;i<(1<<BB);i++) btb_v[i] <= 0;
`ifndef SYNTHESIS
      // в железе таблицы предсказателя не сбрасываются (как SRAM): начальное содержимое лишь портит первые предсказания
      for (int i=0;i<(1<<PB);i++) pht[i] <= 2'b01;
      for (int i=0;i<(1<<CB);i++) begin bim[i] <= 2'b01; cho[i] <= 2'b01; end
`endif
`ifdef TAGE
      t_tick <= 0;
      for (int i=0;i<NT;i++) for (int j=0;j<(1<<TI);j++) begin t_v[i][j] <= 0; t_u[i][j] <= 0; end
`endif
      ghr <= 0; ras_tp <= 0; aras_tp <= 0; wtab <= '0; wt_tick <= 0; rq_v <= 0; fl_pend <= 0;
      cs_mie <= 0; cs_mpie <= 0; cs_mtie <= 0; cs_msie <= 0; cs_meie <= 0;
      cs_mtvec <= 0; cs_mepc <= 0; cs_mcause <= 0; cs_mtval <= 0; cs_mscratch <= 0; cs_mcycle <= 0; cs_minstret <= 0;
      cs_priv <= 2'd3; cs_mpp <= 0; cs_sie <= 0; cs_spie <= 0; cs_spp <= 0; cs_mprv <= 0; cs_sum <= 0; cs_mxr <= 0;
      cs_tvm <= 0; cs_tw <= 0; cs_tsr <= 0; cs_ssie <= 0; cs_stie <= 0; cs_seie <= 0; cs_ssip <= 0; cs_stip <= 0; cs_seip <= 0;
      cs_medeleg <= 0; cs_mideleg <= 0; cs_stvec <= 0; cs_sepc <= 0; cs_scause <= 0; cs_stval <= 0; cs_sscratch <= 0; cs_satp <= 0;
      cs_mcen <= 0; cs_scen <= 0;
      for (int i=0;i<NTLB;i++) tl_v[i] <= 0;
      tl_rr <= 0; pf_v <= 0; pw_st <= 0; pw_cnt <= 0; pw_a <= 0; pw_va <= 0; f_dead <= 0;
      for (int i=0;i<NCK;i++) ck_v[i] <= 0;
      for (int i=0;i<32;i++) begin rat[i] <= PW'(i); arat[i] <= PW'(i); end
      for (int i=0;i<NP;i++) begin prf[i] <= 0; freev[i] <= (i >= 32); end
      rdy <= '1; sb_v <= 0; sb_a <= 0; sb_d <= 0; sb_m <= 0;
    end else begin
      now <= now + 1;
      fl_pend <= 0;
      sb_v <= (WBC ? !cacheable(st_a) : 1'b1) && st_strb != 4'd0;
      sb_a <= st_a; sb_d <= st_d; sb_m <= st_strb;
`ifdef TAGE
      t_tick <= t_tick + 1'b1;
      if (&t_tick) for (int i=0;i<NT;i++) for (int j=0;j<(1<<TI);j++) t_u[i][j] <= 2'd0;
`endif
      // ---------- результаты ----------
      for (int k=0;k<NWB;k++) if (wv[k]) begin prf[wp[k]] <= wd[k]; rdy[wp[k]] <= 1'b1; end
      for (int n=0;n<NA;n++) if (xv[n]) begin
        rb_done[xs_rob[n]] <= 1; rb_tk[xs_rob[n]] <= xtk[n]; rb_npc[xs_rob[n]] <= xnpc[n];
        rb_misp[xs_rob[n]] <= 0;
        if (xtk[n] && xnpc[n][1]) begin rb_exc[xs_rob[n]] <= 1; rb_cause[xs_rob[n]] <= 4'd0; rb_tval[xs_rob[n]] <= xnpc[n]; end
        if ((xs_br[n] || xs_jalr[n]) && !xmis[n]) ck_v[xs_ck[n]] <= 0;   // ошибившееся — освободит откат
        iq_v[xs_q[n]] <= 0;
      end else if (xc[n]) begin
        // разбудили раньше, чем пришёл операнд: обратно в IQ, ждать настоящего пробуждения
        iq_iss[xs_q[n]] <= 0;
        if (!rdy[xs_p1[n]]) iq_r1[xs_q[n]] <= 0;
        if (!rdy[xs_p2[n]]) iq_r2[xs_q[n]] <= 0;
      end
      // выбор ALU: запись уходит из IQ в стадию исполнения; выбранное в такт отката и моложе него — не исполнять
      for (int n=0;n<NA;n++) begin
        xs_v[n] <= va[n] && !(rec && age_of(iq_rob[ia[n]]) > rec_age);
        xs_bimm[n] <= iq_bimm[ia[n]]; xs_br[n] <= iq_br[ia[n]]; xs_jal[n] <= iq_jal[ia[n]]; xs_jalr[n] <= iq_jalr[ia[n]];
        xs_we[n] <= iq_we[ia[n]]; xs_asrc[n] <= iq_asrc[ia[n]]; xs_alu[n] <= iq_alu[ia[n]]; xs_f3[n] <= iq_f3[ia[n]];
        xs_ck[n] <= iq_ck[ia[n]]; xs_imm[n] <= iq_imm[ia[n]]; xs_pc[n] <= iq_pc[ia[n]]; xs_pn[n] <= iq_pn[ia[n]];
        xs_p1[n] <= iq_p1[ia[n]]; xs_p2[n] <= iq_p2[ia[n]]; xs_pd[n] <= iq_pd[ia[n]]; xs_rob[n] <= iq_rob[ia[n]];
        xs_q[n] <= ia[n];
        if (va[n]) iq_iss[ia[n]] <= 1;
      end
      if (m_v[MUL_LAT-1]) rb_done[m_rob[MUL_LAT-1]] <= 1;
      if (dv_busy && dv_ready) begin rb_done[dv_rob] <= 1; dv_busy <= 0; end
      if (li_v) begin lq_iss[li_e] <= 1; lq_rdy[li_e] <= li_rdy; end
      if (ld_v) begin rb_done[lq_rob[ld_e]] <= 1; lq_done[ld_e] <= 1; end
      if (ld_nack) lq_iss[ld_e] <= 0;
      if (amo_go) begin
        rb_done[lq_rob[lq_h]] <= 1;
        if (lq_aop[lq_h]==5'b00010) begin resv_v <= 1; resv_a <= lq_addr[lq_h]; end
        else if (lq_aop[lq_h]==5'b00011) resv_v <= 0;
      end
      if ((WBC ? (o_gm_v && o_gm_a[31:6]==resv_a[31:6]) : (snoop_we && snoop_addr[31:2]==resv_a[31:2])) && !(amo_go && lq_aop[lq_h]==5'b00010)) resv_v <= 0;
      for (int i=0;i<NQ;i++) begin
        if (wk(iq_p1[i]) || (iq_cls[i]==C_ALU && sw(iq_p1[i]))) iq_r1[i] <= 1;
        if (wk(iq_p2[i]) || (iq_cls[i]==C_ALU && sw(iq_p2[i]))) iq_r2[i] <= 1;
        iq_age[i] <= age_of(iq_rob[i]);
      end
      for (int i=MUL_LAT-1;i>0;i--) begin m_v[i] <= m_v[i-1]; m_we[i] <= m_we[i-1]; m_pd[i] <= m_pd[i-1]; m_rob[i] <= m_rob[i-1]; m_res[i] <= m_res[i-1]; end
      m_v[0] <= 0;
      if (vm && !(rec && age_of(iq_rob[im]) > rec_age)) begin
        iq_v[im] <= 0;
        if (!iq_f3[im][2]) begin m_v[0] <= 1; m_we[0] <= iq_we[im]; m_pd[0] <= iq_pd[im]; m_rob[0] <= iq_rob[im]; m_res[0] <= md_res; end
        else begin dv_busy <= 1; dv_we <= iq_we[im]; dv_pd <= iq_pd[im]; dv_rob <= iq_rob[im]; end
      end
      // промах TLB: операция остаётся в IQ, пока обход не заполнит TLB
      for (int n=0;n<NG;n++) if (vg[n] && !d_wait[n]) begin
        iq_v[ig[n]] <= 0;
        begin
          logic [31:0] ea; ea = d_ea[n];
          if ((iq_f3[ig[n]][1:0] == 2'd2 && ea[1:0] != 2'd0) || (iq_f3[ig[n]][1:0] == 2'd1 && ea[0])) begin
            // невыровненный доступ — ловушка при отставке; в память не идёт
            rb_exc[iq_rob[ig[n]]] <= 1; rb_cause[iq_rob[ig[n]]] <= iq_st[ig[n]] ? 4'd6 : 4'd4; rb_tval[iq_rob[ig[n]]] <= ea;
          end else if (d_flt[n]) begin
            // ошибка страницы: 13 — чтение, 15 — запись/AMO
            rb_exc[iq_rob[ig[n]]] <= 1; rb_cause[iq_rob[ig[n]]] <= d_wr[n] ? 4'd15 : 4'd13; rb_tval[iq_rob[ig[n]]] <= ea;
          end else lq_av[iq_lq[ig[n]]] <= 1;
        end
        lq_addr[iq_lq[ig[n]]] <= d_pa[n]; lq_data[iq_lq[ig[n]]] <= prf[iq_p2[ig[n]]];
        if (iq_st[ig[n]] && !lq_amo[iq_lq[ig[n]]]) begin
          logic [31:0] sa; logic [LW-1:0] p; logic [RW-1:0] sage;
          rb_done[iq_rob[ig[n]]] <= 1;
          // адрес сохранения стал известен: младшие загрузки, уже прочитавшие это слово, — на повтор
          sa = d_pa[n]; sage = age_of(iq_rob[ig[n]]);
          for (int i=0;i<NL;i++)
            if (lval[i] && !lq_st[i] && !lq_amo[i] && age_of(lq_rob[i]) > sage &&
                (lq_done[i] || (ld_v && ld_e == LW'(i))) && lq_addr[i][31:2] == sa[31:2]) rb_rp[lq_rob[i]] <= 1;
        end
      end

      // ---------- обход таблиц страниц ----------
      if (flush || tlb_flush) begin
        pw_st <= 0; pf_v <= 0;
        if (tlb_flush) for (int i=0;i<NTLB;i++) tl_v[i] <= 0;
      end else case (pw_st)
        2'd0: if (pw_req) begin
          pw_va <= pw_rva; pw_st <= 2'd1; pw_cnt <= PWLAT;
          pw_a <= {cs_satp[19:0], 12'd0} | {20'd0, pw_rva[31:22], 2'b00};
        end
        2'd1, 2'd2: if (pw_cnt != 0) pw_cnt <= pw_cnt - 1'b1; else begin
          logic [31:0] e; e = pw_word;
          if (!e[0] || (!e[1] && e[2])) begin pf_v <= 1; pf_vpn <= pw_va[31:12]; pw_st <= 0; end         // V=0 или W без R
          else if (e[1] || e[3]) begin                                                                  // лист
            if (pw_st == 2'd1 && e[19:10] != 10'd0) begin pf_v <= 1; pf_vpn <= pw_va[31:12]; end       // мегастраница не выровнена
            else begin
              tl_v[tl_rr] <= 1; tl_mega[tl_rr] <= pw_st == 2'd1; tl_vpn[tl_rr] <= pw_va[31:12];
              tl_ppn[tl_rr] <= e[29:10]; tl_p[tl_rr] <= e[7:0]; tl_rr <= tl_rr + 1'b1;
            end
            pw_st <= 0;
          end else if (pw_st == 2'd1) begin                                                             // указатель на уровень 0
            pw_a <= {e[29:10], 12'd0} | {20'd0, pw_va[21:12], 2'b00}; pw_st <= 2'd2; pw_cnt <= PWLAT;
          end else begin pf_v <= 1; pf_vpn <= pw_va[31:12]; pw_st <= 0; end                             // указатель на уровне 0
        end
        default: pw_st <= 0;
      endcase

      // ---------- машинный режим ----------
      cs_mcycle <= cs_mcycle + 1; cs_minstret <= cs_minstret + 64'(nc);
      if (csr_go) begin
        if (rb_we[rob_h]) prf[rb_pd[rob_h]] <= cr_old;
        if (cr_wr) case (cr_a)
          12'h300: begin
            cs_sie <= cr_new[1]; cs_mie <= cr_new[3]; cs_spie <= cr_new[5]; cs_mpie <= cr_new[7]; cs_spp <= cr_new[8];
            if (cr_new[12:11] != 2'b10) cs_mpp <= cr_new[12:11];
            cs_mprv <= cr_new[17]; cs_sum <= cr_new[18]; cs_mxr <= cr_new[19]; cs_tvm <= cr_new[20]; cs_tw <= cr_new[21]; cs_tsr <= cr_new[22];
          end
          12'h100: begin cs_sie <= cr_new[1]; cs_spie <= cr_new[5]; cs_spp <= cr_new[8]; cs_sum <= cr_new[18]; cs_mxr <= cr_new[19]; end
          12'h302: cs_medeleg <= cr_new & 32'h0000B3FF;
          12'h303: cs_mideleg <= cr_new & 32'h00000222;
          12'h304: begin cs_ssie <= cr_new[1]; cs_msie <= cr_new[3]; cs_stie <= cr_new[5]; cs_mtie <= cr_new[7]; cs_seie <= cr_new[9]; cs_meie <= cr_new[11]; end
          12'h344: begin cs_ssip <= cr_new[1]; cs_stip <= cr_new[5]; cs_seip <= cr_new[9]; end
          12'h306: cs_mcen <= cr_new[2:0];
          12'h104: begin if (cs_mideleg[1]) cs_ssie <= cr_new[1]; if (cs_mideleg[5]) cs_stie <= cr_new[5]; if (cs_mideleg[9]) cs_seie <= cr_new[9]; end
          12'h105: cs_stvec <= {cr_new[31:2], 2'b00};
          12'h106: cs_scen <= cr_new[2:0];
          12'h140: cs_sscratch <= cr_new;
          12'h141: cs_sepc <= {cr_new[31:2], 2'b00};
          12'h142: cs_scause <= cr_new;
          12'h143: cs_stval <= cr_new;
          12'h144: if (cs_mideleg[1]) cs_ssip <= cr_new[1];
          12'h180: cs_satp <= {cr_new[31], 9'd0, cr_new[21:0]};   // Sv32 или Bare; ASID не храним (TLB сбрасывается при записи)
          12'h305: cs_mtvec <= {cr_new[31:2], 2'b00};
          12'h340: cs_mscratch <= cr_new;
          12'h341: cs_mepc <= {cr_new[31:2], 2'b00};
          12'h342: cs_mcause <= cr_new;
          12'h343: cs_mtval <= cr_new;
          12'hB00: cs_mcycle[31:0] <= cr_new;
          12'hB80: cs_mcycle[63:32] <= cr_new;
          12'hB02: cs_minstret <= {cs_minstret[63:32], cr_new};   // запись подавляет собственный счёт
          12'hB82: cs_minstret <= {cr_new, cs_minstret[31:0]};
          default: ;
        endcase
      end
      if (mret_go) begin
        cs_mie <= cs_mpie; cs_mpie <= 1'b1; cs_priv <= cs_mpp; cs_mpp <= 2'd0; if (cs_mpp != 2'd3) cs_mprv <= 0;
      end
      if (sret_go) begin cs_sie <= cs_spie; cs_spie <= 1'b1; cs_priv <= {1'b0, cs_spp}; cs_spp <= 0; cs_mprv <= 0; end
      if (trap_go && trap_s) begin
        cs_sepc <= rb_pc[rob_h]; cs_scause <= trap_cause; cs_stval <= trap_tval;
        cs_spie <= cs_sie; cs_sie <= 1'b0; cs_spp <= cs_priv[0]; cs_priv <= 2'd1;
      end
      if (trap_go && !trap_s) begin
        cs_mepc <= rb_pc[rob_h]; cs_mcause <= trap_cause; cs_mtval <= trap_tval;
        cs_mpie <= cs_mie; cs_mie <= 1'b0; cs_mpp <= cs_priv; cs_priv <= 2'd3;
      end

      // ---------- отставка ----------
      for (int i=0;i<32;i++) arat[i] <= arat_n[i];
      rob_h <= rob_h + RW'(nc); lq_h <= lq_h + LW'(nm);
      for (int i=0;i<8;i++) aras[i] <= aras_n[i];
      aras_tp <= aras_tp_n;
      for (int k=0;k<W;k++) if (cm[k] && (rb_br[ch[k]] || rb_jal[ch[k]] || rb_jalr[ch[k]])) begin
        logic [RW-1:0] h; h = ch[k];
        if (rb_tk[h]) begin
          btb_v[rb_pc[h][BB+1:2]] <= 1; btb_tag[rb_pc[h][BB+1:2]] <= rb_pc[h][31:BB+2];
          btb_tgt[rb_pc[h][BB+1:2]] <= rb_npc[h];
          btb_k[rb_pc[h][BB+1:2]] <= rb_br[h] ? 3'd0 : rb_ret[h] ? 3'd3 : rb_call[h] ? 3'd4 : rb_jal[h] ? 3'd1 : 3'd2;
        end
`ifdef TAGE
        if (rb_br[h]) begin
          logic [CB-1:0] bi; logic pp, ap, t, al; int prov;
          logic [GH-1:0] g; logic [31:0] pc;
          g = rb_gh[h]; pc = rb_pc[h]; t = rb_tk[h]; bi = pc[CB+1:2];
          prov = -1; pp = bim[bi][1]; ap = pp;
          for (int i=0;i<NT;i++) if (thit(i, pc, g)) begin ap = pp; pp = t_ctr[i][tidx(i, pc, g)][2]; prov = i; end
          if (prov < 0) begin
            if (t && bim[bi] != 2'b11) bim[bi] <= bim[bi] + 1'b1;
            if (!t && bim[bi] != 2'b00) bim[bi] <= bim[bi] - 1'b1;
          end else begin
            logic [TI-1:0] pi; pi = tidx(prov, pc, g);
            if (t && t_ctr[prov][pi] != 3'd7) t_ctr[prov][pi] <= t_ctr[prov][pi] + 1'b1;
            if (!t && t_ctr[prov][pi] != 3'd0) t_ctr[prov][pi] <= t_ctr[prov][pi] - 1'b1;
            if (pp != ap) begin
              if (pp == t && t_u[prov][pi] != 2'd3) t_u[prov][pi] <= t_u[prov][pi] + 1'b1;
              if (pp != t && t_u[prov][pi] != 2'd0) t_u[prov][pi] <= t_u[prov][pi] - 1'b1;
            end
          end
          // ошибка — новая запись в таблице с более длинной историей
          if (pp != t && prov < NT-1) begin
            al = 0;
            for (int j=0;j<NT;j++) if (j > prov && !al && t_u[j][tidx(j, pc, g)] == 2'd0) begin
              al = 1;
              t_v[j][tidx(j, pc, g)] <= 1; t_tag[j][tidx(j, pc, g)] <= ttag(j, pc, g);
              t_ctr[j][tidx(j, pc, g)] <= t ? 3'd4 : 3'd3; t_u[j][tidx(j, pc, g)] <= 2'd0;
            end
            if (!al) for (int j=0;j<NT;j++) if (j > prov && t_u[j][tidx(j, pc, g)] != 2'd0) t_u[j][tidx(j, pc, g)] <= t_u[j][tidx(j, pc, g)] - 1'b1;
          end
        end
`else
        if (rb_br[h]) begin
          logic [PB-1:0] gi; logic [CB-1:0] bi; logic gc, bc;
          gi = gidx(rb_pc[h], rb_gh[h]); bi = rb_pc[h][CB+1:2];
          gc = pht[gi][1] == rb_tk[h]; bc = bim[bi][1] == rb_tk[h];
          if (rb_tk[h] && pht[gi] != 2'b11) pht[gi] <= pht[gi] + 1'b1;
          if (!rb_tk[h] && pht[gi] != 2'b00) pht[gi] <= pht[gi] - 1'b1;
          if (rb_tk[h] && bim[bi] != 2'b11) bim[bi] <= bim[bi] + 1'b1;
          if (!rb_tk[h] && bim[bi] != 2'b00) bim[bi] <= bim[bi] - 1'b1;
          if (gc && !bc && cho[bi] != 2'b11) cho[bi] <= cho[bi] + 1'b1;
          if (bc && !gc && cho[bi] != 2'b00) cho[bi] <= cho[bi] - 1'b1;
        end
`endif
      end

      // ---------- диспетчеризация ----------
      for (int k=0;k<W;k++) if (k < nd) begin
        logic [RW-1:0] r; dec_t d; logic [$clog2(NQ)-1:0] q; logic [LW-1:0] l;
        d = dk[k]; r = rob_t + RW'(k); q = sq[k]; l = sl[k];
        rb_done[r] <= d.noiq; rb_we[r] <= d.we; rb_mem[r] <= d.ld | d.st | d.amo; rb_st[r] <= d.st;
        rb_amo[r] <= d.amo; rb_br[r] <= d.br; rb_jal[r] <= d.jal; rb_jalr[r] <= d.jalr; rb_fi[r] <= d.fencei; rb_fii[r] <= d.fii;
        rb_misp[r] <= 0; rb_rp[r] <= 0; rb_tk[r] <= 0; rb_npc[r] <= dpn[k];
        rb_pc[r] <= dpc[k]; rb_rd[r] <= d.rd; rb_pd[r] <= spd[k]; rb_stale[r] <= sst[k];
        rb_gh[r] <= dgh[k]; rb_rtp[r] <= drtp[k];
        rb_sys[r] <= d.sys; rb_exc[r] <= d.exc; rb_cause[r] <= d.ecode; rb_tval[r] <= (d.sys || d.ecode == 4'd2) ? dir[k] : d.ecode == 4'd12 ? dpc[k] : 32'd0; rb_p1[r] <= sp1[k];
        rb_call[r] <= (d.jal | d.jalr) && (d.rd == 5'd1 || d.rd == 5'd5);
        rb_ret[r]  <= d.jalr && d.rd == 5'd0 && (d.rs1 == 5'd1 || d.rs1 == 5'd5);
        if (d.we) begin rat[d.rd] <= spd[k]; rdy[spd[k]] <= 1'b0; freev[spd[k]] <= 1'b0; end
        if (d.br | d.jalr) begin
          ck_v[sck[k]] <= 1; ck_rob[sck[k]] <= r;
        end
        if (!d.noiq) begin
          iq_v[q] <= 1; iq_iss[q] <= 0; iq_cls[q] <= (d.ld | d.st | d.amo) ? C_MEM : d.md ? C_MD : C_ALU;
          iq_alu[q] <= d.alu; iq_asrc[q] <= d.asrc; iq_bimm[q] <= d.bimm; iq_f3[q] <= d.f3;
          iq_imm[q] <= d.imm; iq_pc[q] <= dpc[k]; iq_pn[q] <= dpn[k];
          iq_br[q] <= d.br; iq_jal[q] <= d.jal; iq_jalr[q] <= d.jalr; iq_st[q] <= d.st | d.amo;
          iq_p1[q] <= sp1[k]; iq_p2[q] <= sp2[k]; iq_r1[q] <= sr1[k]; iq_r2[q] <= sr2[k];
          iq_pd[q] <= spd[k]; iq_we[q] <= d.we; iq_rob[q] <= r; iq_age[q] <= age_of(r); iq_lq[q] <= l; iq_ck[q] <= sck[k];
        end
        if (d.ld | d.st | d.amo) begin
          lq_amo[l] <= d.amo; lq_aop[l] <= d.aop;
          lq_wt[l] <= wtab[dpc[k][9:2]]; lq_st[l] <= d.st; lq_av[l] <= 0; lq_done[l] <= 0; lq_iss[l] <= 0; lq_we[l] <= d.we;
          lq_f3[l] <= d.f3; lq_pd[l] <= spd[k]; lq_rob[l] <= r;
        end
      end
      rob_t <= rob_t + RW'(nd);
      rob_n <= rob_n + (RW+1)'(nd) - (RW+1)'(nc);
      lq_t  <= lq_t + LW'(nmem_nd);
      lq_n  <= lq_n + (LW+1)'(nmem_nd) - (LW+1)'(nm);
      for (int i=0;i<NP;i++) if (freed[i]) freev[i] <= 1'b1;

      // ---------- выборка ----------
      begin
        logic [FW:0] pop, push;
        pop = dec_redir ? fq_n : (FW+1)'(nd);
        push = 0;
        if (dec_redir) begin
          pcf <= dec_tgt; ghr <= dec_gh; f_dead <= 0;
        end else if (fetch_ok && f_fault) begin
          // ошибка страницы: одна запись-ловушка, дальше выборка стоит до перенаправления
          fq_pc[fq_t] <= pcf; fq_ir[fq_t] <= 32'd0; fq_pf[fq_t] <= 1; fq_pn[fq_t] <= pcf + 32'd4;
          fq_gh[fq_t] <= ghr; fq_rtp[fq_t] <= ras_tp;
          push = 1; f_dead <= 1;
        end else if (fetch_ok) begin
          for (int k=0;k<W;k++) if (k < f_cnt) begin
            fq_pf[fq_t + FW'(k)] <= 0;
            fq_pc[fq_t + FW'(k)] <= pcf + 32'(4*k); fq_ir[fq_t + FW'(k)] <= fw[k*32 +: 32];
            fq_pn[fq_t + FW'(k)] <= f_pn[k]; fq_gh[fq_t + FW'(k)] <= f_gh[k]; fq_rtp[fq_t + FW'(k)] <= ras_tp;
          end
          push = (FW+1)'(f_cnt);
          pcf <= f_next; ghr <= ghr_n;
          if (f_rk == 3'd4) begin ras_tp <= ras_tp + 1'b1; ras[ras_tp + 1'b1] <= f_rpc + 32'd4; end
          else if (f_rk == 3'd3) ras_tp <= ras_tp - 1'b1;
        end
        if (dec_redir) begin fq_h <= 0; fq_t <= 0; fq_n <= 0; end
        else begin fq_h <= fq_h + FW'(pop); fq_t <= fq_t + FW'(push); fq_n <= fq_n + push - pop; end
      end

      // ---------- раннее восстановление ----------
      // запомнить найденную ошибку, если она старше той, что откатывается сейчас
      if (det && !flush && (!rec || age_of(det_rob) < rec_age)) begin
        rq_v <= 1; rq_rob <= det_rob; rq_ck <= det_ck; rq_npc <= det_npc; rq_tk <= det_tk; rq_br <= det_br;
      end else rq_v <= 0;
      if (rec) begin
        pcf <= rec_npc; f_dead <= 0;
        fq_h <= 0; fq_t <= 0; fq_n <= 0;
        ghr <= rec_br ? {rb_gh[rec_rob][GH-2:0], rec_tk} : rb_gh[rec_rob];
        ras_tp <= rb_rtp[rec_rob] + (rb_call[rec_rob] ? 3'd1 : rb_ret[rec_rob] ? 3'd7 : 3'd0);
        if (rb_call[rec_rob]) ras[rb_rtp[rec_rob] + 3'd1] <= rb_pc[rec_rob] + 32'd4;
        rob_t <= rec_rob + 1'b1;
        rob_n <= {1'b0, rec_age} + 1'b1 - (RW+1)'(nc);
        lq_t  <= lq_h + LW'(rec_lqn);
        lq_n  <= rec_lqn - (LW+1)'(nm);
        for (int i=0;i<32;i++) rat[i] <= ck_rat[rec_ck][i*PW +: PW];
        for (int i=0;i<NP;i++) if (rec_free[i]) freev[i] <= 1'b1;
        for (int i=0;i<NQ;i++) if (iq_v[i] && age_of(iq_rob[i]) > rec_age) iq_v[i] <= 0;
        for (int i=0;i<NCK;i++) if (ck_v[i] && age_of(ck_rob[i]) > rec_age) ck_v[i] <= 0;
        ck_v[rec_ck] <= 0;
        for (int i=0;i<MUL_LAT;i++) if (m_v[i] && age_of(m_rob[i]) > rec_age) m_v[i] <= 0;
        if (dv_busy && age_of(dv_rob) > rec_age) dv_busy <= 0;
      end

      // ---------- таблица «осторожных» загрузок ----------
      wt_tick <= wt_tick + 1'b1;
      if (&wt_tick) wtab <= '0;
      if (flush && rb_rp[fh]) wtab[rb_pc[fh][9:2]] <= 1'b1;

      // ---------- полный сброс (fence, повтор загрузки) — перекрывает всё ----------
      if (flush) begin
        pcf <= flush_pc; f_dead <= 0;
        ghr <= rb_br[fh] ? {rb_gh[fh][GH-2:0], rb_tk[fh]} : rb_gh[fh];
        for (int i=0;i<8;i++) ras[i] <= aras_n[i];
        ras_tp <= aras_tp_n;
        fq_h <= 0; fq_t <= 0; fq_n <= 0;
        rob_t <= rob_h + RW'(nc); rob_n <= 0;
        lq_t <= lq_h + LW'(nm); lq_n <= 0;
        for (int i=0;i<NQ;i++) iq_v[i] <= 0;
        for (int i=0;i<MUL_LAT;i++) m_v[i] <= 0;
        dv_busy <= 0;
        for (int i=0;i<NCK;i++) ck_v[i] <= 0;
        fl_pend <= 1;                   // RAT и свободные регистры — в следующем такте, из уже записанного arat
      end
      if (fl_pend) begin
        for (int i=0;i<32;i++) rat[i] <= arat[i];
        freev <= ~used_a;
        rdy <= '1;
      end
    end
  end


`ifdef VMDBG
  always @(posedge clk) if (!rst) begin
    if (trap_go || mret_go || sret_go || tlb_flush) $display("t=%0d pc=%h trap=%0d cause=%h tval=%h s=%0d mret=%0d sret=%0d tlbfl=%0d priv=%0d satp=%h", now, rb_pc[rob_h], trap_go, trap_cause, trap_tval, trap_s, mret_go, sret_go, tlb_flush, cs_priv, cs_satp);
    if (pw_st != 0 && pw_cnt == 0) $display("t=%0d walk st=%0d va=%h a=%h pte=%h m=%0d", now, pw_st, pw_va, pw_a, pw_word, pw_m);
    for (int k=0;k<W;k++) if (cm[k] && rb_mem[ch[k]]) $display("t=%0d commit mem pc=%h", now, rb_pc[ch[k]]);
  end
`endif
`ifdef MESIDBG
  always @(posedge clk) if (!rst && HARTID == 1 && now > 250000 && now < 250040)
    $display("t=%0d h1 head ld=%0d av=%0d iss=%0d done=%0d rdy=%0d a=%h | li_v=%0d li_e=%0d lq_h=%0d dh0=%0d dl0_v=%0d dl1_v=%0d conf=%0d | ld_v=%0d nack=%0d ld_e=%0d dhc=%0d | o_gs=%0d %h o_gm=%0d %h amo=%0d fl=%0d",
      now, rb_mem[rob_h] && !rb_st[rob_h], lq_av[lq_h], lq_iss[lq_h], lq_done[lq_h], lq_rdy[lq_h], lq_addr[lq_h], li_v, li_e, lq_h, dh0, dl0_v, dl1_v, bus_conf(lq_addr[li_e]),
      ld_v, ld_nack, ld_e, dhc, o_gs_v, o_gs_a, o_gm_v, o_gm_a, rb_amo[rob_h], flush);
`endif
`ifndef SYNTHESIS
  // ---------- счётчики ----------
  longint zl_noaddr, zl_wait, zl_inflt, zl_miss, z_empty, z_ld, z_st, z_md, z_alu, z_br, z_oth, st_replay, st_cyc, st_br, st_misp, st_robfull, st_iqfull, st_lqfull, st_regfull, st_fqshort, st_icstall, st_ckfull, st_ret [0:W];
  always_ff @(posedge clk) if (rst) begin
    zl_noaddr<=0; zl_wait<=0; zl_inflt<=0; zl_miss<=0; z_empty<=0; z_ld<=0; z_st<=0; z_md<=0; z_alu<=0; z_br<=0; z_oth<=0; st_replay<=0; st_cyc<=0; st_br<=0; st_misp<=0; st_robfull<=0; st_iqfull<=0; st_lqfull<=0; st_regfull<=0; st_fqshort<=0; st_icstall<=0; st_ckfull<=0;
    for (int i=0;i<=W;i++) st_ret[i] <= 0;
  end else begin
    int nb; nb = 0;
    for (int k=0;k<W;k++) if (cm[k] && (rb_br[ch[k]] || rb_jalr[ch[k]])) nb++;
    st_cyc <= st_cyc + 1; st_br <= st_br + nb; st_misp <= st_misp + rec + (flush && !rb_rp[fh]); st_replay <= st_replay + (flush && rb_rp[fh]);
    st_ret[nc] <= st_ret[nc] + 1;
    if (nc == 0 && !flush) begin
      if (rob_n == 0) z_empty <= z_empty + 1;
      else if (rb_mem[rob_h] && !rb_st[rob_h]) begin
        z_ld <= z_ld + 1;
        if (!lq_av[lq_h]) zl_noaddr <= zl_noaddr + 1;
        else if (!lq_iss[lq_h]) zl_wait <= zl_wait + 1;
        else if (lq_rdy[lq_h] > now + 4) zl_miss <= zl_miss + 1;
        else zl_inflt <= zl_inflt + 1;
      end
      else if (rb_st[rob_h]) z_st <= z_st + 1;
      else if (rb_br[rob_h] || rb_jalr[rob_h]) z_br <= z_br + 1;
      else begin
        logic md; md = 0;
        for (int i=0;i<NQ;i++) if (iq_v[i] && iq_rob[i]==rob_h && iq_cls[i]==C_MD) md = 1;
        if (md || (dv_busy && dv_rob==rob_h)) z_md <= z_md + 1;
        else for (int i=0;i<MUL_LAT;i++) if (m_v[i] && m_rob[i]==rob_h) md = 1;
        if (md) z_md <= z_md + 1; else z_alu <= z_alu + 1;
      end
    end
    if (nd < W && !flush && !rec) begin
      if (fq_n < W) st_fqshort <= st_fqshort + 1;
      else if (rob_n + RW'(W) > ROBCAP) st_robfull <= st_robfull + 1;
      else if (iqfree < W) st_iqfull <= st_iqfull + 1;
      else if ((NL - lq_n) < W) st_lqfull <= st_lqfull + 1;
      else if (nfree < W) st_regfull <= st_regfull + 1;
      else st_ckfull <= st_ckfull + 1;
    end
    if (!ic_ok) st_icstall <= st_icstall + 1;
  end
  final begin
    $display("[hart %0d] тактов=%0d ветвлений=%0d ошибок предсказания=%0d (%.1f%%) | неполная выдача: выборка=%0d ROB=%0d IQ=%0d LSQ=%0d регистры=%0d прочее=%0d | I$ стоит=%0d",
      HARTID, st_cyc, st_br, st_misp, 100.0*st_misp/(st_br+1), st_fqshort, st_robfull, st_iqfull, st_lqfull, st_regfull, st_ckfull, st_icstall);
    $display("[hart %0d] повторов загрузок=%0d | 0 отставлено: ROB пуст=%0d загрузка=%0d (нет адреса=%0d ждёт порт=%0d в L1=%0d промах=%0d) сохранение=%0d ветвление=%0d mul/div=%0d alu=%0d", HARTID, st_replay, z_empty, z_ld, zl_noaddr, zl_wait, zl_inflt, zl_miss, z_st, z_br, z_md, z_alu);
    $write("[hart %0d] отставлено за такт:", HARTID);
    for (int i=0;i<=W;i++) $write(" %0d→%0d%%", i, 100*st_ret[i]/(st_cyc+1));
    $display("");
  end
`endif
endmodule
