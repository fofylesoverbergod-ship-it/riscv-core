// Обвязка для Linux: одно ядро core_ooo4, карта памяти как у платы virt.
//   0x80000000  ОЗУ 128 МБ (образ OpenSBI fw_payload грузится сюда, с него старт)
//   0x02000000  CLINT: msip +0, mtimecmp +0x4000, mtime +0xBFF8 (mtime = такты)
//   0x10000000  UART 16550 (только передача: THR пишется в консоль, LSR = 0x60 «пусто»)
// Остановка: строка «login:» в консоли или +max тактов. Образ — двоичный файл +bin=.
`timescale 1ns/1ps
module tb_linux;
  localparam MEMW = 32*1024*1024;                     // слов: 128 МБ
  logic clk = 0, rst = 1;
  always #5 clk = ~clk;
  logic [31:0] mem [0:MEMW-1];
  longint cyc = 0, inst = 0, maxc;
  `define MI(a) a[26:2]
  `define LINE(a) {mem[`MI(a)+25'd15], mem[`MI(a)+25'd14], mem[`MI(a)+25'd13], mem[`MI(a)+25'd12], mem[`MI(a)+25'd11], mem[`MI(a)+25'd10], mem[`MI(a)+25'd9], mem[`MI(a)+25'd8], mem[`MI(a)+25'd7], mem[`MI(a)+25'd6], mem[`MI(a)+25'd5], mem[`MI(a)+25'd4], mem[`MI(a)+25'd3], mem[`MI(a)+25'd2], mem[`MI(a)+25'd1], mem[`MI(a)]}

  logic [31:0] ia, ra, wa, wd, dla0, dla1, ila, wba, pwa, pqa, pq2a; logic [3:0] ws; logic [2:0] rc;
  logic ago, dv0, dv1, psh, psm, pmm, pim, wbv, pqp, pq2p; logic [511:0] psd, pmd, pid, wbd;
  logic [95:0] l2qa; logic [2:0] l2qv, l2h; logic [31:0] dmiss, imiss;
  l2_shared #(.NP(3)) l2(.clk(clk), .rst(rst), .qa(l2qa), .qv(l2qv), .hit(l2h));

  logic [63:0] mtcmp = 64'hFFFFFFFF_FFFFFFFF; logic msip = 0; logic [7:0] lcr = 0;
  wire mtip = 64'(cyc) >= mtcmp;          // без знака: mtimecmp = все единицы — «никогда»
  function automatic logic [31:0] rdmux(input logic [31:0] a);
    case (a)
      32'h0200BFF8: return cyc[31:0];
      32'h0200BFFC: return cyc[63:32];
      32'h02004000: return mtcmp[31:0];
      32'h02004004: return mtcmp[63:32];
      32'h02000000: return {31'd0, msip};
      32'h10000004: return 32'h00006000;          // LSR (смещение 5) = THRE|TEMT
      default:      return (a[31:28] == 4'h8) ? mem[`MI(a)] : 32'd0;
    endcase
  endfunction
  wire [31:0] rd = rdmux(ra);

  core_ooo4 #(.RESET_PC(32'h80000000), .HARTID(0)) c0(.clk(clk), .rst(rst),
    .imem_addr(ia), .imem_rdata({mem[`MI(ia)+25'd3], mem[`MI(ia)+25'd2], mem[`MI(ia)+25'd1], mem[`MI(ia)]}),
    .pw_addr(pwa), .pw_mem(mem[`MI(pwa)]),
    .dmem_raddr(ra), .dmem_rdata(rd), .dmem_waddr(wa), .dmem_wdata(wd), .dmem_wstrb(ws),
    .retire_cnt(rc), .snoop_we(1'b0), .snoop_addr(32'd0), .amo_block(1'b0), .amo_go(ago),
    .l2_qa(l2qa), .l2_qv(l2qv), .l2_hit(l2h), .stat_dmiss(dmiss), .stat_imiss(imiss),
    .irq_timer(mtip), .irq_soft(msip),
    .dl0_addr(dla0), .dl1_addr(dla1), .dl0_data(`LINE(dla0)), .dl1_data(`LINE(dla1)), .dl0_v(dv0), .dl1_v(dv1), .dl0_sh(1'b0),
    .o_gs_v(1'b0), .o_gs_a(32'd0), .o_gm_v(1'b0), .o_gm_a(32'd0), .o_if_a(32'd0),
    .ps_hit(psh), .ps_m(psm), .pm_m(pmm), .pi_m(pim), .ps_d(psd), .pm_d(pmd), .pi_d(pid),
    .wb_v(wbv), .wb_a(wba), .wb_d(wbd),
    .pq_addr(pqa), .o_pend(1'b0), .o_pq_a(32'd0), .pq_pend(pqp),
    .pq2_addr(pq2a), .o_pend2(1'b0), .o_pq2_a(32'd0), .pq2_pend(pq2p),
    .il_addr(ila), .il_data(`LINE(ila)));

  string bin; int fd, nb; byte tail [0:5]; longint beat;
  initial begin
    if (!$value$plusargs("bin=%s", bin)) begin $display("нет +bin"); $finish; end
    if (!$value$plusargs("max=%d", maxc)) maxc = 64'd2000000000;
    fd = $fopen(bin, "rb");
    if (fd == 0) begin $display("не открыть %s", bin); $finish; end
    nb = $fread(mem, fd);                         // читает слова старшим байтом вперёд — развернуть
    $fclose(fd);
    for (int i=0;i<(nb+3)/4;i++) mem[i] = {mem[i][7:0], mem[i][15:8], mem[i][23:16], mem[i][31:24]};
    $display("[tb] загружено %0d байт", nb);
    for (int i=0;i<6;i++) tail[i] = 0;
    beat = 0;
    repeat (3) @(posedge clk); rst = 0;
  end

  always @(posedge clk) if (!rst) begin
    if (wbv) for (int k=0;k<16;k++) mem[`MI(wba) + 25'(k)] <= wbd[k*32 +: 32];
  end
  always @(posedge clk) if (!rst) begin
    cyc++; inst += rc;
    if (ws != 0) begin
      if ({wa[31:2], 2'b00} == 32'h10000000 && ws[3]) lcr <= wd[31:24];          // LCR (смещение 3)
      if ({wa[31:2], 2'b00} == 32'h10000000 && ws[0] && !lcr[7]) begin           // THR, если не DLAB
        $write("%c", wd[7:0]); $fflush();
        for (int i=0;i<5;i++) tail[i] = tail[i+1];
        tail[5] = wd[7:0];
        if (tail[0] == "l" && tail[1] == "o" && tail[2] == "g" && tail[3] == "i" && tail[4] == "n" && tail[5] == ":") begin
          $display("\n[tb] приглашение входа: тактов=%0d команд=%0d IPC=%0.3f", cyc, inst, real'(inst)/real'(cyc));
          $finish;
        end
      end
      if (wa == 32'h02004000) mtcmp[31:0] <= wd;
      else if (wa == 32'h02004004) mtcmp[63:32] <= wd;
      else if (wa == 32'h02000000) msip <= wd[0];
      else if (wa[31:28] == 4'h8)
        for (int b=0;b<4;b++) if (ws[b]) mem[`MI(wa)][b*8 +: 8] <= wd[b*8 +: 8];
    end
    if (cyc - beat >= 64'd20000000) begin
      beat = cyc;
      $display("\n[tb] такт %0d: команд %0d (IPC %0.3f)", cyc, inst, real'(inst)/real'(cyc)); $fflush();
    end
    if (cyc >= maxc) begin $display("\n[tb] TIMEOUT тактов=%0d команд=%0d", cyc, inst); $finish; end
  end
endmodule
