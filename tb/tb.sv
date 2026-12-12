// Обвязка: общая память 1 МБ, 0x10000000 — tohost (итог), 0x10000004 — putchar, 0x10000008 — счётчик тактов.
// -DOOO: одно ядро core_ooo; -DDUO: два ядра core_ooo (hart 0 и 1) на общей памяти; иначе core_pipe.
`timescale 1ns/1ps
module tb;
  localparam MEMW = 262144;
  localparam TOHOST = 32'h10000000, PUTC = 32'h10000004, CYCLE = 32'h10000008;
  logic clk = 0, rst = 1;
  always #5 clk = ~clk;

  logic [31:0] mem [0:MEMW-1];
  longint cyc = 0;

// CLINT: 0x10000020/24 — mtime (= такты), 0x10000030+8*hart — mtimecmp (младшее/старшее слово)
  localparam MTIME = 32'h10000020, MTCMP = 32'h10000030;
`ifdef W4
  `define CORE core_ooo4
  `define LINE(a) {mem[a[19:2]+18'd15], mem[a[19:2]+18'd14], mem[a[19:2]+18'd13], mem[a[19:2]+18'd12], mem[a[19:2]+18'd11], mem[a[19:2]+18'd10], mem[a[19:2]+18'd9], mem[a[19:2]+18'd8], mem[a[19:2]+18'd7], mem[a[19:2]+18'd6], mem[a[19:2]+18'd5], mem[a[19:2]+18'd4], mem[a[19:2]+18'd3], mem[a[19:2]+18'd2], mem[a[19:2]+18'd1], mem[a[19:2]]}
  `define IRQ(c) , .irq_timer(mtip[c]), .irq_soft(1'b0), .dl0_addr(dla0[c]), .dl1_addr(dla1[c]), .dl0_data(psm[1-c] ? psd[1-c] : `LINE(dla0[c])), .dl1_data(pmm[1-c] ? pmd[1-c] : `LINE(dla1[c])), .il_addr(ila[c]), .il_data(pim[1-c] ? pid[1-c] : `LINE(ila[c])), .dl0_v(dv0[c]), .dl1_v(dv1[c]), .dl0_sh(psh[1-c]), .o_gs_v(dv0[1-c]), .o_gs_a(dla0[1-c]), .o_gm_v(dv1[1-c]), .o_gm_a(dla1[1-c]), .o_if_a(ila[1-c]), .ps_hit(psh[c]), .ps_m(psm[c]), .pm_m(pmm[c]), .pi_m(pim[c]), .ps_d(psd[c]), .pm_d(pmd[c]), .pi_d(pid[c]), .wb_v(wbv[c]), .wb_a(wba[c]), .wb_d(wbd[c]), .pq_addr(pqa[c]), .o_pend(pqp[1-c]), .o_pq_a(pqa[1-c]), .pq_pend(pqp[c]), .pq2_addr(pq2a[c]), .o_pend2(pq2p[1-c]), .o_pq2_a(pq2a[1-c]), .pq2_pend(pq2p[c]), .pw_addr(pwa[c]), .pw_mem(mem[pwa[c][19:2]])
  `define IMEM(a) {mem[a[19:2]+18'd3], mem[a[19:2]+18'd2], mem[a[19:2]+18'd1], mem[a[19:2]]}
`else
  `define CORE core_ooo
  `define IRQ(c)
  `define IMEM(a) {mem[a[19:2]+18'd1], mem[a[19:2]]}
`endif
`ifdef DUO
  localparam NC = 2;
`else
  localparam NC = 1;
`endif
  logic [31:0] ia [0:NC-1], ra [0:NC-1], wa [0:NC-1], wd [0:NC-1];
  logic [3:0]  ws [0:NC-1]; logic [2:0] rc [0:NC-1]; logic ago [0:NC-1];
  logic [NC*96-1:0] l2qa; logic [NC*3-1:0] l2qv, l2h; logic [31:0] dmiss [0:NC-1], imiss [0:NC-1];
  l2_shared #(.NP(NC*3)) l2(.clk(clk), .rst(rst), .qa(l2qa), .qv(l2qv), .hit(l2h));
  // чтение данных — прямое выражение, чтобы симулятор видел изменения памяти
  logic [63:0] mtcmp [0:1] = '{64'hFFFFFFFF_FFFFFFFF, 64'hFFFFFFFF_FFFFFFFF};
  logic mtip [0:1];
  logic [31:0] dla0 [0:1], dla1 [0:1], ila [0:1];
  // шина MESI между L1D двух ядер (у одиночного ядра сосед «пустой»)
  logic dv0 [0:1], dv1 [0:1], psh [0:1], psm [0:1], pmm [0:1], pim [0:1], wbv [0:1];
  logic [511:0] psd [0:1], pmd [0:1], pid [0:1], wbd [0:1]; logic [31:0] wba [0:1], pqa [0:1], pq2a [0:1], pwa [0:1]; logic pqp [0:1], pq2p [0:1];
`ifndef DUO
  assign dv0[1] = 0; assign dv1[1] = 0; assign psh[1] = 0; assign psm[1] = 0; assign pmm[1] = 0; assign pim[1] = 0;
  assign wbv[1] = 0; assign psd[1] = '0; assign pmd[1] = '0; assign pid[1] = '0; assign wbd[1] = '0; assign wba[1] = 0;
  assign dla0[1] = 0; assign dla1[1] = 0; assign ila[1] = 0; assign pqa[1] = 0; assign pqp[1] = 0; assign pq2a[1] = 0; assign pq2p[1] = 0; assign pwa[1] = 0;
`endif
  always_comb for (int c=0;c<2;c++) mtip[c] = cyc >= longint'(mtcmp[c]);
  function automatic logic [31:0] rdmux(input logic [31:0] a);
    case (a)
      CYCLE, MTIME: return cyc[31:0];
      MTIME + 4:    return cyc[63:32];
      MTCMP:        return mtcmp[0][31:0];
      MTCMP + 4:    return mtcmp[0][63:32];
      MTCMP + 8:    return mtcmp[1][31:0];
      MTCMP + 12:   return mtcmp[1][63:32];
      default:      return mem[a[19:2]];
    endcase
  endfunction
  wire [31:0] rd0 = rdmux(ra[0]);
`ifdef DUO
  wire [31:0] rd1 = rdmux(ra[1]);
`endif

`ifdef DUO
  // ядро 0 имеет приоритет на атомарных; ядро 1 ждёт, если ядро 0 пишет в этом такте
  `CORE #(.HARTID(0)) c0(.clk(clk), .rst(rst), .imem_addr(ia[0]), .imem_rdata(`IMEM(ia[0])),
    .dmem_raddr(ra[0]), .dmem_rdata(rd0), .dmem_waddr(wa[0]), .dmem_wdata(wd[0]), .dmem_wstrb(ws[0]),
    .retire_cnt(rc[0]), .snoop_we(ws[1]!=0), .snoop_addr(wa[1]), .amo_block(1'b0), .amo_go(ago[0]),
    .l2_qa(l2qa[95:0]), .l2_qv(l2qv[2:0]), .l2_hit(l2h[2:0]), .stat_dmiss(dmiss[0]), .stat_imiss(imiss[0]) `IRQ(0));
  `CORE #(.HARTID(1)) c1(.clk(clk), .rst(rst), .imem_addr(ia[1]), .imem_rdata(`IMEM(ia[1])),
    .dmem_raddr(ra[1]), .dmem_rdata(rd1), .dmem_waddr(wa[1]), .dmem_wdata(wd[1]), .dmem_wstrb(ws[1]),
    .retire_cnt(rc[1]), .snoop_we(ws[0]!=0), .snoop_addr(wa[0]), .amo_block(ws[0]!=0), .amo_go(ago[1]),
    .l2_qa(l2qa[191:96]), .l2_qv(l2qv[5:3]), .l2_hit(l2h[5:3]), .stat_dmiss(dmiss[1]), .stat_imiss(imiss[1]) `IRQ(1));
`elsif OOO
  `CORE c0(.clk(clk), .rst(rst), .imem_addr(ia[0]), .imem_rdata(`IMEM(ia[0])),
    .dmem_raddr(ra[0]), .dmem_rdata(rd0), .dmem_waddr(wa[0]), .dmem_wdata(wd[0]), .dmem_wstrb(ws[0]),
    .retire_cnt(rc[0]), .snoop_we(1'b0), .snoop_addr(32'd0), .amo_block(1'b0), .amo_go(ago[0]),
    .l2_qa(l2qa[95:0]), .l2_qv(l2qv[2:0]), .l2_hit(l2h[2:0]), .stat_dmiss(dmiss[0]), .stat_imiss(imiss[0]) `IRQ(0));
`else
  logic ret, re_; logic [31:0] rpc, da;
  core_pipe c0(.clk(clk), .rst(rst), .imem_addr(ia[0]), .imem_rdata(mem[ia[0][19:2]]),
    .dmem_addr(da), .dmem_wdata(wd[0]), .dmem_wstrb(ws[0]), .dmem_re(re_), .dmem_rdata(rd0),
    .retire(ret), .retire_pc(rpc));
  assign ra[0] = da; assign wa[0] = da; assign rc[0] = {2'b0, ret};
  assign l2qv = 0; assign dmiss[0] = 0; assign imiss[0] = 0;
`endif

  string hex; logic [7:0] b1 [0:8191]; int n1 = 0; longint inst [0:1] = '{0, 0}; longint maxc;
  initial begin
    if (!$value$plusargs("hex=%s", hex)) begin $display("нет +hex"); $finish; end
    if (!$value$plusargs("max=%d", maxc)) maxc = 2000000;
    for (int i=0;i<MEMW;i++) mem[i] = 32'h00000013;
    $readmemh(hex, mem);
    repeat (3) @(posedge clk); rst = 0;
  end

`ifdef W4
  always @(posedge clk) if (!rst) for (int c=0;c<NC;c++) begin
    if (wbv[c]) for (int k=0;k<16;k++) mem[wba[c][19:2] + 18'(k)] <= wbd[c][k*32 +: 32];
    if (dv0[c] && psm[1-c]) for (int k=0;k<16;k++) mem[dla0[c][19:2] + 18'(k)] <= psd[1-c][k*32 +: 32];
  end
`endif
  always @(posedge clk) if (!rst) begin
    cyc++;
    for (int c=0;c<NC;c++) begin
      inst[c] += rc[c];
      if (ws[c] != 0) begin
        if (wa[c] == TOHOST) begin
          if (wd[c] == 1) begin
            if (NC == 1) $display("PASS cycles=%0d instret=%0d IPC=%0.3f", cyc, inst[0], real'(inst[0])/real'(cyc));
            else $display("PASS cycles=%0d instret0=%0d instret1=%0d IPC0=%0.3f IPC1=%0.3f", cyc, inst[0], inst[1],
                          real'(inst[0])/real'(cyc), real'(inst[1])/real'(cyc));
            for (int k=0;k<NC;k++) $display("ядро %0d: промахов L1D=%0d L1I=%0d", k, dmiss[k], imiss[k]);
          end else $display("FAIL test=%0d cycles=%0d (hart %0d)", wd[c] >> 1, cyc, c);
          $finish;
        end else if (wa[c] == PUTC) begin
          $write("%c", wd[c][7:0]);
        end else if (wa[c] >= MTCMP && wa[c] < MTCMP + 16) begin
          if (wa[c][2]) mtcmp[wa[c][3]][63:32] <= wd[c]; else mtcmp[wa[c][3]][31:0] <= wd[c];
        end else if (wa[c] == PUTC + 32'd8) begin
          if (n1 < 8192) begin b1[n1] = wd[c][7:0]; n1++; end
        end else begin
          for (int b=0;b<4;b++) if (ws[c][b]) mem[wa[c][19:2]][b*8 +: 8] <= wd[c][b*8 +: 8];
        end
      end
    end
    if (cyc >= maxc) begin $display("TIMEOUT instret=%0d", inst[0]); $finish; end
  end
  // вывод ядра 1 печатаем целиком в конце, чтобы не перемешался с выводом ядра 0
  final if (n1) begin
    $display("\n----- вывод ядра 1 -----");
    for (int i=0;i<n1;i++) $write("%c", b1[i]);
  end
endmodule
