// Итеративный делитель RV32M: 1 бит частного за такт, 32 такта.
// Работает с модулями операндов, знак частного/остатка восстанавливается на выходе.
// Деление на ноль и переполнение (-2^31 / -1) получаются по правилам RISC-V без отдельных веток.
module div_iter (
  input  logic        clk,
  input  logic        start,
  input  logic [31:0] a, b,
  input  logic [2:0]  f3,        // 4 div, 5 divu, 6 rem, 7 remu
  output logic        ready,
  output logic [31:0] res
);
  logic [31:0] q, d; logic [32:0] r; logic [5:0] n = 6'd0; logic nq, nr, rem;
  wire sg = !f3[0];
  always_ff @(posedge clk) begin
    if (start) begin
      q <= (sg && a[31]) ? -a : a; d <= (sg && b[31]) ? -b : b; r <= '0; n <= 6'd32;
      nq <= sg && (a[31] ^ b[31]) && b != 0; nr <= sg && a[31]; rem <= f3[1];
    end else if (n != 0) begin
      logic [32:0] t; t = {r[31:0], q[31]};
      if (t >= {1'b0, d}) begin r <= t - {1'b0, d}; q <= {q[30:0], 1'b1}; end
      else begin r <= t; q <= {q[30:0], 1'b0}; end
      n <= n - 1'b1;
    end
  end
  assign ready = (n == 0);
  assign res = rem ? (nr ? -r[31:0] : r[31:0]) : (nq ? -q : q);
endmodule
