// Кэши как модель тегов и задержек. Данные лежат в общей памяти: функционально она всегда
// согласована. Кэш решает, СКОЛЬКО тактов стоит доступ: попадание в L1, промах в общий L2
// или промах в память. Для каждой строки хранится такт, когда она реально доедет (rdy),
// поэтому повторный промах в ту же строку ждёт ту же подгрузку (как MSHR).
// Когерентность: запись чужого ядра инвалидирует нашу копию строки (snoop, как в MESI);
// следующее чтение — промах с подгрузкой из L2.
module cache_tags #(parameter SETS = 64, WAYS = 8, LB = 6) (
  input  logic        clk, rst,
  // два порта поиска (комбинационно)
  input  logic [31:0] la0, output logic h0, output logic [31:0] r0,
  input  logic [31:0] la1, output logic h1, output logic [31:0] r1,
  // два порта заполнения: если строки нет — занять путь, строка доедет к такту fXt
  input  logic        f0v, input logic [31:0] f0a, input logic [31:0] f0t,
  input  logic        f1v, input logic [31:0] f1a, input logic [31:0] f1t,
  // инвалидация (snoop)
  input  logic        iv,  input logic [31:0] ia,
  output logic [31:0] misses, output logic [31:0] accesses_unused
);
  localparam SB = $clog2(SETS);
  logic                v   [0:SETS*WAYS-1];
  logic [31-LB-SB:0]   tg  [0:SETS*WAYS-1];
  logic [31:0]         rd  [0:SETS*WAYS-1];
  logic [$clog2(WAYS)-1:0] rr [0:SETS-1];
  assign accesses_unused = 0;

  function automatic logic [SB-1:0] set_of(input logic [31:0] a); return a[LB+SB-1:LB]; endfunction
  function automatic logic [31-LB-SB:0] tag_of(input logic [31:0] a); return a[31:LB+SB]; endfunction

  always_comb begin
    h0 = 0; r0 = 0; h1 = 0; r1 = 0;
    for (int w=0; w<WAYS; w++) begin
      if (v[set_of(la0)*WAYS+w] && tg[set_of(la0)*WAYS+w]==tag_of(la0)) begin h0 = 1; r0 = rd[set_of(la0)*WAYS+w]; end
      if (v[set_of(la1)*WAYS+w] && tg[set_of(la1)*WAYS+w]==tag_of(la1)) begin h1 = 1; r1 = rd[set_of(la1)*WAYS+w]; end
    end
  end

  task automatic fill(input logic [31:0] a, input logic [31:0] t);
    logic hit; int vic; logic [SB-1:0] s;
    s = set_of(a); hit = 0; vic = -1;
    for (int w=0; w<WAYS; w++) if (v[s*WAYS+w] && tg[s*WAYS+w]==tag_of(a)) hit = 1;
    if (!hit) begin
      for (int w=WAYS-1; w>=0; w--) if (!v[s*WAYS+w]) vic = w;
      if (vic < 0) begin vic = rr[s]; rr[s] <= rr[s] + 1'b1; end
      v[s*WAYS+vic] <= 1; tg[s*WAYS+vic] <= tag_of(a); rd[s*WAYS+vic] <= t;
      misses <= misses + 1;
    end
  endtask

  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i=0;i<SETS*WAYS;i++) v[i] <= 0;
      for (int i=0;i<SETS;i++) rr[i] <= 0;
      misses <= 0;
    end else begin
      if (iv) for (int w=0; w<WAYS; w++)
        if (v[set_of(ia)*WAYS+w] && tg[set_of(ia)*WAYS+w]==tag_of(ia)) v[set_of(ia)*WAYS+w] <= 0;
      if (f0v) fill(f0a, f0t);
      if (f1v && !(f0v && f0a[31:LB]==f1a[31:LB])) fill(f1a, f1t);
    end
  end
endmodule

// Общий L2 (4 МБ у Core 2 Penryn — 6 МБ). Наша память 1 МБ, поэтому вытеснений в L2 не бывает,
// и он точно моделируется битовой картой: «строку уже кто-то подгружал из памяти».
module l2_shared #(parameter NP = 6, LB = 6) (
  input  logic              clk, rst,
  input  logic [NP*32-1:0]  qa,
  input  logic [NP-1:0]     qv,
  output logic [NP-1:0]     hit
);
  localparam NL = (1 << 20) >> LB;
  logic pres [0:NL-1];
  always_comb for (int i=0;i<NP;i++) hit[i] = pres[qa[i*32 + LB +: 20-LB]];
  always_ff @(posedge clk) begin
    if (rst) for (int i=0;i<NL;i++) pres[i] <= 0;
    else for (int i=0;i<NP;i++) if (qv[i]) pres[qa[i*32 + LB +: 20-LB]] <= 1;
  end
endmodule

// L1D с данными: 64 набора x 8 путей x 64 Б = 32 КБ, сквозная запись (write-through), запись с размещением.
// Время готовности строки — как в cache_tags; данные строки берутся из памяти в момент запроса
// (память всегда актуальна: все записи сквозные), чужая запись инвалидирует строку (snoop).
module dcache_data #(parameter SETS = 64, WAYS = 8, LB = 6) (
  input  logic        clk, rst,
  input  logic [31:0] la0, output logic h0, output logic [31:0] r0,     // поиск при выдаче загрузки
  input  logic [31:0] la1, output logic h1, output logic [31:0] r1,     // поиск для AMO у головы
  input  logic [31:0] lc,  output logic hc, output logic [31:0] dc,     // чтение данных при завершении загрузки
  input  logic        f0v, input logic [31:0] f0a, input logic [31:0] f0t, input logic [511:0] fd0,
  input  logic        f1v, input logic [31:0] f1a, input logic [31:0] f1t, input logic [511:0] fd1,
  input  logic        sv,  input logic [31:0] sa,  input logic [31:0] sd, input logic [3:0] sm,   // запись своего ядра
  input  logic        iv,  input logic [31:0] ia,                       // запись чужого ядра
  output logic [31:0] misses
);
  localparam SB = $clog2(SETS), WB = LB - 2;
  logic                v   [0:SETS*WAYS-1];
  logic [31-LB-SB:0]   tg  [0:SETS*WAYS-1];
  logic [31:0]         rd  [0:SETS*WAYS-1];
  logic [511:0]        dat [0:SETS*WAYS-1];
  logic [$clog2(WAYS)-1:0] rr [0:SETS-1];

  function automatic logic [SB-1:0] set_of(input logic [31:0] a); return a[LB+SB-1:LB]; endfunction
  function automatic logic [31-LB-SB:0] tag_of(input logic [31:0] a); return a[31:LB+SB]; endfunction
  function automatic logic same_line(input logic [31:0] a, input logic [31:0] b); return a[31:LB] == b[31:LB]; endfunction
  // строка с наложенной записью своего ядра (если она в ту же строку)
  function automatic logic [511:0] merged(input logic [511:0] l, input logic [31:0] a);
    logic [511:0] r; r = l;
    if (sv && same_line(sa, a))
      for (int b=0;b<4;b++) if (sm[b]) r[{sa[WB+1:2], 5'd0} + b*8 +: 8] = sd[b*8 +: 8];
    return r;
  endfunction

  always_comb begin
    h0 = 0; r0 = 0; h1 = 0; r1 = 0; hc = 0; dc = 0;
    for (int w=0; w<WAYS; w++) begin
      if (v[set_of(la0)*WAYS+w] && tg[set_of(la0)*WAYS+w]==tag_of(la0)) begin h0 = 1; r0 = rd[set_of(la0)*WAYS+w]; end
      if (v[set_of(la1)*WAYS+w] && tg[set_of(la1)*WAYS+w]==tag_of(la1)) begin h1 = 1; r1 = rd[set_of(la1)*WAYS+w]; end
      if (v[set_of(lc)*WAYS+w]  && tg[set_of(lc)*WAYS+w]==tag_of(lc))  begin hc = 1; dc = dat[set_of(lc)*WAYS+w][{lc[WB+1:2], 5'd0} +: 32]; end
    end
  end

  task automatic fill(input logic [31:0] a, input logic [31:0] t, input logic [511:0] d);
    logic hit; int vic; logic [SB-1:0] s;
    s = set_of(a); hit = 0; vic = -1;
    for (int w=0; w<WAYS; w++) if (v[s*WAYS+w] && tg[s*WAYS+w]==tag_of(a)) hit = 1;
    // чужая запись в эту же строку в этом такте: прочитанная копия устарела — не заводим
    if (!hit && !(iv && same_line(ia, a))) begin
      for (int w=WAYS-1; w>=0; w--) if (!v[s*WAYS+w]) vic = w;
      if (vic < 0) begin vic = rr[s]; rr[s] <= rr[s] + 1'b1; end
      v[s*WAYS+vic] <= 1; tg[s*WAYS+vic] <= tag_of(a); rd[s*WAYS+vic] <= t; dat[s*WAYS+vic] <= merged(d, a);
      misses <= misses + 1;
    end
  endtask

  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i=0;i<SETS*WAYS;i++) v[i] <= 0;
      for (int i=0;i<SETS;i++) rr[i] <= 0;
      misses <= 0;
    end else begin
      // своя запись — в строку, если она уже есть
      if (sv) for (int w=0; w<WAYS; w++)
        if (v[set_of(sa)*WAYS+w] && tg[set_of(sa)*WAYS+w]==tag_of(sa))
          for (int b=0;b<4;b++) if (sm[b]) dat[set_of(sa)*WAYS+w][{sa[WB+1:2], 5'd0} + b*8 +: 8] <= sd[b*8 +: 8];
      if (iv) for (int w=0; w<WAYS; w++)
        if (v[set_of(ia)*WAYS+w] && tg[set_of(ia)*WAYS+w]==tag_of(ia)) v[set_of(ia)*WAYS+w] <= 0;
      if (f0v) fill(f0a, f0t, fd0);
      if (f1v && !(f0v && same_line(f0a, f1a))) fill(f1a, f1t, fd1);
    end
  end
endmodule

// L1I с данными: 64 набора x 8 путей x 64 Б = 32 КБ, только чтение.
// Строка берётся из памяти в момент промаха; fence.i стирает весь кэш (самоизменяющийся код).
module icache_data #(parameter SETS = 64, WAYS = 8, LB = 6) (
  input  logic        clk, rst,
  input  logic [31:0] la, output logic h, output logic [31:0] r, output logic [511:0] line,
  input  logic        fv, input logic [31:0] fa, input logic [31:0] ft, input logic [511:0] fd,
  input  logic        inv_all,
  output logic [31:0] misses
);
  localparam SB = $clog2(SETS);
  logic                v   [0:SETS*WAYS-1];
  logic [31-LB-SB:0]   tg  [0:SETS*WAYS-1];
  logic [31:0]         rd  [0:SETS*WAYS-1];
  logic [511:0]        dat [0:SETS*WAYS-1];
  logic [$clog2(WAYS)-1:0] rr [0:SETS-1];
  function automatic logic [SB-1:0] set_of(input logic [31:0] a); return a[LB+SB-1:LB]; endfunction
  function automatic logic [31-LB-SB:0] tag_of(input logic [31:0] a); return a[31:LB+SB]; endfunction
  always_comb begin
    h = 0; r = 0; line = '0;
    for (int w=0; w<WAYS; w++)
      if (v[set_of(la)*WAYS+w] && tg[set_of(la)*WAYS+w]==tag_of(la)) begin h = 1; r = rd[set_of(la)*WAYS+w]; line = dat[set_of(la)*WAYS+w]; end
  end
  always_ff @(posedge clk) begin
    if (rst || inv_all) begin
      for (int i=0;i<SETS*WAYS;i++) v[i] <= 0;
      if (rst) begin for (int i=0;i<SETS;i++) rr[i] <= 0; misses <= 0; end
    end else if (fv) begin
      logic hit; int vic; logic [SB-1:0] s;
      s = set_of(fa); hit = 0; vic = -1;
      for (int w=0; w<WAYS; w++) if (v[s*WAYS+w] && tg[s*WAYS+w]==tag_of(fa)) hit = 1;
      if (!hit) begin
        for (int w=WAYS-1; w>=0; w--) if (!v[s*WAYS+w]) vic = w;
        if (vic < 0) begin vic = rr[s]; rr[s] <= rr[s] + 1'b1; end
        v[s*WAYS+vic] <= 1; tg[s*WAYS+vic] <= tag_of(fa); rd[s*WAYS+vic] <= ft; dat[s*WAYS+vic] <= fd;
        misses <= misses + 1;
      end
    end
  end
endmodule
