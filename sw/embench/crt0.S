  .section .text.init
  .globl _start
_start:
  li sp, 0x000FFFF0
  la t0, _bss_start
  la t1, _bss_end
1: bgeu t0, t1, 2f
  sw zero, 0(t0)
  addi t0, t0, 4
  j 1b
2: li a0, 0
  li a1, 0
  call main
  # main возвращает 0, если проверка результата прошла: tohost = (код<<1)|1
  slli a0, a0, 1
  ori a0, a0, 1
  li t1, 0x10000000
  sw a0, 0(t1)
3: j 3b
