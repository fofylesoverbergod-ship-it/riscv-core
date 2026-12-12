# Прерывание по таймеру: 5 прерываний посреди вычисления, которое проверяет само себя.
# Основной цикл считает сумму 1..N в s0 и параллельно s1 = 2*s0; если прерывание
# испортит регистры или вернётся не туда — равенство нарушится.
  .section .text.init
  .globl _start
_start:
  li sp, 0x000FFFF0
  la t0, handler
  csrw mtvec, t0
  li s2, 0                 # число прерываний
  # mtimecmp = mtime + 300
  li t1, 0x10000020
  lw t2, 0(t1)
  addi t2, t2, 300
  li t1, 0x10000030
  sw zero, 4(t1)
  sw t2, 0(t1)
  li t0, 0x80              # mie.MTIE
  csrw mie, t0
  csrsi mstatus, 8         # mstatus.MIE
  li s0, 0
  li s1, 0
  li s3, 0
loop:
  addi s3, s3, 1
  add s0, s0, s3
  slli t3, s3, 1
  add s1, s1, t3
  slli t4, s0, 1
  bne t4, s1, fail
  li t5, 5
  blt s2, t5, loop
  # проверка: прерываний ровно 5, mcause последнего — таймер
  li t5, 5
  bne s2, t5, fail
  li t5, 0x80000007
  bne s4, t5, fail
  li t0, 1
  j done
fail:
  li t0, 3
done:
  li t1, 0x10000000
  sw t0, 0(t1)
1: j 1b

  .align 2
handler:
  csrr s4, mcause
  addi s2, s2, 1
  # отодвинуть mtimecmp на 300 тактов вперёд (снимает mip.MTIP)
  li t1, 0x10000020
  lw t2, 0(t1)
  addi t2, t2, 300
  li t1, 0x10000030
  sw t2, 0(t1)
  # дождаться, пока запись дойдёт до обвязки (снимется MTIP): прочитать обратно
  lw t2, 0(t1)
  mret
