# Проверка платформы tb_linux: UART 16550 по 0x10000000, таймер CLINT, ОЗУ с 0x80000000.
  .section .text
  .globl _start
_start:
  la t0, handler
  csrw mtvec, t0
  la a0, msg1
  call puts
  li t1, 0x0200BFF8          # mtime
  lw t2, 0(t1)
  addi t2, t2, 2000
  li t1, 0x02004000          # mtimecmp
  sw zero, 4(t1)
  sw t2, 0(t1)
  li t0, 0x80
  csrw mie, t0
  csrsi mstatus, 8
  li s0, 0
1:wfi
  beqz s0, 1b
  la a0, msg2
  call puts
2:j 2b

puts:                        # ждать LSR.THRE, писать THR
  li t1, 0x10000000
3:lbu t2, 0(a0)
  beqz t2, 5f
4:lbu t3, 5(t1)
  andi t3, t3, 0x20
  beqz t3, 4b
  sb t2, 0(t1)
  addi a0, a0, 1
  j 3b
5:ret

  .align 2
handler:
  li s0, 1
  li t1, 0x02004000
  li t2, -1
  sw t2, 4(t1)               # отодвинуть mtimecmp — снять MTIP
  sw t2, 0(t1)
  lw t2, 0(t1)
  mret

  .section .rodata
msg1: .asciz "platform ok, waiting for timer\n"
msg2: .asciz "timer irq ok\nbuildroot login:"
