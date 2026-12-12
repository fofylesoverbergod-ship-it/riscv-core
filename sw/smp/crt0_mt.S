# Старт для двух ядер: у каждого свой стек по 64 КБ, hart 0 чистит bss и отпускает hart 1.
  .section .text.init
  .globl _start
_start:
  csrr t2, mhartid
  li sp, 0x000FFFF0
  slli t3, t2, 16
  sub sp, sp, t3
  bnez t2, wait_boot
  la t0, _bss_start
  la t1, _bss_end
1: bgeu t0, t1, 2f
  sw zero, 0(t0)
  addi t0, t0, 4
  j 1b
2: fence
  la t0, boot_flag
  li t1, 1
  sw t1, 0(t0)
  j run
wait_boot:
  la t0, boot_flag
3: lw t1, 0(t0)
  beqz t1, 3b
  fence
run:
  mv a0, t2
  li a1, 0
  call smp_main
  mv s0, a0
  # отметиться, что закончили
  la t0, done_count
  li t1, 1
  amoadd.w zero, t1, (t0)
  csrr t2, mhartid
  bnez t2, park
4: lw t1, 0(t0)
  li t3, 2
  bne t1, t3, 4b
  fence
  # hart 0 сообщает итог: 1 = PASS, иначе (код<<1)|1
  li t1, 1
  beqz s0, 5f
  slli t1, s0, 1
  ori t1, t1, 1
5: li t0, 0x10000000
  sw t1, 0(t0)
park: j park

  .data
  .align 2
  .globl boot_flag
boot_flag: .word 0
  .globl done_count
done_count: .word 0
