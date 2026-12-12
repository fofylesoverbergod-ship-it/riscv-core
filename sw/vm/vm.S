# Проверка MMU Sv32: таблицы страниц, S и U режимы, ошибки страниц (12/13/15), Svade (A/D),
# SUM, sfence.vma после смены PTE, делегирование ошибки страницы в S.
# Итог — в tohost (0x10000000): 1 = PASS, (номер<<1)|1 = FAIL. Номер проверки — в s8.
# Обработчик M пишет причины ловушек в logbuf (счётчик s9), последний mtval — в s10.
# Регистры t5 t6 s9 s10 s11 — только для обработчиков.

#define PTE(pa, fl) (((pa) >> 2) | (fl))
#define V 0x01
#define R 0x02
#define W 0x04
#define X 0x08
#define U 0x10
#define A 0x40
#define D 0x80
#define VA 0x40000000

  .section .text.init
  .globl _start
_start:
  la t0, mh
  csrw mtvec, t0
  li s9, 0
  li s8, 1
  # --- таблицы страниц (пишет M, без трансляции) ---
  la t0, root
  li t1, V|R|W|X|A|D                       # VA 0..4 МБ -> PA 0..4 МБ (мегастраница, S)
  sw t1, 0(t0)
  li t1, (0x10000000 >> 2) | V|R|W|A|D     # 0x10000000: устройства, tohost
  sw t1, 0x40*4(t0)
  la t2, l0
  srli t1, t2, 2
  ori t1, t1, V                            # VA 0x40000000: указатель на таблицу уровня 0
  sw t1, 0x100*4(t0)
  la t3, p0
  srli t1, t3, 2
  ori t1, t1, V|R|W|A|D
  sw t1, 0(t2)                             # [0] p0, чтение/запись
  la t3, p1
  srli t1, t3, 2
  ori t1, t1, V|R|A
  sw t1, 4(t2)                             # [1] p1, только чтение
  la t3, p2
  srli t1, t3, 2
  ori t1, t1, V|R|W|U|A|D
  sw t1, 8(t2)                             # [2] p2, U-страница
  la t3, p0
  srli t1, t3, 2
  ori t1, t1, V|R|W|D
  sw t1, 12(t2)                            # [3] p0 с A=0
  sw zero, 16(t2)                          # [4] нет отображения
  ori t1, t1, A
  andi t1, t1, ~D
  sw t1, 20(t2)                            # [5] p0 с D=0
  la t3, ucode
  srli t1, t3, 2
  ori t1, t1, V|R|X|U|A
  sw t1, 24(t2)                            # [6] код U-режима
  sw zero, 28(t2)                          # [7] нет отображения
  # данные
  la t0, p1
  li t1, 0x1111
  sw t1, 0(t0)
  la t0, p2
  li t1, 0x5555
  sw t1, 0(t0)
  # включить Sv32 и уйти в S
  la t0, root
  srli t0, t0, 12
  li t1, 0x80000000
  or t0, t0, t1
  csrw satp, t0
  sfence.vma
  li t0, 0x1800
  csrc mstatus, t0
  li t0, 0x0800
  csrs mstatus, t0
  la t0, s_main
  csrw mepc, t0
  mret

# ======================= S-режим =======================
s_main:
  li s8, 2                                 # чтение/запись через отображённую страницу
  li a0, VA
  li t1, 0x1234
  sw t1, 0(a0)
  lw t2, 0(a0)
  bne t2, t1, fail
  la a1, p0                                # то же слово по физическому адресу
  lw t3, 0(a1)
  bne t3, t1, fail
  bnez s9, fail

  li s8, 3                                 # нет отображения -> 13, mtval = VA
  li a0, VA + 0x4000
  lw t2, 0(a0)
  li t1, 1
  bne s9, t1, fail
  bne s10, a0, fail

  li s8, 4                                 # только чтение: чтение можно, запись -> 15
  li a0, VA + 0x1000
  lw t2, 0(a0)
  li t1, 0x1111
  bne t2, t1, fail
  sw t1, 0(a0)
  li t1, 2
  bne s9, t1, fail

  li s8, 5                                 # A=0 -> 13 (Svade)
  li a0, VA + 0x3000
  lw t2, 0(a0)
  li t1, 3
  bne s9, t1, fail

  li s8, 6                                 # D=0: чтение можно, запись -> 15
  li a0, VA + 0x5000
  lw t2, 0(a0)
  li t1, 0x1234
  bne t2, t1, fail
  sw t1, 0(a0)
  li t1, 4
  bne s9, t1, fail

  li s8, 7                                 # U-страница из S: без SUM -> 13, с SUM можно
  li a0, VA + 0x2000
  lw t2, 0(a0)
  li t1, 5
  bne s9, t1, fail
  li t0, 0x40000
  csrs sstatus, t0
  lw t2, 0(a0)
  li t1, 0x5555
  bne t2, t1, fail
  csrc sstatus, t0

  li s8, 8                                 # выборка с неотображённой страницы -> 12
  la ra, 1f
  li t0, VA + 0x4000
  jr t0
1:li t1, 6
  bne s9, t1, fail
  bne s10, t0, fail

  li s8, 9                                 # сменить PTE, sfence.vma — видна новая страница
  la t0, p2
  srli t1, t0, 2
  ori t1, t1, V|R|W|A|D
  la t0, l0
  sw t1, 16(t0)
  sfence.vma
  li a0, VA + 0x4000
  lw t2, 0(a0)
  li t1, 0x5555
  bne t2, t1, fail
  li t1, 6
  bne s9, t1, fail

  li s8, 10                                # U-режим: своя страница можно, S-страница -> 13, ecall -> 8
  li a1, 0
  li t0, 0x100
  csrc sstatus, t0                         # SPP = U
  li t0, VA + 0x6000
  csrw sepc, t0
  sret
s_resume:
  li t1, 0x5555
  bne a1, t1, fail
  li t1, 8
  bne s9, t1, fail

  li s8, 11                                # ecall из S -> 9; M делегирует 13 в S; ошибка идёт в stvec
  la t0, sh
  csrw stvec, t0
  ecall
  li a0, VA + 0x7000
  lw t2, 0(a0)
  li t1, 10
  bne s9, t1, fail
  bne s10, a0, fail

  li s8, 12                                # весь журнал причин
  la t0, logbuf
  la t1, expect
  li t2, 10
2:lw t3, 0(t0)
  lw t4, 0(t1)
  bne t3, t4, fail
  addi t0, t0, 4
  addi t1, t1, 4
  addi t2, t2, -1
  bnez t2, 2b

  li t0, 1
  j done
fail:
  slli t0, s8, 1
  ori t0, t0, 1
done:
  li t1, 0x10000000
  sw t0, 0(t1)
3:j 3b

# ======================= обработчики =======================
  .align 2
mh:
  csrr t5, mcause
  la t6, logbuf
  slli s11, s9, 2
  add t6, t6, s11
  sw t5, 0(t6)
  addi s9, s9, 1
  csrr s10, mtval
  li t6, 8
  beq t5, t6, m_uecall
  li t6, 9
  beq t5, t6, m_secall
  li t6, 12
  beq t5, t6, m_fetch
  csrr t6, mepc
  addi t6, t6, 4
  csrw mepc, t6
  mret
m_fetch:
  csrw mepc, ra
  mret
m_uecall:                                  # из U — вернуться в S на s_resume
  li t6, 0x1800
  csrc mstatus, t6
  li t6, 0x0800
  csrs mstatus, t6
  la t6, s_resume
  csrw mepc, t6
  mret
m_secall:
  li t6, 1 << 13
  csrs medeleg, t6
  csrr t6, mepc
  addi t6, t6, 4
  csrw mepc, t6
  mret

  .align 2
sh:                                        # обработчик S: причина | 0x100
  csrr t5, scause
  ori t5, t5, 0x100
  la t6, logbuf
  slli s11, s9, 2
  add t6, t6, s11
  sw t5, 0(t6)
  addi s9, s9, 1
  csrr s10, stval
  csrr t6, sepc
  addi t6, t6, 4
  csrw sepc, t6
  sret

# код U-режима (не зависит от адреса): отображается на VA 0x40006000
  .align 12
ucode:
  li a0, VA + 0x2000
  lw a1, 0(a0)                             # своя U-страница
  li a0, VA
  lw a2, 0(a0)                             # S-страница -> 13
  ecall                                    # -> 8

  .data
  .align 2
expect: .word 13, 15, 13, 15, 13, 12, 13, 8, 9, 0x10D
logbuf: .space 64
  .align 12
root: .space 4096
l0:   .space 4096
p0:   .space 4096
p1:   .space 4096
p2:   .space 4096
