// Окружение riscv-tests для машинного режима (по образцу env/p из riscv-test-env, лицензия BSD).
// Итог — запись в tohost (0x10000000): 1 = PASS, (номер<<1)|1 = FAIL. Режимы M, S, U: init задаёт, в каком режиме пойдёт тест.
#ifndef _ENV_PHYSICAL_SINGLE_CORE_H
#define _ENV_PHYSICAL_SINGLE_CORE_H
#include "encoding.h"
#define TOHOST_ADDR 0x10000000
#define RVTEST_RV64U .macro init; .endm
#define RVTEST_RV32U .macro init; .endm
#define RVTEST_ENABLE_SUPERVISOR li a0, MSTATUS_MPP & (MSTATUS_MPP >> 1); csrs mstatus, a0; li a0, SIP_SSIP | SIP_STIP; csrs mideleg, a0;
#define RVTEST_ENABLE_MACHINE li a0, MSTATUS_MPP; csrs mstatus, a0;
#define RVTEST_RV64M .macro init; RVTEST_ENABLE_MACHINE; .endm
#define RVTEST_RV32M .macro init; RVTEST_ENABLE_MACHINE; .endm
#define RVTEST_RV64S .macro init; RVTEST_ENABLE_SUPERVISOR; .endm
#define RVTEST_RV32S .macro init; RVTEST_ENABLE_SUPERVISOR; .endm
#define TESTNUM gp
#define INIT_XREG li x1,0; li x2,0; li x3,0; li x4,0; li x5,0; li x6,0; li x7,0; li x8,0; li x9,0; li x10,0; \
  li x11,0; li x12,0; li x13,0; li x14,0; li x15,0; li x16,0; li x17,0; li x18,0; li x19,0; li x20,0; \
  li x21,0; li x22,0; li x23,0; li x24,0; li x25,0; li x26,0; li x27,0; li x28,0; li x29,0; li x30,0; li x31,0;
#ifndef EXTRA_INIT
#define EXTRA_INIT
#endif
#ifndef EXTRA_INIT_TIMER
#define EXTRA_INIT_TIMER
#endif
#ifndef INTERRUPT_HANDLER
#define INTERRUPT_HANDLER j other_exception
#endif
#define RVTEST_CODE_BEGIN \
  .section .text.init; .align 6; .weak stvec_handler; .weak mtvec_handler; .globl _start; \
_start: j reset_vector; \
  .align 2; \
trap_vector: \
  csrr t5, mcause; \
  li t6, CAUSE_USER_ECALL; beq t5, t6, write_tohost; \
  li t6, CAUSE_SUPERVISOR_ECALL; beq t5, t6, write_tohost; \
  li t6, CAUSE_MACHINE_ECALL; beq t5, t6, write_tohost; \
  la t5, mtvec_handler; beqz t5, 1f; jr t5; \
1: csrr t5, mcause; bgez t5, handle_exception; \
  INTERRUPT_HANDLER; \
handle_exception: \
other_exception: \
1: ori TESTNUM, TESTNUM, 1337; \
write_tohost: \
  li t5, TOHOST_ADDR; sw TESTNUM, 0(t5); \
2: j 2b; \
reset_vector: \
  INIT_XREG; li TESTNUM, 0; \
  csrwi mie, 0; csrwi medeleg, 0; csrwi mideleg, 0; \
  la t0, trap_vector; csrw mtvec, t0; \
  la t0, stvec_handler; beqz t0, 1f; csrw stvec, t0; \
  li t0, (1 << CAUSE_LOAD_PAGE_FAULT) | (1 << CAUSE_STORE_PAGE_FAULT) | (1 << CAUSE_FETCH_PAGE_FAULT) | \
         (1 << CAUSE_MISALIGNED_FETCH) | (1 << CAUSE_USER_ECALL) | (1 << CAUSE_BREAKPOINT); \
  csrw medeleg, t0; \
1: csrwi mstatus, 0; init; EXTRA_INIT; EXTRA_INIT_TIMER; \
  la t0, 1f; csrw mepc, t0; csrr a0, mhartid; mret; \
1:
#define RVTEST_CODE_END unimp
#define RVTEST_PASS fence; li TESTNUM, 1; li a7, 93; li a0, 0; ecall
#define RVTEST_FAIL fence; 1: beqz TESTNUM, 1b; sll TESTNUM, TESTNUM, 1; or TESTNUM, TESTNUM, 1; li a7, 93; addi a0, TESTNUM, 0; ecall
#define EXTRA_DATA
#define RVTEST_DATA_BEGIN EXTRA_DATA .pushsection .tohost,"aw",@progbits; .align 6; .global tohost; tohost: .dword 0; .size tohost, 8; .align 6; .global fromhost; fromhost: .dword 0; .size fromhost, 8; .popsection; .align 4; .global begin_signature; begin_signature:
#define RVTEST_DATA_END .align 4; .global end_signature; end_signature:
#endif
