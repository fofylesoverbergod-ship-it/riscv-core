// Своё окружение для riscv-tests: без CSR и ловушек.
// Итог пишется в tohost (0x10000000): 1 = PASS, (номер<<1)|1 = FAIL.
#ifndef _ENV_BARE_H
#define _ENV_BARE_H
#define TOHOST_ADDR 0x10000000
#define RVTEST_RV32U .macro init; .endm
#define RVTEST_RV64U .macro init; .endm
#define TESTNUM gp
#define RVTEST_CODE_BEGIN .section .text.init; .align 6; .globl _start; _start: init;
#define RVTEST_CODE_END unimp
#define RVTEST_PASS fence; li gp, 1; li a0, TOHOST_ADDR; sw gp, 0(a0); 1: j 1b;
#define RVTEST_FAIL fence; 1: beqz TESTNUM, 1b; sll TESTNUM, TESTNUM, 1; or TESTNUM, TESTNUM, 1; li a0, TOHOST_ADDR; sw TESTNUM, 0(a0); 1: j 1b;
#define EXTRA_DATA
#define RVTEST_DATA_BEGIN EXTRA_DATA .align 4; .global begin_signature; begin_signature:
#define RVTEST_DATA_END .align 4; .global end_signature; end_signature:
#endif
