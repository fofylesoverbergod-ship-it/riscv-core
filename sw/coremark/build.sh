#!/bin/sh
# Сборка CoreMark под нашу машину. ITERATIONS можно передать первым аргументом.
IT=${1:-1}
OUT=../../build
riscv-none-elf-gcc -O2 -march=rv32im_zicsr -mabi=ilp32 -ffreestanding -nostdlib -nostartfiles -static \
  -Wl,--no-relax -T link.ld -I. -DITERATIONS=$IT -DPERFORMANCE_RUN=1 -DHAS_TIME_H=0 -DHAS_FLOAT=0 -DCLOCKS_PER_SEC=1000000 \
  '-DFLAGS_STR="-O2 -march=rv32im"' crt0.S core_list_join.c core_main.c core_matrix.c core_state.c \
  core_util.c core_portme.c ee_printf.c -lgcc -o $OUT/coremark.elf || exit 1
riscv-none-elf-objcopy -O binary $OUT/coremark.elf $OUT/coremark.bin
python -c "
import struct;d=open('$OUT/coremark.bin','rb').read();d+=b'\0'*(-len(d)%4)
open('$OUT/coremark.hex','w').write(''.join('%08x\n'%struct.unpack_from('<I',d,i)[0] for i in range(0,len(d),4)))"
riscv-none-elf-size $OUT/coremark.elf
