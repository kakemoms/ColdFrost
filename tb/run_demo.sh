#!/bin/sh
# Requires GNU m68k cross tools, QEMU user mode, Icarus, make, gcc and Python 3.
set -eu
cd "$(dirname "$0")/.."
python3 -B tb/fetch_demo.py
python3 -B tools/ucode.py
iverilog -g2012 -s tb_demo -o tb/build/demo/demo.vvp -f tb/core.f tb/tb_demo.sv 2>tb/build/demo/compile.log
cd tb/build/demo
make -B smoke test instrtest instrtest-qemu validate emactest >baseline.log 2>&1 || { cat baseline.log; exit 1; }
# Keep all functions, remove only the two calls outside ISA_B.
sed -e '/^    test_legacy();/d' -e '/^    test_isac();/d' test_instructions.c > v4e.c
m68k-linux-gnu-gcc -mcpu=5475 -O0 -nostdlib -static -ffreestanding -T link.ld -o v4e.elf v4e.c
./test_harness v4e.elf >>baseline.log 2>&1
python3 -u ../../demo.py test_program test_instructions v4e test_emac test_emac_full >comparison.log || { cat comparison.log; exit 1; }
cat comparison.log
