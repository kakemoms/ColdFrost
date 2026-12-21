#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p tb/build
python3 -B tools/ucode.py
for bench in tb_decode tb_predec; do
    if ! iverilog -g2012 -Irtl -s "$bench" -o "tb/build/$bench" \
        rtl/ap68060_pkg.sv rtl/gen/ap68060_upkg.sv rtl/ap68060_ram.sv \
        rtl/ap68060_predec.sv rtl/ap68060_decode.sv "tb/$bench.sv" 2>"tb/build/$bench.log"; then
        cat "tb/build/$bench.log" >&2
        exit 1
    fi
    timeout 60 vvp "tb/build/$bench"
done
iverilog -g2012 -s tb_mmu -o tb/build/tb_mmu rtl/cf_mmu.sv tb/tb_mmu.sv
timeout 10 vvp tb/build/tb_mmu
iverilog -g2012 -Wimplicit -s tb_emac -o tb/build/tb_emac rtl/cf_mac.sv tb/tb_emac.sv
timeout 10 vvp tb/build/tb_emac
python3 -B tb/check_fpu.py --samples 0 --strict-timing
for pipe in 0 1; do
    bench=tb/build/tb_exceptions
    if [ "$pipe" = 1 ]; then bench=${bench}_pipe; fi
    if ! iverilog -g2012 -Wimplicit -s tb_exceptions -Ptb_exceptions.FPU_PIPE="$pipe" \
        -o "$bench" -f tb/core.f tb/tb_exceptions.sv 2>"$bench.log"; then
        grep -v 'constant selects' "$bench.log" >&2
        exit 1
    fi
    timeout 60 vvp "$bench"
    timing=tb/build/tb_timing_$pipe
    if ! iverilog -g2012 -Wimplicit -s tb_timing -Ptb_timing.FPU_PIPE="$pipe" \
        -o "$timing" -f tb/core.f tb/tb_timing.sv 2>"$timing.log"; then
        grep -v 'constant selects' "$timing.log" >&2
        exit 1
    fi
    if grep -E 'implicit definition|warning: Port ' "$timing.log" >&2; then exit 1; fi
    timeout 60 vvp "$timing" >"$timing.out" || { cat "$timing.out"; exit 1; }
    cat "$timing.out"
    grep -q '^PASS V4e instruction timing' "$timing.out"
done
sh tb/build_core.sh
