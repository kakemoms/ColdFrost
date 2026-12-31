#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p tb/build
compile() {
    log="tb/build/$1.log"
    if ! iverilog -g2012 -Wimplicit -s tb_core -Ptb_core.DUAL_ISSUE="$2" \
        -Ptb_core.CYCLE_ACCURATE="${CYCLE_ACCURATE:-1}" \
        -Ptb_core.BRANCH_FOLD="${3:-1}" -Ptb_core.BHT_AW="${4:-8}" \
        -Ptb_core.BTB_AW="${5:-8}" -Ptb_core.LOOP_PRED="${6:-0}" \
        -Ptb_core.HAS_FPU="${7:-1}" -Ptb_core.HAS_MMU="${8:-1}" \
        -o "tb/build/$1" -f tb/core.f tb/tb_core.sv 2>"$log"; then
        grep -v 'constant selects' "$log" >&2 || cat "$log" >&2
        exit 1
    fi
    if grep -E 'implicit definition|warning: Port ' "$log" >&2; then exit 1; fi
}
simulate() {
    binary=$1
    program=$2
    shift 2
    result=0
    output="tb/build/$binary-$program.out"
    echo "$binary: $program"
    timeout 30 vvp "tb/build/$binary" "+$program" "$@" >"$output" || result=$?
    cat "$output"
    if [ "$result" -ne 0 ]; then exit "$result"; fi
    grep -q '^PASS core:' "$output"
}
compile core 1
compile scalar 0
simulate core smoke "$@"
simulate core fpu "$@"
simulate core mmu "$@"
simulate core mmu_fault "$@"
compile nofp 1 1 8 8 0 0 1
simulate nofp nofp "$@"
simulate nofp mmu "$@"
compile nommu 1 1 8 8 0 1 0
simulate nommu nommu "$@"
simulate nommu fpu "$@"
compile minimal 1 1 8 8 0 0 0
simulate minimal smoke "$@"
simulate minimal nofp "$@"
simulate minimal nommu "$@"
simulate core integer "$@"
simulate core mac "$@"
simulate core mac_cached "$@"
simulate core mac_fault "$@"
simulate core emac "$@"
simulate core emac_cached "$@"
simulate core pairs "$@"
simulate scalar pairs "$@"
simulate core burst "$@"
simulate scalar burst "$@"
simulate core cached "$@"
simulate scalar cached "$@"
simulate core uncached "$@"
simulate core cached_fault "$@"
simulate core cached_inhibit "$@"
simulate core branch "$@"
simulate core recovery "$@"
simulate scalar branch "$@"
simulate scalar recovery "$@"
compile nofold 1 0
simulate nofold branch "$@"
compile small 1 1 7 6 1
simulate small branch "$@"
simulate small recovery "$@"
