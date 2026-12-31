"""Build and measure the local self-checking Dhrystone 2.1 in V5e simulation."""
import argparse
from collections import Counter
import os
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "AP68060-main/tb/c/dhry.c"
LOCAL_CC = ROOT / "tb/build/xt/usr/bin/m68k-linux-gnu-gcc-15"
CC = os.getenv("M68K_CC") or (LOCAL_CC if LOCAL_CC.exists() else "m68k-linux-gnu-gcc")
START = """    .section .boot,"ax"
    .globl _start,stamp
_start:
    move.l #0xc020,%d0
    movec %d0,%acr0
    move.l #0x80808000,%d0
    movec %d0,%cacr
    jsr main
    halt
    .org 0x100
stamp:
    nop
    rts
"""
LINK = """SECTIONS {
    . = 0x1000;
    .text : { *(.boot) *(.text*) }
    .rodata : { *(.rodata*) }
    .data : { *(.data*) }
    .bss : { *(.bss*) }
}"""


def run(*args, cwd=ROOT):
    result = subprocess.run(args, cwd=cwd, capture_output=True, text=True, timeout=240)
    if result.returncode:
        raise RuntimeError(result.stdout + result.stderr)
    return result.stdout


def profile(d, out):
    """Attribute gaps to the next retiring packet, including time spent stalled."""
    functions = {}
    for line in run("m68k-linux-gnu-objdump", "-d", d / "dhry").splitlines():
        if match := re.match(r"^\w+ <(.+)>:", line):
            name = match[1]
        elif match := re.match(r"^\s+([0-9a-f]+):", line):
            functions[int(match[1], 16)] = name
    cycles = Counter()
    previous = 0
    for line in out.splitlines():
        if line.startswith("T "):
            _, tick, pc, *_ = line.split()
            cycles[functions[int(pc, 16)]] += int(tick) - previous
            previous = int(tick)
    print("Cycles by retiring function", cycles.most_common())


def measure(d, count, args):
    flags = [] if args.inline else ["-fno-inline"]
    if args.align_globals:
        flags.append("-fdata-sections")
    run(CC, "-O2", "-mcpu=5485", "-ffreestanding", "-fno-pie", *flags,
        f"-DNUMBER_OF_RUNS={count}", "-c", SOURCE, "-o", d / "d.o")
    run("m68k-linux-gnu-ld", "-T", d / "link.ld", "-o", d / "dhry", d / "start.o", d / "d.o")
    run("m68k-linux-gnu-objcopy", "-O", "binary", d / "dhry", d / "dhry.bin")
    data = (d / "dhry.bin").read_bytes()
    words = [data[i:i+4].ljust(4, b"\0").hex() for i in range(0, len(data), 4)]
    (d / "dhry.hex").write_text("\n".join(words) + "\n")
    out = run("vvp", d / "sim", f"+words={len(words)}", *(["+trace"] if args.profile else []), cwd=d)
    line = next((s for s in out.splitlines() if s.startswith("PASS ")), None)
    if not line:
        raise RuntimeError(out)
    print(count, line, flush=True)
    result = {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", line)}
    report(count, result)
    if args.profile:
        profile(d, out)
    # GCC may schedule the untimed result checks differently. Compare
    # everything through the second JSR stamp, including the loop body.
    jsr = bytes.fromhex("4eb9 00001100")
    if data.count(jsr) != 2:
        raise RuntimeError("Cannot locate both JSR stamp calls")
    return result, data[:data.rindex(jsr) + len(jsr)]


def report(count, result):
    cycles, instructions = result["cycles"], result["instructions"]
    packets = result["pairs"] + result["folds"]
    print(f"CPI {cycles/instructions:.4f}  IPC {instructions/cycles:.4f}  "
          f"two-instruction packets/inst {packets/instructions:.4f}  "
          f"paired share {2*packets/instructions:.2%}  "
          f"wrong Bcc {result['wrong']/result['bcc']:.2%}  "
          f"cycles/run {cycles/count:.2f}  DMIPS/MHz {count*1e6/(1757*cycles):.4f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--align-globals", action="store_true", help="align separate BSS objects to 4 bytes")
    parser.add_argument("--inline", action="store_true", help="allow GCC inlining for a separate experiment")
    parser.add_argument("--profile", action="store_true", help="show cycles by retiring function")
    args = parser.parse_args()
    print("Inlining allowed", args.inline, "Aligned globals", args.align_globals)
    if not SOURCE.is_file():
        raise SystemExit(f"Missing benchmark source {SOURCE}")
    print(run(CC, "--version").splitlines()[0], flush=True)
    with TemporaryDirectory() as tmp:
        d = Path(tmp)
        link = LINK
        if args.align_globals:
            link = link.replace(".bss :", ".bss ALIGN(4) : SUBALIGN(4)")
        (d / "link.ld").write_text(link)
        (d / "start.s").write_text(START)
        run("m68k-linux-gnu-as", "-mcpu=5485", "-o", d / "start.o", d / "start.s")
        run("iverilog", "-g2012", "-s", "tb_dhry", "-o", d / "sim", "-f", "tb/core.f",
            "rtl/ColdFrostV5e.sv", "tb/tb_dhry.sv")
        short, a = measure(d, 12, args)
        long, b = measure(d, 24, args)
        # Differencing is meaningful only if the compiler kept the same loop.
        changes = [(x, y) for x, y in zip(a, b) if x != y]
        if len(a) != len(b) or changes not in ([(13, 25)], [(12, 24)]):
            if args.inline:
                print("Skipping incremental estimate because GCC changed the timed code.")
                return
            raise RuntimeError("Check the generated code layout before comparing runs")
        print("Incremental estimate for 12 additional iterations")
        report(12, {k: long[k] - short[k] for k in short})


if __name__ == "__main__":
    main()
