"""Measure the archived M5407C3 Diab executable on both ColdFrost cores."""
import argparse
from collections import Counter
import hashlib
from pathlib import Path
import re
import struct
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
ELF = ROOT / "5407DHRY/5407dhrystone/obj/dhry.elf"
EXPECTED = "87e9a10f4b25b91308388d8fcf42cdeb3c9dbc481002c4158568be7404c6ed35"


def prepare():
    data = ELF.read_bytes()
    if hashlib.sha256(data).hexdigest() != EXPECTED:
        raise ValueError("Different ELF. Check board addresses and register allocation first.")
    image = bytearray(65536)
    # Use virtual addresses. Both ELF physical addresses are zero.
    for k in (52, 84):
        _, offset, addr, _, size, *_ = struct.unpack_from(">8I", data, k)
        image[addr-0x20000:addr-0x20000+size] = data[offset:offset+size]
    # In-memory board adaptation only. Use copyback ACR1 instead of
    # RAMBAR0, ACR0 for low memory, and the ColdFrost cache control bits.
    image[0x14:0x1c] = bytes.fromhex("2000c0204e7b0005")
    image[0x1e:0x22] = bytes.fromhex("0000c020")
    image[0x28:0x2c] = bytes.fromhex("80808000")
    image[0x1ec8:0x1eca] = bytes.fromhex("4e75")  # printf returns without UART
    return image


def run(command, directory):
    proc = subprocess.run(command, cwd=directory, timeout=300, capture_output=True, text=True)
    if proc.returncode:
        raise RuntimeError(proc.stdout + proc.stderr)
    return proc.stdout


def profile(output, count, cycles, instructions):
    listing = run(["m68k-linux-gnu-objdump", "-d", "-m", "m68k:isa-b", ELF], ROOT)
    symbols, asm, name = {}, {}, "unknown"
    for line in listing.splitlines():
        if m := re.match(r"^\w+ <(_[^>]+)>:", line):
            name = m[1]
        if m := re.match(r"^ +([a-f0-9]+):", line):
            pc = int(m[1], 16)
            symbols[pc], asm[pc] = name, " ".join(line.split("\t")[2:])
    elapsed, decoded, gaps, sites = (Counter() for _ in range(4))
    last = None
    for line in output.splitlines():
        if not line.startswith("RET "):
            continue
        _, tick, addr, width = line.split()
        tick, pc = int(tick), int(addr, 16)
        if last is None and pc != 0x2121c:
            continue
        # The harness samples counters before counting the boundary packet.
        if last is not None:
            name = symbols[prev]
            elapsed[name] += tick - last
            decoded[name] += size
            gaps[name] += tick - last - 1
            if tick > last + 1:
                sites[pc] += tick - last - 1
        last, prev, size = tick, pc, int(width)
    if (sum(elapsed.values()), sum(decoded.values())) != (cycles, instructions):
        raise RuntimeError("Profile does not match warm interval")
    print("Warm averages per run (cycles until next retirement)")
    print("Function             cycles   instr    gaps")
    for name, total in elapsed.most_common():
        print(f"{name:20s} {total/count:6.2f} {decoded[name]/count:7.2f} {gaps[name]/count:7.2f}")
    print("Largest gaps before retirement per run")
    for pc, total in sites.most_common(10):
        print(f"{total/count:6.2f}  {pc:08x}  {symbols[pc]:16s} {asm[pc]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=32, help="9 to 100 iterations including 8 warm-up runs")
    parser.add_argument("--profile", action="store_true", help="Show V5e function timing and retirement gaps")
    args = parser.parse_args()
    image = prepare()
    with TemporaryDirectory() as tmp:
        d = Path(tmp)
        (d / "board.hex").write_text("\n".join(image[i:i+4].hex() for i in range(0, len(image), 4)))
        for core, options in [("V4e timed", ["-DV4"]),
                              ("V4e fast", ["-DV4", "-Ptb_5407.CYCLE_ACCURATE=0"]),
                              ("V5e", ["rtl/ColdFrostV5e.sv"])]:
            run(["iverilog", "-g2012", "-s", "tb_5407", "-o", d / "sim", "-f",
                 "tb/core.f", *options, "tb/tb_5407.sv"], ROOT)
            trace = args.profile and core == "V5e"
            output = run(["vvp", "sim", f"+runs={args.runs}"] + (["+profile"] if trace else []), d)
            lines = [line.split() for line in output.splitlines() if line.startswith("PASS ")]
            if [line[1] for line in lines] != ["total", "warm"]:
                raise RuntimeError(output)
            for _, scope, n, c, i in lines:
                count, cycles, instructions = map(int, (n, c, i))
                rate = 1e6 * count / cycles
                print(f"{core} {scope:5s} {count:3d} runs {cycles:6d} cycles "
                      f"{cycles/count:.2f} cycles/run  {instructions/count:.2f} inst/run  "
                      f"CPI {cycles/instructions:.4f}  "
                      f"DMIPS/MHz (1757) {rate/1757:.4f}  (1540) {rate/1540:.4f}", flush=True)
            if trace:
                profile(output, count, cycles, instructions)


if __name__ == "__main__":
    main()
