"""Run from anywhere with Python 3 and Icarus Verilog on PATH."""
import random
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[1]


def vectors(directory, seed):
    """Six checkpoints on all eight D registers, including dependent pairs."""
    rng = random.Random(seed)
    regs = [rng.getrandbits(32) for _ in range(8)]
    rom = [0x2C3C, 0x8080, 0x8000, 0x4E7B, 0x6002]
    for i, x in enumerate(regs):
        rom.extend([0x203C + (i << 9), x >> 16, x & 65535])
    expected = []
    for _ in range(6):
        for _ in range(21):
            a, b = rng.randrange(8), rng.randrange(8)
            x, y = regs[a], regs[b]
            src_dst = (b << 9) | a
            dst_src = (a << 9) | b
            inst, val = rng.choice([
                (0xD080 | src_dst, y + x), (0x9080 | src_dst, y - x),
                (0xB180 | dst_src, x ^ y), (0x8080 | src_dst, y | x),
                (0xC080 | src_dst, y & x), (0x5080 | dst_src, y + (a or 8)),
                (0x5180 | dst_src, y - (a or 8)), (0x2000 | src_dst, x),
            ])
            rom.append(inst)
            regs[b] = val & 0xFFFFFFFF
        for i, x in enumerate(regs):
            rom.extend([0x21C0 + i, 0x2000 + 4 * len(expected)])
            expected.append(x)
    rom.append(0x4AC8)
    assert len(rom) <= 256
    for name, words in (("rom", rom + [0x4E71] * (256 - len(rom))), ("expected", expected)):
        (directory / (name + ".hex")).write_text(" ".join(f"{x:x}" for x in words))


def extension_vectors(directory, seed):
    """Mix byte, word and long loads with extensions, pointer steps and RAWs."""
    rng = random.Random(seed)
    regs = [rng.getrandbits(32) for _ in range(8)]
    rom = [0x2C3C, 0x8080, 0x8000, 0x4E7B, 0x6002, 0x207C, 0, 0x3000,
           0x227C, 0, 0x4000]  # A0 is the load base, A1 is a counter
    for i, x in enumerate(regs):
        rom.extend([0x203C + (i << 9), x >> 16, x & 65535])
    expected = []
    pointer = 0x4000
    for _ in range(6):
        for j in range(4):
            src, dst, acc, ld = rng.sample(range(6), 4)
            kind = rng.randrange(4)
            bits = 16 if kind & 1 else 8
            if j & 1:
                rom.append(0x5289)  # ADDQ.L #1,A1
                pointer += 1
            else:
                code, mask, val = rng.choice([(0x1010, 255, 0x80), (0x3010, 65535, 0x80ff),
                                              (0x2010, 0xffffffff, 0x80ff1234)])
                rom.append(code | (ld << 9))
                regs[ld] = (regs[ld] & ~mask) | val
            rom.append(0x7100 | (dst << 9) | (kind << 6) | src)
            x = regs[src] & ((1 << bits) - 1)
            if kind < 2 and x >= 1 << (bits - 1):
                x -= 1 << bits
            regs[dst] = x & 0xffffffff
            rom.extend([0x4E71] * rng.randrange(2 if j & 1 else 3))
            rom.append(0xD080 | (acc << 9) | dst)
            regs[acc] = (regs[acc] + x) & 0xffffffff
        rom.extend([0x2449, 0x5289, 0x2C0A, 0x2E09])  # A2=A1, A1++, D6=A2, D7=A1
        regs[6:8] = [pointer, pointer + 1]
        pointer += 1
        for i, x in enumerate(regs):
            rom.extend([0x21C0 + i, 0x2000 + 4 * len(expected)])
            expected.append(x)
    rom.append(0x4AC8)
    assert len(rom) <= 256
    for name, words in (("rom", rom + [0x4E71] * (256 - len(rom))), ("expected", expected)):
        (directory / (name + ".hex")).write_text(" ".join(f"{x:x}" for x in words))


def simulate(binary, *args):
    run = subprocess.run(["vvp", str(binary), *args], cwd=binary.parent,
                         capture_output=True, text=True, timeout=30)
    if run.returncode or "PASS V5e" not in run.stdout:
        raise RuntimeError(run.stdout + run.stderr)
    if "+vectors" not in args:
        print(run.stdout, end="")


def main():
    with TemporaryDirectory() as tmp:
        directory = Path(tmp)
        subprocess.run(["iverilog", "-g2012", "-s", "tb_v5e_div", "-o", directory / "divide",
                        "-f", "tb/core.f", "rtl/ColdFrostV5e.sv", "tb/tb_v5e_div.sv"],
                       cwd=ROOT, check=True)
        simulate(directory / "divide")
        for mode in ("dual", "scalar", "no_l2", "skid"):
            binary = directory / mode
            print(mode, flush=True)
            command = [
                "iverilog", "-g2012", "-Wimplicit", "-s", "tb_v5e",
                "-Ptb_v5e.DUAL_ISSUE=" + str(int(mode != "scalar")),
                "-Ptb_v5e.HAS_L2=" + str(int(mode != "no_l2")),
                "-Ptb_v5e.SKID=" + str(int(mode == "skid")),
                "-o", str(binary), "-f", "tb/core.f", "rtl/ColdFrostV5e.sv", "tb/tb_v5e.sv",
            ]
            build = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
            if build.returncode or "warning: Port" in build.stderr or "implicit definition" in build.stderr:
                raise RuntimeError(build.stderr)
            simulate(binary)
            simulate(binary, "+address")
            simulate(binary, "+dependencies")
        print("Zebra L2 invalidate and re-enable")
        simulate(directory / "dual", "+flush")
        simulate(directory / "dual", "+redirect")
        simulate(directory / "dual", "+calls")
        for seed in range(24):
            vectors(directory, seed)
            try:
                simulate(directory / "dual", "+vectors")
            except RuntimeError as error:
                raise RuntimeError(f"seed {seed} failed") from error
        print("PASS 24 integer programs, 1152 register comparisons")
        for seed in range(12):
            extension_vectors(directory, seed)
            for mode in ("dual", "skid"):
                try:
                    simulate(directory / mode, "+vectors")
                except RuntimeError as error:
                    raise RuntimeError(f"{mode} extension seed {seed} failed") from error
        print("PASS 12 extension programs in dual and skid modes, 1152 register comparisons")


if __name__ == "__main__":
    main()
