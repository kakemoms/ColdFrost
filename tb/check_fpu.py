"""Check V4e arithmetic and conversions with exact integers and rational numbers.

Sources: MCF548x RM rev 5 sections 6.3-6.7 and CFPRM rev 3 ch. 7.
All architectural operands below are IEEE binary64 bit patterns. No host
floating point is used, including for square roots and halfway cases.
"""
import argparse
import random
import subprocess
from collections import Counter, defaultdict
from fractions import Fraction
from math import isqrt
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "tb/build"
SIGN = 1 << 63
ONE = 1023 << 52
INF = 2047 << 52
NAN = SIGN - 1
MIN = 1 << 52
FRAC = MIN - 1

# opcode, cycles in Table 6-25, forced-single opcode, forced-double opcode
OPS = {
    "FMOVE": (0, 1, 0x40, 0x44), "FABS": (0x18, 1, 0x58, 0x5c),
    "FNEG": (0x1a, 1, 0x5a, 0x5e), "FSQRT": (4, 56, 0x41, 0x45),
    "FADD": (0x22, 4, 0x62, 0x66), "FSUB": (0x28, 4, 0x68, 0x6c),
    "FMUL": (0x23, 4, 0x63, 0x67), "FDIV": (0x20, 23, 0x60, 0x64),
    "FINT": (1, 4), "FINTRZ": (3, 4), "FCMP": (0x38, 4), "FTST": (0x3a, 1),
}
BINARY = {"FADD", "FSUB", "FMUL", "FDIV", "FCMP"}
INAN, OPERR, OVFL, UNFL, DZ, INEX, IDE = (1 << i for i in range(14, 7, -1))
PRIORITY = [(INAN, 54), (IDE, 55), (OPERR, 52), (OVFL, 53),
            (UNFL, 51), (DZ, 50), (INEX, 49)]


def scale(e):
    return Fraction(1 << max(0, e), 1 << max(0, -e))


def finite(mag):
    assert mag < INF and (not mag or mag >= MIN)
    return ((mag & FRAC) + MIN) * scale((mag >> 52) - 1075) if mag else Fraction(0)


def rounded(x, sign, mode, sqrt=False):
    """Round a nonnegative magnitude, testing the exact midpoint by squaring."""
    n, d = x.as_integer_ratio()
    if sqrt:
        q = isqrt(n // d)
        exact = q*q*d == n
        cmp = 4*n - (2*q + 1)**2*d
    else:
        q, rem = divmod(n, d)
        exact = rem == 0
        cmp = 2*rem - d
    up = (cmp > 0 or (cmp == 0 and q % 2)) if mode == 0 else mode == (2 if sign else 3)
    return q + int(not exact and up), 0 if exact else INEX


def encode(x, sign, mode, single, control, sqrt=False):
    if not x:
        return sign, 0
    bits, high = (23, 127) if single else (52, 1023)
    low = 1 - high
    e = x.numerator.bit_length() - x.denominator.bit_length()
    e -= x < scale(e)
    if sqrt:
        e //= 2
    # Tininess is detected before rounding. ColdFire never produces subnormals.
    if e < low:
        up = mode == (2 if sign else 3)
        return sign | ((low + 1023) << 52 if up else 0), UNFL | (0 if control & UNFL else INEX)
    q, exc = rounded(x * scale((bits - e) * (2 if sqrt else 1)), sign, mode, sqrt)
    if q == 2 << bits:
        q >>= 1
        e += 1
    if e > high:
        limit = ((high + 1023) << 52) | (((1 << bits) - 1) << (52 - bits))
        inf = mode == 0 or mode == (2 if sign else 3)
        return sign | (INF if inf else limit), OVFL | INEX
    return sign | ((e + 1023) << 52) | ((q - (1 << bits)) << (52 - bits)), exc


def calculate(name, dst, src, mode, single, control):
    """Return a binary64 result and exception bits, after denormal handling."""
    a, b = dst & ~SIGN, src & ~SIGN
    sa, sb = dst & SIGN, src & SIGN
    if b > INF or (name in BINARY and a > INF):
        return NAN, INAN
    if name in ("FMOVE", "FABS", "FNEG"):
        sign = {"FMOVE": sb, "FABS": 0, "FNEG": sb ^ SIGN}[name]
        if b == INF:
            return sign | INF, 0
        return encode(finite(b), sign, mode, single, control)
    if name in ("FINT", "FINTRZ"):
        if b == INF:
            return src, 0
        q, exc = rounded(finite(b), sb, 1 if name == "FINTRZ" else mode)
        return encode(Fraction(q), sb, mode, False, control)[0], exc
    if name == "FSQRT":
        if sb and b:
            return NAN, OPERR
        if b == INF:
            return INF, 0
        return encode(finite(b), sb, mode, single, control, sqrt=True)
    if name in ("FADD", "FSUB"):
        if name == "FSUB":
            sb ^= SIGN
        if a == b == INF and sa != sb:
            return NAN, OPERR
        if INF in (a, b):
            return (dst if a == INF else sb | INF), 0
        x = (-finite(a) if sa else finite(a)) + (-finite(b) if sb else finite(b))
        sign = SIGN if x < 0 else 0
        if not x:
            sign = sa if sa == sb else (SIGN if mode == 2 else 0)
        return encode(abs(x), sign, mode, single, control)
    sign = sa ^ sb
    if name == "FMUL":
        if INF in (a, b):
            return (NAN, OPERR) if not a or not b else (sign | INF, 0)
        return encode(finite(a) * finite(b), sign, mode, single, control)
    assert name == "FDIV"
    if a == b and a in (0, INF):
        return NAN, OPERR
    if a == INF:
        return sign | INF, 0
    if not b:
        return sign | INF, DZ
    if b == INF:
        return sign, 0
    return encode(finite(a) / finite(b), sign, mode, single, control)


def flags(value):
    mag = value & ~SIGN
    return (8 if value & SIGN else 0) | (4 if not mag else 2 if mag == INF else int(mag > INF))


def store(src, fmt, mode, control):
    """Return left-aligned store data and exceptions (MCF548x RM 6.6.1)."""
    mag, sign = src & ~SIGN, src & SIGN
    if fmt in (1, 5):
        value, exc = calculate("FMOVE", 0, src, mode, fmt == 1, control)
        if fmt == 5:
            return value, exc
        exp = (value >> 52) & 2047
        field = 255 if exp == 2047 else exp - 896 if exp else 0
        return (SIGN & value) | (field << 55) | ((value & FRAC) >> 29 << 32), exc
    width = {0: 32, 4: 16, 6: 8}[fmt]
    limit = 1 << (width - 1)
    if mag > INF:
        # Only the selected bytes are architecturally visible.
        return ((1 << width) - 1) << (64 - width), INAN | OPERR
    q, exc = rounded(finite(mag), sign, mode) if mag < INF else (limit + 1, 0)
    number = -q if sign else q
    if not -limit <= number < limit:
        number = -limit if sign else limit - 1
        exc = OPERR
    return (number % (2 * limit)) << (64 - width), exc


def reference(name, op, control, dst, src, kind=0, fmt=0, operand=0):
    single = bool(control & 64) if op < 64 else op == OPS[name][2]
    mode = (control >> 4) & 3
    result = dst
    exc = 0
    # CFPRM rev 3 p. 7-16 gives FCMP a more specific INEX rule than
    # the general IDE rule. Compare before flushing either operand.
    same = dst == src and (kind == 0 or fmt == 5)
    if 0 < src & ~SIGN < MIN or (name in BINARY and 0 < dst & ~SIGN < MIN):
        exc = IDE
        if not (control & IDE or (name == "FCMP" and same)):
            exc |= INEX
        if src & ~SIGN < MIN:
            src &= SIGN
        if dst & ~SIGN < MIN:
            dst &= SIGN
    output = 0
    if kind == 3:
        output, raised = store(src, fmt, mode, control)
        cc = 0
        exc |= raised
    elif name == "FTST":
        cc = flags(src)
        if src & ~SIGN > INF:
            exc |= INAN
    elif name == "FCMP":
        a, b = dst & ~SIGN, src & ~SIGN
        if max(a, b) > INF:
            cc = 1
            exc |= INAN
        else:
            left, right = (-a if dst & SIGN else a), (-b if src & SIGN else b)
            cc = 8 if left < right else 4 if left == right else 0
            if left == right and a in (0, INF) and dst & SIGN:
                cc |= 8
    else:
        value, raised = calculate(name, dst, src, mode, single, control)
        exc |= raised
        cc = flags(value)
        result = value
    accrued = (128 if exc & (INAN | OPERR) else 0) | ((exc & (OVFL | DZ | INEX)) >> 6)
    if exc & UNFL and exc & INEX:
        accrued |= 32
    vector = next((v for flag, v in PRIORITY if control & exc & flag), 0)
    return result, (cc << 24) | exc | accrued, vector, vector, 0 if vector else output


def register_cases(samples, seed):
    rng = random.Random(seed)
    def operand(narrow):
        exp = rng.randrange(963, 1084) if narrow else rng.randrange(1, 2047)
        return (rng.getrandbits(1) << 63) | (exp << 52) | rng.getrandbits(52)

    edge = [0, SIGN, ONE, ONE | SIGN, ONE - 1, ONE + 1, ONE + MIN, ONE + MIN//2,
            ONE + (1 << 28), ONE + (3 << 28), ONE - 53*MIN, ONE - 54*MIN,
            MIN, MIN+1, INF-1, 897 << 52, (897 << 52)-1, (1151 << 52)-1,
            1, SIGN | FRAC, INF, SIGN | INF, INF + 1, 0xfff8123456789abc]
    for name, (base, _, *forced) in OPS.items():
        for control in range(0, 128, 16):
            for op in [base] + forced:
                # Fixed operands include exact ties with even and odd low bits.
                for i, src in enumerate(edge):
                    dst = ONE if i % 2 == 0 else ONE + 1
                    yield name, op, control, dst, src
                for i in range(samples):
                    dst = operand(i % 2)
                    src = operand(i % 2)
                    if i % 4 == 3:
                        src = dst ^ rng.randrange(1, 512)  # near cancellation
                    yield name, op, control, dst, src
            if name in BINARY:
                special = [0, SIGN, ONE, ONE | SIGN, MIN, INF-1, INF, SIGN | INF, 1, NAN]
                for dst in special:
                    for src in special:
                        yield name, base, control, dst, src
            for dst, src in [(ONE, 1), (1, NAN), (INF-1, MIN), (MIN, INF-1),
                             (ONE, 0), (ONE, ONE + 1), (0, 0), (INF, INF), (0, SIGN | ONE)]:
                yield name, base, control | 0x7f00, dst, src


def cases(samples, seed):
    for row in register_cases(samples, seed):
        yield (*row, 0, 0, 0)
    for control in [0, INEX, IDE, IDE | INEX]:
        for a, b in [(1, 1), (1, 2), (1, SIGN | 1), (0, 1), (SIGN | FRAC, SIGN | FRAC)]:
            yield "FCMP", 0x38, control, a, b, 0, 0, 0
            yield "FCMP", 0x38, control, a, b, 2, 5, b
    # Drive the external-operand port directly. Include signed extrema, ties,
    # equal and unequal subnormals, traps enabled individually and in groups.
    for control in [*range(0, 128, 16), INEX, IDE, UNFL, 0x7f00]:
        for name, (op, *_) in OPS.items():
            for src in [1, 2, SIGN | 1, FRAC, ONE, ONE + 1, INF, NAN, MIN, SIGN, INF-1]:
                dst = 1 if src == 2 else src
                yield name, op, control, dst, src, 2, 5, src
            for raw, src in [(0x3fc00000, ONE + MIN//2), (0xbf800000, SIGN | ONE),
                             (1, 1), (0x80000001, SIGN | 1), (0x7f800000, INF),
                             (0x7fc00000, NAN), (0x00800000, 897 << 52)]:
                # For subnormal S inputs use a denormal sentinel. The destination
                # here is normal so an identical-denormal comparison is impossible.
                yield name, op, control, ONE, src, 2, 1, raw << 32
        for fmt, width in [(0, 32), (4, 16), (6, 8)]:
            limit = 1 << (width-1)
            for n in [-limit, -1, 0, 1, limit-1]:
                src, _ = encode(Fraction(abs(n)), SIGN if n < 0 else 0, 0, False, 0)
                yield "FMOVE", 0, control, ONE, src, 2, fmt, (n % (2*limit)) << (64-width)
        for fmt in (0, 1, 4, 5, 6):
            for src in [0, SIGN, 1, SIGN | 1, INF, SIGN | INF, NAN, INF-1, MIN,
                        ONE, ONE + (1 << 28), ONE + MIN//2, SIGN | (ONE + MIN//2),
                        1030 << 52, 1038 << 52, 1054 << 52, SIGN | (1054 << 52)]:
                yield "FMOVE", 0, control, ONE, src, 3, fmt, 0


def simulate(pipe, fast):
    binary = BUILD / (f"accuracy_{pipe}" + ("_fast" if fast else ""))
    trace = binary.with_suffix(".txt")
    subprocess.run(["iverilog", "-g2012", "-Wimplicit", "-Irtl/fpu", "-s", "tb_fpu_accuracy",
                    f"-Ptb_fpu_accuracy.PIPE={pipe}", f"-Ptb_fpu_accuracy.CYCLE_ACCURATE={int(not fast)}",
                    "-o", binary,
                    "rtl/fpu/cf_fpu.sv", "tb/tb_fpu_accuracy.sv"], cwd=ROOT, check=True)
    subprocess.run(["vvp", binary, f"+out={trace}"], cwd=ROOT, check=True, timeout=300)
    return trace.read_text().splitlines()


def check(rows, expected, pipe, fast):
    trace = simulate(pipe, fast)
    if len(trace) != len(rows):
        raise RuntimeError(f"incomplete trace: {len(trace)} of {len(rows)}")
    errors = Counter()
    timings = defaultdict(Counter)
    different = 0
    ordinary = {}
    piped = 0
    failures = BUILD / (f"accuracy_{pipe}" + ("_fast" if fast else "") + "_failures.txt")
    with failures.open("w") as out:
        for i, (row, want, line) in enumerate(zip(rows, expected, trace)):
            name, op, control, dst, src, kind, fmt, _ = row
            *fields, latency, issued = line.split()
            actual = tuple(int(s, 16) for s in fields)
            if kind == 3 and fmt in (4, 6):
                mask = (0xffff if fmt == 4 else 0xff) << (48 if fmt == 4 else 56)
                actual = (*actual[:-1], actual[-1] & mask)
            if actual != want:
                errors[name] += 1
                detail = (f"{i} {name} op={op:02x} fpcr={control:04x} dst={dst:016x} src={src:016x} "
                          f"class={kind} fmt={fmt} got={' '.join(fields)} expected={want[0]:016x} "
                          f"{want[1]:08x} {want[2]:02x} {want[3]:02x} {want[4]:016x}")
                print(detail, file=out)
                if errors[name] == 1:
                    print(detail)
            piped += int(issued)
            # MCF548x RM Table 6-25 and footnotes 1-3, including FPCR
            # precision overrides, exceptional inputs and FMOVE OUT.
            target = 20 if fast and name == "FDIV" else OPS[name][1]
            if kind == 3:
                target = 2 + int(not fast and bool(control >> 8))
            if kind and fast:
                target += int(fmt == 5)  # standalone double transfer
            elif kind:
                target += {0: 4, 1: 0, 4: 4, 5: 1, 6: 4}[fmt]
            if int(latency) != target:
                different += 1
                print(f"{i} {name} class={kind} fmt={fmt} fpcr={control:04x} "
                      f"cycles={latency} expected={target}", file=out)
            if kind == 0 and control < 256 and op == OPS[name][0]:
                timings[name][int(latency)] += 1
                if control == 0 and dst == ONE + 1 and src == ONE + MIN//2:
                    ordinary[name] = int(latency)
    if bool(piped) != bool(pipe):
        raise RuntimeError(f"unexpected pipeline issue count {piped}")
    print(f"PIPE={pipe}: {len(rows)} cases, {piped} pipelined, mismatches {dict(errors)}")
    print("Register cycles, base opcodes, traps disabled. Sample FP0=1+2^-52, FP1=1.5, FPCR=0")
    print("operation  expected   sample  RTL range    differing samples")
    for name, counts in timings.items():
        target = 20 if fast and name == "FDIV" else OPS[name][1]
        total = sum(counts.values())
        misses = total - counts[target]
        print(f"{name:8} {target:8} {ordinary[name]:7} {min(counts):5}-{max(counts):<4}   {misses}/{total}")
    print(f"All forms: {different} timing differences in {len(rows)} operations")
    return sum(errors.values()), different


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=32, help="random cases per opcode and FPCR mode")
    parser.add_argument("--seed", type=int, default=5485)
    parser.add_argument("--fast", action="store_true", help="test the fast V4e and V5e arithmetic schedule")
    parser.add_argument("--strict-timing", action="store_true", help="fail on differences from the selected schedule")
    args = parser.parse_args()
    if args.samples < 0:
        parser.error("samples must be nonnegative")
    BUILD.mkdir(exist_ok=True)
    rows = list(cases(args.samples, args.seed))
    expected = [reference(*row) for row in rows]
    with (BUILD / "fpu_vectors.txt").open("w") as out:
        for _, op, control, dst, src, kind, fmt, operand in rows:
            # Poison the unused register so a broken operand mux cannot pass.
            reg_src = NAN if kind == 2 else src
            print(f"{op:02x} {control:04x} {dst:016x} {reg_src:016x} "
                  f"{kind:x} {fmt:x} {operand:016x}", file=out)
    results = [check(rows, expected, pipe, args.fast) for pipe in (0, 1)]
    if any(misses for _, misses in results):
        print("Timing differences observed against the selected schedule")
    if any(errors for errors, _ in results):
        raise SystemExit("FPU numerical mismatch; see tb/build/accuracy_*_failures.txt")
    print("PASS V4e FPU register results, conversions, FPSR and exception vectors")
    if args.strict_timing and any(misses for _, misses in results):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
