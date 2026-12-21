"""Integer EMAC reference for demo/test_emac.c run_all(), in snapshot order.

MCF548xRM rev 5 sections 4.2.1 and 4.3.3, CFPRM rev 3 pages 6-10
and 6-13. Use mathematical integers until a specified width boundary.
"""
import csv
from pathlib import Path

OMC, UNSIGNED = 0x80, 0x40
PAV0, N, Z, V, EV = 0x100, 8, 4, 2, 1


def bounds(bits, unsigned):
    limit = 1 << (bits if unsigned else bits - 1)
    return (0 if unsigned else -limit), limit - 1


def wrap(number, bits, unsigned):
    low, _ = bounds(bits, unsigned)
    return low + (number - low) % (1 << bits)


def series(x, y, mode=0, count=1, initial=0, subtract=False, shift=0):
    """One ACC0 sequence after loading the mode and initial accumulator."""
    unsigned = bool(mode & UNSIGNED)
    lo, hi = bounds(32, unsigned)
    product = x * y
    term = wrap(product, 40, unsigned)
    product_overflow = term != product
    term = term << shift if shift >= 0 else term >> -shift
    acc = initial
    pav = False
    for _ in range(count):
        if not (mode & OMC and pav):
            total = acc - term if subtract else acc + term
            acc = wrap(total, 48, unsigned)
            overflow = product_overflow or total != acc
            pav |= overflow
            if overflow and mode & OMC:
                negative = (product < 0) != subtract if product_overflow else total < 0
                acc = lo if negative else hi

        flags = mode
        if pav:
            flags |= PAV0 | V
        if acc & (1 << 47):
            flags |= N
        if acc == 0:
            flags |= Z
        if not lo <= acc <= hi:
            flags |= EV
        # MOVE.L ACC0,Rx clips only the returned value. ACCext01 is
        # read separately and ACC1's extension is zero in these cases.
        out = min(hi, max(lo, acc)) if mode & OMC else acc
        yield out & 0xffffffff, (acc >> 32) & 0xffff, flags


def snapshots():
    yield from series(3, 5)
    yield from series(3, 5)  # MASK only affects address generation
    yield from series(1234, 5678, count=5)
    # All four reads share the status of the last MAC into ACC2.
    for n in (1, 2, 3, 0):
        yield n * 7 * 11, 0, OMC
    yield 6 * 7, 0, 0  # MOVCLR records the pre-clear and post-clear values
    yield from series(3, 5, subtract=True)
    yield from series(3, 5, initial=15, subtract=True)
    for subtract in (False, True):
        for mode in (OMC, 0):
            yield from series(0x40000000, 0x10000, mode, 6, subtract=subtract)
    for mode in (OMC | UNSIGNED, UNSIGNED):
        yield from series(0xc0000000, 0x10000, mode, 6)
    yield from series(0x20000000, 0x20000, OMC, 4, shift=1)
    yield from series(0x40000000, 0x40000, OMC, 4, shift=-1)
    yield from series(2, 2, OMC, initial=0x7fff7fffffff)
    yield from series(2, 2, OMC, initial=-(1 << 47), subtract=True)


def compare(rows, c_rows, report):
    expected = list(snapshots())
    if not len(expected) == len(rows) == len(c_rows) == 60:
        raise ValueError(f"EMAC record counts RTL={len(rows)} manual={len(expected)} C={len(c_rows)}")
    matches = 0
    with Path(report).open('w', newline='') as output:
        writer = csv.writer(output, lineterminator='\n')
        writer.writerow(['record'] + [f'{source}_{field}' for source in ('rtl','manual','emulator')
                                      for field in ('acc','ext','macsr')] + ['manual_match','emulator_match'])
        for i, (row, target, other) in enumerate(zip(rows, expected, c_rows), 1):
            reference = ' '.join(f'{x:08x}' for x in target)
            if row == reference:
                matches += 1
            else:
                print(f'EMAC {i}: RTL {row}, manual {reference}')
            writer.writerow([i] + ['0x'+v for v in (row+' '+reference+' '+other).split()]
                            + [row == reference, row == other])
    print(f'EMAC manual reference {matches}/60 complete records')
    return matches == 60
