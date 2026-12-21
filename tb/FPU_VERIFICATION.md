# ColdFrost V4e FPU verification

## Reproduce the comparison

From the project root in WSL with Python 3 and Icarus Verilog, run

```sh
python3 -B tb/check_fpu.py --samples 128 --seed 5486 --strict-timing
python3 -B tb/check_fpu.py --samples 256 --seed 5485 --strict-timing
sh tb/run.sh
```

The [checker](check_fpu.py) compiles [cf_fpu.sv](../rtl/fpu/cf_fpu.sv)
with both settings of `PIPE`. The [testbench](tb_fpu_accuracy.sv) feeds
identical vectors to the two builds. A numerical difference fails the run.
`--strict-timing` also fails on a cycle mismatch. The regular regression
runs all the directed cases with strict timing and no random samples.

Both runs completed with zero numerical or timing differences. The
14,072 directed cases per setting repeat across seeds. The full project
regression reported 43 passes.

| Seed | Cases per pipeline setting | Eligible for overlap with PIPE=1 |
| --- | ---: | ---: |
| 5486 | 42,744 | 18,133 |
| 5485 | 71,416 | 30,421 |

The vector tests issue commands in
isolation. Separate scheduling tests issue multiple independent operations
in consecutive clocks and check ordered writeback and data dependencies.

## Execution times

Timing follows [MCF548x Reference Manual Rev. 5, Table 6-25](https://www.nxp.com/docs/en/reference-manual/MCF5485RM.pdf#page=191).
The test counts enabled rising edges from `req && ready` through `done`,
including both edges. For a one-clock operation these occur on the same
edge. The destination and FPSR must be available immediately after it.

| Register operation | Manual | PIPE=0 | PIPE=1 |
| --- | ---: | ---: | ---: |
| FMOVE, FABS, FNEG, FTST | 1 | 1 | 1 |
| FADD, FSUB, FMUL, FCMP, FINT, FINTRZ | 4 | 4 | 4 |
| FDIV | 23 | 23 | 23 |
| FSQRT | 56 | 56 | 56 |

The four-cycle stages capture operands, compute an intermediate result,
round, then commit. PIPE=1 accepts independent four-cycle operations
on consecutive clocks if exception enables are clear. Consumers wait for
the last older writer to commit. Other latencies serialize. The divider
generates three quotient bits per iteration. The square-root unit generates
one bit per iteration. Both use the final remainder as sticky information.
Special inputs and exact powers of two keep their operation's latency.

The external data port models the table's adjustments. Double transfers
add a clock, and integer conversion adds four. FMOVE OUT starts at two
clocks and adds one when any exception is enabled. The standalone engine receives an already assembled operand.
In the core, D2 supplies the extra double-precision transfer clock and
the engine uses `SPLIT_DOUBLE=1` to avoid charging it twice. See the
[CPU timing tests](./INSTRUCTION_TIMING.md) for FBcc, control moves,
FMOVEM, FSAVE and FRESTORE. The measurements exclude FPGA clock frequency
and physical silicon equivalence.

## Numerical coverage

The oracle uses exact fractions, integer square roots and squared-midpoint
comparisons. It checks all 28 register opcodes, all four rounding modes,
FPCR precision and instruction overrides. Directed cases include ties,
cancellation, signed zero, infinities, NaNs, denormal inputs, overflow,
underflow and enabled exception priority. External operands and FMOVE OUT
cover byte, word, longword, single and double formats. Each isolated case
starts with FPSR cleared. The test checks the actual binary64 destination,
FPSR, signalled and pending vectors, and applicable store data.

The native register bank uses binary64. The rounding path uses 53 bits
plus guard, round and sticky bits. A wider signed working exponent covers
the full intermediate range. The [ColdFire Programmer’s Reference Manual,
Rev. 3, p. 7-16](https://www.nxp.com/docs/en/reference-manual/CFPRM.pdf#page=230)
specifies the FCMP rule for identical denormals. The new implementation
compares the original operands before flushing them to signed zero. For
two positive denormals with payload 1 and FPCR zero, FPSR is `0x04000100`.
No spurious vector 49 is generated with INEX enabled. The earlier
[patch](fcmp.patch) targets the retired AP040 engine and is historical.

## Integration and diagnostics

The schedule test checks the first writeback edge, ordered results, an
interlocked consumer, a five-clock pause during FSQRT and reset during
FDIV. [Full-core scenarios 52–56](tb_exceptions.sv) check equal and unequal
denormal comparisons, integer retirement during FSQRT, dependent ADD and
DIV, FMOVE OUT, and a deferred inexact trap with its initiating FPIAR.
Both pipeline configurations run these programs.

Input vectors, raw observations and failure lists are in `tb/build/`.
Failure indices are zero-based. Numerical diagnostics give the destination
bits, FPSR, signalled vector, pending vector and left-aligned store data
in hexadecimal. The core separately checks suppressed destination writes.
These directed and seeded tests sample the input space. No board, silicon
trace, synthesis or place-and-route measurement was used.
