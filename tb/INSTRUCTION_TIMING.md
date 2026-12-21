# V4e instruction timing

The reference is the [MCF548x Reference Manual, Rev. 5](https://www.nxp.com/docs/en/reference-manual/MCF5485RM.pdf#page=105),
section 3.7, Tables 3-11 through 3-20. For the MCF5485, Table 3-19
describes the EMAC and takes precedence over the generic MAC entries
for multiply, MAC and control-register timing. The floating-point
engine also follows [Table 6-25](https://www.nxp.com/docs/en/reference-manual/MCF5485RM.pdf#page=191).

## Reproduce

Run `sh tb/run.sh` from the project root with Python 3 and Icarus Verilog.
It regenerates the microcode and builds [tb_timing.sv](./tb_timing.sv)
for both FPU pipeline settings. To see the per-instruction measurements,
run `vvp tb/build/tb_timing_0 +trace` or `vvp tb/build/tb_timing_1 +trace`.
Each run checks 186 dynamic instruction timings, including loop repetitions,
and 13 warm redirect intervals. The expected values are literals in the
test program, independent of the RTL counters.

## Measurement boundaries

- The scalar bench boots through reset vectors and runs machine code.
  It counts occupied EX clocks across all micro-operations at each checked
  PC. It excludes fetch gaps, data access time before EX, older WB stalls
  and squashed work. TRAP includes both frame writes and the vector read.
  STOP ends with a check that the processor entered its stopped state.
  The trace's `interval` column includes gaps between EX completions.
- Branch miss checks start on the last branch execution edge and end on
  the target's first arrival at EX. They include that branch edge and
  exclude the target edge. The first FBcc clock and the extra predicted
  RTS clock precede this interval. The indexed jump spends one extra
  clock in AG. A JSR stack write can still block the target at WB.
- [tb_core.sv](./tb_core.sv) checks 34 instructions per loop in 34 scalar
  clocks, 18 with dual issue and 17 with branch folding. The folded taken
  branch adds zero clocks in this case.
- [tb_emac.sv](./tb_emac.sv) tests dependent reads and forwarding without
  intervening fetch gaps. [FPU verification](./FPU_VERIFICATION.md)
  measures enabled clocks from command acceptance through arithmetic
  completion. Integer work can overlap those clocks. A single issue slot
  for an FP command does not imply one-clock result latency.

## Reference clocks and representative coverage

| Group | Reference clocks |
| --- | --- |
| Register ALU, shifts, TST, BTST, simple moves, LEA, PEA | 1 |
| Memory-to-memory MOVE | 2 |
| Indexed address | Add 1 for each supported indexed EA |
| BCHG, BCLR, BSET | 2 before indexing |
| MULU, MULS, word or long | 4 before indexing |
| DIVU.W, DIVS.W | 20 before indexing |
| DIVU.L, DIVS.L, REMU.L, REMS.L | 35 |
| MOVEM.L | One per selected register |
| LINK, UNLK | 2, 1 |
| Read SR or CCR, write CCR, write SR | 1, 1, 4 |
| MOVEC, NOP, STOP, CPUSHL | 20, 6, 6, 9 |
| TRAP, RTE | 18, 15 |
| BRA, BSR | 1 issue clock with acceleration, up to 3 per the manual |
| Bcc, FBcc | 1 or 2 on correct prediction, 8 or 9 on a miss. BSUN enable adds 1 to FBcc |
| JMP, JSR through An | 5, plus 1 for indexed addressing |
| RTS | 2 with a correct return prediction, 9 with a wrong prediction, 8 without a prediction |
| MAC, MSAC, parallel load | 1 |
| Write MACSR, MASK | 8, 7 |
| EMAC read | 1 when available, 4 immediately after a dependent write. Saturation or fractional rounding adds 1 for an accumulator read |
| Read FP control register, write FP control register | 1, 6 |
| FMOVE OUT | 2 plus 1 for enabled exceptions, 1 for double or 4 for integer conversion |
| FMOVEM.D load, store | 2n, 1+2n for n selected registers |
| FSAVE, FRESTORE, FNOP | 7, 6, 2 |

## Limits

The tests sample each implemented instruction group. They do not enumerate
all legal encodings, dependency chains, addresses or prediction histories.
The manual assumes available instruction words and ideal operand transfers.
Actual retirement intervals also include serializer refetches, cache fills,
bus waits, MMU activity, hazards and exception dispatch. The fast redirect
path requires a cache hit with translation disabled and an available target
instruction in the line. Split-line targets can take longer. Timings for
faults, HALT or other cases without a comparable table entry are outside
the pass count. No MCF5485 hardware trace or FPGA timing report was used.
The combinational shifter and the cache-to-decode path need device timing
analysis before drawing conclusions about maximum clock frequency.
