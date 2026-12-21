# ColdFrost architecture and verification notes

See the [project README](README.md) for the quick start. These notes cover
the MCF5485 target, implementation choices and simulation results.
Use [tb/core.f](tb/core.f) from the repository root for the active source
list. Many internal modules retain their AP68060 names.

## Optional V4e units

`ColdFrost #(.HAS_FPU(1), .HAS_MMU(1))` is the default. Set either parameter
to zero independently at elaboration. Neither switch changes the ISA to V5e
or selects an exact MCF5407 configuration. The common decoder ROM still
contains FPU routines. The legacy address translation caches and walker in
the memory system are not the V4e MMU; legacy page translation is held off.
See the [MCF548x Reference Manual, Rev. 5](https://www.nxp.com/docs/en/reference-manual/MCF5485RM.pdf),
chapters 5 and 6.

- `HAS_FPU=1` instantiates the [V4e engine](./rtl/fpu/cf_fpu.sv) with
  double precision at reset. The V4e decoder accepts FMOVE (including
  individual control registers), FADD, FSUB, FMUL, FDIV, FSQRT, FABS, FNEG,
  FINT, FINTRZ, FCMP, FTST and FBcc, including FNOP. Packed and extended
  operands are rejected. `FPU_PIPE` allows overlapping independent
  four-cycle operations. `HAS_FPU=0` removes the engine and directs
  its opcodes to vector 11. See [floating-point state](#v4e-floating-point-state)
  for FMOVEM.D, FSAVE and FRESTORE.
- `HAS_MMU=1` instantiates the [software-managed MMU](./rtl/cf_mmu.sv).
  Reset starts in physical mode. Keep `mdis_n` high for virtual mode. Write
  ASID (`0x003`) and MMUBAR (`0x008`) with MOVEC. MMUBAR bits 31:16 select
  a 64 KiB window and bit 0 makes it visible. Use aligned supervisor longword
  accesses to MMUCR, MMUOR, MMUSR, MMUAR, MMUTR and MMUDR at offsets
  `0x00`, `0x04`, `0x08`, `0x10`, `0x14`, `0x18`. Install instruction
  and data mappings before setting MMUCR.EN and follow that write with NOP.
  Slots 0–31 map instructions and 32–63 map data. The TLB supports 1 KiB,
  4 KiB, 8 KiB and 1 MiB pages, ASIDs, shared entries, permissions, locks,
  indexed access, search and invalidation. `HAS_MMU=0` bypasses translation,
  removes the MMU window and rejects both MOVEC selectors with vector 4.
- Virtual mode currently bypasses both caches. MMU register accesses stall
  younger operations. ACR overrides, correct split accesses across mappings,
  and precise replacement timing remain
  incomplete. Do not rely on this model for isolation or OS boot validation.

The regression builds all four combinations. Run `vvp tb/build/core +fpu`,
`+mmu` or `+mmu_fault` after the full build to repeat the floating-point,
translated fetch/load or protected-store programs. The fault test stops at
exception detection. [tb_mmu](./tb/tb_mmu.sv) checks mapping boundaries,
ASID, supervisor protection, invalidation, squashed writes and bypass.

## V4e floating-point state

The [FPU interface](./rtl/ap68060_fpif.sv) follows MCF548x Reference Manual
Rev. 5 chapter 6 and ColdFire Family Programmer's Reference Manual Rev. 3
chapters 7–8. FMOVEM.D transfers selected FP0–FP7 in ascending order, eight
bytes each, without rounding or changing FPSR. Bit 7 selects FP0. Use `(An)`
or `(d16,An)`, or `(d16,PC)` for loads only. Empty and dynamic lists and
auto-update addressing trap to vector 11. Loads stage the entire list before
writing registers so a later read fault can be retried.

Privileged FSAVE writes four longwords: format/vector/FPCR, operand high,
operand low and FPSR. It then clears FPCR. FRESTORE accepts NULL (`0x00`),
IDLE (`0x05`) and EXCP (`0xE5`); other formats raise vector 14. NULL resets
the FPU. Non-null restores leave FPIAR and the data registers unchanged.
Pending exceptions come from FPCR enables and FPSR status, not the saved
vector. Save FPIAR separately if a context switch must preserve it.

Register arithmetic writes the default result and defers enabled exceptions
to the next arithmetic instruction or FBcc. Control transfers, FMOVEM.D and
state frames remain accessible. An enabled FMOVE OUT exception suppresses
the destination write and stacks the continuation PC. FPCR selects single
or double precision and nearest-even, zero, minus-infinity or plus-infinity
rounding. Denormal inputs are treated as signed zero for arithmetic; raw
FMOVEM.D transfers preserve their bits.

[tb_exceptions](./tb/tb_exceptions.sv) exercises both `FPU_PIPE` settings,
including vectors 48–55, faulting multiword loads, deferred exceptions,
dependent operations and integer execution during FSQRT.

## V4e instruction timing

[Timing verification](./tb/INSTRUCTION_TIMING.md) compares the core with
MCF548x Reference Manual Rev. 5, section 3.7. Run `sh tb/run.sh` to test
both FPU configurations. The [scalar timing bench](./tb/tb_timing.sv)
checks execution clocks and warm-cache branch recovery separately. The
full-core loop tests also check paired issue and branch folding.

## V4e floating-point execution timing

The active [engine](./rtl/fpu/cf_fpu.sv) stores eight binary64 registers.
It rounds with a 56-bit significand including guard, round and sticky bits.
The former `rtl/fpu/ap040_fpu.v` remains available for reference outside
the active file list. Use [tb/core.f](./tb/core.f) for the current build.

| Register operation | Enabled clocks from acceptance through writeback |
| --- | ---: |
| FMOVE, FABS, FNEG, FTST | 1 |
| FADD, FSUB, FMUL, FCMP, FINT, FINTRZ | 4 |
| FDIV | 23 |
| FSQRT | 56 |

Both pipeline settings use the same execution times. `FPU_PIPE=0` is the
default and serializes commands. With `FPU_PIPE=1`, independent four-cycle
commands can enter the engine on consecutive clocks when traps are disabled.
Dependencies stall until the older result commits. Integer instructions can
continue while the FPU runs. The backend waits for pending results before
reading control state, testing conditions or transferring raw registers.

The [verification report](./tb/FPU_VERIFICATION.md) describes the external
operand adjustments and the measurement boundary. Full instruction times
also depend on microcode, fetch, memory and pipeline stalls. Run
`python3 -B tb/check_fpu.py --samples 128 --seed 5486 --strict-timing`
in WSL for the larger comparison. The regular regression includes the
directed arithmetic and timing tests.

## V4e exceptions and restart

After reset synchronization and a 16-clock hold, the core reads SSP and PC
from addresses 0 and 4. SR starts at `0x2700`. SR.S selects SSP or USP for
A7; SR.M does not select another stack. Supervisor code can transfer USP
with MOVE or write OTHER_A7 with MOVEC. VBR is aligned to 1 MiB.

Exception entry uses the MCF548x two-longword frame (sections 3.8–3.9).
The new SSP is `(old SSP & ~3) - 8`. The longword at SSP contains format
`4 + (old SSP & 3)`, FS[3:2], vector, FS[1:0] and the saved SR. SSP+4 holds
the faulting PC for synchronous integer faults or the continuation PC for
TRAP, trace and interrupts. RTE validates the format before restoring PC,
SR and the original SSP alignment. Invalid frames raise vector 14. Faults
during stacking, vector lookup or the initial handler opcode fetch halt
the core until reset. Level 7 is edge-latched; levels 1–6 use the SR mask.
The existing external bus supplies the interrupt acknowledge response.

The [retirement file](./rtl/cf_retire_file.sv) holds integer register updates
until the last micro-operation. A fault discards pending updates, allowing
an MMU handler to map the missing page and retry with RTE. This does not
undo external writes or device side effects. Buffered write errors, split
accesses, and floating-point exception timing are not fully modeled.

[tb_exceptions](./tb/tb_exceptions.sv) checks frames in bus memory, all four
stack alignments, user/supervisor transitions, interrupt responses, trace,
fault-on-fault halts, odd control transfers, MOVEM rollback, instruction and
data TLB faults, and retries of a load and a memory-to-memory MOVE. Run
`vvp tb/build/tb_exceptions +trace` after the full build to see frame writes.

## Dual issue

`DUAL_ISSUE=1` (default) enables V4-style MOVE folding. This is a limited
second execution lane, not two unrestricted pipelines or a cycle-exact 5407.
Set `DUAL_ISSUE=0` for scalar operation. See the [MCF5407 product brief](https://www.nxp.com/docs/en/fact-sheet/MCF5407PB.pdf),
section 1.3.1.2. The following pairing policy is specific to ColdFrost:

- [D1](./rtl/ap68060_decode.sv) can consume two adjacent single-word
  instructions in one cycle. The MOVE lane accepts `MOVEQ`, `MOV3Q` to Dn
  and `MOVE.L Dn,Dm`. Both words must be present and fault-free, with no
  taken-fetch markers or single-step trace enabled.
- A MOVE can follow register long ADD, SUB, AND, OR, EOR, ADDQ, SUBQ,
  SATS, register MVS/MVZ or another eligible MOVE. It cannot read the
  first result or overwrite the first destination.
- A MOVE can precede register long ADD, SUB, AND or OR. The address ALU
  forwards the MOVE result directly to the execution ALU when it is the
  source. Same-destination pairs always fall back to scalar issue.
- [D2](./rtl/ap68060_useq.sv) carries the MOVE on the address-update path.
  The [backend](./rtl/ap68060_backend.sv) interlocks older writers, uses
  both register write ports and commits or flushes the pair together.
  The younger instruction determines NZVC; MOVE preserves X. Interrupts
  are sampled after the pair. Memory, non-folded branches and trapping instructions
  issue separately. `dbg_retire` indicates a retiring group; count one more
  instruction when `dbg_retire_pair` is high on the same clock.

## V4e enhanced multiply-accumulate unit

The [EMAC](./rtl/cf_mac.sv) provides four 48-bit accumulators. `MAC.W`,
`MSAC.W`, `MAC.L` and `MSAC.L` can target any of ACC0–ACC3, with or without
an accompanying longword load. Register transfers include accumulator copies,
`MOVCLR.L`, ACCext01, ACCext23, MACSR and MASK. The later EMAC_B instructions
that update two accumulators with one product are not enabled.

- Integer mode places the two extension bytes above each 32-bit accumulator.
  Fractional mode places one above and one below. Each extension pair packs
  the odd accumulator into the upper half and the even one into the lower half.
- MACSR bits 11:8 hold sticky per-accumulator overflow flags (PAV3–PAV0).
  Bits 7:4 control saturation, signed/unsigned or fractional output width,
  fractional mode and rounding. `MOVE.L MACSR,CCR` transfers NZV and maps
  extension overflow (EV) to carry, clearing X.
- Integer products are checked for 40-bit overflow before scaling. A result
  outside the 32-bit output range can set EV without overflowing the 48-bit
  accumulator. Fractional mode ignores scaling and supports ties-to-even
  rounding of the product and 16- or 32-bit readback.
- Masked loads use the low 16 MASK bits with an implicit upper `0xffff`.
  Postincrement masks the updated pointer, not the original access. A fault
  cancels the load, pointer update and accumulation together.
- Consecutive arithmetic instructions can issue every clock. The model uses
  forwarded results and tracks busy accumulators for three clocks rather than
  implementing four physical multiplier stages. A dependent accumulator read
  waits for the remaining busy clocks, plus one for saturation or rounding.
  MACSR writes occupy eight clocks and MASK writes occupy seven.
  A masked address calculation waits for older MASK writes to commit.

References: [MCF548x Reference Manual](https://www.nxp.com/docs/en/reference-manual/MCF5485RM.pdf),
sections 3.7.6 and 4; [ColdFire Programmer’s Reference](https://www.nxp.com/docs/en/reference-manual/CFPRM.pdf),
sections 1.4 and 6.

## Branch prediction and folding

`BHT_AW` and `BTB_AW` independently select the index widths (1 through 8,
default 8). The direction predictor has `2**BHT_AW` two-bit counters. The
target buffer has `2**BTB_AW` indices with two instruction slots per index.
For example, `ColdFrost #(.BHT_AW(7), .BTB_AW(6), .LOOP_PRED(1))` selects
128 counters, 64 target indices and the optional loop-exit predictor.
`LOOP_PRED` defaults to 0. The inherited CACR bit 23 enables target lookup;
the benchmark writes `0x00808000` to enable both target and instruction caches.

With `DUAL_ISSUE=1` and `BRANCH_FOLD=1` (both default), a direct BTB hit
can start the target lookup in the same cycle. D1 may combine a register
`ADDQ.L` or `SUBQ.L` with a short conditional branch when the predicted
direction and target agree. Trace, faults and odd targets prevent folding.
EX checks the condition against the arithmetic result's flags and trains
the predictor at the branch PC. On a not-taken exit, the arithmetic result
commits and execution resumes after the branch. `dbg_retire_pair` counts
these pairs as well as MOVE pairs. `BRANCH_FOLD=0` disables both the direct
lookup path and arithmetic/branch folding while retaining MOVE pairing.

The [fetch unit](./rtl/ap68060_fetch.sv) buffers 12 instruction words while
keeping the eight-word decode window. The extra space lets fetch accept
in-flight reads while D1 consumes pairs. The 16 KiB instruction cache has
256 sets, four ways and 16-byte lines. It starts disabled. The cached tests
hold `cdis_n` high and use `MOVEC D6,CACR` with D6 set to `0x00008000`.
This uses the inherited cache-enable bit, not a complete ColdFire CACR model.

During a wrapping four-longword refill, fetch can forward each valid beat
that matches the next fetch address without waiting for the whole line.
Redirected, erroneous or cache-inhibited beats cannot use this bypass.
Only a successful refill installs the line.

## Run from the project root

In Ubuntu WSL install `python3` and `iverilog` (tested with Icarus 12.0).
From PowerShell run `wsl.exe --exec sh tb/run.sh`, or from WSL run
`sh tb/run.sh`. GNU `binutils-m68k-linux-gnu` is optional for assembling
examples with `m68k-linux-gnu-as -mcpu=5485`.

The script regenerates [rtl/gen](./rtl/gen/) and places temporary simulator
files and compiler logs in `tb/build/`. [tb_predec](./tb/tb_predec.sv) checks
all 65,536 instruction words against the Python table. This tests generator
consistency, not independent ISA conformance. [tb_decode](./tb/tb_decode.sv)
feeds hand-selected instructions into D1 one word at a time and checks FIFO
timing, lengths, exception vectors and exception dispatch.

[tb_core](./tb/tb_core.sv) compiles the full processor using [core.f](./tb/core.f)
and supplies the reset vectors and a small program over the bus. It executes
`MOVEQ #42,D0`, `ADDQ.L #1,D0`, two NOPs, `MOVE.L D0,$2000.W` and HALT.
The bench checks the bus write address, size and value (43), and the halt PC
(`0x100C`). Caches and address translation are disabled for this run. This is a boot and
integer datapath smoke test, not a full processor conformance test.

The same bench runs a second program (`+integer`) checking MOV3Q, MVS,
MVZ, SATS and signed/unsigned long DIV and REM through bus stores of results
and CCR snapshots. Distinct register fields select REM: only the remainder
register is written, while N and Z reflect the quotient. Equal fields select
DIV. The program also checks signed overflow and dividend preservation.

`+mac` and `+mac_cached` each check 33 result stores, covering the MAC
registers, arithmetic, scaling, rounding, saturation, CCR transfer, wrong-path
execution and all four load addressing modes. `+mac_fault` injects a data
bus error and checks writeback suppression at exception entry.
`+emac` and `+emac_cached` each check 35 additional stores across all four
accumulators, including extension transfers, copies, clearing, saturation,
overflow flags and parallel loads. [tb_emac](./tb/tb_emac.sv) separately
checks consecutive arithmetic, read delays, rounding and squashed writes.

`+pairs` and `+burst` run in both configurations. The former checks register
dependencies, flags, branch recovery, store data and retirement count. The
latter uses a divide to let the fetch queue fill before a stream of ADDQ/MOVEQ
pairs. It requires at least three consecutive dual retirements. Cycle counts
include boot, uncached fetches, stores and halt; the bus can limit throughput
even when the execution lanes retire two instructions per clock.

`+cached` and `+uncached` run eight iterations of 16 ADDQ/MOVEQ pairs,
checking the final stores and 280 retired instructions including HALT.
The Icarus bench measured these totals from boot through halt:

| Configuration | Cycles | Longest run of paired retirements |
| --- | ---: | ---: |
| Cached dual | 369 | 16 |
| Cached scalar | 479 | 0 |
| Uncached dual | 885 | 1 |

The cached dual test requires 32 instructions in 16 consecutive clocks
in the warm loop, not two instructions per clock across the whole program.
The deeper queue also fetched one extra speculative line in this benchmark.
`+cached_fault` injects a bus error on the second refill beat; `+cached_inhibit`
asserts cache inhibit on the first. Both check that the partial line stays
invalid, fetch resumes at `0x1814` and a later refill installs set 129.

`+branch` runs the same loop with the target cache enabled. The bench checks
the spacing between commits at the loop head after warm-up:

| Configuration | Cycles per 34 instructions | Boot through halt |
| --- | ---: | ---: |
| Scalar | 34 | 442 |
| Dual, branch folding off | 18 | 330 |
| Dual, branch folding on | 17 | 323 |
| Dual, 128 counters, 64 target indices, loop predictor on | 17 | 323 |

These are Icarus simulation cycles, not FPGA clock rates. The direct target
path needs timing analysis on the intended device. `+recovery` checks nested
loops, nested BSR/RTS calls, mixed carry outcomes from a fixed bit pattern,
and an ADDQ/BMI loop with final CCR verification. Scalar and dual runs must
retire the same 304 instructions and produce the same seven result stores.

To rerun just the CPU using the current generated ROMs, run
`sh tb/build_core.sh` in WSL. Add `+trace` for a cycle trace. The build rejects
implicit nets and port-width warnings; Icarus sensitivity and synthesis
diagnostics are retained in `tb/build/core.log`.

## Scope

- [isa.py](./tools/isa.py) selects instructions, sizes and effective
  address combinations. [ucode.py](./tools/ucode.py) emits only selected
  routines plus internal exception and known-target JSR entries. Unused
  AP68060 routine definitions remain in the Python source, not the ROM.
- [D1](./rtl/ap68060_decode.sv) checks [extension words](./rtl/cf_v4_extensions.svh)
  before dispatch. Unsupported opcodes use vector 4 or the inherited A/F-line
  traps. MOVEC is write-only and limited to CACR, VBR, OTHER_A7 and the optional
  ASID and MMUBAR selectors. Indexed
  operands require brief format, long index, scale 1, 2 or 4.
- ColdFire additions such as INTOUCH and debug commands still need
  implementation.
- Cache controls and bus logic still reflect AP68060.

Reference: [ColdFire Family Programmer’s Reference Manual, Rev. 3](https://www.nxp.com/docs/en/reference-manual/CFPRM.pdf),
chapters 2–4, especially the MOVE source/destination restrictions.
