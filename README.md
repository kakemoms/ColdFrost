# ColdFrost

**ColdFrost is a SystemVerilog implementation of a ColdFire V4e CPU core.**
It targets the ISA_B instruction set used by the NXP MCF5485 and builds on
[AP68060](https://github.com/apolkosnik/AP68060).

You can run small bare-metal programs in simulation, inspect bus transactions
and exceptions, and measure how instruction pairing, branch prediction and
memory stalls affect execution. The included tests cover integer arithmetic,
the enhanced multiply-accumulate unit (EMAC), floating point and the MMU.

**Project status** — Experimental RTL with a working simulation suite.
Instruction coverage is partial. The project models the CPU and includes
testbench memory. A complete MCF5485 system with on-chip peripherals, a
board-ready FPGA build and cycle equivalence to silicon remain outside
the verified scope.

## Run your first program

Use Linux or Ubuntu under WSL. The quick start uses Icarus Verilog
(tested with version 12) and the generated tables included in `rtl/gen/`.
On Ubuntu, install the simulator and Python for the regression suite.

```sh
sudo apt install iverilog python3
```

From the repository root, compile the core and run the smoke test.

```sh
mkdir -p tb/build
iverilog -g2012 -s tb_core -o tb/build/smoke -f tb/core.f tb/tb_core.sv 2>tb/build/smoke.log
vvp tb/build/smoke +smoke
```

The [testbench](tb/tb_core.sv) supplies the reset vectors and a six-instruction
program. It loads 42 into D0, adds one, executes two NOPs, writes **43** to
address `0x2000` and halts. The bench checks the write and the halt address.
A successful run prints a line like this one.

```text
PASS core: 1 stores, 16 reads, 6 retired, 0 pairs (longest run 0), 97 cycles, halted pc=0000100c
```

If compilation fails, check `tb/build/smoke.log`. To see what happens on each
clock or try a different workload, reuse the same simulation binary.

```sh
vvp tb/build/smoke +smoke +trace
vvp tb/build/smoke +integer
vvp tb/build/smoke +emac
vvp tb/build/smoke +fpu
vvp tb/build/smoke +mmu
vvp tb/build/smoke +branch
```

The branch test measures a warm loop. With the default settings, 34
instructions take 17 clocks per iteration. The full regression repeats
the loop with branch folding disabled and with scalar issue.

## Run the verification suites

| Command | What it checks |
| --- | --- |
| `sh tb/run.sh` | Regenerates the decode and microcode tables, then tests the CPU, optional units, exceptions and instruction timing |
| `sh tb/build_core.sh` | Runs the CPU programs across several configurations using the current tables |
| `sh tb/run_demo.sh` | Runs bare-metal tests on ColdFrost and compares the results with OrangeTide's emulator, QEMU and an independent EMAC reference |

From PowerShell with WSL installed, run `wsl.exe --exec sh tb/run.sh`.
Build outputs and logs go to `tb/build/`.

For the optional demo suite, install the additional Ubuntu packages and run
the comparison from the repository root.

```sh
sudo apt install build-essential gcc-m68k-linux-gnu binutils-m68k-linux-gnu qemu-user
sh tb/run_demo.sh
```

On the first run, the script downloads 13 files from
[OrangeTide's ColdFire demo at commit `c2219080`](https://github.com/OrangeTide/the-mechanical-researcher/tree/c2219080d78abf57a8a7bb74aa02f18b74239461/coldfire-emulator/demo).
It checks each file's SHA-256 digest before building. The files stay in
`tb/build/demo/`, which Git ignores. Later runs work offline while the
verified files remain there. Missing or changed files are downloaded again.
The standard `sh tb/run.sh` suite needs no download.

The [demo results](tb/DEMO_RESULTS.md) explain why the MCF5485-compatible
build runs 149 of the original 162 instruction checks. The other 13 use
legacy or ISA_C opcodes and are tested separately for illegal-instruction
exceptions. The extended EMAC test checks all 60 records against the
[manual-based reference](tb/emac_reference.py).

## Use the core in your own simulation

Start with [ColdFrost.sv](rtl/ColdFrost.sv) and the ordered
[source list](tb/core.f). For a small assembly test, follow the instruction
and expected-store examples in [tb_core.sv](tb/tb_core.sv). For C programs,
[tb_demo.sv](tb/tb_demo.sv) shows how to connect memory, provide the initial
stack pointer and program counter, and use `TRAP #0` to signal completion.
The external bus and parts of the cache controls retain AP68060 behavior.

The main parameters are set when instantiating `ColdFrost`.

| Parameter | Default | Effect |
| --- | ---: | --- |
| `DUAL_ISSUE` | 1 | Pairs eligible register instructions with a MOVE |
| `BRANCH_FOLD` | 1 | Folds eligible predicted branches with dual issue |
| `HAS_FPU` | 1 | Includes the V4e floating-point unit |
| `FPU_PIPE` | 0 | When enabled, overlaps independent four-cycle FP operations |
| `HAS_MMU` | 1 | Includes the software-managed MMU. Reset starts in physical mode |

## Technical documentation

- [Architecture and implementation notes](CORE_NOTES.md) cover the pipeline, exceptions, caches, configuration and known limitations.
- [Instruction timing](tb/INSTRUCTION_TIMING.md) describes the measurement boundaries and comparison with the MCF548x timing tables.
- [Floating-point verification](tb/FPU_VERIFICATION.md) covers arithmetic, rounding, exceptions and latency.
- [Instruction definitions](tools/isa.py) and the [microcode generator](tools/ucode.py) define the supported instructions and generate the RTL tables.

The main architecture references are NXP’s [MCF548x Reference Manual](https://www.nxp.com/docs/en/reference-manual/MCF5485RM.pdf)
and [ColdFire Family Programmer’s Reference Manual](https://www.nxp.com/docs/en/reference-manual/CFPRM.pdf).

## Credits and license

ColdFrost derives from [apolkosnik/AP68060](https://github.com/apolkosnik/AP68060).
Many internal RTL modules retain their upstream names. The core is distributed
under the [GNU General Public License, version 2 or later](LICENSE).

The original ColdFire emulator and bare-metal test suite come from
[Jon Mayo (OrangeTide), *The Mechanical Researcher*](https://github.com/OrangeTide/the-mechanical-researcher/tree/main/coldfire-emulator).
ColdFrost adds the RTL simulation harness and an independent EMAC reference
model. See [third-party notices](THIRD_PARTY.md) for the upstream revision
and the separate license terms for the demo files.
