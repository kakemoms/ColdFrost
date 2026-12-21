# ColdFrost comparison with the ColdFire emulator demo

Run `sh tb/run_demo.sh` from the project root. It downloads and verifies the
[pinned demo files](../THIRD_PARTY.md) in `tb/build/demo`, reusing verified
files on subsequent runs. It then uses the upstream Makefile and runs
[the RTL bench](tb_demo.sv) and [comparison script](demo.py).
This run used GCC 15 for m68k with the supplied `-mcpu=5475` target,
QEMU user mode with `-cpu cfv4e`, and Icarus Verilog. The comparison
target is the MCF5485, which shares the V4e ISA_B core.
The host C smoke test passed 72 checks on the software emulator.
These include host API behavior and are excluded from the RTL totals.

| Bare-metal program | ColdFrost | Simulated clocks | Comparison |
| --- | --- | ---: | --- |
| test_program | 5/5 | 10,288 | C emulator and QEMU validation agreed on 55, 21, 5050, 2645, 1414 |
| test_instructions, original | 138 passed, 0 failed before vector 4 at 0x120ac | 12,259 | C emulator completed 162/162. QEMU builds only the first 138 and passed all |
| v4e, two calls omitted | 149/149 | 13,106 | Same filtered build passed 149/149 on C emulator |
| test_emac | 12/12 records | 2,948 | Exact ACC, extension and MACSR agreement with QEMU and C |
| test_emac_full | 60/60 against the manual-based model | 13,615 | 14/60 equal to the C emulator. Includes the 12 QEMU cases above |

The harness counts clocks from reset release to exception entry. The
programs signal completion with TRAP #0, vector 32. The original suite
instead stops on EXG D0,D1 (0xc141). The runner checks the intermediate
counters in this case. The filtered build removes the calls to test_legacy
and test_isac, retaining the 11 EMAC checks. A separate one-instruction
probe for each excluded check raised vector 4 as expected for the four
legacy EXG/ROR checks and nine ISA_C FF1/BYTEREV checks. Repeated opcodes
are included. These probes test decoding, not the excluded arithmetic.

## Interpreting the full EMAC comparison

[All 60 records](demo_emac.csv) are in execution order. Each run writes
an updated comparison to `tb/build/demo/demo_emac.csv`. The
[reference model](emac_reference.py) computes the expected three words
for each snapshot from the operands and mode in the original test.
The full test requires exact equality of all 180 words. The C emulator
comparison is reported independently. The rules come from the
[MCF548x manual, sections 4.2.1 and
4.3.3](https://www.nxp.com/docs/en/reference-manual/MCF5485RM.pdf#page=118)
and the [family programmer's manual, Table 1-5](https://www.nxp.com/docs/en/reference-manual/CFPRM.pdf#page=20).

- Records 1–14 agree, including MSAC and zero detection.
- Records 15–58 exercise products too large for 40 bits. All 44 RTL
  records set V and PAV0. Record 15 multiplies 0x40000000 by 0x10000,
  producing 2^46. With signed saturation enabled the RTL reports ACC
  0x7fffffff and MACSR 0x182. This matches the documented product
  overflow and saturation rules. The C code checks only the combined
  48-bit result and uses bit 12 for PAV0, where the manual specifies
  bit 8.
- Records 39–44 were the six failures against the manual-based model
  before the RTL fix. The unsigned saturation limit in section 4.2.1
  is 0xffffffff. Zero-extending this value into 48 bits gives an extension
  of zero. The result has bit 47 clear and fits in 32 unsigned bits,
  so N and EV are clear. OMC, S/U, PAV0 and V give MACSR 0x1c2.
- Record 59 adds four to 0x7fff7fffffff. The resulting 0x7fff80000003
  fits in 48 bits and sets EV. With OMC enabled, the
  [MOVE from ACC rule on page 6-13](https://www.nxp.com/docs/en/reference-manual/CFPRM.pdf#page=193)
  clips the signed read to 0x7fffffff. ACCext01 remains 0x7fff and
  MACSR remains 0x81. [Direct tests](tb_emac.sv) disable OMC and
  reread the low word to check that positive and negative clipping
  preserve the original accumulator.
- Record 60 underflows the signed 48-bit accumulator. RTL reports
  0x80000000 and MACSR 0x18a, consistent with negative saturation and
  the specified overflow flags.

The clocks describe this simulated bus and reset sequence. The project
has no physical MCF5485 trace for these runs. The suite does not establish
elapsed time on a board. These 60 snapshots cover integer EMAC cases.
They do not establish silicon equivalence or cover fractional modes.
