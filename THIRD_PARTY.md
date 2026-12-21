# ColdFire emulator and test suite

Jon Mayo (OrangeTide) published the [original project](https://github.com/OrangeTide/the-mechanical-researcher/tree/main/coldfire-emulator)
as part of *The Mechanical Researcher*. ColdFrost distributes its own test
harness. The optional `tb/run_demo.sh` downloads 13 build inputs into the
ignored `tb/build/demo/` directory from the [upstream demo at commit
c2219080](https://github.com/OrangeTide/the-mechanical-researcher/tree/c2219080d78abf57a8a7bb74aa02f18b74239461/coldfire-emulator/demo).

The following notices appear in the downloaded files. Preserve the original
headers when copying them.

| Files | Upstream terms |
| --- | --- |
| `Makefile`, `coldfire.c`, `coldfire.h`, `elf_loader.c`, `elf_loader.h`, `emac_dump.c`, `test_emac.c`, `test_harness.c`, `test_program.c` | Copyright © 2026 Jon Mayo. MIT-0 or public domain |
| `qemu_validate.c`, `test_instructions.c` | Copyright © 2026 Jon Mayo. MIT-0 or public domain, also marked 0BSD or CC0-1.0 |
| `test_coldfire.c` | CC0-1.0 |

See the terms for [MIT-0](https://opensource.org/license/mit-0),
[0BSD](https://opensource.org/license/0bsd) and
[CC0-1.0](https://creativecommons.org/publicdomain/zero/1.0/).

The [accompanying article](https://github.com/OrangeTide/the-mechanical-researcher/blob/c2219080d78abf57a8a7bb74aa02f18b74239461/coldfire-emulator/index.md)
is marked CC0-1.0. The downloaded linker script `link.ld` has no individual
license notice. Whether the article's dedication covers it is unconfirmed.
Keep the downloaded files out of release archives.
