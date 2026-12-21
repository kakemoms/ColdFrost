"""Fetch only the upstream files needed by run_demo.sh."""
from hashlib import sha256
from pathlib import Path
from urllib.request import urlopen

REV = "c2219080d78abf57a8a7bb74aa02f18b74239461"
BASE = f"https://raw.githubusercontent.com/OrangeTide/the-mechanical-researcher/{REV}/coldfire-emulator/demo/"
FILES = {
    "coldfire.c": "83ba860a62960b0aa9f5301e5ad34d9359c7aefd721a8aeb70d66cf02a60fd64",
    "coldfire.h": "b7b9ed85e1efe5c06bb6eb1ecd31fd95f0927768bce647e61e995a469c5a7a02",
    "elf_loader.c": "ac08f4b78206987b917368ef00efebd56b3d5f8103fd2f83837d3079e933d02b",
    "elf_loader.h": "4dbb146fd4f821a4c9981a7e10eb86144da77c6867d32c3ae34564d38cd890c8",
    "emac_dump.c": "a258acf3bdd895ddac97249ced499f0c4f3add87b8a90e4609330cec15010ddb",
    "link.ld": "e02f73dcacfefd0b9f425b2fe47b907908c4b17d2f6704b640548c5bdf3b2bff",
    "Makefile": "7bb4a1db2194a2afb248c3095969d595273890f1d98ec2fe232f544fb60c3dde",
    "qemu_validate.c": "6eec3711d3d7f5cfa544b8036c79703d9a366417c7ebb7adfd757287e46fe60b",
    "test_coldfire.c": "ab2a2a3e716fe127493f9a7eb3f8a25d111485da5f3540a67929a35e8ded1661",
    "test_emac.c": "c2025beccdd589e547017c5390844749b72560b0a5fe39a2ebb399863f69b9b9",
    "test_harness.c": "0a15b67fb5efe6d084aea149fd93314c5bfabb7798b0e4f8c3229815742efc98",
    "test_instructions.c": "307eabcaac4b2395c43965d48b50e7b2de8df44bfd7ab4e9a91208141bebad80",
    "test_program.c": "acba59ab69c723465629d40b07c75c5e28e555bd407819042476ae627c316f03",
}

dest = Path(__file__).resolve().parent / "build" / "demo"
dest.mkdir(parents=True, exist_ok=True)
for name, digest in FILES.items():
    path = dest / name
    if path.is_file() and sha256(path.read_bytes()).hexdigest() == digest:
        continue
    print(f"Fetching {name} from OrangeTide at {REV[:8]}", flush=True)
    try:
        with urlopen(BASE + name, timeout=30) as response:
            data = response.read()
    except OSError as error:
        raise SystemExit(f"Cannot download {name}: {error}") from error
    if sha256(data).hexdigest() != digest:
        raise SystemExit(f"SHA-256 mismatch for {name}. Stopping before build.")
    temp = path.with_suffix(path.suffix + ".part")
    temp.write_bytes(data)
    temp.replace(path)
