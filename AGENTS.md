# TB376FC Device Agent & Maintainer Guide

This repository contains the open-source board support package, freestanding
`arm64e` kernel drivers, upstream patch stacks, deterministic packaging tools,
and Format 2 porting record (`board.toml` + `porting.toml`) for running
**UniXNU** (iPadOS 27.0.1, build `24A446`) on the **Lenovo Xiaoxin Pad Pro 13
(TB376FC / Qualcomm SM8735P)**.

## Read First

1. [README.md](README.md) — Project overview, quick start, and directory map.
2. [docs/architecture.md](docs/architecture.md) — Boot chain, `24A446` PAC ABI
   bridge, freestanding kernel safety gates, and subsystem boundaries.
3. [docs/hardware-matrix.md](docs/hardware-matrix.md) — Support tiers,
   validation evidence levels, measured baselines, and known limitations.
4. [docs/build-guide.md](docs/build-guide.md) — External asset preparation,
   cross-compilation, GPU addon build, and `--mode prod` / `--mode verify`
   image packaging.
5. [porting.toml](porting.toml) and [proprietary-files.txt](proprietary-files.txt)
   — Structured Format 2 subsystem ownership record, completion status,
   verification evidence, and required device firmware SHA-256 manifest.

## Mandatory Invariants

1. **Zero proprietary binaries or machine leaks**: Never commit Apple OS
   payloads, kernelcaches, TrustCaches, Data seeds, Qualcomm/OEM firmware blobs,
   hardware serial numbers, real MAC/BD_ADDR addresses, or local workstation
   paths. Run `python3 -B tools/check_hygiene.py` before every commit.
2. **Freestanding kernel safety**: All 14 kernel driver archives compile with
   `-Os -mgeneral-regs-only -fno-builtin -fno-stack-protector -Wall -Wextra
   -Werror` and are audited by `tools/build.py` for zero FP/SIMD instructions,
   zero `dc zva` instructions, zero stack-protector imports, zero
   `__mod_init_func` sections (route registration through
   `drivers/common/Tb376fcLateRegistration.cpp`), and zero libc memory builtins
   in `libtb376fc_gpu_kmd.a`.
3. **Production vs verification isolation**: `--mode prod` and `--mode verify`
   share one unified kernel binary. `--mode prod` enforces the 900 B
   `PROD_MAX_BOOT_ARGS_BYTES` gate, strips diagnostic and mute boot-args, keeps
   `Tb376fcUsbDebugLog` disabled, and exposes the 3-interface CDC-NCM USB
   descriptor layout with debug Bulk endpoints `0x02`/`0x82` unconfigured.
4. **Porting record synchronization (`porting.toml`)**: Every non-Markdown
   source, patch, script, policy, or test path in this repository belongs to at
   least one `[[area]]` in `porting.toml`. Whenever a commit modifies non-doc
   files owned by an area, update that area's `findings` or `evidence` in the
   same change so the upstream `Porting record` check passes.

## Required Verification Commands

Run all three checks locally before committing or opening a pull request:

```bash
# 1. Repository hygiene, privacy, and binary-blob gate
python3 -B tools/check_hygiene.py

# 2. All 88 host verification targets (65 ASan+UBSan suites, 11 header checks, 12 tooling checks)
python3 -B tools/test.py

# 3. Upstream Format 2 porting-record validation (when a UniXNU checkout is present alongside)
python3 -B /path/to/UniXNU/scripts/porting-record.py check --device . --base origin/main
```
