# Contributing to TB376FC Board Support for UniXNU

Thank you for your interest in contributing to this open-source board support
package for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**.

## Legal & External-Asset Policy

This repository stores **source code, build scripts, ABI descriptors, and
unified patches only**. Pull requests must **never** include:

- Proprietary Apple OS payloads, kernelcaches, frameworks, SDKs, or TrustCaches.
- Qualcomm or OEM firmware blobs (`.mbn`, `.bin`, `.fw`, `.tlv`, `.nvm`, `.img`).
- Private signing keys, credentials, Wi-Fi passphrases, hardware serial numbers,
  real factory MAC/BD_ADDR values, or local workstation paths.

## Licensing & SPDX Headers

- Original code, scripts, and documentation are licensed under
  **BSD-2-Clause-Patent** (see [LICENSE](LICENSE)).
- Every new source, header, assembly, Metal, Python, or workflow file must carry
  an `SPDX-License-Identifier:` header on line 1 (or line 2 after a shebang):
  - `SPDX-License-Identifier: BSD-2-Clause-Patent` for original TB376FC files.
  - `SPDX-License-Identifier: MIT` only when deriving from or extending
    MIT-licensed upstream `Adreno740` / `AdrenoMetal` components under
    `drivers/gpu/`.
- Upstream patch series under `patches/` follow the respective upstream project
  licenses (`APSL-2.0` for XNU, `MIT` for AdrenoMetal / Turnip / Metal2Vulkan,
  `BSD-2-Clause-Patent` for UniXNU).

## Kernel & Hardware Safety Invariants

All kernel code under `drivers/` is compiled freestanding for `arm64e` XNU with
`-Os -mgeneral-regs-only -fno-builtin -fno-stack-protector -Wall -Wextra -Werror`
and audited automatically by `tools/build.py`:

1. **Zero FP/SIMD instructions** and **zero `dc zva` instructions** in all
   kernel objects.
2. **Zero stack-protector imports** (`___chkstk_darwin`, `___stack_chk_fail`,
   `___stack_chk_guard`).
3. **Zero `__DATA,__mod_init_func` / `__mod_term_func` sections** — route C++
   driver `OSMetaClass` registration through
   `drivers/common/Tb376fcLateRegistration.cpp`.
4. **Zero libc memory builtins** (`_bzero`, `_memset`, `_memcpy`, `_memmove`,
   `_bcopy`) in `libtb376fc_gpu_kmd.a` so Write-Combining GPU buffers are never
   touched by unguarded memory routines.
5. **Fail-closed defaults** for hardware-modifying features: SPMI charging and
   PMIC probing remain read-only by default, UFS writes remain restricted to the
   verified `SHNGDAT1` Data extent allowlist, and `--mode prod` rejects all
   test/debug/mute flags and test harnesses.
6. **Zero-race S2Idle sleeps**: threads parked with indefinite `IOLockSleep`
   must re-check wake flags and live hardware/display state atomically under the
   sleep lock.

## Required Verification Before Opening a Pull Request

Run the exact CI verification commands locally from the repository root:

```bash
# 1. Repository hygiene, privacy, and binary-blob gate
python3 -B tools/check_hygiene.py

# 2. All host verification targets (ASan+UBSan suites, C11/C++17 headers, hygiene, tools)
python3 -B tools/test.py

# 3. Clean working tree check (no untracked build artifacts)
test -z "$(git status --porcelain)"
```

When modifying kernel drivers or build scripts and a UniXNU cross-toolchain is
available, also verify the standalone `arm64e` cross-build and safety audit:

```bash
python3 -B tools/build.py \
  --unixnu-root /path/to/UniXNU \
  --sdk-root /path/to/sdks/iphoneos-26.2 \
  --out-dir /tmp/tb376fc-build
```

## Pull Request Guidelines

- Add or extend host ASan+UBSan unit tests (`test_*.cpp` / `test_*.c`) for any
  new driver state machine, wire parser, or power-management predicate.
- Keep upstream patches under `patches/` minimal, ordered in their `series`
  file, and cleanly applicable at `--fuzz=0`.
- Keep commits atomic with clear, descriptive commit messages that describe the
  technical change and verification performed (commit messages must also pass
  `python3 -B tools/check_hygiene.py --check-commit-msg <file>`).
