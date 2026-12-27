# TB376FC UFS 4.0 Storage Driver

This directory contains the unified freestanding UFS 4.0 (`ufshci` + QMP UFS PHY v4) storage driver for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **Verified Read-Only OS Windows (`Tb376fcUfsRoBlock.h`, `Sm8735UfsRoProbe.h`, `Tb376fcUfsTrustAnchors.inc`)**:
  - Parses signed `SHNGEXT1` extent maps and `SHNGROOT` headers, verifies per-block SHA-256 hashes via the BSD-2-Clause-Patent `VerifiedRoot` kit (`drivers/common/verified_root.{h,c}`), and publishes verified OS/SystemOS block windows. Custom user-generated VerifiedRoot keys and extent headers can be supplied at build/pack time via `--ufs-trust-anchors /path/to/TrustAnchors.inc` (`TB376FC_UFS_TRUST_ANCHORS_OVERRIDE`) without modifying tracked source files.
- **Hard Per-Request LBA Write-Firewall (`Tb376fcUfsFormats.h`, `Tb376fcUfsStorage.cpp`)**:
  - Structural fail-closed write allowlist restricting all UFS write commands exclusively to the authenticated `SHNGDAT1` persistent APFS Data extent map (zero writes outside bounds, protecting Android partitions).
- **Multi-Slot Fast Read-Path & Auto-Hibern8 (`Tb376fcUfsFastRead.h`, `Tb376fcUfsStorage.cpp`)**:
  - Up to 8 cache-line-isolated legacy SDB transfer slots, coalesced `SYNCHRONIZE CACHE` / FUA flush batching, shared read-only firmware container reader (`SHNGFW01` via `drivers/common/Tb376fcUfsFwApi.h`), and opt-in UFS Auto-Hibern8 (AHIT) standby power savings.

## Host ASan + UBSan Unit Tests

From the repository root (requires OpenSSL `libcrypto` headers/library on the host):

```bash
# 1. UFS 4.0 QD=8 fast read, write-firewall, quiesce & VerifiedRoot (10 suites)
clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Idrivers/common -c drivers/common/verified_root.c -o /tmp/verified_root.o

clang++ -std=c++17 -Wall -Wextra -Werror -Wno-deprecated-declarations -fsanitize=address,undefined \
  -DTB376FC_UFS_HOST_TEST=1 \
  -Idrivers/storage -Idrivers/common \
  drivers/storage/test_ufs_storage.cpp /tmp/verified_root.o \
  -lcrypto -lpthread -o /tmp/test_ufs_storage && /tmp/test_ufs_storage

# 2. NVRAM/COW atomic capacity, persist worker backoff & Jetsam bounds (4 suites, 72 assertions)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_NVRAM_HOST_TEST=1 \
  -Idrivers/storage -Idrivers/common \
  drivers/storage/Tb376fcNvramAndCow.cpp \
  drivers/storage/tests/test_nvram_cow_persist.cpp \
  -o /tmp/test_nvram_cow_persist && /tmp/test_nvram_cow_persist
```
