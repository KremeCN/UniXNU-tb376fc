# Security Policy

## Scope

Security issues in this repository primarily concern kernel and packaging
isolation boundaries on **TB376FC (Qualcomm SM8735P)** running **UniXNU**:

- **Storage write isolation**: The structural UFS 4.0 LBA write-firewall
  (`drivers/storage/`) that prevents any write outside the authenticated
  `SHNGDAT1` Data extent allowlist, plus verified-root (`SHNGEXT1` / `SHNGROOT`)
  SHA-256 verification (`drivers/common/verified_root.{h,c}`).
- **GPU & SMMU memory isolation**: Cross-PID zero-initialization and scrubbing
  in `drivers/gpu/kmd/NativeAdrenoPool.{h,cpp}`, disjoint SMMU VA window
  enforcement, `iova0` rejection, and `apps_smmu` / `lpass_smmu` mapping guards
  (`drivers/common/Tb376fcQcomIpcSmmu.cpp`).
- **Hardware & PMIC safety firewalls**: Read-only SPMI defaults, ADSP GLINK
  battery-manager command firewall (`drivers/power/Tb376fcSmartBattery.cpp`),
  and thermal `< 85 C` safety caps (`drivers/gpu/kmd/Tb376fcAdreno825GmuHfi.cpp`).
- **Kernel UserClient & IPC boundaries**: `IOUserClient` entitlement / sandbox
  checks, Bluetooth product-ID isolation, Wi-Fi/BT/Camera/VPU input validation,
  and memory-safety bugs in kernel parsers.
- **Packaging & code-signing integrity**: 4 KiB-page Mach-O code-signing
  (`tools/codesign4k.py`), TrustCache v2 generation, and `--mode prod`
  isolation (`tools/pack.py`).

## Reporting a Vulnerability

Please **do not** disclose exploitable kernel memory-corruption, SMMU escape,
write-firewall bypass, or hardware-safety vulnerabilities in public issues.

1. Use **GitHub Private Vulnerability Reporting** (the repository's **Security
   -> Advisories -> Report a vulnerability** workflow on
   `https://github.com/KremeCN/UniXNU-tb376fc/security/advisories/new`). If
   reporting against a fork or mirror where Private Vulnerability Reporting is
   not enabled, contact the repository owner via the email listed on their
   GitHub profile or open a minimal issue requesting a private contact channel
   without disclosing exploit details.
2. Include the affected file paths, commit hash, reproduction steps (or a host
   ASan+UBSan unit test demonstrating the fault), and impact assessment.
3. Maintainers will acknowledge the report, evaluate impact, prepare a fix with
   a regression test under `tools/test.py`, and coordinate disclosure once the
   patch is merged.

## Non-Security / Out-of-Scope Issues

- Vulnerabilities in proprietary Apple OS binaries, Qualcomm firmware, or
  third-party upstream projects (report those to the respective vendor or
  upstream project).
- Hardware-debugging features that are explicitly opt-in via `--mode verify` or
  non-default diagnostic boot arguments (which `--mode prod` refuses to pack).
