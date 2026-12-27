#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Format 2 kernel archive builder for Lenovo Xiaoxin Pad Pro 13 (TB376FC).

Invoked by `./unixnu build kernel` inside the assembled build tree (`cwd=tree`,
`UNIXNU_DEVICE=<UniXNU-tb376fc>`). Compiles and audits:
  1. Patched `libArmCpu.a` (`patches/unixnu/submodules/drivers-ArmCpu.patch`)
  2. `tb376fc_weak_defaults.o` (`osfmk/arm64/tb376fc_weak_defaults.c`)
  3. `24A446` `arm64e` PAC ABI headers and `libtb376fc_abi_stubs.a`
  4. All 14 freestanding `libtb376fc_*.a` kernel driver archives via `tools/build.py`
  5. `libtb376fc_unixnu_support.a` (`SoftwareAES`, `AppleKeyStoreState`, `RamBlock`,
     `IOBlockStorageDevice`, `QcomGeniSpi`, `VerifiedRoot` crypto, `NativeGOPPresenter`)
  6. `libtb376fc_external_blobs.a` from user-staged external firmware and VerifiedRoot
     partition manifests (`UNIXNU_FIRMWARE_DIR` / `.cache/firmware` and `UNIXNU_ASSETS_DIR`)
"""
from __future__ import annotations

import argparse
from collections.abc import Mapping
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True

REQUIRED_KERNEL_FIRMWARE: tuple[str, ...] = (
    "gpu_gmu.bin",
    "gpu_sqe.fw",
    "gpu_aqe.fw",
    "gpu_zap.mbn",
    "bt_tlv.bin",
    "bt_nvm.bin",
    "bt_ver.bin",
    "touch_novatek.bin",
    "aw882xx_acf.bin",
    "qsh_sensor_registry.bin",
)
REQUIRED_MANIFESTS: tuple[str, ...] = (
    "shngext1.bin",
    "shngdat1.bin",
    "shngfw01.bin",
)


def _fail(msg: str) -> None:
    raise SystemExit(f"FATAL: {msg}")


def _resolve_device_root(explicit: Path | None, tree_root: Path) -> Path:
    candidates: list[Path] = []
    if explicit is not None:
        candidates.append(explicit.resolve())
    env_dev = os.environ.get("UNIXNU_DEVICE", "").strip()
    if env_dev:
        candidates.append(Path(env_dev).expanduser().resolve())
    kit_link = tree_root / "kits/tb376fc"
    if kit_link.is_dir():
        candidates.append(kit_link.resolve().parent)
    fw_cache_link = tree_root / ".cache/firmware"
    if fw_cache_link.is_symlink() or fw_cache_link.is_dir():
        resolved_fw = fw_cache_link.resolve()
        if len(resolved_fw.parents) >= 2:
            candidates.append(resolved_fw.parents[1])
    candidates.append(Path(__file__).resolve().parents[1])
    for cand in candidates:
        if (cand / "board.toml").is_file() and (cand / "tools/pack.py").is_file():
            return cand
    _fail("could not determine TB376FC device repository; pass --device or set UNIXNU_DEVICE")
    raise AssertionError("unreachable")


def _resolve_unixnu_root(explicit: Path | None, tree_root: Path) -> Path:
    if explicit is not None:
        return explicit.resolve()
    env_root = os.environ.get("UNIXNU_ROOT", "").strip()
    if env_root:
        return Path(env_root).expanduser().resolve()
    os_prof = os.environ.get("UNIXNU_OS_PROFILE", "").strip()
    if os_prof:
        prof_p = Path(os_prof).resolve()
        if len(prof_p.parents) > 3 and (prof_p.parents[3] / "components.toml").is_file():
            return prof_p.parents[3]
    pkg_link = tree_root / "package"
    if pkg_link.exists():
        cand = pkg_link.resolve().parent
        if (cand / "components.toml").is_file():
            return cand
    if (tree_root / "components.toml").exists():
        return (tree_root / "components.toml").resolve().parent
    _fail("could not determine UniXNU checkout root; pass --unixnu-root or set UNIXNU_ROOT")
    raise AssertionError("unreachable")


def _resolve_external_inputs(
    tree_root: Path,
    device_root: Path,
    fw_arg: Path | None,
    assets_arg: Path | None,
    environ: Mapping[str, str] | None = None,
) -> tuple[Path, Path, dict[str, Path], dict[str, str]]:
    """Resolve external firmware and VerifiedRoot manifest directories with zero silent fallback.

    Precedence for both inputs:
      1. Explicit CLI argument (`--firmware-dir` / `--assets-dir`): must contain all required files.
      2. Explicit environment variable (`UNIXNU_FIRMWARE_DIR` / `UNIXNU_ASSETS_DIR`): must contain all required files.
      3. Cache auto-discovery (only when neither CLI nor environment variable is provided).
    All three VerifiedRoot manifests must reside in a single resolved directory.
    """
    env_map = os.environ if environ is None else environ

    env_fw = env_map.get("UNIXNU_FIRMWARE_DIR", "").strip()
    if fw_arg is not None:
        firmware_dir = fw_arg.expanduser().resolve()
        fw_source = "cli:--firmware-dir"
    elif env_fw:
        firmware_dir = Path(env_fw).expanduser().resolve()
        fw_source = "env:UNIXNU_FIRMWARE_DIR"
    else:
        tree_fw = (tree_root / ".cache/firmware").resolve()
        dev_fw = (device_root / ".cache/firmware").resolve()
        if tree_fw.is_dir():
            firmware_dir = tree_fw
            fw_source = "cache:tree/.cache/firmware"
        elif dev_fw.is_dir():
            firmware_dir = dev_fw
            fw_source = "cache:device/.cache/firmware"
        else:
            firmware_dir = tree_fw
            fw_source = "cache:tree/.cache/firmware"

    env_assets = env_map.get("UNIXNU_ASSETS_DIR", "").strip()
    if assets_arg is not None:
        manifests_dir = assets_arg.expanduser().resolve()
        mf_source = "cli:--assets-dir"
    elif env_assets:
        manifests_dir = Path(env_assets).expanduser().resolve()
        mf_source = "env:UNIXNU_ASSETS_DIR"
    else:
        cache_candidates: list[tuple[Path, str]] = [
            ((tree_root / ".cache/assets").resolve(), "cache:tree/.cache/assets"),
            ((device_root / ".cache/assets").resolve(), "cache:device/.cache/assets"),
            (firmware_dir, f"shared:{fw_source}"),
        ]
        chosen = next(
            (
                (cand, label)
                for cand, label in cache_candidates
                if cand.is_dir() and any((cand / name).is_file() for name in REQUIRED_MANIFESTS)
            ),
            (firmware_dir, f"shared:{fw_source}"),
        )
        manifests_dir, mf_source = chosen

    manifests: dict[str, Path] = {name: manifests_dir / name for name in REQUIRED_MANIFESTS}
    missing_fw = [name for name in REQUIRED_KERNEL_FIRMWARE if not (firmware_dir / name).is_file()]
    missing_mf = [name for name, path in manifests.items() if not path.is_file()]
    if missing_fw or missing_mf:
        details: list[str] = []
        if missing_fw:
            details.append(f"firmware blobs missing in {firmware_dir} ({fw_source}): {', '.join(missing_fw)}")
        if missing_mf:
            details.append(f"VerifiedRoot manifests missing in {manifests_dir} ({mf_source}): {', '.join(missing_mf)}")
        _fail(
            "external non-OSS kernel inputs not staged (" + "; ".join(details) + "). "
            "Explicit --firmware-dir / UNIXNU_FIRMWARE_DIR and --assets-dir / UNIXNU_ASSETS_DIR paths do not fall back "
            "to other directories, and all three VerifiedRoot manifests (shngext1.bin, shngdat1.bin, shngfw01.bin) "
            "must reside in a single directory."
        )
    provenance = {
        "firmware_source": fw_source,
        "manifests_source": mf_source,
    }
    return firmware_dir, manifests_dir, manifests, provenance


def _prepare_patched_armcpu(
    device_root: Path,
    unixnu_root: Path,
    tree_root: Path,
    ios_obj: Path,
    tmp: Path,
    *,
    pack_mod: object,
    clang: Path,
    clangxx: Path,
    ar: Path,
    nm: Path,
    otool: Path,
    objdump: Path,
    patch_bin: Path,
    env: dict[str, str],
) -> Path:
    arm_orig = tree_root / "drivers/ArmCpu/ArmCpu.cpp"
    if not arm_orig.is_file():
        arm_orig = unixnu_root / "drivers/ArmCpu/ArmCpu.cpp"
    if not arm_orig.is_file():
        _fail(f"missing ArmCpu.cpp: {arm_orig}")

    arm_work = tmp / "armcpu-work"
    arm_work.mkdir(parents=True, exist_ok=True)
    arm_src_p = arm_work / "ArmCpu.cpp"
    shutil.copy2(arm_orig, arm_src_p)
    sleep_hdr = arm_orig.with_name("ArmCpuSleep.h")
    if sleep_hdr.is_file():
        shutil.copy2(sleep_hdr, arm_work / "ArmCpuSleep.h")

    arm_patch = device_root / "patches/unixnu/submodules/drivers-ArmCpu.patch"
    if not arm_patch.is_file():
        _fail(f"missing ArmCpu patch: {arm_patch}")

    arm_markers = (
        "unsigned matches = 0;",
        "armcpu_smp_step[logicalId] < 2",
        "CleanPoC_Dcache ();",
        "cleanToMemory (bootstrap_pagetables, 0x18000);",
    )
    arm_txt = arm_src_p.read_text(encoding="utf-8")
    if not all(marker in arm_txt for marker in arm_markers):
        patch_to_apply = arm_patch
        if "unsigned matches = 0;" in arm_txt and "ranges->getLength () % sizeof (bus) == 0" in arm_txt:
            raw_patch = arm_patch.read_text(encoding="utf-8")
            parts = re.split(r"(?m)(?=^@@ )", raw_patch)
            kept = [parts[0]] + [h for h in parts[1:] if "unsigned matches = 0;" not in h]
            patch_to_apply = arm_work / "drivers-ArmCpu-filtered.patch"
            patch_to_apply.write_text("".join(kept), encoding="utf-8")
        res = subprocess.run(
            [str(patch_bin), "-p1", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(patch_to_apply)],
            cwd=str(arm_work),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        if res.returncode != 0:
            _fail(f"ArmCpu patch failed:\n{res.stdout}")
    patched_arm = arm_src_p.read_text(encoding="utf-8")
    for marker in arm_markers:
        if marker not in patched_arm:
            _fail(f"ArmCpu post-patch invariant missing: {marker}")

    cc_json = tree_root / "build/armcpu/compile-command.json"
    if not cc_json.is_file():
        _fail(f"missing ArmCpu compile-command.json (run component:ArmCpu first): {cc_json}")
    arm_args = list(json.loads(cc_json.read_text(encoding="utf-8")))
    arm_obj = arm_work / "ArmCpu.o"
    arm_cmd: list[str] = []
    i = 0
    while i < len(arm_args):
        tok = arm_args[i]
        if i == 0:
            arm_cmd.append(str(clangxx if "++" in Path(tok).name else clang))
            i += 1
            continue
        if tok.endswith("/ArmCpu.cpp"):
            arm_cmd.append(str(arm_src_p))
            i += 1
            continue
        if tok == "-o":
            arm_cmd.extend(["-o", str(arm_obj)])
            i += 2
            continue
        if tok.startswith("-fstack-protector"):
            i += 1
            continue
        arm_cmd.append(tok)
        i += 1
    arm_cmd.extend([
        "-Wno-missing-designated-field-initializers",
        "-Wno-unused-but-set-global",
        "-mgeneral-regs-only",
        "-fno-builtin",
        "-fno-stack-protector",
        "-g0",
        "-I", str(arm_orig.parent),
        f"-ffile-prefix-map={arm_work}=armcpu",
    ])
    pack_mod.run_cmd(arm_cmd, cwd=ios_obj / "iokit/DEVELOPMENT", env=env)  # type: ignore[attr-defined]
    pack_mod.audit_kernel_obj(arm_obj, nm=nm, otool=otool, objdump=objdump, allow_mod_init=True)  # type: ignore[attr-defined]
    os.chmod(arm_obj, 0o644)
    os.utime(arm_obj, (0, 0))

    target_ar = tree_root / "build/armcpu/libArmCpu.a"
    tmp_ar = arm_work / "libArmCpu.a"
    pack_mod.run_cmd([ar, "rcs", tmp_ar, arm_obj], env=env)  # type: ignore[attr-defined]
    shutil.copyfile(tmp_ar, target_ar)
    return target_ar


def _prepare_gop_header_overlay(
    device_root: Path,
    unixnu_root: Path,
    tree_root: Path,
    tmp: Path,
    patch_bin: Path,
) -> Path | None:
    gop_dir = tree_root / "drivers/GopFramebuffer"
    if not gop_dir.is_dir():
        gop_dir = unixnu_root / "drivers/GopFramebuffer"
    req_hdr = gop_dir / "NativeLegacyRequest.h"
    if not req_hdr.is_file():
        _fail(f"missing GopFramebuffer NativeLegacyRequest.h: {req_hdr}")
    if "native_legacy_opaque_layer1_state" in req_hdr.read_text(encoding="utf-8"):
        return None
    gop_patch = device_root / "patches/unixnu/submodules/drivers-GopFramebuffer.patch"
    if not gop_patch.is_file():
        _fail(f"missing GopFramebuffer patch: {gop_patch}")
    ovl = tmp / "gop-overlay"
    shutil.copytree(gop_dir, ovl, symlinks=True, ignore=shutil.ignore_patterns(".git"))
    res = subprocess.run(
        [str(patch_bin), "-p1", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(gop_patch)],
        cwd=str(ovl),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if res.returncode != 0:
        _fail(f"GopFramebuffer patch failed:\n{res.stdout}")
    return ovl


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--tree", type=Path, default=None, help="Assembled Format 2 build tree (default: cwd)")
    ap.add_argument("--device", type=Path, default=None, help="UniXNU-tb376fc checkout (or UNIXNU_DEVICE)")
    ap.add_argument("--unixnu-root", type=Path, default=None, help="Base UniXNU checkout (or UNIXNU_ROOT)")
    ap.add_argument("--firmware-dir", type=Path, default=None, help="Extracted device firmware blobs directory")
    ap.add_argument("--assets-dir", type=Path, default=None, help="VerifiedRoot partition manifests directory")
    ap.add_argument("--ufs-trust-anchors", type=Path, default=None, help="Optional UFS VerifiedRoot trust-anchor .inc")
    ap.add_argument("--check-inputs", action="store_true", help="Validate source and external inputs without compiling")
    ap.add_argument("-j", "--jobs", type=int, default=int(os.environ.get("JOBS", str(max(1, os.cpu_count() or 4)))))
    args = ap.parse_args(argv)

    tree_root = (args.tree or Path.cwd()).resolve()
    device_root = _resolve_device_root(args.device, tree_root)
    unixnu_root = _resolve_unixnu_root(args.unixnu_root, tree_root)
    firmware_dir, _manifests_dir, manifests, input_provenance = _resolve_external_inputs(
        tree_root, device_root, args.firmware_dir, args.assets_dir
    )

    tools_dir = device_root / "tools"
    if str(tools_dir) not in sys.path:
        sys.path.insert(0, str(tools_dir))
    import abi_gen  # type: ignore
    import pack as pack_mod  # type: ignore

    if args.check_inputs:
        print(
            f"PASS: TB376FC kernel archive inputs present "
            f"(device={device_root.name}, firmware={len(REQUIRED_KERNEL_FIRMWARE)}, manifests={len(manifests)})"
        )
        return 0

    ios_obj = tree_root / "build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837"
    if not (ios_obj / "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json").is_file():
        _fail(f"missing XNU bootstrap compile records under {ios_obj}")

    llvm_env = os.environ.get("UNIXNU_LLVM_BIN", "").strip()
    clt_env = os.environ.get("UNIXNU_CLT_BIN", "").strip()
    cross_clang_env = os.environ.get("CROSS_CLANG", "").strip()
    clt_prefix_env = os.environ.get("CLT_PREFIX", "").strip()
    llvm_dir = Path(llvm_env) if llvm_env else (Path(cross_clang_env).parent if cross_clang_env else pack_mod.DEFAULT_LLVM_BIN)
    clt_dir = Path(clt_env) if clt_env else (Path(clt_prefix_env) / "bin" if clt_prefix_env else pack_mod.DEFAULT_CLT_BIN)

    clang = pack_mod.resolve_tool("clang", [llvm_dir])
    clangxx = pack_mod.resolve_tool("clang++", [llvm_dir])
    ar = pack_mod.resolve_tool("ar", [clt_dir, llvm_dir])
    nm = pack_mod.resolve_tool("nm", [clt_dir, llvm_dir])
    otool = pack_mod.resolve_tool("otool", [clt_dir])
    objcopy = pack_mod.resolve_tool("llvm-objcopy", [llvm_dir, Path("/usr/bin")])
    objdump = pack_mod.resolve_tool("llvm-objdump", [llvm_dir, Path("/usr/bin")])
    patch_bin = pack_mod.resolve_tool("patch", [Path("/usr/bin"), Path("/bin")])
    assert clang and clangxx and ar and nm and otool and objcopy and objdump and patch_bin

    env = pack_mod.deterministic_env(clt_dir)
    out_dir = tree_root / "build/tb376fc-kernel"
    out_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="tb376fc-f2-archives-") as tmp_s:
        tmp = Path(tmp_s)

        # 1. Rebuild ArmCpu archive with multi-range GICv3 + secondary-core PoC cache flush
        armcpu_ar = _prepare_patched_armcpu(
            device_root, unixnu_root, tree_root, ios_obj, tmp,
            pack_mod=pack_mod, clang=clang, clangxx=clangxx, ar=ar, nm=nm, otool=otool,
            objdump=objdump, patch_bin=patch_bin, env=env,
        )

        # 2. Compile tb376fc_weak_defaults.o (writable __DATA _arm64_platform_sleep_hook)
        wd_src = tree_root / ".cache/xnu-work/osfmk/arm64/tb376fc_weak_defaults.c"
        if not wd_src.is_file():
            _fail(f"missing patched weak defaults source: {wd_src}")
        wd_obj = out_dir / "tb376fc_weak_defaults.o"
        pack_mod.run_cmd(
            [
                clang,
                f"--target={pack_mod.TARGET_TRIPLE}",
                "-arch", "arm64e",
                "-fptrauth-function-pointer-type-discrimination",
                "-mbranch-protection=bti",
                "-mkernel", "-O2", "-g0", "-c",
                "-mgeneral-regs-only", "-fno-builtin", "-fno-stack-protector", "-fno-common",
                "-Wall", "-Wextra", "-Werror",
                f"-ffile-prefix-map={tree_root / '.cache/xnu-work'}=xnu",
                wd_src, "-o", wd_obj,
            ],
            env=env,
        )
        pack_mod.audit_kernel_obj(wd_obj, nm=nm, otool=otool, objdump=objdump, allow_mod_init=False)
        os.chmod(wd_obj, 0o644)
        os.utime(wd_obj, (0, 0))

        # 3. Generate 24A446 ABI headers & PAC branch bindings
        abi_work = tmp / "abi"
        abi_dir = device_root / "tools/abi/ipados-27.0.1-24A446"
        abi_inc = abi_gen.generate_headers(abi_dir, abi_work)
        abi_meta = abi_gen.generate_bindings(abi_dir, abi_work, clang=clang, ar=ar)
        abi_ar = out_dir / "libtb376fc_abi_stubs.a"
        shutil.copyfile(Path(str(abi_meta["archive"])), abi_ar)

        # 4. Prepare optional GopFramebuffer header overlay & compile all 14 kernel driver archives
        gop_ovl = _prepare_gop_header_overlay(device_root, unixnu_root, tree_root, tmp, patch_bin)
        if gop_ovl is not None:
            env["UNIXNU_GOP_INCLUDE_DIR"] = str(gop_ovl)

        drv_work = tmp / "drivers-build"
        build_cmd: list[object] = [
            sys.executable, "-B", tools_dir / "build.py",
            "--unixnu-root", unixnu_root,
            "--xnu-obj-dir", ios_obj,
            "--hid-abi-dir", abi_inc,
            "--out-dir", drv_work,
            "--only", ",".join(pack_mod.KERNEL_COMPONENTS),
            "--llvm-bin", llvm_dir,
            "--clt-bin", clt_dir,
            "-j", str(args.jobs),
        ]
        ufs_anchors = args.ufs_trust_anchors or (
            Path(os.environ["UNIXNU_UFS_TRUST_ANCHORS"]) if os.environ.get("UNIXNU_UFS_TRUST_ANCHORS") else None
        )
        if ufs_anchors is not None:
            build_cmd.extend(["--ufs-trust-anchors", ufs_anchors.expanduser().resolve()])
        pack_mod.run_cmd(build_cmd, env=env)

        driver_ars = sorted((drv_work / "kernel").glob("libtb376fc_*.a"))
        if len(driver_ars) != len(pack_mod.KERNEL_COMPONENTS):
            _fail(f"expected {len(pack_mod.KERNEL_COMPONENTS)} kernel archives, got {len(driver_ars)}")

        for wc_name in pack_mod.WC_AUDITED_ARCHIVES:
            ar_p = drv_work / "kernel" / wc_name
            nm_u = {
                ln.strip()
                for ln in pack_mod.run_cmd([nm, "-j", "-u", ar_p], env=env).stdout.splitlines()
                if ln.strip() and not ln.strip().endswith(":")
            }
            bad_wc = sorted(nm_u & pack_mod.WC_FORBIDDEN_BUILTINS)
            if bad_wc:
                _fail(f"{wc_name} imports WC-unsafe builtins: {bad_wc}")

        # 5. Build upstream support archive & external firmware/manifest blobs archive
        sup_ar_tmp = pack_mod.build_upstream_support_archive(
            unixnu_root, tree_root, ios_obj, tmp,
            clang=clang, ar=ar, nm=nm, otool=otool, objcopy=objcopy, objdump=objdump, env=env,
        )
        sup_ar = out_dir / "libtb376fc_unixnu_support.a"
        shutil.copyfile(sup_ar_tmp, sup_ar)

        blobs_ar_tmp = pack_mod.assemble_blobs_archive(
            firmware_dir,
            manifests["shngext1.bin"],
            manifests["shngdat1.bin"],
            manifests["shngfw01.bin"],
            tmp,
            clang=clang,
            ar=ar,
            env=env,
        )
        blobs_ar = out_dir / "libtb376fc_external_blobs.a"
        shutil.copyfile(blobs_ar_tmp, blobs_ar)

        # 6. Stage libtb376fc_display_dpu.a as libNativeLegacyDisplay.late.a + remaining 13 archives
        legacy_dir = tree_root / "build/native-legacy-display"
        legacy_dir.mkdir(parents=True, exist_ok=True)
        legacy_ar = legacy_dir / "libNativeLegacyDisplay.late.a"

        staged_records: dict[str, str] = {
            "build/armcpu/libArmCpu.a": pack_mod.sha256_file(armcpu_ar),
            "build/tb376fc-kernel/tb376fc_weak_defaults.o": pack_mod.sha256_file(wd_obj),
            "build/tb376fc-kernel/libtb376fc_abi_stubs.a": pack_mod.sha256_file(abi_ar),
            "build/tb376fc-kernel/libtb376fc_unixnu_support.a": pack_mod.sha256_file(sup_ar),
            "build/tb376fc-kernel/libtb376fc_external_blobs.a": pack_mod.sha256_file(blobs_ar),
        }
        for ar_p in driver_ars:
            if ar_p.name == "libtb376fc_display_dpu.a":
                shutil.copyfile(ar_p, legacy_ar)
                dpu_sha = pack_mod.sha256_file(legacy_ar)
                (legacy_dir / "build-report.json").write_text(
                    json.dumps({"archive_sha256": dpu_sha, "source_sha256": {}}, indent=2) + "\n",
                    encoding="utf-8",
                )
                staged_records["build/native-legacy-display/libNativeLegacyDisplay.late.a"] = dpu_sha
            else:
                dst = out_dir / ar_p.name
                shutil.copyfile(ar_p, dst)
                staged_records[f"build/tb376fc-kernel/{ar_p.name}"] = pack_mod.sha256_file(dst)

    firmware_digests = {
        name: pack_mod.sha256_file(firmware_dir / name)
        for name in REQUIRED_KERNEL_FIRMWARE
    }
    manifest_digests = {
        name: pack_mod.sha256_file(manifests[name])
        for name in REQUIRED_MANIFESTS
    }
    combined_identity = hashlib.sha256(
        json.dumps(
            {
                "archives": staged_records,
                "firmware_inputs_sha256": firmware_digests,
                "manifest_inputs_sha256": manifest_digests,
            },
            sort_keys=True,
        ).encode("utf-8")
    ).hexdigest()
    stamp_path = out_dir / "link-inputs.sha256"
    if not stamp_path.is_file() or stamp_path.read_text(encoding="utf-8").strip() != combined_identity:
        for rel in (
            "mach.development.bcm2837",
            "mach.development.bcm2837.unstripped",
            "mach.development.bcm2837.unstripped.noctf",
        ):
            (ios_obj / rel).unlink(missing_ok=True)
        stamp_path.write_text(combined_identity + "\n", encoding="utf-8")

    (out_dir / "build-report.json").write_text(
        json.dumps(
            {
                "combined_sha256": combined_identity,
                "input_provenance": input_provenance,
                "firmware_inputs_sha256": firmware_digests,
                "manifest_inputs_sha256": manifest_digests,
                "archives": staged_records,
            },
            indent=2,
            sort_keys=True,
        )
        + "\n",
        encoding="utf-8",
    )
    print(
        f"PASS: staged 14 TB376FC kernel archives + ABI stubs + support + blobs "
        f"(combined sha256={combined_identity[:16]}...)",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
