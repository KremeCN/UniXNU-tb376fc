#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Format 2 retained-corecrypto `MH_FILESET` prelink driver for TB376FC.

Implements the `[kernel.prelink] tool` CLI contract invoked by `./unixnu build prelink`:
  1. Verifies the native `arm64e` kernel binary against TB376FC's Mach-O segment
     ceilings (`__DATA < 0x1e8000`, `__TEXT_EXEC + __KLD <= 0xb90000`), `0`
     undefined symbols, all 31 required strong driver/XNU symbols, and writable
     `__DATA` placement of `_arm64_platform_sleep_hook`.
  2. Applies `patches/unixnu/submodules/kits-XnuPrelink.patch` in an isolated
     scratch copy of `kits/XnuPrelink` when running against an unpatched upstream
     `XnuPrelink` submodule checkout.
  3. Pairs functions and data via `fileset_match.py` (reusing `<output>.map.json`
     when valid) and emits the retained-corecrypto `MH_FILESET` collection via
     `tools/retained_emit.py`.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True


def _fail(msg: str) -> None:
    raise SystemExit(f"FATAL: {msg}")


def _resolve_device_root(tree_root: Path) -> Path:
    candidates: list[Path] = []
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
    if len(tree_root.parents) > 3:
        state_json = tree_root.parents[3] / "state.json"
        if state_json.is_file():
            try:
                dev_str = json.loads(state_json.read_text(encoding="utf-8")).get("device", "")
                if dev_str:
                    candidates.append(Path(dev_str).expanduser().resolve())
            except (OSError, ValueError):
                pass
    candidates.append(Path(__file__).resolve().parents[1])
    for cand in candidates:
        if (cand / "board.toml").is_file() and (cand / "tools/retained_emit.py").is_file():
            return cand
    _fail("could not locate UniXNU-tb376fc repository; set UNIXNU_DEVICE")
    raise AssertionError("unreachable")


def _audit_native_kernel(
    kernel: Path,
    pack_mod: object,
    nm: Path,
    otool: Path,
    env: dict[str, str],
    *,
    tree_root: Path | None = None,
) -> None:
    undefs = [
        ln.strip()
        for ln in pack_mod.run_cmd([nm, "-u", kernel], env=env).stdout.splitlines()  # type: ignore[attr-defined]
        if ln.strip()
    ]
    if undefs:
        _fail(f"unresolved native kernel symbols ({len(undefs)}): {undefs[:20]}")

    seg_vms = pack_mod.get_segment_vmsizes(kernel, otool)  # type: ignore[attr-defined]
    data_vm = seg_vms["__DATA"]
    text_vm = seg_vms["__TEXT_EXEC"]
    kld_vm = seg_vms.get("__KLD", 0)
    if data_vm >= pack_mod.KERNEL_DATA_VMSIZE_LIMIT:  # type: ignore[attr-defined]
        _fail(f"__DATA {data_vm:#x} >= {pack_mod.KERNEL_DATA_VMSIZE_LIMIT:#x}")  # type: ignore[attr-defined]
    if text_vm + kld_vm > pack_mod.KERNEL_TEXT_EXEC_KLD_LIMIT:  # type: ignore[attr-defined]
        _fail(
            f"__TEXT_EXEC+__KLD ({text_vm:#x}+{kld_vm:#x}) > "
            f"{pack_mod.KERNEL_TEXT_EXEC_KLD_LIMIT:#x}"  # type: ignore[attr-defined]
        )

    nm_m = pack_mod.run_cmd([nm, "-m", kernel], env=env).stdout.splitlines()  # type: ignore[attr-defined]
    pack_mod.verify_kernel_symbol_contract(nm_m)  # type: ignore[attr-defined]

    if tree_root is not None:
        raw_kernel = kernel.read_bytes()
        probe_paths = [tree_root.resolve()]
        if len(tree_root.resolve().parents) >= 4:
            probe_paths.append(tree_root.resolve().parents[3])
        for p in probe_paths:
            p_bytes = str(p).encode("utf-8")
            if len(p_bytes) >= 4 and p_bytes in raw_kernel:
                _fail(f"native kernel embeds non-reproducible build path {p}; check -ffile-prefix-map")


def _prepare_xnu_prelink_dir(tree_root: Path, device_root: Path, tmp: Path, patch_bin: Path) -> Path:
    src_dir = tree_root / "kits/XnuPrelink"
    if not src_dir.is_dir():
        unixnu_root = os.environ.get("UNIXNU_ROOT", "").strip()
        if unixnu_root:
            src_dir = Path(unixnu_root).expanduser().resolve() / "kits/XnuPrelink"
    if not (src_dir / "fileset_match.py").is_file():
        _fail(f"XnuPrelink directory not found at {src_dir}")

    patch_file = device_root / "patches/unixnu/submodules/kits-XnuPrelink.patch"
    if not patch_file.is_file():
        return src_dir.resolve()

    work_dir = tmp / "XnuPrelink"
    shutil.copytree(src_dir, work_dir, symlinks=False, ignore=shutil.ignore_patterns(".git", "__pycache__"))
    rev_check = subprocess.run(
        [str(patch_bin), "-p1", "-R", "--dry-run", "--fuzz=0", "-s", "-i", str(patch_file)],
        cwd=str(work_dir),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if rev_check.returncode == 0:
        return src_dir.resolve()

    fwd = subprocess.run(
        [str(patch_bin), "-p1", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(patch_file)],
        cwd=str(work_dir),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if fwd.returncode != 0:
        _fail(f"kits-XnuPrelink.patch failed to apply:\n{fwd.stdout[-3000:]}")
    return work_dir


def _cached_map_usable(
    map_path: Path,
    prelink_dir: Path,
    original_data: bytes,
    native_data: bytes,
    reference_sha256: str | None,
) -> bool:
    if not map_path.is_file():
        return False
    sys.path.insert(0, str(prelink_dir))
    try:
        from fileset_emit import validate_map  # type: ignore
        from fileset_match import MATCHER_VERSION  # type: ignore
        from fileset_names import expected_signature  # type: ignore

        cached = json.loads(map_path.read_text(encoding="utf-8"))
        validate_map(original_data, native_data, cached)
        return (
            cached.get("matcher_version") == MATCHER_VERSION
            and cached.get("matcher_signature") == expected_signature(cached)
            and cached.get("reference_sha256") == reference_sha256
        )
    except Exception:
        return False
    finally:
        if sys.path and sys.path[0] == str(prelink_dir):
            sys.path.pop(0)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--kernel", required=True, type=Path)
    ap.add_argument("--prelinked", required=True, type=Path)
    ap.add_argument("--root", required=True, action="append")
    ap.add_argument("--slide", required=True)
    ap.add_argument("--output", required=True, type=Path)
    ap.add_argument("--early-security-init", action="append", default=[], metavar="BUNDLE=ORIGINAL_VA")
    ap.add_argument("--fileset-map", type=Path, default=None)
    ap.add_argument("--fileset-reference", type=Path, default=None)
    ap.add_argument("--allow-missing", action="store_true")
    args = ap.parse_args(argv)

    if args.output.exists():
        _fail(f"refuse to overwrite existing prelink candidate: {args.output}")

    tree_root = Path.cwd().resolve()
    device_root = _resolve_device_root(tree_root)
    tools_dir = device_root / "tools"
    if str(tools_dir) not in sys.path:
        sys.path.insert(0, str(tools_dir))
    import pack as pack_mod  # type: ignore

    clt_env = os.environ.get("UNIXNU_CLT_BIN", "").strip()
    clt_prefix = os.environ.get("CLT_PREFIX", "").strip()
    llvm_env = os.environ.get("UNIXNU_LLVM_BIN", "").strip()
    clt_dir = Path(clt_env) if clt_env else (Path(clt_prefix) / "bin" if clt_prefix else pack_mod.DEFAULT_CLT_BIN)
    llvm_dir = Path(llvm_env) if llvm_env else pack_mod.DEFAULT_LLVM_BIN
    nm = pack_mod.resolve_tool("nm", [clt_dir, llvm_dir])
    otool = pack_mod.resolve_tool("otool", [clt_dir])
    patch_bin = pack_mod.resolve_tool("patch", [Path("/usr/bin"), Path("/bin")])
    assert nm and otool and patch_bin

    env = pack_mod.deterministic_env(clt_dir)
    kernel_path = args.kernel.resolve()
    prelinked_path = args.prelinked.resolve()
    ref_path = args.fileset_reference.resolve() if args.fileset_reference else None
    if ref_path is not None and not ref_path.is_file():
        _fail(f"--fileset-reference kernel not found: {ref_path}")

    _audit_native_kernel(kernel_path, pack_mod, nm, otool, env, tree_root=tree_root)

    with tempfile.TemporaryDirectory(prefix="tb376fc-f2-prelink-") as tmp_s:
        tmp = Path(tmp_s)
        prelink_dir = _prepare_xnu_prelink_dir(tree_root, device_root, tmp, patch_bin)
        map_path = (args.fileset_map or args.output.with_suffix(".map.json")).resolve()

        original_data = prelinked_path.read_bytes()
        native_data = kernel_path.read_bytes()
        ref_sha = hashlib.sha256(ref_path.read_bytes()).hexdigest() if ref_path is not None else None

        if not _cached_map_usable(map_path, prelink_dir, original_data, native_data, ref_sha):
            match_cmd: list[object] = [
                sys.executable, "-B", prelink_dir / "fileset_match.py",
                prelinked_path, kernel_path, "--out", map_path,
            ]
            if ref_path is not None:
                match_cmd.extend(["--reference-kernel", ref_path])
            pack_mod.run_cmd(match_cmd, env=env)

        emit_cmd: list[object] = [
            sys.executable, "-B", tools_dir / "retained_emit.py",
            "--xnu-prelink-dir", prelink_dir,
            prelinked_path, kernel_path,
            "--map", map_path,
            "--output", args.output.resolve(),
        ]
        if args.allow_missing:
            emit_cmd.extend(["--allow-missing", "--unmapped-stub", "_unixnu_fileset_unmapped"])
        for init_spec in args.early_security_init:
            emit_cmd.extend(["--early-security-init", init_spec])
        seen_roots: set[str] = set()
        for root in args.root:
            if root not in seen_roots:
                seen_roots.add(root)
                emit_cmd.extend(["--root", root])
        pack_mod.run_cmd(emit_cmd, env=env)

    report_path = args.output.with_suffix(".json")
    if not report_path.is_file():
        _fail(f"retained_emit completed without writing diagnostic report: {report_path}")
    report = json.loads(report_path.read_text(encoding="utf-8"))
    crypto_owner = report.get("statistics", {}).get(
        "retained_crypto_seal_owner",
        report.get("retained_crypto_seal_owner"),
    )
    if crypto_owner != "com.apple.kec.corecrypto":
        _fail(f"unexpected retained_crypto_seal_owner: {crypto_owner!r}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
