#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Format 2 RELEASE fileset comparison-kernel builder for TB376FC.

Prepares an isolated comparison tree whose `.cache/xnu-work` reverses only the
board-level `device:patches/xnu/series` overlay (retaining the exact upstream
`arch`, `soc`, and `os` patch layers that match the stock `24A446` `MH_FILESET`
function and `__DATA` layout), writes a deterministic wrapper copy of upstream
`scripts/build-fileset-release-reference.py` under `fileset-reference-tree/`
that adds `_arm64_platform_sleep_hook` to the Linux `ld64` weak-import stub
pattern (leaving the upstream checkout unmodified on disk), and executes that
generated script so upstream's `inputs["script"]` cache digest tracks both the
upstream builder and TB376FC's stub pattern.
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
    candidates.append(Path(__file__).resolve().parents[1])
    for cand in candidates:
        if (cand / "board.toml").is_file() and (cand / "patches/xnu/series").is_file():
            return cand
    _fail("could not determine TB376FC device repository; set UNIXNU_DEVICE")
    raise AssertionError("unreachable")


def _link(target: Path, link: Path) -> None:
    link.parent.mkdir(parents=True, exist_ok=True)
    if link.is_symlink() or link.exists():
        if link.is_dir() and not link.is_symlink():
            shutil.rmtree(link)
        else:
            link.unlink()
    link.symlink_to(target.resolve())


def _prepare_clean_upstream_xnu_source(tree_root: Path, device_root: Path, ref_tree: Path) -> None:
    src_xnu = tree_root / ".cache/xnu-work"
    if not src_xnu.is_dir():
        _fail(f"missing patched XNU work tree: {src_xnu}")

    patch_dir = device_root / "patches/xnu"
    series = [
        ln.strip()
        for ln in (patch_dir / "series").read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.lstrip().startswith("#")
    ]
    patch_digests = {
        name: hashlib.sha256((patch_dir / name).read_bytes()).hexdigest()
        for name in series
    }
    xnu_inputs_json = tree_root.parent / "xnu-inputs.json"
    if not xnu_inputs_json.is_file():
        _fail(f"missing upstream XNU patch provenance record: {xnu_inputs_json}")
    inputs_raw = xnu_inputs_json.read_bytes()
    try:
        parsed_inputs = json.loads(inputs_raw.decode("utf-8"))
    except ValueError as exc:
        _fail(f"corrupt upstream XNU patch provenance record {xnu_inputs_json}: {exc}")
    if not isinstance(parsed_inputs, dict) or not parsed_inputs:
        _fail(f"empty upstream XNU patch provenance record: {xnu_inputs_json}")

    signature = hashlib.sha256(
        inputs_raw + json.dumps(patch_digests, sort_keys=True).encode("utf-8")
    ).hexdigest()

    dst_xnu = ref_tree / ".cache/xnu-work"
    stamp = ref_tree / ".xnu-upstream-source.sha256"
    if dst_xnu.is_dir() and stamp.is_file() and stamp.read_text(encoding="utf-8").strip() == signature:
        return

    # Unlink any old stamp before staging or replacing dst_xnu so an interrupted
    # or failed reverse-patch can never leave a stale valid stamp behind.
    stamp.unlink(missing_ok=True)
    dst_xnu.parent.mkdir(parents=True, exist_ok=True)

    patch_bin = shutil.which("patch") or "/usr/bin/patch"
    with tempfile.TemporaryDirectory(dir=str(dst_xnu.parent), prefix=".xnu-work-stage-") as stage_root_s:
        stage_root = Path(stage_root_s)
        staged_xnu = stage_root / "xnu-work"
        shutil.copytree(src_xnu, staged_xnu, symlinks=True, ignore=shutil.ignore_patterns(".git"))
        for name in reversed(series):
            pfile = patch_dir / name
            res = subprocess.run(
                [patch_bin, "-p1", "-R", "-f", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(pfile)],
                cwd=str(staged_xnu),
                stdin=subprocess.DEVNULL,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            if res.returncode != 0:
                _fail(f"failed reversing device patch {name} for RELEASE reference tree:\n{res.stdout}")

        if dst_xnu.is_symlink() or dst_xnu.is_file():
            dst_xnu.unlink()
        elif dst_xnu.is_dir():
            os.replace(dst_xnu, stage_root / "xnu-work-old")
        os.replace(staged_xnu, dst_xnu)

    stamp.write_text(signature + "\n", encoding="utf-8")


def _ensure_path_free_upstream_archives(tree_root: Path) -> None:
    """Rebuild libfirehose_kernel.a and libpthread_kernel.a with -ffile-prefix-map if they embed tree_root."""
    tree_bytes = str(tree_root).encode("utf-8")
    env = dict(os.environ, ZERO_AR_DATE="1")
    ccc_prev = env.get("CCC_OVERRIDE_OPTIONS", "#").strip() or "#"
    env["CCC_OVERRIDE_OPTIONS"] = (
        f"{ccc_prev} "
        f"+-ffile-prefix-map={tree_root}/.cache/libpthread-work=libpthread "
        f"+-ffile-prefix-map={tree_root}/.cache/libdispatch-work=libdispatch "
        f"+-ffile-prefix-map={tree_root}=tree "
        "+-fdebug-compilation-dir=."
    )

    firehose_ar = tree_root / ".cache/fakeroot/usr/local/lib/kernel/libfirehose_kernel.a"
    firehose_script = tree_root / "scripts/build-firehose.sh"
    if firehose_ar.is_file() and firehose_script.is_file() and tree_bytes in firehose_ar.read_bytes():
        res_fh = subprocess.run(["bash", str(firehose_script)], cwd=str(tree_root), env=env)
        if res_fh.returncode != 0:
            _fail("deterministic rebuild of libfirehose_kernel.a failed")
        if tree_bytes in firehose_ar.read_bytes():
            _fail(f"libfirehose_kernel.a still embeds build tree path: {firehose_ar}")

    pthread_ar = tree_root / "build/libpthread-kernel/libpthread_kernel.a"
    pthread_script = tree_root / "scripts/build-libpthread-kernel.py"
    if pthread_ar.is_file() and pthread_script.is_file() and tree_bytes in pthread_ar.read_bytes():
        res_pt = subprocess.run([sys.executable, "-B", str(pthread_script)], cwd=str(tree_root), env=env)
        if res_pt.returncode != 0:
            _fail("deterministic rebuild of libpthread_kernel.a failed")
        if tree_bytes in pthread_ar.read_bytes():
            _fail(f"libpthread_kernel.a still embeds build tree path: {pthread_ar}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--tree", type=Path, default=Path("."))
    ap.add_argument("--lto", action="store_true")
    args = ap.parse_args(argv)

    tree_root = args.tree.resolve()
    device_root = _resolve_device_root(tree_root)
    upstream_script = tree_root / "scripts/build-fileset-release-reference.py"
    if not upstream_script.is_file():
        _fail(f"missing upstream build-fileset-release-reference.py: {upstream_script}")

    _ensure_path_free_upstream_archives(tree_root)

    ref_out = tree_root / "build/xnu/fileset-reference"
    ref_out.mkdir(parents=True, exist_ok=True)
    ref_tree = tree_root / "build/xnu/fileset-reference-tree"
    ref_tree.mkdir(parents=True, exist_ok=True)

    det_bin = ref_tree / ".deterministic-bin"
    det_bin.mkdir(parents=True, exist_ok=True)
    whoami_shim = det_bin / "whoami"
    whoami_body = "#!/bin/sh\necho unixnu\n"
    if not whoami_shim.is_file() or whoami_shim.read_text(encoding="utf-8") != whoami_body:
        whoami_shim.write_text(whoami_body, encoding="utf-8")
        os.chmod(whoami_shim, 0o755)

    _link(tree_root / ".cache/fakeroot", ref_tree / ".cache/fakeroot")
    for sub in ("corecrypto-2023", "libpthread-kernel", "armdt-platform", "armcpu"):
        _link(tree_root / "build" / sub, ref_tree / "build" / sub)
    _link(ref_out, ref_tree / "build/xnu/fileset-reference")

    _prepare_clean_upstream_xnu_source(tree_root, device_root, ref_tree)

    stub_anchor = (
        r'''stub_names = sorted(set(re.findall(r'^\s+"(_(?:native_[a-z0-9_]+|boot_log_[a-z0-9_]+|boot_cache_input_capture))"', build_log, re.M)))'''
    )
    stub_replacement = (
        r'''stub_names = sorted(set(re.findall(r'^\s+"(_(?:native_[a-z0-9_]+|boot_log_[a-z0-9_]+|boot_cache_input_capture|arm64_platform_sleep_hook))"', build_log, re.M)))'''
    )
    env_anchor = (
        "    env = dict(os.environ, KERNEL_SDKROOT=str(sdk),\n"
        "               XNU_AVAILABILITY_PL=str(sdk/'usr/local/libexec/availability.pl'))"
    )
    env_replacement = (
        "    env = dict(os.environ, KERNEL_SDKROOT=str(sdk),\n"
        "               XNU_AVAILABILITY_PL=str(sdk/'usr/local/libexec/availability.pl'),\n"
        "               ZERO_AR_DATE='1',\n"
        "               KERNEL_BUILD_DATE='Thu Jan  1 00:00:00 UTC 1970',\n"
        "               KERNEL_BUILD_OBJROOT='xnu/release',\n"
        "               PATH=str(root / '.deterministic-bin') + os.pathsep + os.environ.get('PATH', ''))"
    )
    flags_anchor = "    if platform.system() == 'Linux':\n        flags += ' -fno-ptrauth-auth-traps'"
    flags_replacement = (
        "    flags += f' -ffile-prefix-map={source}=xnu -ffile-prefix-map={output}=ref -ffile-prefix-map={root}=tree -fdebug-compilation-dir=.'\n"
        "    if platform.system() == 'Linux':\n        flags += ' -fno-ptrauth-auth-traps'"
    )

    ld_anchor = "        'LD_KERNEL_ARCHIVES='+' '.join(["
    ld_replacement = "        'LD_KERNEL_ARCHIVES='+' '.join([f'-Wl,-oso_prefix,{root}/',"

    source = upstream_script.read_text(encoding="utf-8")
    for label, anc in (("stub_names", stub_anchor), ("env", env_anchor), ("flags", flags_anchor), ("ld", ld_anchor)):
        if source.count(anc) != 1:
            _fail(f"upstream build-fileset-release-reference.py {label} anchor changed")
    patched_body = (
        source.replace(stub_anchor, stub_replacement, 1)
        .replace(env_anchor, env_replacement, 1)
        .replace(flags_anchor, flags_replacement, 1)
        .replace(ld_anchor, ld_replacement, 1)
    )
    bridge_sha = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    generated_source = f"# bridge_script_sha256: {bridge_sha}\n" + patched_body
    generated_script = ref_tree / "build-fileset-release-reference-tb376fc.py"
    if not generated_script.is_file() or generated_script.read_text(encoding="utf-8") != generated_source:
        tmp_script = generated_script.with_suffix(".py.tmp")
        tmp_script.write_text(generated_source, encoding="utf-8")
        os.chmod(tmp_script, 0o755)
        os.replace(tmp_script, generated_script)

    cmd = [sys.executable, "-B", str(generated_script), "--tree", str(ref_tree)]
    if args.lto:
        cmd.append("--lto")
    res = subprocess.run(cmd)
    if res.returncode != 0:
        raise SystemExit(res.returncode)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
