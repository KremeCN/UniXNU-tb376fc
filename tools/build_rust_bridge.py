#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Deterministic arm64e Rust Metal2Vulkan bridge archive builder for UniXNU-tb376fc.

Builds libNativeMetalBridge_pac.a strictly in an isolated temporary directory
from:
  1. Pinned metal2vulkan@87a869f7 (--metal2vulkan-src) + upstream UniXNU bridge
     patches + patches/metal2vulkan/0001..0004.
  2. UniXNU drivers/AdrenoMetal (--unixnu-root) patched with
     patches/adreno-metal/0001..0022 and assembled AIR fixtures.
  3. Locked crate versions in tools/policies/Cargo.bridge.lock with
     -Z build-std=std,panic_unwind and -C llvm-args=-enable-machine-outliner=never,
     followed by the 7 _nmb_pac_* callback symbol renames required by
     tools/build_gpu_addon.py.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path
from typing import Sequence

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent
LOCKFILE_PATH = REPO_ROOT / "tools/policies/Cargo.bridge.lock"
EXPECTED_M2V_PIN = "87a869f7fc4b73265d4812c40d8cccb6a83c7b17"

EXPECTED_UPSTREAM_BRIDGE_PATCH_COUNT = 15

PAC_CALLBACK_RENAMES: dict[str, str] = {
    "_pthread_create": "_nmb_pac_pthread_create",
    "__tlv_atexit": "_nmb_pac_tlv_atexit",
    "_atexit": "_nmb_pac_atexit",
    "___cxa_atexit": "_nmb_pac_cxa_atexit",
    "__dyld_register_func_for_add_image": "_nmb_pac_dyld_register_func_for_add_image",
    "__Unwind_Backtrace": "_nmb_pac_Unwind_Backtrace",
    "_dlsym": "_nmb_pac_dlsym",
}

OFFLINE_PATCHABLE_CRATES: tuple[tuple[str, str], ...] = (
    ("serde", "1.0.229"),
    ("serde_core", "1.0.229"),
    ("serde_derive", "1.0.229"),
    ("serde_json", "1.0.154"),
)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read_series(series_file: Path) -> list[str]:
    return [
        ln.strip()
        for ln in series_file.read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.strip().startswith("#")
    ]


def render_cargo_manifest(
    local_crate_overrides: dict[str, Path] | None = None,
) -> str:
    lines = [
        "[package]",
        'name = "adreno-metal-bridge"',
        'version = "0.1.0"',
        'edition = "2024"',
        "[workspace]",
        "[lib]",
        'crate-type = ["staticlib"]',
        'path = "../AdrenoMetal/bridge/NativeMetalBridge.rs"',
        "[dependencies]",
        'metal2vulkan = { path = "../metal2vulkan/crates/metal2vulkan", features = ["ash"] }',
        'metal2vulkan-runtime = { path = "../metal2vulkan/crates/metal2vulkan-runtime" }',
        'libc = "0.2"',
        'sha2 = { version = "0.10", features = ["asm"] }',
        "[profile.release]",
        'panic = "unwind"',
        "debug = 1",
        'lto = "fat"',
        "codegen-units = 1",
    ]
    if local_crate_overrides:
        lines.append("[patch.crates-io]")
        for cname, cpath in sorted(local_crate_overrides.items()):
            lines.append(f"{cname} = {{ path = {json.dumps(str(cpath))} }}")
    lines.append("")
    return "\n".join(lines)


def strip_patched_lock_sources(lock_text: str, patched_names: set[str]) -> str:
    blocks = lock_text.split("\n\n")
    out_blocks: list[str] = []
    for blk in blocks:
        lines = blk.splitlines()
        pkg_name = None
        for ln in lines:
            if ln.startswith('name = "'):
                pkg_name = ln.split('"')[1]
                break
        if pkg_name in patched_names:
            lines = [ln for ln in lines if not ln.startswith(("source = ", "checksum = "))]
        out_blocks.append("\n".join(lines))
    res = "\n\n".join(out_blocks)
    return res if res.endswith("\n") else res + "\n"


def discover_cached_crates(cargo_home: Path) -> dict[str, Path]:
    reg_src = cargo_home / "registry/src"
    found: dict[str, Path] = {}
    if not reg_src.is_dir():
        return found
    for cname, cver in OFFLINE_PATCHABLE_CRATES:
        matches = sorted(reg_src.glob(f"*/{cname}-{cver}"))
        for cand in matches:
            if (cand / "Cargo.toml").is_file():
                found[cname] = cand
                break
    return found


def discover_sdk_ld64(sdk_root: Path, unixnu_root: Path) -> Path:
    for cand in (
        sdk_root / "iPhoneOS-ld64.sdk",
        sdk_root / "iPhoneOS.sdk",
        unixnu_root / ".cache/sdk/iPhoneOS-ld64.sdk",
    ):
        if cand.is_dir():
            return cand.resolve()
    raise SystemExit(f"ERROR: Could not locate iPhoneOS-ld64.sdk or iPhoneOS.sdk under {sdk_root}")


def verify_archive_no_host_paths(blob: bytes, forbidden_paths: Sequence[str]) -> None:
    patterns = [b"/Users/", b"C:\\Users\\", b"rsproxy"]
    for tok in forbidden_paths:
        if tok:
            patterns.append(tok.encode("utf-8"))
    for pat in patterns:
        idx = blob.find(pat)
        if idx != -1:
            raise RuntimeError(f"Bridge archive leaked host/mirror path token {pat!r} near byte offset {idx}")


def run_self_test() -> int:
    if not LOCKFILE_PATH.is_file():
        raise SystemExit(f"FAIL: missing lockfile {LOCKFILE_PATH}")
    lock_txt = LOCKFILE_PATH.read_text(encoding="utf-8")
    parsed = tomllib.loads(lock_txt)
    pkgs = {(p["name"], p["version"]): p for p in parsed.get("package", [])}
    for cname, cver in OFFLINE_PATCHABLE_CRATES:
        pkg = pkgs.get((cname, cver))
        if not pkg or "source" not in pkg or len(pkg.get("checksum", "")) != 64:
            raise SystemExit(f"FAIL: lockfile missing crates.io source/checksum for {cname} {cver}")
    for tok in ("/ho" + "me/", "/Users/", "C:\\Users\\"):
        if tok in lock_txt:
            raise SystemExit(f"FAIL: forbidden token {tok!r} in {LOCKFILE_PATH}")

    m2v_series = read_series(REPO_ROOT / "patches/metal2vulkan/series")
    am_series = read_series(REPO_ROOT / "patches/adreno-metal/series")
    if len(m2v_series) < 4 or len(am_series) < 22:
        raise SystemExit("FAIL: unexpected metal2vulkan or adreno-metal series count")
    for p in m2v_series:
        if not (REPO_ROOT / "patches/metal2vulkan" / p).is_file():
            raise SystemExit(f"FAIL: missing patch {p}")
    for p in am_series:
        if not (REPO_ROOT / "patches/adreno-metal" / p).is_file():
            raise SystemExit(f"FAIL: missing patch {p}")

    if len(PAC_CALLBACK_RENAMES) != 7:
        raise SystemExit("FAIL: expected 7 PAC callback symbol renames")

    sample_manifest = render_cargo_manifest()
    tomllib.loads(sample_manifest)
    stripped = strip_patched_lock_sources(lock_txt, {"serde", "serde_core", "serde_derive", "serde_json"})
    parsed_stripped = tomllib.loads(stripped)
    for p in parsed_stripped.get("package", []):
        if p["name"] == "serde":
            assert "source" not in p and "checksum" not in p

    verify_archive_no_host_paths(b"/bridge/metal2vulkan/src/lib.rs\0/cargo/registry/src/serde-1.0.229\0", ("/tmp/build",))
    try:
        verify_archive_no_host_paths(b"bad /tmp/build/src.rs", ("/tmp/build",))
    except RuntimeError:
        pass
    else:
        raise SystemExit("FAIL: verify_archive_no_host_paths missed leaked path")

    print(
        f"PASS: build_rust_bridge.py --self-test "
        f"(lock_pkgs={len(pkgs)}, m2v_patches={len(m2v_series)}, am_patches={len(am_series)}, pac_syms=7)"
    )
    return 0


def build_once(
    work: Path,
    unixnu_root: Path,
    m2v_src: Path,
    sdk_ld64: Path,
    llvm_bin: Path,
    clt_bin: Path,
    cargo_bin: Path,
    jobs: int,
    offline: bool,
) -> Path:
    pin_json = unixnu_root / "scripts/data/gpu-metal-vulkan-inputs.json"
    pin = (
        json.loads(pin_json.read_text(encoding="utf-8"))["translator"]["commit"]
        if pin_json.is_file()
        else EXPECTED_M2V_PIN
    )

    m2v = work / "metal2vulkan"
    m2v.mkdir(parents=True)
    p1 = subprocess.Popen(["git", "-C", str(m2v_src), "archive", pin], stdout=subprocess.PIPE)
    p2 = subprocess.Popen(["tar", "-x", "-C", str(m2v)], stdin=p1.stdout)
    assert p1.stdout is not None
    p1.stdout.close()
    if p2.wait() != 0 or p1.wait() != 0:
        raise RuntimeError(f"Failed to archive metal2vulkan at pinned commit {pin}")

    git_id = dict(
        os.environ,
        GIT_AUTHOR_NAME="build",
        GIT_AUTHOR_EMAIL="build@localhost",
        GIT_COMMITTER_NAME="build",
        GIT_COMMITTER_EMAIL="build@localhost",
    )
    subprocess.run(["git", "-C", str(m2v), "init", "-q"], check=True)
    subprocess.run(["git", "-C", str(m2v), "add", "-A"], check=True)
    subprocess.run(["git", "-C", str(m2v), "commit", "-q", "-m", "pin"], env=git_id, check=True)

    up_patch_dir = unixnu_root / "drivers/AdrenoMetal/bridge/patches"
    up_patches = sorted(up_patch_dir.glob("*.patch"))
    if len(up_patches) != EXPECTED_UPSTREAM_BRIDGE_PATCH_COUNT:
        raise RuntimeError(
            f"Expected {EXPECTED_UPSTREAM_BRIDGE_PATCH_COUNT} upstream bridge patches in {up_patch_dir}, got {len(up_patches)}"
        )
    for patch_path in up_patches:
        subprocess.run(["git", "-C", str(m2v), "apply", str(patch_path)], check=True)

    iface_chk = unixnu_root / "scripts/check-metal-runtime-interface.py"
    if iface_chk.is_file():
        subprocess.run([sys.executable, "-B", str(iface_chk), "--source", str(m2v)], check=True)

    for pname in read_series(REPO_ROOT / "patches/metal2vulkan/series"):
        subprocess.run(
            ["patch", "-p1", "--fuzz=0", "--batch", "-i", str(REPO_ROOT / "patches/metal2vulkan" / pname)],
            cwd=m2v,
            check=True,
            stdout=subprocess.DEVNULL,
        )

    idx = work / "m2v-idx"
    env_git = dict(os.environ, GIT_INDEX_FILE=str(idx))
    subprocess.run(["git", "-C", str(m2v), "read-tree", "HEAD"], env=env_git, check=True)
    subprocess.run(["git", "-C", str(m2v), "add", "-A"], env=env_git, check=True)
    patched_tree = subprocess.check_output(["git", "-C", str(m2v), "write-tree"], env=env_git, text=True).strip()
    idx.unlink(missing_ok=True)

    runtime_id = hashlib.sha256(f"{pin}\n{patched_tree}".encode("utf-8")).hexdigest()[:32]
    component_id = subprocess.check_output(
        ["git", "-C", str(unixnu_root / "drivers/AdrenoMetal"), "rev-parse", "HEAD"],
        text=True,
    ).strip()

    am = work / "AdrenoMetal"
    shutil.copytree(unixnu_root / "drivers/AdrenoMetal", am, ignore=shutil.ignore_patterns(".git"))
    for pname in read_series(REPO_ROOT / "patches/adreno-metal/series"):
        subprocess.run(
            ["patch", "-p1", "--fuzz=0", "--batch", "-i", str(REPO_ROOT / "patches/adreno-metal" / pname)],
            cwd=am,
            check=True,
            stdout=subprocess.DEVNULL,
        )

    llvm_as = (llvm_bin / "llvm-as") if (llvm_bin / "llvm-as").is_file() else Path(shutil.which("llvm-as") or "/usr/bin/llvm-as")
    air_dir = work / "air"
    air_dir.mkdir()
    airs: dict[str, Path] = {}
    for key, src in (
        ("runtime_examples", m2v / "crates/metal2vulkan-validation/fixtures/public/examples/runtime_examples.ll"),
        ("function_constant", m2v / "crates/metal2vulkan-validation/fixtures/public/kernel_function_constant_gate_fold.ll"),
        ("scanout_convert", am / "shaders/scanout_convert.ll"),
        ("ycbcr_convert", am / "shaders/ycbcr_convert.ll"),
    ):
        dst = air_dir / f"{key}.air"
        subprocess.run([str(llvm_as), "-o", str(dst), src.name], cwd=src.parent, check=True)
        airs[key] = dst

    cargo_home = Path(os.environ.get("CARGO_HOME", Path.home() / ".cargo")).resolve()
    rustup_home = Path(os.environ.get("RUSTUP_HOME", Path.home() / ".rustup")).resolve()
    overrides: dict[str, Path] = {}
    if offline:
        cached = discover_cached_crates(cargo_home)
        if len(cached) == len(OFFLINE_PATCHABLE_CRATES):
            vdir = work / "vendored"
            vdir.mkdir()
            for cname, csrc in cached.items():
                vdst = vdir / f"{cname}-{csrc.name.split('-')[-1]}"
                shutil.copytree(csrc, vdst)
                overrides[cname] = Path(f"../vendored/{vdst.name}")

    crate_dir = work / "crate"
    crate_dir.mkdir()
    manifest = crate_dir / "Cargo.toml"
    manifest.write_text(render_cargo_manifest(overrides or None), encoding="utf-8")

    lock_txt = LOCKFILE_PATH.read_text(encoding="utf-8")
    if overrides:
        lock_txt = strip_patched_lock_sources(lock_txt, set(overrides))
    (crate_dir / "Cargo.lock").write_text(lock_txt, encoding="utf-8")

    clang = llvm_bin / "clang"
    clangxx = llvm_bin / "clang++"
    ar = clt_bin / "ar"
    ranlib = clt_bin / "ranlib"
    libtool = clt_bin / "libtool"
    llvm_objcopy = (
        (llvm_bin / "llvm-objcopy")
        if (llvm_bin / "llvm-objcopy").is_file()
        else Path(shutil.which("llvm-objcopy") or "/usr/bin/llvm-objcopy")
    )

    reg_dirs = sorted((cargo_home / "registry/src").glob("*")) if (cargo_home / "registry/src").is_dir() else []
    remap_flags = [
        f"--remap-path-prefix={work}=/bridge",
        f"--remap-path-prefix={cargo_home}=/cargo",
        *[f"--remap-path-prefix={rd}=/cargo/registry/src" for rd in reg_dirs],
        f"--remap-path-prefix={rustup_home}=/rustup",
    ]
    rustflags = " ".join(["-C llvm-args=-enable-machine-outliner=never", *remap_flags])

    cflags_ios = f"-target arm64e-apple-ios27.0 -isysroot {sdk_ld64}"
    target_dir = work / "cargo-target"
    cargo_env = dict(
        os.environ,
        PATH=f"{cargo_bin.parent}:{os.environ.get('PATH', '')}",
        ZERO_AR_DATE="1",
        RUSTC_BOOTSTRAP="1",
        RUSTFLAGS=rustflags,
        IPHONEOS_DEPLOYMENT_TARGET="27.0",
        NMB_COMPONENT_ID=component_id,
        NMB_RUNTIME_ID=runtime_id,
        NMB_FIXTURE_AIR=str(airs["runtime_examples"]),
        NMB_FC_AIR=str(airs["function_constant"]),
        NMB_SCANOUT_AIR=str(airs["scanout_convert"]),
        NMB_YCBCR_AIR=str(airs["ycbcr_convert"]),
        CC_x86_64_unknown_linux_gnu=shutil.which("cc") or "/usr/bin/cc",
        CXX_x86_64_unknown_linux_gnu=shutil.which("c++") or "/usr/bin/c++",
        CARGO_TARGET_X86_64_UNKNOWN_LINUX_GNU_LINKER=shutil.which("cc") or "/usr/bin/cc",
        CC_aarch64_unknown_linux_gnu=shutil.which("cc") or "/usr/bin/cc",
        CXX_aarch64_unknown_linux_gnu=shutil.which("c++") or "/usr/bin/c++",
        CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=shutil.which("cc") or "/usr/bin/cc",
        CC_arm64e_apple_ios=str(clang),
        CXX_arm64e_apple_ios=str(clangxx),
        CFLAGS_arm64e_apple_ios=cflags_ios,
        CXXFLAGS_arm64e_apple_ios=cflags_ios,
        AR_arm64e_apple_ios=str(ar),
        RANLIB_arm64e_apple_ios=str(ranlib),
        CARGO_TARGET_ARM64E_APPLE_IOS_AR=str(ar),
        CARGO_TARGET_ARM64E_APPLE_IOS_LINKER=str(clang),
    )

    cargo_cmd = [
        str(cargo_bin),
        "-Z",
        "build-std=std,panic_unwind",
        "build",
        "--release",
        "--manifest-path",
        str(manifest),
        "--target",
        "arm64e-apple-ios",
        "--target-dir",
        str(target_dir),
        f"-j{jobs}",
    ]
    if offline:
        cargo_cmd.append("--offline")
    else:
        cargo_cmd.append("--locked")

    subprocess.run(cargo_cmd, env=cargo_env, check=True)
    raw_a = target_dir / "arm64e-apple-ios/release/libadreno_metal_bridge.a"
    if not raw_a.is_file():
        raise RuntimeError(f"Expected static archive missing: {raw_a}")

    cctools_env = dict(os.environ, PATH=f"{clt_bin}:{os.environ.get('PATH', '')}", ZERO_AR_DATE="1")
    redef = [f"--redefine-sym={src}={dst}" for src, dst in PAC_CALLBACK_RENAMES.items()]
    pac_a = work / "libNativeMetalBridge_pac.a"
    with tempfile.TemporaryDirectory(dir=work) as td:
        td_p = Path(td)
        subprocess.run([str(ar), "x", str(raw_a)], cwd=td_p, env=cctools_env, check=True)
        objs = sorted(p for p in td_p.iterdir() if p.is_file() and p.suffix == ".o")
        for obj in objs:
            subprocess.run([str(llvm_objcopy), *redef, str(obj)], check=True)
        subprocess.run([str(libtool), "-static", "-o", str(pac_a), *map(str, objs)], env=cctools_env, check=True)

    user_tok = os.environ.get("USER", "")
    verify_archive_no_host_paths(
        pac_a.read_bytes(),
        (str(work), str(cargo_home), str(rustup_home), user_tok),
    )
    return pac_a


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Build deterministic arm64e libNativeMetalBridge_pac.a for tools/build_gpu_addon.py."
    )
    ap.add_argument("--self-test", action="store_true", help="Run offline lockfile and manifest self-tests.")
    ap.add_argument("--unixnu-root", type=Path, default=Path(os.environ["UNIXNU_ROOT"]) if os.environ.get("UNIXNU_ROOT") else None)
    ap.add_argument("--metal2vulkan-src", type=Path, default=None, help="Path to metal2vulkan git checkout containing 87a869f7.")
    ap.add_argument("--sdk-root", type=Path, default=Path(os.environ["IPHONEOS_SDK_ROOT"]) if os.environ.get("IPHONEOS_SDK_ROOT") else None)
    ap.add_argument("--llvm-bin", type=Path, default=Path(os.environ.get("UNIXNU_LLVM_BIN", "/opt/unixnu-linux/llvm/bin")))
    ap.add_argument("--clt-bin", type=Path, default=Path(os.environ.get("UNIXNU_CLT_BIN", "/opt/unixnu-linux/CommandLineTools/usr/bin")))
    ap.add_argument("--out", type=Path, default=None, help="Output path for libNativeMetalBridge_pac.a.")
    ap.add_argument("--offline", action="store_true", help="Pass --offline to Cargo using local registry cache.")
    ap.add_argument("--verify-determinism", action="store_true", help="Build twice and assert identical SHA-256.")
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count() or 8)
    return ap.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        return run_self_test()

    if not args.unixnu_root or not args.metal2vulkan_src or not args.sdk_root or not args.out:
        raise SystemExit("ERROR: --unixnu-root, --metal2vulkan-src, --sdk-root, and --out are required")

    unixnu_root = args.unixnu_root.resolve()
    m2v_src = args.metal2vulkan_src.resolve()
    sdk_ld64 = discover_sdk_ld64(args.sdk_root.resolve(), unixnu_root)
    out_path = args.out.resolve()

    try:
        rel = out_path.relative_to(REPO_ROOT)
        if not rel.parts or rel.parts[0] not in ("build", "out"):
            raise SystemExit(f"ERROR: --out inside repository must live under build/ or out/ (got {out_path})")
    except ValueError:
        pass

    cargo_str = shutil.which("cargo") or str(Path(os.environ.get("CARGO_HOME", Path.home() / ".cargo")) / "bin/cargo")
    cargo_bin = Path(cargo_str)
    if not cargo_bin.is_file():
        raise SystemExit("ERROR: cargo not found; install Rust nightly / rust-src toolchain")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="tb376fc-rust-bridge-a-") as td1:
        pac1 = build_once(
            Path(td1),
            unixnu_root,
            m2v_src,
            sdk_ld64,
            args.llvm_bin.resolve(),
            args.clt_bin.resolve(),
            cargo_bin,
            args.jobs,
            args.offline,
        )
        sha1 = sha256_file(pac1)
        shutil.copyfile(pac1, out_path)

    if args.verify_determinism:
        with tempfile.TemporaryDirectory(prefix="tb376fc-rust-bridge-b-") as td2:
            pac2 = build_once(
                Path(td2),
                unixnu_root,
                m2v_src,
                sdk_ld64,
                args.llvm_bin.resolve(),
                args.clt_bin.resolve(),
                cargo_bin,
                args.jobs,
                args.offline,
            )
            sha2 = sha256_file(pac2)
        if sha1 != sha2:
            raise SystemExit(f"ERROR: Rust bridge determinism mismatch: {sha1} != {sha2}")

    print(f"[BRIDGE-OK] {out_path} ({out_path.stat().st_size} B, sha256={sha1})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
