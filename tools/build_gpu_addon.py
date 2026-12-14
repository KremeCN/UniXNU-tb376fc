#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Standalone deterministic builder and verifier for the TB376FC GPU userspace addon.

Builds strictly from UniXNU-tb376fc/patches/{adreno-metal,turnip,metal2vulkan}/,
UniXNU-tb376fc/drivers/gpu/metal/, and external upstream checkouts (--unixnu-root,
--mesa-src, --mesa-build, --sdk-root, --bridge-archive):
  - libvulkan_freedreno.dylib (Mesa A8xx + patches/turnip/0001..0006)
  - NativeAdrenoMetal bundle (UniXNU AdrenoMetal + patches/adreno-metal/0001..0018
    + drivers/gpu/metal/{Tb376fcIos27MetalShim.mm,Tb376fcLockScreenClockFix.h,Tb376fcExternalWallpaperFix.h,Tb376fcMetalSyncPolicy.h}
    + libNativeMetalBridge_pac.a built with patches/metal2vulkan/0001 +
      patches/adreno-metal/{0007,0009,0010,0011,0013,0015,0016,0018} + patched shaders/scanout_convert.ll)
  - gpuaddon.bin (deterministic NGPUADD2 archive)
  - trustcache.bin (deterministic 3-module v2 TrustCache)
  - gpu-addon-manifest.json (verification manifest, zero host paths)

Strict isolation & gates:
  - Never modifies --unixnu-root, --mesa-src, or tracked repository directories.
  - All patching, compiling, linking, stripping, and 4K signing happen inside a
    fresh TemporaryDirectory deleted unconditionally on exit.
  - Enforces host ASan+UBSan PASS, 0 compiler warnings (-Wall -Wextra -Werror),
    raw_blr=0 after rust-pac-rewrite.py, quartzcore_linked=False, 4K Mach-O
    CodeSignature verification, and optional 2x bit-exact SHA-256 determinism.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import uuid
import zlib

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = REPO_ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import codesign4k  # noqa: E402

DEFAULT_LLVM_BIN = Path("/opt/unixnu-linux/llvm/bin")
DEFAULT_CLT_BIN = Path("/opt/unixnu-linux/CommandLineTools/usr/bin")
TARGET_TRIPLE = "arm64e-apple-ios27.0"

INFO_PLIST_XML = """<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
\t<key>CFBundleExecutable</key>
\t<string>NativeAdrenoMetal</string>
\t<key>CFBundleIdentifier</key>
\t<string>org.blu-sharky.NativeAdrenoMetal</string>
\t<key>CFBundlePackageType</key>
\t<string>BNDL</string>
\t<key>CFBundleShortVersionString</key>
\t<string>1</string>
\t<key>CFBundleVersion</key>
\t<string>1</string>
\t<key>MinimumOSVersion</key>
\t<string>27.0</string>
\t<key>NSPrincipalClass</key>
\t<string>NativeAdrenoMetalDevice</string>
</dict>
</plist>
"""


class AddonBuildError(RuntimeError):
    """Raised when any GPU addon build or safety gate fails."""


def sha256_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def sha256_file(p: Path) -> str:
    return sha256_bytes(p.read_bytes())


def resolve_tool(name: str, search_dirs: list[Path], *, required: bool = True) -> Path | None:
    for d in search_dirs:
        cand = d / name
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand
    found = shutil.which(name)
    if found:
        return Path(found)
    if required:
        raise AddonBuildError(f"Required tool '{name}' not found (checked {search_dirs} and PATH)")
    return None


def discover_sdk(sdk_root_arg: str | None, unixnu_root: Path) -> tuple[Path, Path]:
    candidates: list[Path] = []
    raw = sdk_root_arg or os.environ.get("IPHONEOS_SDK_ROOT", "").strip()
    if raw:
        candidates.append(Path(raw))
    for base in (unixnu_root.parent / "sdks", unixnu_root / "sdks"):
        if base.is_dir():
            for child in sorted(base.glob("iphoneos-*"), reverse=True):
                candidates.append(child)
    for cand in candidates:
        c = cand.resolve()
        if (c / "iPhoneOS-ld64.sdk").is_dir() and (c / "darwin").is_dir():
            return c / "iPhoneOS-ld64.sdk", c / "darwin"
        if (c.parent / "iPhoneOS-ld64.sdk").is_dir() and (c.parent / "darwin").is_dir():
            return c.parent / "iPhoneOS-ld64.sdk", c.parent / "darwin"
    raise AddonBuildError(
        "iOS SDK not found. Pass --sdk-root <dir-containing-iPhoneOS-ld64.sdk-and-darwin> or set IPHONEOS_SDK_ROOT."
    )


def validate_v2_trust_module(mod: bytes, idx: int) -> list[str]:
    if len(mod) < 24:
        raise AddonBuildError(f"TrustCache module {idx} too short ({len(mod)} B)")
    ver, _uid, nent = struct.unpack_from("<I16sI", mod, 0)
    if ver != 2 or len(mod) != 24 + nent * 24:
        raise AddonBuildError(f"TrustCache module {idx} invalid v2 header/length (ver={ver}, nent={nent})")
    prev = b""
    out: list[str] = []
    for i in range(nent):
        entry = mod[24 + i * 24 : 24 + (i + 1) * 24]
        h = entry[:20]
        if h <= prev:
            raise AddonBuildError(f"TrustCache module {idx} unsorted/duplicate hash at index {i}")
        prev = h
        out.append(h.hex())
    return out


def unpack_ngpuadd2(blob: bytes) -> list[tuple[str, int, bytes]]:
    if blob[:8] != b"NGPUADD2":
        raise AddonBuildError("Invalid NGPUADD2 magic")
    cnt, flags, tot = struct.unpack_from("<IIQ", blob, 8)
    if flags != 0 or tot != len(blob) or not (1 <= cnt <= 4096):
        raise AddonBuildError(f"Invalid NGPUADD2 header (cnt={cnt}, flags={flags}, tot={tot})")
    off = 24
    out: list[tuple[str, int, bytes]] = []
    for _ in range(cnt):
        nlen, mode, raw_len, zlen = struct.unpack_from("<IIQQ", blob, off)
        off += 24
        raw_name = blob[off : off + nlen]
        if not raw_name or raw_name[-1] != 0 or b"\x00" in raw_name[:-1]:
            raise AddonBuildError("Malformed NGPUADD2 entry name")
        name = raw_name[:-1].decode("utf-8")
        off += (nlen + 7) & ~7
        raw_data = zlib.decompress(blob[off : off + zlen])
        if len(raw_data) != raw_len:
            raise AddonBuildError(f"NGPUADD2 decompressed size mismatch for {name}")
        off += (zlen + 7) & ~7
        out.append((name, mode, raw_data))
    if off != len(blob):
        raise AddonBuildError("Trailing bytes in NGPUADD2 container")
    return out


def pack_ngpuadd2(entries: list[tuple[str, int, bytes]]) -> tuple[bytes, dict[str, object]]:
    if not (1 <= len(entries) <= 4096):
        raise AddonBuildError(f"Invalid NGPUADD2 entry count: {len(entries)}")
    ordered = sorted(entries, key=lambda x: x[0])
    seen: set[str] = set()

    def pad8(b: bytes) -> bytes:
        return b + bytes(-len(b) % 8)

    body = bytearray()
    total_raw = 0
    max_name = 0
    max_full = 0
    for name, mode, data in ordered:
        if name in seen:
            raise AddonBuildError(f"Duplicate NGPUADD2 entry: {name}")
        seen.add(name)
        enc = name.encode("utf-8") + b"\x00"
        full_len = len("/private/var/ngpu/") + len(enc)
        if not (2 <= len(enc) <= 160) or name.startswith("/") or ".." in name.split("/"):
            raise AddonBuildError(f"Invalid NGPUADD2 path: {name}")
        if full_len >= 192 or (mode & ~0o777) != 0:
            raise AddonBuildError(f"NGPUADD2 path/mode out of bounds: {name} ({oct(mode)})")
        max_name = max(max_name, len(enc))
        max_full = max(max_full, full_len)
        packed = zlib.compress(data, 6)
        total_raw += len(data)
        body += struct.pack("<IIQQ", len(enc), mode, len(data), len(packed)) + pad8(enc) + pad8(packed)

    blob = b"NGPUADD2" + struct.pack("<IIQ", len(ordered), 0, 24 + len(body)) + bytes(body)
    if len(unpack_ngpuadd2(blob)) != len(ordered):
        raise AddonBuildError("NGPUADD2 roundtrip verification failed")
    return blob, {
        "bytes": len(blob),
        "sha256": sha256_bytes(blob),
        "file_count": len(ordered),
        "total_uncompressed_bytes": total_raw,
        "max_name_bytes_incl_nul": max_name,
        "max_kernel_path_bytes_incl_nul": max_full,
        "entries": [n for n, _, _ in ordered],
    }


def _read_der_tlv(buf: bytes, off: int) -> tuple[int, bytes, int]:
    if off + 2 > len(buf):
        raise AddonBuildError("Truncated DER TLV in IM4P TrustCache")
    tag = buf[off]
    length = buf[off + 1]
    off += 2
    if length & 0x80:
        nbytes = length & 0x7F
        if nbytes == 0 or nbytes > 4 or off + nbytes > len(buf):
            raise AddonBuildError("Invalid DER length encoding in IM4P TrustCache")
        length = int.from_bytes(buf[off : off + nbytes], "big")
        off += nbytes
    if off + length > len(buf):
        raise AddonBuildError("DER TLV payload exceeds buffer in IM4P TrustCache")
    return tag, buf[off : off + length], off + length


def unwrap_im4p_if_needed(raw: bytes) -> bytes:
    """Accept either a raw v2 TrustCache module or a DER IM4P-wrapped IPSW TrustCache."""
    if len(raw) >= 24 and struct.unpack_from("<I", raw, 0)[0] == 2:
        return raw
    if not raw or raw[0] != 0x30:
        return raw
    seq_tag, seq_body, _ = _read_der_tlv(raw, 0)
    if seq_tag != 0x30:
        return raw
    pos = 0
    t_magic, v_magic, pos = _read_der_tlv(seq_body, pos)
    if t_magic != 0x16 or v_magic != b"IM4P":
        return raw
    t_type, _v_type, pos = _read_der_tlv(seq_body, pos)
    t_desc, _v_desc, pos = _read_der_tlv(seq_body, pos)
    t_data, v_data, _pos = _read_der_tlv(seq_body, pos)
    if t_type != 0x16 or t_desc != 0x16 or t_data != 0x04:
        raise AddonBuildError("Malformed IM4P TrustCache ASN.1 structure")
    return v_data


def _extract_stock_tc_modules(
    base_tc: Path | None,
    static_tc: Path | None,
    system_tc: Path | None,
) -> tuple[bytes, bytes]:
    if static_tc is not None and system_tc is not None:
        return unwrap_im4p_if_needed(static_tc.read_bytes()), unwrap_im4p_if_needed(system_tc.read_bytes())
    if base_tc is not None:
        orig = base_tc.read_bytes()
        orig_cnt = struct.unpack_from("<I", orig, 0)[0]
        if orig_cnt < 3:
            raise AddonBuildError(f"Expected >=3-module base TrustCache, got {orig_cnt}")
        offs = list(struct.unpack_from(f"<{orig_cnt}I", orig, 4))
        offs.append(len(orig))
        return orig[offs[1] : offs[2]], orig[offs[2] : offs[3]]
    raise AddonBuildError(
        "TrustCache base modules required: pass --static-trustcache + --system-trustcache, or --base-trustcache."
    )


def build_trustcache_v2(
    static_mod: bytes,
    system_mod: bytes,
    owner_cdhashes: list[str],
) -> tuple[bytes, dict[str, object]]:
    own_hashes = sorted({bytes.fromhex(h) for h in owner_cdhashes if h})
    if not own_hashes:
        raise AddonBuildError("Owner TrustCache module cannot be empty")
    sorted_hex = [h.hex() for h in own_hashes]
    uid = uuid.uuid5(uuid.NAMESPACE_URL, "org.tb376fc.adreno-metal:upstream:" + "".join(sorted_hex))
    own_mod = struct.pack("<I16sI", 2, uid.bytes, len(own_hashes)) + b"".join(
        h + bytes([2, 0, 0, 0]) for h in own_hashes
    )

    mods = [own_mod, static_mod, system_mod]
    for i, m in enumerate(mods):
        validate_v2_trust_module(m, i)

    cur = 4 + 4 * len(mods)
    starts = []
    for m in mods:
        starts.append(cur)
        cur += len(m)
    bundle = struct.pack("<4I", 3, *starts) + b"".join(mods)
    return bundle, {
        "bytes": len(bundle),
        "sha256": sha256_bytes(bundle),
        "module_count": 3,
        "owner_uuid": str(uid),
        "owner_cdhashes_sorted": sorted_hex,
    }


def _read_patch_series(patch_dir: Path) -> list[Path]:
    series_file = patch_dir / "series"
    if series_file.is_file():
        paths = []
        for ln in series_file.read_text(encoding="utf-8").splitlines():
            s = ln.strip()
            if not s or s.startswith("#"):
                continue
            p = patch_dir / s
            if not p.is_file():
                raise AddonBuildError(f"Missing patch listed in {series_file}: {s}")
            paths.append(p)
        return paths
    return sorted(patch_dir.glob("*.patch"))


def _collect_patch_targets(
    patch_files: list[Path],
    initial_rels: tuple[str, ...] = (),
) -> tuple[set[str], set[str], bytes]:
    """Compute (precopy_rels, patched_rels, concat_bytes) across an ordered patch series.

    Tracks files newly created by earlier patches (`--- /dev/null` -> `+++ b/<rel>`) in
    `created_rels` so a later patch modifying that newly created file is not added to
    `precopy_rels` (where copying from the unpatched upstream checkout would fail).
    """
    precopy_rels: set[str] = set(initial_rels)
    patched_rels: set[str] = set(initial_rels)
    created_rels: set[str] = set()
    hash_in = bytearray()
    for pf in patch_files:
        txt = pf.read_text(encoding="utf-8")
        hash_in.extend(txt.encode("utf-8"))
        lines = txt.splitlines()
        for idx, ln in enumerate(lines):
            if not ln.startswith("--- ") or idx + 1 >= len(lines):
                continue
            nxt = lines[idx + 1]
            if not nxt.startswith("+++ "):
                continue
            raw_old = ln[4:].split("\t", 1)[0].strip()
            raw_new = nxt[4:].split("\t", 1)[0].strip()
            if raw_old == "/dev/null":
                if raw_new.startswith("b/"):
                    rel = raw_new[2:]
                    if rel != "/dev/null":
                        patched_rels.add(rel)
                        if rel not in precopy_rels:
                            created_rels.add(rel)
            elif raw_old.startswith("a/"):
                old_rel = raw_old[2:]
                if old_rel != "/dev/null" and old_rel not in created_rels:
                    precopy_rels.add(old_rel)
                if raw_new.startswith("b/"):
                    new_rel = raw_new[2:]
                    if new_rel != "/dev/null":
                        patched_rels.add(new_rel)
    return precopy_rels, patched_rels, bytes(hash_in)


def run_host_asan_suite(work_dir: Path) -> str:
    host_cxx = resolve_tool("g++", [Path("/usr/bin")], required=False) or resolve_tool("clang++", [Path("/usr/bin")])
    assert host_cxx is not None
    test_cpp = REPO_ROOT / "drivers/gpu/metal/test_gpu_addon.cpp"
    if not test_cpp.is_file():
        raise AddonBuildError(f"Missing host GPU addon test: {test_cpp}")
    test_bin = work_dir / "test_gpu_addon_asan"
    res = subprocess.run(
        [
            str(host_cxx),
            "-std=c++17",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-fsanitize=address,undefined",
            "-pthread",
            str(test_cpp),
            "-o",
            str(test_bin),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    if res.returncode != 0 or "warning:" in res.stdout:
        raise AddonBuildError(f"Host ASan+UBSan test compile failed:\n{res.stdout}")
    env = dict(os.environ, ASAN_OPTIONS="detect_leaks=0")
    out = subprocess.check_output([str(test_bin)], env=env, text=True).strip()
    print(f"[GPU-ADDON-TEST] {out}", flush=True)
    return out


def ensure_turnip_smoke_shaders(
    work_dir: Path,
    unixnu_root: Path,
    mesa_src: Path,
    explicit_dir: Path | None,
) -> Path:
    if explicit_dir is not None:
        if not (explicit_dir / "NativeTurnipShaders.h").is_file():
            raise AddonBuildError(f"NativeTurnipShaders.h missing in --turnip-smoke-dir: {explicit_dir}")
        return explicit_dir

    # Try compiling smoke shaders cleanly from UniXNU GLSL sources if glslc or glslangValidator is present.
    shader_dir = unixnu_root / "drivers/AdrenoMetal/shaders"
    glslc = shutil.which("glslc")
    glslang = shutil.which("glslangValidator")
    if shader_dir.is_dir() and (glslc or glslang):
        out_dir = work_dir / "turnip-smoke"
        out_dir.mkdir(parents=True, exist_ok=True)
        lines = [
            "// Generated from drivers/AdrenoMetal/shaders; do not edit.",
            "#pragma once",
            "#include <stdint.h>",
        ]
        for source in sorted(shader_dir.glob("smoke_*")):
            spv = out_dir / f"{source.name}.spv"
            if glslc:
                subprocess.run(
                    [glslc, "--target-env=vulkan1.1", "-O", str(source), "-o", str(spv)],
                    check=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                )
            else:
                assert glslang is not None
                subprocess.run(
                    [glslang, "-V", "--target-env", "vulkan1.1", str(source), "-o", str(spv)],
                    check=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                )
            data = spv.read_bytes()
            words = struct.unpack(f"<{len(data) // 4}I", data)
            sym = "kSpv_" + source.name.replace(".", "_")
            lines.append(f"static const uint32_t {sym}[] = {{")
            for i in range(0, len(words), 8):
                lines.append("    " + ", ".join(f"0x{w:08x}" for w in words[i : i + 8]) + ",")
            lines.append("};")
        (out_dir / "NativeTurnipShaders.h").write_text("\n".join(lines) + "\n", encoding="utf-8")
        return out_dir

    sibling = mesa_src.parent / "turnip-smoke"
    if (sibling / "NativeTurnipShaders.h").is_file():
        return sibling

    raise AddonBuildError(
        "Could not generate or locate NativeTurnipShaders.h (install glslc/glslangValidator or pass --turnip-smoke-dir)."
    )


def parse_turnip_link_inputs(mesa_build: Path) -> tuple[list[str], list[str]]:
    ninja_lines = (mesa_build / "build.ninja").read_text(encoding="utf-8").splitlines()
    for idx, line in enumerate(ninja_lines):
        if line.startswith("build src/freedreno/vulkan/libvulkan_freedreno.dylib:"):
            _, rhs = line.split(": cpp_LINKER ", 1)
            objs = shlex.split(rhs.split(" | ", 1)[0])
            for k in range(idx + 1, min(idx + 8, len(ninja_lines))):
                if ninja_lines[k].startswith(" LINK_ARGS = "):
                    return objs, shlex.split(ninja_lines[k][len(" LINK_ARGS = ") :])
    raise AddonBuildError("libvulkan_freedreno.dylib ninja rule not found in mesa-build/build.ninja")


def _substitute_compiler_argv0(orig_cmd0: str, clang: Path, clangxx: Path) -> str:
    """Substitute recorded compiler argv[0] with the active resolved clang/clang++ binary."""
    return str(clangxx if "++" in Path(orig_cmd0).name else clang)


def build_turnip(
    work_dir: Path,
    unixnu_root: Path,
    mesa_src: Path,
    mesa_build: Path,
    sdk_ld64: Path,
    clang: Path,
    clangxx: Path,
    strip_bin: Path,
    nm_bin: Path,
    objdump_bin: Path,
    clt_bin: Path,
) -> tuple[Path, dict[str, object], str, list[Path]]:
    tdir = work_dir / "turnip"
    src_tree = tdir / "src_tree"
    src_tree.mkdir(parents=True, exist_ok=True)

    patch_files = _read_patch_series(REPO_ROOT / "patches/turnip")
    if not patch_files:
        raise AddonBuildError("No patches found under patches/turnip/")

    precopy_rels, patched_rels, patch_hash_bytes = _collect_patch_targets(patch_files)
    tu_build_id = sha256_bytes(patch_hash_bytes)[:32]

    for rel in sorted(precopy_rels):
        src_f = mesa_src / rel
        if not src_f.is_file():
            raise AddonBuildError(f"Missing Mesa source file for Turnip patch: {src_f}")
        dst = src_tree / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src_f, dst)
    for rel in sorted(patched_rels - precopy_rels):
        (src_tree / rel).parent.mkdir(parents=True, exist_ok=True)

    for pf in patch_files:
        r = subprocess.run(["patch", "-p1", "--fuzz=0", "-i", str(pf)], cwd=src_tree, capture_output=True, text=True)
        if r.returncode != 0:
            raise AddonBuildError(f"Turnip patch {pf.name} failed:\n{r.stdout}\n{r.stderr}")

    cc_db = json.loads((mesa_build / "compile_commands.json").read_text(encoding="utf-8"))
    compile_units = sorted(rel for rel in patched_rels if rel.endswith((".c", ".cc")))
    recipes: dict[str, dict] = {}
    for entry in cc_db:
        f = entry.get("file", "")
        for rel in compile_units:
            if f.endswith("/" + rel) or f == rel:
                recipes[rel] = entry
    missing_recipes = set(compile_units) - set(recipes.keys())
    if missing_recipes:
        raise AddonBuildError(f"Missing Mesa compile_commands.json recipes: {sorted(missing_recipes)}")

    inc_overlay = [
        f"-I{src_tree / 'src/freedreno/vulkan'}",
        f"-I{src_tree / 'src/freedreno/fdl'}",
        f"-I{src_tree / 'src/freedreno'}",
        f"-I{src_tree / 'src/util'}",
    ]
    remap_flags = [
        f"-ffile-prefix-map={REPO_ROOT}=/repo",
        f"-ffile-prefix-map={unixnu_root}=/unixnu",
        f"-ffile-prefix-map={mesa_src}=/mesa",
        f"-ffile-prefix-map={work_dir}=/build",
        f"-fdebug-prefix-map={REPO_ROOT}=/repo",
        f"-fdebug-prefix-map={unixnu_root}=/unixnu",
        f"-fdebug-prefix-map={mesa_src}=/mesa",
        f"-fdebug-prefix-map={work_dir}=/build",
        "-fdebug-compilation-dir=/build",
    ]

    env = dict(os.environ, PATH=f"{clt_bin}:{os.environ.get('PATH', '')}", ZERO_AR_DATE="1", LC_ALL="C", TZ="UTC")
    vk_objs_map: dict[str, Path] = {}
    prepend_objs: dict[str, Path] = {}
    for rel in compile_units:
        rec = recipes[rel]
        out_obj = tdir / (Path(rel).name + ".o")
        argv = list(rec["arguments"]) if "arguments" in rec else shlex.split(rec["command"])
        if not argv:
            raise AddonBuildError(f"Empty compile command for Turnip unit {rel}")
        new_argv: list[str] = [_substitute_compiler_argv0(argv[0], clang, clangxx)]
        skip_next = False
        orig_file = rec["file"]
        for tok in argv[1:]:
            if skip_next:
                skip_next = False
                continue
            if tok == "-o":
                new_argv.extend(["-o", str(out_obj)])
                skip_next = True
            elif tok in ("-MF", "-MQ", "-MT"):
                skip_next = True
            elif tok in ("-MD", "-MMD"):
                continue
            elif tok == orig_file:
                new_argv.append(str(src_tree / rel))
            else:
                new_argv.append(tok)
        new_argv[1:1] = inc_overlay + remap_flags
        if rel.endswith("/tu_device.cc"):
            new_argv.append(f'-DTU_BUILD_ID_OVERRIDE="{tu_build_id}"')
        res = subprocess.run(new_argv, cwd=rec["directory"], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if res.returncode != 0:
            raise AddonBuildError(f"Turnip compile {rel} failed:\n{res.stdout[-4000:]}")
        if rel.startswith("src/freedreno/vulkan/"):
            vk_objs_map["/" + Path(rel).name + ".o"] = out_obj
        else:
            prepend_objs[rel] = out_obj

    for obj_name in ("tu_cmd_buffer.cc.o", "tu_clear_blit.cc.o"):
        obj_p = tdir / obj_name
        obj_dis = subprocess.check_output([str(objdump_bin), "-d", str(obj_p)], text=True)
        obj_raw = obj_p.read_bytes()
        has_gfx = ("#0x48ab" in obj_dis) or (b"\x01\x08\xab\x48" in obj_raw)
        has_cs = ("#0x48a9" in obj_dis) or (b"\x01\xc0\xa9\x48" in obj_raw)
        if not (has_gfx and has_cs):
            raise AddonBuildError(f"Missing A8xx bindless invalidate pkt4 in {obj_name}")

    objs, link_args = parse_turnip_link_inputs(mesa_build)
    swapped_hits = {k: 0 for k in vk_objs_map}
    prepend_archive_checks: list[tuple[str, str]] = [
        ("src/util/os_misc.c", "libmesa_util.a(os_misc.c.o)"),
        ("src/util/disk_cache.c", "libmesa_util.a(disk_cache.c.o)"),
        ("src/freedreno/fdl/fd6_view.cc", "libfreedreno_layout.a(fd6_view.cc.o)"),
        ("src/freedreno/fdl/fd6_layout.c", "libfreedreno_layout.a(fd6_layout.c.o)"),
    ]
    known_prepend = {rel for rel, _ in prepend_archive_checks}
    unknown_prepend = sorted(set(prepend_objs.keys()) - known_prepend)
    if unknown_prepend:
        raise AddonBuildError(f"Unregistered non-vulkan Turnip prepend object(s): {unknown_prepend}")
    active_prepend_checks = [(rel, arc) for rel, arc in prepend_archive_checks if rel in prepend_objs]
    swapped_objs: list[str] = [str(prepend_objs[rel]) for rel, _ in active_prepend_checks]
    for o in objs:
        hit = None
        for suf, dst in vk_objs_map.items():
            if o.endswith(suf):
                hit = str(dst)
                swapped_hits[suf] += 1
                break
        swapped_objs.append(hit if hit else o)
    if not all(v == 1 for v in swapped_hits.values()):
        raise AddonBuildError(f"Unexpected Turnip link object swap counts: {swapped_hits}")

    raw_dylib = tdir / "libvulkan_freedreno.raw.dylib"
    map_path = tdir / "libvulkan_freedreno.map"
    link_cmd = [
        str(clangxx),
        "-target",
        TARGET_TRIPLE,
        "-isysroot",
        str(sdk_ld64),
        "-o",
        str(raw_dylib),
        f"-Wl,-map,{map_path}",
        *swapped_objs,
        *link_args,
    ]
    link_res = subprocess.run(link_cmd, cwd=mesa_build, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if link_res.returncode != 0:
        raise AddonBuildError(f"Turnip link failed:\n{link_res.stdout[-4000:]}")

    map_text = map_path.read_text(encoding="utf-8", errors="replace")
    for rel, archive_name in active_prepend_checks:
        if str(prepend_objs[rel]) not in map_text or archive_name in map_text:
            raise AddonBuildError(f"Turnip link resolution check failed for {rel} / {archive_name}")

    signed_dylib = tdir / "libvulkan_freedreno.dylib"
    shutil.copyfile(raw_dylib, signed_dylib)
    subprocess.run([str(strip_bin), "-x", str(signed_dylib)], env=env, check=True)
    subprocess.run(
        [sys.executable, "-B", str(unixnu_root / "scripts/macho-self-bind-weak-imports.py"), str(signed_dylib)],
        check=True,
    )
    signed_dylib.chmod(0o755)
    turnip_cd = codesign4k.sign_macho_4k(signed_dylib, "org.blu-sharky.turnip")
    v_turnip = codesign4k.verify_macho_4k_signature(signed_dylib)
    if v_turnip["cdhash"] != turnip_cd:
        raise AddonBuildError("Turnip CDHash verification mismatch")

    nm_out = subprocess.check_output([str(nm_bin), "-gU", str(signed_dylib)], text=True)
    for sym in (
        "_vkGetInstanceProcAddr",
        "_vk_icdGetInstanceProcAddr",
        "_tu_darwin_bo_cache_trim",
        "_tu_darwin_bo_cache_stats",
        "_tu_darwin_clean_import_range",
        "_tu_darwin_perf_trace_enabled",
        "_tu_darwin_perf_emit_batch",
        "_tu_darwin_last_init_error",
        "_tu_darwin_heap_info",
        "_tu_ubwc_stats",
        "_tu_ubwc_lin_stats",
        "_tu_gmem_scissor_stats",
        "_tu_render_mode_stats",
        "_tu_render_pass_cost_stats",
        "_tu_darwin_set_renderpass_store_dontcare",
        "_tu_darwin_shader_tuning_mask",
        "_tu_disk_cache_stats",
    ):
        if sym not in nm_out:
            raise AddonBuildError(f"Missing required exported symbol {sym} in Turnip dylib")

    nm_dev_u = subprocess.check_output([str(nm_bin), "-j", "-u", str(tdir / "tu_device.cc.o")], text=True)
    if "build_id_find_nhdr_for_addr" in nm_dev_u:
        raise AddonBuildError("tu_device.cc.o fell back to runtime build_id lookup")

    print(
        f"[GPU-ADDON-TURNIP] PASS: {signed_dylib.name} ({v_turnip['size_bytes']} B, "
        f"cdhash={turnip_cd}, 4K_pages={v_turnip['n_code_pages_4k']})",
        flush=True,
    )
    return signed_dylib, v_turnip, tu_build_id, patch_files


BRIDGE_FORBIDDEN_RAW_PAC_UNDEFS: frozenset[str] = frozenset(
    {
        "_pthread_create",
        "__tlv_atexit",
        "_atexit",
        "___cxa_atexit",
        "__dyld_register_func_for_add_image",
        "__Unwind_Backtrace",
        "_dlsym",
    }
)


BRIDGE_PATCH_MARKERS: dict[str, tuple[tuple[str, ...], tuple[bytes, ...]]] = {
    "0007": (
        ("_nmb_buffer_imported_alias",),
        (),
    ),
    "0009": (
        ("copy_readable",),
        (b"host copy destination range overflows",),
    ),
    "0010": (
        (),
        (b"rotate_texels_words", b"rotate_texels_bytes", b"rotated pass texture"),
    ),
    "0011": (
        ("flush_for_commit", "refresh_for_cpu_read"),
        (),
    ),
    "0013": (
        (),
        (
            b"undeclared render target load blit",
            b"undeclared render target store blit",
            b"undeclared render target scratch",
        ),
    ),
    "0016": (
        (),
        (b"ycbcr backing texture (no-rt fallback)",),
    ),
    "0018": (
        ("EncoderDepCache", "FastU64Hasher"),
        (),
    ),
}


def audit_bridge_archive(
    bridge_archive: Path,
    nm_bin: Path,
    patch_names: list[str] | None = None,
) -> dict[str, object]:
    """Verify libNativeMetalBridge_pac.a is PAC-safe and contains all required Rust bridge patches."""
    if not bridge_archive.is_file():
        raise AddonBuildError(f"Missing bridge archive: {bridge_archive}")

    if patch_names is None:
        patch_names = [p.name for p in _read_patch_series(REPO_ROOT / "patches/adreno-metal")]

    nm_all = subprocess.check_output([str(nm_bin), str(bridge_archive)], text=True)
    nm_lines = nm_all.splitlines()
    outlined = sum(1 for ln in nm_lines if "OUTLINED_FUNCTION" in ln)
    if outlined != 0:
        raise AddonBuildError(
            f"Bridge archive {bridge_archive} contains {outlined} OUTLINED_FUNCTION symbol(s); "
            "rebuild with -C llvm-args=-enable-machine-outliner=never"
        )

    defined_text = "\n".join(
        ln for ln in nm_lines
        if ln.strip() and not ln.strip().endswith(":") and " U " not in ln and " u " not in ln
    )

    nm_u_raw = subprocess.check_output([str(nm_bin), "-j", "-u", str(bridge_archive)], text=True)
    undef_syms = {ln.strip() for ln in nm_u_raw.splitlines() if ln.strip() and not ln.strip().endswith(":")}
    raw_pac = sorted(undef_syms & BRIDGE_FORBIDDEN_RAW_PAC_UNDEFS)
    if raw_pac:
        raise AddonBuildError(
            f"Bridge archive {bridge_archive} has unrenamed raw PAC callback undef(s): {raw_pac}; "
            "apply the 7 _nmb_pac_* llvm-objcopy renames"
        )

    raw_bytes = bridge_archive.read_bytes()
    has_patch = lambda pfx: any(name.startswith(pfx) for name in patch_names)

    missing_syms: list[str] = []
    missing_markers: list[str] = []
    verified_patches: list[str] = []
    for patch_id, (req_syms, req_bytes) in BRIDGE_PATCH_MARKERS.items():
        if not has_patch(f"{patch_id}-"):
            continue
        verified_patches.append(patch_id)
        for sym in req_syms:
            if sym not in defined_text:
                missing_syms.append(f"{sym} ({patch_id})")
        for needle in req_bytes:
            if needle not in raw_bytes:
                missing_markers.append(f"{needle.decode('ascii')} ({patch_id})")

    if missing_syms or missing_markers:
        details = ", ".join(missing_syms + missing_markers)
        patch_list = ",".join(verified_patches)
        raise AddonBuildError(
            f"Stale or incomplete --bridge-archive {bridge_archive}: missing required Rust bridge markers: {details}. "
            f"Rebuild libNativeMetalBridge_pac.a with patches/adreno-metal/{{{patch_list}}} + patched shaders/scanout_convert.ll."
        )

    pac_undefs = sorted(s for s in undef_syms if "nmb_pac" in s)
    return {
        "outlined_functions": 0,
        "raw_pac_undefs": 0,
        "pac_undefs": pac_undefs,
        "verified_patches": verified_patches,
    }


def build_metal_plugin(
    work_dir: Path,
    unixnu_root: Path,
    mesa_src: Path,
    turnip_smoke_dir: Path,
    sdk_ld64: Path,
    darwin_rt: Path,
    bridge_archive: Path,
    clang: Path,
    clangxx: Path,
    ld64: Path,
    strip_bin: Path,
    nm_bin: Path,
    objdump_bin: Path,
    clt_bin: Path,
) -> tuple[Path, dict[str, object], str, str, list[str], list[Path]]:
    mdir = work_dir / "metal"
    mdir.mkdir(parents=True, exist_ok=True)

    uni_am = unixnu_root / "drivers/AdrenoMetal"
    plugin_mm = mdir / "NativeAdrenoMetalPlugin.mm"
    frontend_mm = mdir / "NativeBridgeMetalFrontend.mm"

    patch_files = _read_patch_series(REPO_ROOT / "patches/adreno-metal")
    if not patch_files:
        raise AddonBuildError("No patches found under patches/adreno-metal/")

    audit_bridge_archive(bridge_archive, nm_bin, [p.name for p in patch_files])

    precopy_rels, patched_rels, _ = _collect_patch_targets(
        patch_files,
        initial_rels=("NativeAdrenoMetalPlugin.mm", "NativeBridgeMetalFrontend.mm"),
    )

    for rel in sorted(precopy_rels):
        src_f = uni_am / rel
        if not src_f.is_file():
            raise AddonBuildError(f"Missing AdrenoMetal source file for patch: {src_f}")
        dst = mdir / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src_f, dst)
    for rel in sorted(patched_rels - precopy_rels):
        (mdir / rel).parent.mkdir(parents=True, exist_ok=True)

    for pf in patch_files:
        r = subprocess.run(["patch", "-p1", "--fuzz=0", "-i", str(pf)], cwd=mdir, capture_output=True, text=True)
        if r.returncode != 0:
            raise AddonBuildError(f"AdrenoMetal patch {pf.name} failed:\n{r.stdout}\n{r.stderr}")

    metal_src_dir = REPO_ROOT / "drivers/gpu/metal"
    shim_mm = metal_src_dir / "Tb376fcIos27MetalShim.mm"
    clock_h = metal_src_dir / "Tb376fcLockScreenClockFix.h"
    ext_wp_h = metal_src_dir / "Tb376fcExternalWallpaperFix.h"
    sync_policy_h = metal_src_dir / "Tb376fcMetalSyncPolicy.h"
    perf_trace_h = metal_src_dir / "Tb376fcMetalPerfTrace.h"
    backdrop_opt_h = metal_src_dir / "Tb376fcBackdropOpt.h"
    hot_path_h = metal_src_dir / "Tb376fcMetalHotPath.h"
    pac_c = uni_am / "bridge/RustPacBoundary.c"
    pm4_c = unixnu_root / "kits/AdrenoPM4/AdrenoPM4.c"
    for p in (shim_mm, clock_h, ext_wp_h, sync_policy_h, perf_trace_h, backdrop_opt_h, hot_path_h, pac_c, pm4_c, bridge_archive):
        if not p.is_file():
            raise AddonBuildError(f"Missing Metal build input: {p}")

    metal_hash_in = bytearray()
    for rel in sorted(patched_rels):
        metal_hash_in.extend((mdir / rel).read_bytes())
    metal_hash_in.extend(shim_mm.read_bytes())
    metal_hash_in.extend(clock_h.read_bytes())
    metal_hash_in.extend(ext_wp_h.read_bytes())
    metal_hash_in.extend(sync_policy_h.read_bytes())
    metal_hash_in.extend(perf_trace_h.read_bytes())
    metal_hash_in.extend(backdrop_opt_h.read_bytes())
    metal_hash_in.extend(hot_path_h.read_bytes())
    metal_build_id = sha256_bytes(bytes(metal_hash_in))

    remap_flags = [
        f"-ffile-prefix-map={REPO_ROOT}=/repo",
        f"-ffile-prefix-map={unixnu_root}=/unixnu",
        f"-ffile-prefix-map={mesa_src}=/mesa",
        f"-ffile-prefix-map={work_dir}=/build",
        f"-fdebug-prefix-map={REPO_ROOT}=/repo",
        f"-fdebug-prefix-map={unixnu_root}=/unixnu",
        f"-fdebug-prefix-map={mesa_src}=/mesa",
        f"-fdebug-prefix-map={work_dir}=/build",
        "-fdebug-compilation-dir=/build",
    ]
    common_flags = [
        "-target",
        TARGET_TRIPLE,
        "-isysroot",
        str(sdk_ld64),
        "-O2",
        "-g",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wno-unused-but-set-global",
        "-Wno-unused-command-line-argument",
        "-fstack-protector-strong",
        *remap_flags,
        f'-DNATIVE_METAL_BUILD_ID="{metal_build_id}"',
    ]
    inc_flags = [
        "-I",
        str(metal_src_dir),
        "-I",
        str(mdir),
        "-I",
        str(uni_am),
        "-I",
        str(unixnu_root / "drivers/Adreno740"),
        "-I",
        str(unixnu_root / "kits/AdrenoPM4"),
        "-I",
        str(mesa_src / "include"),
        "-I",
        str(turnip_smoke_dir),
    ]
    env = dict(os.environ, PATH=f"{clt_bin}:{os.environ.get('PATH', '')}", ZERO_AR_DATE="1", LC_ALL="C", TZ="UTC")

    pac_boundary_o = mdir / "RustPacBoundary.o"
    pm4_o = mdir / "AdrenoPM4.o"
    shim_o = mdir / "Tb376fcIos27MetalShim.o"
    plugin_o = mdir / "NativeAdrenoMetalPlugin.o"
    frontend_o = mdir / "NativeBridgeMetalFrontend.o"
    map_path = mdir / "NativeAdrenoMetal.map"
    exe_path = mdir / "NativeAdrenoMetal"

    def run_cc(cmd: list[str], label: str) -> None:
        res = subprocess.run(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if res.returncode != 0:
            raise AddonBuildError(f"Metal {label} failed ({res.returncode}):\n{res.stdout[-4000:]}")
        if "warning:" in res.stdout:
            raise AddonBuildError(f"Compiler warnings in {label}:\n{res.stdout}")

    run_cc(
        [str(clang), *common_flags, "-std=c11", "-I", str(mesa_src / "include"), "-c", str(pac_c), "-o", str(pac_boundary_o)],
        "compile RustPacBoundary.c",
    )
    run_cc(
        [str(clang), *common_flags, "-std=c11", "-c", str(pm4_c), "-o", str(pm4_o)],
        "compile AdrenoPM4.c",
    )
    run_cc(
        [
            str(clangxx),
            *common_flags,
            "-std=c++17",
            "-fobjc-arc",
            "-Wno-deprecated-declarations",
            "-x",
            "objective-c++",
            "-c",
            str(shim_mm),
            "-o",
            str(shim_o),
        ],
        "compile Tb376fcIos27MetalShim.mm",
    )
    run_cc(
        [
            str(clangxx),
            *common_flags,
            "-std=c++17",
            "-fobjc-arc",
            "-Wno-deprecated-declarations",
            *inc_flags,
            "-x",
            "objective-c++",
            "-c",
            str(plugin_mm),
            "-o",
            str(plugin_o),
        ],
        "compile NativeAdrenoMetalPlugin.mm",
    )
    run_cc(
        [
            str(clangxx),
            *common_flags,
            "-std=c++17",
            "-fobjc-arc",
            "-Wno-deprecated-declarations",
            "-Dnative_bridge_metal_open=native_bridge_metal_open_raw",
            *inc_flags,
            "-x",
            "objective-c++",
            "-c",
            str(frontend_mm),
            "-o",
            str(frontend_o),
        ],
        "compile NativeBridgeMetalFrontend.mm",
    )

    run_cc(
        [
            str(clangxx),
            "-target",
            TARGET_TRIPLE,
            "-isysroot",
            str(sdk_ld64),
            "-bundle",
            str(plugin_o),
            str(frontend_o),
            str(shim_o),
            str(pm4_o),
            str(pac_boundary_o),
            str(bridge_archive),
            f"--ld-path={ld64}",
            "-Wl,-sdk_version,26.2",
            "-Wl,-fixup_chains",
            "-Wl,-headerpad_max_install_names",
            f"-L{darwin_rt}",
            "-lclang_rt.ios",
            f"-Wl,-map,{map_path}",
            "-Wl,-dead_strip",
            "-lobjc",
            "-framework",
            "Foundation",
            "-framework",
            "Metal",
            "-framework",
            "IOSurface",
            "-o",
            str(exe_path),
        ],
        "link NativeAdrenoMetal",
    )

    pac_out = subprocess.check_output(
        [sys.executable, "-B", str(unixnu_root / "scripts/rust-pac-rewrite.py"), str(exe_path), str(map_path), bridge_archive.name],
        text=True,
    ).strip()

    run_cc([str(strip_bin), "-x", str(exe_path)], "strip -x NativeAdrenoMetal")
    exe_path.chmod(0o755)
    plugin_cd = codesign4k.sign_macho_4k(exe_path, "org.blu-sharky.NativeAdrenoMetal")
    v_plugin = codesign4k.verify_macho_4k_signature(exe_path)
    if v_plugin["cdhash"] != plugin_cd:
        raise AddonBuildError("NativeAdrenoMetal CDHash verification mismatch")

    nm_plugin = subprocess.check_output([str(nm_bin), "-gU", str(exe_path)], text=True)
    for req_sym in (
        "_OBJC_CLASS_$_NativeAdrenoMetalDevice",
        "_nmb_selftest",
        "_nmb_buffer_imported_alias",
        "_native_bridge_metal_open",
        "_native_bridge_metal_system_cache",
    ):
        if req_sym not in nm_plugin:
            raise AddonBuildError(f"Missing required symbol {req_sym} in NativeAdrenoMetal")

    if b"backingBuffer\x00" not in exe_path.read_bytes():
        raise AddonBuildError("Missing NBTexture -backingBuffer selector in NativeAdrenoMetal")

    dylibs_out = subprocess.check_output([str(objdump_bin), "--macho", "--dylibs-used", str(exe_path)], text=True)
    linked_dylibs = [ln.strip().split()[0] for ln in dylibs_out.splitlines()[1:] if ln.strip()]
    if any("QuartzCore" in d for d in linked_dylibs):
        raise AddonBuildError(f"QuartzCore must not be linked into NativeAdrenoMetal: {linked_dylibs}")

    exe_dis = subprocess.check_output([str(objdump_bin), "-d", str(exe_path)], text=True)
    raw_blr = sum(1 for ln in exe_dis.splitlines() if "\tblr\t" in ln or "\tblr " in ln)
    if raw_blr != 0:
        raise AddonBuildError(f"Found {raw_blr} raw unauthenticated blr instructions in NativeAdrenoMetal")

    print(
        f"[GPU-ADDON-METAL]  PASS: NativeAdrenoMetal ({v_plugin['size_bytes']} B, "
        f"cdhash={plugin_cd}, 4K_pages={v_plugin['n_code_pages_4k']}, raw_blr=0, quartzcore_linked=False)",
        flush=True,
    )
    return exe_path, v_plugin, pac_out, metal_build_id, linked_dylibs, patch_files


def _build_once(
    out_dir: Path,
    unixnu_root: Path,
    mesa_src: Path,
    mesa_build: Path,
    sdk_ld64: Path,
    darwin_rt: Path,
    bridge_archive: Path,
    static_mod: bytes,
    system_mod: bytes,
    daemon_cdhash: str | None,
    turnip_smoke_override: Path | None,
    tools: dict[str, Path],
    run_host_tests: bool,
) -> dict[str, object]:
    out_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="tb376fc-gpu-addon-") as td:
        work_dir = Path(td)
        asan_out = run_host_asan_suite(work_dir) if run_host_tests else "skipped-on-verify-pass"
        turnip_smoke_dir = ensure_turnip_smoke_shaders(work_dir, unixnu_root, mesa_src, turnip_smoke_override)

        plugin_exe, v_plugin, pac_out, metal_build_id, linked_dylibs, metal_patches = build_metal_plugin(
            work_dir=work_dir,
            unixnu_root=unixnu_root,
            mesa_src=mesa_src,
            turnip_smoke_dir=turnip_smoke_dir,
            sdk_ld64=sdk_ld64,
            darwin_rt=darwin_rt,
            bridge_archive=bridge_archive,
            clang=tools["clang"],
            clangxx=tools["clangxx"],
            ld64=tools["ld64"],
            strip_bin=tools["strip"],
            nm_bin=tools["nm"],
            objdump_bin=tools["objdump"],
            clt_bin=tools["clt_bin"],
        )
        turnip_dylib, v_turnip, tu_build_id, turnip_patches = build_turnip(
            work_dir=work_dir,
            unixnu_root=unixnu_root,
            mesa_src=mesa_src,
            mesa_build=mesa_build,
            sdk_ld64=sdk_ld64,
            clang=tools["clang"],
            clangxx=tools["clangxx"],
            strip_bin=tools["strip"],
            nm_bin=tools["nm"],
            objdump_bin=tools["objdump"],
            clt_bin=tools["clt_bin"],
        )

        bridge_sha256 = sha256_file(bridge_archive)
        m2v_patches = _read_patch_series(REPO_ROOT / "patches/metal2vulkan")
        gpu_build_meta = {
            "target": TARGET_TRIPLE,
            "metal_source_sha256": metal_build_id,
            "bridge_archive_sha256": bridge_sha256,
            "tu_build_id": tu_build_id,
            "plugin_cdhash": v_plugin["cdhash"],
            "turnip_cdhash": v_turnip["cdhash"],
            "daemon_cdhash": daemon_cdhash or "",
            "adreno_metal_patches": [p.name for p in metal_patches],
            "metal2vulkan_patches": [p.name for p in m2v_patches],
            "turnip_patches": [p.name for p in turnip_patches],
        }

        entries: list[tuple[str, int, bytes]] = [
            ("addons/NativeAdrenoMetal.bundle/Info.plist", 0o644, INFO_PLIST_XML.encode("utf-8")),
            ("addons/NativeAdrenoMetal.bundle/NativeAdrenoMetal", 0o755, plugin_exe.read_bytes()),
            (
                "addons/NativeAdrenoMetal.bundle/gpu-build.json",
                0o644,
                (json.dumps(gpu_build_meta, indent=2) + "\n").encode("utf-8"),
            ),
            ("addons/NativeAdrenoMetal.bundle/libvulkan_freedreno.dylib", 0o755, turnip_dylib.read_bytes()),
            ("addons/NativeAdrenoMetal.publish", 0o644, b"1\n"),
            (
                "addons/NativeAdrenoMetal.primelist",
                0o644,
                b"/Applications/ColorPickerUIService.app/default.metallib\n",
            ),
        ]
        addon_blob, addon_meta = pack_ngpuadd2(entries)

        owner_cds = [str(v_plugin["cdhash"]), str(v_turnip["cdhash"])]
        if daemon_cdhash:
            owner_cds.append(daemon_cdhash)
        tc_blob, tc_meta = build_trustcache_v2(static_mod, system_mod, owner_cds)

        addon_dst = out_dir / "gpuaddon.bin"
        addon_dst.write_bytes(addon_blob)
        tc_dst = out_dir / "trustcache.bin"
        tc_dst.write_bytes(tc_blob)

        return {
            "status": "PASS",
            "target": TARGET_TRIPLE,
            "bridge_archive_sha256": bridge_sha256,
            "tu_build_id": tu_build_id,
            "metal_source_sha256": metal_build_id,
            "host_asan_ubsan": asan_out,
            "pac_rewrite": pac_out,
            "raw_blr": 0,
            "quartzcore_linked": False,
            "plugin_linked_dylibs": linked_dylibs,
            "plugin": v_plugin,
            "turnip": v_turnip,
            "daemon_cdhash": daemon_cdhash or "",
            "gpuaddon": {"name": addon_dst.name, **addon_meta},
            "trustcache": {"name": tc_dst.name, **tc_meta},
            "patches": {
                "adreno_metal": [
                    {"name": p.name, "bytes": p.stat().st_size, "sha256": sha256_file(p)} for p in metal_patches
                ],
                "metal2vulkan": [
                    {"name": p.name, "bytes": p.stat().st_size, "sha256": sha256_file(p)} for p in m2v_patches
                ],
                "turnip": [
                    {"name": p.name, "bytes": p.stat().st_size, "sha256": sha256_file(p)} for p in turnip_patches
                ],
            },
        }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Build standalone TB376FC AdrenoMetal + Turnip GPU userspace addon.")
    ap.add_argument("--unixnu-root", default=os.environ.get("UNIXNU_ROOT", ""), help="Path to UniXNU checkout.")
    ap.add_argument("--mesa-src", required=True, type=Path, help="Path to Mesa A8xx source checkout.")
    ap.add_argument("--mesa-build", required=True, type=Path, help="Path to preconfigured Mesa arm64e build dir.")
    ap.add_argument("--bridge-archive", required=True, type=Path, help="Path to libNativeMetalBridge_pac.a.")
    ap.add_argument("--sdk-root", default="", help="Path to iOS SDK dir (or IPHONEOS_SDK_ROOT).")
    ap.add_argument("--turnip-smoke-dir", type=Path, help="Optional dir containing NativeTurnipShaders.h.")
    ap.add_argument("--base-trustcache", type=Path, help="3-module TrustCache containing static+system modules.")
    ap.add_argument("--static-trustcache", type=Path, help="Standalone stock Apple static TrustCache module.")
    ap.add_argument("--system-trustcache", type=Path, help="Standalone stock Apple system TrustCache module.")
    ap.add_argument("--daemon", type=Path, help="Optional 4K-signed adrenoprobed binary to include in TrustCache.")
    ap.add_argument("--daemon-cdhash", default="", help="Optional 40-hex-char adrenoprobed CDHash.")
    ap.add_argument("--llvm-bin", default="", help="Override clang/clang++ bin directory.")
    ap.add_argument("--clt-bin", default="", help="Override Mach-O cctools bin directory.")
    ap.add_argument("--out-dir", required=True, type=Path, help="Output directory (must not be a tracked repo dir).")
    ap.add_argument("--verify-determinism", action="store_true", help="Verify 2x bit-exact SHA-256 across isolated builds.")
    args = ap.parse_args(argv)

    if not args.unixnu_root:
        raise AddonBuildError("Pass --unixnu-root <path> or set UNIXNU_ROOT.")
    unixnu_root = Path(args.unixnu_root).resolve()
    mesa_src = args.mesa_src.resolve()
    mesa_build = args.mesa_build.resolve()
    bridge_archive = args.bridge_archive.resolve()
    out_dir = args.out_dir.resolve()

    try:
        rel_out = out_dir.relative_to(REPO_ROOT)
        if not rel_out.parts or rel_out.parts[0] not in ("build", "out"):
            raise AddonBuildError(f"Refusing to write build outputs into tracked repo path: {out_dir}")
    except ValueError:
        pass

    llvm_bin = Path(args.llvm_bin.strip() or os.environ.get("UNIXNU_LLVM_BIN", "").strip() or str(DEFAULT_LLVM_BIN))
    clt_bin = Path(args.clt_bin.strip() or os.environ.get("UNIXNU_CLT_BIN", "").strip() or str(DEFAULT_CLT_BIN))
    tools = {
        "clang": resolve_tool("clang", [llvm_bin]),
        "clangxx": resolve_tool("clang++", [llvm_bin]),
        "ld64": resolve_tool("ld", [clt_bin]),
        "strip": resolve_tool("strip", [clt_bin]),
        "nm": resolve_tool("nm", [clt_bin, llvm_bin]),
        "objdump": resolve_tool("llvm-objdump", [llvm_bin, Path("/usr/bin")]),
        "clt_bin": clt_bin,
    }
    assert all(v is not None for v in tools.values())
    tools_nonnull = {k: v for k, v in tools.items() if v is not None}

    sdk_ld64, darwin_rt = discover_sdk(args.sdk_root or None, unixnu_root)
    static_mod, system_mod = _extract_stock_tc_modules(args.base_trustcache, args.static_trustcache, args.system_trustcache)

    daemon_cdhash = args.daemon_cdhash.strip().lower() or None
    if args.daemon is not None:
        v_d = codesign4k.verify_macho_4k_signature(args.daemon.resolve())
        daemon_cdhash = str(v_d["cdhash"])

    manifest = _build_once(
        out_dir=out_dir,
        unixnu_root=unixnu_root,
        mesa_src=mesa_src,
        mesa_build=mesa_build,
        sdk_ld64=sdk_ld64,
        darwin_rt=darwin_rt,
        bridge_archive=bridge_archive,
        static_mod=static_mod,
        system_mod=system_mod,
        daemon_cdhash=daemon_cdhash,
        turnip_smoke_override=args.turnip_smoke_dir.resolve() if args.turnip_smoke_dir else None,
        tools=tools_nonnull,
        run_host_tests=True,
    )

    det_ok = False
    if args.verify_determinism:
        print("[GPU-ADDON-DET] Running isolated 2nd pass for 2x bit-exact SHA-256 verification...", flush=True)
        with tempfile.TemporaryDirectory(prefix="tb376fc-gpu-det-") as det_td:
            det_out = Path(det_td)
            manifest_2 = _build_once(
                out_dir=det_out,
                unixnu_root=unixnu_root,
                mesa_src=mesa_src,
                mesa_build=mesa_build,
                sdk_ld64=sdk_ld64,
                darwin_rt=darwin_rt,
                bridge_archive=bridge_archive,
                static_mod=static_mod,
                system_mod=system_mod,
                daemon_cdhash=daemon_cdhash,
                turnip_smoke_override=args.turnip_smoke_dir.resolve() if args.turnip_smoke_dir else None,
                tools=tools_nonnull,
                run_host_tests=False,
            )
            for key in ("gpuaddon", "trustcache"):
                h1 = manifest[key]["sha256"]  # type: ignore[index]
                h2 = manifest_2[key]["sha256"]  # type: ignore[index]
                if h1 != h2:
                    raise AddonBuildError(f"2x determinism mismatch on {key}: pass1={h1} pass2={h2}")
            det_ok = True
            print("[GPU-ADDON-DET] PASS: gpuaddon.bin & trustcache.bin 2x bit-exact SHA-256 identical!", flush=True)

    manifest["determinism_verified_2x"] = det_ok
    manifest_path = out_dir / "gpu-addon-manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(
        f"[GPU-ADDON-DONE] gpuaddon.bin ({manifest['gpuaddon']['bytes']} B, sha256={manifest['gpuaddon']['sha256'][:16]}...), "  # type: ignore[index]
        f"trustcache.bin ({manifest['trustcache']['bytes']} B, sha256={manifest['trustcache']['sha256'][:16]}...)",  # type: ignore[index]
        flush=True,
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except AddonBuildError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
