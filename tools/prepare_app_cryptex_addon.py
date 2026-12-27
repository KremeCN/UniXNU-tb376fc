#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Prepare app-cryptex-addon.ngpuadd2 and app-cryptex-cdhashes.json from an iPadOS 27.0.1 (24A446) restore archive.

Extracts the stock Cryptex1,AppOS payload (17 Mach-O binaries / 34 TrustCache v2
CDHash slices) and converts the stock iPadOS 7570 wallpaper collection from HEIC
to deterministic JPEG/PNG + rewritten .caml manifests (eliminating AppleJPEG/ANE
HEIC decode dependencies) into an NGPUADD2 bundle suitable for tools/pack.py.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from typing import Sequence
import zipfile
import zlib

sys.dont_write_bytecode = True

DEFAULT_APP_CRYPTEX_DMG = "043-69297-793.dmg"
DEFAULT_APP_CRYPTEX_TC = "Firmware/043-69297-793.dmg.trustcache"
WALLPAPER_SUBPATH = "Library/Wallpaper/Collections/iPadOS_17~ipad.wallpaperCollection/Wallpapers"

WP7570_BG_IMAGES: dict[str, tuple[str, str]] = {
    "Background%20Light": ("Background Light.HEIC", "Background-Light.jpg"),
    "Background%20Dark": ("Background Dark.HEIC", "Background-Dark.jpg"),
}

WP7570_FL_NAMES: tuple[str, ...] = (
    "Aqua Dark",
    "Aqua Light",
    "Green Dark",
    "Green Light",
    "Orange Dark",
    "Orange Light",
    "Red Dark",
    "Red Light",
    "Red Landscape Patch",
    "Red Yellow Edge Patch Dark",
    "Red Yellow Edge Patch Light",
    "Yellow Dark",
    "Yellow Light",
)

REQUIRED_ADDON_ENTRIES: tuple[str, ...] = (
    "preboot/Cryptexes/App/usr/libexec/AuthenticationServicesAgent",
    "preboot/Cryptexes/App/usr/libexec/webbookmarksd",
    "preboot/Cryptexes/App/usr/libexec/webinspectord",
    "preboot/Cryptexes/App/usr/libexec/com.apple.Safari.History",
    "preboot/Cryptexes/App/System/Library/PreferenceBundles/MobileSafariSettings.bundle/MobileSafariSettings",
    "wallpaper/Background-Light.jpg",
    "wallpaper/Background-Dark.jpg",
    "wallpaper/main.caml",
    "wallpaper-floating/Aqua-Light.png",
    "wallpaper-floating/main.caml",
    "wallpaper-834/main.caml",
    "wallpaper-floating-834/main.caml",
)


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def extract_macho_sha256_cdhashes(blob: bytes) -> list[str]:
    """Extract 20-byte SHA-256 CDHashes from a thin or fat 64-bit Mach-O binary."""
    if len(blob) < 32:
        return []
    magic_be = struct.unpack_from(">I", blob, 0)[0]
    slices: list[bytes] = []
    if magic_be == 0xCAFEBABE:
        nfat = struct.unpack_from(">I", blob, 4)[0]
        for i in range(nfat):
            if 8 + (i + 1) * 20 > len(blob):
                break
            _, _, off, sz, _ = struct.unpack_from(">5I", blob, 8 + i * 20)
            if off + sz <= len(blob):
                slices.append(blob[off : off + sz])
    elif struct.unpack_from("<I", blob, 0)[0] == 0xFEEDFACF:
        slices.append(blob)
    else:
        return []

    out: list[str] = []
    for sl in slices:
        if len(sl) < 32 or struct.unpack_from("<I", sl, 0)[0] != 0xFEEDFACF:
            continue
        ncmds = struct.unpack_from("<I", sl, 16)[0]
        off = 32
        sig_off = sig_sz = 0
        for _ in range(ncmds):
            if off + 8 > len(sl):
                break
            cmd, cmdsize = struct.unpack_from("<2I", sl, off)
            if cmd == 0x1D and cmdsize >= 16:  # LC_CODE_SIGNATURE
                sig_off, sig_sz = struct.unpack_from("<2I", sl, off + 8)
                break
            if cmdsize < 8:
                break
            off += cmdsize
        if not sig_off or sig_off + sig_sz > len(sl):
            continue
        sb = sl[sig_off : sig_off + sig_sz]
        if len(sb) < 12 or struct.unpack_from(">I", sb, 0)[0] != 0xFADE0CC0:
            continue
        bcount = struct.unpack_from(">I", sb, 8)[0]
        for bi in range(bcount):
            if 12 + (bi + 1) * 8 > len(sb):
                break
            btype, boff = struct.unpack_from(">2I", sb, 12 + bi * 8)
            if btype not in (0, 0x1000, 0x1001, 0x1002, 0x1003, 0x1004):
                continue
            if boff + 40 > len(sb):
                continue
            cmagic, clen = struct.unpack_from(">2I", sb, boff)
            if cmagic != 0xFADE0C02 or boff + clen > len(sb):
                continue
            if sb[boff + 37] == 2:  # CS_HASHTYPE_SHA256
                out.append(hashlib.sha256(sb[boff : boff + clen]).digest()[:20].hex())
    return out


def parse_im4p_v2_trustcache(im4p: bytes) -> tuple[bytes, str, list[str], list[dict[str, object]]]:
    """Unwrap an IM4P-wrapped or raw TrustCache v2 module and validate sorted SHA-256 entries."""
    tc_off = 0 if im4p[:4] == b"\x02\x00\x00\x00" else im4p.find(b"\x02\x00\x00\x00")
    if tc_off < 0 or len(im4p) - tc_off < 24:
        raise ValueError(f"Invalid TrustCache v2 payload ({len(im4p)} B)")
    tc_mod = im4p[tc_off:]
    ver = struct.unpack_from("<I", tc_mod, 0)[0]
    mod_uuid = tc_mod[4:20].hex()
    ecnt = struct.unpack_from("<I", tc_mod, 20)[0]
    if ver != 2 or len(tc_mod) != 24 + ecnt * 24:
        raise ValueError(f"Unexpected TrustCache v2 header: ver={ver} cnt={ecnt} len={len(tc_mod)}")
    entries_meta: list[dict[str, object]] = []
    cdhashes_sorted: list[str] = []
    prev_raw = b""
    for i in range(ecnt):
        eoff = 24 + i * 24
        raw_h = tc_mod[eoff : eoff + 20]
        if raw_h <= prev_raw:
            raise ValueError(f"TrustCache CDHashes not strictly sorted at index {i}")
        prev_raw = raw_h
        ht, fl, cat, pad = struct.unpack_from("<4B", tc_mod, eoff + 20)
        if ht != 2:
            raise ValueError(f"Unexpected hash_type={ht} at index {i}")
        hhex = raw_h.hex()
        cdhashes_sorted.append(hhex)
        entries_meta.append(
            {
                "cdhash": hhex,
                "hash_type": ht,
                "flags": fl,
                "constraint_category": cat,
                "reserved": pad,
            }
        )
    return tc_mod, mod_uuid, cdhashes_sorted, entries_meta


def rewrite_caml_heic_refs(caml_text: str, mapping: dict[str, str]) -> bytes:
    """Replace HEIC asset URLs in a .caml XML manifest with converted JPEG/PNG basenames."""
    txt = caml_text
    allowed = set(mapping.values())
    for url_key, out_name in mapping.items():
        txt = txt.replace(f'"/assets/{url_key}.HEIC"', f'"/{out_name}"')
        txt = txt.replace(f'"assets/{url_key}.HEIC"', f'"{out_name}"')
    if ".HEIC" in txt or ".heic" in txt:
        raise ValueError("Unconverted .HEIC reference survived in .caml manifest")
    srcs = set(re.findall(r'src="([^"]+)"', txt))
    if not srcs or not all(s.lstrip("/") in allowed for s in srcs):
        raise ValueError(f"Unexpected asset src references in rewritten .caml: {srcs}")
    return txt.encode("utf-8")


def pack_and_verify_ngpuadd2(entries: Sequence[tuple[str, int, bytes]]) -> bytes:
    body = bytearray()
    for name, mode, data in entries:
        nb = name.encode("utf-8") + b"\x00"
        if not (2 <= len(nb) <= 160) or name.startswith("/") or ".." in name:
            raise ValueError(f"Invalid NGPUADD2 entry name: {name!r}")
        if len(f"/private/var/ngpu/{name}") >= 192:
            raise ValueError(f"NGPUADD2 target path exceeds 191 B: {name}")
        zb = zlib.compress(data, 9)
        body += struct.pack("<IIQQ", len(nb), mode & 0o777, len(data), len(zb))
        body += nb + b"\x00" * (((len(nb) + 7) & ~7) - len(nb))
        body += zb + b"\x00" * (((len(zb) + 7) & ~7) - len(zb))
    blob = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    verify_ngpuadd2_blob(blob)
    return blob


def verify_ngpuadd2_blob(blob: bytes) -> set[str]:
    if len(blob) < 24 or blob[:8] != b"NGPUADD2":
        raise ValueError("Invalid NGPUADD2 magic or truncated header")
    cnt, flags, tot = struct.unpack_from("<IIQ", blob, 8)
    if flags != 0 or tot != len(blob) or not (1 <= cnt <= 4096):
        raise ValueError(f"Corrupt NGPUADD2 header (cnt={cnt}, flags={flags}, tot={tot}, actual={len(blob)})")
    off = 24
    seen: set[str] = set()
    for _ in range(cnt):
        nlen, md, rlen, zlen = struct.unpack_from("<IIQQ", blob, off)
        off += 24
        if not (2 <= nlen <= 160) or (md & ~0o777) != 0 or zlen == 0:
            raise ValueError("Invalid NGPUADD2 entry metadata")
        nm = blob[off : off + nlen - 1].decode("utf-8")
        if blob[off + nlen - 1] != 0 or nm in seen or nm.startswith("/") or ".." in nm:
            raise ValueError(f"Duplicate or unsafe NGPUADD2 entry: {nm!r}")
        if len(f"/private/var/ngpu/{nm}") >= 192:
            raise ValueError(f"NGPUADD2 entry exceeds path limit: {nm}")
        seen.add(nm)
        off += (nlen + 7) & ~7
        raw = zlib.decompress(blob[off : off + zlen])
        if len(raw) != rlen:
            raise ValueError(f"Decompressed size mismatch for {nm}")
        off += (zlen + 7) & ~7
    if off != len(blob):
        raise ValueError("Trailing bytes after NGPUADD2 entries")
    return seen


def build_wallpaper_7570_entries(wp_root: Path, magick: Path, tmp: Path) -> list[tuple[str, int, bytes]]:
    bg1032 = wp_root / "7570.iPadOS_17-1032w-1376h@2x~ipad.wallpaper/7570.iPadOS_17_Background-1032w-1376h@2x~ipad.ca"
    fl1032 = wp_root / "7570.iPadOS_17-1032w-1376h@2x~ipad.wallpaper/7570.iPadOS_17_Floating-1032w-1376h@2x~ipad.ca"
    bg834 = wp_root / "7570.iPadOS_17-834w-1210h@2x~ipad.wallpaper/7570.iPadOS_17_Background-834w-1210h@2x~ipad.ca"
    fl834 = wp_root / "7570.iPadOS_17-834w-1210h@2x~ipad.wallpaper/7570.iPadOS_17_Floating-834w-1210h@2x~ipad.ca"
    for d in (bg1032, fl1032, bg834, fl834):
        if not (d / "main.caml").is_file():
            raise FileNotFoundError(f"Missing extracted 7570 wallpaper directory: {d}")

    wp_work = tmp / "wp7570"
    wp_work.mkdir(parents=True, exist_ok=True)
    entries: list[tuple[str, int, bytes]] = []

    bg_map: dict[str, str] = {}
    for url_key, (heic_name, jpg_name) in sorted(WP7570_BG_IMAGES.items()):
        bg_map[url_key] = jpg_name
        src_heic = bg1032 / "assets" / heic_name
        out_jpg = wp_work / jpg_name
        subprocess.run([str(magick), str(src_heic), "-strip", "-quality", "92", str(out_jpg)], check=True)
        raw = out_jpg.read_bytes()
        if raw[:2] != b"\xff\xd8":
            raise RuntimeError(f"Invalid JPEG header generated for {jpg_name}")
        entries.append((f"wallpaper/{jpg_name}", 0o644, raw))

    fl_map: dict[str, str] = {}
    for orig in WP7570_FL_NAMES:
        url_key = orig.replace(" ", "%20")
        png_name = orig.replace(" ", "-") + ".png"
        fl_map[url_key] = png_name
        src_heic = fl1032 / "assets" / f"{orig}.HEIC"
        w, h = map(
            int,
            subprocess.check_output([str(magick), "identify", "-format", "%w %h", str(src_heic)], text=True).split(),
        )
        out_png = wp_work / png_name
        cmd = [str(magick), str(src_heic), "-strip"]
        if w > 800:
            cmd += ["-resize", f"{w // 4}x{h // 4}!"]
        cmd.append("PNG32:" + str(out_png))
        subprocess.run(cmd, check=True)
        raw = out_png.read_bytes()
        if raw[:8] != b"\x89PNG\r\n\x1a\n":
            raise RuntimeError(f"Invalid PNG header generated for {png_name}")
        entries.append((f"wallpaper-floating/{png_name}", 0o644, raw))

    for prefix, src_dir, mapping in (
        ("wallpaper", bg1032, bg_map),
        ("wallpaper-floating", fl1032, fl_map),
        ("wallpaper-834", bg834, bg_map),
        ("wallpaper-floating-834", fl834, fl_map),
    ):
        caml_bytes = rewrite_caml_heic_refs((src_dir / "main.caml").read_text(encoding="utf-8"), mapping)
        for name, data in (
            ("main.caml", caml_bytes),
            ("index.xml", (src_dir / "index.xml").read_bytes()),
            ("assetManifest.caml", (src_dir / "assetManifest.caml").read_bytes()),
        ):
            entries.append((f"{prefix}/{name}", 0o644, data))
    return entries


def prepare_addon(
    ipsw_path: Path,
    os_root: Path,
    out_dir: Path,
    apfs_fuse: Path,
    magick: Path,
    dmg_member: str,
    tc_member: str,
) -> None:
    wp_root = (os_root / WALLPAPER_SUBPATH) if (os_root / WALLPAPER_SUBPATH).is_dir() else os_root
    out_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="tb376fc-app-cryptex-") as td:
        tmp = Path(td)
        dmg_path = tmp / "app_cryptex.dmg"
        mnt = tmp / "mnt"
        mnt.mkdir()

        with zipfile.ZipFile(ipsw_path, "r") as zf:
            dmg_path.write_bytes(zf.read(dmg_member))
            im4p_bytes = zf.read(tc_member)

        tc_mod, mod_uuid, cdhashes_sorted, entries_meta = parse_im4p_v2_trustcache(im4p_bytes)
        if len(cdhashes_sorted) != 34:
            raise RuntimeError(f"Expected 34 AppTrustCache entries, got {len(cdhashes_sorted)}")
        tc_set = set(cdhashes_sorted)

        ngpu_entries: list[tuple[str, int, bytes]] = []
        macho_verified = 0
        macho_slices_matched = 0
        mounted = False
        try:
            subprocess.run([str(apfs_fuse), str(dmg_path), str(mnt)], check=True)
            mounted = True
            apfs_root = (mnt / "root") if (mnt / "root/usr").is_dir() else mnt
            if not (apfs_root / "usr/libexec/AuthenticationServicesAgent").is_file():
                raise RuntimeError("Mounted App Cryptex DMG missing usr/libexec/AuthenticationServicesAgent")

            for dp, _, fnames in sorted(os.walk(apfs_root)):
                for fn in sorted(fnames):
                    fp = Path(dp) / fn
                    if not fp.is_file() or fp.is_symlink():
                        continue
                    rel = fp.relative_to(apfs_root).as_posix()
                    if rel.startswith("usr/share/man/"):
                        continue
                    if rel == "System/Library/PreferenceBundles/MobileSafariSettings.bundle/Assets.car":
                        continue
                    if ".lproj/" in rel and not any(loc in rel for loc in ("/en.lproj/", "/en_GB.lproj/", "/zh_CN.lproj/")):
                        continue
                    data = fp.read_bytes()
                    if len(data) == 0 and fn == "CodeSignature":
                        continue
                    is_macho = len(data) >= 4 and (
                        struct.unpack_from(">I", data, 0)[0] == 0xCAFEBABE
                        or struct.unpack_from("<I", data, 0)[0] == 0xFEEDFACF
                    )
                    mode = 0o755 if (is_macho or rel.startswith("usr/libexec/")) else 0o644
                    if is_macho:
                        cdhs = extract_macho_sha256_cdhashes(data)
                        matched = [h for h in cdhs if h in tc_set]
                        if not cdhs or not matched:
                            raise RuntimeError(f"Mach-O {rel} CDHashes {cdhs} absent from AppTrustCache")
                        macho_verified += 1
                        macho_slices_matched += len(matched)
                    ngpu_entries.append((f"preboot/Cryptexes/App/{rel}", mode, data))
        finally:
            if mounted:
                for um in ("fusermount3", "fusermount"):
                    umbin = shutil.which(um)
                    if umbin and subprocess.run([umbin, "-u", str(mnt)], capture_output=True).returncode == 0:
                        break

        if macho_verified != 17 or macho_slices_matched != 34:
            raise RuntimeError(
                f"Expected 17 Mach-Os / 34 slices in App Cryptex, got {macho_verified} / {macho_slices_matched}"
            )

        ngpu_entries.extend(build_wallpaper_7570_entries(wp_root, magick, tmp))
        blob = pack_and_verify_ngpuadd2(ngpu_entries)
        seen = verify_ngpuadd2_blob(blob)
        for req in REQUIRED_ADDON_ENTRIES:
            if req not in seen:
                raise RuntimeError(f"Missing required entry in generated addon: {req}")

    tc_v2_dst = out_dir / "app-cryptex-trustcache.v2"
    tc_json_dst = out_dir / "app-cryptex-cdhashes.json"
    addon_dst = out_dir / "app-cryptex-addon.ngpuadd2"

    tc_v2_dst.write_bytes(tc_mod)
    tc_doc = {
        "source_ipsw": ipsw_path.name,
        "source_component": "Cryptex1,AppTrustCache",
        "source_member": tc_member,
        "version": 2,
        "module_uuid": mod_uuid,
        "entry_count": len(cdhashes_sorted),
        "raw_v2_module_file": tc_v2_dst.name,
        "raw_v2_module_bytes": len(tc_mod),
        "raw_v2_module_sha256": sha256_bytes(tc_mod),
        "cdhashes_hex": cdhashes_sorted,
        "entries": entries_meta,
    }
    tc_json_dst.write_text(json.dumps(tc_doc, indent=2) + "\n", encoding="utf-8")
    addon_dst.write_bytes(blob)
    print(
        f"[APP-CRYPTEX-OK] {addon_dst} ({len(blob)} B, files={len(ngpu_entries)}, "
        f"sha256={sha256_bytes(blob)[:16]}...) + {tc_json_dst.name} ({len(cdhashes_sorted)} CDHashes)"
    )


def verify_existing(out_dir: Path) -> int:
    addon_dst = out_dir / "app-cryptex-addon.ngpuadd2"
    tc_json_dst = out_dir / "app-cryptex-cdhashes.json"
    seen = verify_ngpuadd2_blob(addon_dst.read_bytes())
    for req in REQUIRED_ADDON_ENTRIES:
        if req not in seen:
            raise SystemExit(f"FAIL: missing {req} in {addon_dst}")
    tc_doc = json.loads(tc_json_dst.read_text(encoding="utf-8"))
    if tc_doc.get("entry_count") != 34 or len(tc_doc.get("entries", [])) != 34:
        raise SystemExit(f"FAIL: expected 34 TrustCache entries in {tc_json_dst}")
    print(f"PASS: verified {addon_dst.name} ({len(seen)} files) + {tc_json_dst.name} (34 entries)")
    return 0


def run_self_test() -> int:
    # 1. IM4P TrustCache v2 unwrap & sort validation
    h1 = bytes.fromhex("11" * 20)
    h2 = bytes.fromhex("22" * 20)
    raw_tc = struct.pack("<I16sI", 2, b"\xaa" * 16, 2) + h1 + struct.pack("<4B", 2, 0, 2, 0) + h2 + struct.pack("<4B", 2, 0, 1, 0)
    wrapped = b"IM4P_MOCK_HEADER" + raw_tc
    mod, uuid_hex, cds, meta = parse_im4p_v2_trustcache(wrapped)
    assert mod == raw_tc and uuid_hex == "aa" * 16 and cds == [h1.hex(), h2.hex()] and len(meta) == 2

    # 2. Mach-O SHA-256 CDHash extraction
    cd_body = bytearray(44)
    struct.pack_into(">II", cd_body, 0, 0xFADE0C02, len(cd_body))
    cd_body[37] = 2  # CS_HASHTYPE_SHA256
    exp_cd = hashlib.sha256(bytes(cd_body)).digest()[:20].hex()
    sb = struct.pack(">IIIII", 0xFADE0CC0, 20 + len(cd_body), 1, 0, 20) + bytes(cd_body)
    macho = bytearray(64 + len(sb))
    struct.pack_into("<8I", macho, 0, 0xFEEDFACF, 0x0100000C, 0x80000002, 2, 1, 16, 0, 0)
    struct.pack_into("<4I", macho, 32, 0x1D, 16, 64, len(sb))
    macho[64:] = sb
    assert extract_macho_sha256_cdhashes(bytes(macho)) == [exp_cd]

    # 3. CAML HEIC rewrite & residual HEIC guard
    sample_caml = '<caml><image src="/assets/Background%20Light.HEIC"/><image src="assets/Background%20Dark.HEIC"/></caml>'
    rewritten = rewrite_caml_heic_refs(
        sample_caml,
        {"Background%20Light": "Background-Light.jpg", "Background%20Dark": "Background-Dark.jpg"},
    )
    assert b".HEIC" not in rewritten and b"Background-Light.jpg" in rewritten

    # 4. NGPUADD2 pack & round-trip verify
    blob = pack_and_verify_ngpuadd2([("wallpaper/main.caml", 0o644, rewritten)])
    assert verify_ngpuadd2_blob(blob) == {"wallpaper/main.caml"}
    print("PASS: prepare_app_cryptex_addon.py --self-test (IM4P v2, Mach-O CDHash, CAML rewrite, NGPUADD2)")
    return 0


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--self-test", action="store_true", help="Run offline unit self-tests.")
    ap.add_argument("--verify-existing", type=Path, default=None, help="Verify existing addon outputs in directory.")
    ap.add_argument("--restore-zip", type=Path, default=None, help="Path to iPadOS 27.0.1 (24A446) restore bundle archive.")
    ap.add_argument("--os-root", type=Path, default=None, help="Extracted 24A446 OS root (or Wallpapers directory).")
    ap.add_argument("--out-dir", type=Path, default=None, help="Output assets directory.")
    ap.add_argument("--apfs-fuse", type=Path, default=Path(shutil.which("apfs-fuse") or "apfs-fuse"))
    ap.add_argument("--magick", type=Path, default=Path(shutil.which("magick") or "magick"))
    ap.add_argument("--dmg-member", default=DEFAULT_APP_CRYPTEX_DMG)
    ap.add_argument("--trustcache-member", default=DEFAULT_APP_CRYPTEX_TC)
    return ap.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        return run_self_test()
    if args.verify_existing is not None:
        return verify_existing(args.verify_existing.resolve())
    if not args.restore_zip or not args.os_root or not args.out_dir:
        raise SystemExit("ERROR: --restore-zip, --os-root, and --out-dir are required")
    prepare_addon(
        args.restore_zip.resolve(),
        args.os_root.resolve(),
        args.out_dir.resolve(),
        args.apfs_fuse.resolve(),
        args.magick.resolve(),
        args.dmg_member,
        args.trustcache_member,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
