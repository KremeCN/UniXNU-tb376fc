#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Extract a TBQSHRG1 sensor-registry blob from TB376FC persist and vendor inputs.

Reads Qualcomm Sensor Hub (QSH) board sensor configuration and unit-specific
factory calibration files from a user-supplied Lenovo TB376FC `persist` image
(or directory) and `vendor` / `super` image (or directory), and packs them into
the `TBQSHRG1` binary format (`qsh_sensor_registry.bin`) consumed by
`drivers/sensors/imu/Tb376fcImuVfs.h` via `--firmware-dir`.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys
import tempfile

sys.dont_write_bytecode = True

TBQSHRG1_MAGIC = b"TBQSHRG1"
TBQSHRG1_VERSION = 1
DEFAULT_MTIME_SEC = 1230768000

LP_GEOMETRY_OFFSET = 4096
LP_GEOMETRY_MAGIC = 0x616C4467
LP_HEADER_OFFSET = 12288
LP_HEADER_MAGIC = 0x414C5030
LP_TARGET_TYPE_LINEAR = 0

KEEP_PREFIXES: tuple[str, ...] = (
    "bonito_lsm6dsv_0_factory.json.",
    "bonito_qrd_default_sensors.json.",
    "bonito_irq.json.",
    "bonito_power_0.json.",
    "bonito_ccd_base.json.",
    "bonito_bu52053nvx_0.json.",
    "bonito_stk6b9x_0.json.",
    "bonito_gs6155.json.",
    "sns_cm.json.",
    "sns_device_orient.json.",
    "sns_gyro_cal.json.",
    "sns_direct_channel.json.",
    "sns_aont.json.",
    "sns_amd.json.",
    "sns_rmd.json.",
    "sns_rotv.json.",
    "sns_fmv.json.",
    "sns_tilt.json.",
)
KEEP_EXACT = frozenset({"DIR", "sensors_registry"})


class Ext4Reader:
    """Minimal read-only ext4 directory and extent/direct-block file reader."""

    def __init__(self, img_path: Path, base_off: int = 0) -> None:
        self.f = img_path.open("rb")
        self.base = base_off
        try:
            self.f.seek(self.base + 1024)
            sb = self.f.read(1024)
            if len(sb) < 256 or struct.unpack_from("<H", sb, 56)[0] != 0xEF53:
                raise ValueError(f"ext4 magic 0xEF53 not found at {img_path}+{base_off}")
            self.bs = 1024 << struct.unpack_from("<I", sb, 24)[0]
            self.ipg = struct.unpack_from("<I", sb, 40)[0]
            self.isz = struct.unpack_from("<H", sb, 88)[0]
            incompat = struct.unpack_from("<I", sb, 96)[0]
            dsz = struct.unpack_from("<H", sb, 254)[0]
            self.dsz = dsz if ((incompat & 0x80) and dsz >= 64) else 32
            self.bgdt = self.base + (2048 if self.bs == 1024 else self.bs)
        except Exception:
            self.f.close()
            raise

    def close(self) -> None:
        self.f.close()

    def _read_inode(self, ino: int) -> bytes:
        grp, idx = (ino - 1) // self.ipg, (ino - 1) % self.ipg
        self.f.seek(self.bgdt + grp * self.dsz)
        gd = self.f.read(self.dsz)
        lo = struct.unpack_from("<I", gd, 8)[0]
        hi = struct.unpack_from("<I", gd, 40)[0] if self.dsz >= 64 else 0
        self.f.seek(self.base + (lo | (hi << 32)) * self.bs + idx * self.isz)
        return self.f.read(self.isz)

    def _read_data(self, raw: bytes) -> bytes:
        sz = struct.unpack_from("<I", raw, 4)[0]
        flags = struct.unpack_from("<I", raw, 32)[0]
        out = bytearray()
        if flags & 0x80000:
            def walk(buf: bytes) -> None:
                _, entries, _, depth = struct.unpack_from("<HHHH", buf, 0)
                for i in range(entries):
                    o = 12 + i * 12
                    if depth == 0:
                        _, ln, hi, lo = struct.unpack_from("<IHHI", buf, o)
                        self.f.seek(self.base + (lo | (hi << 32)) * self.bs)
                        out.extend(self.f.read((ln & 0x7FFF) * self.bs))
                    else:
                        _, lo, hi = struct.unpack_from("<IIH", buf, o)
                        self.f.seek(self.base + (lo | (hi << 32)) * self.bs)
                        walk(self.f.read(self.bs))

            walk(raw[40:100])
        else:
            for i in range(12):
                blk = struct.unpack_from("<I", raw, 40 + i * 4)[0]
                if blk:
                    self.f.seek(self.base + blk * self.bs)
                    out.extend(self.f.read(self.bs))
        return bytes(out[:sz])

    def _list_dir_ino(self, ino: int) -> dict[str, int]:
        data = self._read_data(self._read_inode(ino))
        res: dict[str, int] = {}
        pos = 0
        while pos + 8 <= len(data):
            ei, rl, nl, _ = struct.unpack_from("<IHBB", data, pos)
            if rl == 0:
                break
            if ei != 0:
                nm = data[pos + 8 : pos + 8 + nl].decode("utf-8", "replace")
                if nm not in (".", ".."):
                    res[nm] = ei
            pos += rl
        return res

    def lookup(self, parts: list[str]) -> int:
        cur = 2
        for p in parts:
            cur = self._list_dir_ino(cur)[p]
        return cur

    def read_file(self, parts: list[str]) -> bytes:
        return self._read_data(self._read_inode(self.lookup(parts)))

    def read_dir_files(self, parts: list[str]) -> dict[str, bytes]:
        listing = self._list_dir_ino(self.lookup(parts))
        return {nm: self._read_data(self._read_inode(ino)) for nm, ino in sorted(listing.items())}


def find_lp_super_partition_offset(super_img: Path, names: tuple[str, ...] = ("vendor_b", "vendor_a")) -> int:
    """Locate the linear byte offset of vendor_b/vendor_a inside a raw Android super.img."""
    with super_img.open("rb") as f:
        f.seek(LP_GEOMETRY_OFFSET)
        geom = f.read(64)
        if len(geom) < 4 or struct.unpack_from("<I", geom, 0)[0] != LP_GEOMETRY_MAGIC:
            raise ValueError(f"{super_img}: Android LP geometry magic not found at +{LP_GEOMETRY_OFFSET}")
        f.seek(LP_HEADER_OFFSET)
        hdr = f.read(256)
        magic, _maj, _min, hdr_sz = struct.unpack_from("<IHHI", hdr, 0)
        if magic != LP_HEADER_MAGIC:
            raise ValueError(f"{super_img}: Android LP metadata header magic not found at +{LP_HEADER_OFFSET}")
        part_off, part_num, part_esz = struct.unpack_from("<III", hdr, 80)
        ext_off, ext_num, ext_esz = struct.unpack_from("<III", hdr, 92)
        f.seek(LP_HEADER_OFFSET + hdr_sz)
        tables = f.read(max(part_off + part_num * part_esz, ext_off + ext_num * ext_esz))

    found: dict[str, int] = {}
    for i in range(part_num):
        rec = tables[part_off + i * part_esz : part_off + (i + 1) * part_esz]
        pname = rec[:36].split(b"\x00", 1)[0].decode("ascii", "replace")
        _attrs, first_ext, num_exts, _grp = struct.unpack_from("<IIII", rec, 36)
        if pname in names and num_exts > 0:
            ext = tables[ext_off + first_ext * ext_esz : ext_off + (first_ext + 1) * ext_esz]
            num_sec, target_type, target_data, _src = struct.unpack_from("<QIQI", ext, 0)
            if target_type == LP_TARGET_TYPE_LINEAR and num_sec > 0:
                found[pname] = int(target_data) * 512

    for wanted in names:
        if wanted in found:
            return found[wanted]
    raise ValueError(f"{super_img}: could not find non-empty linear partition in {names}")


def _is_factory_cal_entry(name: str) -> bool:
    return ".fac_cal" in name


def pack_tbqshrg1(
    entries: list[tuple[int, str, bytes]],
    *,
    mtime_sec: int = DEFAULT_MTIME_SEC,
) -> bytes:
    """Serialize (dir_id, basename, payload_bytes) tuples into a deterministic TBQSHRG1 blob."""
    count = len(entries)
    if count > 256:
        raise ValueError(f"entry count {count} exceeds TB376FC_IMU_REG_MAX_FILES (256)")
    table_end = 24 + count * 16
    pool = bytearray()
    table = bytearray(count * 16)

    for idx, (dir_id, name, payload) in enumerate(entries):
        name_b = name.encode("utf-8")
        if not (0 <= dir_id < 5):
            raise ValueError(f"invalid dir_id {dir_id} for {name!r}")
        if not (1 <= len(name_b) < 128) or b"\x00" in name_b or b"/" in name_b:
            raise ValueError(f"invalid entry basename: {name!r}")
        if len(payload) > 65535:
            raise ValueError(f"entry {name!r} payload ({len(payload)} B) exceeds 65535 B")

        name_off = table_end + len(pool)
        pool.extend(name_b)
        pool.append(0)
        data_off = table_end + len(pool)
        pool.extend(payload)
        pool.append(0)
        struct.pack_into("<IHHII", table, idx * 16, name_off, len(name_b), dir_id, data_off, len(payload))

    total_bytes = table_end + len(pool)
    header = struct.pack("<8sIIII", TBQSHRG1_MAGIC, TBQSHRG1_VERSION, count, total_bytes, mtime_sec & 0xFFFFFFFF)
    return header + bytes(table) + bytes(pool)


def build_registry_entries(
    *,
    reg_cfg_vendor: bytes,
    reg_ver: bytes,
    sensors_list: bytes,
    reg_dir_files: dict[str, bytes],
    strip_factory_cal: bool = False,
) -> list[tuple[int, str, bytes]]:
    kept_reg: list[tuple[str, bytes]] = []
    json_names: set[str] = set()
    for nm, raw in sorted(reg_dir_files.items()):
        if nm == "sns_reg_config":
            continue
        if strip_factory_cal and _is_factory_cal_entry(nm):
            continue
        if nm in KEEP_EXACT or any(nm.startswith(pref) for pref in KEEP_PREFIXES):
            kept_reg.append((nm, raw))
            if ".json." in nm:
                json_names.add(nm.split(".json.", 1)[0] + ".json")

    reg_cfg_obj: dict[str, object] = {"owner": "NA"}
    for jn in sorted(json_names):
        reg_cfg_obj[jn] = {"type": "int", "ver": "0", "data": str(DEFAULT_MTIME_SEC)}
    reg_cfg_json = json.dumps({"sns_reg_config": reg_cfg_obj}, separators=(",", ":")).encode("utf-8")
    kept_reg.append(("sns_reg_config", reg_cfg_json))

    parsed_csv = (
        "\n".join(nm for nm, _ in kept_reg if nm not in KEEP_EXACT and nm != "sns_reg_config") + "\n"
    ).encode("utf-8")
    json_lst = ("\n".join(sorted(json_names)) + "\n").encode("utf-8")

    files: list[tuple[int, str, bytes]] = [
        (2, "sns_reg_config", reg_cfg_vendor),
        (3, "json.lst", json_lst),
        (4, "sensors_list.txt", sensors_list),
        (1, "sns_reg_version", reg_ver),
        (1, "parsed_file_list.csv", parsed_csv),
    ]
    for nm, data in kept_reg:
        files.append((0, nm, data))
    return files


def extract_from_sources(
    *,
    persist_img: Path | None = None,
    persist_dir: Path | None = None,
    super_img: Path | None = None,
    vendor_img: Path | None = None,
    vendor_offset: int | None = None,
    vendor_dir: Path | None = None,
    strip_factory_cal: bool = False,
) -> bytes:
    if (persist_img is None) == (persist_dir is None):
        raise ValueError("specify exactly one of --persist-img or --persist-dir")
    vendor_sources = sum(x is not None for x in (super_img, vendor_img, vendor_dir))
    if vendor_sources != 1:
        raise ValueError("specify exactly one of --super-img, --vendor-img, or --vendor-dir")

    if persist_dir is not None:
        reg_ver = (persist_dir / "sensors/registry/sns_reg_version").read_bytes()
        sensors_list = (persist_dir / "sensors/sensors_list.txt").read_bytes()
        reg_root = persist_dir / "sensors/registry/registry"
        reg_dir_files = {
            p.name: p.read_bytes()
            for p in sorted(reg_root.iterdir())
            if p.is_file()
        }
    else:
        assert persist_img is not None
        pr = Ext4Reader(persist_img, 0)
        try:
            reg_ver = pr.read_file(["sensors", "registry", "sns_reg_version"])
            sensors_list = pr.read_file(["sensors", "sensors_list.txt"])
            reg_dir_files = pr.read_dir_files(["sensors", "registry", "registry"])
        finally:
            pr.close()

    if vendor_dir is not None:
        reg_cfg_vendor = (vendor_dir / "etc/sensors/sns_reg_config").read_bytes()
    elif vendor_img is not None:
        vr = Ext4Reader(vendor_img, vendor_offset or 0)
        try:
            reg_cfg_vendor = vr.read_file(["etc", "sensors", "sns_reg_config"])
        finally:
            vr.close()
    else:
        assert super_img is not None
        off = vendor_offset if vendor_offset is not None else find_lp_super_partition_offset(super_img)
        vr = Ext4Reader(super_img, off)
        try:
            reg_cfg_vendor = vr.read_file(["etc", "sensors", "sns_reg_config"])
        finally:
            vr.close()

    entries = build_registry_entries(
        reg_cfg_vendor=reg_cfg_vendor,
        reg_ver=reg_ver,
        sensors_list=sensors_list,
        reg_dir_files=reg_dir_files,
        strip_factory_cal=strip_factory_cal,
    )
    return pack_tbqshrg1(entries)


def run_self_test() -> None:
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        pdir = root / "persist"
        vdir = root / "vendor"
        (pdir / "sensors/registry/registry").mkdir(parents=True)
        (vdir / "etc/sensors").mkdir(parents=True)

        (vdir / "etc/sensors/sns_reg_config").write_text("version=6\n", encoding="utf-8")
        (pdir / "sensors/registry/sns_reg_version").write_text("version=6", encoding="utf-8")
        (pdir / "sensors/sensors_list.txt").write_text("accel\ngyro\n", encoding="utf-8")
        (pdir / "sensors/registry/registry/DIR").write_text("1\n", encoding="utf-8")
        (pdir / "sensors/registry/registry/bonito_lsm6dsv_0_factory.json.lsm6dsv_0_platform.config").write_text(
            '{"dri_irq_num":136}', encoding="utf-8"
        )
        (pdir / "sensors/registry/registry/bonito_lsm6dsv_0_factory.json.lsm6dsv_0_platform.accel.fac_cal.bias").write_text(
            '{"x":0,"y":0,"z":0}', encoding="utf-8"
        )
        (pdir / "sensors/registry/registry/unrelated_camera.bin").write_bytes(b"\x01\x02")

        full_blob = extract_from_sources(persist_dir=pdir, vendor_dir=vdir, strip_factory_cal=False)
        full_blob_2 = extract_from_sources(persist_dir=pdir, vendor_dir=vdir, strip_factory_cal=False)
        if full_blob != full_blob_2:
            raise AssertionError("pack_tbqshrg1 output is non-deterministic")
        magic, ver, count_full, total_full, mtime = struct.unpack_from("<8sIIII", full_blob, 0)
        if magic != TBQSHRG1_MAGIC or ver != 1 or total_full != len(full_blob) or mtime != DEFAULT_MTIME_SEC:
            raise AssertionError("invalid TBQSHRG1 header")
        if count_full != 9:
            raise AssertionError(f"expected 9 entries with fac_cal retained, got {count_full}")

        stripped_blob = extract_from_sources(persist_dir=pdir, vendor_dir=vdir, strip_factory_cal=True)
        _, _, count_stripped, total_stripped, _ = struct.unpack_from("<8sIIII", stripped_blob, 0)
        if count_stripped != 8 or total_stripped >= total_full or b"fac_cal" in stripped_blob:
            raise AssertionError("--strip-factory-cal failed to remove fac_cal entries")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--self-test", action="store_true", help="Run synthetic TBQSHRG1 packing self-test and exit")
    ap.add_argument("--persist-img", type=Path, help="Raw ext4 persist partition image (persist.img)")
    ap.add_argument("--persist-dir", type=Path, help="Extracted persist filesystem directory")
    ap.add_argument("--super-img", type=Path, help="Raw Android LP super.img containing vendor_b/vendor_a")
    ap.add_argument("--vendor-img", type=Path, help="Raw ext4 vendor partition image (vendor.img)")
    ap.add_argument("--vendor-offset", type=lambda s: int(s, 0), help="Optional byte offset into --super-img/--vendor-img")
    ap.add_argument("--vendor-dir", type=Path, help="Extracted vendor filesystem directory")
    ap.add_argument(
        "--strip-factory-cal",
        action="store_true",
        help="Omit unit-specific *.fac_cal* calibration records and keep board sensor topology configs only",
    )
    ap.add_argument("--out", type=Path, help="Output path (e.g. /path/to/firmware/qsh_sensor_registry.bin)")
    args = ap.parse_args(argv)

    if args.self_test:
        run_self_test()
        print("PASS: extract_sensor_registry.py --self-test (TBQSHRG1 header, determinism, fac_cal filter)")
        return 0

    if args.out is None:
        ap.error("--out is required unless --self-test is specified")

    blob = extract_from_sources(
        persist_img=args.persist_img,
        persist_dir=args.persist_dir,
        super_img=args.super_img,
        vendor_img=args.vendor_img,
        vendor_offset=args.vendor_offset,
        vendor_dir=args.vendor_dir,
        strip_factory_cal=args.strip_factory_cal,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(blob)
    _, _, count, total, _ = struct.unpack_from("<8sIIII", blob, 0)
    digest = hashlib.sha256(blob).hexdigest()
    print(f"Wrote {args.out} ({total} B, {count} entries, sha256={digest})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
