#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Unit tests for VideoToolbox runtime 4K signing, NGPUADD2/TrustCache packing, and prod guards."""
from __future__ import annotations

from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = REPO_ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import codesign4k  # noqa: E402
import pack  # noqa: E402


def _make_minimal_arm64e_macho(filetype: int, payload: bytes) -> bytes:
    """Build a minimal valid 64-bit arm64e Mach-O suitable for codesign4k testing."""
    page = 16384
    text_seg_size = 72 + 80
    linkedit_seg_size = 72
    sizeofcmds = text_seg_size + linkedit_seg_size
    sect_off = 0x1000
    text_file_size = max(page, (sect_off + len(payload) + page - 1) // page * page)
    linkedit_payload = b"LINKEDIT_VPU_VT\x00" * 4
    linkedit_off = text_file_size
    linkedit_sz = len(linkedit_payload)
    linkedit_vmsz = (linkedit_sz + page - 1) // page * page

    buf = bytearray(linkedit_off + linkedit_sz)
    struct.pack_into(
        "<8I",
        buf,
        0,
        codesign4k.MH_MAGIC_64,
        0x0100000C,
        0x80000002,
        filetype,
        2,
        sizeofcmds,
        0,
        0,
    )

    off = 32
    struct.pack_into(
        "<II16s4Q4I",
        buf,
        off,
        codesign4k.LC_SEGMENT_64,
        text_seg_size,
        b"__TEXT".ljust(16, b"\x00"),
        0x100000000 if filetype == 2 else 0,
        text_file_size,
        0,
        text_file_size,
        5,
        5,
        1,
        0,
    )
    struct.pack_into(
        "<16s16s2Q8I",
        buf,
        off + 72,
        b"__text".ljust(16, b"\x00"),
        b"__TEXT".ljust(16, b"\x00"),
        (0x100000000 if filetype == 2 else 0) + sect_off,
        len(payload),
        sect_off,
        2,
        0,
        0,
        0x80000400,
        0,
        0,
        0,
    )
    off += text_seg_size

    struct.pack_into(
        "<II16s4Q4I",
        buf,
        off,
        codesign4k.LC_SEGMENT_64,
        linkedit_seg_size,
        b"__LINKEDIT".ljust(16, b"\x00"),
        (0x100000000 if filetype == 2 else 0) + text_file_size,
        linkedit_vmsz,
        linkedit_off,
        linkedit_sz,
        1,
        1,
        0,
        0,
    )

    buf[sect_off : sect_off + len(payload)] = payload
    buf[linkedit_off : linkedit_off + linkedit_sz] = linkedit_payload
    return bytes(buf)


class VpuVtPackAndProdGuardTests(unittest.TestCase):
    def test_sign_and_pack_vpu_vt_excludes_probe_and_signs_4k(self) -> None:
        with tempfile.TemporaryDirectory(prefix="vpu-vt-pack-test-") as tmp_s:
            tmp = Path(tmp_s)
            vt_dir = tmp / "vpu-vt"
            vt_dir.mkdir()
            # Stage BOTH the runtime decoder AND the diagnostic probe; verify pack ONLY ships the runtime decoder!
            (vt_dir / "H8.videodecoder").write_bytes(_make_minimal_arm64e_macho(6, b"\xc0\x03\x5f\xd6" * 16))
            (vt_dir / "vpu_vt_probe").write_bytes(_make_minimal_arm64e_macho(2, b"\xc0\x03\x5f\xd6" * 16))

            addon_blob, cd_map, meta = pack.sign_and_pack_vpu_vt(vt_dir, tmp)
            self.assertFalse(meta["vpu_vt_probe_included"])
            self.assertEqual(meta["decoder_path"], pack.VPU_VT_ADDON_PATH)
            cd_hex = str(meta["decoder_cdhash"])
            self.assertEqual(len(cd_hex), 40)
            self.assertEqual(cd_map, {bytes.fromhex(cd_hex): (2, 0, 0)})

            cnt, names = pack.validate_ngpuadd2(addon_blob, "test_vpu_vt")
            self.assertEqual(cnt, 1)
            self.assertEqual(names, {"videodecoders/H8.videodecoder"})
            pack.validate_prod_addon_names(names)

            # Verify TrustCache v2 merge accepts the signed runtime decoder CDHash cleanly.
            empty_mod0 = struct.pack("<I16sI", 2, b"\x11" * 16, 0)
            base_tc = struct.pack("<II", 1, 8) + empty_mod0
            merged_tc, tc_stats = pack.merge_v2_trustcache_bundle(base_tc, cd_map)
            self.assertEqual(tc_stats["added_entries"], 1)
            self.assertEqual(tc_stats["final_mod0_entries"], 1)
            self.assertIn(bytes.fromhex(cd_hex), merged_tc)

            # Verify 4K signature on the staged signed Mach-O binary.
            signed_bin = tmp / "H8.videodecoder.signed"
            verified = codesign4k.verify_macho_4k_signature(signed_bin)
            self.assertEqual(verified["cdhash"], cd_hex)
            self.assertEqual(verified["identifier"], pack.VPU_VT_BUNDLE_ID)

    def test_verify_only_probe_packer_rejected_by_prod_guard(self) -> None:
        with tempfile.TemporaryDirectory(prefix="vpu-vt-probe-guard-") as tmp_s:
            tmp = Path(tmp_s)
            vt_dir = tmp / "vpu-vt"
            vt_dir.mkdir()
            (vt_dir / "H8.videodecoder").write_bytes(_make_minimal_arm64e_macho(6, b"\xc0\x03\x5f\xd6" * 8))
            (vt_dir / "vpu_vt_probe").write_bytes(_make_minimal_arm64e_macho(2, b"\xc0\x03\x5f\xd6" * 8))

            rt_addon, _, _ = pack.sign_and_pack_vpu_vt(vt_dir, tmp)
            probe_addon, probe_cd_map, probe_meta = pack.sign_and_pack_vpu_vt_probe_verify_only(vt_dir, tmp)
            self.assertTrue(probe_meta["verify_only"])
            self.assertEqual(len(str(probe_meta["probe_cdhash"])), 40)
            self.assertEqual(len(probe_cd_map), 1)
            probe_verified = codesign4k.verify_macho_4k_signature(tmp / "vpu_vt_probe.signed")
            self.assertEqual(probe_verified["cdhash"], probe_meta["probe_cdhash"])
            self.assertGreaterEqual(int(probe_verified["n_special_slots"]), 5)

            merged, _ = pack.merge_ngpuadd2(rt_addon, probe_addon)
            _, merged_names = pack.validate_ngpuadd2(merged, "verify_merged")
            self.assertIn("videodecoders/H8.videodecoder", merged_names)
            self.assertIn("libexec/vpu_vt_probe", merged_names)

            with self.assertRaises(SystemExit):
                pack.validate_prod_addon_names(merged_names)

    def test_prod_guard_blocks_all_probe_variants(self) -> None:
        pack.validate_prod_addon_names([
            "videodecoders/H8.videodecoder",
            "mediacapture/H6ISP.mediacapture",
            "libexec/UVCAssistant",
            "sbin/BlueTool",
            "usr/local/share/vpu30_2v.mbn",
        ])
        for bad in (
            "libexec/vpu_vt_probe",
            "usr/local/bin/vpu-vt-probe",
            "libexec/tb376fc-e2e-probe",
            "libexec/e2e_probe",
            "usr/local/bin/vpu_decode_test",
            "usr/local/lib/libTb376fcVpuVTBridge.dylib",
        ):
            with self.assertRaises(SystemExit):
                pack.validate_prod_addon_names(["videodecoders/H8.videodecoder", bad])

    def test_sign_and_pack_bt_userspace_signs_4k_with_entitlements(self) -> None:
        with tempfile.TemporaryDirectory(prefix="bt-userspace-pack-test-") as tmp_s:
            tmp = Path(tmp_s)
            bt_dir = tmp / "bt-userspace"
            bt_dir.mkdir()
            (bt_dir / "BlueTool").write_bytes(_make_minimal_arm64e_macho(2, b"\xc0\x03\x5f\xd6" * 16))
            addon_blob, cd_map, meta = pack.sign_and_pack_bt_userspace(bt_dir, tmp)
            cd_hex = str(meta["binary_cdhash"])
            self.assertEqual(len(cd_hex), 40)
            self.assertEqual(cd_map, {bytes.fromhex(cd_hex): (2, 0, 0)})
            cnt, names = pack.validate_ngpuadd2(addon_blob, "test_bt_userspace")
            self.assertEqual(cnt, 1)
            self.assertEqual(names, {"sbin/BlueTool"})
            pack.validate_prod_addon_names(names)
            verified = codesign4k.verify_macho_4k_signature(tmp / "BlueTool.signed")
            self.assertEqual(verified["cdhash"], cd_hex)
            self.assertEqual(verified["identifier"], pack.BT_BLUETOOL_BUNDLE_ID)
            self.assertGreaterEqual(int(verified["n_special_slots"]), 5)

    def test_prod_validate_packed_boot_img_rejects_vpu_vt_probe_bytes(self) -> None:
        p_args, p_gate = pack.build_and_validate_boot_args("prod", 240, [], True)
        self.assertEqual(p_gate, "PROD_CLEAN_NO_CHIME")
        p_toml = pack.render_unixnu_toml(" ".join(p_args), 0, "none")
        clean_img = b"\x00" * 64 + p_toml.encode("utf-8")
        pack.validate_packed_boot_img(clean_img, p_toml, is_prod=True, watchdog=240)
        for leak in (
            b"libexec/vpu_vt_probe",
            b"libexec/tb376fc-e2e-probe",
            b"usr/local/bin/vpu_decode_test",
            b"libTb376fcVpuVTBridge",
        ):
            with self.subTest(leak=leak):
                with self.assertRaises(SystemExit):
                    pack.validate_packed_boot_img(clean_img + leak, p_toml, is_prod=True, watchdog=240)


if __name__ == "__main__":
    unittest.main()
