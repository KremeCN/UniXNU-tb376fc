#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Unit tests for tools/pack.py policy/header gates and tools/codesign4k.py verification."""
from __future__ import annotations

import fnmatch
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import tomllib
import unittest
from unittest import mock

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = REPO_ROOT / "tools"
for extra_dir in (TOOLS_DIR, TOOLS_DIR / "perf", REPO_ROOT / "drivers/camera/extension"):
    if str(extra_dir) not in sys.path:
        sys.path.insert(0, str(extra_dir))

import build as tb_build  # noqa: E402
import build_gpu_addon  # noqa: E402
import codesign4k  # noqa: E402
import gen_camera_isp_metallib  # noqa: E402
import pack  # noqa: E402
import usb_perf_client  # noqa: E402


def _make_minimal_macho64(text_payload: bytes, linkedit_payload: bytes = b"LINKEDIT\x00" * 4) -> bytes:
    """Construct a minimal valid 64-bit arm64e Mach-O with __TEXT and __LINKEDIT segments."""
    page = 16384
    text_seg_size = 72 + 80  # 1 segment + 1 section_64
    linkedit_seg_size = 72
    sizeofcmds = text_seg_size + linkedit_seg_size
    sect_off = 0x1000  # generous headerpad for LC_CODE_SIGNATURE
    assert 32 + sizeofcmds + 64 <= sect_off

    text_file_size = max(page, (sect_off + len(text_payload) + page - 1) // page * page)
    linkedit_off = text_file_size
    linkedit_sz = len(linkedit_payload)
    linkedit_vmsz = (linkedit_sz + page - 1) // page * page

    buf = bytearray(linkedit_off + linkedit_sz)
    # mach_header_64: magic, cputype(ARM64), cpusubtype(ARM64E), filetype(MH_EXECUTE=2), ncmds, sizeofcmds, flags, reserved
    struct.pack_into("<8I", buf, 0, codesign4k.MH_MAGIC_64, 0x0100000C, 0x80000002, 2, 2, sizeofcmds, 0, 0)

    # LC_SEGMENT_64 __TEXT + __text section
    off = 32
    struct.pack_into(
        "<II16s4Q4I",
        buf,
        off,
        codesign4k.LC_SEGMENT_64,
        text_seg_size,
        b"__TEXT".ljust(16, b"\x00"),
        0x100000000,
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
        0x100000000 + sect_off,
        len(text_payload),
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

    # LC_SEGMENT_64 __LINKEDIT
    struct.pack_into(
        "<II16s4Q4I",
        buf,
        off,
        codesign4k.LC_SEGMENT_64,
        linkedit_seg_size,
        b"__LINKEDIT".ljust(16, b"\x00"),
        0x100000000 + text_file_size,
        linkedit_vmsz,
        linkedit_off,
        linkedit_sz,
        1,
        1,
        0,
        0,
    )

    buf[sect_off : sect_off + len(text_payload)] = text_payload
    buf[linkedit_off : linkedit_off + linkedit_sz] = linkedit_payload
    return bytes(buf)


class PackBootArgGateTests(unittest.TestCase):
    def test_valid_verify_and_prod_modes(self) -> None:
        v_args, v_gate = pack.build_and_validate_boot_args("verify", 240, [], True)
        self.assertEqual(v_gate, "STRICT_SILENT_PASS")
        self.assertIn("tb376fc-audio-hw-mute=1", v_args)
        self.assertIn("tb376fc-loop-timeout=240", v_args)
        self.assertIn("tb376fc-usb-dbg=1", v_args)
        self.assertIn("tb376fc-standby-log=1", v_args)
        self.assertIn("tb376fc-usb-ncm=1", v_args)

        p_args, p_gate = pack.build_and_validate_boot_args("prod", 240, [], True)
        self.assertEqual(p_gate, "PROD_CLEAN_NO_CHIME")
        self.assertNotIn("tb376fc-audio-hw-mute=1", p_args)
        self.assertNotIn("tb376fc-loop-timeout=240", p_args)
        self.assertNotIn("tb376fc-usb-dbg=1", p_args)
        self.assertNotIn("tb376fc-standby-log=1", p_args)
        self.assertIn("tb376fc-usb-ncm=1", p_args)

        p_toml = pack.render_unixnu_toml(" ".join(p_args), 0, "none")
        pack.validate_packed_boot_img(b"\x00" * 64 + p_toml.encode("utf-8"), p_toml, is_prod=True, watchdog=240)

        v_toml = pack.render_unixnu_toml(" ".join(v_args), 2, "auto")
        pack.validate_packed_boot_img(b"\x00" * 64 + v_toml.encode("utf-8"), v_toml, is_prod=False, watchdog=240)

    def test_reject_whitespace_and_quote_injection_in_extra(self) -> None:
        bad_extras = [
            ["tb376fc-foo=1 tb376fc-audio-chime"],
            ["tb376fc-foo=1 tb376fc-s2idle-test=1"],
            ["tb376fc-foo=1\ttb376fc-audio=2"],
            ['tb376fc-foo="1"'],
            ["tb376fc-foo=1\\2"],
            ["=1"],
            [""],
        ]
        for extra in bad_extras:
            for mode in ("verify", "prod"):
                with self.subTest(mode=mode, extra=extra):
                    with self.assertRaises(SystemExit):
                        pack.build_and_validate_boot_args(mode, 240, extra, True)

    def test_reject_hex_octal_signed_and_bare_audio_bypasses(self) -> None:
        bypass_extras = [
            ["tb376fc-audio=2"],
            ["tb376fc-audio=0x2"],
            ["tb376fc-audio=0X2"],
            ["tb376fc-audio=02"],
            ["tb376fc-audio=+2"],
            ["tb376fc-audio=0b10"],
            ["tb376fc-audio=abc"],
            ["tb376fc-audio-chime"],
            ["tb376fc-audio-chime=1"],
            ["tb376fc-audio-chime=0x1"],
            ["tb376fc-audio-chime=01"],
            ["tb376fc-audio-chime=+1"],
            ["tb376fc-audio-chime=yes"],
        ]
        for extra in bypass_extras:
            for mode in ("verify", "prod"):
                with self.subTest(mode=mode, extra=extra):
                    with self.assertRaises(SystemExit):
                        pack.build_and_validate_boot_args(mode, 240, extra, True)

        # Verify mode must also reject hex/octal attempts to disable hw-mute
        for mute_bypass in (["tb376fc-audio-hw-mute=0"], ["tb376fc-audio-hw-mute=0x0"], ["tb376fc-audio-hw-mute=00"], ["tb376fc-audio-hw-mute="]):
            with self.subTest(mute_bypass=mute_bypass):
                with self.assertRaises(SystemExit):
                    pack.build_and_validate_boot_args("verify", 240, mute_bypass, True)

    def test_reject_valueless_forbidden_keys_in_prod_post_pack(self) -> None:
        p_args, _ = pack.build_and_validate_boot_args("prod", 240, [], True)
        for bad_tok in (
            "tb376fc-s2idle-test",
            "tb376fc-audio-hw-mute",
            "tb376fc-audio-chime",
            "tb376fc-audio=0x2",
            "tb376fc-audio=02",
            "tb376fc-bench-vm",
            "tb376fc-usb-dbg",
            "tb376fc-usb-dbg=1",
            "tb376fc-standby-log",
            "tb376fc-standby-log=1",
        ):
            with self.subTest(bad_tok=bad_tok):
                tampered_args = " ".join([*p_args, bad_tok])
                toml_txt = pack.render_unixnu_toml(tampered_args, 0, "none")
                fake_img = toml_txt.encode("utf-8")
                with self.assertRaises(SystemExit):
                    pack.validate_packed_boot_img(fake_img, toml_txt, is_prod=True, watchdog=240)

    def test_xnu_overlay_include_shadow_resolution(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tb376fc-inc-test-") as td:
            root = Path(td)
            orig_xnu = root / "orig_xnu"
            work_xnu = root / "work_xnu"
            (orig_xnu / "bsd").mkdir(parents=True)
            (orig_xnu / "osfmk").mkdir(parents=True)
            (orig_xnu / "EXTERNAL_HEADERS").mkdir(parents=True)
            (work_xnu / "bsd").mkdir(parents=True)
            (work_xnu / "osfmk").mkdir(parents=True)

            self.assertEqual(
                pack._work_xnu_overlay_include(str(orig_xnu / "bsd"), work_xnu, orig_xnu),
                work_xnu / "bsd",
            )
            self.assertEqual(
                pack._work_xnu_overlay_include(str(root / "ios-obj/EXPORT_HDRS/osfmk"), work_xnu, orig_xnu),
                work_xnu / "osfmk",
            )
            # Untouched subdir must NOT be prepended
            self.assertIsNone(
                pack._work_xnu_overlay_include(str(orig_xnu / "EXTERNAL_HEADERS"), work_xnu, orig_xnu)
            )

    def test_fp_simd_regex_catches_unaligned_ldur_stur_and_passes_gpr(self) -> None:
        for bad in (
            "ldur q0, [x0, #-16]",
            "stur d1, [x1, #8]",
            "ldnp q2, q3, [x2]",
            "stnp s4, s5, [x3]",
            "fmov d0, x0",
            "ld1r { v0.4s }, [x0]",
        ):
            with self.subTest(bad=bad):
                self.assertIsNotNone(pack.FP_SIMD_RE.search(bad))
        for ok in (
            "ldur x0, [x1, #-16]",
            "stur w2, [x3, #4]",
            "and x0, x0, #0xb0",
            "orr w8, w8, #0xd0",
            "ldp x29, x30, [sp], #16",
        ):
            with self.subTest(ok=ok):
                cleaned = pack.re.sub(r"0x[0-9a-fA-F]+|<[^>]*>|//.*$", "", ok)
                self.assertIsNone(pack.FP_SIMD_RE.search(cleaned))

    def test_prod_forbids_diag_and_bt_target_keys_and_redacts_report(self) -> None:
        fake_mac = ":".join(("02", "11", "22", "33", "44", "55"))
        for bad_tok in (
            "tb376fc-apps-diag=1",
            "tb376fc-bt-tag28=1",
            "tb376fc-usb-dbg=1",
            "tb376fc-usb-dbg-probe=1",
            "usb-dbg=1",
            "tb376fc-standby-log=1",
            "standby-log=1",
            f"tb376fc-bt-target-mac={fake_mac}",
            "tb376fc-bt-target-name=TestPeer",
        ):
            with self.subTest(bad_tok=bad_tok):
                with self.assertRaises(SystemExit):
                    pack.build_and_validate_boot_args("prod", 240, [bad_tok], True)

        redacted = pack._redact_boot_args_for_report(
            f"tb376fc-wifi-psk=secret123 tb376fc-bt-target-mac={fake_mac} serial=0"
        )
        self.assertIn("tb376fc-wifi-psk=<REDACTED>", redacted)
        self.assertIn("tb376fc-bt-target-mac=<REDACTED>", redacted)
        self.assertNotIn("secret123", redacted)
        self.assertNotIn(fake_mac, redacted)

    def test_compiler_argv0_substitution_honors_llvm_override(self) -> None:
        clang = Path("/custom/llvm/bin/clang")
        clangxx = Path("/custom/llvm/bin/clang++")
        for fn in (pack._substitute_compiler_argv0, build_gpu_addon._substitute_compiler_argv0):
            self.assertEqual(fn("/stale/path/clang", clang, clangxx), str(clang))
            self.assertEqual(fn("/stale/path/clang++", clang, clangxx), str(clangxx))
            self.assertEqual(fn("clang++", clang, clangxx), str(clangxx))
            self.assertEqual(fn("cc", clang, clangxx), str(clang))

    def test_build_shallow_xnu_obj_dir_raises_build_error(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tb376fc-sh-") as td:
            root = Path(td)
            cpo = root / "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json"
            cpo.parent.mkdir(parents=True)
            cpo.write_text("{}", encoding="utf-8")
            with mock.patch.object(Path, "resolve", return_value=Path("/tmp/xnu-obj")):
                with self.assertRaises(tb_build.BuildError):
                    tb_build.discover_xnu_context(root, root)

    def test_camera_metallib_cross_llvm_and_tamper_rejection(self) -> None:
        hdr_path = REPO_ROOT / "drivers/camera/extension/Tb376fcCameraIspMetallibData.h"
        existing_text = hdr_path.read_text(encoding="utf-8")
        mtlb = gen_camera_isp_metallib.parse_header_metallib(existing_text)
        meta = gen_camera_isp_metallib.validate_metallib_v28(mtlb)
        self.assertEqual(meta["metallib_bytes"], len(mtlb))

        # Flipping 1 byte inside wrapped bitcode must fail MTLB HASH validation
        tampered = bytearray(mtlb)
        tampered[-1] ^= 0x01
        with self.assertRaisesRegex(ValueError, "HASH"):
            gen_camera_isp_metallib.validate_metallib_v28(bytes(tampered))

        # Simulate older host LLVM (18.1.3 < committed 23.1.5) where generated bytes differ
        # and llvm-dis succeeds on freshly assembled bitcode (1st call) but cannot parse the
        # newer committed bitcode (2nd call): --check passes structurally, --strict-bytes rejects.
        generated_text, info = gen_camera_isp_metallib.build_camera_isp_metallib_header_text()
        fake_info = dict(info)
        fake_info["llvm_version"] = (18, 1, 3)
        orig_dis = gen_camera_isp_metallib._disassemble_bc
        calls = [0]

        def _older_llvm_dis(llvm_dis: Path, raw_bc: bytes) -> tuple[bool, str]:
            calls[0] += 1
            if calls[0] == 2:
                return False, "error: Invalid record (newer LLVM bitcode)"
            return orig_dis(llvm_dis, raw_bc)

        with mock.patch.object(gen_camera_isp_metallib, "_disassemble_bc", side_effect=_older_llvm_dis):
            ok_cross, detail = gen_camera_isp_metallib.verify_existing_header(
                existing_text, generated_text + "\n", fake_info, strict_bytes=False
            )
            self.assertTrue(ok_cross, detail)
            self.assertIn("18.1.3", detail)

            ok_strict, _ = gen_camera_isp_metallib.verify_existing_header(
                existing_text, generated_text + "\n", fake_info, strict_bytes=True
            )
            self.assertFalse(ok_strict)

        # When both disassemble cleanly (same/newer host LLVM), canonical IR drift MUST fail
        calls[0] = 0

        def _drifted_ir_dis(llvm_dis: Path, raw_bc: bytes) -> tuple[bool, str]:
            calls[0] += 1
            ok, ir = orig_dis(llvm_dis, raw_bc)
            if calls[0] == 2:
                return ok, ir + "\n; semantic drift\n"
            return ok, ir

        with mock.patch.object(gen_camera_isp_metallib, "_disassemble_bc", side_effect=_drifted_ir_dis):
            ok_drift, drift_msg = gen_camera_isp_metallib.verify_existing_header(
                existing_text, generated_text + "\n", info, strict_bytes=False
            )
            self.assertFalse(ok_drift)
            self.assertIn("canonical IR mismatch", drift_msg)

    def test_usb_perf_client_auto_falls_back_on_nobackend_error(self) -> None:
        class NoBackendError(ValueError):
            pass

        sentinel = object()
        with (
            mock.patch.object(usb_perf_client, "PyUsbTransport", side_effect=NoBackendError("No backend available")),
            mock.patch.object(usb_perf_client, "LinuxUsbfsTransport", return_value=sentinel) as usbfs_mock,
        ):
            got = usb_perf_client.open_live_transport("auto")
            self.assertIs(got, sentinel)
            usbfs_mock.assert_called_once()

        with mock.patch.object(usb_perf_client, "PyUsbTransport", side_effect=ValueError("unrelated")):
            with self.assertRaisesRegex(ValueError, "unrelated"):
                usb_perf_client.open_live_transport("auto")


class Codesign4kVerificationTests(unittest.TestCase):
    def test_sign_and_verify_with_and_without_entitlements(self) -> None:
        ent = {
            "com.apple.private.security.no-sandbox": True,
            "com.apple.security.iokit-user-client-class": ["Tb376fcCameraUserClient"],
        }
        with tempfile.TemporaryDirectory(prefix="tb376fc-cs4k-test-") as td:
            p1 = Path(td) / "plain.bin"
            p1.write_bytes(_make_minimal_macho64(b"\x1f\x20\x03\xd5" * 1500))
            cd1 = codesign4k.sign_macho_4k(p1, "org.tb376fc.test.plain", None)
            meta1 = codesign4k.verify_macho_4k_signature(p1)
            self.assertEqual(meta1["cdhash"], cd1)
            self.assertEqual(meta1["n_special_slots"], 0)

            p2 = Path(td) / "ent.bin"
            p2.write_bytes(_make_minimal_macho64(b"\x1f\x20\x03\xd5" * 1500))
            cd2 = codesign4k.sign_macho_4k(p2, "org.tb376fc.test.ent", ent)
            meta2 = codesign4k.verify_macho_4k_signature(p2)
            self.assertEqual(meta2["cdhash"], cd2)
            self.assertEqual(meta2["n_special_slots"], 7)

    def test_reject_tampered_code_page(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tb376fc-cs4k-tamper-") as td:
            p = Path(td) / "tamper_code.bin"
            p.write_bytes(_make_minimal_macho64(b"\x1f\x20\x03\xd5" * 1500))
            codesign4k.sign_macho_4k(p, "org.tb376fc.test.code", None)
            raw = bytearray(p.read_bytes())
            raw[0x1004] ^= 0x01  # flip 1 bit inside __TEXT,__text page 1
            p.write_bytes(bytes(raw))
            with self.assertRaisesRegex(ValueError, "Code page .* SHA-256 mismatch"):
                codesign4k.verify_macho_4k_signature(p)

    def test_reject_tampered_special_slot_entitlements(self) -> None:
        ent = {"com.apple.private.security.no-sandbox": True}
        with tempfile.TemporaryDirectory(prefix="tb376fc-cs4k-ent-") as td:
            p = Path(td) / "tamper_ent.bin"
            p.write_bytes(_make_minimal_macho64(b"\x1f\x20\x03\xd5" * 1500))
            codesign4k.sign_macho_4k(p, "org.tb376fc.test.ent", ent)
            raw = bytearray(p.read_bytes())
            pos = raw.index(b"no-sandbox")
            raw[pos] ^= 0x01  # corrupt XML entitlement payload in slot 5
            p.write_bytes(bytes(raw))
            with self.assertRaisesRegex(ValueError, "Special slot 5 SHA-256 mismatch"):
                codesign4k.verify_macho_4k_signature(p)

    def test_reject_oob_cd_len_and_bad_ncode(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tb376fc-cs4k-bounds-") as td:
            p = Path(td) / "bad_bounds.bin"
            p.write_bytes(_make_minimal_macho64(b"\x1f\x20\x03\xd5" * 1500))
            codesign4k.sign_macho_4k(p, "org.tb376fc.test.bounds", None)
            orig = p.read_bytes()

            # Locate LC_CODE_SIGNATURE
            ncmds = struct.unpack_from("<I", orig, 16)[0]
            off = 32
            sig_off = 0
            for _ in range(ncmds):
                cmd, cmdsize = struct.unpack_from("<II", orig, off)
                if cmd == codesign4k.LC_CODE_SIGNATURE:
                    sig_off, _ = struct.unpack_from("<II", orig, off + 8)
                    break
                off += cmdsize
            sb_cnt = struct.unpack_from(">I", orig, sig_off + 8)[0]
            self.assertGreaterEqual(sb_cnt, 1)
            cd_boff = struct.unpack_from(">I", orig, sig_off + 12 + 4)[0]

            # 1. Inflate CodeDirectory length past SuperBlob length
            bad1 = bytearray(orig)
            struct.pack_into(">I", bad1, sig_off + cd_boff + 4, 0x100000)
            p.write_bytes(bytes(bad1))
            with self.assertRaisesRegex(ValueError, "out of bounds"):
                codesign4k.verify_macho_4k_signature(p)

            # 2. Corrupt nCodeSlots
            bad2 = bytearray(orig)
            struct.pack_into(">I", bad2, sig_off + cd_boff + 28, 1)
            p.write_bytes(bytes(bad2))
            with self.assertRaisesRegex(ValueError, "Unexpected CodeDirectory format"):
                codesign4k.verify_macho_4k_signature(p)

    def test_sign_placeholder_and_reject_invalid_code_signature_offsets(self) -> None:
        with tempfile.TemporaryDirectory(prefix="tb376fc-cs4k-placeholder-") as td:
            # 1. Zeroed placeholder LC_CODE_SIGNATURE (dataoff=0, datasize=0) must sign cleanly
            raw = bytearray(_make_minimal_macho64(b"\x1f\x20\x03\xd5" * 16))
            ncmds, sizeofcmds = struct.unpack_from("<II", raw, 16)
            struct.pack_into("<II", raw, 16, ncmds + 1, sizeofcmds + 16)
            struct.pack_into("<IIII", raw, 32 + sizeofcmds, codesign4k.LC_CODE_SIGNATURE, 16, 0, 0)
            p_ok = Path(td) / "placeholder.bin"
            p_ok.write_bytes(bytes(raw))
            cd = codesign4k.sign_macho_4k(p_ok, "org.tb376fc.test.placeholder", None)
            meta = codesign4k.verify_macho_4k_signature(p_ok)
            self.assertEqual(meta["cdhash"], cd)

            # 2. Corrupt LC_CODE_SIGNATURE (dataoff=0, datasize=64) must fail closed
            bad_zero = bytearray(raw)
            struct.pack_into("<IIII", bad_zero, 32 + sizeofcmds, codesign4k.LC_CODE_SIGNATURE, 16, 0, 64)
            p_bad0 = Path(td) / "bad_zero.bin"
            p_bad0.write_bytes(bytes(bad_zero))
            with self.assertRaisesRegex(ValueError, "dataoff=0"):
                codesign4k.sign_macho_4k(p_bad0, "org.tb376fc.test.bad0", None)

            # 3. LC_CODE_SIGNATURE pointing before __LINKEDIT must fail closed
            bad_off = bytearray(raw)
            struct.pack_into("<IIII", bad_off, 32 + sizeofcmds, codesign4k.LC_CODE_SIGNATURE, 16, 0x100, 64)
            p_badoff = Path(td) / "bad_off.bin"
            p_badoff.write_bytes(bytes(bad_off))
            with self.assertRaisesRegex(ValueError, "invalid existing LC_CODE_SIGNATURE"):
                codesign4k.sign_macho_4k(p_badoff, "org.tb376fc.test.badoff", None)


class Format2MetadataTests(unittest.TestCase):
    REQUIRED_BASE_AREAS = {
        "configuration",
        "firmware",
        "cpu",
        "memory",
        "storage",
        "display",
        "input",
        "gpu",
        "network",
        "audio",
        "power",
        "packaging",
        "diagnostics",
    }
    VALID_STATES = {
        "planned",
        "implemented",
        "host-verified",
        "device-verified",
        "not-applicable",
    }
    ARG_RE = re.compile(r"[A-Za-z0-9_.\-]+(=[A-Za-z0-9_.,/\-:=]+)?")

    def test_board_toml_and_prod_kernel_args_parity(self) -> None:
        board = tomllib.loads((REPO_ROOT / "board.toml").read_text(encoding="utf-8"))
        self.assertEqual(board["schema_version"], 2)
        self.assertEqual(board["board"]["name"], "tb376fc")
        self.assertEqual(board["board"]["soc"], "SM8735P")
        self.assertEqual(board["board"]["soc_source"], "sm8735")
        self.assertEqual(board["board"]["os_profile"], "ipados-27.0.1-24A446")

        kernel = board["kernel"]
        self.assertEqual(kernel["defconfig"], "tb376fc_defconfig")
        self.assertTrue((REPO_ROOT / "configs" / kernel["defconfig"]).is_file())
        self.assertEqual(
            kernel["config_fragments"],
            [
                "arch:configs/common.config",
                "soc:configs/sm8735.config",
                "os:configs/ipados.config",
            ],
        )
        self.assertEqual(
            kernel["patch_series"],
            [
                "arch:patches/xnu/series",
                "soc:patches/xnu/series",
                "os:patches/xnu/series",
                "device:patches/xnu/series",
            ],
        )
        self.assertEqual(
            board["package"]["defconfig"]["ipados-27.0.1-24A446"],
            "tb376fc_defconfig",
        )

        payload_args = board["payload"]["kernel_args"]
        self.assertIsInstance(payload_args, list)
        for token in payload_args:
            self.assertRegex(token, self.ARG_RE)
        joined = " ".join(payload_args)
        self.assertLess(len(joined), 1000)

        expected_tokens, audio_gate = pack.build_and_validate_boot_args(
            mode="prod",
            watchdog=-1,
            extra=[],
            persistent_storage=True,
        )
        self.assertEqual(audio_gate, "PROD_CLEAN_NO_CHIME")
        self.assertEqual(payload_args, expected_tokens)
        self.assertEqual(joined, " ".join(expected_tokens))
        self.assertEqual(len(joined.encode("utf-8")), 748)

    def test_feeds_lockfile_defconfig_and_prelink_policy(self) -> None:
        feeds = tomllib.loads((REPO_ROOT / "feeds.toml").read_text(encoding="utf-8"))
        lock = tomllib.loads((REPO_ROOT / "unixnu.lock").read_text(encoding="utf-8"))
        soc_entries = [
            s for s in feeds.get("source", []) if s.get("kind") == "soc" and s.get("name") == "sm8735"
        ]
        self.assertEqual(len(soc_entries), 1)
        soc_commit = soc_entries[0]["commit"]
        self.assertRegex(soc_commit, r"^[0-9a-f]{40}$")
        self.assertEqual(lock["source"]["sm8735"]["commit"], soc_commit)

        defcfg_lines = (REPO_ROOT / "configs/tb376fc_defconfig").read_text(encoding="utf-8").splitlines()
        parsed_keys: set[str] = set()
        for num, raw_line in enumerate(defcfg_lines, 1):
            line = raw_line.strip()
            if re.fullmatch(r"#\s*CONFIG_(\w+) is not set", line):
                continue
            if not line or line.startswith("#"):
                continue
            m = re.fullmatch(r"CONFIG_(\w+)=(.*)", line)
            self.assertIsNotNone(m, f"invalid defconfig line {num}: {line}")
            assert m is not None
            parsed_keys.add(m.group(1))
        self.assertIn("XNU_KERNEL_CHAINED_FIXUPS", parsed_keys)
        self.assertIn("XNU_NATIVE_RAM_BLOCK", parsed_keys)

        board = tomllib.loads((REPO_ROOT / "board.toml").read_text(encoding="utf-8"))
        script_policy = REPO_ROOT / board["kernel"]["prelink"]["regression_policy"]
        tools_policy = REPO_ROOT / "tools/policies/ipados-27.0.1-24A446/prelink-regression.json"
        self.assertTrue(script_policy.is_file())
        self.assertEqual(script_policy.read_bytes(), tools_policy.read_bytes())

    def test_package_sh_dts_and_porting_ownership(self) -> None:
        pkg_sh = REPO_ROOT / "scripts/package.sh"
        self.assertTrue(pkg_sh.is_file())
        self.assertTrue(os.access(pkg_sh, os.X_OK), "scripts/package.sh must be executable")
        subprocess.run(["bash", "-n", str(pkg_sh)], check=True)
        self.assertIn('exec python3 "$ROOT/unixnu" release -D "$DEVICE" "$@"', pkg_sh.read_text(encoding="utf-8"))

        prop_lines = [
            ln.strip()
            for ln in (REPO_ROOT / "proprietary-files.txt").read_text(encoding="utf-8").splitlines()
            if ln.strip() and not ln.lstrip().startswith("#")
        ]
        self.assertEqual(len(prop_lines), 11)
        for entry in prop_lines:
            parts = [p.strip() for p in entry.split("|")]
            self.assertEqual(len(parts), 4)
            self.assertTrue(all(parts))
            if parts[0] == "qsh_sensor_registry.bin":
                self.assertEqual(parts[2], "per-device")
            else:
                self.assertRegex(parts[2], r"^[0-9a-f]{64}$")

        dts = REPO_ROOT / "dts/tb376fc.dts"
        self.assertTrue(dts.is_file())
        soc_dts_dir = REPO_ROOT.parent / "UniXNU-sm8735-common/dts"
        dtc = shutil.which("dtc")
        if dtc and (soc_dts_dir / "sm8735.dtsi").is_file():
            with tempfile.TemporaryDirectory() as td:
                dtb = Path(td) / "hardware.dtb"
                proc = subprocess.run(
                    [dtc, "-I", "dts", "-O", "dtb", "-i", str(soc_dts_dir), "-o", str(dtb), str(dts)],
                    capture_output=True,
                    text=True,
                    check=True,
                )
                self.assertEqual(proc.stderr.strip(), "")
                self.assertGreater(dtb.stat().st_size, 4096)

        board = tomllib.loads((REPO_ROOT / "board.toml").read_text(encoding="utf-8"))
        record = tomllib.loads((REPO_ROOT / "porting.toml").read_text(encoding="utf-8"))
        self.assertEqual(record["schema_version"], 1)
        for key in ("name", "soc", "os_profile"):
            self.assertEqual(record["device"][key], board["board"][key])

        areas = record["area"]
        area_ids = {a["id"] for a in areas}
        self.assertTrue(self.REQUIRED_BASE_AREAS.issubset(area_ids))

        covered_components: set[str] = set()
        for area in areas:
            self.assertIn(area["status"], self.VALID_STATES)
            covered_components.update(area["components"])
            for ev in area["evidence"]:
                ref = ev["reference"]
                if not ref.startswith("https://"):
                    self.assertTrue((REPO_ROOT / ref).is_file(), f"{area['id']} missing evidence file: {ref}")
        self.assertTrue(set(board["components"]["include"]).issubset(covered_components))

        tracked = subprocess.check_output(
            ["git", "-C", str(REPO_ROOT), "ls-files", "--cached", "--others", "--exclude-standard"],
            text=True,
        ).splitlines()
        non_doc = [f for f in tracked if f != "porting.toml" and not f.lower().endswith((".md", ".rst"))]
        unowned = [
            f for f in non_doc if not any(any(fnmatch.fnmatchcase(f, pat) for pat in a["paths"]) for a in areas)
        ]
        self.assertEqual(unowned, [], f"unowned files: {unowned}")


if __name__ == "__main__":
    unittest.main()
