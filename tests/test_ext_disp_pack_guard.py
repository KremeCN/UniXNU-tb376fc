#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Unit tests for prod fail-closed guards on tb376fc-ext-disp-test, bitmask invariants & dispext0 properties."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = REPO_ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import pack  # noqa: E402


class TestExtDispPackGuard(unittest.TestCase):
    def test_ext_disp_test_forbidden_in_prod(self) -> None:
        self.assertIn("tb376fc-ext-disp-test", pack.PROD_FORBIDDEN_TEST_KEYS)
        for tok in pack.DEFAULT_VERIFY_BOOT_ARGS:
            self.assertFalse(
                tok.startswith("tb376fc-ext-disp-test"),
                f"tb376fc-ext-disp-test must stay opt-in, not in DEFAULT_VERIFY_BOOT_ARGS: {tok}",
            )
        with self.assertRaises(SystemExit):
            pack.build_and_validate_boot_args(
                "prod", 0, ["tb376fc-ext-disp-test=1"], True
            )

    def test_ext_disp_test_allowed_in_verify(self) -> None:
        args, _gate = pack.build_and_validate_boot_args(
            "verify", 240, ["tb376fc-ext-disp-test=1"], True
        )
        self.assertIn("tb376fc-ext-disp-test=1", args)

    def test_ui_identity_bitmask_allowed_in_prod(self) -> None:
        self.assertNotIn("tb376fc-ui-identity", pack.PROD_FORBIDDEN_TEST_KEYS)
        for tok in ("tb376fc-ui-identity=0", "tb376fc-ui-identity=0x21"):
            args, _gate = pack.build_and_validate_boot_args("prod", 0, [tok], True)
            self.assertIn(tok, args)

    def test_xnu_patch_and_dp_driver_invariants(self) -> None:
        vfs_patch = (REPO_ROOT / "patches/xnu/0005-vfs-apfs-unencrypted-cprot-and-root-union.patch").read_text(encoding="utf-8")
        exec_patch = (REPO_ROOT / "patches/xnu/0010-bsd-kern-exec-boot-runtime-hooks.patch").read_text(encoding="utf-8")
        hvg_patch = (REPO_ROOT / "patches/xnu/0011-bsd-hvg-sysctl-vmm-mask.patch").read_text(encoding="utf-8")
        iouc_patch = (REPO_ROOT / "patches/xnu/0014-iokit-userclient-bt-prodid-and-sandbox-grant.patch").read_text(encoding="utf-8")
        dp_cpp = (REPO_ROOT / "drivers/display/dp/Tb376fcDpAltMode.cpp").read_text(encoding="utf-8")

        for marker in ('"SpringBoard"', '"Preferences"', '"tb376fc-ui-identity"'):
            self.assertIn(marker, vfs_patch)
            self.assertIn(marker, iouc_patch)

        # Prefix-independence: 0005 and 0014 must NOT include tb376fc_ngpu_stamp.h from 0010
        self.assertNotIn("tb376fc_ngpu_stamp.h", vfs_patch)
        self.assertNotIn("tb376fc_ngpu_stamp.h", iouc_patch)

        # Bitmask gating in 0005 (bit 2 = 0x04), 0010/0011 (bit 3 = 0x08), 0014 (bit 1 = 0x02, bit 4 = 0x10)
        self.assertIn("(ui_mask & 0x04u) == 0u", vfs_patch)
        # 0005 hot-path invariant: cached __BSS boot-arg gates run strictly BEFORE copyinstr()
        self.assertIn("static uint8_t tb376fc_mg_hide_ui_state;", vfs_patch)
        self.assertIn("static uint8_t tb376fc_mg_hide_audio_state;", vfs_patch)
        fn_start = vfs_patch.index("tb376fc_hide_mobilegestalt_for_proc(proc_t p")
        fn_body = vfs_patch[fn_start : fn_start + 1800]
        copy_pos = fn_body.index("copyinstr(")
        self.assertLess(fn_body.index("tb376fc_mg_hide_ui_enabled()"), copy_pos)
        self.assertLess(fn_body.index("tb376fc_mg_hide_audio_enabled()"), copy_pos)
        self.assertLess(fn_body.index("tb376fc_vfs_should_probe_mg_hide("), copy_pos)
        self.assertIn("(uiIdMask & 0x02u) == 0u", iouc_patch)
        self.assertIn("(uiIdMask & 0x10u) != 0u", iouc_patch)
        self.assertIn("TB376FC_UI_ID_BIT_VMM_MASK", exec_patch)
        self.assertIn("tb376fc_ui_identity_resolve_mask", exec_patch)
        self.assertIn("tb376fc_ui_identity_resolve_mask", hvg_patch)
        self.assertIn("tb376fc_hvg_vmm_mask_reason_v3", exec_patch)
        self.assertIn("tb376fc_hvg_vmm_mask_reason_v3", hvg_patch)
        self.assertIn("tb376fc-ext-disp-test", exec_patch)
        self.assertIn("TB376FC-ext-disp-test-active", exec_patch)
        self.assertIn("SBChamoisWindowingEnabled", exec_patch)
        self.assertIn("0xfcu, 0xafu, 0xc1u, 0xefu", iouc_patch)
        self.assertIn("0x4eu, 0x9bu, 0xbfu, 0x98u", iouc_patch)

        # 24A446 QuartzCore Transport["Downstream"]="DP", LegacyManufacturerID,
        # 8192x8192 IOMFBMaxSrcPixels with non-zero MaxSrcRectTotal=67108864
        # (prevents 1200px default clamp on CADisplay.maximumLogicalScale),
        # and default-ON ext-scale-limits (0x21) invariants
        dp_h = (REPO_ROOT / "drivers/display/dp/Tb376fcDpAltMode.h").read_text(encoding="utf-8")
        self.assertIn('(void)extPutString(transport, "Downstream", "DP");', dp_cpp)
        self.assertNotIn('"Downstream", "DisplayPort"', dp_cpp)
        self.assertIn('"LegacyManufacturerID"', dp_cpp)
        self.assertIn("TB376FC_DP_EXT_MAX_SRC_DIM        UINT32_C(8192)", dp_h)
        self.assertIn("TB376FC_DP_EXT_MAX_SRC_RECT_TOTAL UINT32_C(67108864)", dp_h)
        self.assertIn('"MaxSrcBufferWidth", static_cast<uint64_t>(TB376FC_DP_EXT_MAX_SRC_DIM)', dp_cpp)
        self.assertIn('"MaxSrcBufferHeight", static_cast<uint64_t>(TB376FC_DP_EXT_MAX_SRC_DIM)', dp_cpp)
        self.assertIn('"MaxSrcRectWidth", static_cast<uint64_t>(TB376FC_DP_EXT_MAX_SRC_DIM)', dp_cpp)
        self.assertIn('"MaxSrcRectTotal", static_cast<uint64_t>(TB376FC_DP_EXT_MAX_SRC_RECT_TOTAL)', dp_cpp)
        self.assertNotIn('"MaxSrcRectTotal", 0ULL', dp_cpp)
        self.assertIn('(void)extPutNumber(layers, "FullFrameRequired", 1ULL, 32U);', dp_cpp)
        self.assertIn("(TB376FC_DP_UI_ID_BIT_DT_CAPS | TB376FC_DP_UI_ID_BIT_EXT_SCALE_LIMITS)", dp_h)
        self.assertIn("(TB376FC_UI_ID_BIT_DT_CAPS | TB376FC_UI_ID_BIT_EXT_SCALE_LIMITS)", exec_patch)
        self.assertIn("TB376FC_DP_UI_ID_BIT_DT_CAPS", dp_cpp)
        self.assertIn("TB376FC_DP_UI_ID_BIT_EXT_SCALE_LIMITS", dp_cpp)
        self.assertIn("TB376FC_DP_UI_ID_BIT_SOC_GEN", dp_cpp)

        # Userspace backboardd Metal shim enables CA_DISABLE_DISPLAY_SCALING dynamically (zero QuartzCore link)
        metal_shim = (REPO_ROOT / "drivers/gpu/metal/Tb376fcIos27MetalShim.mm").read_text(encoding="utf-8")
        self.assertIn('"backboardd"', metal_shim)
        self.assertIn('"CAGetDebugOptionEnvVariableName"', metal_shim)
        self.assertIn('"CASetDebugOption"', metal_shim)
        self.assertIn('"CA_DISABLE_DISPLAY_SCALING"', metal_shim)
        self.assertNotIn("QuartzCore/QuartzCore.h", metal_shim)


if __name__ == "__main__":
    unittest.main()
