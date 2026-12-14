/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ISO C11 -pedantic ASan+UBSan unit tests for XNU 0005/0010/0011/0014
 * fine-grained `tb376fc-ui-identity=<bitmask>` policy and verify-only fail-closed
 * `tb376fc-ext-disp-test=1` SpringBoard defaults / auto-recovery FSM.
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "tb376fc_ngpu_stamp.h"

static void
test_ui_identity_bitmask_resolver(void)
{
	/* Prod-safe default: omitted boot-arg -> 0x21 (dt-caps | ext-scale-limits ON, opt-in bits OFF) */
	assert(TB376FC_UI_IDENTITY_DEFAULT ==
	    (TB376FC_UI_ID_BIT_DT_CAPS | TB376FC_UI_ID_BIT_EXT_SCALE_LIMITS));
	assert(tb376fc_ui_identity_resolve_mask(false, 0U) == TB376FC_UI_IDENTITY_DEFAULT);
	assert(tb376fc_ui_identity_resolve_mask(false, 0x7FU) == TB376FC_UI_IDENTITY_DEFAULT);
	assert(tb376fc_ui_identity_resolve_mask(false, UINT32_MAX) == TB376FC_UI_IDENTITY_DEFAULT);
	assert((TB376FC_UI_IDENTITY_DEFAULT &
	    (TB376FC_UI_ID_BIT_PRODID | TB376FC_UI_ID_BIT_MG_HIDE |
	    TB376FC_UI_ID_BIT_VMM_MASK | TB376FC_UI_ID_BIT_BB_J820_PRODID |
	    TB376FC_UI_ID_BIT_SOC_GEN)) == 0U);

	/* Explicit 0 -> 0x00 instant kill-switch (disables dt-caps too) */
	assert(tb376fc_ui_identity_resolve_mask(true, 0U) == TB376FC_UI_IDENTITY_OFF);

	/* Individual orthogonal bits */
	assert(tb376fc_ui_identity_resolve_mask(true, TB376FC_UI_ID_BIT_DT_CAPS) == 0x01U);
	assert(tb376fc_ui_identity_resolve_mask(true, TB376FC_UI_ID_BIT_PRODID) == 0x02U);
	assert(tb376fc_ui_identity_resolve_mask(true, TB376FC_UI_ID_BIT_MG_HIDE) == 0x04U);
	assert(tb376fc_ui_identity_resolve_mask(true, TB376FC_UI_ID_BIT_VMM_MASK) == 0x08U);
	assert(tb376fc_ui_identity_resolve_mask(true, TB376FC_UI_ID_BIT_BB_J820_PRODID) == 0x10U);
	assert(tb376fc_ui_identity_resolve_mask(true, TB376FC_UI_ID_BIT_EXT_SCALE_LIMITS) == 0x20U);
	assert(tb376fc_ui_identity_resolve_mask(true, TB376FC_UI_ID_BIT_SOC_GEN) == 0x40U);

	/* Primary A/B candidate combinations */
	assert(tb376fc_ui_identity_resolve_mask(true, 0x21U) ==
	    (TB376FC_UI_ID_BIT_DT_CAPS | TB376FC_UI_ID_BIT_EXT_SCALE_LIMITS));
	assert(tb376fc_ui_identity_resolve_mask(true, 0x23U) ==
	    (TB376FC_UI_ID_BIT_DT_CAPS | TB376FC_UI_ID_BIT_PRODID | TB376FC_UI_ID_BIT_EXT_SCALE_LIMITS));
	assert(tb376fc_ui_identity_resolve_mask(true, 0x27U) ==
	    (TB376FC_UI_ID_BIT_DT_CAPS | TB376FC_UI_ID_BIT_PRODID |
	    TB376FC_UI_ID_BIT_MG_HIDE | TB376FC_UI_ID_BIT_EXT_SCALE_LIMITS));
	assert(tb376fc_ui_identity_resolve_mask(true, 0x7FU) == TB376FC_UI_ID_VALID_MASK);

	/* Reserved high bits masked off cleanly */
	assert(tb376fc_ui_identity_resolve_mask(true, 0x80U) == 0x00U);
	assert(tb376fc_ui_identity_resolve_mask(true, UINT32_MAX) == TB376FC_UI_ID_VALID_MASK);
}

static void
test_hvg_vmm_mask_v3_policy(void)
{
	/* 1. backboardd is ALWAYS masked regardless of ui_mask or backlight flag */
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x00U, 0U, 0U, 0U, "backboardd") ==
	    TB376FC_HVG_VMM_MASK_BACKBOARDD);
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x21U, 0U, 0U, 0U, "backboardd") ==
	    TB376FC_HVG_VMM_MASK_BACKBOARDD);
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x7FU, 1U, 7U, 2U, "backboardd") ==
	    TB376FC_HVG_VMM_MASK_BACKBOARDD);

	/* 2. SpringBoard & Preferences keep hv_vmm_present=1 unless bit 3 (0x08) is explicitly set */
	static const uint32_t kNoVmmMasks[] = {
		0x00U, 0x01U, 0x02U, 0x04U, 0x07U, 0x10U, 0x20U, 0x21U, 0x23U, 0x27U, 0x40U, 0x77U
	};
	for (size_t i = 0U; i < sizeof(kNoVmmMasks) / sizeof(kNoVmmMasks[0]); i++) {
		assert(tb376fc_hvg_vmm_mask_reason_v3(kNoVmmMasks[i], 1U, 7U, 2U, "SpringBoard") ==
		    TB376FC_HVG_VMM_KEEP);
		assert(tb376fc_hvg_vmm_mask_reason_v3(kNoVmmMasks[i], 1U, 7U, 2U, "Preferences") ==
		    TB376FC_HVG_VMM_KEEP);
	}

	/* 3. With bit 3 (0x08) explicitly set, SpringBoard & Preferences are masked */
	static const uint32_t kWithVmmMasks[] = {
		0x08U, 0x09U, 0x0FU, 0x29U, 0x48U, 0x7FU
	};
	for (size_t i = 0U; i < sizeof(kWithVmmMasks) / sizeof(kWithVmmMasks[0]); i++) {
		assert(tb376fc_hvg_vmm_mask_reason_v3(kWithVmmMasks[i], 0U, 0U, 0U, "SpringBoard") ==
		    TB376FC_HVG_VMM_MASK_SPRINGBOARD);
		assert(tb376fc_hvg_vmm_mask_reason_v3(kWithVmmMasks[i], 0U, 0U, 0U, "Preferences") ==
		    TB376FC_HVG_VMM_MASK_PREFERENCES);
	}

	/* 4. Existing daemon policies preserved verbatim */
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x00U, 0U, 0U, 0U, "bluetoothd") == TB376FC_HVG_VMM_KEEP);
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x00U, 1U, 0U, 0U, "bluetoothd") == TB376FC_HVG_VMM_MASK_BLUETOOTHD);
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x00U, 0U, 2U, 0U, "cameracaptured") == TB376FC_HVG_VMM_KEEP);
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x00U, 0U, 3U, 0U, "cameracaptured") == TB376FC_HVG_VMM_MASK_CAMERACAPTURED);
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x00U, 0U, 0U, 1U, "audiomxd") == TB376FC_HVG_VMM_KEEP);
	assert(tb376fc_hvg_vmm_mask_reason_v3(0x00U, 0U, 0U, 2U, "audiomxd") == TB376FC_HVG_VMM_MASK_AUDIOMXD);

	/* 5. Strict process isolation even under full bitmask 0x7F */
	static const char *const kUntouched[] = {
		NULL, "", "launchd", "amfid", "biometrickitd", "watchdogd",
		"MobileGestaltHelper", "coreaudiod", "mediaserverd", "WindowServer",
		"SpringBoardHelper", "PreferencesApp", "PosterBoard", "lsd"
	};
	for (size_t i = 0U; i < sizeof(kUntouched) / sizeof(kUntouched[0]); i++) {
		assert(tb376fc_hvg_vmm_mask_reason_v3(0x7FU, 1U, 7U, 2U, kUntouched[i]) ==
		    TB376FC_HVG_VMM_KEEP);
	}
}

static void
test_mg_hide_and_prodid_policies(void)
{
	/* Default mask (0x01) keeps MG hide OFF and prodid unchanged */
	assert(!tb376fc_ui_identity_should_hide_mg(TB376FC_UI_IDENTITY_DEFAULT, "SpringBoard"));
	assert(!tb376fc_ui_identity_should_hide_mg(TB376FC_UI_IDENTITY_DEFAULT, "Preferences"));
	assert(tb376fc_ui_identity_prodid_kind(TB376FC_UI_IDENTITY_DEFAULT, 1U, "SpringBoard") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(TB376FC_UI_IDENTITY_DEFAULT, 1U, "Preferences") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(TB376FC_UI_IDENTITY_DEFAULT, 0U, "backboardd") == TB376FC_PRODID_KIND_IPADPRO_BCM4378);

	/* MobileGestalt hide for SpringBoard/Preferences gated strictly on bit 2 (0x04) */
	assert(!tb376fc_ui_identity_should_hide_mg(0x00U, "SpringBoard"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x00U, "Preferences"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x21U, "SpringBoard"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x23U, "Preferences"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7BU, "SpringBoard"));
	assert(tb376fc_ui_identity_should_hide_mg(0x04U, "SpringBoard"));
	assert(tb376fc_ui_identity_should_hide_mg(0x04U, "Preferences"));
	assert(tb376fc_ui_identity_should_hide_mg(0x27U, "SpringBoard"));
	assert(tb376fc_ui_identity_should_hide_mg(0x7FU, "Preferences"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, NULL));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, ""));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, "audiomxd"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, "MobileGestaltHelper"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, "biometrickitd"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, "SpringBoardHelper"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, "PreferencesApp"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, "PosterBoard"));
	assert(!tb376fc_ui_identity_should_hide_mg(0x7FU, "Safari"));

	/* product-id synthesis policy (0014) */
	assert(tb376fc_ui_identity_prodid_kind(0x00U, 0U, "bluetoothd") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x00U, 1U, "bluetoothd") == TB376FC_PRODID_KIND_IPADPRO_BCM4378);
	assert(tb376fc_ui_identity_prodid_kind(0x7FU, 1U, "bluetoothd") == TB376FC_PRODID_KIND_IPADPRO_BCM4378);

	/* backboardd keeps LCD iPadPro unless bit 4 (0x10) is set */
	assert(tb376fc_ui_identity_prodid_kind(0x00U, 0U, "backboardd") == TB376FC_PRODID_KIND_IPADPRO_BCM4378);
	assert(tb376fc_ui_identity_prodid_kind(0x21U, 0U, "backboardd") == TB376FC_PRODID_KIND_IPADPRO_BCM4378);
	assert(tb376fc_ui_identity_prodid_kind(0x0FU, 0U, "backboardd") == TB376FC_PRODID_KIND_IPADPRO_BCM4378);
	assert(tb376fc_ui_identity_prodid_kind(0x10U, 0U, "backboardd") == TB376FC_PRODID_KIND_J820AP);
	assert(tb376fc_ui_identity_prodid_kind(0x31U, 0U, "backboardd") == TB376FC_PRODID_KIND_J820AP);

	/* SpringBoard & Preferences get J820AP product-id strictly when bit 1 (0x02) is set */
	assert(tb376fc_ui_identity_prodid_kind(0x00U, 1U, "SpringBoard") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x00U, 1U, "Preferences") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x21U, 1U, "SpringBoard") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x7DU, 1U, "Preferences") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x02U, 0U, "SpringBoard") == TB376FC_PRODID_KIND_J820AP);
	assert(tb376fc_ui_identity_prodid_kind(0x02U, 0U, "Preferences") == TB376FC_PRODID_KIND_J820AP);
	assert(tb376fc_ui_identity_prodid_kind(0x23U, 0U, "SpringBoard") == TB376FC_PRODID_KIND_J820AP);

	/* Never synthesize product-id for audiomxd / biometrickitd / MobileGestaltHelper / NULL */
	assert(tb376fc_ui_identity_prodid_kind(0x7FU, 1U, "audiomxd") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x7FU, 1U, "coreaudiod") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x7FU, 1U, "biometrickitd") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x7FU, 1U, "MobileGestaltHelper") == TB376FC_PRODID_KIND_NONE);
	assert(tb376fc_ui_identity_prodid_kind(0x7FU, 1U, NULL) == TB376FC_PRODID_KIND_NONE);
}

static void
test_ext_disp_test_and_recovery_fsm(void)
{
	/* Strictly fail-closed resolver */
	assert(tb376fc_ext_disp_test_resolve_mode(false, 0U) == TB376FC_EXT_DISP_TEST_OFF);
	assert(tb376fc_ext_disp_test_resolve_mode(false, 1U) == TB376FC_EXT_DISP_TEST_OFF);
	assert(tb376fc_ext_disp_test_resolve_mode(true, 0U) == TB376FC_EXT_DISP_TEST_OFF);
	assert(tb376fc_ext_disp_test_resolve_mode(true, 2U) == TB376FC_EXT_DISP_TEST_OFF);
	assert(tb376fc_ext_disp_test_resolve_mode(true, UINT32_MAX) == TB376FC_EXT_DISP_TEST_OFF);
	assert(tb376fc_ext_disp_test_resolve_mode(true, 1U) == TB376FC_EXT_DISP_TEST_ON);

	/* Normal prod boot: first boot writes clean 4-key plist; subsequent boots skip */
	assert(tb376fc_decide_sb_prefs_action(1U, 0U, 0U, false, false) == TB376FC_SB_PREFS_WRITE_PROD_CLEAN);
	assert(tb376fc_decide_sb_prefs_action(1U, 0U, 0U, true, false) == TB376FC_SB_PREFS_SKIP);
	assert(tb376fc_decide_sb_prefs_action(0U, 0U, 0U, false, false) == TB376FC_SB_PREFS_SKIP);
	assert(tb376fc_decide_sb_prefs_action(1U, 1U, 0U, true, false) == TB376FC_SB_PREFS_WRITE_PROD_CLEAN);

	/* Verify-only ext-disp-test=1 always writes ext-test plist regardless of markers */
	assert(tb376fc_decide_sb_prefs_action(1U, 0U, 1U, true, false) == TB376FC_SB_PREFS_WRITE_EXT_TEST);
	assert(tb376fc_decide_sb_prefs_action(0U, 0U, 1U, true, true) == TB376FC_SB_PREFS_WRITE_EXT_TEST);

	/* Next normal/prod boot after ext-disp-test=1 MUST auto-recover clean 4-key plist! */
	assert(tb376fc_decide_sb_prefs_action(1U, 0U, 0U, true, true) == TB376FC_SB_PREFS_WRITE_PROD_CLEAN);
	assert(tb376fc_decide_sb_prefs_action(0U, 0U, 0U, true, true) == TB376FC_SB_PREFS_WRITE_PROD_CLEAN);
	assert(tb376fc_decide_sb_prefs_action(0U, 0U, 0U, false, true) == TB376FC_SB_PREFS_WRITE_PROD_CLEAN);
}

int
main(void)
{
	test_ui_identity_bitmask_resolver();
	test_hvg_vmm_mask_v3_policy();
	test_mg_hide_and_prodid_policies();
	test_ext_disp_test_and_recovery_fsm();
	printf("test_ui_identity_and_ext_disp: ALL PASS\n");
	return 0;
}
