/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ISO C11 ASan+UBSan unit test for `tb376fc_ngpu_stamp.h` warm-boot
 * LaunchServices `.csstore` refresh policy, `/Applications` + `tb376fc-cam`
 * manifest stamp formatting/parsing/matching, deterministic name sorting,
 * and `.csstore` integrity validation.
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "tb376fc_ngpu_stamp.h"
#include "tb376fc_apps_onevol.h"

static void
fill_pattern_sha(uint8_t out[TB376FC_NGPU_SHA256_BYTES], uint8_t seed)
{
	size_t i;
	for (i = 0U; i < TB376FC_NGPU_SHA256_BYTES; i++) {
		out[i] = (uint8_t)((seed + (uint8_t)(i * 7U)) ^ (uint8_t)(i + 0x5AU));
	}
}

static void
test_legacy_warm_ls_compat(void)
{
	Tb376fcWarmLsDecision d;

	/* Default (boot-arg omitted) ALWAYS stays refresh_ls=true, write_onevol_marker=false */
	d = tb376fc_decide_warm_ls_refresh(true, true, false, false, 0U);
	assert(d.refresh_ls && !d.write_onevol_marker);

	d = tb376fc_decide_warm_ls_refresh(false, false, true, false, 0U);
	assert(d.refresh_ls && !d.write_onevol_marker);

	/* Explicit =0 skips, explicit !=0 forces refresh */
	d = tb376fc_decide_warm_ls_refresh(true, true, false, true, 0U);
	assert(!d.refresh_ls && !d.write_onevol_marker);

	d = tb376fc_decide_warm_ls_refresh(true, true, false, true, 1U);
	assert(d.refresh_ls && !d.write_onevol_marker);

	d = tb376fc_decide_warm_ls_refresh(true, true, false, true, 2U);
	assert(d.refresh_ls && !d.write_onevol_marker);
}

static void
test_manifest_format_parse_match(void)
{
	uint8_t sha[TB376FC_NGPU_SHA256_BYTES];
	uint8_t sha_mut[TB376FC_NGPU_SHA256_BYTES];
	char buf[TB376FC_WARM_LS_MANIFEST_MAX_BYTES];
	Tb376fcWarmLsManifestParsed parsed;
	size_t len;
	size_t i;

	fill_pattern_sha(sha, 0x11U);
	const uint32_t flags = TB376FC_WARM_LS_FLAG_SYSAPPS_FILTER |
	                       TB376FC_WARM_LS_FLAG_HIDE_DOCK |
	                       TB376FC_WARM_LS_FLAG_HIDE_PH |
	                       TB376FC_WARM_LS_FLAG_ONEVOL;
	const uint32_t fsid0 = 0x2F00376FU;

	/* Reject invalid args / empty /Applications */
	assert(tb376fc_warm_ls_manifest_format(0U, 0U, flags, fsid0, sha, buf, sizeof(buf)) == 0U);
	assert(tb376fc_warm_ls_manifest_format(251U, 0U, flags, fsid0, NULL, buf, sizeof(buf)) == 0U);
	assert(tb376fc_warm_ls_manifest_format(251U, 0U, flags, fsid0, sha, NULL, sizeof(buf)) == 0U);
	assert(tb376fc_warm_ls_manifest_format(251U, 0U, flags, fsid0, sha, buf, 0U) == 0U);
	assert(tb376fc_warm_ls_manifest_format(251U, 0U, flags, fsid0, sha, buf, 32U) == 0U);

	/* Round-trip valid manifest */
	len = tb376fc_warm_ls_manifest_format(251U, 3U, flags, fsid0, sha, buf, sizeof(buf));
	assert(len > 80U && len <= TB376FC_WARM_LS_MANIFEST_MAX_BYTES);
	assert(buf[len - 1U] == '\n');

	assert(tb376fc_warm_ls_manifest_parse((const uint8_t *)buf, len, &parsed));
	assert(parsed.app_count == 251U);
	assert(parsed.cam_mode == 3U);
	assert(parsed.flags_mask == flags);
	assert(parsed.apps_fsid0 == fsid0);
	assert(memcmp(parsed.sha256, sha, sizeof(sha)) == 0);

	assert(tb376fc_warm_ls_manifest_matches(
	    (const uint8_t *)buf, len, 251U, 3U, flags, fsid0, sha));

	/* Single-field mutations MUST fail match */
	assert(!tb376fc_warm_ls_manifest_matches(
	    (const uint8_t *)buf, len, 252U, 3U, flags, fsid0, sha)); /* Camera.app added */
	assert(!tb376fc_warm_ls_manifest_matches(
	    (const uint8_t *)buf, len, 251U, 0U, flags, fsid0, sha)); /* tb376fc-cam changed */
	assert(!tb376fc_warm_ls_manifest_matches(
	    (const uint8_t *)buf, len, 251U, 3U, flags ^ TB376FC_WARM_LS_FLAG_WP_UNHIDE, fsid0, sha));
	assert(!tb376fc_warm_ls_manifest_matches(
	    (const uint8_t *)buf, len, 251U, 3U, flags, 0x01000001U, sha)); /* fsid changed */

	/* Single-bit SHA-256 mutation at every byte MUST fail match */
	for (i = 0U; i < TB376FC_NGPU_SHA256_BYTES; i++) {
		memcpy(sha_mut, sha, sizeof(sha));
		sha_mut[i] ^= 0x01U;
		assert(!tb376fc_warm_ls_manifest_matches(
		    (const uint8_t *)buf, len, 251U, 3U, flags, fsid0, sha_mut));
	}

	/* Strict parser rejections: truncation, trailing garbage, uppercase hex, leading zeros, missing NL */
	assert(!tb376fc_warm_ls_manifest_parse(NULL, len, &parsed));
	assert(!tb376fc_warm_ls_manifest_parse((const uint8_t *)buf, 0U, &parsed));
	assert(!tb376fc_warm_ls_manifest_parse((const uint8_t *)buf, len - 1U, &parsed));
	assert(!tb376fc_warm_ls_manifest_parse((const uint8_t *)buf, TB376FC_WARM_LS_MANIFEST_MAX_BYTES + 1U, &parsed));

	{
		char bad[TB376FC_WARM_LS_MANIFEST_MAX_BYTES + 4U];
		memcpy(bad, buf, len);
		bad[len - 1U] = ' ';
		assert(!tb376fc_warm_ls_manifest_parse((const uint8_t *)bad, len, &parsed));

		memcpy(bad, buf, len);
		bad[len] = 'x';
		assert(!tb376fc_warm_ls_manifest_parse((const uint8_t *)bad, len + 1U, &parsed));

		/* Uppercase hex digit rejected */
		memcpy(bad, buf, len);
		for (i = len - 65U; i < len - 1U; i++) {
			if (bad[i] >= 'a' && bad[i] <= 'f') {
				bad[i] = (char)(bad[i] - 'a' + 'A');
				break;
			}
		}
		assert(!tb376fc_warm_ls_manifest_parse((const uint8_t *)bad, len, &parsed));
	}

	{
		static const char k_lead_zero[] =
		    "appsls v1 count=0251 cam=0 flags=1 fsid=1 sha256="
		    "0000000000000000000000000000000000000000000000000000000000000000\n";
		assert(!tb376fc_warm_ls_manifest_parse(
		    (const uint8_t *)k_lead_zero, sizeof(k_lead_zero) - 1U, &parsed));

		static const char k_zero_cnt[] =
		    "appsls v1 count=0 cam=0 flags=1 fsid=1 sha256="
		    "0000000000000000000000000000000000000000000000000000000000000000\n";
		assert(!tb376fc_warm_ls_manifest_parse(
		    (const uint8_t *)k_zero_cnt, sizeof(k_zero_cnt) - 1U, &parsed));

		static const char k_overflow_cnt[] =
		    "appsls v1 count=4294967296 cam=0 flags=1 fsid=1 sha256="
		    "0000000000000000000000000000000000000000000000000000000000000000\n";
		assert(!tb376fc_warm_ls_manifest_parse(
		    (const uint8_t *)k_overflow_cnt, sizeof(k_overflow_cnt) - 1U, &parsed));
	}
}

static void
test_deterministic_name_sort(void)
{
	static const char * const k_order_a[] = {
		"Weather.app", "SpringBoard.app", "Calculator.app",
		"Maps.app", "Camera.app", "Files.app", "Preferences.app"
	};
	static const char * const k_order_b[] = {
		"Preferences.app", "Files.app", "Camera.app",
		"Maps.app", "Calculator.app", "SpringBoard.app", "Weather.app"
	};
	static const char * const k_expected[] = {
		"Calculator.app", "Camera.app", "Files.app",
		"Maps.app", "Preferences.app", "SpringBoard.app", "Weather.app"
	};
	char buf_a[7U * 32U];
	char buf_b[7U * 32U];
	size_t i;

	memset(buf_a, 0, sizeof(buf_a));
	memset(buf_b, 0, sizeof(buf_b));
	for (i = 0U; i < 7U; i++) {
		memcpy(buf_a + i * 32U, k_order_a[i], strlen(k_order_a[i]) + 1U);
		memcpy(buf_b + i * 32U, k_order_b[i], strlen(k_order_b[i]) + 1U);
	}

	tb376fc_warm_ls_sort_names(buf_a, 7U, 32U);
	tb376fc_warm_ls_sort_names(buf_b, 7U, 32U);

	assert(memcmp(buf_a, buf_b, sizeof(buf_a)) == 0);
	for (i = 0U; i < 7U; i++) {
		assert(strcmp(buf_a + i * 32U, k_expected[i]) == 0);
	}

	/* Edge cases: NULL, count < 2, stride < 2 must be safe no-ops */
	tb376fc_warm_ls_sort_names(NULL, 5U, 32U);
	tb376fc_warm_ls_sort_names(buf_a, 0U, 32U);
	tb376fc_warm_ls_sort_names(buf_a, 1U, 32U);
	tb376fc_warm_ls_sort_names(buf_a, 7U, 1U);
}

static void
test_csstore_validation(void)
{
	const uint8_t valid_hdr[16] = {
		0x6CU, 0x73U, 0x64U, 0x62U, 0x00U, 0x01U, 0x00U, 0x00U,
		0x42U, 0x00U, 0x10U, 0x00U, 0xDEU, 0xADU, 0xC0U, 0xDEU
	};
	const uint8_t zero_hdr[16] = { 0U };
	uint8_t ff_hdr[16];
	memset(ff_hdr, 0xFF, sizeof(ff_hdr));

	assert(tb376fc_warm_ls_csstore_header_ok(valid_hdr, sizeof(valid_hdr), 14680064ULL));
	assert(tb376fc_warm_ls_csstore_header_ok(valid_hdr, sizeof(valid_hdr), TB376FC_WARM_LS_MIN_CSSTORE_BYTES));
	assert(!tb376fc_warm_ls_csstore_header_ok(valid_hdr, sizeof(valid_hdr), TB376FC_WARM_LS_MIN_CSSTORE_BYTES - 1ULL));
	assert(!tb376fc_warm_ls_csstore_header_ok(valid_hdr, sizeof(valid_hdr), 0ULL));
	assert(!tb376fc_warm_ls_csstore_header_ok(valid_hdr, 15U, 14680064ULL));
	assert(!tb376fc_warm_ls_csstore_header_ok(NULL, 16U, 14680064ULL));
	assert(!tb376fc_warm_ls_csstore_header_ok(zero_hdr, sizeof(zero_hdr), 14680064ULL));
	assert(!tb376fc_warm_ls_csstore_header_ok(ff_hdr, sizeof(ff_hdr), 14680064ULL));

	/* Set validation requires at least 1 DB and ALL existing DBs valid */
	assert(!tb376fc_warm_ls_csstore_set_valid(0U, 0U));
	assert(!tb376fc_warm_ls_csstore_set_valid(0U, 2U));
	assert(!tb376fc_warm_ls_csstore_set_valid(1U, 2U));
	assert(tb376fc_warm_ls_csstore_set_valid(1U, 1U));
	assert(tb376fc_warm_ls_csstore_set_valid(2U, 2U));
}

static void
test_warm_ls_decision_v2_and_lifecycle(void)
{
	Tb376fcWarmLsDecisionV2 d;

	/* 1. Default boot (has_warm_ls_arg=false) ALWAYS refreshes (0% empty-icon risk!) */
	d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, true, true, true, false, 0U);
	assert(d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_DEFAULT_SAFE);

	/* Default boot writes manifest when absent or mismatched */
	d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, false, false, false, false, 0U);
	assert(d.refresh_ls && d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_DEFAULT_SAFE);

	d = tb376fc_decide_warm_ls_refresh_v2(true, false, false, false, false, false, false, 0U);
	assert(d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_DEFAULT_SAFE);

	/* 2. Explicit force (tb376fc-warm-ls-refresh=1) */
	d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, true, true, true, true, 1U);
	assert(d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_FORCE);

	/* 3. Guarded opt-in (tb376fc-warm-ls-refresh=0): every single guard enforced */
	d = tb376fc_decide_warm_ls_refresh_v2(false, false, true, true, true, true, true, 0U);
	assert(d.refresh_ls && d.reason == TB376FC_WARM_LS_REASON_NO_ONEVOL);

	d = tb376fc_decide_warm_ls_refresh_v2(true, true, true, true, true, true, true, 0U);
	assert(d.refresh_ls && d.reason == TB376FC_WARM_LS_REASON_NGPU_MISMATCH);

	d = tb376fc_decide_warm_ls_refresh_v2(true, false, false, false, false, true, true, 0U);
	assert(d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_MANIFEST_MISSING);

	d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, false, false, true, true, 0U);
	assert(d.refresh_ls && d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_MANIFEST_MISSING);

	d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, true, false, true, true, 0U);
	assert(d.refresh_ls && d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_MANIFEST_MISMATCH);

	d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, true, true, false, true, 0U);
	assert(d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_CSSTORE_INVALID);

	/* All guards pass -> safe warm skip! */
	d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, true, true, true, true, 0U);
	assert(!d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_HIT);

	/* 4. 4-boot end-to-end Camera.app un-hide self-healing simulation */
	{
		uint8_t sha_251[TB376FC_NGPU_SHA256_BYTES];
		uint8_t sha_252_cam[TB376FC_NGPU_SHA256_BYTES];
		char disk_stamp[TB376FC_WARM_LS_MANIFEST_MAX_BYTES];
		size_t disk_len = 0U;
		bool has_disk = false;
		const uint32_t flags = TB376FC_WARM_LS_FLAG_SYSAPPS_FILTER |
		                       TB376FC_WARM_LS_FLAG_HIDE_DOCK |
		                       TB376FC_WARM_LS_FLAG_HIDE_PH |
		                       TB376FC_WARM_LS_FLAG_ONEVOL;
		const uint32_t fsid0 = 0x2F00376FU;

		fill_pattern_sha(sha_251, 0x21U);
		fill_pattern_sha(sha_252_cam, 0x99U);

		/* Boot 1: default-safe cold/first boot writes manifest stamp */
		d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, has_disk, false, false, false, 0U);
		assert(d.refresh_ls && d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_DEFAULT_SAFE);
		disk_len = tb376fc_warm_ls_manifest_format(251U, 0U, flags, fsid0, sha_251, disk_stamp, sizeof(disk_stamp));
		assert(disk_len > 0U);
		has_disk = true;

		/* Boot 2: guarded warm_ls=0 with identical 251 apps & valid 2/2 .csstore -> HIT (skips 43.6s rebuild!) */
		bool match2 = tb376fc_warm_ls_manifest_matches(
		    (const uint8_t *)disk_stamp, disk_len, 251U, 0U, flags, fsid0, sha_251);
		assert(match2);
		d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, has_disk, match2, true, true, 0U);
		assert(!d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_HIT);

		/* Boot 3: Camera.app un-hidden (252 apps, tb376fc-cam=3) -> automatic refresh + stamp update! */
		bool match3 = tb376fc_warm_ls_manifest_matches(
		    (const uint8_t *)disk_stamp, disk_len, 252U, 3U, flags, fsid0, sha_252_cam);
		assert(!match3);
		d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, has_disk, match3, true, true, 0U);
		assert(d.refresh_ls && d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_MANIFEST_MISMATCH);
		disk_len = tb376fc_warm_ls_manifest_format(252U, 3U, flags, fsid0, sha_252_cam, disk_stamp, sizeof(disk_stamp));
		assert(disk_len > 0U);

		/* Boot 4: subsequent warm_ls=0 with Camera.app present & rebuilt valid .csstore -> HIT! */
		bool match4 = tb376fc_warm_ls_manifest_matches(
		    (const uint8_t *)disk_stamp, disk_len, 252U, 3U, flags, fsid0, sha_252_cam);
		assert(match4);
		d = tb376fc_decide_warm_ls_refresh_v2(true, false, true, has_disk, match4, true, true, 0U);
		assert(!d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_HIT);
	}

	/* 5. Reason strings */
	assert(strcmp(tb376fc_warm_ls_reason_str(TB376FC_WARM_LS_REASON_DEFAULT_SAFE), "default-safe") == 0);
	assert(strcmp(tb376fc_warm_ls_reason_str(TB376FC_WARM_LS_REASON_FORCE), "force") == 0);
	assert(strcmp(tb376fc_warm_ls_reason_str(TB376FC_WARM_LS_REASON_NO_ONEVOL), "no-onevol") == 0);
	assert(strcmp(tb376fc_warm_ls_reason_str(TB376FC_WARM_LS_REASON_NGPU_MISMATCH), "ngpu-mm") == 0);
	assert(strcmp(tb376fc_warm_ls_reason_str(TB376FC_WARM_LS_REASON_MANIFEST_MISSING), "manifest-miss") == 0);
	assert(strcmp(tb376fc_warm_ls_reason_str(TB376FC_WARM_LS_REASON_MANIFEST_MISMATCH), "manifest-mm") == 0);
	assert(strcmp(tb376fc_warm_ls_reason_str(TB376FC_WARM_LS_REASON_CSSTORE_INVALID), "csstore-invalid") == 0);
	assert(strcmp(tb376fc_warm_ls_reason_str(TB376FC_WARM_LS_REASON_HIT), "hit") == 0);
	assert(strcmp(tb376fc_warm_ls_reason_str((Tb376fcWarmLsReason)99), "unknown") == 0);
}

static void
test_apps_onevol_policy_and_64bit_inodes(void)
{
	const uint64_t k_apps_oid = 0x0FFFFFFF0000001EULL;
	const uint64_t k_prefs_oid = 0x0FFFFFFF00001234ULL;
	const uint64_t k_calc_oid = 0x000000010000ABCDULL;

	/* 1. Activation policy defaults ON when omitted (with union_onevol=true),
	 *    and reverts cleanly via explicit tb376fc-apps-onevol=0 kill-switch */
	assert(tb376fc_apps_onevol_resolve_enabled(true, false, 0U));
	assert(tb376fc_apps_onevol_resolve_enabled(true, false, 1U));
	assert(!tb376fc_apps_onevol_resolve_enabled(true, true, 0U));
	assert(tb376fc_apps_onevol_resolve_enabled(true, true, 1U));
	assert(!tb376fc_apps_onevol_resolve_enabled(false, false, 0U));
	assert(!tb376fc_apps_onevol_resolve_enabled(false, true, 1U));

	/* 2. Full 64-bit /Applications root and parent inode resolution */
	assert(tb376fc_apps_onevol_resolve_root_ino(
	    true, k_apps_oid, TB376FC_APPS_ONEVOL_BIND_ROOT_INO) == k_apps_oid);
	assert(tb376fc_apps_onevol_resolve_root_ino(
	    false, k_apps_oid, TB376FC_APPS_ONEVOL_BIND_ROOT_INO) == TB376FC_APPS_ONEVOL_BIND_ROOT_INO);
	assert(tb376fc_apps_onevol_resolve_root_ino(
	    true, 0ULL, TB376FC_APPS_ONEVOL_BIND_ROOT_INO) == TB376FC_APPS_ONEVOL_BIND_ROOT_INO);
	assert(tb376fc_apps_onevol_resolve_root_ino(
	    true, TB376FC_APPS_ONEVOL_BIND_ROOT_INO, TB376FC_APPS_ONEVOL_BIND_ROOT_INO) ==
	    TB376FC_APPS_ONEVOL_BIND_ROOT_INO);

	assert(tb376fc_apps_onevol_resolve_parent_ino(
	    true, 2ULL, TB376FC_APPS_ONEVOL_BIND_ROOT_INO) == 2ULL);
	assert(tb376fc_apps_onevol_resolve_parent_ino(
	    true, 0ULL, TB376FC_APPS_ONEVOL_BIND_ROOT_INO) == TB376FC_APPS_ONEVOL_BIND_ROOT_INO);

	/* 3. 64-bit struct direntry record sizing & APFS 24-byte "." / ".." validation */
	assert(tb376fc_bindfs_dirent64_reclen(0U) == 0U);
	assert(tb376fc_bindfs_dirent64_reclen(1U) == 24U);
	assert(tb376fc_bindfs_dirent64_reclen(2U) == 24U);
	assert(tb376fc_bindfs_dirent64_reclen(14U) == 40U);
	assert(tb376fc_bindfs_dirent64_reclen(15U) == 40U);
	assert(tb376fc_bindfs_dirent64_reclen(255U) == 280U);
	assert(tb376fc_bindfs_dirent64_reclen(256U) == 0U);

	assert(tb376fc_bindfs_dirent64_valid(21U, 24U, 1U, 24U));
	assert(tb376fc_bindfs_dirent64_valid(21U, 24U, 2U, 24U));
	assert(!tb376fc_bindfs_dirent64_valid(21U, 24U, 3U, 24U)); /* no room for NUL */
	assert(!tb376fc_bindfs_dirent64_valid(21U, 0U, 1U, 24U));
	assert(!tb376fc_bindfs_dirent64_valid(21U, 24U, 1U, 23U)); /* truncated buffer */
	assert(!tb376fc_bindfs_dirent64_valid(21U, 20U, 1U, 24U)); /* smaller than header */

	/* 4. 64-bit dirent d_ino resolution without 32-bit truncation */
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    true, false, true, k_apps_oid, 2ULL, 99ULL, ".", 1U) == k_apps_oid);
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    true, false, true, k_apps_oid, 2ULL, 99ULL, "..", 2U) == 2ULL);
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    true, false, true, k_apps_oid, 2ULL, k_prefs_oid, "Preferences.app", 15U) == k_prefs_oid);
	assert((tb376fc_bindfs_dirent_ino_for_entry(
	    true, false, true, k_apps_oid, 2ULL, k_prefs_oid, "Preferences.app", 15U) >> 32) == 0x0FFFFFFFULL);
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    true, false, true, k_apps_oid, 2ULL, k_calc_oid, "Calculator.app", 14U) == k_calc_oid);

	/* Direct child of /Applications: ".." points to 64-bit apps_covered_ino; "." stays intact */
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    false, true, true, k_apps_oid, 2ULL, 77ULL, "..", 2U) == k_apps_oid);
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    false, true, true, k_apps_oid, 2ULL, k_prefs_oid, ".", 1U) == k_prefs_oid);

	/* Legacy mode (apps_onevol=false): preserves BIND_ROOT_INO=2 for "." and ".." */
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    true, false, false, k_apps_oid, 2ULL, 99ULL, ".", 1U) == TB376FC_APPS_ONEVOL_BIND_ROOT_INO);
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    false, true, false, k_apps_oid, 2ULL, 77ULL, "..", 2U) == TB376FC_APPS_ONEVOL_BIND_ROOT_INO);

	/* Grandchild directory: passes through lower APFS OID untouched */
	assert(tb376fc_bindfs_dirent_ino_for_entry(
	    false, false, true, k_apps_oid, 2ULL, k_prefs_oid, "..", 2U) == k_prefs_oid);

	/* 5. ATTR_CMN_NAME ("Applications" vs backing "staged_system_apps"),
	 *    staged-child va_parentid fallback, and getvolattrlist root substitution */
	assert(strcmp(tb376fc_apps_onevol_resolve_root_name(true, "staged_system_apps"),
	    "Applications") == 0);
	assert(strcmp(tb376fc_apps_onevol_resolve_root_name(true, NULL),
	    "Applications") == 0);
	assert(strcmp(tb376fc_apps_onevol_resolve_root_name(false, "staged_system_apps"),
	    "staged_system_apps") == 0);

	{
		const uint64_t k_staged_oid = 0x0FFFFFFF00009999ULL;
		assert(tb376fc_apps_onevol_should_fix_child_parent_ino(true, true, 0ULL, k_staged_oid));
		assert(tb376fc_apps_onevol_should_fix_child_parent_ino(true, false, k_staged_oid, k_staged_oid));
		assert(!tb376fc_apps_onevol_should_fix_child_parent_ino(true, false, k_prefs_oid, k_staged_oid));
		assert(!tb376fc_apps_onevol_should_fix_child_parent_ino(true, false, 0ULL, 0ULL));
		assert(!tb376fc_apps_onevol_should_fix_child_parent_ino(false, true, k_staged_oid, k_staged_oid));
	}

	assert(!tb376fc_apps_onevol_volattr_needs_root_sub(true, false));
	assert(tb376fc_apps_onevol_volattr_needs_root_sub(true, true));
	assert(tb376fc_apps_onevol_volattr_needs_root_sub(false, false));
	assert(tb376fc_apps_onevol_volattr_needs_root_sub(false, true));
}

static void
test_apps_onevol_dir_mountstatus(void)
{
	/* Unified /Applications VROOT clears DIR_MNTSTATUS_MNTPOINT */
	assert(tb376fc_apps_onevol_dir_mountstatus(true, true, false, false, false) == 0U);
	/* Covered OS.raw:/Applications (vnode_mountedhere == apps_onevol) clears DIR_MNTSTATUS_MNTPOINT */
	assert(tb376fc_apps_onevol_dir_mountstatus(false, false, true, true, false) == 0U);
	/* Non-unified /Applications or real mountpoints (/ and /private/var) keep MNTPOINT */
	assert(tb376fc_apps_onevol_dir_mountstatus(true, false, false, false, false) ==
	    TB376FC_APPS_ONEVOL_DIR_MNTPOINT);
	assert(tb376fc_apps_onevol_dir_mountstatus(false, false, true, false, false) ==
	    TB376FC_APPS_ONEVOL_DIR_MNTPOINT);
	/* Ordinary non-mountpoint directory stays 0 */
	assert(tb376fc_apps_onevol_dir_mountstatus(false, false, false, false, false) == 0U);
	/* Trigger flag is preserved independently */
	assert(tb376fc_apps_onevol_dir_mountstatus(true, true, false, false, true) ==
	    TB376FC_APPS_ONEVOL_DIR_TRIGGER);
	assert(tb376fc_apps_onevol_dir_mountstatus(true, false, false, false, true) ==
	    (TB376FC_APPS_ONEVOL_DIR_MNTPOINT | TB376FC_APPS_ONEVOL_DIR_TRIGGER));
}

static void
test_apps_onevol_fsgetpath_and_va_fileid(void)
{
	char buf[128];
	int len;

	/* Exact staged_system_apps root rewrite */
	memcpy(buf, "/private/var/staged_system_apps", 32U);
	len = 32;
	assert(tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), &len));
	assert(len == 14);
	assert(strcmp(buf, "/Applications") == 0);

	/* Nested staged app bundle subpath rewrite */
	{
		static const char k_in[] = "/private/var/staged_system_apps/Calculator.app/Info.plist";
		static const char k_out[] = "/Applications/Calculator.app/Info.plist";
		memcpy(buf, k_in, sizeof(k_in));
		len = (int)sizeof(k_in);
		assert(tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), &len));
		assert(len == (int)sizeof(k_out));
		assert(strcmp(buf, k_out) == 0);
	}

	/* Prefix collision MUST NOT be rewritten */
	{
		static const char k_col[] = "/private/var/staged_system_apps_old/Calculator.app";
		memcpy(buf, k_col, sizeof(k_col));
		len = (int)sizeof(k_col);
		assert(!tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), &len));
		assert(len == (int)sizeof(k_col));
		assert(strcmp(buf, k_col) == 0);
	}

	/* Built-in /Applications path stays untouched */
	{
		static const char k_bi[] = "/Applications/Preferences.app";
		memcpy(buf, k_bi, sizeof(k_bi));
		len = (int)sizeof(k_bi);
		assert(!tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), &len));
		assert(strcmp(buf, k_bi) == 0);
	}

	/* Bounds & malformed input rejection (verified clean under ASan) */
	len = 0;
	assert(!tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), &len));
	len = -5;
	assert(!tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), &len));
	len = (int)sizeof(buf) + 1;
	assert(!tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), &len));
	assert(!tb376fc_apps_onevol_rewrite_fsgetpath(NULL, sizeof(buf), &len));
	assert(!tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), NULL));
	memcpy(buf, "/private/var/staged_system_appsX", 32U);
	len = 32; /* missing NUL terminator at buf[len - 1] */
	assert(!tb376fc_apps_onevol_rewrite_fsgetpath(buf, sizeof(buf), &len));

	/* vn_open_auth() VA_VAFILEID match semantics */
	{
		int vp_a = 1, vp_cov = 2, vp_back = 3, vp_other = 4;
		assert(tb376fc_apps_onevol_va_fileid_match(&vp_a, &vp_a, false, false, NULL, NULL));
		assert(tb376fc_apps_onevol_va_fileid_match(&vp_a, &vp_cov, true, true, &vp_cov, NULL));
		assert(!tb376fc_apps_onevol_va_fileid_match(&vp_a, &vp_back, true, true, &vp_cov, &vp_back));
		assert(tb376fc_apps_onevol_va_fileid_match(&vp_a, &vp_back, true, false, &vp_cov, &vp_back));
		assert(!tb376fc_apps_onevol_va_fileid_match(&vp_a, &vp_other, true, false, &vp_cov, &vp_back));
		assert(!tb376fc_apps_onevol_va_fileid_match(&vp_a, &vp_back, false, false, &vp_cov, &vp_back));
		assert(!tb376fc_apps_onevol_va_fileid_match(NULL, &vp_back, true, false, NULL, &vp_back));
		assert(!tb376fc_apps_onevol_va_fileid_match(&vp_a, NULL, true, false, NULL, &vp_back));
	}
}

static void
test_apps_onevol_vol_uuid_tag_and_manifest_migration(void)
{
	const uint8_t root_uuid_a[16] = {
		0x59U, 0x2DU, 0x62U, 0x10U, 0xA4U, 0x8EU, 0x4FU, 0x9CU,
		0xB1U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x88U
	};
	const uint8_t root_uuid_b[16] = {
		0x59U, 0x2DU, 0x62U, 0x10U, 0xA4U, 0x8EU, 0x4FU, 0x9CU,
		0xB1U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x89U
	};
	const uint8_t zero_uuid[16] = { 0U };

	const uint32_t tag_a = tb376fc_apps_onevol_vol_uuid_tag(root_uuid_a);
	const uint32_t tag_b = tb376fc_apps_onevol_vol_uuid_tag(root_uuid_b);
	assert(tag_a != 0U && tag_a != TB376FC_APPS_ONEVOL_LEGACY_FSID0);
	assert(tag_a == tb376fc_apps_onevol_vol_uuid_tag(root_uuid_a));
	assert(tag_a != tag_b);
	assert(tb376fc_apps_onevol_vol_uuid_tag(NULL) == TB376FC_APPS_ONEVOL_FALLBACK_UUID_TAG);
	assert(tb376fc_apps_onevol_vol_uuid_tag(zero_uuid) == TB376FC_APPS_ONEVOL_FALLBACK_UUID_TAG);

	/* Multi-boot upgrade -> stable warm hit across disk3/disk4 shift -> safe rollback */
	{
		uint8_t sha_legacy[TB376FC_NGPU_SHA256_BYTES];
		uint8_t sha_onevol[TB376FC_NGPU_SHA256_BYTES];
		char disk_stamp[TB376FC_WARM_LS_MANIFEST_MAX_BYTES];
		size_t disk_len;
		Tb376fcWarmLsDecisionV2 d;

		const uint32_t flags_legacy = TB376FC_WARM_LS_FLAG_SYSAPPS_FILTER |
		                              TB376FC_WARM_LS_FLAG_HIDE_DOCK |
		                              TB376FC_WARM_LS_FLAG_HIDE_PH |
		                              TB376FC_WARM_LS_FLAG_ONEVOL;
		const uint32_t flags_onevol = flags_legacy | TB376FC_WARM_LS_FLAG_APPS_ONEVOL;

		fill_pattern_sha(sha_legacy, 0x33U);
		fill_pattern_sha(sha_onevol, 0x77U);

		/* Legacy stamp on disk (0x2f00376f, bit 6 clear) */
		disk_len = tb376fc_warm_ls_manifest_format(
		    241U, 0U, flags_legacy, TB376FC_APPS_ONEVOL_LEGACY_FSID0,
		    sha_legacy, disk_stamp, sizeof(disk_stamp));
		assert(disk_len > 0U);

		/* Boot 1 (default boot, 0 extra boot-args: apps_onevol=1, warm_ls omitted):
		 * legacy 0x2f00376f manifest mismatches -> automatic 1-time clean rebuild! */
		assert(!tb376fc_warm_ls_manifest_matches(
		    (const uint8_t *)disk_stamp, disk_len, 241U, 0U, flags_onevol, tag_a, sha_onevol));
		assert(!tb376fc_warm_ls_should_probe_csstore(true, true, false, false, false, 0U));
		d = tb376fc_decide_warm_ls_refresh_v3(true, true, false, true, true, false, false, false, 0U);
		assert(d.refresh_ls && d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_MANIFEST_MISMATCH);
		disk_len = tb376fc_warm_ls_manifest_format(
		    241U, 0U, flags_onevol, tag_a, sha_onevol, disk_stamp, sizeof(disk_stamp));
		assert(disk_len > 0U);

		/* Boot 2 (default boot, 0 extra boot-args: apps_onevol=1, warm_ls omitted):
		 * shifted disk3s1->disk4s1 still has identical root APFS UUID -> probes .csstore -> HIT! */
		assert(tb376fc_warm_ls_manifest_matches(
		    (const uint8_t *)disk_stamp, disk_len, 241U, 0U, flags_onevol, tag_a, sha_onevol));
		assert(tb376fc_warm_ls_should_probe_csstore(true, true, false, true, false, 0U));
		d = tb376fc_decide_warm_ls_refresh_v3(true, true, false, true, true, true, true, false, 0U);
		assert(!d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_HIT);

		/* Default boot with apps_onevol=1 still self-heals on ngpu_mm or corrupt .csstore */
		assert(!tb376fc_warm_ls_should_probe_csstore(true, true, true, true, false, 0U));
		d = tb376fc_decide_warm_ls_refresh_v3(true, true, true, true, true, true, true, false, 0U);
		assert(d.refresh_ls && d.reason == TB376FC_WARM_LS_REASON_NGPU_MISMATCH);
		d = tb376fc_decide_warm_ls_refresh_v3(true, true, false, true, true, true, false, false, 0U);
		assert(d.refresh_ls && d.reason == TB376FC_WARM_LS_REASON_CSSTORE_INVALID);

		/* Explicit tb376fc-warm-ls-refresh=1 ALWAYS forces cold rebuild even with apps_onevol=1 */
		assert(!tb376fc_warm_ls_should_probe_csstore(true, true, false, true, true, 1U));
		d = tb376fc_decide_warm_ls_refresh_v3(true, true, false, true, true, true, true, true, 1U);
		assert(d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_FORCE);

		/* Explicit tb376fc-apps-onevol=0 kill-switch (warm_ls omitted) reverts to conservative default-safe */
		assert(!tb376fc_warm_ls_should_probe_csstore(true, false, false, true, false, 0U));
		d = tb376fc_decide_warm_ls_refresh_v3(true, false, false, true, true, true, true, false, 0U);
		assert(d.refresh_ls && !d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_DEFAULT_SAFE);

		/* Explicit tb376fc-apps-onevol=0 + tb376fc-warm-ls-refresh=0 -> manifest-mm self-heal */
		assert(!tb376fc_warm_ls_manifest_matches(
		    (const uint8_t *)disk_stamp, disk_len, 241U, 0U, flags_legacy,
		    TB376FC_APPS_ONEVOL_LEGACY_FSID0, sha_legacy));
		assert(tb376fc_warm_ls_should_probe_csstore(true, false, false, true, true, 0U));
		d = tb376fc_decide_warm_ls_refresh_v3(true, false, false, true, true, false, true, true, 0U);
		assert(d.refresh_ls && d.write_manifest && d.reason == TB376FC_WARM_LS_REASON_MANIFEST_MISMATCH);
	}
}

static void
test_ngpu_install_changed_and_warm_ls_handoff(void)
{
	Tb376fcNgpuDecision nd;
	Tb376fcWarmLsDecisionV2 wd;

	/* 1. Unchanged stamp-mismatch (wr=0, same=count, fail=0, err=0, stamp_ok=true):
	 *    writes the updated stamp so next boot hits stamp-hit, and returns false
	 *    so warm LaunchServices is NOT falsely invalidated. */
	nd = tb376fc_ngpu_decide_fastpath(false, true, false, 4U, false);
	assert(!nd.skip_inflate && nd.reason == TB376FC_NGPU_REASON_STAMP_MISMATCH);
	assert(tb376fc_ngpu_should_write_stamp(nd.skip_inflate, 0));
	assert(!tb376fc_ngpu_install_changed(false, 161U, 0, 161, 0, 0, true));

	/* Missing stamp or sentinel miss with 0 written files also preserves warm LS */
	nd = tb376fc_ngpu_decide_fastpath(false, false, false, 4U, false);
	assert(!nd.skip_inflate && nd.reason == TB376FC_NGPU_REASON_STAMP_MISSING);
	assert(tb376fc_ngpu_should_write_stamp(nd.skip_inflate, 0));
	assert(!tb376fc_ngpu_install_changed(false, 161U, 0, 161, 0, 0, true));

	/* 2. First-ever boot or ANY modified/added file (wr > 0) MUST signal change */
	assert(tb376fc_ngpu_install_changed(false, 161U, 161, 0, 0, 0, true));
	assert(tb376fc_ngpu_install_changed(false, 161U, 1, 160, 0, 0, true));

	/* 3. Any extraction failure, recorded errno, or stamp write error is fail-safe */
	assert(!tb376fc_ngpu_should_write_stamp(false, 1));
	assert(tb376fc_ngpu_install_changed(false, 161U, 0, 160, 1, 5, false));
	assert(tb376fc_ngpu_install_changed(false, 161U, 0, 161, 1, 0, true));
	assert(tb376fc_ngpu_install_changed(false, 161U, 0, 161, 0, 5, true));
	assert(tb376fc_ngpu_install_changed(false, 161U, 0, 161, 0, 0, false));

	/* 4. Explicit tb376fc-ngpu-force=1 always signals mismatch even when wr=0 */
	nd = tb376fc_ngpu_decide_fastpath(true, true, true, 4U, true);
	assert(!nd.skip_inflate && nd.reason == TB376FC_NGPU_REASON_FORCE);
	assert(tb376fc_ngpu_install_changed(true, 161U, 0, 161, 0, 0, true));

	/* 5. Defensive bounds: zero count, mismatched same count, negative counters */
	assert(tb376fc_ngpu_install_changed(false, 0U, 0, 0, 0, 0, true));
	assert(tb376fc_ngpu_install_changed(false, 161U, 0, 160, 0, 0, true));
	assert(tb376fc_ngpu_install_changed(false, 161U, 0, -1, 0, 0, true));
	assert(tb376fc_ngpu_install_changed(false, 161U, -1, 161, 0, 0, true));
	assert(tb376fc_ngpu_install_changed(false, 161U, 0, 161, -1, 0, true));

	/* 6. End-to-end handoff into warm LaunchServices decision FSM:
	 *    - Fresh payload write (wr=161) -> ngpu_mm=true -> cold LS rebuild
	 *    - Re-packed identical payload (wr=0, same=161) -> ngpu_mm=false -> probes .csstore -> HIT
	 *    - Subsequent boot (stamp-hit) -> skip_inflate=true -> ngpu_mm=false -> HIT
	 *    - Identical payload (wr=0) with changed /Applications or corrupt .csstore still self-heals */
	{
		bool mm_boot1 = tb376fc_ngpu_install_changed(false, 161U, 161, 0, 0, 0, true);
		assert(mm_boot1);
		assert(!tb376fc_warm_ls_should_probe_csstore(true, true, mm_boot1, true, false, 0U));
		wd = tb376fc_decide_warm_ls_refresh_v3(true, true, mm_boot1, true, true, true, true, false, 0U);
		assert(wd.refresh_ls && wd.reason == TB376FC_WARM_LS_REASON_NGPU_MISMATCH);

		bool mm_boot2 = tb376fc_ngpu_install_changed(false, 161U, 0, 161, 0, 0, true);
		assert(!mm_boot2);
		assert(tb376fc_warm_ls_should_probe_csstore(true, true, mm_boot2, true, false, 0U));
		wd = tb376fc_decide_warm_ls_refresh_v3(true, true, mm_boot2, true, true, true, true, false, 0U);
		assert(!wd.refresh_ls && !wd.write_manifest && wd.reason == TB376FC_WARM_LS_REASON_HIT);

		nd = tb376fc_ngpu_decide_fastpath(false, true, true, 4U, true);
		assert(nd.skip_inflate && nd.reason == TB376FC_NGPU_REASON_HIT);
		wd = tb376fc_decide_warm_ls_refresh_v3(true, true, false, true, true, true, true, false, 0U);
		assert(!wd.refresh_ls && !wd.write_manifest && wd.reason == TB376FC_WARM_LS_REASON_HIT);

		wd = tb376fc_decide_warm_ls_refresh_v3(true, true, mm_boot2, true, true, false, true, false, 0U);
		assert(wd.refresh_ls && wd.write_manifest && wd.reason == TB376FC_WARM_LS_REASON_MANIFEST_MISMATCH);
		wd = tb376fc_decide_warm_ls_refresh_v3(true, true, mm_boot2, true, true, true, false, false, 0U);
		assert(wd.refresh_ls && !wd.write_manifest && wd.reason == TB376FC_WARM_LS_REASON_CSSTORE_INVALID);
	}
}

static void
test_vfs_mg_hide_pre_copyinstr_gate(void)
{
	/* Prod default: ui_mg_hide OFF (bit 2 unset), dp_audio ON (tb376fc-dp-audio=2) */
	assert(!tb376fc_vfs_should_probe_mg_hide("SpringBoard", false, true));
	assert(!tb376fc_vfs_should_probe_mg_hide("Preferences", false, true));
	assert(tb376fc_vfs_should_probe_mg_hide("audiomxd", false, true));
	assert(tb376fc_vfs_should_probe_mg_hide("backboardd", false, true));
	assert(tb376fc_vfs_should_probe_mg_hide("bluetoothd", false, true));

	/* dp_audio < 2 disables audiomxd BEFORE copyinstr; backboardd/bluetoothd unaffected */
	assert(!tb376fc_vfs_should_probe_mg_hide("audiomxd", false, false));
	assert(!tb376fc_vfs_should_probe_mg_hide("audiomxd", true, false));
	assert(tb376fc_vfs_should_probe_mg_hide("backboardd", false, false));
	assert(tb376fc_vfs_should_probe_mg_hide("bluetoothd", false, false));

	/* Opt-in tb376fc-ui-identity bit 2 enables SpringBoard & Preferences */
	assert(tb376fc_vfs_should_probe_mg_hide("SpringBoard", true, false));
	assert(tb376fc_vfs_should_probe_mg_hide("Preferences", true, false));
	assert(tb376fc_vfs_should_probe_mg_hide("SpringBoard", true, true));
	assert(tb376fc_vfs_should_probe_mg_hide("Preferences", true, true));

	/* Strict exact-match isolation even when both gates are enabled */
	static const char *const kNonTargets[] = {
		NULL, "", "a", "b", "S", "P",
		"audiomxd2", "amfid", "apsd",
		"backboardd2", "bluetoothd2", "biometrickitd",
		"SpringBoardHelper", "Safari", "PosterBoard", "PreferencesApp",
		"launchd", "lsd", "MobileGestaltHelper"
	};
	for (size_t i = 0U; i < sizeof(kNonTargets) / sizeof(kNonTargets[0]); i++) {
		assert(!tb376fc_vfs_should_probe_mg_hide(kNonTargets[i], true, true));
	}
}

int
main(void)
{
	test_legacy_warm_ls_compat();
	test_manifest_format_parse_match();
	test_deterministic_name_sort();
	test_csstore_validation();
	test_warm_ls_decision_v2_and_lifecycle();
	test_apps_onevol_policy_and_64bit_inodes();
	test_apps_onevol_dir_mountstatus();
	test_apps_onevol_fsgetpath_and_va_fileid();
	test_apps_onevol_vol_uuid_tag_and_manifest_migration();
	test_ngpu_install_changed_and_warm_ls_handoff();
	test_vfs_mg_hide_pre_copyinstr_gate();
	printf("PASS: warm_ls guarded manifest stamp, apps-onevol VFS invariants, MG pre-copyinstr gate & FSM (ISO C11 ASan+UBSan)\n");
	return 0;
}
