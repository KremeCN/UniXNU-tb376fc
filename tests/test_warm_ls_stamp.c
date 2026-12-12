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

int
main(void)
{
	test_legacy_warm_ls_compat();
	test_manifest_format_parse_match();
	test_deterministic_name_sort();
	test_csstore_validation();
	test_warm_ls_decision_v2_and_lifecycle();
	printf("PASS: warm_ls guarded manifest stamp, deterministic sort, .csstore validator & FSM (ISO C11 ASan+UBSan)\n");
	return 0;
}
