// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / Adreno 825 Gen8.6.0)
// Standby Tier-2C: Adreno 825 GMU GX IFPC + Guarded OOB_GPU Release + HFI opp=0/bw=0 Slumber
//
// Strictly freestanding C++17 dual-mode (XNU arm64e kernel + Host ASan+UBSan):
//   - 0 floating-point / SIMD instructions
//   - 0 libc / WC-unsafe builtins (_bzero/_memset/_memcpy/_memmove)
//   - 0 dynamic allocations; const tables live in __TEXT,__const (0 bytes __DATA)
//
// Binary-verified against stock TB376FC vendor_dlkm_a/lib/modules/msm_kgsl.ko:
//   - gen8_gmu_oob_set/clear: 0x1f994 (PA 0x03d7e650) BIT(30)=SET, BIT(31)=CLEAR
//   - gen8_gmu_oob_set ack:   0x1f992 (PA 0x03d7e648) BIT(31), clear 0x1f991 (PA 0x03d7e644) BIT(31)
//   - gen8_gmu_gx_is_on:      0x1f7e8 (PA 0x03d7dfa0) (val & 0x3) == 0 => GX ON
//   - gen8_hfi_send_ifpc_feature_ctrl: HFI msgId=11 (FEATURE_CTRL), feature=9 (IFPC), enable=1
//   - gen8_start pwrup_reglist at IOVA 0x00050800 (1,512 B <= 2,048 B scratch tail)
//   - HFI msgId=30 (GX_BW_PERF_VOTE): {hdr, ack_type=1, oppIdx, bwIdx}
#ifndef TB376FC_ADRENO825_IFPC_H
#define TB376FC_ADRENO825_IFPC_H

#include <stddef.h>
#include <stdint.h>

#if defined(__clang__)
#define A825_UNINIT __attribute__((uninitialized))
#else
#define A825_UNINIT
#endif

// ============================================================================
// 1. WC-Safe, Zero-Builtin Memory Helpers (Defeats Clang Loop-Idiom -> _bzero/_memcpy)
// ============================================================================
static inline void tb376fcA825ZeroBytes(void *dst, size_t len) {
    if (!dst || len == 0u) return;
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    while (len > 0u && (reinterpret_cast<uintptr_t>(p) & 7u) != 0u) {
        *p++ = 0u;
        --len;
    }
    volatile uint64_t *p64 = reinterpret_cast<volatile uint64_t *>(p);
    while (len >= 8u) {
        *p64++ = 0ull;
        len -= 8u;
    }
    p = reinterpret_cast<volatile uint8_t *>(p64);
    while (len > 0u) {
        *p++ = 0u;
        --len;
    }
}

static inline void tb376fcA825CopyBytes(void *dst, const void *src, size_t len) {
    if (!dst || !src || len == 0u || dst == src) return;
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    if (((reinterpret_cast<uintptr_t>(d) & 7u) == 0u) &&
        ((reinterpret_cast<uintptr_t>(s) & 7u) == 0u)) {
        volatile uint64_t *d64 = reinterpret_cast<volatile uint64_t *>(d);
        const volatile uint64_t *s64 = reinterpret_cast<const volatile uint64_t *>(s);
        while (len >= 8u) {
            *d64++ = *s64++;
            len -= 8u;
        }
        d = reinterpret_cast<volatile uint8_t *>(d64);
        s = reinterpret_cast<const volatile uint8_t *>(s64);
    }
    while (len > 0u) {
        *d++ = *s++;
        --len;
    }
}

static inline void tb376fcA825MoveBytes(void *dst, const void *src, size_t len) {
    if (!dst || !src || len == 0u || dst == src) return;
    const uintptr_t da = reinterpret_cast<uintptr_t>(dst);
    const uintptr_t sa = reinterpret_cast<uintptr_t>(src);
    if (da < sa || da >= sa + len) {
        tb376fcA825CopyBytes(dst, src, len);
        return;
    }
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const volatile uint8_t *s = static_cast<const volatile uint8_t *>(src);
    for (size_t i = len; i > 0u; --i) {
        d[i - 1u] = s[i - 1u];
    }
}

// ============================================================================
// 2. Gen8.6.0 GMU IFPC, OOB_GPU, Mode 2A BW=0, and Mode 2B CX Slumber Constants
// ============================================================================
static constexpr uint32_t kA825IfpcModeOff                 = 0u;  // exact behavior (kill-switch)
static constexpr uint32_t kA825IfpcModeGxOob               = 1u;  // GMU GX IFPC + guarded OOB_GPU release
static constexpr uint32_t kA825IfpcModeSlumber             = 2u;  // Mode 2A: + HFI (idleOpp=1, bwIdx=0) while OOB=1
static constexpr uint32_t kA825IfpcModeCxSlumber           = 3u;  // Mode 2B (opt-in): GMU Slumber msg 33 + RSCC + CX GDSC collapse

static constexpr uint32_t kA825RegGmuHost2GmuIntrSet       = 0x1f994u; // PA 0x03d7e650
static constexpr uint32_t kA825BitOobGpuSet                = (UINT32_C(1) << 30);
static constexpr uint32_t kA825BitOobGpuClear              = (UINT32_C(1) << 31);
static constexpr uint32_t kA825RegGmu2HostIntrClr          = 0x1f991u; // PA 0x03d7e644
static constexpr uint32_t kA825RegGmu2HostIntrInfo         = 0x1f992u; // PA 0x03d7e648
static constexpr uint32_t kA825RegGmu2HostIntrMask         = 0x1f993u; // PA 0x03d7e64c
static constexpr uint32_t kA825BitOobGpuAck                = (UINT32_C(1) << 31);
static constexpr uint32_t kA825RegGmuSptpracPwrClkStatus   = 0x1f7e8u; // PA 0x03d7dfa0
static constexpr uint32_t kA825MaskGxOff                   = 0x3u;     // (val & 3) == 0 => GX ON
static constexpr uint32_t kA825RegGmuPwrColKeepalive       = 0x1f7e4u; // bit 0 == 1 blocks GMU IFPC (reason 7)
static constexpr uint32_t kA825RegGmuPwrColPreemptKeepalive = 0x1f7e5u; // bit 0 == 1 blocks GMU IFPC (reason 10)
static constexpr uint32_t kA825RegGmuRpmhPowerState        = 0x1f7e9u; // 3=IFPC, 0=ACTIVE
static constexpr uint32_t kA825RegGmuRpmhCtrl              = 0x1f7edu; // written 1 on slumber/suspend
static constexpr uint32_t kA825RegGmuCm3Sysreset           = 0x1f800u; // 1=reset, 0=run
static constexpr uint32_t kA825RegGmuPwrColInterFrameHyst  = 0x1f824u; // armed by GMU FW: 0x80000000 | ifpc_hyst
static constexpr uint32_t kA825RegGmuLogStream             = 0x1f9c9u; // saved on RSCC sleep, restored on warm boot
static constexpr uint32_t kA825RegGmuBootSlumberOption     = 0x1fc10u; // GMU_CX_GMU_POWER_COUNTER_ENABLE (1 on start, 0 pre-slumber)
static constexpr uint32_t kA825RegGmuPwrCtrSelect0         = 0x1fc40u; // GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_0 (low byte 0x20, BCL upper 0x19171300)
static constexpr uint32_t kA825RegGmuPwrCtrSelect1         = 0x1fc41u; // GMU_CX_GMU_POWER_COUNTER_SELECT_XOCLK_1 (0x4, +0x2600 when BCL enabled)
static constexpr uint32_t kA825ValGmuPwrCtrSelect0Bcl      = UINT32_C(0x19171300); // gen8_gmu_register_config (0x578d4)
static constexpr uint32_t kA825ValGmuPwrCtrSelect1Base     = 0x4u;     // gen8_start (0x51a60)
static constexpr uint32_t kA825ValGmuPwrCtrSelect1Bcl      = 0x2604u;  // gen8_start (0x51a70..0x51a84): 0x4 | 0x2600 when bcl_enabled
static constexpr uint32_t kA825RegGmuAoIntrClr             = 0x23b04u;
static constexpr uint32_t kA825RegGmuAoIntrMask            = 0x23b06u;
static constexpr uint32_t kA825RegGmuRsccControlReq        = 0x23b07u; // 1=sleep, 2=wakeup, 0=clear
static constexpr uint32_t kA825RegGmuRsccControlAck        = 0x23b08u; // bit 1 = wakeup ack
// Stock adreno_gpu_core_gen8_6_0.hwcg + gen8_start (0x5254c..0x525fc): MUST pair 0x23b09..b WITH GX HWCG (0x9a..0x9f)!
static constexpr uint32_t kA825RegGmuAoCgcMode             = 0x23b09u; // 0x20000
static constexpr uint32_t kA825RegGmuAoCgcDelay            = 0x23b0au; // 0x10111
static constexpr uint32_t kA825RegGmuAoCgcHyst             = 0x23b0bu; // 0x5555
static constexpr uint32_t kA825RegGmuAoCm3Status           = 0x23b0cu; // bit 30 == 0 => CM3 idle; bit 23 = GPUBUSYIGNAHB
static constexpr uint32_t kA825BitGmuCm3Busy               = (UINT32_C(1) << 30);
static constexpr uint32_t kA825RegGmuAoGpuCxBusyMask       = 0x23b0eu; // gen8_start: 0xff000000
static constexpr uint32_t kA825RegGmuAoFenceCtrl           = 0x23b10u; // written 0 after HFI msg 33
static constexpr uint32_t kA825RegGmuAoSuspendCtrl         = 0x23b14u; // GMU_AHB_FENCE_STATUS_CLR (written 7 in gen8_gmu_suspend)
static constexpr uint32_t kA825RegGmuAhbTimeoutBase        = 0x27810u; // gen8_enable_ahb_timeout_detection (5 regs: 0x27810..0x27814)
static constexpr uint32_t kA825ValGmuAhbTimeout200Mhz      = 0x1b13u;  // adreno_get_ahb_timeout_val(200MHz, 0x1a90) = 0x13 | 0x1b00
static constexpr uint32_t kA825RegRbbmStatus               = 0x00012u; // bit 31 == 0 => GPU idle (adreno_spin_idle)
static constexpr uint32_t kA825BitRbbmStatusBusy           = UINT32_C(0x80000000);
static constexpr uint32_t kA825RegRbbmIntClearCmd          = 0x00061u;
static constexpr uint32_t kA825RegRbbmInt0Mask             = 0x00062u;
static constexpr uint32_t kA825RegRbbmInt0Status           = 0x0006au; // != 0 blocks GMU IFPC (reason 6)
static constexpr uint32_t kA825BitRbbmCpCacheFlushTs       = (UINT32_C(1) << 20);
static constexpr uint32_t kA825RegRbbmClockCntl            = 0x0009au; // gen8_start GX HWCG (also touched by GMU IFPC 0x11a6e & 0x5458)
static constexpr uint32_t kA825RegRbbmClockModeGpmu        = 0x0009bu;
static constexpr uint32_t kA825RegRbbmClockHystGpmu        = 0x0009cu;
static constexpr uint32_t kA825RegRbbmClockStatus          = 0x0009fu; // bit 0 == 1 => GX HWCG ack
static constexpr uint32_t kA825DefaultIfpcHyst             = 0x1680u;  // stock msm_kgsl.ko gen8_gmu_probe: 5760 ticks = 300 us @ 19.2 MHz
static constexpr uint32_t kA825RegCpRbRptr                 = 0x00806u;
static constexpr uint32_t kA825RegCpRbWptr                 = 0x00807u;
static constexpr uint32_t kA825RegCpApertureCntlHost       = 0x0081cu;
static constexpr uint32_t kA825Pkt7SetSecureModeHdr        = UINT32_C(0x70e60001); // PKT7 0x66 (CP_SET_SECURE_MODE, count=1)
static constexpr uint32_t kA825RegGbifScid0                = 0x03c01u;
static constexpr uint32_t kA825RegGbifScid1                = 0x03c02u;
static constexpr uint32_t kA825RegGbifHalt                 = 0x03c45u; // bit 0=client/gx, bit 1=arb, bit 3=gen8 clear
static constexpr uint32_t kA825RegGbifHaltAck              = 0x03c46u; // bit 0=client/gx ack, bit 1=arb ack
static constexpr uint32_t kA825MaskGbifHaltAckActive       = 0x3u;     // GX_HALT_ACK | ARB_HALT_ACK
static constexpr uint32_t kA825ValGbifHaltGen8Clear        = 0x8u;     // BIT(3): stock msm_kgsl.ko gen8_gmu_register_config (0x57818)
static constexpr uint32_t kA825RegRbGcGmemProtect          = 0x08e09u;

// GX_CLKCTL (PA 0x03d68024 = gpuSubsys + 0x68024 => dword reg 0x1a009)
static constexpr uint32_t kA825RegGxClkctlGdscr            = 0x1a009u; // PA 0x03d68024: gx_clkctl_gx_gdsc GDSCR
static constexpr uint32_t kA825RegGxClkctlCfgGdscr         = 0x1a00au; // PA 0x03d68028: CFG_GDSCR (bit 16=ON, bit 15=OFF)
static constexpr uint64_t kA825GxClkctlGdscOff             = 0x68024u; // byte offset in gpuSubsys
static constexpr uint32_t kA825GxGdscWaitRetMask           = UINT32_C(0x00fff006); // en_rest/en_few/clk_dis + HW_CTRL/SW_OVERRIDE
static constexpr uint32_t kA825GxGdscWaitRetVal            = UINT32_C(0x0022f800); // en_rest=2, en_few=2, clk_dis=15, RETAIN_FF_ENABLE

// RSCC (PA 0x03d50000 = gpuSubsys + 0x50000 => dword reg base 0x14000)
// Binary-verified against stock TB376FC msm_kgsl.ko gen8_rscc_{sleep,wakeup}_sequence + gen8_complete_rpmh_votes:
static constexpr uint32_t kA825RegRsccSleepStatus          = 0x14004u; // rscc+0x010, bit 16 == 1 => asleep
static constexpr uint32_t kA825BitRsccSleepDone            = (UINT32_C(1) << 16);
static constexpr uint32_t kA825RegRsccSeqBusyDrv0          = 0x14101u; // rscc+0x404, == 0 => wakeup done
static constexpr uint32_t kA825RsccTcsmDrv0Count           = 10u;

// GPUCC (0x03d90000 = gpuSubsys + 0x90000) & GCC byte offsets (verified against gpucc-tuna.ko + clk-qcom.ko + running.dts):
// gpu_cc_pll0 (CLK_ALPHA_PLL_TYPE_LUCID_EVO, clk_alpha_pll_regs+0xfa) + gpu_cc_gmu_clk_src (500 MHz):
static constexpr uint64_t kA825GpuccPll0ModeOff            = 0x90000u; // BIT(0)=OUTCTRL, BIT(2)=RESET_N, BIT(31)=LOCK_DET
static constexpr uint64_t kA825GpuccPll0OpmodeOff          = 0x90004u; // 0=STANDBY, 1=RUN
static constexpr uint64_t kA825GpuccPll0LValOff            = 0x90010u; // 0x44440034 (CAL_L=0x44, RINGOSC=0x44, L=0x34 -> 1000 MHz)
static constexpr uint64_t kA825GpuccPll0AlphaOff           = 0x90014u; // 0x00001555
static constexpr uint64_t kA825GpuccPll0UserCtlOff         = 0x90018u; // 0x00000407 (OUT_MAIN|EVEN|ODD, EVEN_DIV=1 -> /2 = 500 MHz)
static constexpr uint64_t kA825GpuccPll0UserCtlUOff        = 0x9001cu; // 0x00000005
static constexpr uint64_t kA825GpuccPll0CfgCtlOff          = 0x90020u; // 0x20485699
static constexpr uint64_t kA825GpuccPll0CfgCtlUOff         = 0x90024u; // 0x00182261
static constexpr uint64_t kA825GpuccPll0CfgCtlU1Off        = 0x90028u; // 0x82aa299c
static constexpr uint64_t kA825GpuccPll0TestCtlOff         = 0x9002cu; // 0x00000000
static constexpr uint64_t kA825GpuccPll0TestCtlUOff        = 0x90030u; // 0x00000003
static constexpr uint64_t kA825GpuccPll0TestCtlU1Off       = 0x90034u; // 0x00009000
static constexpr uint64_t kA825GpuccPll0TestCtlU2Off       = 0x90038u; // 0x00000034
static constexpr uint64_t kA825GpuccGmuClkSrcCmdOff        = 0x99318u; // gpu_cc_gmu_clk_src CMD_RCGR
static constexpr uint64_t kA825GpuccGmuClkSrcCfgOff        = 0x9931cu; // gpu_cc_gmu_clk_src CFG_RCGR
static constexpr uint32_t kA825GpuccGmuClkSrc500MhzCfg     = 0x0200u;  // gpu_cc_pll0_out_even (cfg=2), pre_div=1 -> 500 MHz
static constexpr uint32_t kA825Rcg2CfgKeepMask             = UINT32_C(0xffefc8e0); // clk-qcom.ko __clk_rcg2_configure (0xf440..0xf48c, hid_width=5)
static constexpr uint32_t kA825BitRcg2HwClkCtrl            = (UINT32_C(1) << 20);  // CFG_RCGR BIT(20): HW_CLK_CTRL_MODE (gpucc-tuna.ko +0xc8=0x2!)
static constexpr uint32_t kA825BitRcg2CmdUpdate            = (UINT32_C(1) << 0);   // CMD_RCGR BIT(0): UPDATE
static constexpr uint32_t kA825BitRcg2CmdRootEn            = (UINT32_C(1) << 1);   // CMD_RCGR BIT(1): ROOT_EN (force enable)
static constexpr uint32_t kA825BitRcg2CmdRootOff           = (UINT32_C(1) << 31);  // CMD_RCGR BIT(31): ROOT_OFF
static constexpr uint64_t kA825GpuccCxGdscOff              = 0x99080u; // gpu_cc_cx_gdsc / cx_smmu / cx_gmu (shared 0x9080)
static constexpr uint64_t kA825GpuccCxCfgGdscrOff          = 0x99084u; // GPU_CC_CX_CFG_GDSCR (msm_kgsl.ko cx_gdsc_wait_reg=0x26421)
static constexpr uint64_t kA825GpuccCxGdscHwCtrlOff        = 0x99094u; // gpu_cc_cx_gdsc.gds_hw_ctrl (polled BIT(31) by gdsc_poll_status!)
static constexpr uint32_t kA825BitCfgGdscrPwrDownComplete  = (UINT32_C(1) << 15);  // CFG_GDSCR BIT(15): GDSC_POWER_DOWN_COMPLETE (kgsl_cx_gdsc_event)
static constexpr uint32_t kA825BitCfgGdscrPwrUpComplete    = (UINT32_C(1) << 16);  // CFG_GDSCR BIT(16): GDSC_POWER_UP_COMPLETE
static constexpr uint32_t kA825GpuccCxGdscWaitRetVal       = UINT32_C(0x00228800); // en_rest=2, en_few=2, clk_dis=8, RETAIN_FF_ENABLE
static constexpr uint64_t kA825GpuccFreqMeasCbcrOff        = 0x9900cu; // gpu_cc_freq_measure_clk (clk_branch2_ops, unused)
static constexpr uint64_t kA825GpuccDemetCbcrOff           = 0x99010u; // gpu_cc_demet_clk (clk_branch2_ops, unused)
static constexpr uint64_t kA825GpuccAhbCbcrOff             = 0x990bcu; // gpu_cc_ahb_clk (clk_branch2_ops, BRANCH_HALT_DELAY 0x20000!)
static constexpr uint64_t kA825GpuccCxGmuCbcrOff           = 0x990d4u; // gpu_cc_cx_gmu_clk (clk_branch2_aon_ops: NEVER disable!)
static constexpr uint64_t kA825GpuccCxoCbcrOff             = 0x990e4u; // gpu_cc_cxo_clk (clk_branch2_ops)
static constexpr uint64_t kA825GpuccHubCxIntCbcrOff        = 0x990e8u; // gpu_cc_hub_cx_int_clk (clk_branch2_aon_ops: NEVER disable!)
static constexpr uint64_t kA825GpuccMemnocGfxCbcrOff       = 0x990f4u; // gpu_cc_memnoc_gfx_clk (clk_branch2_ops, unused)
static constexpr uint64_t kA825GpuccCxAccuShiftCbcrOff     = 0x9910cu; // gpu_cc_cx_accu_shift_clk (clk_branch2_ops, unused)
static constexpr uint64_t kA825GpuccDpmCbcrOff             = 0x99110u; // gpu_cc_dpm_clk (clk_branch2_ops, unused)
static constexpr uint64_t kA825GpuccHubAonCbcrOff          = 0x993e8u; // gpu_cc_hub_aon_clk (clk_branch2_aon_ops: NEVER disable!)
static constexpr uint64_t kA825GpuccHubClkSrcCmdOff        = 0x993ecu; // gpu_cc_hub_clk_src CMD_RCGR
static constexpr uint64_t kA825GpuccHubClkSrcCfgOff        = 0x993f0u; // gpu_cc_hub_clk_src CFG_RCGR
static constexpr uint32_t kA825GpuccHubClkSrc200MhzCfg     = 0x0505u;  // gpll0_out_main (cfg=5) / 3 (pre_div=5) = 200 MHz
static constexpr uint64_t kA825GpuccSmmuCbcrOff            = 0x97000u; // gpu_cc_hlos1_vote_gpu_smmu_clk (clk_branch2_ops)
static constexpr uint64_t kA825GccQmipGpuAhbCbcrOff        = 0x71008u; // gcc_qmip_gpu_ahb_clk (clk_branch2_ops, hwcg bit 1, unused)
static constexpr uint64_t kA825GccGpuMemnocCbcrOff         = 0x71010u; // gcc_gpu_gemnoc_gfx_clk (clk_branch2_ops, hwcg bit 1)
static constexpr uint64_t kA825GccGpuGpll0CphCbcrOff       = 0x71150u; // gcc_gpu_gpll0_cph_clk_src (clk_branch2_ops, BRANCH_HALT_SKIP)
static constexpr uint64_t kA825GccGpuGpll0DivCphCbcrOff    = 0x71154u; // gcc_gpu_gpll0_div_cph_clk_src (clk_branch2_ops, BRANCH_HALT_SKIP, unused)
static constexpr uint64_t kA825GccGpuAxiCbcrOff            = 0x71158u; // gcc_ddrss_gpu_axi_clk (clk_branch2_aon_ops: NEVER disable!)
static constexpr uint64_t kA825GccGpuSmmuVoteCbcrOff       = 0x7d000u; // gcc_gpu_smmu_vote_clk (clk_branch2_ops, unused)

static constexpr uint32_t kA825ScmMaskBase                 = 0x9u;     // BIT(0)|BIT(3) (Modes 0/1/2A)
static constexpr uint32_t kA825ScmMaskWithBcl              = 0xBu;     // BIT(0)|BIT(1)|BIT(3) (stock gen8_scm_gpu_init_cx_regs for Gen8.6.0!)
static constexpr uint32_t kA825HfiMsgFeatureCtrl           = 11u;      // HFI_H2F_MSG_FEATURE_CTRL
static constexpr uint32_t kA825HfiFeatureIfpc              = 9u;       // HFI_FEATURE_IFPC
static constexpr uint32_t kA825HfiFeatureBcl               = 11u;      // HFI_FEATURE_BCL (gen8_hfi_send_bcl_feature_ctrl)
static constexpr uint32_t kA825DefaultBclData              = 1u;       // adreno_gpu_core_gen8_6_0 + 0xd0
static constexpr uint32_t kA825HfiMsgGxBwPerfVote          = 30u;      // HFI_H2F_MSG_GX_BW_PERF_VOTE
static constexpr uint32_t kA825HfiMsgPrepareSlumber        = 33u;      // HFI_H2F_MSG_PREPARE_SLUMBER (3 dwords)
static constexpr uint32_t kA825PrepSlumberBwAbDisabled     = UINT32_C(0xffff0000); // adreno_gmu_bus_ab_quantize(0) when ab_vote_en==0

static constexpr uint8_t  kA825Mode2bFlagScmBclOk          = (1u << 0);
static constexpr uint8_t  kA825Mode2bFlagHfiBclOk          = (1u << 1);
static constexpr uint8_t  kA825Mode2bFlagGxHwcgOk          = (1u << 2);
static constexpr uint8_t  kA825Mode2bFlagHubClkOk          = (1u << 3);
static constexpr uint8_t  kA825Mode2bFlagPwrupPreMe        = (1u << 4);
static constexpr uint8_t  kA825Mode2bFlagGmuClkOk          = (1u << 5); // gpu_cc_pll0 locked + gpu_cc_gmu_clk_src = 500 MHz

static constexpr uint32_t kA825IfpcIdleGraceSleepMs        = 500u;     // 500 ms idle in S2Idle/panel-off
static constexpr uint32_t kA825IfpcIdleGraceAwakeMs        = 1500u;    // 1500 ms completely idle while awake
static constexpr uint32_t kA825OobAckTimeoutMs             = 100u;     // gen8_gmu_oob_set 100 ms ACK timeout
static constexpr uint32_t kA825CxSlumberTimeoutMs          = 100u;     // gen8_gmu_power_off poll timeout
static constexpr uint32_t kA825GxPowerOnTimeoutMs          = 20u;      // GX power-up settle poll
static constexpr uint32_t kA825DefaultRestoreOpp           = 5u;       // 688 MHz cool active OPP
static constexpr uint32_t kA825DefaultRestoreBw            = 7u;       // 10.7 GB/s cool active BW

static constexpr size_t   kA825PwrupReglistCapBytes        = 2048u;    // IOVA 0x50800..0x50fff
static constexpr size_t   kA825PwrupReglistExpectedBytes   = 1512u;    // 16 + 81*8 + 22*8 + 56*12

// ============================================================================
// 3. Boot-Arg Resolution (Single-Boot Bisect & Kill-Switch)
// ============================================================================
// Rules:
//   - Explicit `tb376fc-gpu-ifpc=0` ALWAYS forces exact kill-switch (even if a1-tier >= 2).
//   - Explicit `tb376fc-gpu-ifpc=1` selects GX IFPC + guarded OOB_GPU release only.
//   - Explicit `tb376fc-gpu-ifpc=2` selects Mode 2A (GX IFPC + OOB_GPU + HFI (idleOpp=1, bwIdx=0)).
//   - Explicit `tb376fc-gpu-ifpc>=3` selects Mode 2B (strictly opt-in: GMU Slumber msg 33 + CX GDSC collapse).
//   - Without explicit `tb376fc-gpu-ifpc`: a1Tier >= 2 enables Mode 2A (NEVER auto-enables Mode 2B!).
static inline uint32_t tb376fcA825ResolveIfpcMode(
    bool hasExplicitIfpc,
    uint32_t explicitIfpc,
    uint32_t a1Tier) {
    if (hasExplicitIfpc) {
        if (explicitIfpc == 0u) return kA825IfpcModeOff;
        if (explicitIfpc == 1u) return kA825IfpcModeGxOob;
        if (explicitIfpc == 2u) return kA825IfpcModeSlumber;
        return kA825IfpcModeCxSlumber;
    }
    return (a1Tier >= 2u) ? kA825IfpcModeSlumber : kA825IfpcModeOff;
}

// S2Idle standby state classifier: S2IDLE_WAKING (4) immediately wakes GPU in parallel with panel!
static inline bool tb376fcA825IsStandbyAsleep(uint32_t panelOn, uint32_t s2State) {
    if (s2State == 4u) return false;
    return (panelOn == 0u) || (s2State == 3u);
}

static inline void tb376fcA825BuildIfpcFeatureCtrlWords(uint32_t ifpcHyst, uint32_t outWords[4]) {
    outWords[0] = 0u;  // filled by hfiSendWait header (seq<<20 | 4<<8 | 11)
    outWords[1] = kA825HfiFeatureIfpc;
    outWords[2] = 1u;  // enable = 1
    outWords[3] = ifpcHyst;
}

// Stock msm_kgsl.ko gen8_hfi_send_bcl_feature_ctrl (0x5cc34): msg 11, feature 11, enable 1, data=1.
static inline void tb376fcA825BuildBclFeatureCtrlWords(uint32_t bclData, uint32_t outWords[4]) {
    outWords[0] = 0u;
    outWords[1] = kA825HfiFeatureBcl;
    outWords[2] = 1u;
    outWords[3] = bclData;
}

// Stock msm_kgsl.ko gen8_gmu_power_off (0x5ab18..0x5ab3c) + gen80600_gmu.bin (0x14b88..0x14bac):
// adreno_gmu_bus_ab_quantize(0) returns 0xffff0000 when ab_vote_en==0 -> bw = 0xffff0000 | (bwIdx & 0xff).
static inline uint32_t tb376fcA825EncodePrepareSlumberBw(uint32_t bwIdx) {
    return kA825PrepSlumberBwAbDisabled | (bwIdx & 0xffu);
}

// ============================================================================
// 4. Stock Gen8.6.0 pwrup_reglist Packing (IOVA 0x00050800, __TEXT,__const tables)
// ============================================================================
static inline size_t tb376fcA825BuildPwrupReglist(
    uint8_t *buf,
    size_t capBytes,
    uint32_t (*readReg)(void *ctx, uint32_t reg),
    void (*writeReg)(void *ctx, uint32_t reg, uint32_t val),
    void *ctx,
    bool applyGmemProtectOverride,
    uint32_t gmemProtectVal) {
    // Exact stock TB376FC msm_kgsl.ko .rodata tables (0 bytes __DATA!)
    static const uint32_t kIfpcRegs[81] = {
        0x00440u, 0x0058fu, 0x005ecu, 0x0ae02u, 0x0ae12u, 0x0ae13u, 0x0ae08u, 0x0ae09u,
        0x0ae0au, 0x0ae0fu, 0x0b604u, 0x0b600u, 0x0b602u, 0x0b607u, 0x0b608u, 0x0b609u,
        0x0b60au, 0x0b60bu, 0x0b60cu, 0x0b60du, 0x0b60eu, 0x0b60fu, 0x0b610u, 0x0b611u,
        0x0b612u, 0x0b613u, 0x0b614u, 0x0b615u, 0x0b616u, 0x0b617u, 0x0b618u, 0x0b619u,
        0x00850u, 0x00851u, 0x00852u, 0x00853u, 0x00854u, 0x00855u, 0x00856u, 0x00857u,
        0x00858u, 0x00859u, 0x0085au, 0x0085bu, 0x0085cu, 0x0085du, 0x0085eu, 0x0085fu,
        0x00860u, 0x00861u, 0x00862u, 0x00863u, 0x00864u, 0x00865u, 0x00866u, 0x00867u,
        0x00868u, 0x00869u, 0x0086au, 0x0086bu, 0x0086cu, 0x0086du, 0x0086eu, 0x0086fu,
        0x00870u, 0x00871u, 0x00872u, 0x00873u, 0x00874u, 0x00875u, 0x00876u, 0x00877u,
        0x00878u, 0x00879u, 0x0087au, 0x0087bu, 0x0087cu, 0x0087du, 0x0087eu, 0x0088fu,
        0x008b6u
    };
    static const uint32_t kDynRegs[22] = {
        0x00e01u, 0x00e10u, 0x00e12u, 0x00e04u, 0x00f01u, 0x00f02u, 0x00f08u, 0x00f09u,
        0x00f0au, 0x00f0bu, 0x00e16u, 0x00e06u, 0x00e07u, 0x00e08u, 0x00e09u, 0x00e11u,
        0x00df0u, 0x08f00u, 0x0ae6bu, 0x0ae10u, 0x0ae11u, 0x0ae6du
    };
    struct ExtEntry { uint32_t reg; uint32_t pipeMask; };
    static const ExtEntry kExtRegs[28] = {
        { 0x008b4u, 0xfeu }, { 0x008b8u, 0xfeu }, { 0x0084eu, 0x0eu }, { 0x008afu, 0x0eu },
        { 0x08600u, 0x06u }, { 0x08700u, 0x06u }, { 0x08702u, 0x06u }, { 0x08e07u, 0x02u },
        { 0x08e08u, 0x02u }, { 0x08f00u, 0x02u }, { 0x08f01u, 0x02u }, { 0x08f02u, 0x02u },
        { 0x08e09u, 0x02u }, { 0x08e0au, 0x02u }, { 0x08e50u, 0x02u }, { 0x09741u, 0x06u },
        { 0x09e50u, 0x06u }, { 0x09f20u, 0x06u }, { 0x09e22u, 0x06u }, { 0x09e23u, 0x06u },
        { 0x09e0au, 0x06u }, { 0x09e0du, 0x06u }, { 0x09e64u, 0x06u }, { 0x0a639u, 0x06u },
        { 0x0a63au, 0x06u }, { 0x0a63bu, 0x06u }, { 0x0a63cu, 0x06u }, { 0x0a600u, 0x06u }
    };

    if (!buf || !readReg || !writeReg || capBytes < kA825PwrupReglistExpectedBytes) {
        return 0u;
    }
    tb376fcA825ZeroBytes(buf, capBytes);

    auto wrU32 = [&](size_t off, uint32_t v) {
        buf[off + 0u] = static_cast<uint8_t>(v & 0xffu);
        buf[off + 1u] = static_cast<uint8_t>((v >> 8) & 0xffu);
        buf[off + 2u] = static_cast<uint8_t>((v >> 16) & 0xffu);
        buf[off + 3u] = static_cast<uint8_t>((v >> 24) & 0xffu);
    };

    // Ensure aperture 0 before reading global IFPC & dynamic lists
    writeReg(ctx, kA825RegCpApertureCntlHost, 0u);
    buf[12] = 81u;  // ifpc_list_len
    buf[13] = 22u;  // dynamic_list_len
    size_t pos = 16u;

    for (uint32_t i = 0u; i < 81u; ++i) {
        wrU32(pos + 0u, kIfpcRegs[i]);
        wrU32(pos + 4u, readReg(ctx, kIfpcRegs[i]));
        pos += 8u;
    }
    for (uint32_t i = 0u; i < 22u; ++i) {
        wrU32(pos + 0u, kDynRegs[i]);
        wrU32(pos + 4u, readReg(ctx, kDynRegs[i]));
        pos += 8u;
    }

    // Pipe-apertured extended list (pipes 1..7 skipping LPAC pipe 3 -> 56 triples)
    uint16_t extCount = 0u;
    uint32_t curAp = 0u;
    for (uint32_t pipe = 1u; pipe < 8u; ++pipe) {
        if (pipe == 3u) continue;  // LPAC not enabled
        const uint32_t pBit = (1u << pipe);
        const uint32_t ap = (pipe << 12);
        for (uint32_t i = 0u; i < 28u; ++i) {
            if ((kExtRegs[i].pipeMask & pBit) == 0u) continue;
            if (pos + 12u > capBytes) break;
            if (curAp != ap) {
                writeReg(ctx, kA825RegCpApertureCntlHost, ap);
                curAp = ap;
            }
            uint32_t val = readReg(ctx, kExtRegs[i].reg);
            if (applyGmemProtectOverride && pipe == 1u && kExtRegs[i].reg == kA825RegRbGcGmemProtect) {
                val = gmemProtectVal;
            }
            wrU32(pos + 0u, ap);
            wrU32(pos + 4u, kExtRegs[i].reg);
            wrU32(pos + 8u, val);
            pos += 12u;
            extCount++;
        }
    }
    if (curAp != 0u) {
        writeReg(ctx, kA825RegCpApertureCntlHost, 0u);
    }
    buf[14] = static_cast<uint8_t>(extCount & 0xffu);
    buf[15] = static_cast<uint8_t>((extCount >> 8) & 0xffu);
    return pos;
}

// ============================================================================
// 5. Pure-Logic IFPC / Guarded OOB_GPU / Mode 2A BW=0 / Mode 2B CX Slumber
// ============================================================================
enum Tb376fcA825IfpcIdleRc : int32_t {
    kA825IfpcIdleNoopDisabled            = 0,
    kA825IfpcIdleAlreadySleeping         = 1,
    kA825IfpcIdleEnteredOobRelease       = 2,
    kA825IfpcIdleEnteredSlumber          = 3,
    kA825IfpcIdleGracePending            = 4,
    kA825IfpcIdleEnteredCxSlumber        = 5,
    kA825IfpcIdleEnteredCxSuspendFallback = 6,
    kA825IfpcIdleRejectActiveSubmits     = -1,
    kA825IfpcIdleRejectRingPending       = -2,
    kA825IfpcIdleRejectRecovering        = -3,
};

struct Tb376fcA825IfpcHwOps {
    void *ctx;
    uint32_t (*readReg)(void *ctx, uint32_t reg);
    void (*writeReg)(void *ctx, uint32_t reg, uint32_t val);
    void (*delayUs)(void *ctx, uint32_t us);
    int (*hfiVotePerfBw)(void *ctx, uint32_t oppIdx, uint32_t bwIdx, uint32_t *outFwErr);
    void (*setOobHeldAtomic)(void *ctx, bool held);
    // Optional Mode 2B (tb376fc-gpu-ifpc=3) callbacks (nullptr for Mode 0/1/2A):
    int (*hfiPrepareSlumber)(void *ctx, uint32_t bwIdx, uint32_t perfLvl, uint32_t *outFwErr);
    bool (*cxClksGdscOff)(void *ctx, uint32_t *outCxGdsc, uint32_t *outHwCtrl);
    int (*warmRebootGmu)(void *ctx);
    void (*cxCheckpoint)(void *ctx, uint32_t step, uint32_t a, uint32_t b);
};

// Compact POD state (<= 128 B, embedded inside A825CoreState gA825)
struct Tb376fcA825IfpcState {
    uint32_t mode;
    int32_t  hfiIfpcRc;
    uint32_t hfiIfpcFwErr;
    uint32_t pwrupBytes;
    uint32_t inFlightSubmitOps;
    uint32_t oobReleaseCount;
    uint32_t oobWakeCount;
    uint32_t oobRejectBusyCount;
    uint32_t oobWakeFails;
    uint32_t slumberEnterCount;
    uint32_t slumberWakeCount;
    uint32_t slumberFallbackCount;
    uint32_t restoreOpp;
    uint32_t restoreBw;
    uint32_t idleMs;
    uint32_t lastLogMask;
    uint32_t savedGmuLogStream;
    uint32_t cxEnterCount;
    uint32_t cxWakeCount;
    uint32_t cxSuspendFallbackCount;
    uint32_t cxFailA;         // Mode 2B fail diag reg A (Step2: 0x1f7e9, Step3: slot, Step4: pRc, Step5: 0x23b0c, Step6: 0x14004, Step7: 0x3c46)
    uint32_t cxFailB;         // Mode 2B fail diag reg B (Step2: 0x1f7e8, Step3: slotVal, Step4: fwErr, Step5: 0x1f7e9, Step6: 0x23b08, Step7: 0x3c45)
    uint32_t cxFailC;         // Mode 2B fail diag reg C (Step2: 0x23b0c, Step3: 0x1f7e9, Step4: 0x1f7e9, Step5: 0x1f7e8, Step6: 0x14101, Step7: 0x14004)
    uint32_t cxFailD;         // Mode 2B fail diag reg D (Step2: 0x1f824, Step3: 0x1f7e8, Step4: 0x23b0c, Step5: 0x1f992, Step6: 0x23b0c, Step7: 0x23b0c)
    uint64_t totalSleepMs;
    uint64_t sleepEnterNs;
    uint8_t  oobHeld;
    uint8_t  slumberActive;
    uint8_t  oobWakeRestoredIrq;
    uint8_t  oobWakeRestoredGbif;
    uint8_t  slumberOppZeroOk;
    uint8_t  slumberBwZeroOk;
    uint8_t  slumberBlocked;  // Latch 1 if GMU rejects HFI slumber/CX collapse so we never spam/wedge GMU!
    uint8_t  cxCollapsed;     // Mode 2B: 1 when CX GDSC collapsed / GMU in reset -> wake runs warmRebootGmu!
    uint8_t  cxGdscOffConfirmed;
    uint8_t  cxLastFailStep;
    uint8_t  cxConsecFails;
    uint8_t  mode2bFlags;     // kA825Mode2bFlag* bitmask (ScmBclOk|HfiBclOk|GxHwcgOk|HubClkOk|PwrupPreMe|GfxRailDropped)
};

static_assert(sizeof(Tb376fcA825IfpcState) <= 128u, "Keep IFPC state compact for __DATA budget");

// Hard safety predicate: NEVER release OOB_GPU if mode==0, !oobHeld, activeSubmits>0, rptr!=wptr, bvRptr!=wptr, or recovering!
static inline bool tb376fcA825IfpcCanReleaseOob(
    uint32_t mode,
    bool oobHeld,
    uint32_t activeSubmits,
    uint32_t rptr,
    uint32_t bvRptr,
    uint32_t wptr,
    bool recovering) {
    if (mode < kA825IfpcModeGxOob) return false;
    if (!oobHeld) return false;
    if (recovering) return false;
    if (activeSubmits > 0u) return false;
    if (rptr != wptr || bvRptr != wptr) return false;
    return true;
}

// Stock msm_kgsl.ko gen8_complete_rpmh_votes (0x5a438): poll 10 RSCC TCSM DRV0 status regs bit 0 == 1.
static inline bool tb376fcA825CompleteRpmhVotes(
    const Tb376fcA825IfpcHwOps *ops,
    uint32_t timeoutMsPerSlot,
    uint32_t *outFailSlot = nullptr,
    uint32_t *outFailVal = nullptr) {
    static const uint32_t kTcsmRegs[kA825RsccTcsmDrv0Count] = {
        0x1434au, 0x143f2u, 0x1449au, 0x14542u, 0x145eau,
        0x14692u, 0x1473au, 0x147e2u, 0x1488au, 0x14932u
    };
    if (!ops || !ops->readReg) return false;
    const uint32_t maxPolls = (timeoutMsPerSlot > 0u) ? (timeoutMsPerSlot * 20u) : 20u;
    for (uint32_t s = 0u; s < kA825RsccTcsmDrv0Count; ++s) {
        bool ok = false;
        uint32_t lastVal = 0u;
        for (uint32_t i = 0u; i < maxPolls; ++i) {
            lastVal = ops->readReg(ops->ctx, kTcsmRegs[s]);
            if ((lastVal & 1u) != 0u) {
                ok = true;
                break;
            }
            if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
        }
        if (!ok) {
            if (outFailSlot) *outFailSlot = s;
            if (outFailVal) *outFailVal = lastVal;
            return false;
        }
    }
    return true;
}

// Stock msm_kgsl.ko gen8_rscc_sleep_sequence (0x56788):
//   0x1f800=1 -> save 0x1f9c9 -> 0x23b07=1 -> poll rscc+0x10 (0x14004) bit 16 == 1 -> 0x23b07=0
static inline bool tb376fcA825RsccSleepSequence(
    Tb376fcA825IfpcState *st,
    const Tb376fcA825IfpcHwOps *ops) {
    if (!st || !ops || !ops->readReg || !ops->writeReg) return false;
    ops->writeReg(ops->ctx, kA825RegGmuCm3Sysreset, 1u);
    st->savedGmuLogStream = ops->readReg(ops->ctx, kA825RegGmuLogStream);
    ops->writeReg(ops->ctx, kA825RegGmuRsccControlReq, 1u);
    bool ok = false;
    for (uint32_t i = 0u; i < 40u; ++i) {
        if ((ops->readReg(ops->ctx, kA825RegRsccSleepStatus) & kA825BitRsccSleepDone) != 0u) {
            ok = true;
            break;
        }
        if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
    }
    if (!ok) {
        for (uint32_t ms = 2u; ms < kA825CxSlumberTimeoutMs; ++ms) {
            if ((ops->readReg(ops->ctx, kA825RegRsccSleepStatus) & kA825BitRsccSleepDone) != 0u) {
                ok = true;
                break;
            }
            if (ops->delayUs) ops->delayUs(ops->ctx, 1000u);
        }
    }
    ops->writeReg(ops->ctx, kA825RegGmuRsccControlReq, 0u);
    return ok;
}

// Stock msm_kgsl.ko gen8_rscc_wakeup_sequence (0x56628):
//   0x23b07=2 -> poll 0x23b08 bit 1 == 1 -> poll rscc+0x404 (0x14101) == 0 -> 0x23b07=0
static inline bool tb376fcA825RsccWakeupSequence(const Tb376fcA825IfpcHwOps *ops) {
    if (!ops || !ops->readReg || !ops->writeReg) return false;
    ops->writeReg(ops->ctx, kA825RegGmuRsccControlReq, 2u);
    bool acked = false;
    for (uint32_t i = 0u; i < 40u; ++i) {
        if ((ops->readReg(ops->ctx, kA825RegGmuRsccControlAck) & 2u) != 0u) {
            acked = true;
            break;
        }
        if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
    }
    if (!acked) {
        for (uint32_t ms = 2u; ms < kA825CxSlumberTimeoutMs; ++ms) {
            if ((ops->readReg(ops->ctx, kA825RegGmuRsccControlAck) & 2u) != 0u) {
                acked = true;
                break;
            }
            if (ops->delayUs) ops->delayUs(ops->ctx, 1000u);
        }
    }
    bool seqDone = false;
    if (acked) {
        for (uint32_t i = 0u; i < 40u; ++i) {
            if (ops->readReg(ops->ctx, kA825RegRsccSeqBusyDrv0) == 0u) {
                seqDone = true;
                break;
            }
            if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
        }
        if (!seqDone) {
            for (uint32_t ms = 2u; ms < kA825CxSlumberTimeoutMs; ++ms) {
                if (ops->readReg(ops->ctx, kA825RegRsccSeqBusyDrv0) == 0u) {
                    seqDone = true;
                    break;
                }
                if (ops->delayUs) ops->delayUs(ops->ctx, 1000u);
            }
        }
    }
    ops->writeReg(ops->ctx, kA825RegGmuRsccControlReq, 0u);
    return acked && seqDone;
}

// Iter 3: On SM8735P live silicon, gpu_cc_cx_gdsc sets BIT(11) RETAIN_FF_ENABLE
// (stock gpucc-tuna.ko flags=0x81), so latching GBIF_HALT_ACK[1:0]=0x3 via 0x03c45=1/2
// persists across full CX GDSC collapse (CFG_GDSCR BIT(15)==1, PWR_ON==0) and neither
// 0x03c45=0 nor 0x03c45=BIT(3) clears it on warm wake, blocking CP_SQE_CNTL (0x00815=1).
// On clean CX Slumber after Step 6, when ALL 4 hardware quiescence invariants already hold:
//   (1) GX is physically power- and clock-collapsed ((0x1f7e8 & 0x3) == 0x3)
//   (2) GMU CM3 is held in hardware SYSRESET ((0x1f800 & 0x1) != 0)
//   (3) RSCC sleep sequence completed ((0x14004 & BIT(16)) != 0)
//   (4) GBIF is not already halted ((0x03c46 & 0x3) == 0)
// zero GX/GMU bus masters can issue GBIF traffic, so skip latching GBIF halt!
static inline bool tb376fcA825CanSkipGbifHaltOnCleanSlumber(
    uint32_t gxPwrClkSt,
    uint32_t cm3Sysreset,
    uint32_t rsccSleepSt,
    uint32_t gbifHaltAck) {
    return ((gxPwrClkSt & kA825MaskGxOff) == kA825MaskGxOff) &&
           ((cm3Sysreset & 1u) != 0u) &&
           ((rsccSleepSt & kA825BitRsccSleepDone) != 0u) &&
           ((gbifHaltAck & kA825MaskGbifHaltAckActive) == 0u);
}

// Stock msm_kgsl.ko gen8_halt_gbif (0x593fc):
//   0x3c45=1 (poll 0x3c46 bit 0) -> 0x3c45=2 (poll 0x3c46 bit 1) -> 0x3c45=0
static inline bool tb376fcA825HaltGbif(const Tb376fcA825IfpcHwOps *ops, bool clientFirst) {
    if (!ops || !ops->readReg || !ops->writeReg) return false;
    auto pollBit = [&](uint32_t mask) -> bool {
        for (uint32_t i = 0u; i < 40u; ++i) {
            if ((ops->readReg(ops->ctx, kA825RegGbifHaltAck) & mask) == mask) return true;
            if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
        }
        for (uint32_t ms = 2u; ms < kA825CxSlumberTimeoutMs; ++ms) {
            if ((ops->readReg(ops->ctx, kA825RegGbifHaltAck) & mask) == mask) return true;
            if (ops->delayUs) ops->delayUs(ops->ctx, 1000u);
        }
        return false;
    };
    bool ok = true;
    if (clientFirst) {
        ops->writeReg(ops->ctx, kA825RegGbifHalt, 1u);
        if (!pollBit(1u)) ok = false;
    }
    ops->writeReg(ops->ctx, kA825RegGbifHalt, 2u);
    if (!pollBit(2u)) ok = false;
    ops->writeReg(ops->ctx, kA825RegGbifHalt, 0u);
    return ok;
}

// Exact stock clk-qcom.ko __clk_rcg2_configure (0xf440..0xf48c) for RCG2 clocks with
// HW_CLK_CTRL_MODE (gpucc-tuna.ko gpu_cc_gmu_clk_src +0xc8=2, gpu_cc_hub_clk_src +0xc8=2):
// Preserves bits outside [4:0] SRC_DIV | [10:8] SRC_SEL | [13:12] MODE | [20] HW_CLK_CTRL
// and ALWAYS sets BIT(20) (HW_CLK_CTRL) so GDSC/GMU HW clock gating works!
static inline uint32_t tb376fcA825BuildRcg2HwCtrlCfg(uint32_t oldCfg, uint32_t srcDivSelCfg) {
    return (oldCfg & kA825Rcg2CfgKeepMask) |
           (srcDivSelCfg & ~kA825Rcg2CfgKeepMask) |
           kA825BitRcg2HwClkCtrl;
}

// Exact stock clk-qcom.ko clk_rcg2_enable (0xc3b8) / clk_rcg2_disable (0xc488):
//   1. clk_rcg2_set_force_enable (0xf144): CMD |= ROOT_EN(BIT 1), poll ROOT_OFF(BIT 31)==0 (500 us)
//   2. __clk_rcg2_configure (0xf238): CFG = (old & 0xffefc8e0) | cfg | HW_CLK_CTRL(BIT 20)
//   3. update_config: CMD |= UPDATE(BIT 0), poll UPDATE==0 (2000 us)
//   4. CMD &= ~ROOT_EN(BIT 1)
static inline bool tb376fcA825Rcg2SwitchHwCtrl(
    uint32_t (*rd32)(void *ctx, uint64_t off),
    void (*wr32)(void *ctx, uint64_t off, uint32_t val),
    void (*delayUs)(void *ctx, uint32_t us),
    void *ctx,
    uint64_t cmdOff,
    uint64_t cfgOff,
    uint32_t srcDivSelCfg) {
    if (!rd32 || !wr32) return false;
    wr32(ctx, cmdOff, rd32(ctx, cmdOff) | kA825BitRcg2CmdRootEn);
    bool rootOn = false;
    for (uint32_t k = 0u; k < 500u; ++k) {
        if ((rd32(ctx, cmdOff) & kA825BitRcg2CmdRootOff) == 0u) {
            rootOn = true;
            break;
        }
        if (delayUs) delayUs(ctx, 1u);
    }
    const uint32_t oldCfg = rd32(ctx, cfgOff);
    wr32(ctx, cfgOff, tb376fcA825BuildRcg2HwCtrlCfg(oldCfg, srcDivSelCfg));
    wr32(ctx, cmdOff, rd32(ctx, cmdOff) | kA825BitRcg2CmdUpdate);
    bool updOk = false;
    for (uint32_t k = 0u; k < 400u; ++k) {
        if ((rd32(ctx, cmdOff) & kA825BitRcg2CmdUpdate) == 0u) {
            updOk = true;
            break;
        }
        if (delayUs) delayUs(ctx, 5u);
    }
    wr32(ctx, cmdOff, rd32(ctx, cmdOff) & ~kA825BitRcg2CmdRootEn);
    return rootOn && updOk;
}

// Stock msm_kgsl.ko kgsl_cx_gdsc_event (0x98f20): GPU_CC_CX_CFG_GDSCR (0x03d99084) BIT(15) == 1
// confirms full GPU_CC_CX headswitch power-down (the ONLY HW event that resets GBIF_HALT_ACK!).
static inline bool tb376fcA825CxGdscPowerDownComplete(uint32_t cfgGdscr) {
    return (cfgGdscr & kA825BitCfgGdscrPwrDownComplete) != 0u;
}

// Stock gpucc-tuna.ko & gcc-tuna.ko clk_branch2_aon_ops (.disable == NULL):
// Software MUST NEVER clear BIT(0) on these 4 AON branch clocks during CX Slumber!
static inline bool tb376fcA825IsAonBranchClock(bool isGcc, uint64_t cbcrOff) {
    if (isGcc) {
        return cbcrOff == kA825GccGpuAxiCbcrOff;
    }
    return (cbcrOff == kA825GpuccCxGmuCbcrOff) ||
           (cbcrOff == kA825GpuccHubCxIntCbcrOff) ||
           (cbcrOff == kA825GpuccHubAonCbcrOff);
}

// Stock msm_kgsl.ko gen8_gmu_register_config (0x57818) + warm-wake pre-SQE safety guard:
// On Gen8 (Adreno 825), writing 0x03c45=0 does NOT clear latched GBIF_HALT_ACK[1:0] (0x03c46==0x3);
// CX GDSC collapse with gpu_cc_hlos1_vote_gpu_smmu_clk (0x97000) gated resets GBIF, and stock
// gen8_gmu_register_config writes 0x03c45 = BIT(3) (0x8) without overwriting it with 0 before
// CP_SQE_CNTL (0x00815)=1. Never unhalt SQE into a still-halted GBIF (instant GX/AHB deadlock!).
static inline bool tb376fcA825VerifyAndClearGbifHalt(
    const Tb376fcA825IfpcHwOps *ops,
    uint32_t *outPreAck = nullptr,
    uint32_t *outPostAck = nullptr) {
    if (!ops || !ops->readReg || !ops->writeReg) return false;
    const uint32_t preAck = ops->readReg(ops->ctx, kA825RegGbifHaltAck);
    if (outPreAck) *outPreAck = preAck;
    if ((preAck & kA825MaskGbifHaltAckActive) == 0u) {
        if (outPostAck) *outPostAck = preAck;
        return true;
    }
    ops->writeReg(ops->ctx, kA825RegGbifHalt, kA825ValGbifHaltGen8Clear);
    uint32_t postAck = preAck;
    for (uint32_t i = 0u; i < 50u; ++i) {
        if (ops->delayUs) ops->delayUs(ops->ctx, 20u);
        postAck = ops->readReg(ops->ctx, kA825RegGbifHaltAck);
        if ((postAck & kA825MaskGbifHaltAckActive) == 0u) {
            if (outPostAck) *outPostAck = postAck;
            return true;
        }
    }
    if (outPostAck) *outPostAck = postAck;
    return false;
}

// Stock msm_kgsl.ko gen8_enable_ahb_timeout_detection (0x517bc..0x51840):
// Writes 0x1b13 (adreno_get_ahb_timeout_val(200MHz, 0x1a90)) to 0x27810..0x27814.
static inline void tb376fcA825EnableAhbTimeoutDetection(const Tb376fcA825IfpcHwOps *ops) {
    if (!ops || !ops->writeReg) return;
    for (uint32_t i = 0u; i < 5u; ++i) {
        ops->writeReg(ops->ctx, kA825RegGmuAhbTimeoutBase + i, kA825ValGmuAhbTimeout200Mhz);
    }
}

// Stock msm_kgsl.ko gen8_start (0x5254c..0x525fc) + adreno_gpu_core_gen8_6_0.hwcg:
// Programs BOTH AO CGC (0x23b09..0x23b0b) AND GX HWCG (0x9a=1, 0x9b=1, 0x9c=1, poll 0x9f bit 0, 0x9a=0).
// Matches gen80600_gmu.bin autonomous IFPC collapse (0x11a6e + 0x5458) which reads/writes 0x9a..0x9f!
static inline bool tb376fcA825EnableGxHwcg(const Tb376fcA825IfpcHwOps *ops) {
    if (!ops || !ops->readReg || !ops->writeReg) return false;
    ops->writeReg(ops->ctx, kA825RegGmuAoCgcMode,  UINT32_C(0x00020000));
    ops->writeReg(ops->ctx, kA825RegGmuAoCgcDelay, UINT32_C(0x00010111));
    ops->writeReg(ops->ctx, kA825RegGmuAoCgcHyst,  UINT32_C(0x00005555));
    ops->writeReg(ops->ctx, kA825RegRbbmClockCntl,     1u);
    ops->writeReg(ops->ctx, kA825RegRbbmClockModeGpmu, 1u);
    ops->writeReg(ops->ctx, kA825RegRbbmClockHystGpmu, 1u);
    bool acked = false;
    for (uint32_t tries = 0u; tries < 3u; ++tries) {
        if (ops->delayUs) ops->delayUs(ops->ctx, 1000u);
        if ((ops->readReg(ops->ctx, kA825RegRbbmClockStatus) & 1u) != 0u) {
            acked = true;
            break;
        }
    }
    ops->writeReg(ops->ctx, kA825RegRbbmClockCntl, 0u);
    return acked;
}

// Stock msm_kgsl.ko gen8_gmu_suspend (0x5848c): if GX is still ON after CM3 reset + GBIF halt,
// toggle gx_clkctl_gx_gdsc (PA 0x03d68024, CFG_GDSCR 0x03d68028 bit 16=ON / bit 15=OFF) ON->OFF
// before RSCC sleep so RSCC never hangs with GX headswitch stuck ON.
static inline bool tb376fcA825ForceGxGdscCollapse(const Tb376fcA825IfpcHwOps *ops) {
    if (!ops || !ops->readReg || !ops->writeReg) return false;
    if ((ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus) & kA825MaskGxOff) != 0u) {
        return true;  // GX already off
    }
    uint32_t gVal = (ops->readReg(ops->ctx, kA825RegGxClkctlGdscr) & ~kA825GxGdscWaitRetMask) |
                    kA825GxGdscWaitRetVal;
    // Enable briefly (SW_COLLAPSE=0), wait CFG_GDSCR bit 16, then disable (SW_COLLAPSE=1), wait bit 15
    ops->writeReg(ops->ctx, kA825RegGxClkctlGdscr, gVal & ~1u);
    for (uint32_t i = 0u; i < 200u; ++i) {
        if ((ops->readReg(ops->ctx, kA825RegGxClkctlCfgGdscr) & (UINT32_C(1) << 16)) != 0u) break;
        if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
    }
    ops->writeReg(ops->ctx, kA825RegGxClkctlGdscr, gVal | 1u);
    for (uint32_t i = 0u; i < 200u; ++i) {
        if ((ops->readReg(ops->ctx, kA825RegGxClkctlCfgGdscr) & (UINT32_C(1) << 15)) != 0u) return true;
        if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
    }
    return ((ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus) & kA825MaskGxOff) != 0u);
}

// Stock gen80600_gmu.bin set_ahb_fence (0x11f94..0x11fca) skips writing AO 0x23b10=0 when its
// freshly-reloaded DRAM shadow is already 0! Explicitly clear 0x23b10 (ALLOW_MODE) on warm wake
// BEFORE the first GX MMIO read (0x00000) so a latched AO FENCE/DROP mode cannot stall AHB.
static inline uint32_t tb376fcA825ClearAoFenceBeforeGx(const Tb376fcA825IfpcHwOps *ops) {
    if (!ops || !ops->readReg || !ops->writeReg) return 0u;
    const uint32_t preFence = ops->readReg(ops->ctx, kA825RegGmuAoFenceCtrl);
    ops->writeReg(ops->ctx, kA825RegGmuAoFenceCtrl, 0u);
    return preFence;
}

// Stock msm_kgsl.ko gen8_rb_start (0x52fe4..0x53028) & gen8_hwsched_cp_init (0x639bc..0x63a08):
// 0x0F400 (RBBM_SECVID_TRUST_CNTL) is AHB-SECURE (gen8_0_0_ahb_secure_gpu_registers .rodata+0x2ddc8)
// and is NEVER read anywhere in msm_kgsl.ko! On warm wake with zapLoaded!=0, unconditionally submit
// CP_SET_SECURE_MODE(0) ({0x70e60001, 0}) and wait until BOTH rptr==wptr AND RBBM_STATUS bit 31==0.
static inline bool tb376fcA825WarmExitSecureMode(
    const Tb376fcA825IfpcHwOps *ops,
    volatile uint32_t *rb0,
    uint32_t rbMask,
    uint32_t *ioWptr,
    bool zapLoaded,
    void (*flushRb)(void *ctx),
    uint32_t *outRptr = nullptr,
    uint32_t *outRbbmSt = nullptr) {
    if (!ops || !ops->readReg || !ops->writeReg || !ioWptr) return false;
    if (!zapLoaded) {
        if (outRptr) *outRptr = ops->readReg(ops->ctx, kA825RegCpRbRptr);
        if (outRbbmSt) *outRbbmSt = ops->readReg(ops->ctx, kA825RegRbbmStatus);
        return true;
    }
    if (!rb0 || rbMask == 0u) return false;
    uint32_t wptr = *ioWptr;
    rb0[wptr & rbMask] = kA825Pkt7SetSecureModeHdr;
    wptr = (wptr + 1u) & rbMask;
    rb0[wptr & rbMask] = 0u;
    wptr = (wptr + 1u) & rbMask;
    *ioWptr = wptr;
    if (flushRb) flushRb(ops->ctx);
    ops->writeReg(ops->ctx, kA825RegCpRbWptr, wptr);

    bool idleOk = false;
    uint32_t lastRptr = 0u;
    uint32_t lastRbbmSt = kA825BitRbbmStatusBusy;
    for (uint32_t us = 0u; us < 200000u; us += 20u) {
        lastRptr = ops->readReg(ops->ctx, kA825RegCpRbRptr);
        lastRbbmSt = ops->readReg(ops->ctx, kA825RegRbbmStatus);
        if (lastRptr == wptr && (lastRbbmSt & kA825BitRbbmStatusBusy) == 0u) {
            idleOk = true;
            break;
        }
        if (ops->delayUs) ops->delayUs(ops->ctx, 20u);
    }
    if (outRptr) *outRptr = lastRptr;
    if (outRbbmSt) *outRbbmSt = lastRbbmSt;
    return idleOk;
}

static inline Tb376fcA825IfpcIdleRc tb376fcA825IfpcTryEnterIdle(
    Tb376fcA825IfpcState *st,
    const Tb376fcA825IfpcHwOps *ops,
    uint32_t activeSubmits,
    uint32_t rptr,
    uint32_t bvRptr,
    uint32_t wptr,
    bool recovering,
    bool isAsleep,
    uint32_t idleMs,
    uint32_t curOpp,
    uint32_t curBw,
    uint32_t idleOppFloor,
    uint32_t idleBwFloor,
    uint32_t *outVotedOpp,
    uint32_t *outVotedBw,
    uint32_t *outCxGdsc = nullptr,
    uint32_t *outHwCtrl = nullptr) {
    if (!st || !ops || st->mode < kA825IfpcModeGxOob) {
        return kA825IfpcIdleNoopDisabled;
    }
    if (recovering) {
        st->oobRejectBusyCount++;
        return kA825IfpcIdleRejectRecovering;
    }
    if (activeSubmits > 0u) {
        st->oobRejectBusyCount++;
        return kA825IfpcIdleRejectActiveSubmits;
    }
    if (st->cxCollapsed) {
        return kA825IfpcIdleAlreadySleeping;
    }

    const uint32_t graceMs = isAsleep ? kA825IfpcIdleGraceSleepMs : kA825IfpcIdleGraceAwakeMs;
    const bool wantCxSlumber = (st->mode >= kA825IfpcModeCxSlumber) && isAsleep && !st->slumberBlocked &&
                               ops->hfiPrepareSlumber && ops->cxClksGdscOff && ops->warmRebootGmu;
    const bool wantBwZero = (st->mode == kA825IfpcModeSlumber) && isAsleep && !st->slumberBlocked;

    // Case A: OOB already released (GX collapsed via IFPC)
    //   - Mode 1 / Mode 2A: NEVER send HFI msg_id=30 after OOB clear (wedges SM8735P GMU ACK!).
    //   - Mode 2B (opt-in): gen8_gmu_power_off starts with OOB_GPU=0, so awake-idle cleanly upgrades to CX Slumber!
    if (!st->oobHeld && !wantCxSlumber) {
        return kA825IfpcIdleAlreadySleeping;
    }

    // Strictly verify ring idle whenever OOB_GPU is held before ANY slumber vote or OOB release!
    if (st->oobHeld && (rptr != wptr || bvRptr != wptr)) {
        st->oobRejectBusyCount++;
        return kA825IfpcIdleRejectRingPending;
    }
    // Mode 2B (tb376fc-gpu-ifpc=3, strictly opt-in S2Idle CX Slumber):
    // NEVER release OOB_GPU, mask RBBM IRQ, or arm autonomous GX IFPC while AWAKE!
    // Boot & interactive UI stay on OOB_GPU=1 + RBBM IRQ intact + Cool DCVS (immune to the
    // D1A/D1B t~17s awake OOB-clear hard reset); Mode 2B only runs when isAsleep==true.
    if (st->mode >= kA825IfpcModeCxSlumber && !isAsleep) {
        return kA825IfpcIdleGracePending;
    }
    if (idleMs < graceMs) {
        return kA825IfpcIdleGracePending;
    }
    // Defense in depth: once Mode 2B latches slumberBlocked=1 (or lacks callbacks), NEVER fall
    // through to an unguarded Mode 1 OOB_GPU_CLEAR with ifpcHyst=0x1680 armed!
    if (st->mode >= kA825IfpcModeCxSlumber && !wantCxSlumber) {
        return kA825IfpcIdleAlreadySleeping;
    }

    // ------------------------------------------------------------------------
    // Mode 2B (tb376fc-gpu-ifpc=3, strictly opt-in, S2Idle ONLY):
    // Exact stock msm_kgsl.ko gen8_gmu_power_off -> CX GDSC collapse!
    // ------------------------------------------------------------------------
    if (wantCxSlumber) {
        auto cp = [&](uint32_t step, uint32_t a, uint32_t b) {
            if (ops->cxCheckpoint) ops->cxCheckpoint(ops->ctx, step, a, b);
        };
        if (st->oobHeld || st->restoreOpp == 0u) {
            st->restoreOpp = (curOpp >= 1u && curOpp <= 11u) ? curOpp : kA825DefaultRestoreOpp;
            st->restoreBw  = (curBw  >= 1u && curBw  <= 11u) ? curBw  : kA825DefaultRestoreBw;
        }
        // Step 1 (S2Idle ONLY): affirm stock gen8_start GMU CX/AO power counters (BCL-aware
        //         0x1fc41 = 0x2604 when SCM(0xB) succeeded else 0x4), then stock gen8_hwsched_power_off
        //         (0x5ec88) RBBM IRQ mask/clear (0x62/0x61/0x6a) + keepalive clear + OOB_GPU_CLEAR.
        //         Because Mode 2B uses stock idle_level=0 (HFI_FEATURE_IFPC omitted -> GMU num_states==1),
        //         OOB_GPU_CLEAR never arms autonomous IFPC (0x1f824=0) and Step 4 PREPARE_SLUMBER
        //         (msg 33 -> 0x0c758 -> 0x0c900 -> 0x125b0 -> 0x0c000(0)) collapses GX GDSC cleanly!
        const uint32_t pwrSel1 = ((st->mode2bFlags & kA825Mode2bFlagScmBclOk) != 0u)
            ? kA825ValGmuPwrCtrSelect1Bcl
            : kA825ValGmuPwrCtrSelect1Base;
        ops->writeReg(ops->ctx, kA825RegGmuPwrCtrSelect1, pwrSel1);
        ops->writeReg(ops->ctx, kA825RegGmuAoGpuCxBusyMask, UINT32_C(0xff000000));
        const uint32_t pwrSel0 = ops->readReg(ops->ctx, kA825RegGmuPwrCtrSelect0);
        ops->writeReg(ops->ctx, kA825RegGmuPwrCtrSelect0, (pwrSel0 & ~UINT32_C(0xff)) | 0x20u);
        ops->writeReg(ops->ctx, kA825RegGmuBootSlumberOption, 1u);
        if (ops->cxCheckpoint) {
            cp(10u, ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState),
               ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus));
        }
        if (st->oobHeld) {
            ops->writeReg(ops->ctx, kA825RegRbbmInt0Mask, 0u);
            ops->writeReg(ops->ctx, kA825RegRbbmIntClearCmd, 0xffffffffu);
            (void)ops->readReg(ops->ctx, kA825RegRbbmInt0Status);
            ops->writeReg(ops->ctx, kA825RegGmuPwrColKeepalive, 0u);
            ops->writeReg(ops->ctx, kA825RegGmuPwrColPreemptKeepalive, 0u);
            st->oobHeld = 0u;
            if (ops->setOobHeldAtomic) {
                ops->setOobHeldAtomic(ops->ctx, false);
            }
            ops->writeReg(ops->ctx, kA825RegGmuHost2GmuIntrSet, kA825BitOobGpuClear);
            st->oobReleaseCount++;
        } else {
            // Defensive retry after prior Step 2/3 abort while OOB_GPU=0:
            // NEVER touch GX registers (0x62/0x61/0x6a) while OOB_GPU=0; clear CX keepalives only!
            ops->writeReg(ops->ctx, kA825RegGmuPwrColKeepalive, 0u);
            ops->writeReg(ops->ctx, kA825RegGmuPwrColPreemptKeepalive, 0u);
        }
        if (ops->cxCheckpoint) {
            if (ops->delayUs) ops->delayUs(ops->ctx, 2000u);
            cp(11u, ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState),
               ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus));
        }

        // Step 2: stock msm_kgsl.ko gen8_gmu_wait_for_lowest_idle (0x571b0..0x571e8):
        //   - idle_level == 0 (Non-IFPC CX Slumber): 0x1f7e9 == 0 (GPU_HW_ACTIVE) -> return 0 immediately!
        //   - idle_level == 3 (IFPC): 0x1f7e9 == 3 && (0x1f7e8 & 3) != 0.
        bool lowestIdle = false;
        uint32_t lastPwrSt = 0u;
        uint32_t lastGxSt = 0u;
        auto isLowestState = [](uint32_t pwrSt, uint32_t gxSt) -> bool {
            return (pwrSt == 0u) || (pwrSt == 3u && (gxSt & kA825MaskGxOff) != 0u);
        };
        for (uint32_t i = 0u; i < 40u; ++i) {
            lastPwrSt = ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState);
            lastGxSt  = ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus);
            if (isLowestState(lastPwrSt, lastGxSt)) { lowestIdle = true; break; }
            if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
        }
        if (!lowestIdle) {
            for (uint32_t ms = 2u; ms < kA825CxSlumberTimeoutMs; ++ms) {
                lastPwrSt = ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState);
                lastGxSt  = ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus);
                if (isLowestState(lastPwrSt, lastGxSt)) { lowestIdle = true; break; }
                if (ops->delayUs) ops->delayUs(ops->ctx, 1000u);
            }
        }
        cp(2u, lastPwrSt, lastGxSt);
        if (!lowestIdle) {
            // Pre-slumber safe abort: capture live GMU regs BEFORE latching keepalive/busy-mask guard!
            st->cxLastFailStep = 2u;
            st->cxFailA = lastPwrSt;
            st->cxFailB = lastGxSt;
            st->cxFailC = ops->readReg(ops->ctx, kA825RegGmuAoCm3Status);
            st->cxFailD = ops->readReg(ops->ctx, kA825RegGmuPwrColInterFrameHyst);
            // Safety latch: block asynchronous late GX IFPC collapse after pre-slumber abort!
            ops->writeReg(ops->ctx, kA825RegGmuPwrColKeepalive, 1u);
            ops->writeReg(ops->ctx, kA825RegGmuAoGpuCxBusyMask, 0u);
            st->cxConsecFails++;
            st->slumberFallbackCount++;
            if (st->cxConsecFails >= 2u) st->slumberBlocked = 1u;
            return kA825IfpcIdleEnteredOobRelease;
        }

        // Step 3: gen8_complete_rpmh_votes (2 ms per TCSM DRV0 status slot)
        uint32_t tcsmFailSlot = 0u;
        uint32_t tcsmFailVal = 0u;
        const bool rpmhOk = tb376fcA825CompleteRpmhVotes(ops, 2u, &tcsmFailSlot, &tcsmFailVal);
        if (ops->cxCheckpoint) {
            cp(3u, rpmhOk ? 1u : (UINT32_C(0x80000000) | tcsmFailSlot),
               rpmhOk ? ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus) : tcsmFailVal);
        }
        if (!rpmhOk) {
            st->cxLastFailStep = 3u;
            st->cxFailA = tcsmFailSlot;
            st->cxFailB = tcsmFailVal;
            st->cxFailC = ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState);
            st->cxFailD = ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus);
            ops->writeReg(ops->ctx, kA825RegGmuPwrColKeepalive, 1u);
            ops->writeReg(ops->ctx, kA825RegGmuAoGpuCxBusyMask, 0u);
            st->cxConsecFails++;
            st->slumberFallbackCount++;
            if (st->cxConsecFails >= 2u) st->slumberBlocked = 1u;
            return kA825IfpcIdleEnteredOobRelease;
        }

        // Step 4: Write 0x1fc10=0, send HFI_H2F_MSG_PREPARE_SLUMBER (msg_id=33, {hdr, bw=0xffff0001, perf=1}),
        //         then write 0x23b10=0 and 0x1f7ed=1 (exact gen8_gmu_power_off 0x5ab18..0x5ab84!)
        const uint32_t prepPerf = (idleOppFloor >= 1u && idleOppFloor <= 11u) ? idleOppFloor : 1u;
        const uint32_t prepBw   = tb376fcA825EncodePrepareSlumberBw(1u);  // 0xffff0001 (AB disabled, IB=1)
        ops->writeReg(ops->ctx, kA825RegGmuBootSlumberOption, 0u);
        uint32_t fwErr = 0u;
        const int pRc = ops->hfiPrepareSlumber(ops->ctx, prepBw, prepPerf, &fwErr);
        ops->writeReg(ops->ctx, kA825RegGmuAoFenceCtrl, 0u);
        ops->writeReg(ops->ctx, kA825RegGmuRpmhCtrl, 1u);
        if (ops->cxCheckpoint) {
            const uint32_t post4B = (fwErr != 0u)
                ? fwErr
                : ((ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState) << 16) |
                   (ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus) & 0xffffu));
            cp(4u, static_cast<uint32_t>(pRc), post4B);
        }

        bool cleanSlumber = (pRc == 0 && fwErr == 0u);
        uint8_t failStep = cleanSlumber ? 0u : 4u;
        uint32_t failA = 0u, failB = 0u, failC = 0u, failD = 0u;
        if (!cleanSlumber) {
            failA = static_cast<uint32_t>(pRc);
            failB = fwErr;
            failC = ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState);
            failD = ops->readReg(ops->ctx, kA825RegGmuAoCm3Status);
        }
        bool rsccSlept = false;

        // Step 5: gen8_gmu_wait_for_idle (0x23b0c & 0x40000000 == 0, 100 ms)
        if (cleanSlumber) {
            bool cm3Idle = false;
            uint32_t lastCm3St = 0u;
            for (uint32_t i = 0u; i < 40u; ++i) {
                lastCm3St = ops->readReg(ops->ctx, kA825RegGmuAoCm3Status);
                if ((lastCm3St & kA825BitGmuCm3Busy) == 0u) {
                    cm3Idle = true; break;
                }
                if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
            }
            if (!cm3Idle) {
                for (uint32_t ms = 2u; ms < kA825CxSlumberTimeoutMs; ++ms) {
                    lastCm3St = ops->readReg(ops->ctx, kA825RegGmuAoCm3Status);
                    if ((lastCm3St & kA825BitGmuCm3Busy) == 0u) {
                        cm3Idle = true; break;
                    }
                    if (ops->delayUs) ops->delayUs(ops->ctx, 1000u);
                }
            }
            if (cm3Idle) {
                // Defensive AO fence clear after CM3 halts (in case CM3 touched 0x23b10 after HFI ACK)
                ops->writeReg(ops->ctx, kA825RegGmuAoFenceCtrl, 0u);
            }
            if (ops->cxCheckpoint) {
                cp(5u, lastCm3St, ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState));
            }
            if (!cm3Idle) {
                cleanSlumber = false;
                failStep = 5u;
                failA = lastCm3St;
                failB = ops->readReg(ops->ctx, kA825RegGmuRpmhPowerState);
                failC = ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus);
                failD = ops->readReg(ops->ctx, kA825RegGmu2HostIntrInfo);
            }
        }

        // Step 6: gen8_rscc_sleep_sequence (0x1f800=1, save 0x1f9c9, 0x23b07=1, poll rscc+0x10 bit 16, 0x23b07=0)
        if (cleanSlumber) {
            rsccSlept = tb376fcA825RsccSleepSequence(st, ops);
            if (ops->cxCheckpoint) {
                cp(6u, ops->readReg(ops->ctx, kA825RegRsccSleepStatus),
                   ops->readReg(ops->ctx, kA825RegGmuRsccControlAck));
            }
            if (!rsccSlept) {
                cleanSlumber = false;
                failStep = 6u;
                failA = ops->readReg(ops->ctx, kA825RegRsccSleepStatus);
                failB = ops->readReg(ops->ctx, kA825RegGmuRsccControlAck);
                failC = ops->readReg(ops->ctx, kA825RegRsccSeqBusyDrv0);
                failD = ops->readReg(ops->ctx, kA825RegGmuAoCm3Status);
            }
        }

        // Step 7: Iter 3 — On clean CX Slumber, if GX is physically power/clock-off
        //         (0x1f7e8&3==3), CM3 is in SYSRESET (0x1f800&1==1), RSCC is asleep (0x14004 bit 16),
        //         and GBIF is not already halted (0x03c46&3==0), skip gen8_halt_gbif so we do NOT
        //         latch GBIF_HALT_ACK=0x3 across RETAIN_FF_ENABLE CX collapse; otherwise run full
        //         gen8_halt_gbif (0x3c45=1->ack0, 0x3c45=2->ack1, 0x3c45=0).
        if (cleanSlumber) {
            const uint32_t preGxSt   = ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus);
            const uint32_t preCm3Rst = ops->readReg(ops->ctx, kA825RegGmuCm3Sysreset);
            const uint32_t preRsccSt = ops->readReg(ops->ctx, kA825RegRsccSleepStatus);
            const uint32_t preAck    = ops->readReg(ops->ctx, kA825RegGbifHaltAck);
            bool gbifOk = true;
            if (!tb376fcA825CanSkipGbifHaltOnCleanSlumber(preGxSt, preCm3Rst, preRsccSt, preAck)) {
                gbifOk = tb376fcA825HaltGbif(ops, true);
            }
            if (ops->cxCheckpoint) {
                cp(7u, ops->readReg(ops->ctx, kA825RegGbifHaltAck),
                   ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus));
            }
            if (!gbifOk) {
                cleanSlumber = false;
                failStep = 7u;
                failA = ops->readReg(ops->ctx, kA825RegGbifHaltAck);
                failB = ops->readReg(ops->ctx, kA825RegGbifHalt);
                failC = ops->readReg(ops->ctx, kA825RegRsccSleepStatus);
                failD = ops->readReg(ops->ctx, kA825RegGmuAoCm3Status);
            }
        }

        // Stock gen8_gmu_suspend forced-off fallback if Step 4/5/6/7 failed after msg 33 / 0x23b10=0
        if (!cleanSlumber) {
            ops->writeReg(ops->ctx, kA825RegGmuRpmhCtrl, 1u);
            (void)tb376fcA825CompleteRpmhVotes(ops, 1u);
            ops->writeReg(ops->ctx, kA825RegGmuAoSuspendCtrl, 7u);
            ops->writeReg(ops->ctx, kA825RegGmuAoFenceCtrl, 0u);
            ops->writeReg(ops->ctx, kA825RegGmuCm3Sysreset, 1u);
            (void)tb376fcA825HaltGbif(ops, false);
            (void)tb376fcA825ForceGxGdscCollapse(ops);
            if (!rsccSlept) {
                (void)tb376fcA825RsccSleepSequence(st, ops);
            }
            st->cxLastFailStep = failStep;
            st->cxFailA = failA;
            st->cxFailB = failB;
            st->cxFailC = failC;
            st->cxFailD = failD;
            st->cxSuspendFallbackCount++;
            st->slumberFallbackCount++;
            st->slumberBlocked = 1u;  // Stop retrying Mode 2B after forced suspend fallback!
        } else {
            st->cxLastFailStep = 0u;
            st->cxFailA = 0u;
            st->cxFailB = 0u;
            st->cxFailC = 0u;
            st->cxFailD = 0u;
            st->cxConsecFails = 0u;
        }

        // Step 8: Disable GMU IRQs + GPUCC/GCC clocks + Collapse gpu_cc_cx_gdsc (0x03d99080)
        ops->writeReg(ops->ctx, kA825RegGmu2HostIntrMask, 0xffffffffu);
        ops->writeReg(ops->ctx, kA825RegGmuAoIntrMask, 0xffffffffu);
        ops->writeReg(ops->ctx, kA825RegGmu2HostIntrClr, 0xffffffffu);
        ops->writeReg(ops->ctx, kA825RegGmuAoIntrClr, 0xffffffffu);

        uint32_t cxGdscSnap = 0u, hwCtrlSnap = 0u;
        const bool gdscOff = ops->cxClksGdscOff(ops->ctx, &cxGdscSnap, &hwCtrlSnap);
        if (outCxGdsc) *outCxGdsc = cxGdscSnap;
        if (outHwCtrl) *outHwCtrl = hwCtrlSnap;
        cp(8u, cxGdscSnap, hwCtrlSnap);
        st->cxGdscOffConfirmed = gdscOff ? 1u : 0u;
        st->cxCollapsed = 1u;
        st->slumberActive = 1u;
        st->cxEnterCount++;
        st->slumberEnterCount++;
        if (outVotedOpp) *outVotedOpp = 0u;
        if (outVotedBw) *outVotedBw = 0u;
        return cleanSlumber ? kA825IfpcIdleEnteredCxSlumber : kA825IfpcIdleEnteredCxSuspendFallback;
    }

    // ------------------------------------------------------------------------
    // Mode 2A (tb376fc-gpu-ifpc=2, S2Idle):
    // Vote (idleOppFloor=1, bwIdx=0) STRICTLY WHILE OOB_GPU=1 BEFORE releasing OOB_GPU!
    // NEVER votes oppIdx=0 on msg_id=30 (rejected by SM8735P GMU FW!).
    // Graceful fallback: (idleOppFloor, 0) -> (idleOppFloor, idleBwFloor) -> latch slumberBlocked=1.
    // ------------------------------------------------------------------------
    bool enteredSlumber = false;
    if (wantBwZero && !st->slumberActive) {
        st->restoreOpp = (curOpp >= 1u && curOpp <= 11u) ? curOpp : kA825DefaultRestoreOpp;
        st->restoreBw  = (curBw  >= 1u && curBw  <= 11u) ? curBw  : kA825DefaultRestoreBw;
        const uint32_t vOpp = (idleOppFloor >= 1u && idleOppFloor <= 11u) ? idleOppFloor : 1u;
        uint32_t fwErr = 0u;
        uint32_t vBw = 0u;
        int vRc = ops->hfiVotePerfBw ? ops->hfiVotePerfBw(ops->ctx, vOpp, 0u, &fwErr) : -1;
        if (vRc == 0 && fwErr == 0u) {
            st->slumberOppZeroOk = 0u;
            st->slumberBwZeroOk = 1u;
            enteredSlumber = true;
        } else {
            // Graceful fallback: silicon-proven idle floor (idleOppFloor, idleBwFloor)
            st->slumberFallbackCount++;
            fwErr = 0u;
            vBw = (idleBwFloor >= 1u && idleBwFloor <= 11u) ? idleBwFloor : 1u;
            vRc = ops->hfiVotePerfBw ? ops->hfiVotePerfBw(ops->ctx, vOpp, vBw, &fwErr) : -1;
            st->slumberOppZeroOk = 0u;
            st->slumberBwZeroOk = 0u;
            if (vRc == 0 && fwErr == 0u) {
                enteredSlumber = true;
            } else {
                st->slumberBlocked = 1u;  // Stop retrying HFI slumber on this boot
            }
        }
        if (enteredSlumber) {
            st->slumberActive = 1u;
            st->slumberEnterCount++;
            if (outVotedOpp) *outVotedOpp = vOpp;
            if (outVotedBw) *outVotedBw = vBw;
        }
    }

    // Step 2 (Mode 1 & Mode 2A): Release OOB_GPU so GMU collapses GX cleanly!
    // Clear atomic oobHeld BEFORE writing BIT(31) so lock-free primary IRQ handler never touches GX!
    st->oobHeld = 0u;
    if (ops->setOobHeldAtomic) {
        ops->setOobHeldAtomic(ops->ctx, false);
    }
    ops->writeReg(ops->ctx, kA825RegGmuHost2GmuIntrSet, kA825BitOobGpuClear);
    st->oobReleaseCount++;

    return enteredSlumber ? kA825IfpcIdleEnteredSlumber : kA825IfpcIdleEnteredOobRelease;
}

// Restore CX/GMU (Mode 2B warm reboot) OR restore HFI OPP/BW + OOB_GPU_SET (Mode 1/2A).
// MUST be called before ANY GX MMIO touch or command submission!
static inline int tb376fcA825IfpcEnsureAwake(
    Tb376fcA825IfpcState *st,
    const Tb376fcA825IfpcHwOps *ops,
    bool irqAttached,
    uint32_t *outRestoredOpp,
    uint32_t *outRestoredBw) {
    if (!st || !ops) return -1;
    if (st->oobHeld && !st->slumberActive && !st->cxCollapsed) {
        return 0;
    }

    // Mode 2B Wake Path: CX GDSC was collapsed -> perform full GMU + SMMU + GX warm reboot
    // preserving 100% of live BOs, SMMU page tables, and monotonic fences!
    if (st->cxCollapsed) {
        if (!ops->warmRebootGmu) {
            st->oobWakeFails++;
            st->slumberBlocked = 1u;
            return -9;
        }
        const int wRc = ops->warmRebootGmu(ops->ctx);
        if (wRc != 0) {
            st->cxLastFailStep = 9u;
            st->cxFailA = static_cast<uint32_t>(wRc);
            st->oobWakeFails++;
            st->slumberBlocked = 1u;
            return -9;
        }
        const uint32_t rOpp = (st->restoreOpp >= 1u && st->restoreOpp <= 11u)
            ? st->restoreOpp : kA825DefaultRestoreOpp;
        const uint32_t rBw = (st->restoreBw >= 1u && st->restoreBw <= 11u)
            ? st->restoreBw : kA825DefaultRestoreBw;
        st->cxCollapsed = 0u;
        st->slumberActive = 0u;
        st->oobHeld = 1u;
        if (ops->setOobHeldAtomic) {
            ops->setOobHeldAtomic(ops->ctx, true);
        }
        st->cxWakeCount++;
        st->slumberWakeCount++;
        st->oobWakeCount++;
        if (outRestoredOpp) *outRestoredOpp = rOpp;
        if (outRestoredBw) *outRestoredBw = rBw;
        return 0;
    }

    // Step 1 (Mode 2A): If returning from BW=0 Slumber, restore active HFI GX OPP & DDR BW FIRST
    // so GMU has a valid non-zero clock/voltage/DDR target before OOB_GPU_SET powers GX on!
    if (st->slumberActive) {
        const uint32_t rOpp = (st->restoreOpp >= 1u && st->restoreOpp <= 11u)
            ? st->restoreOpp : kA825DefaultRestoreOpp;
        const uint32_t rBw = (st->restoreBw >= 1u && st->restoreBw <= 11u)
            ? st->restoreBw : kA825DefaultRestoreBw;
        uint32_t fwErr = 0u;
        int vRc = ops->hfiVotePerfBw ? ops->hfiVotePerfBw(ops->ctx, rOpp, rBw, &fwErr) : -1;
        uint32_t effOpp = rOpp;
        uint32_t effBw = rBw;
        if (vRc != 0 || fwErr != 0u) {
            fwErr = 0u;
            effOpp = kA825DefaultRestoreOpp;
            effBw = kA825DefaultRestoreBw;
            vRc = ops->hfiVotePerfBw ? ops->hfiVotePerfBw(ops->ctx, effOpp, effBw, &fwErr) : -1;
        }
        if (vRc != 0 || fwErr != 0u) {
            st->oobWakeFails++;
            return -9;
        }
        st->slumberActive = 0u;
        st->slumberWakeCount++;
        if (outRestoredOpp) *outRestoredOpp = effOpp;
        if (outRestoredBw) *outRestoredBw = effBw;
    }

    // Step 2: Re-assert OOB_GPU_SET (0x1f994 BIT(30)) and wait OOB_GPU_ACK (0x1f992 BIT(31))
    if (!st->oobHeld) {
        ops->writeReg(ops->ctx, kA825RegGmuHost2GmuIntrSet, kA825BitOobGpuSet);
        bool acked = false;
        // Fast 50 us polling for first 2 ms (40 iters), then 1000 us polling up to 100 ms total
        for (uint32_t i = 0u; i < 40u; ++i) {
            if ((ops->readReg(ops->ctx, kA825RegGmu2HostIntrInfo) & kA825BitOobGpuAck) != 0u) {
                acked = true;
                break;
            }
            if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
        }
        if (!acked) {
            for (uint32_t ms = 2u; ms < kA825OobAckTimeoutMs; ++ms) {
                if ((ops->readReg(ops->ctx, kA825RegGmu2HostIntrInfo) & kA825BitOobGpuAck) != 0u) {
                    acked = true;
                    break;
                }
                if (ops->delayUs) ops->delayUs(ops->ctx, 1000u);
            }
        }
        if (!acked) {
            st->oobWakeFails++;
            return -9;  // TB376FC_A825_ERR_TIMEOUT
        }
        ops->writeReg(ops->ctx, kA825RegGmu2HostIntrClr, kA825BitOobGpuAck);

        // Verify GX power/clock is ON: (0x1f7e8 & 0x3) == 0
        bool gxUp = false;
        for (uint32_t i = 0u; i < (kA825GxPowerOnTimeoutMs * 20u); ++i) {
            if ((ops->readReg(ops->ctx, kA825RegGmuSptpracPwrClkStatus) & kA825MaskGxOff) == 0u) {
                gxUp = true;
                break;
            }
            if (ops->delayUs) ops->delayUs(ops->ctx, 50u);
        }
        if (!gxUp) {
            st->oobWakeFails++;
            return -9;
        }

        // Defensive post-IFPC-wake verification of RBBM_INT_0_MASK (bit 20) & GBIF LLCC SCID=9
        if (irqAttached) {
            if ((ops->readReg(ops->ctx, kA825RegRbbmInt0Mask) & kA825BitRbbmCpCacheFlushTs) == 0u) {
                ops->writeReg(ops->ctx, kA825RegRbbmInt0Mask, kA825BitRbbmCpCacheFlushTs);
                st->oobWakeRestoredIrq = 1u;
            }
        }
        if (ops->readReg(ops->ctx, kA825RegGbifScid0) == 0u) {
            const uint32_t scid = 9u;
            const uint32_t gbif1 = (scid << 24) | (scid << 18) | (scid << 12) | (scid << 6) | scid;
            const uint32_t gbif0 = 0x100u | (scid << 22) | (scid << 16) | (scid << 10);
            ops->writeReg(ops->ctx, kA825RegGbifScid1, gbif1);
            ops->writeReg(ops->ctx, kA825RegGbifScid0, gbif0);
            st->oobWakeRestoredGbif = 1u;
        }

        if (st->mode >= kA825IfpcModeCxSlumber) {
            ops->writeReg(ops->ctx, kA825RegGmuAoGpuCxBusyMask, 0u);
            ops->writeReg(ops->ctx, kA825RegGmuPwrColKeepalive, 0u);
        }

        st->oobHeld = 1u;
        if (ops->setOobHeldAtomic) {
            ops->setOobHeldAtomic(ops->ctx, true);
        }
        st->oobWakeCount++;
    }

    return 0;
}

// ============================================================================
// 6. Phase-B Standby Poll-Coalescing Pure Helpers (0 __DATA, 0 FP/SIMD)
// ============================================================================
static constexpr uint32_t kA825AutoloopActivePollMs = 1000u;  // 1 Hz awake
static constexpr uint32_t kA825AutoloopSleepPollMs  = 5000u;  // 0.2 Hz parked during S2Idle (even with loop-timeout>0)
static constexpr uint32_t kA825DcvsSleepGracePollMs = 100u;   // 10 Hz only during 500 ms IFPC grace
static constexpr uint32_t kA825DcvsSleepParkedMs    = 2000u;  // 0.5 Hz parked once IFPC/slumber latched

static inline uint32_t tb376fcA825AutoloopSleepMs(uint32_t timeoutSec, bool isAsleep) {
    (void)timeoutSec;
    return isAsleep ? kA825AutoloopSleepPollMs : kA825AutoloopActivePollMs;
}

static inline uint32_t tb376fcA825AutoloopBoundedSleepMs(
    uint32_t timeoutSec,
    uint32_t elapsedMs,
    bool isAsleep) {
    uint32_t sleepMs = tb376fcA825AutoloopSleepMs(timeoutSec, isAsleep);
    if (timeoutSec > 0u) {
        const uint32_t limitMs = timeoutSec * 1000u;
        if (elapsedMs >= limitMs) return 0u;
        const uint32_t remMs = limitMs - elapsedMs;
        if (remMs < sleepMs) sleepMs = remMs;
    }
    return sleepMs;
}

enum Tb376fcA825AutoloopWaitKind : uint32_t {
    kA825AutoloopWaitNone       = 0u,  // timeout already reached (or reboot already requested)
    kA825AutoloopWaitIndefinite = 1u,  // true 0 Hz IOLockSleep (timeoutSec == 0 && hasLock)
    kA825AutoloopWaitDeadline   = 2u,  // exact remaining deadline in one IOLockSleepDeadline (or lockless fallback)
};

struct Tb376fcA825AutoloopWaitPlan {
    Tb376fcA825AutoloopWaitKind kind;
    uint32_t                    sleepMs;
};

static inline Tb376fcA825AutoloopWaitPlan tb376fcA825AutoloopPlanWait(
    uint32_t timeoutSec,
    uint32_t elapsedMs,
    bool isAsleep,
    bool hasLock) {
    if (timeoutSec > 0u) {
        const uint64_t limitMs64 = static_cast<uint64_t>(timeoutSec) * 1000ull;
        if (static_cast<uint64_t>(elapsedMs) >= limitMs64) {
            return { kA825AutoloopWaitNone, 0u };
        }
        const uint64_t remMs64 = limitMs64 - static_cast<uint64_t>(elapsedMs);
        const uint32_t remMs = (remMs64 > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(remMs64);
        if (hasLock) {
            // Single exact IOLockSleepDeadline until timeout expiry (0 intermediate wakeups;
            // woken immediately by tb376fc_a825_wake_autoloop() if USB RBT1 arrives earlier).
            return { kA825AutoloopWaitDeadline, remMs };
        }
        const uint32_t fallbackCap = tb376fcA825AutoloopSleepMs(timeoutSec, isAsleep);
        return { kA825AutoloopWaitDeadline, (remMs < fallbackCap) ? remMs : fallbackCap };
    }
    if (hasLock) {
        // Normal boot (timeoutSec == 0): true 0 Hz indefinite park until tb376fc_a825_wake_autoloop().
        return { kA825AutoloopWaitIndefinite, 0u };
    }
    return { kA825AutoloopWaitDeadline, tb376fcA825AutoloopSleepMs(0u, isAsleep) };
}

static inline uint32_t tb376fcA825DcvsSleepMs(
    bool isAsleep,
    uint32_t ifpcMode,
    bool gpuOobHeld,
    bool slumberActive,
    bool wasActive,
    uint32_t heavyHoldMs) {
    if (isAsleep && ifpcMode >= kA825IfpcModeGxOob && !wasActive) {
        const bool parked = !gpuOobHeld &&
            (ifpcMode < kA825IfpcModeSlumber || slumberActive);
        return parked ? kA825DcvsSleepParkedMs : kA825DcvsSleepGracePollMs;
    }
    return (wasActive || heavyHoldMs > 0u) ? 8u : 20u;
}

enum Tb376fcA825DcvsWaitKind : uint32_t {
    kA825DcvsWaitDeadline   = 0u,  // timed wait (8ms active, 20ms idle, 100ms S2Idle grace, or 2000ms lockless fallback)
    kA825DcvsWaitIndefinite = 1u,  // true 0 Hz IOLockSleep once IFPC/slumber latched in S2Idle (with dcvsLock)
};

struct Tb376fcA825DcvsWaitPlan {
    Tb376fcA825DcvsWaitKind kind;
    uint32_t                sleepMs;
};

static inline Tb376fcA825DcvsWaitPlan tb376fcA825DcvsPlanWait(
    bool isAsleep,
    uint32_t ifpcMode,
    bool gpuOobHeld,
    bool slumberActive,
    bool wasActive,
    uint32_t heavyHoldMs,
    bool hasLock) {
    const uint32_t sleepMs = tb376fcA825DcvsSleepMs(
        isAsleep, ifpcMode, gpuOobHeld, slumberActive, wasActive, heavyHoldMs);
    if (hasLock && sleepMs >= kA825DcvsSleepParkedMs) {
        return { kA825DcvsWaitIndefinite, 0u };
    }
    return { kA825DcvsWaitDeadline, sleepMs };
}

static inline bool tb376fcA825ShouldLogWatch(uint32_t panelOn, uint32_t s2State) {
    return !tb376fcA825IsStandbyAsleep(panelOn, s2State);
}

enum Tb376fcA825WatchWaitKind : uint32_t {
    kA825WatchWaitDeadline   = 0u,  // awake 10s/15s diagnostic cadence (or lockless fallback)
    kA825WatchWaitIndefinite = 1u,  // true 0 Hz IOLockSleep while S2Idle asleep (with dcvsLock)
};

struct Tb376fcA825WatchWaitPlan {
    Tb376fcA825WatchWaitKind kind;
    uint32_t                 sleepMs;
};

static inline Tb376fcA825WatchWaitPlan tb376fcA825WatchPlanWait(
    uint32_t iter,
    uint32_t panelOn,
    uint32_t s2State,
    bool hasLock) {
    const uint32_t cadenceMs = (iter < 2u) ? 10000u : 15000u;
    if (hasLock && !tb376fcA825ShouldLogWatch(panelOn, s2State)) {
        return { kA825WatchWaitIndefinite, 0u };
    }
    return { kA825WatchWaitDeadline, cadenceMs };
}

// ============================================================================
// 7. BOOT-02: Pure-Logic GPU Pool Scrubber Boot-Deferral & S2Idle Policy
//    Defers 2.4 GiB cold-DRAM background zeroing until post-SpringBoard (or
//    120s Mach failsafe) so dyld[1] & early daemons suffer 0 DRAM saturation.
//    100% zero-init / zero-ghosting invariant remains enforced unconditionally
//    in NativeAdrenoPoolAllocateForOwner on every un-scrubbed page!
// ============================================================================
static constexpr size_t   kA825ScrubPreUiReservePages  = 16384u;   //  64 MiB before first AGX open
static constexpr size_t   kA825ScrubBootUiReservePages = 131072u;  // 512 MiB while compositor/SB boots
static constexpr size_t   kA825ScrubSleepReservePages  = 65536u;   // 256 MiB S2Idle sleep cap (no extra sleep scrub)
static constexpr size_t   kA825ScrubSteadyReservePages = 98304u;   // 384 MiB post-SpringBoard reserve
static constexpr uint64_t kA825ScrubBootDeferMaxNs     = UINT64_C(120000000000); // 120s Mach (~96s wall)

static inline bool tb376fcA825ScrubberPolicy(
    bool deferEnabled,
    bool bootTurboActive,
    bool agxClientOpened,
    bool isAsleep,
    uint64_t nowNs,
    size_t *outReservePages,
    bool *outAllowColdPrezero) {
    if (isAsleep) {
        if (outReservePages) *outReservePages = kA825ScrubSleepReservePages;
        if (outAllowColdPrezero) *outAllowColdPrezero = false;
        return false;
    }
    const bool bootDeferred = deferEnabled && bootTurboActive && (nowNs < kA825ScrubBootDeferMaxNs);
    if (bootDeferred) {
        if (outReservePages) {
            *outReservePages = agxClientOpened ? kA825ScrubBootUiReservePages : kA825ScrubPreUiReservePages;
        }
        if (outAllowColdPrezero) *outAllowColdPrezero = false;
        return true;
    }
    if (outReservePages) *outReservePages = kA825ScrubSteadyReservePages;
    if (outAllowColdPrezero) *outAllowColdPrezero = true;
    return false;
}

// Interactive GPU Pool Scrubber Scheduling Policy:
// Keeps background DRAM zeroing out of active UI touch and GPU render bursts:
//   - Scrubber runs at XNU BASEPRI_UTILITY (20, TH_BUCKET_SHARE_UT), strictly
//     below foreground UI (46-47) and default user threads (31).
//   - While touch is active or within 500 ms post-touch-up:
//       * Cold-DRAM pre-zeroing (Pass 2) is paused unconditionally.
//       * Overflow and recycled-page scrubbing (Pass 1) are deferred whenever
//         clean free pool is at or above the 128 MiB emergency low watermark.
//       * If clean free pool drops below the low watermark during touch,
//         emergency Pass 1 scrubbing runs strictly up to 128 MiB (capped by
//         policyReservePages) with a 2 ms yield between 2 MiB batches so
//         allocation-time synchronous zeroing stays 0 MiB without stalling UI.
//   - Outside the touch window while GPU is actively rendering:
//       * Pass 1 urgent scrubbing yields 2 ms between 2 MiB batches instead of
//         spinning back-to-back.
//       * Pass 2 cold-DRAM pre-zeroing defers until GPU goes idle (bounded
//         re-check only while dirty free pages remain; parks indefinitely once
//         the pool is clean).
static constexpr int      kA825ScrubberThreadPriority     = 20;                    // XNU BASEPRI_UTILITY
static constexpr uint64_t kA825ScrubTouchGraceNs          = UINT64_C(500000000);   // 500 ms post-touch-up deferral
static constexpr uint64_t kA825ScrubGpuBusyGraceNs        = UINT64_C(100000000);   // 100 ms GPU-busy inertia
static constexpr size_t   kA825ScrubEmergencyReservePages = 32768u;                // 128 MiB low-watermark reserve
static constexpr uint64_t kA825ScrubEmergencyCleanKiB     =
    static_cast<uint64_t>(kA825ScrubEmergencyReservePages) << 2;                   // 131072 KiB (128 MiB)
static constexpr uint32_t kA825ScrubActiveYieldMs         = 2u;                    // yield between 2 MiB batches when busy
static constexpr uint32_t kA825ScrubColdPrezeroSleepMs    = 8u;                    // gentle lazy cold-DRAM pace when idle
static constexpr uint32_t kA825ScrubTouchDeferSleepMs     = 50u;                   // bounded re-check during touch deferral
static constexpr uint32_t kA825ScrubBusyColdDeferSleepMs  = 100u;                  // bounded re-check for deferred cold pre-zero

struct Tb376fcA825ScrubPlan {
    bool     touchRecent;
    bool     emergencyTouchScrub;
    bool     deferForTouch;
    bool     allowOverflow;
    bool     allowUrgent;
    bool     allowColdPrezero;
    size_t   urgentReservePages;
    uint32_t batchYieldMs;
    uint32_t coldSleepMs;
    uint32_t deferSleepMs;
};

static inline bool tb376fcA825IsRecentWindow(
    bool activeNow, uint64_t nowNs, uint64_t lastEventNs, uint64_t graceNs) {
    if (activeNow) return true;
    return (lastEventNs != 0ull) && (nowNs >= lastEventNs) && ((nowNs - lastEventNs) < graceNs);
}

static inline Tb376fcA825ScrubPlan tb376fcA825PlanScrubAction(
    bool isAsleep,
    bool touchActive,
    uint64_t nowNs,
    uint64_t lastTouchNs,
    uint64_t cleanFreeKiB,
    uint64_t dirtyFreeKiB,
    bool hasOverflowPending,
    size_t policyReservePages,
    bool policyAllowColdPrezero,
    bool gpuBusy) {
    Tb376fcA825ScrubPlan plan = {};
    plan.urgentReservePages = policyReservePages;
    plan.coldSleepMs = kA825ScrubColdPrezeroSleepMs;

    if (isAsleep) {
        // S2Idle standby: preserve bounded sleep reserve (256 MiB, no cold pre-zero)
        // and finish any recycled scrub cleanly without extra deferral wakeups.
        plan.allowOverflow = true;
        plan.allowUrgent = true;
        plan.allowColdPrezero = false;
        plan.batchYieldMs = 0u;
        plan.deferSleepMs = 0u;
        return plan;
    }

    const bool touchRecent = tb376fcA825IsRecentWindow(
        touchActive, nowNs, lastTouchNs, kA825ScrubTouchGraceNs);
    plan.touchRecent = touchRecent;

    if (touchRecent) {
        // Active touch or within 500 ms post-touch-up: never run cold-DRAM pre-zeroing.
        plan.allowColdPrezero = false;
        const size_t emergencyReservePages =
            (policyReservePages < kA825ScrubEmergencyReservePages)
                ? policyReservePages : kA825ScrubEmergencyReservePages;
        const uint64_t emergencyCleanKiB = static_cast<uint64_t>(emergencyReservePages) << 2;
        if (cleanFreeKiB >= emergencyCleanKiB) {
            // Healthy clean pool (>= 128 MiB steady, or >= boot pre-UI reserve):
            // defer all background scrubbing while touch is active/recent.
            // Re-check every 50 ms only while dirty pages or overflow slots remain;
            // if everything is already clean, park indefinitely until a BO is freed.
            plan.deferForTouch = true;
            plan.deferSleepMs = (dirtyFreeKiB > 0ull || hasOverflowPending)
                ? kA825ScrubTouchDeferSleepMs : 0u;
            return plan;
        }
        // Emergency low watermark (< 128 MiB clean free): scrub strictly up to the
        // emergency reserve with a 2 ms yield between 2 MiB batches so alloc-time
        // synchronous zeroing stays 0 MiB without stalling foreground UI.
        plan.emergencyTouchScrub = true;
        plan.allowOverflow = true;
        plan.allowUrgent = true;
        plan.urgentReservePages = emergencyReservePages;
        plan.batchYieldMs = kA825ScrubActiveYieldMs;
        plan.deferSleepMs = 0u;
        return plan;
    }

    // Outside the touch window: permit overflow and Pass 1 urgent scrubbing.
    plan.allowOverflow = true;
    plan.allowUrgent = true;
    if (gpuBusy) {
        // Active non-touch GPU rendering (momentum scroll, animation, video):
        // yield 2 ms between Pass 1 2 MiB batches and defer Pass 2 cold pre-zero
        // until GPU goes idle (bounded re-check only while dirty pages exist).
        plan.batchYieldMs = kA825ScrubActiveYieldMs;
        plan.allowColdPrezero = false;
        plan.deferSleepMs = (policyAllowColdPrezero && dirtyFreeKiB > 0ull)
            ? kA825ScrubBusyColdDeferSleepMs : 0u;
        return plan;
    }

    // True idle (neither touch-recent nor GPU-busy): full Pass 1 + gentle 8 ms Pass 2.
    plan.batchYieldMs = 0u;
    plan.allowColdPrezero = policyAllowColdPrezero;
    plan.deferSleepMs = 0u;
    return plan;
}

// ============================================================================
// 8. Multi-Tier Thermal-Headroom Smooth Governor & Hardware OPP Stair-Step
//    Smoothly steps GPU across verified Adreno 825 (SM8735P) hardware OPPs:
//      OPP 11 (1150 MHz, 0x1b0) -> OPP 10 (1100 MHz, 0x1a0) ->
//      Tier 1  OPP 8 (937 MHz, 0x180, BW 11) >= 78.0 C (clr <= 75.0 C) ->
//      Tier 1b OPP 7 (873 MHz, 0x140, BW 11) >= 79.5 C (clr <= 77.0 C) ->
//      Tier 2  OPP 6 (763 MHz, 0x100, BW 11) >= 81.0 C (clr <= 78.5 C) ->
//      Tier 2b OPP 5 (688 MHz, 0x0e0, BW 11) >= 82.5 C (clr <= 80.0 C) ->
//      Severe  OPP 3 (510 MHz, 0x080, BW  6) >= 83.0 C (clr <= 78.0 C)
//    while preserving the hard < 85 C safety envelope and decoupled cpuSevere
//    (cpuD >= 83 C, clear <= 78 C: CPU <= t1, GPU stair-steps 0.5 C earlier at
//    79.0 / 80.5 / 82.0 C with >= 2.0 C hysteresis on every step).
// ============================================================================
struct Tb376fcA825OppSpec {
    uint32_t khz;
    uint16_t vlvl;
};

static constexpr uint32_t kA825OppCount = 12u;  // index 0=off, 1..11=GMU HFI OPP levels
static constexpr Tb376fcA825OppSpec kA825OppTable[kA825OppCount] = {
    {       0u, 0x000u },  // OPP 0: off
    {  264000u, 0x038u },  // OPP 1: LOW_SVS_D1
    {  362000u, 0x040u },  // OPP 2: LOW_SVS
    {  510000u, 0x080u },  // OPP 3: SVS (hard severe thermal cap)
    {  644000u, 0x0c0u },  // OPP 4: SVS_L1
    {  688000u, 0x0e0u },  // OPP 5: NOM (pre-severe thermal cushion)
    {  763000u, 0x100u },  // OPP 6: NOM_L1 (Tier 2 thermal stair-step)
    {  873000u, 0x140u },  // OPP 7: NOM_L2 (Tier 1b thermal stair-step)
    {  937000u, 0x180u },  // OPP 8: TURBO  (Tier 1 thermal step)
    { 1050000u, 0x190u },  // OPP 9: TURBO_L0
    { 1100000u, 0x1a0u },  // OPP 10: TURBO_L1
    { 1150000u, 0x1b0u },  // OPP 11: TURBO_L2
};

static constexpr int32_t  kA825ThmTurboBlockCpuDc      = 660;  // 66.0 C CPU -> t3 -> t2
static constexpr int32_t  kA825ThmTurboBlockPkgDc      = 700;  // 70.0 C pkg -> t3 -> t2 (post-boot)
static constexpr int32_t  kA825ThmTurboBlockPkgBootDc  = 740;  // 74.0 C pkg -> t3 -> t2 (bootTurboActive == 1 ONLY)
static constexpr int32_t  kA825ThmTurboClearCpuDc      = 610;  // 61.0 C CPU clear
static constexpr int32_t  kA825ThmTurboClearPkgDc      = 650;  // 65.0 C pkg clear
static constexpr int32_t  kA825ThmCpuCapOnDc           = 750;  // 75.0 C CPU -> <= t1 (keeps t2 ActiveEff through 66-74.9 C)
static constexpr int32_t  kA825ThmCpuCapOffDc          = 725;  // 72.5 C CPU clear (-2.5 C hysteresis; avoids 70 C trap)
static constexpr int32_t  kA825ThmAppExecGraceMaxCpuDc = 775;  // < 77.5 C CPU max for bounded warm app-launch t2 grace
static constexpr int32_t  kA825ThmAppExecGraceMaxGpuDc = 750;  // < 75.0 C GPU max for bounded warm app-launch t2 grace
static constexpr int32_t  kA825ThmPeakDieGuardCpuDc    = 780;  // >= 78.0 C CPU -> unconditional t1 peak-die guard (Prime X4 480 MHz floor)
static constexpr int32_t  kA825ThmCpuSevereOnDc        = 790;  // 79.0 C CPU -> cpuSevere: CPU <= t1, GPU <= OPP 8/7/6/5 stair-step
static constexpr int32_t  kA825ThmCpuSevereOffDc       = 765;  // 76.5 C CPU severe clear (-2.5 C hysteresis; clears cleanly at ~75 C soak)
static constexpr int32_t  kA825ThmCpuHardReliefOnDc    = 825;  // >= 82.5 C CPU -> step t1 -> t0 (614/787/480/787 MHz) to enforce <85 C rail
static constexpr int32_t  kA825ThmCpuHardReliefOffDc   = 805;  // <= 80.5 C CPU -> release hard relief back to t1 (-2.0 C hysteresis)
static constexpr int32_t  kA825ThmCpuSevereGpuStep7Dc  = 740;  // 74.0 C GPU -> OPP 7 (873 MHz, 0x140) under cpuSevere
static constexpr int32_t  kA825ThmCpuSevereGpuStep6Dc  = 755;  // 75.5 C GPU -> OPP 6 (763 MHz, 0x100) under cpuSevere
static constexpr int32_t  kA825ThmCpuSevereGpuStep5Dc  = 770;  // 77.0 C GPU -> OPP 5 (688 MHz, 0x0e0) under cpuSevere
static constexpr int32_t  kA825ThmGpuOpp11GpuDc        = 690;  // 69.0 C GPU max for OPP 11 (1150 MHz, BW 11)
static constexpr int32_t  kA825ThmGpuOpp11PkgDc        = 750;  // 75.0 C pkg max for OPP 11 (decoupled from CPU-only heat)
static constexpr int32_t  kA825ThmGpuOpp10GpuDc        = 730;  // 73.0 C GPU max for OPP 10 (1100 MHz, BW 11)
static constexpr int32_t  kA825ThmGpuOpp10PkgDc        = 770;  // 77.0 C pkg max for OPP 10 (decoupled from CPU-only heat)
static constexpr int32_t  kA825ThmGpuMidOnDc           = 730;  // 73.0 C GPU -> Tier 1  <= OPP 8 (937 MHz, 0x180, BW 11)
static constexpr int32_t  kA825ThmGpuMidOffDc          = 700;  // 70.0 C GPU Tier 1 clear (-3.0 C hysteresis)
static constexpr int32_t  kA825ThmGpuStep7OnDc         = 745;  // 74.5 C GPU -> Tier 1b <= OPP 7 (873 MHz, 0x140, BW 11)
static constexpr int32_t  kA825ThmGpuStep7OffDc        = 720;  // 72.0 C GPU Tier 1b clear (-2.5 C hysteresis)
static constexpr int32_t  kA825ThmGpuCapOnDc           = 760;  // 76.0 C GPU -> Tier 2  <= OPP 6 (763 MHz, 0x100, BW 11 heavy / BW 7 light)
static constexpr int32_t  kA825ThmGpuCapOffDc          = 735;  // 73.5 C GPU Tier 2 clear (-2.5 C hysteresis)
static constexpr int32_t  kA825ThmGpuStep5OnDc         = 775;  // 77.5 C GPU -> Tier 2b <= OPP 5 (688 MHz, 0x0e0, pre-severe cushion)
static constexpr int32_t  kA825ThmGpuStep5OffDc        = 750;  // 75.0 C GPU Tier 2b clear (-2.5 C hysteresis)
static constexpr int32_t  kA825ThmSevereOnDc           = 790;  // 79.0 C gpuSevere -> GPU <= OPP 3, CPU <= t1 (balanced daily chassis temp!)
static constexpr int32_t  kA825ThmSevereOffDc          = 740;  // 74.0 C gpuSevere clear

// Compact 32-bit packing for gA825.thermalCapped (+0 B __DATA, printed as cap=%u(c=%u,g=%u)):
//   [ 7: 0] top:       0=none, 1=soft cap, 2=severe (cpuSevere or gpuSevere)
//   [15: 8] cTier:     0=none, 1=cpuCap (>=75C), 2=cpuSevere (>=79C)
//   [23:16] gTier:     0=none, 1=gpuMid (OPP 8/7), 2=gpuCap (OPP 6/5), 3=gpuSevere (OPP 3)
//   [31:24] gpuCeil:   0=derive from gTier/cTier (uncapped -> 11), or exact OPP ceiling (1..10)
static inline uint32_t tb376fcA825PackThermalCapState(
    bool cpuCap,
    bool cpuSevere,
    bool gpuMid,
    bool gpuCap,
    bool gpuSevere,
    uint32_t gpuCeilOpp = 0u) {
    const uint32_t gTier = gpuSevere ? 3u : (gpuCap ? 2u : (gpuMid ? 1u : 0u));
    const uint32_t cTier = cpuSevere ? 2u : (cpuCap ? 1u : 0u);
    const uint32_t top   = (gpuSevere || cpuSevere) ? 2u : ((cpuCap || gpuCap || gpuMid) ? 1u : 0u);
    const uint32_t ceilByte = (gpuCeilOpp >= 1u && gpuCeilOpp < 11u) ? gpuCeilOpp : 0u;
    return (top & 0xffu) | ((cTier & 0xffu) << 8) | ((gTier & 0xffu) << 16) | ((ceilByte & 0xffu) << 24);
}

static constexpr uint32_t kA825GovHeavyHoldMs          = 550u;  // Hold boosted OPP across brief light sub-frames without baking chassis (still cools at >=500 ms idle)
static constexpr uint32_t kA825GovStepdownHoldMs       = 200u;
static constexpr uint32_t kA825GovIdleTransMs          = 250u;
static constexpr uint32_t kA825GovIdleCoolMs           = 500u;
static constexpr uint32_t kA825GovWakeBoostMs          = 600u;  // GPU-WAKE-BOOST-01: 600 ms opp10 burst on S2Idle wake
static constexpr uint32_t kA825GovAppExecBoostMs        = 4500u; // Hold CPU turbo across pre-AGX cold app startup (Settings/Safari/Freeform)
static constexpr uint32_t kA825GovAppExecWarmGraceMs    = 1500u; // Bounded <= 1500 ms warm t2 (1824 MHz) grace at start of app execve()
static constexpr uint32_t kA825GovAppExecWarmCooldownMs = 8000u; // Anti-retrigger cooldown so continuous exec bursts cannot pin t2
static constexpr uint32_t kA825GovHeavyCompMinIbs      = 4u;    // Heavy compositor submit IB1 count pre-boost (hwctr Maps/Freeform/Photos avg=3-4)
static constexpr uint32_t kA825GovHeavyCompMinDwords   = 4096u; // Heavy compositor submit dwords pre-boost (hwctr Maps/Freeform/Photos 4.3-7.5K vs light <=2.8K)
static constexpr uint32_t kA825GovHeavyBgMinIbs        = 4u;    // Heavy app Metal (bg) submit IB1 count pre-boost threshold
static constexpr uint32_t kA825GovHeavyBgMinDwords     = 8192u; // Heavy app Metal (bg) submit total dwords pre-boost threshold
static constexpr uint32_t kA825GovBgPreboostSeedUs     = 3200u; // Seed (>thOpp8 2200, <=thOpp10 3200) to pre-lift heavy bg to OPP 8 / BW 11
static constexpr uint32_t kA825GovBgFeedMinUs          = 3500u; // Retired bg Metal >=3.5ms feeds DCVS (ignores <2ms camera/icon blits)

// Interactive 120 Hz (8333 us frame budget) GPU DCVS responsiveness policy
// (strictly bounded by existing thermal safety ceilings, idle downclock to
// OPP 1/3, IFPC slumber, and S2Idle park):
static constexpr uint32_t kA825GovFrameBudgetUs        = 8333u; // 120 Hz VBlank period
static constexpr uint32_t kA825GovOpp11Us              = 5400u; // ~65% of 8333 us budget -> OPP 11 (1150 MHz, BW 11)
static constexpr uint32_t kA825GovOpp10Us              = 3200u; // ~38% of 8333 us budget -> OPP 10 (1100 MHz, BW 11)
static constexpr uint32_t kA825GovOpp8Us               = 2200u; // ~26% of 8333 us budget -> OPP 8  ( 937 MHz, BW 11)
static constexpr uint32_t kA825GovHoldRefresh10Us      = 2400u; // Hold OPP 10/11 while active frames stay >= 2.4 ms
static constexpr uint32_t kA825GovHoldRefresh8Us       = 1800u; // Hold OPP 8 while active frames stay >= 1.8 ms
static constexpr uint32_t kA825GovTouchHoldMs          = 250u;  // Hold interactive touch OPP 8 (937 MHz, BW 11) floor across gesture inertia
static constexpr uint32_t kA825GovSumBgMinUs           = 250u;  // Accumulate non-trivial (>=250 us) app submits into frame busy sum

// Decode upper GPU OPP ceiling implied by packed gA825.thermalCapped (0 = uncapped -> 11).
// When [31:24] carries an explicit stair-step ceiling (1..10), returns the exact ceiling
// (still bounded above by severe/cpuSevere rails) so submit/IRQ wakeups never spam past
// an active OPP 7 / OPP 6 / OPP 5 thermal clamp.
static inline uint32_t tb376fcA825ThermalCapOppCeil(uint32_t packedThermalCapState) {
    const uint32_t cTier = (packedThermalCapState >> 8) & 0xffu;
    const uint32_t gTier = (packedThermalCapState >> 16) & 0xffu;
    const uint32_t exactCeil = (packedThermalCapState >> 24) & 0xffu;
    if (gTier >= 3u) return 3u;
    if (exactCeil >= 1u && exactCeil <= 11u) {
        uint32_t ceilOpp = exactCeil;
        if (cTier >= 2u && ceilOpp > 8u) ceilOpp = 8u;
        return ceilOpp;
    }
    uint32_t ceilOpp = 11u;
    if (gTier >= 2u) ceilOpp = 6u;
    else if (gTier >= 1u) ceilOpp = 8u;
    if (cTier >= 2u && ceilOpp > 8u) ceilOpp = 8u;
    return ceilOpp;
}

// Normalize accumulated retired GPU execution time across a DCVS tick window
// into an equivalent per-120-Hz-frame (8333 us) busy duration (pure integer math).
static inline uint32_t tb376fcA825CalcFrameBusyUs(uint32_t recentGpuSumUs, uint32_t dtMs) {
    if (recentGpuSumUs == 0u) return 0u;
    const uint32_t winMs = (dtMs < 8u) ? 8u : ((dtMs > 100u) ? 100u : dtMs);
    const uint32_t clampedSum = (recentGpuSumUs > 1000000u) ? 1000000u : recentGpuSumUs;
    const uint64_t scaled =
        (static_cast<uint64_t>(clampedSum) * static_cast<uint64_t>(kA825GovFrameBudgetUs)) /
        (static_cast<uint64_t>(winMs) * 1000ull);
    return (scaled > 1000000ull) ? 1000000u : static_cast<uint32_t>(scaled);
}

// 120 Hz Metal tuning: Detect heavy compositor (backboardd) frame at submit time so DCVS jumps directly
// to OPP 10 (1100 MHz) / BW 11 instead of stalling 8-17 ms at OPP 1/5 before reacting to inFlightUs.
static inline bool tb376fcA825IsHeavyCompSubmit(
    bool isCompSlot,
    uint32_t ibCount,
    uint64_t totalDwords) {
    return isCompSlot &&
           (ibCount >= kA825GovHeavyCompMinIbs ||
            totalDwords >= static_cast<uint64_t>(kA825GovHeavyCompMinDwords));
}

// Detect heavy non-compositor app Metal submits (Maps, Freeform, Notes, Photos, WebKit)
// so DCVS boosts before 100-200 ms bg passes stall the single RB0 FIFO at OPP 5 / BW 7.
static inline bool tb376fcA825IsHeavyBgSubmit(
    uint32_t ibCount,
    uint64_t totalDwords) {
    return (ibCount >= kA825GovHeavyBgMinIbs) ||
           (totalDwords >= static_cast<uint64_t>(kA825GovHeavyBgMinDwords));
}

static inline bool tb376fcA825BgRetireFeedsDcvs(uint32_t gpuUs) {
    return gpuUs >= kA825GovBgFeedMinUs;
}

// Submit-time DCVS wake predicate incorporating multi-submit frame busy sum,
// active touch floor, and thermal OPP ceiling gating.
static inline bool tb376fcA825ShouldWakeDcvsOnSubmit(
    uint32_t curOpp,
    uint32_t curCpuTier,
    uint32_t recentUs,
    uint32_t recentSumUs,
    bool heavyHint,
    bool heavyBgHint,
    bool touchActive,
    uint32_t thermalOppCeil) {
    if (curCpuTier == 0u) return true;
    const uint32_t ceilOpp = (thermalOppCeil > 11u) ? 11u : thermalOppCeil;
    if (curOpp >= ceilOpp) return false;
    if (curOpp < 5u) return true;
    const uint32_t loadUs = (recentSumUs > recentUs) ? recentSumUs : recentUs;
    if (loadUs > kA825GovOpp11Us && curOpp < 11u) return true;
    if ((heavyHint || loadUs > kA825GovOpp10Us) && curOpp < 10u) return true;
    if ((touchActive || heavyBgHint || loadUs > kA825GovOpp8Us) && curOpp < 8u) return true;
    return false;
}

// Fast IRQ/retire-time DCVS wake predicate so heavy single frames or multi-submit
// frames (e.g. app + compositor exceeding 65% of 8.33 ms budget) ramp immediately.
static inline bool tb376fcA825ShouldWakeDcvsOnRetire(
    uint32_t curOpp,
    uint32_t retiredUs,
    uint32_t recentSumUs,
    uint32_t thermalOppCeil) {
    const uint32_t ceilOpp = (thermalOppCeil > 11u) ? 11u : thermalOppCeil;
    if (curOpp >= ceilOpp) return false;
    const uint32_t loadUs = (recentSumUs > retiredUs) ? recentSumUs : retiredUs;
    return (loadUs > kA825GovOpp11Us && curOpp < 11u) ||
           (loadUs > kA825GovOpp10Us && curOpp < 10u) ||
           (loadUs > kA825GovOpp8Us  && curOpp < 8u);
}

// Fast GMU HFI ACK polling schedule (25 x 20 us = 500 us micro-poll before 1 ms sleep fallback).
// GMU CM3 @ 500 MHz answers msg_id=30 (GX_BW_PERF_VOTE) in ~30-150 us; avoids 1-2 ms IOSleep(1) ramp lag
// and cuts gA825.lock hold duration on IFPC slumber wake.
static constexpr uint32_t kA825HfiFastPollCount        = 25u;
static constexpr uint32_t kA825HfiFastPollUs           = 20u;
static constexpr uint32_t kA825HfiSlowPollCount        = 500u;
static constexpr uint32_t kA825HfiSlowPollUs           = 1000u;

static inline uint32_t tb376fcA825HfiPollDelayUs(uint32_t pollIdx) {
    if (pollIdx < kA825HfiFastPollCount) return kA825HfiFastPollUs;
    if (pollIdx < (kA825HfiFastPollCount + kA825HfiSlowPollCount)) return kA825HfiSlowPollUs;
    return 0u;
}

// Phase 3: Carry hwctr active-time & compositor-submit denominators across oobHeld==0 windows
// so GB/s and ib=(avg,dw) match the exact multi-window span of prevGbif/wBbIbs/wBbDwords.
static inline void tb376fcA825HwCtrAccumWindow(
    uint64_t winActUs,
    uint32_t winBbN,
    uint64_t *carryActUs,
    uint32_t *carryBbN) {
    if (carryActUs) *carryActUs += winActUs;
    if (carryBbN) *carryBbN += winBbN;
}

static inline void tb376fcA825HwCtrConsumeWindow(
    bool sampleTaken,
    uint64_t *carryActUs,
    uint32_t *carryBbN,
    uint64_t *outActUs,
    uint32_t *outBbN) {
    const uint64_t act = carryActUs ? *carryActUs : 0ull;
    const uint32_t bbn = carryBbN ? *carryBbN : 0u;
    if (outActUs) *outActUs = act;
    if (outBbN) *outBbN = bbn;
    if (sampleTaken) {
        if (carryActUs) *carryActUs = 0ull;
        if (carryBbN) *carryBbN = 0u;
    }
}

// Exact stock msm_kgsl.ko gen8_0_0_ahb_secure_gpu_registers (.rodata+0x2ddc8):
//   [0] 0x0f400..0x0f400 (RBBM_SECVID_TRUST_CNTL)
//   [1] 0x0f800..0x0f803 (RBBM_SECVID_TSB_TRUSTED_BASE_LO/HI, SIZE, CNTL)
//   [2] 0x0fc00..0x0fc01 (RBBM_SECVID_TSB_ADDR_MODE_CNTL)
// On cold boot (pre-ZAP PAS_AUTH_AND_RESET), 0x0f400==0 (non-secure) so NS-EL1 writes to
// 0x0f800..0x0f803 succeed. On Mode 2B warm wake after ZAP auth, GX wakes in SECURE MODE
// (0x0f400==1) until CP_SET_SECURE_MODE(0) runs after CP_ME_INIT -> NEVER write 0x0f800..0x0f803
// from NS-EL1 on warm wake when zapLoaded is true!
static inline bool tb376fcA825ShouldWriteSecvidTsb(bool isWarmCxWake, bool zapLoaded) {
    return !(isWarmCxWake && zapLoaded);
}

// Exact stock msm_kgsl.ko gen8_start (0x52604..0x52608 `ldrb w8, [x8, #0x5c6]; cbnz w8, 0x52afc`
// and 0x52af8 `strb w9, [x10, #0x5c6]`): pwrup_reglist is built ONCE on cold boot (while 0x0f400==0)
// and NEVER rebuilt on warm wake (while 0x0f400==1, where reading CP_PROTECT_REG_* / RB_GC_GMEM_PROTECT
// via MMIO triggers an XPU/bus violation). Reuse the persistent 1512 B buffer at IOVA 0x00050800!
static inline bool tb376fcA825ShouldBuildPwrupReglist(
    bool isWarmCxWake,
    bool alreadyBuilt,
    uint32_t pwrupBytes) {
    return !(isWarmCxWake && alreadyBuilt && (pwrupBytes == kA825PwrupReglistExpectedBytes));
}

// Strict warm-wake HFI bringup verification: ALL 6 HFI/OOB bringup stages must succeed
// alongside SPTPRAC_PWR_CLK_STATUS[1:0] == 0 so warm wake never proceeds onto a half-up GX.
static inline bool tb376fcA825WarmHfiBringupOk(
    int rcPerf,
    int rcBw,
    int rcFw,
    int rcVote,
    bool oobOk,
    int rcStart,
    uint32_t pwrClkPost) {
    return (rcPerf == 0) && (rcBw == 0) && (rcFw == 0) && (rcVote == 0) &&
           oobOk && (rcStart == 0) && ((pwrClkPost & 0x3u) == 0u);
}

// Compact 32-bit packed warm HFI diagnostic word for cx_st=930 (healthy == 0x00010000):
//   [3:0]=rcPerf, [7:4]=rcBw, [11:8]=rcFw, [15:12]=rcVote, [16]=oobOk, [23:20]=rcStart, [31:24]=pwrClkPost
static inline uint32_t tb376fcA825PackWarmHfiDiag(
    int rcPerf,
    int rcBw,
    int rcFw,
    int rcVote,
    bool oobOk,
    int rcStart,
    uint32_t pwrClkPost) {
    return (static_cast<uint32_t>(rcPerf) & 0xfu) |
           ((static_cast<uint32_t>(rcBw) & 0xfu) << 4) |
           ((static_cast<uint32_t>(rcFw) & 0xfu) << 8) |
           ((static_cast<uint32_t>(rcVote) & 0xfu) << 12) |
           (oobOk ? (UINT32_C(1) << 16) : 0u) |
           ((static_cast<uint32_t>(rcStart) & 0xfu) << 20) |
           ((pwrClkPost & 0xffu) << 24);
}

#if defined(KERNEL) && !defined(TB376FC_A825_HOST_TEST)
extern "C" {
extern volatile uint32_t tb376fc_stock_apps_launched __attribute__((weak_import));
}
#endif

struct Tb376fcA825SmoothGovInput {
    uint64_t nowNs;
    bool     touchActive;
    bool     gpuBusy;
    bool     bootTurboActive;
    uint32_t recentGpuUs;
    bool     launchTurboActive;
    bool     wakingFromSleep;
    bool     heavyCompHint;
    bool     tsensValid;
    int32_t  tsensMaxDeciC;
    int32_t  tsensCpuDeciC;
    int32_t  tsensGpuDeciC;
    uint32_t idleOppFloor;
    uint32_t idleBwFloor;
    uint32_t appExecSeq;
    uint32_t recentGpuSumUs;
};

struct Tb376fcA825SmoothGovState {
    uint64_t lastTickNs;
    uint32_t idleMs;
    uint32_t heavyHoldMs;
    uint32_t wakeBoostMs;
    uint32_t curOpp;
    uint32_t curBw;
    bool     turboThermalBlocked;
    bool     thermalCapped;
    bool     cpuSevereThermal;
    bool     gpuThermalMid;
    bool     gpuThermalStep7;
    bool     gpuThermalCapped;
    bool     gpuThermalStep5;
    bool     severeThermal;
    uint32_t lastAppExecSeq;
    uint32_t appExecBoostMs;
    uint32_t touchGpuHoldMs;
    uint32_t rollingBusyUs;
    uint32_t appExecWarmGraceMs;
    uint32_t appExecWarmCooldownMs;
    bool     cpuHardThermalRelief;
};

struct Tb376fcA825SmoothGovOutput {
    uint32_t tgtOpp;
    uint32_t tgtBw;
    uint32_t cpuTier;
    uint32_t gpuThermalCeilOpp;
    bool     turboThermalBlocked;
    bool     thermalCapped;
    bool     cpuSevereThermal;
    bool     gpuThermalMid;
    bool     gpuThermalStep7;
    bool     gpuThermalCapped;
    bool     gpuThermalStep5;
    bool     severeThermal;
    bool     cpuHardThermalRelief;
};

static inline uint32_t tb376fcA825ComputeGpuThermalCeilOpp(
    const Tb376fcA825SmoothGovState *st,
    bool tsensValid,
    int32_t gpuD,
    int32_t pkgD) {
    if (!st) return 11u;
    if (st->severeThermal) return 3u;
    if (st->gpuThermalStep5) return 5u;
    if (st->gpuThermalCapped) return 6u;
    if (st->gpuThermalStep7) return 7u;
    if (st->gpuThermalMid || st->cpuSevereThermal) return 8u;
    if (tsensValid) {
        if (gpuD >= kA825ThmGpuOpp10GpuDc || pkgD >= kA825ThmGpuOpp10PkgDc) return 8u;
        if (gpuD >= kA825ThmGpuOpp11GpuDc || pkgD >= kA825ThmGpuOpp11PkgDc) return 10u;
    }
    return 11u;
}

static inline void tb376fcA825EvalSmoothGovP14(
    Tb376fcA825SmoothGovState *st,
    const Tb376fcA825SmoothGovInput *in,
    uint32_t s2idleState,
    uint32_t dispFlips,
    Tb376fcA825SmoothGovOutput *out) {
    if (!st || !in || !out) return;

    uint32_t dtMs = 20u;
    if (st->lastTickNs != 0ull && in->nowNs >= st->lastTickNs) {
        const uint64_t rawMs = (in->nowNs - st->lastTickNs) / 1000000ull;
        dtMs = (rawMs > 500ull) ? 500u : static_cast<uint32_t>(rawMs);
    }
    st->lastTickNs = in->nowNs;

    int32_t cpuD = in->tsensMaxDeciC;
    int32_t gpuD = in->tsensMaxDeciC;
    int32_t pkgD = in->tsensMaxDeciC;
    if (in->tsensValid) {
        cpuD = (in->tsensCpuDeciC > 0) ? in->tsensCpuDeciC : in->tsensMaxDeciC;
        gpuD = (in->tsensGpuDeciC > 0) ? in->tsensGpuDeciC : in->tsensMaxDeciC;
        pkgD = (in->tsensMaxDeciC > 0) ? in->tsensMaxDeciC : ((cpuD > gpuD) ? cpuD : gpuD);

        const int32_t turboBlockPkgDc = in->bootTurboActive
            ? kA825ThmTurboBlockPkgBootDc
            : kA825ThmTurboBlockPkgDc;
        if (cpuD >= kA825ThmTurboBlockCpuDc || pkgD >= turboBlockPkgDc) {
            st->turboThermalBlocked = true;
        } else if (cpuD <= kA825ThmTurboClearCpuDc && pkgD <= kA825ThmTurboClearPkgDc) {
            st->turboThermalBlocked = false;
        }

        if (cpuD >= kA825ThmCpuCapOnDc) {
            st->thermalCapped = true;
        } else if (cpuD <= kA825ThmCpuCapOffDc) {
            st->thermalCapped = false;
        }

        if (cpuD >= kA825ThmCpuSevereOnDc) {
            st->cpuSevereThermal = true;
        } else if (cpuD <= kA825ThmCpuSevereOffDc) {
            st->cpuSevereThermal = false;
        }

        if (cpuD >= kA825ThmCpuHardReliefOnDc) {
            st->cpuHardThermalRelief = true;
        } else if (cpuD <= kA825ThmCpuHardReliefOffDc) {
            st->cpuHardThermalRelief = false;
        }

        if (gpuD >= kA825ThmGpuMidOnDc) {
            st->gpuThermalMid = true;
        } else if (gpuD <= kA825ThmGpuMidOffDc) {
            st->gpuThermalMid = false;
        }

        const int32_t step7OnDc = st->cpuSevereThermal ? kA825ThmCpuSevereGpuStep7Dc : kA825ThmGpuStep7OnDc;
        if (gpuD >= step7OnDc) {
            st->gpuThermalStep7 = true;
        } else if (gpuD <= kA825ThmGpuStep7OffDc) {
            st->gpuThermalStep7 = false;
        }

        const int32_t step6OnDc = st->cpuSevereThermal ? kA825ThmCpuSevereGpuStep6Dc : kA825ThmGpuCapOnDc;
        if (gpuD >= step6OnDc) {
            st->gpuThermalCapped = true;
        } else if (gpuD <= kA825ThmGpuCapOffDc) {
            st->gpuThermalCapped = false;
        }

        const int32_t step5OnDc = st->cpuSevereThermal ? kA825ThmCpuSevereGpuStep5Dc : kA825ThmGpuStep5OnDc;
        if (gpuD >= step5OnDc) {
            st->gpuThermalStep5 = true;
        } else if (gpuD <= kA825ThmGpuStep5OffDc) {
            st->gpuThermalStep5 = false;
        }

        // Decouple gpuSevere (gpuD >= 83 C) from CPU-only spikes (where pkgD == cpuD >= 83 C
        // and gpuD < 83 C). Preserve fail-closed severeThermal if an external/unknown thermal zone
        // reports pkgD >= 83 C exceeding both cpuD and gpuD.
        const bool otherZoneSevere = (pkgD >= kA825ThmSevereOnDc && pkgD > cpuD && pkgD > gpuD);
        if (gpuD >= kA825ThmSevereOnDc || otherZoneSevere) {
            st->severeThermal = true;
        } else if (gpuD <= kA825ThmSevereOffDc && (pkgD <= kA825ThmSevereOffDc || pkgD <= cpuD)) {
            st->severeThermal = false;
        }
    }

    const uint32_t gpuThmCeilOpp = tb376fcA825ComputeGpuThermalCeilOpp(st, in->tsensValid, gpuD, pkgD);

    const uint32_t idleOpp = (in->idleOppFloor >= 1u && in->idleOppFloor <= 5u) ? in->idleOppFloor : 1u;
    const uint32_t idleBw  = (in->idleBwFloor  >= 1u && in->idleBwFloor  <= 6u) ? in->idleBwFloor  : 3u;

    uint32_t curExecSeq = in->appExecSeq;
#if defined(KERNEL) && !defined(TB376FC_A825_HOST_TEST)
    if (curExecSeq == 0u && &tb376fc_stock_apps_launched != nullptr) {
        curExecSeq = __atomic_load_n(&tb376fc_stock_apps_launched, __ATOMIC_ACQUIRE);
    }
#endif

    // S2Idle immediate park (DISPLAY_BLANKED=2 or QUIESCED=3): drop GPU->OPP1 & CPU->Idle!
    if (s2idleState == 2u || s2idleState == 3u) {
        st->idleMs = kA825GovIdleCoolMs;
        st->heavyHoldMs = 0u;
        st->wakeBoostMs = 0u;
        st->lastAppExecSeq = curExecSeq;
        st->appExecBoostMs = 0u;
        st->appExecWarmGraceMs = 0u;
        st->appExecWarmCooldownMs = (st->appExecWarmCooldownMs > dtMs)
            ? (st->appExecWarmCooldownMs - dtMs) : 0u;
        st->touchGpuHoldMs = 0u;
        st->rollingBusyUs = 0u;
        st->curOpp = idleOpp;
        st->curBw = idleBw;
        out->tgtOpp = idleOpp;
        out->tgtBw = idleBw;
        out->cpuTier = 0u;  // kA825CpuTierIdle
        out->gpuThermalCeilOpp = gpuThmCeilOpp;
        out->turboThermalBlocked = st->turboThermalBlocked;
        out->thermalCapped = st->thermalCapped;
        out->cpuSevereThermal = st->cpuSevereThermal;
        out->gpuThermalMid = st->gpuThermalMid;
        out->gpuThermalStep7 = st->gpuThermalStep7;
        out->gpuThermalCapped = st->gpuThermalCapped;
        out->gpuThermalStep5 = st->gpuThermalStep5;
        out->severeThermal = st->severeThermal;
        out->cpuHardThermalRelief = st->cpuHardThermalRelief;
        return;
    }

    if (in->wakingFromSleep) {
        st->wakeBoostMs = kA825GovWakeBoostMs;
        st->idleMs = 0u;
    }

    // Decay warm app-launch grace & anti-retrigger cooldown before arming so warm grace
    // is strictly bounded to <= kA825GovAppExecWarmGraceMs (1500 ms) from app execve().
    if (st->appExecWarmCooldownMs > 0u) {
        st->appExecWarmCooldownMs = (st->appExecWarmCooldownMs > dtMs)
            ? (st->appExecWarmCooldownMs - dtMs) : 0u;
    }
    if (st->appExecWarmGraceMs > 0u) {
        st->appExecWarmGraceMs = (st->appExecWarmGraceMs > dtMs)
            ? (st->appExecWarmGraceMs - dtMs) : 0u;
    }

    // Arm a CPU-only launch boost on stock app execve() so CPU-bound pre-Metal app
    // startup (e.g. Preferences/Freeform/Safari) does not collapse to 614/787 MHz
    // after 500 ms of GPU idle before the app opens AGXDeviceUserClient.
    const bool appExecArmedNow = (curExecSeq != st->lastAppExecSeq);
    if (appExecArmedNow) {
        st->lastAppExecSeq = curExecSeq;
        st->appExecBoostMs = kA825GovAppExecBoostMs;
        if (st->appExecWarmCooldownMs == 0u && !in->bootTurboActive) {
            st->appExecWarmGraceMs = kA825GovAppExecWarmGraceMs;
        }
    }
    const bool cpuLaunchBoost = in->launchTurboActive || (st->appExecBoostMs > 0u);

    const uint32_t turboTier = st->turboThermalBlocked ? 2u : 3u;  // ActiveEff vs LaunchTurbo
    uint32_t tgtOpp = st->curOpp ? st->curOpp : 5u;
    uint32_t tgtBw  = st->curBw  ? st->curBw  : 7u;
    uint32_t cpuTier = 2u;  // kA825CpuTierActiveEff

    const bool active = in->touchActive || in->gpuBusy || (in->recentGpuUs > 0u) ||
                        (in->recentGpuSumUs > 0u) || in->heavyCompHint;
    if (active) {
        st->idleMs = 0u;
        cpuTier = cpuLaunchBoost ? turboTier : 2u;

        uint32_t instantLoadUs = in->recentGpuUs;
        if (in->touchActive) {
            st->touchGpuHoldMs = kA825GovTouchHoldMs;
        } else if (st->touchGpuHoldMs > 0u) {
            st->touchGpuHoldMs = (st->touchGpuHoldMs > dtMs) ? (st->touchGpuHoldMs - dtMs) : 0u;
        }
        const uint32_t frameBusyUs = tb376fcA825CalcFrameBusyUs(in->recentGpuSumUs, dtMs);
        if (frameBusyUs > instantLoadUs) {
            instantLoadUs = frameBusyUs;
        }
        if (instantLoadUs > 0u) {
            if (st->rollingBusyUs == 0u || instantLoadUs >= kA825GovOpp11Us) {
                st->rollingBusyUs = instantLoadUs;
            } else if (instantLoadUs > st->rollingBusyUs) {
                st->rollingBusyUs = (st->rollingBusyUs + instantLoadUs * 3u) >> 2;
            } else {
                st->rollingBusyUs = (st->rollingBusyUs * 3u + instantLoadUs) >> 2;
            }
        } else if (!in->gpuBusy) {
            st->rollingBusyUs = (st->rollingBusyUs * 3u) >> 2;
        }

        const bool touchFloor = in->touchActive || (st->touchGpuHoldMs > 0u);
        const uint32_t loadUs = (instantLoadUs > st->rollingBusyUs) ? instantLoadUs : st->rollingBusyUs;

        const bool wantOpp11 = (loadUs > kA825GovOpp11Us);
        const bool wantOpp10 = (loadUs > kA825GovOpp10Us) || in->heavyCompHint;
        const bool wantOpp8  = (loadUs > kA825GovOpp8Us) || touchFloor;

        uint32_t reqOpp = 5u;
        uint32_t reqBw  = 7u;
        if (wantOpp11 || wantOpp10 || wantOpp8) {
            const uint32_t desiredOpp = wantOpp11 ? 11u : (wantOpp10 ? 10u : 8u);
            if (gpuThmCeilOpp >= 6u) {
                // Smooth hardware-table stair-step across OPP 11 / 10 / 8 / 7 / 6: retain full BW 11!
                reqOpp = (desiredOpp < gpuThmCeilOpp) ? desiredOpp : gpuThmCeilOpp;
                reqBw  = 11u;
            } else if (gpuThmCeilOpp >= 5u && (wantOpp11 || wantOpp10)) {
                // Heavy/interactive frame at pre-severe OPP 5 (688 MHz): retain full BW 11!
                reqOpp = 5u;
                reqBw  = 11u;
            }
        }

        // 120 Hz anti-oscillation hold: keep boosted OPP steady across brief light sub-frames
        // and prevent 125 Hz BW 11 <-> BW 7 HFI vote storms when thermally capped at OPP 5.
        const uint32_t holdRefreshUs = (st->curOpp >= 10u) ? kA825GovHoldRefresh10Us : kA825GovHoldRefresh8Us;
        if (reqOpp > 5u && reqOpp >= st->curOpp) {
            st->heavyHoldMs = kA825GovHeavyHoldMs;
            tgtOpp = reqOpp;
            tgtBw  = reqBw;
        } else if (st->curOpp > 5u &&
                   (loadUs > holdRefreshUs || in->heavyCompHint || (touchFloor && st->curOpp <= 8u))) {
            st->heavyHoldMs = kA825GovHeavyHoldMs;
            tgtOpp = st->curOpp;
            tgtBw  = st->curBw;
        } else if (st->curOpp > 5u) {
            if (st->heavyHoldMs > 0u) {
                tgtOpp = st->curOpp;
                tgtBw  = st->curBw;
                st->heavyHoldMs = (st->heavyHoldMs > dtMs) ? (st->heavyHoldMs - dtMs) : 0u;
            } else if (st->curOpp > 8u) {
                if (reqOpp >= 10u) {
                    tgtOpp = 10u;
                    tgtBw  = 11u;
                    st->heavyHoldMs = kA825GovHeavyHoldMs;
                } else {
                    tgtOpp = 8u;
                    tgtBw  = 11u;
                    st->heavyHoldMs = kA825GovStepdownHoldMs;
                }
            } else {
                tgtOpp = 5u;
                tgtBw  = reqBw;
                st->heavyHoldMs = (reqBw > 7u) ? kA825GovHeavyHoldMs : 0u;
            }
        } else {
            tgtOpp = 5u;
            if (reqBw > 7u) {
                st->heavyHoldMs = kA825GovHeavyHoldMs;
                tgtBw = reqBw;
            } else if (st->curBw > 7u && st->heavyHoldMs > 0u) {
                tgtBw = st->curBw;
                st->heavyHoldMs = (st->heavyHoldMs > dtMs) ? (st->heavyHoldMs - dtMs) : 0u;
            } else {
                tgtBw = reqBw;
                st->heavyHoldMs = 0u;
            }
        }
    } else {
        if (st->idleMs < 60000u) {
            const uint32_t nxt = st->idleMs + dtMs;
            st->idleMs = (nxt > 60000u) ? 60000u : nxt;
        }
        st->heavyHoldMs = (st->heavyHoldMs > dtMs) ? (st->heavyHoldMs - dtMs) : 0u;
        st->touchGpuHoldMs = (st->touchGpuHoldMs > dtMs) ? (st->touchGpuHoldMs - dtMs) : 0u;
        st->rollingBusyUs = (st->rollingBusyUs * 3u) >> 2;
        const bool coldBootFloor = (!in->launchTurboActive && in->nowNs < UINT64_C(240000000000) && dispFlips < 60u);

        if (st->idleMs >= kA825GovIdleCoolMs) {
            st->heavyHoldMs = 0u;
            st->touchGpuHoldMs = 0u;
            st->rollingBusyUs = 0u;
            if (cpuLaunchBoost) {
                cpuTier = turboTier;
            } else if (coldBootFloor) {
                cpuTier = 2u;  // kA825CpuTierActiveEff
            } else {
                cpuTier = 0u;  // kA825CpuTierIdle
            }
            tgtOpp = idleOpp;
            tgtBw  = idleBw;
        } else if (st->idleMs >= kA825GovIdleTransMs) {
            st->touchGpuHoldMs = 0u;
            st->rollingBusyUs = 0u;
            cpuTier = cpuLaunchBoost ? turboTier : 2u;
            if (st->heavyHoldMs > 0u && st->curOpp > 5u) {
                tgtOpp = (st->curOpp > 8u) ? 8u : st->curOpp;
                tgtBw  = (tgtOpp >= 8u) ? 9u : 7u;
            } else {
                st->heavyHoldMs = 0u;
                tgtOpp = 3u;
                tgtBw  = 6u;
            }
        } else {
            cpuTier = cpuLaunchBoost ? turboTier : 2u;
            if (st->heavyHoldMs > 0u && st->curOpp > 5u) {
                tgtOpp = st->curOpp;
                tgtBw  = st->curBw;
            } else if (st->heavyHoldMs > 0u && st->curOpp == 5u && st->curBw > 7u) {
                tgtOpp = 5u;
                tgtBw  = st->curBw;
            } else {
                tgtOpp = (st->curOpp > 5u) ? 5u : (st->curOpp ? st->curOpp : 5u);
                tgtBw  = (tgtOpp <= 3u) ? 6u : 7u;
            }
        }
    }

    // GPU-WAKE-BOOST-01: 600 ms OPP10/BW11/turboTier burst on S2Idle wake so the first
    // Lock Screen / SpringBoard frame renders with zero stutter; clamped below by thermal envelope!
    if (st->wakeBoostMs > 0u) {
        if (tgtOpp < 10u) tgtOpp = 10u;
        if (tgtBw < 11u)  tgtBw  = 11u;
        if (cpuTier < turboTier) cpuTier = turboTier;
        if (!in->wakingFromSleep) {
            st->wakeBoostMs = (st->wakeBoostMs > dtMs) ? (st->wakeBoostMs - dtMs) : 0u;
        }
    }

    if (st->appExecBoostMs > 0u && !appExecArmedNow) {
        st->appExecBoostMs = (st->appExecBoostMs > dtMs) ? (st->appExecBoostMs - dtMs) : 0u;
    }

    // Peak-die thermal guard (>= 78.0 C CPU) unconditionally clamps CPU <= t1 (Prime X4 480 MHz floor)
    // across boot-turbo tail and post-SpringBoard settle while leaving cold boot (< 78 C) untouched.
    const bool cpuPeakDieGuard = in->tsensValid && (cpuD >= kA825ThmPeakDieGuardCpuDc);

    // Bounded warm app-launch t2 (1824 MHz) grace:
    // Allow ActiveEff (t2, NEVER t3) during the first <= 1500 ms of appExecBoost across soft
    // thermalCapped ONLY when GPU is idle, not in boot-turbo or severe thermal, and strictly
    // below < 77.5 C CPU and < 75.0 C GPU, with an 8 s anti-retrigger cooldown.
    const bool warmAppExecGrace =
        (st->appExecBoostMs > 0u) &&
        (st->appExecWarmGraceMs > 0u) &&
        !in->bootTurboActive &&
        !in->gpuBusy &&
        !st->severeThermal &&
        !st->cpuSevereThermal &&
        !st->cpuHardThermalRelief &&
        !cpuPeakDieGuard &&
        st->thermalCapped &&
        in->tsensValid &&
        (cpuD < kA825ThmAppExecGraceMaxCpuDc) &&
        (gpuD < kA825ThmAppExecGraceMaxGpuDc);
    if (warmAppExecGrace && st->appExecWarmCooldownMs == 0u) {
        st->appExecWarmCooldownMs = kA825GovAppExecWarmCooldownMs;
    }

    // Hard thermal safety envelope (< 85 C guaranteed!)
    if (st->severeThermal) {
        // gpuSevere (gpuD >= 79 C) or unknown-zone pkg severe: hard-cap GPU <= OPP 3 / BW 6 + CPU <= t1
        // (or t0 under >= 82.5 C CPU hard peak-die relief to guarantee < 85 C under all-core saturation).
        if (tgtOpp > 3u) tgtOpp = 3u;
        if (tgtBw > 6u)  tgtBw  = 6u;
        const uint32_t maxCpu = st->cpuHardThermalRelief ? 0u : 1u;
        if (cpuTier > maxCpu) cpuTier = maxCpu;
    } else {
        if (st->cpuHardThermalRelief) {
            // >= 82.5 C CPU hard peak-die relief (clears <= 80.5 C): step 5x A720-Big 1401 -> 787 MHz
            // & 2x Eff 979 -> 614 MHz (t0, Prime X4 stays 480 MHz) to arrest >83.5 C spikes cleanly!
            cpuTier = 0u;
        } else if ((st->thermalCapped || st->cpuSevereThermal || cpuPeakDieGuard) && cpuTier > 1u) {
            if (warmAppExecGrace) {
                if (cpuTier > 2u) cpuTier = 2u;  // Bounded t2 (1824 MHz), NEVER t3
            } else {
                cpuTier = 1u;
            }
        }
        if (tgtOpp > gpuThmCeilOpp) {
            tgtOpp = gpuThmCeilOpp;
            if (tgtBw > 11u) tgtBw = 11u;
        }
    }

    st->curOpp = tgtOpp;
    st->curBw  = tgtBw;
    out->tgtOpp = tgtOpp;
    out->tgtBw  = tgtBw;
    out->cpuTier = cpuTier;
    out->gpuThermalCeilOpp = gpuThmCeilOpp;
    out->turboThermalBlocked = st->turboThermalBlocked;
    out->thermalCapped = st->thermalCapped;
    out->cpuSevereThermal = st->cpuSevereThermal;
    out->gpuThermalMid = st->gpuThermalMid;
    out->gpuThermalStep7 = st->gpuThermalStep7;
    out->gpuThermalCapped = st->gpuThermalCapped;
    out->gpuThermalStep5 = st->gpuThermalStep5;
    out->severeThermal = st->severeThermal;
    out->cpuHardThermalRelief = st->cpuHardThermalRelief;
}

// Lock-free PWR1 standby ring telemetry helper:
// Returns 1u when GPU is asleep (GX OOB released, GMU slumber, or CX slumber), 0u when awake/unstarted.
// Reports live OPP index in *outOpp (0 when unstarted, GMU-slumbered, or CX-collapsed).
static inline uint32_t tb376fcA825ComputePwrTelemetry(
    bool started,
    bool oobHeld,
    uint8_t slumberActive,
    uint8_t cxCollapsed,
    uint32_t dcvsOpp,
    uint8_t *outOpp) {
    if (!started) {
        if (outOpp) *outOpp = 0u;
        return 0u;
    }
    const uint32_t deepSleep = (slumberActive != 0u || cxCollapsed != 0u) ? 1u : 0u;
    const uint32_t asleep = (!oobHeld || deepSleep != 0u) ? 1u : 0u;
    if (outOpp) {
        *outOpp = (deepSleep != 0u) ? 0u : ((dcvsOpp <= 0xFFu) ? static_cast<uint8_t>(dcvsOpp) : static_cast<uint8_t>(0xFFu));
    }
    return asleep;
}

// Adreno 825 (Gen8.6.0, SM8735P) hwctr multi-pipe normalization & wrap/reset delta helpers:
// RBBM_PERFCTR_RBBM_0 (sel=6) is single-clock (1x); SP/TP/RB/UCHE aggregate across 4 slices/cores,
// and SP_ALU_WORKING_CYCLES aggregates across 4 SPs x 4 ALU pipes = 16x per clock.
static constexpr uint32_t kA825HwCtrSpPipes    = 4u;
static constexpr uint32_t kA825HwCtrSpAluPipes = 16u;
static constexpr uint32_t kA825HwCtrTpPipes    = 4u;
static constexpr uint32_t kA825HwCtrRbPipes    = 4u;
static constexpr uint32_t kA825HwCtrUchePipes  = 4u;
static constexpr uint64_t kA825HwCtrMaxDelta   = UINT64_C(1) << 40;
static constexpr uint64_t kA825HwCtrMask48     = UINT64_C(0x0000FFFFFFFFFFFF);

static inline uint64_t tb376fcA825HwCtrDelta(uint64_t cur, uint64_t *prev, bool oobNow) {
    if (!oobNow || !prev) {
        return 0ull;
    }
    const uint64_t p = *prev;
    *prev = cur;
    if (cur == p) {
        return 0ull;
    }
    if (cur > p) {
        const uint64_t d = cur - p;
        return (d < kA825HwCtrMaxDelta) ? d : 0ull;
    }
    // cur < p: distinguish 64-bit wrap, 48-bit wrap, and GX IFPC reset-to-zero (fail-closed on garbage).
    if ((UINT64_MAX - p) < kA825HwCtrMaxDelta && cur < kA825HwCtrMaxDelta) {
        const uint64_t d = (UINT64_MAX - p) + 1ull + cur;
        return (d < kA825HwCtrMaxDelta) ? d : 0ull;
    }
    if (p <= kA825HwCtrMask48 &&
        (kA825HwCtrMask48 - p) < (UINT64_C(1) << 36) &&
        cur < (UINT64_C(1) << 36)) {
        const uint64_t d = (kA825HwCtrMask48 - p) + 1ull + cur;
        return (d < kA825HwCtrMaxDelta) ? d : 0ull;
    }
    return (cur < kA825HwCtrMaxDelta) ? cur : 0ull;
}

static inline uint32_t tb376fcA825HwCtrPct(uint64_t val, uint64_t dRbbm, uint32_t pipeScale) {
    if (dRbbm < 1000ull || val == 0ull) {
        return 0u;
    }
    const uint64_t scale = (pipeScale > 0u) ? static_cast<uint64_t>(pipeScale) : 1ull;
    if (dRbbm > (UINT64_MAX / scale)) {
        return 0u;
    }
    const uint64_t denom = dRbbm * scale;
    if (val >= denom) {
        return 100u;
    }
    if (val <= (UINT64_MAX / 100ull)) {
        return static_cast<uint32_t>((val * 100ull) / denom);
    }
    return static_cast<uint32_t>(val / (denom / 100ull));
}

// Telemetry Fixes ((2) /):
// 1. Bounded [tb376fc-gpu-cli] buffer formatter (<= 191 payload chars -> <= 216 B total IOLog <= 220 B L0 cap).
//    Prevents XNU ~255 B IOLog truncation from eating '\n' and merging onto [tb376fc-gpu], rolls back any
//    partially fitting client entry cleanly, and appends a compact " +N" omitted-client count when capped.
static constexpr size_t kA825CliBufBytes = 192u;
static constexpr size_t kA825CliSuffixReserve = 6u;  // Fits " +999" (5 B) + NUL

static inline bool tb376fcA825CliPutChar(char *buf, size_t maxContent, size_t *ioCur, char c) {
    if (*ioCur >= maxContent) return false;
    buf[(*ioCur)++] = c;
    return true;
}

static inline bool tb376fcA825CliPutStr(char *buf, size_t maxContent, size_t *ioCur, const char *s) {
    if (!s) return true;
    while (*s != '\0') {
        if (!tb376fcA825CliPutChar(buf, maxContent, ioCur, *s++)) return false;
    }
    return true;
}

static inline bool tb376fcA825CliPutU64(char *buf, size_t maxContent, size_t *ioCur, uint64_t v) {
    char digits[20];
    size_t nd = 0u;
    do {
        digits[nd++] = static_cast<char>('0' + (v % 10ull));
        v /= 10ull;
    } while (v != 0ull && nd < sizeof(digits));
    while (nd > 0u) {
        if (!tb376fcA825CliPutChar(buf, maxContent, ioCur, digits[--nd])) return false;
    }
    return true;
}

static inline void tb376fcA825CliBufAppendEntry(
    char *buf,
    size_t bufCap,
    size_t *ioPos,
    uint32_t *ioOmitted,
    bool *ioStopped,
    uint32_t clientId,
    const char *procName,
    uint32_t poolCount,
    uint64_t poolMiB,
    uint32_t impCount,
    uint64_t impMiB) {
    if (!buf || !ioPos || !ioOmitted || !ioStopped || bufCap == 0u) return;
    if (poolCount == 0u && impCount == 0u) return;
    if (*ioStopped) {
        ++(*ioOmitted);
        return;
    }
    const size_t maxContent = (bufCap > (kA825CliSuffixReserve + 1u))
        ? (bufCap - 1u - kA825CliSuffixReserve) : 0u;
    const size_t savedPos = (*ioPos < bufCap) ? *ioPos : (bufCap - 1u);
    size_t cur = savedPos;
    const char *nm = (procName && procName[0] != '\0') ? procName : "?";
    bool ok = true;
    if (savedPos > 0u) ok = tb376fcA825CliPutChar(buf, maxContent, &cur, ' ');
    if (ok) ok = tb376fcA825CliPutChar(buf, maxContent, &cur, 'c');
    if (ok) ok = tb376fcA825CliPutU64(buf, maxContent, &cur, clientId);
    if (ok) ok = tb376fcA825CliPutChar(buf, maxContent, &cur, '(');
    if (ok) ok = tb376fcA825CliPutStr(buf, maxContent, &cur, nm);
    if (ok) ok = tb376fcA825CliPutStr(buf, maxContent, &cur, ")=");
    if (ok) ok = tb376fcA825CliPutU64(buf, maxContent, &cur, poolCount);
    if (ok) ok = tb376fcA825CliPutChar(buf, maxContent, &cur, '/');
    if (ok) ok = tb376fcA825CliPutU64(buf, maxContent, &cur, poolMiB);
    if (ok) ok = tb376fcA825CliPutStr(buf, maxContent, &cur, "M+");
    if (ok) ok = tb376fcA825CliPutU64(buf, maxContent, &cur, impCount);
    if (ok) ok = tb376fcA825CliPutChar(buf, maxContent, &cur, '/');
    if (ok) ok = tb376fcA825CliPutU64(buf, maxContent, &cur, impMiB);
    if (ok) ok = tb376fcA825CliPutChar(buf, maxContent, &cur, 'M');
    if (ok) {
        buf[cur] = '\0';
        *ioPos = cur;
    } else {
        buf[savedPos] = '\0';
        *ioPos = savedPos;
        *ioStopped = true;
        ++(*ioOmitted);
    }
}

static inline void tb376fcA825CliBufFinalize(
    char *buf,
    size_t bufCap,
    size_t *ioPos,
    uint32_t omitted) {
    if (!buf || !ioPos || bufCap == 0u) return;
    const size_t savedPos = (*ioPos < bufCap) ? *ioPos : (bufCap - 1u);
    buf[savedPos] = '\0';
    *ioPos = savedPos;
    if (omitted == 0u) return;
    const size_t maxContent = bufCap - 1u;
    size_t cur = savedPos;
    bool ok = true;
    if (savedPos > 0u) ok = tb376fcA825CliPutChar(buf, maxContent, &cur, ' ');
    if (ok) ok = tb376fcA825CliPutChar(buf, maxContent, &cur, '+');
    if (ok) ok = tb376fcA825CliPutU64(buf, maxContent, &cur, omitted);
    if (ok) {
        buf[cur] = '\0';
        *ioPos = cur;
    } else {
        buf[savedPos] = '\0';
    }
}

// 2. xray2 retired submit OPP attribution ((2) /):
//    Use the submit-time latched OPP stored in StampMeta::submitOpp so a retired compositor submit
//    reflects its actual execution OPP even if DCVS has since stepped down to idle opp=1 or slumber opp=0.
static inline uint32_t tb376fcA825ResolveRetiredOpp(
    uint32_t latchedSubmitOpp,
    uint32_t currentDcvsOpp) {
    return (latchedSubmitOpp != 0u) ? latchedSubmitOpp : currentDcvsOpp;
}

// ============================================================================
// 9. Area 2B: Pure-Core Parked Overflow Cache Trim Policy (0 __DATA, 0 FP/SIMD)
//    Selects free, unmapped parked slots in gA825.ovf[] to evict/orphan:
//      - Standby drain (S2Idle): evict all non-orphan slots with age >= minDwell.
//      - Idle TTL: evict any non-orphan slot unused for >= 30 s.
//      - Pool-healthy (free >= 512 MiB): retain at most 1 warm slot <= 80 MiB
//        (most recently parked, breaking ties by clean && !scrubbing, then larger <= 80 MiB)
//        and evict excess / >80 MiB slots once age >= minDwell.
//      - Pool pressure (free < 512 MiB): preserve all recent (< 30 s) slots for fast reuse!
// ============================================================================
static constexpr uint64_t kA825OverflowIdleTtlNs          = UINT64_C(30000000000); // 30 s idle TTL
static constexpr uint64_t kA825OverflowMinDwellNs         = UINT64_C(500000000);   // 500 ms post-park settle guard
static constexpr uint32_t kA825OverflowHealthyPoolFreeKiB = (512u << 10);          // 512 MiB healthy pool floor
static constexpr uint32_t kA825OverflowHealthyMaxSlots    = 1u;                    // <= 1 warm slot when pool healthy
static constexpr uint64_t kA825OverflowHealthyMaxBytes    = (80ull << 20);         // <= 80 MiB warm slot when pool healthy
static constexpr uint64_t kA825OverflowTrimPeriodNs       = UINT64_C(5000000000);  // 5 s awake trim cadence
static constexpr uint64_t kA825OverflowPreferPoolHeadroomBytes = (UINT64_C(128) << 20);  // 128 MiB pool reserve

// Prefer GPU pool over parked XNU-DRAM overflow slots whenever the pool has
// >= (reqBytes + 128 MiB) free so transient 64/80 MiB BOs naturally migrate back into
// the GPU pool and parked overflow slots age out via the 30 s idle TTL instead of
// ping-ponging indefinitely in XNU DRAM. Overflow-safe pure C11/C++ helper (+0 B __DATA).
static inline bool tb376fc_a825_ovf_should_prefer_pool(
    uint64_t poolFreeBytes,
    uint64_t reqBytes) {
    if (reqBytes == 0ull || reqBytes > (UINT64_MAX - kA825OverflowPreferPoolHeadroomBytes)) {
        return false;
    }
    return poolFreeBytes >= (reqBytes + kA825OverflowPreferPoolHeadroomBytes);
}

struct Tb376fcA825OvfSlotView {
    uint64_t bytes;
    uint64_t parkedNs;
    bool occupied;
    bool clean;
    bool scrubbing;
    bool orphan;
};

static inline uint32_t tb376fcA825SelectOverflowTrimMask(
    const Tb376fcA825OvfSlotView *slots,
    uint32_t slotCount,
    uint64_t nowNs,
    uint32_t poolFreeKiB,
    bool standbyDrain) {
    if (!slots || slotCount == 0u) return 0u;
    const uint32_t n = (slotCount > 32u) ? 32u : slotCount;
    uint32_t evictMask = 0u;

    auto slotAgeNs = [&](uint32_t idx) -> uint64_t {
        return (nowNs >= slots[idx].parkedNs) ? (nowNs - slots[idx].parkedNs) : 0ull;
    };

    // Pass 1: S2Idle standby drain OR >= 30 s idle TTL eviction (skipping orphan & < minDwell slots).
    for (uint32_t i = 0u; i < n; ++i) {
        if (!slots[i].occupied || slots[i].orphan) continue;
        const uint64_t ageNs = slotAgeNs(i);
        if (ageNs < kA825OverflowMinDwellNs) continue;
        if (standbyDrain || ageNs >= kA825OverflowIdleTtlNs) {
            evictMask |= (UINT32_C(1) << i);
        }
    }
    if (standbyDrain) {
        return evictMask;
    }

    // Pass 2: When pool is healthy (free >= 512 MiB), cap surviving slots to <= 1 slot AND <= 80 MiB.
    // Under pool pressure (free < 512 MiB), preserve all recent (< 30 s) slots for fast reuse hits!
    if (poolFreeKiB < kA825OverflowHealthyPoolFreeKiB) {
        return evictMask;
    }

    // Choose at most 1 warm surviving slot with bytes <= 80 MiB (most recently parked first;
    // tie-break by clean && !scrubbing, then larger size <= 80 MiB).
    int keepIdx = -1;
    uint64_t keepNs = 0ull;
    bool keepReady = false;
    uint64_t keepBytes = 0ull;
    for (uint32_t i = 0u; i < n; ++i) {
        if (!slots[i].occupied || slots[i].orphan) continue;
        if ((evictMask & (UINT32_C(1) << i)) != 0u) continue;
        if (slots[i].bytes > kA825OverflowHealthyMaxBytes) continue;
        const bool ready = slots[i].clean && !slots[i].scrubbing;
        bool better = false;
        if (keepIdx < 0) {
            better = true;
        } else if (slots[i].parkedNs != keepNs) {
            better = (slots[i].parkedNs > keepNs);
        } else if (ready != keepReady) {
            better = ready;
        } else if (slots[i].bytes != keepBytes) {
            better = (slots[i].bytes > keepBytes);
        }
        if (better) {
            keepIdx = static_cast<int>(i);
            keepNs = slots[i].parkedNs;
            keepReady = ready;
            keepBytes = slots[i].bytes;
        }
    }

    for (uint32_t i = 0u; i < n; ++i) {
        if (!slots[i].occupied || slots[i].orphan) continue;
        if ((evictMask & (UINT32_C(1) << i)) != 0u) continue;
        if (static_cast<int>(i) == keepIdx) continue;
        if (slotAgeNs(i) < kA825OverflowMinDwellNs) continue;
        evictMask |= (UINT32_C(1) << i);
    }
    return evictMask;
}

// ============================================================================
// 10. Cold-Boot EPSS t3 Headroom Lift (0 __DATA, 0 FP/SIMD)
//     Strictly boot-only, thermally guarded lift with hysteresis while
//     bootTurboActive == 1 (before SpringBoard clamps boot-turbo):
//       - Trips OFF when CPU die >= 68.0 C (680 dC)
//       - Stays OFF until CPU die <= 64.0 C (640 dC) to prevent tier thrashing
//       - Before first TSENS reading during cold early boot (!tsensValid), active.
//     Lifts boot t3 targets from 1650/2350/2550/2400 MHz -> 1950/2750/3150/2950 MHz.
//     The instant bootTurboActive == 0, immediately clamps back to proven
//     post-boot t3/t2/t1/t0 rows (post-boot 100% unchanged).
// ============================================================================
static constexpr int32_t  kA825EpssBootLiftMaxCpuDc   = 680;  // 68.0 C trip ceiling
static constexpr int32_t  kA825EpssBootLiftClearCpuDc = 640;  // 64.0 C re-enable hysteresis
static constexpr uint32_t kA825EpssBootLiftTargetMhz[4] = {
    1950u, 2750u, 3150u, 2950u
};

static inline uint32_t tb376fcA825PickBootEpssRow(
    const uint32_t *mhz,
    const uint32_t *cores,
    uint32_t rows,
    uint32_t domainIdx,
    uint32_t normalTurboRow) {
    if (!mhz || rows == 0u) return 0u;
    const uint32_t safeNormal = (normalTurboRow < rows) ? normalTurboRow : (rows - 1u);
    if (domainIdx >= 4u) return safeNormal;
    const uint32_t targetMhz = kA825EpssBootLiftTargetMhz[domainIdx];
    uint32_t maxRow = rows - 1u;
    if (domainIdx == 2u && rows >= 2u) {
        maxRow = rows - 2u;  // preserve 1-step thermal headroom below absolute peak on prime core
    }
    uint32_t best = 0u;
    bool foundAny = false;
    for (uint32_t i = 0u; i <= maxRow; ++i) {
        if (domainIdx != 2u && cores && cores[i] == 1u) continue;
        if (!foundAny) { best = i; foundAny = true; }
        if (mhz[i] <= targetMhz) {
            best = i;
        }
    }
    if (!foundAny) {
        for (uint32_t i = 0u; i <= maxRow; ++i) {
            if (mhz[i] <= targetMhz) best = i;
        }
    }
    if (best >= rows || mhz[best] > 3600u) return safeNormal;
    if (best < safeNormal) return safeNormal;
    return best;
}

static inline bool tb376fcA825ShouldUseBootEpssLift(
    uint32_t epssMode,
    uint32_t tier,
    bool bootTurboActive,
    bool tsensValid,
    int32_t tsensCpuDeciC,
    bool wasLiftActive) {
    if (epssMode != 1u) return false;
    if (tier != 3u) return false;  // kA825CpuTierLaunchTurbo only
    if (!bootTurboActive) return false;
    if (!tsensValid) return true;
    if (wasLiftActive) {
        return (tsensCpuDeciC < kA825EpssBootLiftMaxCpuDc);
    }
    return (tsensCpuDeciC <= kA825EpssBootLiftClearCpuDc);
}

static inline uint32_t tb376fcA825SelectEpssDomainRow(
    uint32_t normalRow,
    uint32_t bootLiftRow,
    uint32_t domRows,
    bool useBootLift) {
    if (domRows == 0u) return 0u;
    uint32_t r = useBootLift ? bootLiftRow : normalRow;
    if (r >= domRows) {
        r = (normalRow < domRows) ? normalRow : (domRows - 1u);
    }
    return r;
}

// ============================================================================
// 11. AGX Secondary-Open Boot-Race Wait Helpers (0 __DATA, 0 FP/SIMD)
//     Replaces kIOReturnBusy deferral in AGXAccelerator::newUserClient with a
//     bounded sleep until initial compositor Turnip smoke finishes (gTurnipDone),
//     so early daemons (e.g. cameracaptured) never permanently cache
//     MTLCreateSystemDefaultDevice() == nil via dispatch_once.
// ============================================================================
static constexpr uint64_t kA825SecondaryOpenMaxWaitNs    = UINT64_C(5000000000);  // 5 s per caller
static constexpr uint64_t kA825SecondaryOpenPublishCapNs = UINT64_C(15000000000); // 15 s post-AGX publish
static constexpr uint32_t kA825SecondaryOpenMaxSleepMs   = 5000u;

static inline bool tb376fcA825IsTurnipDoneMarker(uint32_t code) {
    return (code == 0x6fffu || code == 0x6ffeu || code == 0x6802u || code == 0x6803u);
}

static inline uint64_t tb376fcA825SecondaryOpenDeadlineNs(uint64_t waitStartNs, uint64_t agxPublishNs) {
    const uint64_t selfLimit = (waitStartNs <= UINT64_MAX - kA825SecondaryOpenMaxWaitNs)
        ? (waitStartNs + kA825SecondaryOpenMaxWaitNs)
        : UINT64_MAX;
    if (agxPublishNs == 0ull) {
        return selfLimit;
    }
    const uint64_t pubLimit = (agxPublishNs <= UINT64_MAX - kA825SecondaryOpenPublishCapNs)
        ? (agxPublishNs + kA825SecondaryOpenPublishCapNs)
        : UINT64_MAX;
    return (pubLimit < selfLimit) ? pubLimit : selfLimit;
}

static inline uint32_t tb376fcA825SecondaryOpenSleepMs(uint64_t nowNs, uint64_t deadlineNs) {
    if (nowNs >= deadlineNs) return 0u;
    const uint64_t remNs = deadlineNs - nowNs;
    const uint64_t remMs = (remNs <= UINT64_MAX - UINT64_C(999999))
        ? ((remNs + UINT64_C(999999)) / UINT64_C(1000000))
        : static_cast<uint64_t>(kA825SecondaryOpenMaxSleepMs);
    if (remMs == 0ull) return 1u;
    if (remMs > static_cast<uint64_t>(kA825SecondaryOpenMaxSleepMs)) {
        return kA825SecondaryOpenMaxSleepMs;
    }
    return static_cast<uint32_t>(remMs);
}

struct Tb376fcA825SecondaryWaitResult {
    bool waited;
    bool smokeDone;
    bool forcedTimeout;
    uint64_t waitedMs;
};

template <typename NowNsFn, typename SleepMsFn, typename WakeAllFn>
static inline Tb376fcA825SecondaryWaitResult tb376fcA825WaitForTurnipSmokeLocked(
    bool *turnipDone,
    uint64_t agxPublishNs,
    NowNsFn &&nowNsFn,
    SleepMsFn &&sleepMsFn,
    WakeAllFn &&wakeAllFn) {
    Tb376fcA825SecondaryWaitResult res A825_UNINIT;
    res.waited = false;
    res.smokeDone = false;
    res.forcedTimeout = false;
    res.waitedMs = 0ull;
    if (!turnipDone) return res;
    if (*turnipDone) {
        res.smokeDone = true;
        return res;
    }
    const uint64_t waitStartNs = nowNsFn();
    const uint64_t deadlineNs = tb376fcA825SecondaryOpenDeadlineNs(waitStartNs, agxPublishNs);
    uint64_t nowNs = waitStartNs;
    while (!*turnipDone) {
        if (nowNs >= deadlineNs) {
            *turnipDone = true;
            res.forcedTimeout = true;
            wakeAllFn();
            break;
        }
        const uint32_t sleepMs = tb376fcA825SecondaryOpenSleepMs(nowNs, deadlineNs);
        res.waited = true;
        sleepMsFn(sleepMs);
        nowNs = nowNsFn();
    }
    if (!res.forcedTimeout && *turnipDone) {
        res.smokeDone = true;
    }
    if (nowNs > waitStartNs) {
        res.waitedMs = (nowNs - waitStartNs) / UINT64_C(1000000);
    }
    return res;
}

// ============================================================================
// 12. Camera-Active Compositor Submit Pacing (0 __DATA, 0 FP/SIMD)
//     When a non-compositor GPU client (e.g. cameracaptured / avconferenced) has
//     submitted within the last 250 ms, prevent backboardd from stacking 2-3
//     40 ms frames back-to-back in RB0 by waiting (lock-free, bounded <= 45 ms,
//     never failing the submit on timeout) for backboardd's previous in-flight
//     fence before taking gA825.lock. Zero overhead when camera is idle (>250 ms).
//     Kill-switch: tb376fc-gpu-cam-pace=0 (default ON).
// ============================================================================
static constexpr uint64_t kA825CamPaceActiveWindowNs = UINT64_C(250000000);  // 250 ms recent bg-client window
static constexpr uint32_t kA825CamPaceWaitTimeoutMs  = 45u;                  // bounded wait (never fail submit)

static inline bool tb376fcA825StrHasPrefix(const char *s, const char *pfx) {
    if (!s || !pfx) return false;
    for (size_t i = 0u; pfx[i] != '\0'; ++i) {
        if (s[i] != pfx[i]) return false;
    }
    return true;
}

// Scope default camPace (tb376fc-gpu-cam-pace=1) strictly to real-time camera/video-call
// clients so 120 Hz backboardd compositing is NOT serialized behind heavy Maps/Freeform/Notes/Photos
// app Metal submits. Passing tb376fc-gpu-cam-pace=2 restores legacy all-bg pacing; =0 disables.
static inline bool tb376fcA825IsCamPaceClient(const char *procName) {
    if (!procName || procName[0] == '\0') return false;
    return tb376fcA825StrHasPrefix(procName, "cameracaptured") ||
           tb376fcA825StrHasPrefix(procName, "avconferenced") ||
           tb376fcA825StrHasPrefix(procName, "UVCAssistant") ||
           tb376fcA825StrHasPrefix(procName, "FaceTime") ||
           tb376fcA825StrHasPrefix(procName, "Camera") ||
           tb376fcA825StrHasPrefix(procName, "BarcodeScanner") ||
           tb376fcA825StrHasPrefix(procName, "PhotoBooth") ||
           tb376fcA825StrHasPrefix(procName, "Magnifier") ||
           tb376fcA825StrHasPrefix(procName, "VTDecoder") ||
           tb376fcA825StrHasPrefix(procName, "VTEncoder") ||
           tb376fcA825StrHasPrefix(procName, "mediaserverd");
}

static inline bool tb376fcA825ShouldPaceCompSubmit(
    bool camPaceEnabled,
    bool isCompSub,
    uint32_t ibCount,
    uint64_t nowNs,
    uint64_t lastBgSubmitNs,
    uint32_t prevCompFence,
    uint32_t observedFence) {
    if (!camPaceEnabled || !isCompSub || ibCount == 0u) return false;
    if (prevCompFence == 0u || lastBgSubmitNs == 0ull) return false;
    if (nowNs < lastBgSubmitNs || (nowNs - lastBgSubmitNs) > kA825CamPaceActiveWindowNs) return false;
    return static_cast<int32_t>(observedFence - prevCompFence) < 0;
}

// ============================================================================
// 13. Coherent Active-Touch Filtering for DCVS & Awake IFPC (0 __DATA, 0 FP/SIMD)
//     Novatek finger-up and palm-cancel frames emit contactCount >= 1 with
//     tipDown == 0 (native_touch_ids[i] == 0), leaving native_touch_count > 0
//     after finger lift. Counting only slots with native_touch_ids[i] != 0
//     keeps touch-down/hold/stylus boost instant while allowing awake idle to
//     step down to OPP 1 and release OOB_GPU after finger lift.
// ============================================================================
static constexpr uint32_t kA825MaxTouchSlots = 10u;

static inline uint32_t tb376fcA825CountActiveTouches(
    uint32_t reportedCount,
    const int *touchIds,
    uint32_t maxSlots) {
    if (!touchIds || reportedCount == 0u || maxSlots == 0u) {
        return 0u;
    }
    const uint32_t cap = (maxSlots < kA825MaxTouchSlots) ? maxSlots : kA825MaxTouchSlots;
    const uint32_t lim = (reportedCount < cap) ? reportedCount : cap;
    uint32_t active = 0u;
    for (uint32_t i = 0u; i < lim; ++i) {
        if (touchIds[i] != 0) {
            ++active;
        }
    }
    return active;
}

static inline bool tb376fcA825IsTouchActive(
    uint32_t curSeq,
    uint32_t lastSeq,
    uint32_t activeFingers) {
    return (curSeq != lastSeq) || (activeFingers > 0u);
}

// ============================================================================
// 14. DPU Early-Retire VBlank Latch Guard (0 __DATA, 0 FP/SIMD)
//     Holds compositor GPU ring-buffer submits during an armed Mode 1..3 early
//     retire window until hardware VBlank latch confirms DPU has finished
//     scanning out the previous front buffer, preventing mid-scanout clear/draw
//     corruption while preserving full CPU-side pipelining.
// ============================================================================
static constexpr uint32_t kA825DpuLatchGuardMaxWaitUs = 40000u;

static inline bool tb376fcA825DpuLatchGuardShouldWait(
    bool guardEnabled,
    bool isCompositor,
    uint32_t ibCount,
    bool gpuStarted,
    bool latchPending) {
    return guardEnabled && isCompositor && (ibCount > 0u) && gpuStarted && latchPending;
}

static inline uint32_t tb376fcA825DpuLatchGuardRemainingUs(
    uint64_t startUs,
    uint64_t nowUs,
    uint32_t maxWaitUs) {
    if (maxWaitUs == 0u) return 0u;
    if (nowUs <= startUs) return maxWaitUs;
    const uint64_t elapsed = nowUs - startUs;
    if (elapsed >= static_cast<uint64_t>(maxWaitUs)) return 0u;
    return static_cast<uint32_t>(static_cast<uint64_t>(maxWaitUs) - elapsed);
}

// Streaming, zero-allocation, fail-closed Gen8 PM4 scanner that determines
// whether a compositor IB1/IB2 submit references any GPU IOVA range backing
// the currently scanning-out DPU front buffer (`shownPa0`).
//   - Returns true (HIT / fail-closed) if any 64-bit payload pair falls inside
//     [lo, hi), or on malformed/unknown PM4 headers, nested IB3, indirect
//     chains, or child-IB overflow -> caller waits for VBlank latch.
//   - Returns false ONLY when the entire IB1 + unique IB2 graph is cleanly
//     parsed and proves zero reference to `shown_surf` (e.g. 3rd buffer S2 or
//     offscreen blur pass) -> 0.00 ms wait, full 120 Hz pipelining!
static constexpr uint32_t kA825Pm4ScanMaxTargets   = 4u;
static constexpr uint32_t kA825Pm4ScanMaxChildIbs  = 96u;
static constexpr uint32_t kA825Pm4ScanMaxIb1Ibs    = 32u;
static constexpr uint32_t kA825Pm4ScanMaxIb1Dwords = 32768u;
static constexpr uint32_t kA825Pm4ScanMaxIb2Dwords = 65536u;

struct Tb376fcA825IovaRange {
    uint64_t lo;
    uint64_t hi;
    uint32_t hi32Lo;
    uint32_t hi32Hi;
};

struct Tb376fcA825IbRef {
    uint64_t iova;
    uint32_t dwords;
    uint32_t pad;
};

struct Tb376fcA825Pm4ScanCtx {
    Tb376fcA825IovaRange targets[kA825Pm4ScanMaxTargets];
    uint32_t targetCount;
    uint32_t pktRemaining;
    uint32_t prevWord;
    uint32_t ibTmp[3];
    uint8_t  pktKind;        // 0=normal payload, 1=CP_INDIRECT_BUFFER (0x3F)
    uint8_t  ibWordIdx;
    bool     hasPrevWord;
    bool     allowChildIbs;
    bool     hit;
    bool     failClosed;
    uint16_t fcDetail;
    uint32_t childCount;
    Tb376fcA825IbRef childIbs[kA825Pm4ScanMaxChildIbs];
};

static inline void tb376fcA825Pm4ScanResetStream(
    Tb376fcA825Pm4ScanCtx *ctx,
    bool allowChildIbs) {
    if (!ctx) return;
    ctx->pktRemaining = 0u;
    ctx->prevWord = 0u;
    ctx->ibTmp[0] = 0u; ctx->ibTmp[1] = 0u; ctx->ibTmp[2] = 0u;
    ctx->pktKind = 0u;
    ctx->ibWordIdx = 0u;
    ctx->hasPrevWord = false;
    ctx->allowChildIbs = allowChildIbs;
}

static inline void tb376fcA825Pm4ScanInit(
    Tb376fcA825Pm4ScanCtx *ctx,
    const Tb376fcA825IovaRange *targets,
    uint32_t targetCount,
    bool allowChildIbs) {
    if (!ctx) return;
    ctx->targetCount = 0u;
    ctx->hit = false;
    ctx->failClosed = false;
    ctx->fcDetail = 0u;
    ctx->childCount = 0u;
    const uint32_t n = (targetCount > kA825Pm4ScanMaxTargets) ? kA825Pm4ScanMaxTargets : targetCount;
    for (uint32_t i = 0u; i < n; ++i) {
        if (targets[i].hi > targets[i].lo) {
            Tb376fcA825IovaRange &dst = ctx->targets[ctx->targetCount++];
            dst.lo = targets[i].lo;
            dst.hi = targets[i].hi;
            dst.hi32Lo = static_cast<uint32_t>(targets[i].lo >> 32);
            dst.hi32Hi = static_cast<uint32_t>((targets[i].hi - 1ull) >> 32);
        }
    }
    tb376fcA825Pm4ScanResetStream(ctx, allowChildIbs);
    if (ctx->targetCount == 0u) {
        ctx->hit = true;
        ctx->failClosed = true;
    }
}

static inline bool tb376fcA825Pm4ScanMatchAddr(
    const Tb376fcA825Pm4ScanCtx *ctx,
    uint32_t lo32,
    uint32_t hi32) {
    for (uint32_t t = 0u; t < ctx->targetCount; ++t) {
        const Tb376fcA825IovaRange &r = ctx->targets[t];
        if (hi32 >= r.hi32Lo && hi32 <= r.hi32Hi) {
            const uint64_t addr = static_cast<uint64_t>(lo32) | (static_cast<uint64_t>(hi32) << 32);
            if (addr >= r.lo && addr < r.hi) {
                return true;
            }
        }
    }
    return false;
}

static inline bool tb376fcA825Pm4ScanFeed(
    Tb376fcA825Pm4ScanCtx *ctx,
    const uint32_t *words,
    uint32_t dwordCount) {
    if (!ctx) return true;
    if (ctx->hit) return true;
    if (dwordCount > 0u && !words) {
        ctx->hit = true;
        ctx->failClosed = true;
        return true;
    }
    for (uint32_t i = 0u; i < dwordCount; ++i) {
        const uint32_t w = words[i];
        if (ctx->pktRemaining == 0u) {
            const uint32_t ptype = w >> 28;
            ctx->hasPrevWord = false;
            if (ptype == 4u) {
                ctx->pktRemaining = w & 0x7Fu;
                ctx->pktKind = 0u;
            } else if (ptype == 7u) {
                const uint32_t op = (w >> 16) & 0x7Fu;
                const uint32_t cnt = w & 0x7FFFu;
                ctx->pktRemaining = cnt;
                if (op == 0x3Fu) {
                    // CP_INDIRECT_BUFFER: 3 payload dwords (lo, hi, dwords)
                    if (!ctx->allowChildIbs || cnt != 3u) {
                        ctx->hit = true;
                        ctx->failClosed = true;
                        ctx->fcDetail = static_cast<uint16_t>(0x3F00u | (cnt & 0xFFu));
                        return true;
                    }
                    ctx->pktKind = 1u;
                    ctx->ibWordIdx = 0u;
                } else if (op == 0x57u) {
                    // CP_INDIRECT_BUFFER_CHAIN -> fail-closed
                    ctx->hit = true;
                    ctx->failClosed = true;
                    ctx->fcDetail = 0x5700u;
                    return true;
                } else {
                    ctx->pktKind = 0u;
                }
            } else {
                // Unknown PM4 packet type -> fail-closed
                ctx->hit = true;
                ctx->failClosed = true;
                ctx->fcDetail = static_cast<uint16_t>(0xF000u | (ptype & 0xFu));
                return true;
            }
        } else {
            ctx->pktRemaining -= 1u;
            if (ctx->pktKind == 1u) {
                ctx->ibTmp[ctx->ibWordIdx++] = w;
                if (ctx->ibWordIdx == 3u) {
                    const uint64_t childIova =
                        static_cast<uint64_t>(ctx->ibTmp[0]) | (static_cast<uint64_t>(ctx->ibTmp[1]) << 32);
                    const uint32_t childDwords = ctx->ibTmp[2] & 0xFFFFFu;
                    if (childDwords > 0u) {
                        bool dup = false;
                        for (uint32_t c = 0u; c < ctx->childCount; ++c) {
                            if (ctx->childIbs[c].iova == childIova &&
                                ctx->childIbs[c].dwords == childDwords) {
                                dup = true;
                                break;
                            }
                        }
                        if (!dup) {
                            if (ctx->childCount >= kA825Pm4ScanMaxChildIbs) {
                                ctx->hit = true;
                                ctx->failClosed = true;
                                ctx->fcDetail = 0xC000u;
                                return true;
                            }
                            ctx->childIbs[ctx->childCount].iova = childIova;
                            ctx->childIbs[ctx->childCount].dwords = childDwords;
                            ctx->childIbs[ctx->childCount].pad = 0u;
                            ctx->childCount += 1u;
                        }
                    }
                    ctx->pktKind = 0u;
                }
            } else {
                if (ctx->hasPrevWord && tb376fcA825Pm4ScanMatchAddr(ctx, ctx->prevWord, w)) {
                    ctx->hit = true;
                    return true;
                }
                ctx->prevWord = w;
                ctx->hasPrevWord = true;
            }
        }
    }
    return ctx->hit;
}

static inline bool tb376fcA825Pm4ScanFinishStream(Tb376fcA825Pm4ScanCtx *ctx) {
    if (!ctx) return true;
    if (ctx->hit) return true;
    if (ctx->pktRemaining != 0u) {
        // Truncated packet at end of IB -> fail-closed
        ctx->hit = true;
        ctx->failClosed = true;
        ctx->fcDetail = 0xE000u;
        return true;
    }
    return false;
}

#endif  // TB376FC_ADRENO825_IFPC_H
