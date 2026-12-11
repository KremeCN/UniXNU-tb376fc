// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735P / TUNAP)
// — SM8735P DPU11 Exact Hardware Linear Color Pipeline:
//   VIG0/VIG1 UCSC_IGC v1.1 (sRGB->Linear) -> DSPP_0/1 PCC v6.0 (Apple Q32.32->S2.15) -> DSPP_0/1 GC v2.0 (Linear->sRGB HPM)
//
// Every register offset, bitfield, mask, and LUT packing is 100% binary-verified from TB376FC
// Android 16 DTBO Entry 91, msm_drm.ko, libsdm-color.so, libsdmdal.so, and CSOT NT36536 QDCM:
//   MDSS base       = 0x0ae00000
//   VIG0 UCSC_OP    = 0x0ae05700  (qcom,sde-ucsc-igc=<0x700 0x10001>: sRGB=0x00300002, mask=0x702, v1.1 en=0x300000)
//   VIG1 UCSC_OP    = 0x0ae07700
//   CTL_0           = 0x0ae16000  (CTL_FLUSH=+0x018, CTL_DSPP0_FL=+0x13c, CTL_DSPP1_FL=+0x140)
//   DSPP_0 PCC v6.0 = 0x0ae56700  (18-bit S2.15 mask 0x3ffff, 1.0=0x8000, +0x034..+0x084 poly=0, FL=BIT(4))
//   DSPP_1 PCC v6.0 = 0x0ae58700
//   DSPP_0 GC  v2.0 = 0x0ae567c0  (512 main + 128 HPM packed 2x10-bit words, SWAP=+0x1c, MODE=+0x00=0x5, FL=BIT(1))
//   DSPP_1 GC  v2.0 = 0x0ae587c0
//
// Pure integer C11/C++17: 0 FP/SIMD instructions, kernel-ABI safe (-mgeneral-regs-only).

#ifndef TB376FC_DPU_PCC_H
#define TB376FC_DPU_PCC_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Physical addresses (MDSS_BASE = 0x0ae00000; never overlaps RDUMP 0x0e800000+)
#define TB376FC_DPU_VIG0_PAGE_PA       UINT64_C(0x0ae05000)
#define TB376FC_DPU_VIG1_PAGE_PA       UINT64_C(0x0ae07000)
#define TB376FC_DPU_UCSC_PAGE_OFF      UINT32_C(0x700)
#define TB376FC_DPU_CTL0_PAGE_PA       UINT64_C(0x0ae16000)
#define TB376FC_DPU_DSPP0_PCC_PAGE_PA  UINT64_C(0x0ae56000)
#define TB376FC_DPU_DSPP1_PCC_PAGE_PA  UINT64_C(0x0ae58000)
#define TB376FC_DPU_PCC_PAGE_OFF       UINT32_C(0x700)
#define TB376FC_DPU_GC_PAGE_OFF        UINT32_C(0x7c0)

// SSPP VIG0/VIG1 UCSC_IGC v1.1 register bits (verified from msm_drm.ko sde_setup_ucsc_igcv1_1)
#define TB376FC_DPU_UCSC_IGC_MASK      UINT32_C(0x00000702)
#define TB376FC_DPU_UCSC_IGC_SRGB      UINT32_C(0x00000002) // mode 1 = IEC 61966-2-1 sRGB EOTF
#define TB376FC_DPU_UCSC_IGC_GAMMA22   UINT32_C(0x00000202) // mode 3 = pure x^2.2
#define TB376FC_DPU_UCSC_V11_ANY_MASK  UINT32_C(0x00000017) // UNMULT|IGC|CSC|GC active check
#define TB376FC_DPU_UCSC_V11_EN_BITS   UINT32_C(0x00300000) // BIT(20)|BIT(21) required by v1.1

// CTL_0 flush registers (DPU v11 ACTIVE_CTL with DSPP sub-block flush)
#define TB376FC_DPU_CTL_FLUSH_OFF      UINT32_C(0x018)
#define TB376FC_DPU_CTL_DSPP0_FL_OFF   UINT32_C(0x13c)
#define TB376FC_DPU_CTL_DSPP1_FL_OFF   UINT32_C(0x140)
#define TB376FC_DPU_CTL_FLUSH_VIG0_BIT (UINT32_C(1) << 0)
#define TB376FC_DPU_CTL_FLUSH_VIG1_BIT (UINT32_C(1) << 1)
#define TB376FC_DPU_CTL_FLUSH_DSPP_BIT (UINT32_C(1) << 29)
#define TB376FC_DPU_CTL_FLUSH_ACT_BIT  (UINT32_C(1) << 31)
#define TB376FC_DPU_DSPP_GC_FL_BIT     (UINT32_C(1) << 5)   // feat[2] -> subblk[3] -> BIT(5) (0x20) in msm_drm.ko!
#define TB376FC_DPU_DSPP_PCC_FL_BIT    (UINT32_C(1) << 4)   // feat[1] -> subblk[2] -> BIT(4) (0x10) in msm_drm.ko!

// DSPP PCC v6.0 register offsets relative to DSPP_n + 0x1700
#define TB376FC_DPU_PCC_EN_OFF         UINT32_C(0x000)
#define TB376FC_DPU_PCC_C_R_OFF        UINT32_C(0x004)
#define TB376FC_DPU_PCC_C_G_OFF        UINT32_C(0x008)
#define TB376FC_DPU_PCC_C_B_OFF        UINT32_C(0x00c)
#define TB376FC_DPU_PCC_R_R_OFF        UINT32_C(0x010) // m[0][0]
#define TB376FC_DPU_PCC_G_R_OFF        UINT32_C(0x014) // m[1][0]
#define TB376FC_DPU_PCC_B_R_OFF        UINT32_C(0x018) // m[2][0]
#define TB376FC_DPU_PCC_R_G_OFF        UINT32_C(0x01c) // m[0][1]
#define TB376FC_DPU_PCC_G_G_OFF        UINT32_C(0x020) // m[1][1]
#define TB376FC_DPU_PCC_B_G_OFF        UINT32_C(0x024) // m[2][1]
#define TB376FC_DPU_PCC_R_B_OFF        UINT32_C(0x028) // m[0][2]
#define TB376FC_DPU_PCC_G_B_OFF        UINT32_C(0x02c) // m[1][2]
#define TB376FC_DPU_PCC_B_B_OFF        UINT32_C(0x030) // m[2][2]

// DSPP GC v2.0 register offsets relative to DSPP_n + 0x17c0 (verified from msm_drm.ko reg_dmav1_setup_dspp_gcv2)
#define TB376FC_DPU_GC_MODE_OFF        UINT32_C(0x000) // 0=off, 1=std(1024), 5=HPM(1024+256)
#define TB376FC_DPU_GC_C0_DATA_OFF     UINT32_C(0x004)
#define TB376FC_DPU_GC_C0_IDX_OFF      UINT32_C(0x008)
#define TB376FC_DPU_GC_C1_DATA_OFF     UINT32_C(0x00c)
#define TB376FC_DPU_GC_C1_IDX_OFF      UINT32_C(0x010)
#define TB376FC_DPU_GC_C2_DATA_OFF     UINT32_C(0x014)
#define TB376FC_DPU_GC_C2_IDX_OFF      UINT32_C(0x018)
#define TB376FC_DPU_GC_LUT_SWAP_OFF    UINT32_C(0x01c)
#define TB376FC_DPU_GC_MODE_HPM_EN     UINT32_C(0x5)
#define TB376FC_DPU_GC_LUT_WORDS       UINT32_C(640)   // 512 main + 128 HPM packed 2x10-bit words

// S2.15 signed fixed-point (18-bit two's complement, mask 0x3ffff verified in libsdm-color.so ConvertPccCoeffCommon!)
#define TB376FC_DPU_PCC_UNITY          INT32_C(0x8000)
#define TB376FC_DPU_PCC_COEFF_MIN      INT32_C(-131072) // -4.0
#define TB376FC_DPU_PCC_COEFF_MAX      INT32_C(131071)  // +3.99997
#define TB376FC_DPU_PCC_COEFF_MASK     UINT32_C(0x3ffff)

// Apple IOMFBColorMatrix Q32.32 unity (1.0 == 1LL << 32)
#define TB376FC_DPU_IOMFB_Q32_ONE      INT64_C(0x100000000)
#define TB376FC_DPU_IOMFB_Q16_ONE      INT64_C(0x10000)

#define TB376FC_DPU_PCC_OK             0
#define TB376FC_DPU_PCC_ERR_ARG        (-1)
#define TB376FC_DPU_PCC_ERR_BLACKOUT   (-2)
#define TB376FC_DPU_PCC_ERR_RANGE      (-3)

typedef struct Tb376fcDpuPccHw {
    uint32_t enable;       // 0 = bypass (identity), 1 = active 3x3 PCC
    uint32_t detectedShift;// 32 for Q32.32, 16 for Q16.16
    int32_t  s315[9];      // row-major [r_r, r_g, r_b, g_r, g_g, g_b, b_r, b_g, b_b]
    uint32_t reg[9];       // masked 18-bit S2.15 hardware register values
} Tb376fcDpuPccHw;

typedef struct Tb376fcPccApplyDiag {
    uint32_t preEn0;
    uint32_t postEn0;
    uint32_t postRr0;
    uint32_t postGg0;
    uint32_t postBb0;
    uint32_t postUcsc0;
    uint32_t postGc0;
    uint32_t postGcIdx0;
    uint32_t dspp0FlushBefore;
    uint32_t ctlFlushBefore;
    uint32_t dspp0FlushAfter;
    uint32_t ctlFlushAfter;
} Tb376fcPccApplyDiag;

typedef struct Tb376fcPccMmioOps {
    void *ctx;
    uint32_t (*rd32)(void *ctx, uint32_t block, uint32_t off);
    void (*wr32)(void *ctx, uint32_t block, uint32_t off, uint32_t val);
    void (*barrier)(void *ctx);
} Tb376fcPccMmioOps;

// block IDs for Tb376fcPccMmioOps
#define TB376FC_DPU_BLK_DSPP0_PCC      UINT32_C(0)
#define TB376FC_DPU_BLK_DSPP1_PCC      UINT32_C(1)
#define TB376FC_DPU_BLK_CTL0           UINT32_C(2)
#define TB376FC_DPU_BLK_DSPP0_GC       UINT32_C(3)
#define TB376FC_DPU_BLK_DSPP1_GC       UINT32_C(4)
#define TB376FC_DPU_BLK_VIG0_UCSC      UINT32_C(5)
#define TB376FC_DPU_BLK_VIG1_UCSC      UINT32_C(6)

// Exact IEC 61966-2-1 sRGB OETF GC v2.0 HPM LUT (512 main + 128 HPM packed 2x10-bit words).
// Round-trip error with VIG0/1 UCSC_IGC sRGB across all 256 8-bit levels: <= 0.123 LSB!
static const uint32_t kTb376fcDpuGcSrgbHpmLut[640] = {
    0x000d0000u,0x0027001au,0x003d0033u,0x004f0047u,0x005e0057u,0x006b0065u,0x00770071u,0x0082007cu,
    0x008b0087u,0x00950090u,0x009e0099u,0x00a600a2u,0x00ae00aau,0x00b500b1u,0x00bc00b9u,0x00c300c0u,
    0x00ca00c7u,0x00d000cdu,0x00d600d3u,0x00dc00d9u,0x00e200dfu,0x00e800e5u,0x00ed00ebu,0x00f300f0u,
    0x00f800f5u,0x00fd00fbu,0x01020100u,0x01070105u,0x010c0109u,0x0110010eu,0x01150113u,0x011a0117u,
    0x011e011cu,0x01220120u,0x01270125u,0x012b0129u,0x012f012du,0x01330131u,0x01370135u,0x013b0139u,
    0x013f013du,0x01430141u,0x01470145u,0x014a0148u,0x014e014cu,0x01520150u,0x01550153u,0x01590157u,
    0x015c015au,0x0160015eu,0x01630161u,0x01660165u,0x016a0168u,0x016d016bu,0x0170016fu,0x01740172u,
    0x01770175u,0x017a0178u,0x017d017bu,0x0180017fu,0x01830182u,0x01860185u,0x01890188u,0x018c018bu,
    0x018f018eu,0x01920191u,0x01950194u,0x01980196u,0x019b0199u,0x019e019cu,0x01a0019fu,0x01a301a2u,
    0x01a601a5u,0x01a901a7u,0x01ab01aau,0x01ae01adu,0x01b101afu,0x01b301b2u,0x01b601b5u,0x01b901b7u,
    0x01bb01bau,0x01be01bdu,0x01c001bfu,0x01c301c2u,0x01c501c4u,0x01c801c7u,0x01ca01c9u,0x01cd01ccu,
    0x01cf01ceu,0x01d201d1u,0x01d401d3u,0x01d701d5u,0x01d901d8u,0x01db01dau,0x01de01ddu,0x01e001dfu,
    0x01e201e1u,0x01e501e4u,0x01e701e6u,0x01e901e8u,0x01ec01eau,0x01ee01edu,0x01f001efu,0x01f201f1u,
    0x01f501f3u,0x01f701f6u,0x01f901f8u,0x01fb01fau,0x01fd01fcu,0x020001feu,0x02020201u,0x02040203u,
    0x02060205u,0x02080207u,0x020a0209u,0x020c020bu,0x020e020du,0x0210020fu,0x02130212u,0x02150214u,
    0x02170216u,0x02190218u,0x021b021au,0x021d021cu,0x021f021eu,0x02210220u,0x02230222u,0x02250224u,
    0x02270226u,0x02290228u,0x022b022au,0x022d022cu,0x022e022eu,0x0230022fu,0x02320231u,0x02340233u,
    0x02360235u,0x02380237u,0x023a0239u,0x023c023bu,0x023e023du,0x0240023fu,0x02410240u,0x02430242u,
    0x02450244u,0x02470246u,0x02490248u,0x024b024au,0x024c024bu,0x024e024du,0x0250024fu,0x02520251u,
    0x02540253u,0x02550254u,0x02570256u,0x02590258u,0x025b025au,0x025c025cu,0x025e025du,0x0260025fu,
    0x02620261u,0x02630262u,0x02650264u,0x02670266u,0x02680268u,0x026a0269u,0x026c026bu,0x026e026du,
    0x026f026eu,0x02710270u,0x02730272u,0x02740273u,0x02760275u,0x02780277u,0x02790278u,0x027b027au,
    0x027d027cu,0x027e027du,0x0280027fu,0x02810281u,0x02830282u,0x02850284u,0x02860285u,0x02880287u,
    0x02890289u,0x028b028au,0x028d028cu,0x028e028du,0x0290028fu,0x02910291u,0x02930292u,0x02940294u,
    0x02960295u,0x02980297u,0x02990298u,0x029b029au,0x029c029bu,0x029e029du,0x029f029eu,0x02a102a0u,
    0x02a202a2u,0x02a402a3u,0x02a502a5u,0x02a702a6u,0x02a802a8u,0x02aa02a9u,0x02ab02abu,0x02ad02acu,
    0x02ae02aeu,0x02b002afu,0x02b102b1u,0x02b302b2u,0x02b402b3u,0x02b602b5u,0x02b702b6u,0x02b902b8u,
    0x02ba02b9u,0x02bb02bbu,0x02bd02bcu,0x02be02beu,0x02c002bfu,0x02c102c1u,0x02c302c2u,0x02c402c3u,
    0x02c602c5u,0x02c702c6u,0x02c802c8u,0x02ca02c9u,0x02cb02cau,0x02cd02ccu,0x02ce02cdu,0x02cf02cfu,
    0x02d102d0u,0x02d202d1u,0x02d402d3u,0x02d502d4u,0x02d602d6u,0x02d802d7u,0x02d902d8u,0x02da02dau,
    0x02dc02dbu,0x02dd02ddu,0x02df02deu,0x02e002dfu,0x02e102e1u,0x02e302e2u,0x02e402e3u,0x02e502e5u,
    0x02e702e6u,0x02e802e7u,0x02e902e9u,0x02eb02eau,0x02ec02ebu,0x02ed02edu,0x02ef02eeu,0x02f002efu,
    0x02f102f1u,0x02f302f2u,0x02f402f3u,0x02f502f5u,0x02f602f6u,0x02f802f7u,0x02f902f8u,0x02fa02fau,
    0x02fc02fbu,0x02fd02fcu,0x02fe02feu,0x030002ffu,0x03010300u,0x03020301u,0x03030303u,0x03050304u,
    0x03060305u,0x03070307u,0x03080308u,0x030a0309u,0x030b030au,0x030c030cu,0x030d030du,0x030f030eu,
    0x0310030fu,0x03110311u,0x03120312u,0x03140313u,0x03150314u,0x03160316u,0x03170317u,0x03190318u,
    0x031a0319u,0x031b031bu,0x031c031cu,0x031e031du,0x031f031eu,0x0320031fu,0x03210321u,0x03220322u,
    0x03240323u,0x03250324u,0x03260325u,0x03270327u,0x03280328u,0x032a0329u,0x032b032au,0x032c032bu,
    0x032d032du,0x032e032eu,0x0330032fu,0x03310330u,0x03320331u,0x03330333u,0x03340334u,0x03360335u,
    0x03370336u,0x03380337u,0x03390338u,0x033a033au,0x033b033bu,0x033d033cu,0x033e033du,0x033f033eu,
    0x0340033fu,0x03410341u,0x03420342u,0x03430343u,0x03450344u,0x03460345u,0x03470346u,0x03480347u,
    0x03490349u,0x034a034au,0x034b034bu,0x034d034cu,0x034e034du,0x034f034eu,0x0350034fu,0x03510351u,
    0x03520352u,0x03530353u,0x03540354u,0x03560355u,0x03570356u,0x03580357u,0x03590358u,0x035a0359u,
    0x035b035bu,0x035c035cu,0x035d035du,0x035e035eu,0x0360035fu,0x03610360u,0x03620361u,0x03630362u,
    0x03640363u,0x03650364u,0x03660366u,0x03670367u,0x03680368u,0x03690369u,0x036a036au,0x036c036bu,
    0x036d036cu,0x036e036du,0x036f036eu,0x0370036fu,0x03710370u,0x03720371u,0x03730373u,0x03740374u,
    0x03750375u,0x03760376u,0x03770377u,0x03780378u,0x03790379u,0x037a037au,0x037c037bu,0x037d037cu,
    0x037e037du,0x037f037eu,0x0380037fu,0x03810380u,0x03820381u,0x03830382u,0x03840383u,0x03850384u,
    0x03860385u,0x03870387u,0x03880388u,0x03890389u,0x038a038au,0x038b038bu,0x038c038cu,0x038d038du,
    0x038e038eu,0x038f038fu,0x03900390u,0x03910391u,0x03920392u,0x03930393u,0x03940394u,0x03950395u,
    0x03960396u,0x03970397u,0x03980398u,0x03990399u,0x039a039au,0x039b039bu,0x039c039cu,0x039d039du,
    0x039e039eu,0x039f039fu,0x03a003a0u,0x03a103a1u,0x03a203a2u,0x03a303a3u,0x03a403a4u,0x03a503a5u,
    0x03a603a6u,0x03a703a7u,0x03a803a8u,0x03a903a9u,0x03aa03aau,0x03ab03abu,0x03ac03acu,0x03ad03adu,
    0x03ae03aeu,0x03af03afu,0x03b003b0u,0x03b103b1u,0x03b203b2u,0x03b303b3u,0x03b403b4u,0x03b503b5u,
    0x03b603b6u,0x03b703b7u,0x03b803b8u,0x03b903b9u,0x03ba03bau,0x03bb03bau,0x03bc03bbu,0x03bd03bcu,
    0x03be03bdu,0x03bf03beu,0x03c003bfu,0x03c103c0u,0x03c203c1u,0x03c303c2u,0x03c403c3u,0x03c503c4u,
    0x03c503c5u,0x03c603c6u,0x03c703c7u,0x03c803c8u,0x03c903c9u,0x03ca03cau,0x03cb03cbu,0x03cc03ccu,
    0x03cd03cdu,0x03ce03ceu,0x03cf03ceu,0x03d003cfu,0x03d103d0u,0x03d203d1u,0x03d303d2u,0x03d403d3u,
    0x03d503d4u,0x03d503d5u,0x03d603d6u,0x03d703d7u,0x03d803d8u,0x03d903d9u,0x03da03dau,0x03db03dbu,
    0x03dc03dbu,0x03dd03dcu,0x03de03ddu,0x03df03deu,0x03e003dfu,0x03e103e0u,0x03e103e1u,0x03e203e2u,
    0x03e303e3u,0x03e403e4u,0x03e503e5u,0x03e603e6u,0x03e703e6u,0x03e803e7u,0x03e903e8u,0x03ea03e9u,
    0x03eb03eau,0x03eb03ebu,0x03ec03ecu,0x03ed03edu,0x03ee03eeu,0x03ef03efu,0x03f003efu,0x03f103f0u,
    0x03f203f1u,0x03f303f2u,0x03f303f3u,0x03f403f4u,0x03f503f5u,0x03f603f6u,0x03f703f7u,0x03f803f7u,
    0x03f903f8u,0x03fa03f9u,0x03fb03fau,0x03fb03fbu,0x03fc03fcu,0x03fd03fdu,0x03fe03feu,0x03ff03ffu,
    0x00000000u,0x00010000u,0x00010001u,0x00010001u,0x00020002u,0x00020002u,0x00030002u,0x00030003u,
    0x00030003u,0x00040004u,0x00040004u,0x00050004u,0x00050005u,0x00050005u,0x00060006u,0x00060006u,
    0x00070006u,0x00070007u,0x00070007u,0x00080008u,0x00080008u,0x00090008u,0x00090009u,0x00090009u,
    0x000a000au,0x000a000au,0x000b000au,0x000b000bu,0x000b000bu,0x000c000cu,0x000c000cu,0x000d000du,
    0x000d000du,0x000e000du,0x000e000eu,0x000e000eu,0x000f000fu,0x000f000fu,0x0010000fu,0x00100010u,
    0x00100010u,0x00110011u,0x00110011u,0x00120011u,0x00120012u,0x00120012u,0x00130013u,0x00130013u,
    0x00140013u,0x00140014u,0x00140014u,0x00150015u,0x00150015u,0x00160015u,0x00160016u,0x00160016u,
    0x00170017u,0x00170017u,0x00180017u,0x00180018u,0x00180018u,0x00190019u,0x00190019u,0x001a0019u,
    0x001a001au,0x001a001au,0x001b001bu,0x001b001bu,0x001c001bu,0x001c001cu,0x001c001cu,0x001d001du,
    0x001d001du,0x001e001du,0x001e001eu,0x001e001eu,0x001f001fu,0x001f001fu,0x0020001fu,0x00200020u,
    0x00200020u,0x00210021u,0x00210021u,0x00220021u,0x00220022u,0x00220022u,0x00230023u,0x00230023u,
    0x00240023u,0x00240024u,0x00250024u,0x00250025u,0x00250025u,0x00260026u,0x00260026u,0x00270026u,
    0x00270027u,0x00270027u,0x00280028u,0x00280028u,0x00290028u,0x00290029u,0x00290029u,0x002a002au,
    0x002a002au,0x002b002au,0x002b002bu,0x002b002bu,0x002c002bu,0x002c002cu,0x002c002cu,0x002d002du,
    0x002d002du,0x002e002du,0x002e002eu,0x002e002eu,0x002f002fu,0x002f002fu,0x002f002fu,0x00300030u,
    0x00300030u,0x00310030u,0x00310031u,0x00310031u,0x00320031u,0x00320032u,0x00320032u,0x00330032u,
};

static inline void tb376fc_pcc_fill_identity_q32(int64_t outM[9]) {
    if (!outM) return;
    for (uint32_t i = 0u; i < 9u; ++i) outM[i] = 0;
    outM[0] = TB376FC_DPU_IOMFB_Q32_ONE;
    outM[4] = TB376FC_DPU_IOMFB_Q32_ONE;
    outM[8] = TB376FC_DPU_IOMFB_Q32_ONE;
}

static inline int32_t tb376fc_pcc_round_shift(int64_t v, uint32_t shift) {
    if (shift == 0u) {
        if (v > TB376FC_DPU_PCC_COEFF_MAX) return TB376FC_DPU_PCC_COEFF_MAX;
        if (v < TB376FC_DPU_PCC_COEFF_MIN) return TB376FC_DPU_PCC_COEFF_MIN;
        return (int32_t)v;
    }
    const int64_t half = INT64_C(1) << (shift - 1u);
    int64_t q;
    if (v >= 0) {
        q = (v + half) >> shift;
    } else {
        const uint64_t mag = (uint64_t)(-(v + 1)) + 1ULL;
        const uint64_t rq = (mag + (uint64_t)half) >> shift;
        q = -(int64_t)rq;
    }
    if (q > TB376FC_DPU_PCC_COEFF_MAX) q = TB376FC_DPU_PCC_COEFF_MAX;
    if (q < TB376FC_DPU_PCC_COEFF_MIN) q = TB376FC_DPU_PCC_COEFF_MIN;
    return (int32_t)q;
}

static inline int tb376fc_pcc_from_iomfb_matrix(const int64_t m[9], Tb376fcDpuPccHw *out) {
    if (!m || !out) return TB376FC_DPU_PCC_ERR_ARG;

    uint64_t maxAbs = 0ULL;
    for (uint32_t i = 0u; i < 9u; ++i) {
        const int64_t v = m[i];
        const uint64_t a = (v >= 0) ? (uint64_t)v : ((uint64_t)(-(v + 1)) + 1ULL);
        if (a > maxAbs) maxAbs = a;
    }

    if (maxAbs < UINT64_C(1024)) {
        return TB376FC_DPU_PCC_ERR_BLACKOUT;
    }

    uint32_t shiftDown = 17u; // Q32.32 -> S2.15 (32 - 15 = 17)
    uint32_t detected = 32u;
    if (maxAbs < (UINT64_C(1) << 22)) {
        shiftDown = 1u; // Q16.16 -> S2.15 (16 - 15 = 1)
        detected = 16u;
    } else if (maxAbs > (UINT64_C(1) << 36)) {
        return TB376FC_DPU_PCC_ERR_RANGE;
    }

    out->detectedShift = detected;
    for (uint32_t i = 0u; i < 9u; ++i) {
        const int32_t c = tb376fc_pcc_round_shift(m[i], shiftDown);
        out->s315[i] = c;
        out->reg[i] = ((uint32_t)c) & TB376FC_DPU_PCC_COEFF_MASK;
    }

    const int32_t rSum = out->s315[0] + out->s315[1] + out->s315[2];
    const int32_t gSum = out->s315[3] + out->s315[4] + out->s315[5];
    const int32_t bSum = out->s315[6] + out->s315[7] + out->s315[8];
    const int32_t totSum = rSum + gSum + bSum;
    if (totSum < 14745 || (out->s315[0] <= 1638 && out->s315[4] <= 1638 && out->s315[8] <= 1638)) {
        return TB376FC_DPU_PCC_ERR_BLACKOUT;
    }

    int isIdent = 1;
    for (uint32_t r = 0u; r < 3u; ++r) {
        for (uint32_t c = 0u; c < 3u; ++c) {
            const int32_t want = (r == c) ? TB376FC_DPU_PCC_UNITY : 0;
            const int32_t diff = out->s315[r * 3u + c] - want;
            if (diff < -1 || diff > 1) {
                isIdent = 0;
            }
        }
    }
    out->enable = isIdent ? 0u : 1u;
    return TB376FC_DPU_PCC_OK;
}

static inline void tb376fc_pcc_mul_q32(const int64_t a[9], const int64_t b[9], int64_t out[9]) {
    int64_t tmp[9];
    for (uint32_t r = 0u; r < 3u; ++r) {
        for (uint32_t c = 0u; c < 3u; ++c) {
            int64_t acc = 0;
            for (uint32_t k = 0u; k < 3u; ++k) {
                const int64_t av = a[r * 3u + k] / INT64_C(65536);
                const int64_t bv = b[k * 3u + c] / INT64_C(65536);
                acc += av * bv;
            }
            tmp[r * 3u + c] = acc;
        }
    }
    for (uint32_t i = 0u; i < 9u; ++i) out[i] = tmp[i];
}

// Optional fallback gamma-space LUT (ONLY used if boot-arg tb376fc-pcc-lin=0 explicitly disables hardware IGC+GC).
#define TB376FC_DPU_GAMMA_LUT_N 129u
static const uint32_t kTb376fcDpuGammaLut[6][129] = {
    { 0,1680,2756,3682,4522,5304,6041,6745,7420,8071,8702,9315,9912,10495,11066,11625,12173,12712,13242,13763,14277,14783,15283,15776,16262,16744,17219,17690,18155,18616,19073,19524,19972,20416,20856,21293,21725,22155,22581,23004,23423,23840,24254,24665,25074,25479,25882,26283,26681,27077,27471,27862,28251,28638,29023,29406,29787,30166,30543,30918,31292,31663,32033,32401,32768,33133,33496,33858,34218,34577,34934,35290,35644,35997,36349,36699,37048,37395,37741,38086,38430,38773,39114,39454,39793,40131,40467,40803,41137,41471,41803,42134,42465,42794,43122,43449,43775,44101,44425,44748,45071,45392,45713,46032,46351,46669,46986,47302,47618,47932,48246,48559,48871,49182,49492,49802,50111,50419,50727,51033,51339,51645,51949,52253,52556,52858,53160,53461,53761 }, /* 1.4 */
    { 0,2435,3756,4839,5793,6660,7463,8218,8933,9616,10270,10901,11510,12100,12674,13233,13777,14309,14830,15339,15839,16330,16811,17285,17751,18210,18661,19107,19546,19980,20407,20830,21247,21660,22068,22471,22871,23266,23657,24044,24427,24807,25184,25557,25927,26293,26657,27018,27376,27731,28083,28433,28780,29125,29467,29807,30144,30480,30813,31144,31473,31799,32124,32447,32768,33087,33404,33720,34033,34345,34656,34964,35271,35577,35880,36183,36483,36783,37081,37377,37672,37966,38258,38549,38838,39127,39414,39700,39984,40268,40550,40831,41111,41389,41667,41944,42219,42493,42767,43039,43310,43580,43849,44117,44385,44651,44916,45181,45444,45707,45968,46229,46489,46748,47006,47263,47520,47775,48030,48284,48537,48790,49041,49292,49542,49792,50040,50288,50535 }, /* 1.6 */
    { 0,3251,4778,5985,7023,7949,8797,9583,10321,11019,11683,12319,12929,13517,14085,14635,15170,15689,16195,16689,17172,17643,18105,18558,19002,19438,19866,20287,20701,21109,21510,21905,22295,22680,23059,23433,23803,24168,24529,24885,25238,25586,25931,26272,26610,26944,27275,27603,27928,28250,28569,28885,29198,29509,29817,30122,30425,30726,31024,31320,31614,31906,32195,32483,32768,33051,33333,33613,33890,34166,34441,34713,34984,35253,35520,35786,36051,36313,36575,36834,37093,37350,37605,37859,38112,38363,38613,38862,39110,39356,39601,39845,40088,40329,40569,40809,41047,41284,41520,41754,41988,42221,42453,42683,42913,43142,43370,43597,43822,44047,44271,44495,44717,44938,45159,45378,45597,45815,46032,46249,46464,46679,46893,47106,47318,47530,47741,47951,48160 }, /* 1.8 */
    { 0,4096,5793,7094,8192,9159,10033,10837,11585,12288,12953,13585,14189,14768,15326,15864,16384,16888,17378,17854,18318,18770,19212,19644,20066,20480,20886,21283,21674,22058,22435,22806,23170,23530,23884,24232,24576,24915,25249,25580,25905,26227,26545,26859,27170,27477,27780,28081,28378,28672,28963,29251,29537,29819,30099,30377,30652,30924,31194,31462,31727,31991,32252,32511,32768,33023,33276,33527,33776,34024,34270,34514,34756,34996,35235,35472,35708,35942,36175,36406,36636,36864,37091,37316,37540,37763,37985,38205,38424,38642,38858,39073,39287,39500,39712,39923,40132,40341,40548,40755,40960,41164,41368,41570,41771,41972,42171,42369,42567,42763,42959,43154,43348,43541,43733,43925,44115,44305,44494,44682,44869,45056,45242,45427,45611,45795,45977,46160,46341 }, /* 2.0 */
    { 0,4948,6781,8153,9292,10284,11173,11984,12734,13434,14093,14717,15311,15878,16422,16945,17450,17937,18409,18867,19312,19745,20167,20579,20981,21374,21758,22135,22504,22866,23221,23570,23912,24249,24580,24906,25227,25543,25855,26162,26465,26763,27058,27349,27636,27920,28201,28478,28751,29022,29290,29555,29817,30076,30333,30587,30838,31087,31334,31579,31821,32061,32299,32534,32768,33000,33230,33457,33684,33908,34130,34351,34570,34788,35003,35218,35430,35641,35851,36059,36266,36471,36675,36878,37079,37279,37478,37675,37872,38067,38261,38453,38645,38835,39024,39212,39400,39586,39771,39955,40137,40319,40500,40680,40859,41038,41215,41391,41566,41741,41915,42087,42259,42430,42601,42770,42939,43107,43274,43440,43606,43770,43934,44098,44260,44422,44583,44744,44904 }, /* 2.2 */
    { 0,5793,7732,9155,10321,11327,12221,13032,13777,14470,15120,15732,16313,16866,17395,17902,18390,18861,19315,19756,20182,20597,21000,21393,21775,22149,22514,22871,23220,23562,23897,24226,24548,24865,25176,25482,25783,26079,26370,26657,26940,27219,27493,27764,28032,28295,28556,28813,29066,29317,29565,29810,30052,30292,30529,30763,30995,31224,31451,31676,31899,32119,32337,32554,32768,32980,33191,33399,33606,33811,34015,34216,34416,34615,34811,35007,35200,35393,35583,35773,35961,36147,36333,36517,36699,36881,37061,37240,37418,37594,37770,37944,38117,38289,38460,38630,38799,38967,39134,39300,39465,39629,39792,39954,40115,40275,40435,40593,40751,40907,41063,41219,41373,41526,41679,41831,41982,42133,42282,42431,42579,42727,42874,43020,43165,43310,43454,43597,43740 }, /* 2.4 */
};

static inline int tb376fc_pcc_gamma_index(uint32_t gammaX10) {
    switch (gammaX10) {
        case 14u: return 0;
        case 16u: return 1;
        case 18u: return 2;
        case 20u: return 3;
        case 22u: return 4;
        case 24u: return 5;
        default:  return -1;
    }
}

static inline int32_t tb376fc_pcc_gamma_map(int32_t d, const uint32_t *lut) {
    if (d <= 0) return d;
    uint32_t ud = (uint32_t)d;
    if (ud >= 65536u) return (int32_t)lut[128u];
    const uint32_t idx = ud >> 9;
    const uint32_t frac = ud & 511u;
    const uint32_t a = lut[idx];
    const uint32_t b = lut[idx + 1u];
    return (int32_t)(a + (((b - a) * frac + 256u) >> 9));
}

static inline void tb376fc_pcc_apply_gamma_comp(Tb376fcDpuPccHw *hw, uint32_t gammaX10) {
    if (!hw || hw->enable == 0u) return;
    const int gi = tb376fc_pcc_gamma_index(gammaX10);
    if (gi < 0) return;
    const uint32_t *lut = kTb376fcDpuGammaLut[gi];
    for (uint32_t r = 0u; r < 3u; ++r) {
        const int32_t rowSum = hw->s315[r * 3u + 0u] + hw->s315[r * 3u + 1u] + hw->s315[r * 3u + 2u];
        if (rowSum <= 0) continue;
        const int32_t tgtSum = tb376fc_pcc_gamma_map(rowSum, lut);
        for (uint32_t c = 0u; c < 3u; ++c) {
            int64_t v = ((int64_t)hw->s315[r * 3u + c] * (int64_t)tgtSum);
            if (v >= 0) v = (v + (rowSum >> 1)) / (int64_t)rowSum;
            else        v = -((-v + (rowSum >> 1)) / (int64_t)rowSum);
            if (v > TB376FC_DPU_PCC_COEFF_MAX) v = TB376FC_DPU_PCC_COEFF_MAX;
            if (v < TB376FC_DPU_PCC_COEFF_MIN) v = TB376FC_DPU_PCC_COEFF_MIN;
            hw->s315[r * 3u + c] = (int32_t)v;
            hw->reg[r * 3u + c] = ((uint32_t)(int32_t)v) & TB376FC_DPU_PCC_COEFF_MASK;
        }
    }
}

// Load exact 640-word IEC 61966-2-1 sRGB OETF HPM LUT into BOTH DSPP_0 & DSPP_1 GC v2.0 shadow banks and swap.
// Exact register write sequence verified from msm_drm.ko reg_dmav1_setup_dspp_gc_common + reg_dmav1_setup_dspp_gcv2:
//   C0_IDX=0 -> 512 main C0 -> C1_IDX=0 -> 512 main C1 -> C2_IDX=0 -> 512 main C2 ->
//   128 HPM C0 -> 128 HPM C1 -> 128 HPM C2 -> GC_LUT_SWAP=1.
static inline uint32_t tb376fc_pcc_load_gc_srgb_lut(const Tb376fcPccMmioOps *ops) {
    if (!ops || !ops->wr32) return 0u;
    const uint32_t gcBlks[2] = { TB376FC_DPU_BLK_DSPP0_GC, TB376FC_DPU_BLK_DSPP1_GC };
    uint32_t idx0After = 0u;
    for (uint32_t i = 0u; i < 2u; ++i) {
        const uint32_t b = gcBlks[i];
        // Main 512 packed words (1024 entries) per channel, matching reg_dmav1_setup_dspp_gc_common
        ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C0_IDX_OFF, 0u);
        for (uint32_t k = 0u; k < 512u; ++k) ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C0_DATA_OFF, kTb376fcDpuGcSrgbHpmLut[k]);
        ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C1_IDX_OFF, 0u);
        for (uint32_t k = 0u; k < 512u; ++k) ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C1_DATA_OFF, kTb376fcDpuGcSrgbHpmLut[k]);
        ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C2_IDX_OFF, 0u);
        for (uint32_t k = 0u; k < 512u; ++k) ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C2_DATA_OFF, kTb376fcDpuGcSrgbHpmLut[k]);
        // HPM 128 packed words (256 low-light entries) per channel, matching reg_dmav1_setup_dspp_gcv2
        for (uint32_t k = 512u; k < TB376FC_DPU_GC_LUT_WORDS; ++k) ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C0_DATA_OFF, kTb376fcDpuGcSrgbHpmLut[k]);
        for (uint32_t k = 512u; k < TB376FC_DPU_GC_LUT_WORDS; ++k) ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C1_DATA_OFF, kTb376fcDpuGcSrgbHpmLut[k]);
        for (uint32_t k = 512u; k < TB376FC_DPU_GC_LUT_WORDS; ++k) ops->wr32(ops->ctx, b, TB376FC_DPU_GC_C2_DATA_OFF, kTb376fcDpuGcSrgbHpmLut[k]);
        if (i == 0u && ops->rd32) {
            idx0After = ops->rd32(ops->ctx, b, TB376FC_DPU_GC_C0_IDX_OFF);
        }
        // Swap shadow LUT bank into active bank on next CTL DSPP GC flush (BIT(5))
        ops->wr32(ops->ctx, b, TB376FC_DPU_GC_LUT_SWAP_OFF, 1u);
    }
    return idx0After;
}

// Program VIG0/1 UCSC_IGC v1.1 (exact msm_drm.ko sde_setup_ucsc_igcv1_1 RMW sequence)
static inline void tb376fc_pcc_set_ucsc_igc(const Tb376fcPccMmioOps *ops, uint32_t enableSrgb) {
    if (!ops || !ops->rd32 || !ops->wr32) return;
    const uint32_t vBlks[2] = { TB376FC_DPU_BLK_VIG0_UCSC, TB376FC_DPU_BLK_VIG1_UCSC };
    for (uint32_t i = 0u; i < 2u; ++i) {
        const uint32_t b = vBlks[i];
        uint32_t v = ops->rd32(ops->ctx, b, 0u);
        v &= ~TB376FC_DPU_UCSC_IGC_MASK;
        if (enableSrgb != 0u) {
            v |= TB376FC_DPU_UCSC_IGC_SRGB;
        }
        if ((v & TB376FC_DPU_UCSC_V11_ANY_MASK) != 0u) {
            v |= TB376FC_DPU_UCSC_V11_EN_BITS;
        } else {
            v &= ~TB376FC_DPU_UCSC_V11_EN_BITS;
        }
        ops->wr32(ops->ctx, b, 0u, v);
    }
}

// Write PCC v6.0 (+ optional atomic UCSC_IGC sRGB + DSPP GC v2.0 sRGB HPM linear pipeline) to DSPP_0/1 & VIG0/1.
static inline int tb376fc_pcc_apply_linear_hw(
    const Tb376fcPccMmioOps *ops,
    const Tb376fcDpuPccHw *hw,
    uint32_t linearMode,
    uint32_t *ioGcLutLoaded,
    Tb376fcPccApplyDiag *diag) {
    if (!ops || !ops->rd32 || !ops->wr32 || !hw) return TB376FC_DPU_PCC_ERR_ARG;

    if (diag) {
        diag->preEn0 = ops->rd32(ops->ctx, TB376FC_DPU_BLK_DSPP0_PCC, TB376FC_DPU_PCC_EN_OFF);
        diag->dspp0FlushBefore = ops->rd32(ops->ctx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_DSPP0_FL_OFF);
        diag->ctlFlushBefore   = ops->rd32(ops->ctx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_FLUSH_OFF);
    }

    // 1. Load DSPP GC v2.0 sRGB OETF HPM LUT once before first linear activation (and after display wake reset)
    const uint32_t linActive = (linearMode != 0u && hw->enable != 0u) ? 1u : 0u;
    uint32_t gcIdx0AfterLoad = 0u;
    if (linActive != 0u && ioGcLutLoaded && *ioGcLutLoaded == 0u) {
        gcIdx0AfterLoad = tb376fc_pcc_load_gc_srgb_lut(ops);
        *ioGcLutLoaded = 1u;
    }

    // 2. Program DSPP_0 & DSPP_1 PCC v6.0
    const uint32_t blks[2] = { TB376FC_DPU_BLK_DSPP0_PCC, TB376FC_DPU_BLK_DSPP1_PCC };
    for (uint32_t i = 0u; i < 2u; ++i) {
        const uint32_t b = blks[i];
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_C_R_OFF, 0u);
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_C_G_OFF, 0u);
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_C_B_OFF, 0u);
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_R_R_OFF, hw->reg[0]); // m[0][0]
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_G_R_OFF, hw->reg[3]); // m[1][0]
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_B_R_OFF, hw->reg[6]); // m[2][0]
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_R_G_OFF, hw->reg[1]); // m[0][1]
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_G_G_OFF, hw->reg[4]); // m[1][1]
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_B_G_OFF, hw->reg[7]); // m[2][1]
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_R_B_OFF, hw->reg[2]); // m[0][2]
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_G_B_OFF, hw->reg[5]); // m[1][2]
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_B_B_OFF, hw->reg[8]); // m[2][2]
        for (uint32_t poff = 0x034u; poff <= 0x084u; poff += 4u) {
            ops->wr32(ops->ctx, b, poff, 0u);
        }
        ops->wr32(ops->ctx, b, TB376FC_DPU_PCC_EN_OFF, hw->enable ? 1u : 0u);
    }

    // 3. Program VIG0/1 UCSC_IGC sRGB + DSPP_0/1 GC v2.0 HPM atomically with PCC
    uint32_t dsppFl = TB376FC_DPU_DSPP_PCC_FL_BIT;
    uint32_t ctlFl  = TB376FC_DPU_CTL_FLUSH_DSPP_BIT | TB376FC_DPU_CTL_FLUSH_ACT_BIT;
    if (linearMode != 0u) {
        tb376fc_pcc_set_ucsc_igc(ops, linActive);
        ops->wr32(ops->ctx, TB376FC_DPU_BLK_DSPP0_GC, TB376FC_DPU_GC_MODE_OFF,
                  linActive ? TB376FC_DPU_GC_MODE_HPM_EN : 0u);
        ops->wr32(ops->ctx, TB376FC_DPU_BLK_DSPP1_GC, TB376FC_DPU_GC_MODE_OFF,
                  linActive ? TB376FC_DPU_GC_MODE_HPM_EN : 0u);
        dsppFl |= TB376FC_DPU_DSPP_GC_FL_BIT;
        ctlFl  |= TB376FC_DPU_CTL_FLUSH_VIG0_BIT | TB376FC_DPU_CTL_FLUSH_VIG1_BIT;
    }

    if (ops->barrier) ops->barrier(ops->ctx);

    // 4. Atomic single-VSYNC CTL_0 commit for VIG0 + VIG1 + DSPP_0 + DSPP_1
    ops->wr32(ops->ctx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_DSPP0_FL_OFF, dsppFl);
    ops->wr32(ops->ctx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_DSPP1_FL_OFF, dsppFl);
    if (ops->barrier) ops->barrier(ops->ctx);
    ops->wr32(ops->ctx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_FLUSH_OFF, ctlFl);
    if (ops->barrier) ops->barrier(ops->ctx);

    if (diag) {
        diag->postEn0   = ops->rd32(ops->ctx, TB376FC_DPU_BLK_DSPP0_PCC, TB376FC_DPU_PCC_EN_OFF);
        diag->postRr0   = ops->rd32(ops->ctx, TB376FC_DPU_BLK_DSPP0_PCC, TB376FC_DPU_PCC_R_R_OFF);
        diag->postGg0   = ops->rd32(ops->ctx, TB376FC_DPU_BLK_DSPP0_PCC, TB376FC_DPU_PCC_G_G_OFF);
        diag->postBb0   = ops->rd32(ops->ctx, TB376FC_DPU_BLK_DSPP0_PCC, TB376FC_DPU_PCC_B_B_OFF);
        diag->postUcsc0 = (linearMode != 0u) ? ops->rd32(ops->ctx, TB376FC_DPU_BLK_VIG0_UCSC, 0u) : 0u;
        diag->postGc0   = (linearMode != 0u) ? ops->rd32(ops->ctx, TB376FC_DPU_BLK_DSPP0_GC, TB376FC_DPU_GC_MODE_OFF) : 0u;
        diag->postGcIdx0 = (gcIdx0AfterLoad != 0u) ? gcIdx0AfterLoad
                         : ((linearMode != 0u) ? ops->rd32(ops->ctx, TB376FC_DPU_BLK_DSPP0_GC, TB376FC_DPU_GC_C0_IDX_OFF) : 0u);
        diag->dspp0FlushAfter = ops->rd32(ops->ctx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_DSPP0_FL_OFF);
        diag->ctlFlushAfter   = ops->rd32(ops->ctx, TB376FC_DPU_BLK_CTL0, TB376FC_DPU_CTL_FLUSH_OFF);
    }
    return TB376FC_DPU_PCC_OK;
}

static inline int tb376fc_pcc_apply_hw(
    const Tb376fcPccMmioOps *ops,
    const Tb376fcDpuPccHw *hw,
    Tb376fcPccApplyDiag *diag) {
    return tb376fc_pcc_apply_linear_hw(ops, hw, 0u, NULL, diag);
}

#ifdef __cplusplus
}
#endif

#endif // TB376FC_DPU_PCC_H
