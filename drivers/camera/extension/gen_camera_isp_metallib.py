#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Deterministic AIR64 v2.8 assembler & MTLB v2.8 .metallib packer for TB376FC Camera ISP.

Generates a single flat, zero-call air64_v28-apple-ios27.0.0 compute kernel `cs_raw10_to_nv12`
(TYPE=2) in the MTLB v2.8 format matching `Tb376fcCameraIsp.metal`:
  - buffer(0): device const uint *raw_u32     (MIPI RAW10 Bayer input, DT=0x2B, 5B / 4px)
  - buffer(1): device uint *y_plane_u32       (NV12 '420v'/'420f' Y plane, 4 pixels per uint)
  - buffer(2): device uint *uv_plane_u32      (NV12 '420v'/'420f' interleaved CbCr plane, 2 pairs per uint)
  - buffer(3): device const uint *srgb_lut    (1024-entry 10b->8b sRGB LUT)
  - buffer(4): constant uint4 params[8]       (128 B uniform block incl. linear 3x3 CCM, flip_y & full_range)
  - gid:       uint2 [[thread_position_in_grid]] (1 thread per 4x2 output pixel tile)

Uniform word layout (`buffer(4)`, 32 x i32 = 128 B):
  - [0..3]:   raw_cfg  (crop_qw*2, crop_qh*2, raw_stride, bayer_order)
  - [4..7]:   out_cfg  (out_w, out_h, y_stride_u32, uv_stride_u32)
  - [8..11]:  isp_cfg  (black_level, scale_r_q12, scale_g_q12, scale_b_q12)
  - [12..15]: flags    (mirror_x, raw_packing, crop_qx, crop_qy)
  - [16..27]: ccm_row0..2 (float3 + pad per row)
  - [28..31]: ccm_cfg  (ccm_enable, flip_y, full_range [0='420v', 1='420f'], reserved=0)
"""
from __future__ import annotations

import argparse
import hashlib
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True


def _find_llvm_as() -> Path:
    found = shutil.which("llvm-as")
    if found:
        return Path(found)
    return Path("/usr/bin/llvm-as")


class _IrBuilder:
    def __init__(self) -> None:
        self.lines: list[str] = []
        self._n = 0

    def tmp(self, prefix: str = "t") -> str:
        self._n += 1
        return f"%{prefix}{self._n}"

    def emit(self, line: str) -> None:
        self.lines.append(line)

    def load_u8(self, buf: str, byte_off: str) -> str:
        widx = self.tmp("wi")
        widx64 = self.tmp("wi64")
        wp = self.tmp("wp")
        word = self.tmp("wd")
        lane = self.tmp("ln")
        sh = self.tmp("sh")
        shr = self.tmp("sr")
        b = self.tmp("b")
        self.emit(f"  {widx} = lshr i32 {byte_off}, 2")
        self.emit(f"  {widx64} = zext i32 {widx} to i64")
        self.emit(f"  {wp} = getelementptr inbounds i32, ptr addrspace(1) {buf}, i64 {widx64}")
        self.emit(f"  {word} = load i32, ptr addrspace(1) {wp}, align 4")
        self.emit(f"  {lane} = and i32 {byte_off}, 3")
        self.emit(f"  {sh} = shl i32 {lane}, 3")
        self.emit(f"  {shr} = lshr i32 {word}, {sh}")
        self.emit(f"  {b} = and i32 {shr}, 255")
        return b

    def read_mipi10_pair_bl(
        self,
        raw: str,
        row_off: str,
        grp5: str,
        lane0: str,
        lane1: str,
        lsh0: str,
        lsh1: str,
        bl: str,
    ) -> tuple[str, str]:
        # rx0 is always even (qx << 1), so rx0 and rx0+1 share one 5-byte MIPI RAW10 group
        # and share a single LSB byte load (cutting RAW10 global memory loads by 25%).
        base = self.tmp("bs")
        hi0_off = self.tmp("ho")
        hi1_off = self.tmp("ho")
        lsb_off = self.tmp("lo")
        self.emit(f"  {base} = add i32 {row_off}, {grp5}")
        self.emit(f"  {hi0_off} = add i32 {base}, {lane0}")
        self.emit(f"  {hi1_off} = add i32 {base}, {lane1}")
        self.emit(f"  {lsb_off} = add i32 {base}, 4")
        hb0 = self.load_u8(raw, hi0_off)
        hb1 = self.load_u8(raw, hi1_off)
        lb = self.load_u8(raw, lsb_off)

        out_px: list[str] = []
        for hb, lsh in ((hb0, lsh0), (hb1, lsh1)):
            hb2 = self.tmp("hb2")
            lshr = self.tmp("lsr")
            l2 = self.tmp("l2")
            val = self.tmp("v10")
            gt = self.tmp("gt")
            diff = self.tmp("df")
            res = self.tmp("px")
            self.emit(f"  {hb2} = shl i32 {hb}, 2")
            self.emit(f"  {lshr} = lshr i32 {lb}, {lsh}")
            self.emit(f"  {l2} = and i32 {lshr}, 3")
            self.emit(f"  {val} = or i32 {hb2}, {l2}")
            self.emit(f"  {gt} = icmp ugt i32 {val}, {bl}")
            self.emit(f"  {diff} = sub i32 {val}, {bl}")
            self.emit(f"  {res} = select i1 {gt}, i32 {diff}, i32 0")
            out_px.append(res)
        return out_px[0], out_px[1]

    def scale_idx(self, v: str, sc: str) -> str:
        mul = self.tmp("sm")
        rnd = self.tmp("sr")
        idx0 = self.tmp("i0")
        ov = self.tmp("ov")
        idx = self.tmp("ix")
        self.emit(f"  {mul} = mul i32 {v}, {sc}")
        self.emit(f"  {rnd} = add i32 {mul}, 2048")
        self.emit(f"  {idx0} = lshr i32 {rnd}, 12")
        self.emit(f"  {ov} = icmp ugt i32 {idx0}, 1023")
        self.emit(f"  {idx} = select i1 {ov}, i32 1023, i32 {idx0}")
        return idx

    def ccm_row_idx(self, rf: str, gf: str, bf: str, c0: str, c1: str, c2: str, orig_idx: str) -> str:
        m0, m1, m2 = self.tmp("cm"), self.tmp("cm"), self.tmp("cm")
        s0, s1, s2 = self.tmp("cs"), self.tmp("cs"), self.tmp("cs")
        gt0, cl0 = self.tmp("cg"), self.tmp("cl")
        lt1, cl1 = self.tmp("ct"), self.tmp("ch")
        ci, out = self.tmp("ci"), self.tmp("co")
        self.emit(f"  {m0} = fmul float {rf}, {c0}")
        self.emit(f"  {m1} = fmul float {gf}, {c1}")
        self.emit(f"  {m2} = fmul float {bf}, {c2}")
        self.emit(f"  {s0} = fadd float {m0}, {m1}")
        self.emit(f"  {s1} = fadd float {s0}, {m2}")
        self.emit(f"  {s2} = fadd float {s1}, 5.000000e-01")
        self.emit(f"  {gt0} = fcmp ogt float {s2}, 0.000000e+00")
        self.emit(f"  {cl0} = select i1 {gt0}, float {s2}, float 0.000000e+00")
        self.emit(f"  {lt1} = fcmp olt float {cl0}, 1.023000e+03")
        self.emit(f"  {cl1} = select i1 {lt1}, float {cl0}, float 1.023000e+03")
        self.emit(f"  {ci} = fptoui float {cl1} to i32")
        self.emit(f"  {out} = select i1 %use_ccm, i32 {ci}, i32 {orig_idx}")
        return out

    def load_lut(self, lut: str, idx: str) -> str:
        idx64 = self.tmp("ix64")
        lp = self.tmp("lp")
        lv = self.tmp("lv")
        b = self.tmp("c8")
        self.emit(f"  {idx64} = zext i32 {idx} to i64")
        self.emit(f"  {lp} = getelementptr inbounds i32, ptr addrspace(1) {lut}, i64 {idx64}")
        self.emit(f"  {lv} = load i32, ptr addrspace(1) {lp}, align 4")
        self.emit(f"  {b} = and i32 {lv}, 255")
        return b

    def clamp_s32(self, v: str, lo: str, hi: str) -> str:
        c1 = self.tmp("cl")
        m1 = self.tmp("ml")
        c2 = self.tmp("ch")
        m2 = self.tmp("mh")
        self.emit(f"  {c1} = icmp slt i32 {v}, {lo}")
        self.emit(f"  {m1} = select i1 {c1}, i32 {lo}, i32 {v}")
        self.emit(f"  {c2} = icmp sgt i32 {m1}, {hi}")
        self.emit(f"  {m2} = select i1 {c2}, i32 {hi}, i32 {m1}")
        return m2

    def sample_quad_at(
        self,
        roff0: str,
        roff1: str,
        grp5: str,
        lane0: str,
        lane1: str,
        lsh0: str,
        lsh1: str,
    ) -> tuple[str, str, str]:
        px00, px10 = self.read_mipi10_pair_bl("%raw_u32", roff0, grp5, lane0, lane1, lsh0, lsh1, "%bl")
        px01, px11 = self.read_mipi10_pair_bl("%raw_u32", roff1, grp5, lane0, lane1, lsh0, lsh1, "%bl")

        ga0, ga1, gd1 = self.tmp("ga"), self.tmp("gb"), self.tmp("gd")
        gb0, gb1, gd2 = self.tmp("gc"), self.tmp("ge"), self.tmp("gf")
        self.emit(f"  {ga0} = add i32 {px10}, {px01}")
        self.emit(f"  {ga1} = add i32 {ga0}, 1")
        self.emit(f"  {gd1} = lshr i32 {ga1}, 1")
        self.emit(f"  {gb0} = add i32 {px00}, {px11}")
        self.emit(f"  {gb1} = add i32 {gb0}, 1")
        self.emit(f"  {gd2} = lshr i32 {gb1}, 1")

        red_23, red_123, rl = self.tmp("r"), self.tmp("r"), self.tmp("rl")
        blue_23, blue_123, blc = self.tmp("b"), self.tmp("b"), self.tmp("blc")
        gl = self.tmp("gl")
        self.emit(f"  {red_23} = select i1 %is_b2, i32 {px01}, i32 {px11}")
        self.emit(f"  {red_123} = select i1 %is_b1, i32 {px10}, i32 {red_23}")
        self.emit(f"  {rl} = select i1 %is_b0, i32 {px00}, i32 {red_123}")
        self.emit(f"  {blue_23} = select i1 %is_b2, i32 {px10}, i32 {px00}")
        self.emit(f"  {blue_123} = select i1 %is_b1, i32 {px01}, i32 {blue_23}")
        self.emit(f"  {blc} = select i1 %is_b0, i32 {px11}, i32 {blue_123}")
        self.emit(f"  {gl} = select i1 %is_b12, i32 {gd2}, i32 {gd1}")

        ri0 = self.scale_idx(rl, "%sc_r")
        gi0 = self.scale_idx(gl, "%sc_g")
        bi0 = self.scale_idx(blc, "%sc_b")
        rf, gf, bf = self.tmp("rf"), self.tmp("gf"), self.tmp("bf")
        self.emit(f"  {rf} = uitofp i32 {ri0} to float")
        self.emit(f"  {gf} = uitofp i32 {gi0} to float")
        self.emit(f"  {bf} = uitofp i32 {bi0} to float")
        ri = self.ccm_row_idx(rf, gf, bf, "%c00", "%c01", "%c02", ri0)
        gi = self.ccm_row_idx(rf, gf, bf, "%c10", "%c11", "%c12", gi0)
        bi = self.ccm_row_idx(rf, gf, bf, "%c20", "%c21", "%c22", bi0)
        r8 = self.load_lut("%srgb_lut", ri)
        g8 = self.load_lut("%srgb_lut", gi)
        b8 = self.load_lut("%srgb_lut", bi)
        return r8, g8, b8

    def rgb_to_y709(self, r: str, g: str, b: str) -> str:
        yr, yg, yb = self.tmp("yr"), self.tmp("yg"), self.tmp("yb")
        s0, s1, s2, sh, y0 = self.tmp("ys"), self.tmp("ys"), self.tmp("ys"), self.tmp("yh"), self.tmp("y0")
        self.emit(f"  {yr} = mul i32 {r}, %c_yr")
        self.emit(f"  {yg} = mul i32 {g}, %c_yg")
        self.emit(f"  {yb} = mul i32 {b}, %c_yb")
        self.emit(f"  {s0} = add i32 {yr}, {yg}")
        self.emit(f"  {s1} = add i32 {s0}, {yb}")
        self.emit(f"  {s2} = add i32 {s1}, 128")
        self.emit(f"  {sh} = ashr i32 {s2}, 8")
        self.emit(f"  {y0} = add i32 {sh}, %c_yoff")
        return self.clamp_s32(y0, "%c_ymin", "%c_ymax")

    def sums_to_cbcr709(self, rsum: str, gsum: str, bsum: str) -> str:
        avgs = []
        for s in (rsum, gsum, bsum):
            rnd, avg = self.tmp("cr"), self.tmp("av")
            self.emit(f"  {rnd} = add i32 {s}, 2")
            self.emit(f"  {avg} = lshr i32 {rnd}, 2")
            avgs.append(avg)
        ra, ga, ba = avgs
        # Cb
        cbr, cbg, cbb = self.tmp("cb"), self.tmp("cb"), self.tmp("cb")
        cb0, cb1, cb2, cb3, cb4 = self.tmp("cb"), self.tmp("cb"), self.tmp("cb"), self.tmp("cb"), self.tmp("cb")
        self.emit(f"  {cbr} = mul i32 {ra}, %c_cbr")
        self.emit(f"  {cbg} = mul i32 {ga}, %c_cbg")
        self.emit(f"  {cbb} = mul i32 {ba}, %c_cbb")
        self.emit(f"  {cb0} = add i32 {cbr}, {cbg}")
        self.emit(f"  {cb1} = add i32 {cb0}, {cbb}")
        self.emit(f"  {cb2} = add i32 {cb1}, 128")
        self.emit(f"  {cb3} = ashr i32 {cb2}, 8")
        self.emit(f"  {cb4} = add i32 {cb3}, 128")
        cb = self.clamp_s32(cb4, "%c_uvmin", "%c_uvmax")
        # Cr
        crr, crg, crb = self.tmp("cr"), self.tmp("cr"), self.tmp("cr")
        cr0, cr1, cr2, cr3, cr4 = self.tmp("cr"), self.tmp("cr"), self.tmp("cr"), self.tmp("cr"), self.tmp("cr")
        self.emit(f"  {crr} = mul i32 {ra}, %c_crr")
        self.emit(f"  {crg} = mul i32 {ga}, %c_crg")
        self.emit(f"  {crb} = mul i32 {ba}, %c_crb")
        self.emit(f"  {cr0} = add i32 {crr}, {crg}")
        self.emit(f"  {cr1} = add i32 {cr0}, {crb}")
        self.emit(f"  {cr2} = add i32 {cr1}, 128")
        self.emit(f"  {cr3} = ashr i32 {cr2}, 8")
        self.emit(f"  {cr4} = add i32 {cr3}, 128")
        cr = self.clamp_s32(cr4, "%c_uvmin", "%c_uvmax")
        cr8 = self.tmp("cr8")
        pair = self.tmp("uvp")
        self.emit(f"  {cr8} = shl i32 {cr}, 8")
        self.emit(f"  {pair} = or i32 {cb}, {cr8}")
        return pair


def emit_camera_isp_air_ll() -> str:
    ir = _IrBuilder()
    w = ir.emit

    w('source_filename = "tb376fc_camera_isp.air"')
    w('target datalayout = "e-p:64:64:64-i1:8:8-i8:8:8-i16:16:16-i32:32:32-i64:64:64-f32:32:32-f64:64:64-v16:16:16-v24:32:32-v32:32:32-v48:64:64-v64:64:64-v96:128:128-v128:128:128-v192:256:256-v256:256:256-v512:512:512-v1024:1024:1024-n8:16:32"')
    w('target triple = "air64_v28-apple-ios27.0.0"')
    w("")
    w('define void @cs_raw10_to_nv12('
      'ptr addrspace(1) nocapture noundef readonly "air-buffer-no-alias" %raw_u32, '
      'ptr addrspace(1) nocapture noundef "air-buffer-no-alias" %y_plane_u32, '
      'ptr addrspace(1) nocapture noundef "air-buffer-no-alias" %uv_plane_u32, '
      'ptr addrspace(1) nocapture noundef readonly "air-buffer-no-alias" %srgb_lut, '
      'ptr addrspace(2) nocapture noundef readonly align 16 dereferenceable(128) "air-buffer-no-alias" %u, '
      '<2 x i32> noundef %gid) local_unnamed_addr #0 {')
    w("entry:")
    uniform_names = [
        "raw_w", "raw_h", "raw_stride", "bayer",
        "out_w", "out_h", "y_su32", "uv_su32",
        "bl", "sc_r", "sc_g", "sc_b",
        "mirror_x", "raw_pack", "crop_qx", "crop_qy",
    ]
    for idx, nm in enumerate(uniform_names):
        w(f"  %p_{nm} = getelementptr inbounds i32, ptr addrspace(2) %u, i64 {idx}")
        w(f"  %{nm} = load i32, ptr addrspace(2) %p_{nm}, align 4")
    ccm_slots = [
        (16, "c00"), (17, "c01"), (18, "c02"),
        (20, "c10"), (21, "c11"), (22, "c12"),
        (24, "c20"), (25, "c21"), (26, "c22"),
    ]
    for idx, nm in ccm_slots:
        w(f"  %p_{nm} = getelementptr inbounds i32, ptr addrspace(2) %u, i64 {idx}")
        w(f"  %u_{nm} = load i32, ptr addrspace(2) %p_{nm}, align 4")
        w(f"  %{nm} = bitcast i32 %u_{nm} to float")
    w("  %p_ccm_en = getelementptr inbounds i32, ptr addrspace(2) %u, i64 28")
    w("  %ccm_en = load i32, ptr addrspace(2) %p_ccm_en, align 4")
    w("  %p_flip_y = getelementptr inbounds i32, ptr addrspace(2) %u, i64 29")
    w("  %flip_y = load i32, ptr addrspace(2) %p_flip_y, align 4")
    w("  %p_full_range = getelementptr inbounds i32, ptr addrspace(2) %u, i64 30")
    w("  %full_range = load i32, ptr addrspace(2) %p_full_range, align 4")

    w("  %gx = extractelement <2 x i32> %gid, i64 0")
    w("  %gy = extractelement <2 x i32> %gid, i64 1")
    w("  %ox0 = shl i32 %gx, 2")
    w("  %oy0 = shl i32 %gy, 1")
    w("  %ox3 = add i32 %ox0, 3")
    w("  %oy1 = add i32 %oy0, 1")
    w("  %okx = icmp ult i32 %ox3, %out_w")
    w("  %oky = icmp ult i32 %oy1, %out_h")
    w("  %ok = and i1 %okx, %oky")
    w("  br i1 %ok, label %body, label %done")
    w("body:")
    w("  %use_mir = icmp ne i32 %mirror_x, 0")
    w("  %use_flipy = icmp ne i32 %flip_y, 0")
    w("  %use_ccm = icmp ne i32 %ccm_en, 0")
    w("  %use_full = icmp ne i32 %full_range, 0")
    # Wave-uniform BT.709 video-range ('420v') vs full-range ('420f') coefficients
    # hoisted once per thread outside the 2x4 tile loop (zero branches, 0-LSB CPU parity).
    w("  %c_yr = select i1 %use_full, i32 54, i32 47")
    w("  %c_yg = select i1 %use_full, i32 183, i32 157")
    w("  %c_yb = select i1 %use_full, i32 19, i32 16")
    w("  %c_yoff = select i1 %use_full, i32 0, i32 16")
    w("  %c_ymin = select i1 %use_full, i32 0, i32 16")
    w("  %c_ymax = select i1 %use_full, i32 255, i32 235")
    w("  %c_cbr = select i1 %use_full, i32 -29, i32 -26")
    w("  %c_cbg = select i1 %use_full, i32 -99, i32 -86")
    w("  %c_cbb = select i1 %use_full, i32 128, i32 112")
    w("  %c_crr = select i1 %use_full, i32 128, i32 112")
    w("  %c_crg = select i1 %use_full, i32 -116, i32 -102")
    w("  %c_crb = select i1 %use_full, i32 -12, i32 -10")
    w("  %c_uvmin = select i1 %use_full, i32 0, i32 16")
    w("  %c_uvmax = select i1 %use_full, i32 255, i32 240")
    w("  %owm1 = sub i32 %out_w, 1")
    w("  %ohm1 = sub i32 %out_h, 1")
    w("  %qw = lshr i32 %raw_w, 1")
    w("  %qh = lshr i32 %raw_h, 1")
    w("  %is_b0 = icmp eq i32 %bayer, 0")
    w("  %is_b1 = icmp eq i32 %bayer, 1")
    w("  %is_b2 = icmp eq i32 %bayer, 2")
    w("  %is_b12 = or i1 %is_b1, %is_b2")
    # Hoist row 0 & row 1 vertical quad mapping once per 4x2 tile (cuts udivs 16 -> 6).
    w("  %mir_y0 = sub i32 %ohm1, %oy0")
    w("  %eff_y0 = select i1 %use_flipy, i32 %mir_y0, i32 %oy0")
    w("  %ny0 = mul i32 %eff_y0, %qh")
    w("  %qy0_0 = udiv i32 %ny0, %out_h")
    w("  %qy0 = add i32 %qy0_0, %crop_qy")
    w("  %ry00 = shl i32 %qy0, 1")
    w("  %ry01 = add i32 %ry00, 1")
    w("  %roff00 = mul i32 %ry00, %raw_stride")
    w("  %roff01 = mul i32 %ry01, %raw_stride")
    w("  %mir_y1 = sub i32 %ohm1, %oy1")
    w("  %eff_y1 = select i1 %use_flipy, i32 %mir_y1, i32 %oy1")
    w("  %ny1 = mul i32 %eff_y1, %qh")
    w("  %qy1_0 = udiv i32 %ny1, %out_h")
    w("  %qy1 = add i32 %qy1_0, %crop_qy")
    w("  %ry10 = shl i32 %qy1, 1")
    w("  %ry11 = add i32 %ry10, 1")
    w("  %roff10 = mul i32 %ry10, %raw_stride")
    w("  %roff11 = mul i32 %ry11, %raw_stride")
    w("  br label %loop")

    # 4-iteration column loop (col = 0..3) processing both tile rows per iteration:
    # shares column qx/grp5/lane across rows, shares RAW10 LSB byte across pairs,
    # eliminates 62.5% of integer udivs and 25% of global RAW10 loads with 0-LSB parity.
    w("loop:")
    w("  %col = phi i32 [ 0, %body ], [ %col_next, %loop_body ]")
    w("  %yw0 = phi i32 [ 0, %body ], [ %yw0_next, %loop_body ]")
    w("  %yw1 = phi i32 [ 0, %body ], [ %yw1_next, %loop_body ]")
    w("  %rsum0 = phi i32 [ 0, %body ], [ %rsum0_next, %loop_body ]")
    w("  %gsum0 = phi i32 [ 0, %body ], [ %gsum0_next, %loop_body ]")
    w("  %bsum0 = phi i32 [ 0, %body ], [ %bsum0_next, %loop_body ]")
    w("  %rsum1 = phi i32 [ 0, %body ], [ %rsum1_next, %loop_body ]")
    w("  %gsum1 = phi i32 [ 0, %body ], [ %gsum1_next, %loop_body ]")
    w("  %bsum1 = phi i32 [ 0, %body ], [ %bsum1_next, %loop_body ]")
    w("  %cont = icmp ult i32 %col, 4")
    w("  br i1 %cont, label %loop_body, label %store")

    w("loop_body:")
    w("  %ox_cur = add i32 %ox0, %col")
    w("  %mir_x = sub i32 %owm1, %ox_cur")
    w("  %eff_x = select i1 %use_mir, i32 %mir_x, i32 %ox_cur")
    w("  %nx = mul i32 %eff_x, %qw")
    w("  %qx0 = udiv i32 %nx, %out_w")
    w("  %qx = add i32 %qx0, %crop_qx")
    w("  %rx0 = shl i32 %qx, 1")
    w("  %grp = lshr i32 %rx0, 2")
    w("  %lane0 = and i32 %rx0, 3")
    w("  %lane1 = or i32 %lane0, 1")
    w("  %grp5 = mul i32 %grp, 5")
    w("  %lsh0 = shl i32 %lane0, 1")
    w("  %lsh1 = add i32 %lsh0, 2")
    r0, g0, b0 = ir.sample_quad_at("%roff00", "%roff01", "%grp5", "%lane0", "%lane1", "%lsh0", "%lsh1")
    r1, g1, b1 = ir.sample_quad_at("%roff10", "%roff11", "%grp5", "%lane0", "%lane1", "%lsh0", "%lsh1")
    yv0 = ir.rgb_to_y709(r0, g0, b0)
    yv1 = ir.rgb_to_y709(r1, g1, b1)
    w("  %ysh = shl i32 %col, 3")
    w(f"  %ys0 = shl i32 {yv0}, %ysh")
    w(f"  %ys1 = shl i32 {yv1}, %ysh")
    w("  %yw0_next = or i32 %yw0, %ys0")
    w("  %yw1_next = or i32 %yw1, %ys1")
    w(f"  %rc = add i32 {r0}, {r1}")
    w(f"  %gc = add i32 {g0}, {g1}")
    w(f"  %bc = add i32 {b0}, {b1}")
    w("  %is_q0 = icmp ult i32 %col, 2")
    w("  %r0_add = add i32 %rsum0, %rc")
    w("  %g0_add = add i32 %gsum0, %gc")
    w("  %b0_add = add i32 %bsum0, %bc")
    w("  %r1_add = add i32 %rsum1, %rc")
    w("  %g1_add = add i32 %gsum1, %gc")
    w("  %b1_add = add i32 %bsum1, %bc")
    w("  %rsum0_next = select i1 %is_q0, i32 %r0_add, i32 %rsum0")
    w("  %gsum0_next = select i1 %is_q0, i32 %g0_add, i32 %gsum0")
    w("  %bsum0_next = select i1 %is_q0, i32 %b0_add, i32 %bsum0")
    w("  %rsum1_next = select i1 %is_q0, i32 %rsum1, i32 %r1_add")
    w("  %gsum1_next = select i1 %is_q0, i32 %gsum1, i32 %g1_add")
    w("  %bsum1_next = select i1 %is_q0, i32 %bsum1, i32 %b1_add")
    w("  %col_next = add i32 %col, 1")
    w("  br label %loop")

    w("store:")
    uv0 = ir.sums_to_cbcr709("%rsum0", "%gsum0", "%bsum0")
    uv1 = ir.sums_to_cbcr709("%rsum1", "%gsum1", "%bsum1")
    w(f"  %uv1s = shl i32 {uv1}, 16")
    w(f"  %uv_word = or i32 {uv0}, %uv1s")

    w("  %gx64 = zext i32 %gx to i64")
    w("  %gy64 = zext i32 %gy to i64")
    w("  %oy0_64 = zext i32 %oy0 to i64")
    w("  %oy1_64 = zext i32 %oy1 to i64")
    w("  %ys64 = zext i32 %y_su32 to i64")
    w("  %uvs64 = zext i32 %uv_su32 to i64")
    w("  %yr0 = mul i64 %oy0_64, %ys64")
    w("  %yi0 = add i64 %yr0, %gx64")
    w("  %yp0 = getelementptr inbounds i32, ptr addrspace(1) %y_plane_u32, i64 %yi0")
    w("  store i32 %yw0, ptr addrspace(1) %yp0, align 4")
    w("  %yr1 = mul i64 %oy1_64, %ys64")
    w("  %yi1 = add i64 %yr1, %gx64")
    w("  %yp1 = getelementptr inbounds i32, ptr addrspace(1) %y_plane_u32, i64 %yi1")
    w("  store i32 %yw1, ptr addrspace(1) %yp1, align 4")
    w("  %uvr = mul i64 %gy64, %uvs64")
    w("  %uvi = add i64 %uvr, %gx64")
    w("  %uvp = getelementptr inbounds i32, ptr addrspace(1) %uv_plane_u32, i64 %uvi")
    w("  store i32 %uv_word, ptr addrspace(1) %uvp, align 4")
    w("  br label %done")
    w("done:")
    w("  ret void")
    w("}")
    w("")
    w('attributes #0 = { mustprogress nofree norecurse nosync nounwind willreturn "frame-pointer"="none" "no-trapping-math"="true" }')
    w("")
    w("!llvm.module.flags = !{!0, !1, !2, !3, !4, !5, !6, !7, !8}")
    w("!air.kernel = !{!20}")
    w("!air.compile_options = !{!9, !10}")
    w("!llvm.ident = !{!12}")
    w("!air.version = !{!13}")
    w("!air.language_version = !{!14}")
    w("")
    w('!0 = !{i32 2, !"SDK Version", [2 x i32] [i32 27, i32 0]}')
    w('!1 = !{i32 1, !"wchar_size", i32 4}')
    w('!2 = !{i32 7, !"air.max_device_buffers", i32 31}')
    w('!3 = !{i32 7, !"air.max_constant_buffers", i32 31}')
    w('!4 = !{i32 7, !"air.max_threadgroup_buffers", i32 31}')
    w('!5 = !{i32 7, !"air.max_textures", i32 128}')
    w('!6 = !{i32 7, !"air.max_read_write_textures", i32 8}')
    w('!7 = !{i32 7, !"air.max_samplers", i32 16}')
    w('!8 = !{i32 7, !"frame-pointer", i32 2}')
    w('!9 = !{!"air.compile.denorms_disable"}')
    w('!10 = !{!"air.compile.fast_math_enable"}')
    w('!12 = !{!"Apple metal version 32023.921 (metalfe-32023.921.6)"}')
    w("!13 = !{i32 2, i32 8, i32 0}")
    w('!14 = !{!"Metal", i32 3, i32 2, i32 0}')
    w("")
    w("!20 = !{ptr @cs_raw10_to_nv12, !21, !22}")
    w("!21 = !{}")
    w("!22 = !{!23, !24, !25, !26, !27, !28}")
    w('!23 = !{i32 0, !"air.buffer", !"air.location_index", i32 0, i32 1, !"air.read", !"air.address_space", i32 1, !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint", !"air.arg_name", !"raw_u32"}')
    w('!24 = !{i32 1, !"air.buffer", !"air.location_index", i32 1, i32 1, !"air.read_write", !"air.address_space", i32 1, !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint", !"air.arg_name", !"y_plane_u32"}')
    w('!25 = !{i32 2, !"air.buffer", !"air.location_index", i32 2, i32 1, !"air.read_write", !"air.address_space", i32 1, !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint", !"air.arg_name", !"uv_plane_u32"}')
    w('!26 = !{i32 3, !"air.buffer", !"air.location_index", i32 3, i32 1, !"air.read", !"air.address_space", i32 1, !"air.arg_type_size", i32 4, !"air.arg_type_align_size", i32 4, !"air.arg_type_name", !"uint", !"air.arg_name", !"srgb_lut"}')
    w('!27 = !{i32 4, !"air.buffer", !"air.buffer_size", i32 128, !"air.location_index", i32 4, i32 1, !"air.read", !"air.address_space", i32 2, !"air.arg_type_size", i32 16, !"air.arg_type_align_size", i32 16, !"air.arg_type_name", !"uint4", !"air.arg_name", !"u"}')
    w('!28 = !{i32 5, !"air.thread_position_in_grid", !"air.arg_type_name", !"uint2", !"air.arg_name", !"gid"}')
    w("")
    return "\n".join(ir.lines)


def _tag(fourcc: bytes, payload: bytes) -> bytes:
    assert len(fourcc) == 4
    return fourcc + struct.pack("<H", len(payload)) + payload


def _wrap_bitcode(raw_bc: bytes) -> bytes:
    if raw_bc[:4] == b"\xde\xc0\x17\x0b":
        ver, off, sz, _cpu = struct.unpack_from("<4I", raw_bc, 4)
        assert off == 20 and off + sz <= len(raw_bc) and raw_bc[off : off + 4] == b"BC\xc0\xde"
        return struct.pack("<5I", 0x0B17C0DE, ver, off, sz, 0x01000017) + raw_bc[off : off + sz]
    return struct.pack("<5I", 0x0B17C0DE, 0, 20, len(raw_bc), 0x01000017) + raw_bc


def build_camera_isp_metallib_header_text(work_dir: Path | None = None) -> tuple[str, dict[str, object]]:
    llvm_as = _find_llvm_as()
    ll_text = emit_camera_isp_air_ll()
    assert "call " not in ll_text, "AIR64 compute kernel must be 100% flat inlined (0 calls)"

    with tempfile.TemporaryDirectory(prefix="tb376fc-cam-metallib-") as tmp:
        out_dir = work_dir if work_dir is not None else Path(tmp)
        out_dir.mkdir(parents=True, exist_ok=True)
        ll_path = out_dir / "cs_raw10_to_nv12.ll"
        bc_path = out_dir / "cs_raw10_to_nv12.bc"
        ll_path.write_text(ll_text, encoding="utf-8")

        subprocess.run([str(llvm_as), str(ll_path), "-o", str(bc_path)], check=True, timeout=60)
        wrapped = _wrap_bitcode(bc_path.read_bytes())

        if work_dir is not None:
            mtlb_path = out_dir / "camera_isp.metallib"
        else:
            mtlb_path = None

        digest = hashlib.sha256(wrapped).digest()

        pub_sec = struct.pack("<I", 4) + b"ENDT"
        priv_sec = struct.pack("<I", 4) + b"ENDT"
        bc_sec = wrapped

        tlist = bytearray()
        tlist.extend(_tag(b"NAME", b"cs_raw10_to_nv12\x00"))
        tlist.extend(_tag(b"TYPE", struct.pack("<B", 2)))  # Compute Kernel
        tlist.extend(_tag(b"HASH", digest))
        tlist.extend(_tag(b"MDSZ", struct.pack("<Q", len(wrapped))))
        tlist.extend(_tag(b"OFFT", struct.pack("<3Q", 0, 0, 0)))
        tlist.extend(_tag(b"VERS", struct.pack("<4H", 2, 8, 3, 2)))
        tlist.extend(b"ENDT")
        entries_bin = struct.pack("<I", 4 + len(tlist)) + bytes(tlist)

        flist_off = 0x58
        flist_sz = len(entries_bin)
        ext_hdr = b"ENDT"
        pub_base = flist_off + 4 + flist_sz + len(ext_hdr)
        priv_base = pub_base + len(pub_sec)
        bc_base = priv_base + len(priv_sec)
        total_sz = bc_base + len(bc_sec)

        hdr = struct.pack(
            "<4sHHHBBHH9Q",
            b"MTLB",
            2,       # platform = iOS
            2, 8,    # MTLB v2.8
            0,       # file_type = Executable
            2,       # os = iOS
            27, 0,   # os_version = 27.0
            total_sz,
            flist_off, flist_sz,
            pub_base, len(pub_sec),
            priv_base, len(priv_sec),
            bc_base, len(bc_sec),
        )
        assert len(hdr) == 0x58
        mtlb = hdr + struct.pack("<I", 1) + entries_bin + ext_hdr + pub_sec + priv_sec + bc_sec
        assert len(mtlb) == total_sz

        if mtlb_path is not None:
            mtlb_path.write_bytes(mtlb)

        hex_lines = [
            "    " + ", ".join(f"0x{b:02x}u" for b in mtlb[i : i + 16]) + ","
            for i in range(0, len(mtlb), 16)
        ]
        header_text = (
            "// SPDX-License-Identifier: BSD-2-Clause-Patent\n"
            "// Auto-generated by gen_camera_isp_metallib.py (MTLB v2.8 AIR64 cs_raw10_to_nv12, 0 calls)\n"
            "#ifndef TB376FC_CAMERA_ISP_METALLIB_DATA_H\n"
            "#define TB376FC_CAMERA_ISP_METALLIB_DATA_H\n\n"
            "#include <stddef.h>\n"
            "#include <stdint.h>\n\n"
            "static const uint8_t kTb376fcCameraIspMetallib[] = {\n"
            + "\n".join(hex_lines)
            + "\n};\n"
            + f"static const size_t kTb376fcCameraIspMetallibSize = {len(mtlb)}u;\n\n"
            "#endif // TB376FC_CAMERA_ISP_METALLIB_DATA_H\n"
        )
        info: dict[str, object] = {
            "metallib_bytes": len(mtlb),
            "metallib_sha256": hashlib.sha256(mtlb).hexdigest(),
            "entry_count": 1,
        }
        if mtlb_path is not None:
            info["metallib_path"] = str(mtlb_path)
        return header_text, info


def main(argv: list[str] | None = None) -> int:
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(
        description="Generate Tb376fcCameraIspMetallibData.h from deterministic AIR64 v2.8 IR."
    )
    parser.add_argument(
        "--out-header",
        type=Path,
        default=here / "Tb376fcCameraIspMetallibData.h",
        help="Output C header path (default: Tb376fcCameraIspMetallibData.h beside this script).",
    )
    parser.add_argument(
        "--work-dir",
        type=Path,
        default=None,
        help="Optional directory to keep intermediate .ll/.bc/.metallib files.",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify --out-header matches freshly generated bytes without rewriting it.",
    )
    args = parser.parse_args(argv)

    header_text, info = build_camera_isp_metallib_header_text(work_dir=args.work_dir)
    info["header_path"] = str(args.out_header)

    if args.check:
        if not args.out_header.is_file():
            print(f"FAIL: missing header {args.out_header}", file=sys.stderr)
            return 1
        existing = args.out_header.read_text(encoding="utf-8")
        if existing != header_text:
            print(f"FAIL: {args.out_header} does not match gen_camera_isp_metallib.py output", file=sys.stderr)
            return 1
        print(f"PASS: {args.out_header.name} matches generated MTLB v2.8 ({info['metallib_bytes']} B, sha256={info['metallib_sha256']})")
        return 0

    args.out_header.parent.mkdir(parents=True, exist_ok=True)
    args.out_header.write_text(header_text, encoding="utf-8")
    print(info)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
