#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Cross-compiler and freestanding kernel safety auditor for UniXNU-tb376fc.

Builds all 14 kernel driver static archives (libtb376fc_*.a) and 4 userspace
components (camera-ext: Tb376fcCameraExtension + H6ISP.mediacapture,
gpu-metal-shim: libtb376fc_gpu_metal_shim.a, vpu-vt: H8.videodecoder + vpu_vt_probe,
bt-userspace: BlueTool) from UniXNU-tb376fc/drivers/ and an external UniXNU checkout
(--unixnu-root / UNIXNU_ROOT), writing all outputs under --out-dir without
modifying the git working tree.

Kernel safety gates enforced automatically on every kernel object and archive:
  - Strict freestanding flags: -mgeneral-regs-only -fno-builtin
    -fno-stack-protector -g0 -Wall -Wextra -Werror
  - 0 FP/SIMD instructions and 0 `dc zva` instructions (llvm-objdump audit)
  - 0 stack-protector undefined imports (___chkstk_darwin / ___stack_chk_*)
  - 0 __mod_init_func / __mod_term_func sections (stripped via llvm-objcopy
    with automatic globalization of defined local __GLOBAL__sub_I_* hooks)
  - Deterministic builds (-ffile-prefix-map, ZERO_AR_DATE=1, sorted members,
    optional 2x isolated-directory bit-exact SHA-256 verification)
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass, field
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Sequence

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent

DEFAULT_LLVM_BIN = Path("/opt/unixnu-linux/llvm/bin")
DEFAULT_CLT_BIN = Path("/opt/unixnu-linux/CommandLineTools/usr/bin")

TARGET_TRIPLE = "arm64e-apple-ios27.0"
H6ISP_INSTALL_NAME = "/System/Library/MediaCapture/H6ISP.mediacapture"

STACK_CHK_FORBIDDEN = frozenset(
    {
        "___chkstk_darwin",
        "___stack_chk_fail",
        "___stack_chk_guard",
    }
)
WC_FORBIDDEN_BUILTINS = frozenset(
    {
        "_bzero",
        "___bzero",
        "_memset",
        "_memcpy",
        "_memmove",
        "_bcopy",
    }
)
WC_AUDITED_COMPONENTS = frozenset({"gpu-kmd"})

# Disassembly audit patterns for freestanding kernel code (no FP/SIMD, no dc zva).
INSN_LINE_RE = re.compile(r"^\s*[0-9a-fA-F]+:\s+(.*)$")
DC_ZVA_RE = re.compile(r"\bdc\s+zva\b", re.IGNORECASE)
FP_OP_RE = re.compile(
    r"^(?:"
    r"f(?:abs|add|ccmp|cmpe?|csel|cvt\w*|div|madd|max\w*|min\w*|mov|msub|mul|"
    r"neg|nmadd|nmsub|nmul|recp\w*|rint\w*|sqrt|sub)"
    r"|scvtf|ucvtf|movi|mvni|ld[1-4]r?|st[1-4]|dup|ins|umov|smov"
    r"|ext|tbl|tbx|zip[12]|uzp[12]|trn[12]|cnt|bsl|bit|bif"
    r")$"
)
FP_REG_RE = re.compile(
    r"(?<![a-zA-Z0-9_#])[qdsbh](?:3[01]|[12]?[0-9])\b"
    r"|\bv(?:3[01]|[12]?[0-9])\."
)

# Common driver include directories inside UniXNU-tb376fc/drivers/.
DRIVER_INCLUDE_SUBDIRS: tuple[str, ...] = (
    "drivers/common",
    "drivers/audio",
    "drivers/power",
    "drivers/power/backlight",
    "drivers/power/battery",
    "drivers/power/vpu",
    "drivers/storage",
    "drivers/connectivity/wifi",
    "drivers/connectivity/bt",
    "drivers/connectivity/usb",
    "drivers/connectivity/sdcard",
    "drivers/display/dpu",
    "drivers/display/dp",
    "drivers/camera/kernel",
    "drivers/gpu/kmd",
    "drivers/sensors/imu",
    "drivers/sensors/sensors",
    "drivers/input/keys",
    "drivers/input/touch",
)

# Required freestanding kernel safety flags plus minimal XNU/IOKit warning compatibility.
KERNEL_SAFETY_FLAGS: tuple[str, ...] = (
    "-Os",
    "-mgeneral-regs-only",
    "-fno-builtin",
    "-fno-stack-protector",
    "-g0",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-Wno-unknown-warning-option",
    "-Wno-unused-parameter",
    "-Wno-unnecessary-virtual-specifier",
    "-Wno-c99-designator",
    "-Wno-reorder-init-list",
    "-Wno-deprecated-enum-enum-conversion",
    "-Wno-overloaded-virtual",
    "-Wno-missing-designated-field-initializers",
    "-Wno-unused-command-line-argument",
    "-Wno-deprecated-declarations",
    "-Wno-unused-but-set-global",
)


@dataclass(frozen=True)
class ComponentSpec:
    name: str
    kind: str  # "kernel" | "userspace"
    description: str
    output_name: str  # archive filename for kernel, directory name for userspace
    sources: tuple[str, ...]
    extra_defines: tuple[str, ...] = ()
    extra_flags: tuple[str, ...] = ()


@dataclass
class ObjectAudit:
    source: str
    obj_name: str
    insns: int
    stripped_mod_init: bool
    globalized_ctors: list[str] = field(default_factory=list)


@dataclass
class ArtifactRecord:
    rel_path: str
    size_bytes: int
    sha256: str


@dataclass
class ComponentResult:
    name: str
    kind: str
    elapsed_s: float
    artifacts: list[ArtifactRecord]
    tu_count: int
    total_insns: int = 0
    stripped_mod_init_tus: int = 0
    globalized_ctors: list[str] = field(default_factory=list)
    fp_simd_count: int = 0
    dc_zva_count: int = 0
    stack_chk_count: int = 0
    mod_init_func_count: int = 0


COMPONENTS: tuple[ComponentSpec, ...] = (
    ComponentSpec(
        name="common",
        kind="kernel",
        description="Shared QCOM IPC/SMMU, VerifiedRoot, KeyStore, late registration, and peripherals glue",
        output_name="libtb376fc_common.a",
        sources=(
            "drivers/common/Tb376fcKeyStoreProbe.cpp",
            "drivers/common/Tb376fcLateRegistration.cpp",
            "drivers/common/Tb376fcPerfTrace.c",
            "drivers/common/Tb376fcPeripheralsGlue.cpp",
            "drivers/common/Tb376fcQcomIpcSmmu.cpp",
            "drivers/common/verified_root.c",
        ),
    ),
    ComponentSpec(
        name="audio",
        kind="kernel",
        description="ADSP speaker/SmartPA playback and quad DMIC TX capture drivers",
        output_name="libtb376fc_audio.a",
        sources=(
            "drivers/audio/Tb376fcAudio.cpp",
            "drivers/audio/Tb376fcAudioAcfBlob.c",
            "drivers/audio/Tb376fcAudioAw882xx.cpp",
            "drivers/audio/Tb376fcAudioDevice.cpp",
            "drivers/audio/Tb376fcAudioDsp.cpp",
            "drivers/audio/Tb376fcAudioSpf.cpp",
            "drivers/audio/Tb376fcAudioStageA1.cpp",
            "drivers/audio/Tb376fcMicTx.cpp",
            "drivers/audio/Tb376fcMicTxCodec.cpp",
            "drivers/audio/Tb376fcMicTxDevice.cpp",
            "drivers/audio/Tb376fcMicTxDsp.cpp",
            "drivers/audio/Tb376fcMicTxSpf.cpp",
        ),
    ),
    ComponentSpec(
        name="power",
        kind="kernel",
        description="WLED backlight, EPSS smooth governor, SmartBattery telemetry, and Iris VPU HFI drivers",
        output_name="libtb376fc_power.a",
        sources=(
            "drivers/power/Tb376fcBacklight.cpp",
            "drivers/power/Tb376fcEpssSmooth.cpp",
            "drivers/power/Tb376fcSmartBattery.cpp",
            "drivers/power/Tb376fcVpu.cpp",
            "drivers/power/Tb376fcVpuCtrl.cpp",
            "drivers/power/Tb376fcVpuFmt.cpp",
            "drivers/power/Tb376fcVpuHfi.cpp",
            "drivers/power/Tb376fcVpuHw.cpp",
            "drivers/power/Tb376fcVpuPas.cpp",
        ),
    ),
    ComponentSpec(
        name="storage",
        kind="kernel",
        description="Qualcomm UFSHCI block storage, VerifiedBlock bridge, NVRAM/CoW, and persist canary",
        output_name="libtb376fc_storage.a",
        sources=(
            "drivers/storage/Tb376fcVerifiedMemory.c",
            "drivers/storage/Sm8735UfsRoProbe.cpp",
            "drivers/storage/Tb376fcNvramAndCow.cpp",
            "drivers/storage/Tb376fcPersistCanary.c",
            "drivers/storage/Tb376fcStorageWeakDefaults.c",
            "drivers/storage/Tb376fcUfsStorage.cpp",
            "drivers/storage/Tb376fcVerifiedBlockBridge.cpp",
        ),
        extra_defines=(
            "NATIVE_VERIFIED_BLOCK=1",
            "XNU_NATIVE_RAM_BLOCK=1",
            "TB376FC_UFS_DEFAULT_WINDOW_MASK=3",
            "TB376FC_EXPECTED_UFS_WINDOWS=2",
        ),
    ),
    ComponentSpec(
        name="connectivity-wifi",
        kind="kernel",
        description="WCN7750 2.4/5 GHz Wi-Fi QMI/datapath/IOKit/Apple80211 driver",
        output_name="libtb376fc_connectivity_wifi.a",
        sources=(
            "drivers/connectivity/wifi/Tb376fcWcn7750.cpp",
            "drivers/connectivity/wifi/Tb376fcWcn7750Assoc.cpp",
            "drivers/connectivity/wifi/Tb376fcWcn7750Datapath.cpp",
            "drivers/connectivity/wifi/Tb376fcWcn7750Scan.cpp",
            "drivers/connectivity/wifi/Tb376fcWcn7750WlfwQmi.cpp",
            "drivers/connectivity/wifi/Tb376fcWifiApple80211.c",
            "drivers/connectivity/wifi/Tb376fcWifiIoKit.cpp",
            "drivers/connectivity/wifi/Tb376fcWifiProbe.cpp",
            "drivers/connectivity/wifi/Tb376fcWifiProto.cpp",
        ),
    ),
    ComponentSpec(
        name="connectivity-bt",
        kind="kernel",
        description="WCN7750 Bluetooth HCI, Skywalk, mSBC, and HID bridge drivers",
        output_name="libtb376fc_connectivity_bt.a",
        sources=(
            "drivers/connectivity/bt/Tb376fcAw882xxCompat.cpp",
            "drivers/connectivity/bt/Tb376fcBt.cpp",
            "drivers/connectivity/bt/Tb376fcBtEngine.cpp",
            "drivers/connectivity/bt/Tb376fcBtHciBridge.c",
            "drivers/connectivity/bt/Tb376fcBtHidRegistration.cpp",
            "drivers/connectivity/bt/Tb376fcBtHidService.cpp",
            "drivers/connectivity/bt/Tb376fcBtMsbc.c",
            "drivers/connectivity/bt/Tb376fcBtSkywalkTransport.c",
        ),
    ),
    ComponentSpec(
        name="connectivity-usb",
        kind="kernel",
        description="DWC3 USB device/OTG host, CDC-NCM networking, and debug ring",
        output_name="libtb376fc_connectivity_usb.a",
        sources=(
            "drivers/connectivity/usb/Tb376fcDwc3Usb.cpp",
            "drivers/connectivity/usb/Tb376fcUsbDebugLog.cpp",
            "drivers/connectivity/usb/Tb376fcUsbNcm.cpp",
            "drivers/connectivity/usb/Tb376fcUsbNcmIoKit.cpp",
            "drivers/connectivity/usb/Tb376fcUsbNcmNetV4.cpp",
            "drivers/connectivity/usb/Tb376fcUsbOtg.cpp",
        ),
        extra_defines=("TB376FC_WITH_IOBLOCKSTORAGE_ABI=1",),
    ),
    ComponentSpec(
        name="connectivity-sdcard",
        kind="kernel",
        description="SDHCI SD-card core and XNU block driver",
        output_name="libtb376fc_connectivity_sdcard.a",
        sources=(
            "drivers/connectivity/sdcard/Tb376fcSdcardCore.cpp",
            "drivers/connectivity/sdcard/Tb376fcSdcardXnu.cpp",
        ),
    ),
    ComponentSpec(
        name="display-dpu",
        kind="kernel",
        description="DPU11 scanout, NativeLegacyDisplay, backlight service, and IOSurface bindings",
        output_name="libtb376fc_display_dpu.a",
        sources=(
            "drivers/display/dpu/LegacyDisplayProbe.cpp",
            "drivers/display/dpu/LegacyDisplaySupport.cpp",
            "drivers/display/dpu/LegacyDisplayWeakDefaults.cpp",
            "drivers/display/dpu/NativeLegacyDisplay.cpp",
            "drivers/display/dpu/Tb376fcBacklightService.cpp",
            "drivers/display/dpu/Tb376fcDpuDisplay.cpp",
            "drivers/display/dpu/surface_addresses.S",
            "drivers/display/dpu/surface_bindings.S",
        ),
    ),
    ComponentSpec(
        name="display-dp",
        kind="kernel",
        description="USB-C DisplayPort 1.4 Alt-Mode and DisplayPort IOAudio2 drivers",
        output_name="libtb376fc_display_dp.a",
        sources=(
            "drivers/display/dp/Tb376fcDpAltMode.cpp",
            "drivers/display/dp/Tb376fcDpAudio.cpp",
        ),
    ),
    ComponentSpec(
        name="camera-kernel",
        kind="kernel",
        description="Qualcomm Spectra CAMSS CSI/IFE/CCI/CSIPHY kernel driver",
        output_name="libtb376fc_camera_kernel.a",
        sources=(
            "drivers/camera/kernel/Tb376fcCameraCore.cpp",
            "drivers/camera/kernel/Tb376fcCameraXnu.cpp",
        ),
    ),
    ComponentSpec(
        name="gpu-kmd",
        kind="kernel",
        description="Adreno 825 KMD (GMU/HFI, SMMU, NativeAdrenoPool, scanout bridge)",
        output_name="libtb376fc_gpu_kmd.a",
        sources=(
            "drivers/gpu/kmd/NativeAdrenoPool.cpp",
            "drivers/gpu/kmd/Tb376fcAdreno825Core.cpp",
            "drivers/gpu/kmd/Tb376fcAdreno825GmuHfi.cpp",
            "drivers/gpu/kmd/Tb376fcAdreno825Ops.cpp",
            "drivers/gpu/kmd/Tb376fcAdreno825ScanoutBridge.cpp",
            "drivers/gpu/kmd/Tb376fcAdreno825Service.cpp",
            "drivers/gpu/kmd/Tb376fcAdreno825ZapScanout.cpp",
            "drivers/gpu/kmd/Tb376fcIoGpuProvider.cpp",
            "drivers/gpu/kmd/Tb376fcIoGpuRegistration.cpp",
        ),
    ),
    ComponentSpec(
        name="sensors",
        kind="kernel",
        description="QSH IMU/ALS/Hall sensors, haptics, and network stack UserClient",
        output_name="libtb376fc_sensors.a",
        sources=(
            "drivers/sensors/imu/Tb376fcImu.cpp",
            "drivers/sensors/sensors/Tb376fcNetworkStackUserClient.cpp",
            "drivers/sensors/sensors/Tb376fcSensorsAndPeripherals.cpp",
        ),
    ),
    ComponentSpec(
        name="input",
        kind="kernel",
        description="SPMI power/volume keys and Novatek SPI touch/stylus drivers",
        output_name="libtb376fc_input.a",
        sources=(
            "drivers/input/keys/Tb376fcSpmiKeys.cpp",
            "drivers/input/touch/Tb376fcNovatekTouch.cpp",
        ),
    ),
    ComponentSpec(
        name="camera-ext",
        kind="userspace",
        description="Userspace CMIOExtension daemon (Tb376fcCameraExtension) and H6ISP capture shim",
        output_name="camera-ext",
        sources=(
            "drivers/camera/extension/Tb376fcCameraIsp.cpp",
            "drivers/camera/extension/Tb376fcCameraIpcClient.cpp",
            "drivers/camera/extension/Tb376fcCameraDiagCore.cpp",
            "drivers/camera/extension/Tb376fcCameraMetalIsp.mm",
            "drivers/camera/extension/Tb376fcCameraExtension.mm",
            "drivers/camera/h6isp-shim/Tb376fcH6IspShim.m",
        ),
    ),
    ComponentSpec(
        name="gpu-metal-shim",
        kind="userspace",
        description="Userspace iPadOS 27 NativeAdrenoMetal ObjC++ adaptation shim archive",
        output_name="libtb376fc_gpu_metal_shim.a",
        sources=("drivers/gpu/metal/Tb376fcIos27MetalShim.mm",),
    ),
    ComponentSpec(
        name="vpu-vt",
        kind="userspace",
        description="Userspace VideoToolbox H.264/HEVC hardware decoder plugin and vpu_vt_probe CLI",
        output_name="vpu-vt",
        sources=(
            "drivers/power/Tb376fcVpuFmt.cpp",
            "drivers/video/vt/Tb376fcVpuIpcClient.cpp",
            "drivers/video/vt/Tb376fcVpuVtCore.cpp",
            "drivers/video/vt/Tb376fcVpuVtPlugin.mm",
            "drivers/video/vt/vpu_vt_probe.mm",
        ),
    ),
    ComponentSpec(
        name="bt-userspace",
        kind="userspace",
        description="Userspace WCN7750 BlueTool XPC and CLI helper",
        output_name="bt-userspace",
        sources=(
            "drivers/connectivity/bt/userspace/BlueTool.c",
        ),
    ),
)

COMPONENT_MAP: dict[str, ComponentSpec] = {c.name: c for c in COMPONENTS}

GROUP_ALIASES: dict[str, tuple[str, ...]] = {
    "all": tuple(c.name for c in COMPONENTS),
    "kernel": tuple(c.name for c in COMPONENTS if c.kind == "kernel"),
    "userspace": tuple(c.name for c in COMPONENTS if c.kind == "userspace"),
    "connectivity": (
        "connectivity-wifi",
        "connectivity-bt",
        "connectivity-usb",
        "connectivity-sdcard",
    ),
    "display": ("display-dpu", "display-dp"),
    "camera": ("camera-kernel", "camera-ext"),
    "gpu": ("gpu-kmd", "gpu-metal-shim"),
    "video": ("power", "vpu-vt"),
    "bt": ("connectivity-bt", "bt-userspace"),
}


@dataclass(frozen=True)
class Toolchain:
    clang: Path
    clangxx: Path
    ar: Path
    ranlib: Path
    nm: Path
    otool: Path
    ld64: Path
    strip: Path
    llvm_objcopy: Path
    llvm_objdump: Path
    ld64_lld: Path | None
    clt_bin: Path


@dataclass(frozen=True)
class XnuContext:
    unixnu_root: Path
    tree_root: Path
    xnu_obj_dir: Path
    cxx_flags: tuple[str, ...]
    cxx_cwd: Path
    c_flags: tuple[str, ...]
    c_cwd: Path
    osfmk_c_flags: tuple[str, ...]
    osfmk_c_cwd: Path
    cxx_unixnu_includes: tuple[str, ...]
    c_unixnu_includes: tuple[str, ...]


@dataclass(frozen=True)
class SdkContext:
    sdk_src: Path
    sdk_ld64: Path
    darwin_rt: Path


class BuildError(RuntimeError):
    """Raised when a build step or mandatory safety gate fails."""


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def run_cmd(
    cmd: Sequence[object],
    *,
    cwd: Path | None = None,
    env: dict[str, str] | None = None,
    verbose: bool = False,
) -> str:
    argv = [str(x) for x in cmd]
    if verbose:
        print(f"  $ {' '.join(argv[:10])}{' ...' if len(argv) > 10 else ''}", flush=True)
    res = subprocess.run(
        argv,
        cwd=str(cwd) if cwd else None,
        env=env,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=300,
    )
    if res.returncode != 0:
        tail = res.stdout[-4000:] if res.stdout else "(no output)"
        raise BuildError(
            f"Command failed (exit {res.returncode}): {' '.join(argv[:8])}\n{tail}"
        )
    return res.stdout


def deterministic_env(clt_bin: Path) -> dict[str, str]:
    env = dict(os.environ)
    path_prefix = str(clt_bin)
    existing = env.get("PATH", "")
    env["PATH"] = f"{path_prefix}:{existing}" if existing else path_prefix
    env["ZERO_AR_DATE"] = "1"
    env["LC_ALL"] = "C"
    env["TZ"] = "UTC"
    return env


def resolve_tool(
    name: str,
    search_dirs: Sequence[Path],
    *,
    required: bool = True,
) -> Path | None:
    for d in search_dirs:
        cand = d / name
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand
    found = shutil.which(name)
    if found:
        return Path(found)
    if required:
        searched = ", ".join(str(d) for d in search_dirs)
        raise BuildError(f"Required tool '{name}' not found (checked {searched}, PATH)")
    return None


def discover_toolchain(llvm_bin_arg: str | None, clt_bin_arg: str | None) -> Toolchain:
    llvm_env = os.environ.get("UNIXNU_LLVM_BIN", "").strip()
    clt_env = os.environ.get("UNIXNU_CLT_BIN", "").strip()
    llvm_bin = Path(llvm_bin_arg or llvm_env or str(DEFAULT_LLVM_BIN))
    clt_bin = Path(clt_bin_arg or clt_env or str(DEFAULT_CLT_BIN))

    clang = resolve_tool("clang", [llvm_bin])
    clangxx = resolve_tool("clang++", [llvm_bin])
    ar = resolve_tool("ar", [clt_bin])
    ranlib = resolve_tool("ranlib", [clt_bin])
    nm = resolve_tool("nm", [clt_bin, llvm_bin])
    otool = resolve_tool("otool", [clt_bin])
    ld64 = resolve_tool("ld", [clt_bin])
    strip = resolve_tool("strip", [clt_bin])
    llvm_objcopy = resolve_tool("llvm-objcopy", [llvm_bin, Path("/usr/bin")])
    llvm_objdump = resolve_tool("llvm-objdump", [llvm_bin, Path("/usr/bin")])
    ld64_lld = resolve_tool("ld64.lld", [llvm_bin, Path("/usr/bin")], required=False)

    assert clang and clangxx and ar and ranlib and nm and otool and ld64 and strip
    assert llvm_objcopy and llvm_objdump
    return Toolchain(
        clang=clang,
        clangxx=clangxx,
        ar=ar,
        ranlib=ranlib,
        nm=nm,
        otool=otool,
        ld64=ld64,
        strip=strip,
        llvm_objcopy=llvm_objcopy,
        llvm_objdump=llvm_objdump,
        ld64_lld=ld64_lld,
        clt_bin=clt_bin,
    )


def _parse_xnu_recipe(json_path: Path) -> tuple[tuple[str, ...], Path]:
    raw = json_path.read_text(encoding="utf-8").strip().rstrip(",")
    rec = json.loads(raw)
    args: list[str] = rec["arguments"]
    src_file = rec["file"]
    cleaned: list[str] = []
    i = 0
    while i < len(args):
        tok = args[i]
        if i == 0 or tok == src_file:
            i += 1
            continue
        if tok in ("-o", "-MF", "-MJ"):
            i += 2
            continue
        if tok == "-Xclang" and i + 1 < len(args) and args[i + 1].startswith("-W"):
            i += 2
            continue
        if tok == "-I" and i + 1 < len(args):
            cleaned.extend(["-isystem", args[i + 1]])
            i += 2
            continue
        if tok.startswith("-I") and len(tok) > 2:
            cleaned.extend(["-isystem", tok[2:]])
            i += 1
            continue
        if (
            tok.startswith("-W")
            or tok in ("-MD", "-MP", "-g")
            or tok.startswith("-fstack-protector")
            or tok.startswith("-fsanitize")
        ):
            i += 1
            continue
        cleaned.append(tok)
        i += 1
    return tuple(cleaned), Path(rec["directory"])


def discover_xnu_context(unixnu_root: Path, xnu_obj_override: Path | None) -> XnuContext:
    if not unixnu_root.is_dir():
        raise BuildError(f"--unixnu-root directory does not exist: {unixnu_root}")

    if xnu_obj_override is not None:
        cpo_json = xnu_obj_override / "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json"
        if not cpo_json.is_file():
            raise BuildError(f"IOPlatformExpert.cpo.json not found under --xnu-obj-dir: {xnu_obj_override}")
        xnu_obj_dir = xnu_obj_override.resolve()
    else:
        candidates = sorted(
            (unixnu_root / "out").glob(
                "**/build/xnu/ios-obj/DEVELOPMENT_ARM64_*/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json"
            )
        )
        if not candidates:
            raise BuildError(
                f"Could not locate built XNU compile_commands fragments under {unixnu_root / 'out'}. "
                "Build XNU in your UniXNU checkout first or pass --xnu-obj-dir."
            )
        # Prefer a tb376fc device build tree if multiple device outputs exist.
        tb_cands = [p for p in candidates if "tb376fc" in p.parts]
        cpo_json = tb_cands[0] if tb_cands else candidates[0]
        xnu_obj_dir = cpo_json.parents[2].resolve()

    # Expected tree layout: <tree>/build/xnu/ios-obj/DEVELOPMENT_ARM64_*
    if len(xnu_obj_dir.parents) <= 3:
        raise BuildError(
            f"Unexpected --xnu-obj-dir layout ({xnu_obj_dir}); "
            "expected <tree>/build/xnu/ios-obj/DEVELOPMENT_ARM64_*"
        )
    tree_root = xnu_obj_dir.parents[3]
    bsd_jsons = sorted((xnu_obj_dir / "bsd/DEVELOPMENT").glob("*.o.json"))
    if not bsd_jsons:
        raise BuildError(f"No BSD C .o.json compile record found under {xnu_obj_dir / 'bsd/DEVELOPMENT'}")
    c_json = bsd_jsons[0]
    osfmk_json = xnu_obj_dir / "osfmk/DEVELOPMENT/startup.o.json"
    if not osfmk_json.is_file():
        osfmk_jsons = sorted((xnu_obj_dir / "osfmk/DEVELOPMENT").glob("*.o.json"))
        if not osfmk_jsons:
            raise BuildError(f"No OSFMK C .o.json compile record found under {xnu_obj_dir / 'osfmk/DEVELOPMENT'}")
        osfmk_json = osfmk_jsons[0]

    cxx_flags, cxx_cwd = _parse_xnu_recipe(cpo_json)
    c_flags, c_cwd = _parse_xnu_recipe(c_json)
    osfmk_c_flags, osfmk_c_cwd = _parse_xnu_recipe(osfmk_json)

    gop_override = os.environ.get("UNIXNU_GOP_INCLUDE_DIR", "").strip()
    extra_gop = [Path(gop_override)] if gop_override else []
    cxx_inc_dirs = [
        tree_root / ".cache/xnu-work/osfmk",
        tree_root / "build/storage-abi/include",
        *extra_gop,
        unixnu_root / "drivers/Adreno740",
        unixnu_root / "drivers/AdrenoMetal",
        unixnu_root / "drivers/GopFramebuffer",
        unixnu_root / "drivers/QcomGeniSpi",
    ]
    c_inc_dirs = [
        tree_root / ".cache/xnu-work/osfmk",
        tree_root / "build/storage-abi/include",
        *extra_gop,
        unixnu_root / "drivers/Adreno740",
        unixnu_root / "drivers/GopFramebuffer",
    ]

    cxx_unixnu_includes: list[str] = []
    for d in cxx_inc_dirs:
        if d.is_dir():
            cxx_unixnu_includes.extend(["-isystem", str(d)])

    c_unixnu_includes: list[str] = []
    for d in c_inc_dirs:
        if d.is_dir():
            c_unixnu_includes.extend(["-isystem", str(d)])

    return XnuContext(
        unixnu_root=unixnu_root.resolve(),
        tree_root=tree_root.resolve(),
        xnu_obj_dir=xnu_obj_dir,
        cxx_flags=cxx_flags,
        cxx_cwd=cxx_cwd,
        c_flags=c_flags,
        c_cwd=c_cwd,
        osfmk_c_flags=osfmk_c_flags,
        osfmk_c_cwd=osfmk_c_cwd,
        cxx_unixnu_includes=tuple(cxx_unixnu_includes),
        c_unixnu_includes=tuple(c_unixnu_includes),
    )


def discover_sdk_context(
    sdk_root_arg: str | None,
    unixnu_root: Path | None,
) -> SdkContext:
    candidates: list[Path] = []
    raw = sdk_root_arg or os.environ.get("IPHONEOS_SDK_ROOT", "").strip()
    if raw:
        candidates.append(Path(raw))
    if unixnu_root is not None:
        for base in (unixnu_root.parent / "sdks", unixnu_root / "sdks"):
            if base.is_dir():
                for child in sorted(base.glob("iphoneos-*"), reverse=True):
                    candidates.append(child)

    for cand in candidates:
        c = cand.resolve()
        # Accept either the container directory (holding iPhoneOS.sdk + iPhoneOS-ld64.sdk + darwin)
        # or a direct path to iPhoneOS.sdk / iPhoneOS-ld64.sdk whose parent holds the sibling dirs.
        if (c / "iPhoneOS.sdk").is_dir() and (c / "iPhoneOS-ld64.sdk").is_dir():
            return SdkContext(
                sdk_src=c / "iPhoneOS.sdk",
                sdk_ld64=c / "iPhoneOS-ld64.sdk",
                darwin_rt=c / "darwin",
            )
        parent = c.parent
        if (parent / "iPhoneOS.sdk").is_dir() and (parent / "iPhoneOS-ld64.sdk").is_dir():
            return SdkContext(
                sdk_src=parent / "iPhoneOS.sdk",
                sdk_ld64=parent / "iPhoneOS-ld64.sdk",
                darwin_rt=parent / "darwin",
            )

    raise BuildError(
        "iOS SDK root not found for userspace camera-ext build. "
        "Pass --sdk-root <dir-containing-iPhoneOS.sdk-and-iPhoneOS-ld64.sdk> "
        "or set IPHONEOS_SDK_ROOT."
    )


def _strip_mod_init_and_globalize(
    obj_path: Path,
    tc: Toolchain,
    env: dict[str, str],
    verbose: bool,
) -> tuple[bool, list[str]]:
    ot = run_cmd([tc.otool, "-l", obj_path], env=env)
    has_mod_init = "__mod_init_func" in ot
    has_mod_term = "__mod_term_func" in ot
    if not has_mod_init and not has_mod_term:
        return False, []

    nm_out = run_cmd([tc.nm, obj_path], env=env)
    globalize_syms: list[str] = []
    for ln in nm_out.splitlines():
        parts = ln.split()
        # Only globalize defined local text constructors ('t'), never undefined ('U') refs.
        if len(parts) >= 3 and parts[1] == "t" and parts[2].startswith("__GLOBAL__sub_I_"):
            globalize_syms.append(parts[2])
    globalize_syms = sorted(set(globalize_syms))

    oc_cmd: list[object] = [
        tc.llvm_objcopy,
        "--remove-section=__DATA,__mod_init_func",
        "--remove-section=__DATA_CONST,__mod_init_func",
        "--remove-section=__DATA,__mod_term_func",
        "--remove-section=__DATA_CONST,__mod_term_func",
    ]
    for sym in globalize_syms:
        oc_cmd.append(f"--globalize-symbol={sym}")
    oc_cmd.extend([obj_path, obj_path])
    run_cmd(oc_cmd, env=env, verbose=verbose)

    ot_after = run_cmd([tc.otool, "-l", obj_path], env=env)
    if "__mod_init_func" in ot_after or "__mod_term_func" in ot_after:
        raise BuildError(f"Failed to strip __mod_init_func/__mod_term_func from {obj_path.name}")
    return True, globalize_syms


def audit_kernel_object(
    src_rel: str,
    obj_path: Path,
    tc: Toolchain,
    env: dict[str, str],
    verbose: bool,
) -> ObjectAudit:
    stripped_mod_init, globalized = _strip_mod_init_and_globalize(obj_path, tc, env, verbose)

    # 1. Verify zero stack-protector undefined symbols.
    nm_u = run_cmd([tc.nm, "-j", "-u", obj_path], env=env)
    bad_stk = sorted(s.strip() for s in nm_u.splitlines() if s.strip() in STACK_CHK_FORBIDDEN)
    if bad_stk:
        raise BuildError(f"Kernel safety gate FAIL ({src_rel}): stack-protector undefs {bad_stk}")

    # 2. Disassembly audit: 0 FP/SIMD instructions and 0 dc zva instructions.
    dis = run_cmd([tc.llvm_objdump, "-d", "--no-show-raw-insn", obj_path], env=env)
    insns = 0
    bad_fp: list[str] = []
    bad_dczva: list[str] = []
    for ln in dis.splitlines():
        m = INSN_LINE_RE.match(ln)
        if not m:
            continue
        insns += 1
        ins = m.group(1).strip()
        if DC_ZVA_RE.search(ins):
            bad_dczva.append(ins)
        cleaned = re.sub(r"0x[0-9a-fA-F]+|<[^>]*>|//.*$", "", ins)
        toks = cleaned.split()
        op = toks[0].lower() if toks else ""
        operands = cleaned[len(op) :]
        if FP_OP_RE.match(op) or FP_REG_RE.search(operands):
            bad_fp.append(ins)

    if bad_fp:
        raise BuildError(
            f"Kernel safety gate FAIL ({src_rel}): {len(bad_fp)} FP/SIMD insn(s), e.g. {bad_fp[:3]}"
        )
    if bad_dczva:
        raise BuildError(
            f"Kernel safety gate FAIL ({src_rel}): {len(bad_dczva)} `dc zva` insn(s), e.g. {bad_dczva[:3]}"
        )

    return ObjectAudit(
        source=src_rel,
        obj_name=obj_path.name,
        insns=insns,
        stripped_mod_init=stripped_mod_init,
        globalized_ctors=globalized,
    )


def build_kernel_component(
    comp: ComponentSpec,
    out_dir: Path,
    stage_dir: Path,
    tc: Toolchain,
    xnu: XnuContext,
    hid_abi_dir: Path | None,
    ufs_trust_anchors: Path | None,
    jobs: int,
    verbose: bool,
) -> ComponentResult:
    t0 = time.monotonic()
    env = deterministic_env(tc.clt_bin)

    repo_includes: list[str] = []
    for sub in DRIVER_INCLUDE_SUBDIRS:
        repo_includes.extend(["-I", str(REPO_ROOT / sub)])

    extra_hid: list[str] = []
    hid_prefix_maps: list[str] = []
    if hid_abi_dir is not None:
        hid_resolved = hid_abi_dir.resolve()
        extra_hid = ["-DTB376FC_WITH_ORIGINAL_HID_ABI=1", "-isystem", str(hid_resolved)]
        hid_prefix_maps = [
            f"-ffile-prefix-map={hid_resolved}=abi",
            f"-fdebug-prefix-map={hid_resolved}=abi",
        ]

    if ufs_trust_anchors is not None and comp.name == "storage":
        ta_dir = stage_dir / "ufs_trust_anchors"
        ta_dir.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ufs_trust_anchors, ta_dir / "Tb376fcUfsTrustAnchorsOverride.inc")
        extra_hid.extend(["-DTB376FC_UFS_TRUST_ANCHORS_OVERRIDE=1", "-I", str(ta_dir)])
        hid_prefix_maps.extend([
            f"-ffile-prefix-map={ta_dir}=ufs_ta",
            f"-fdebug-prefix-map={ta_dir}=ufs_ta",
        ])

    prefix_maps = [
        f"-ffile-prefix-map={REPO_ROOT}=.",
        f"-fdebug-prefix-map={REPO_ROOT}=.",
        f"-ffile-prefix-map={xnu.unixnu_root}=unixnu",
        f"-fdebug-prefix-map={xnu.unixnu_root}=unixnu",
        *hid_prefix_maps,
        "-fdebug-compilation-dir=.",
    ]

    comp_stage = stage_dir / comp.name
    comp_stage.mkdir(parents=True, exist_ok=True)

    def compile_one(src_rel: str) -> tuple[Path, ObjectAudit]:
        src_path = REPO_ROOT / src_rel
        if not src_path.is_file():
            raise BuildError(f"Missing source file for component '{comp.name}': {src_rel}")
        obj_path = comp_stage / f"{src_path.stem}.o"
        defines = [f"-D{d}" for d in comp.extra_defines]
        if src_path.name == "Tb376fcVerifiedMemory.c":
            defines.append("-DMACH_KERNEL_PRIVATE=1")
        if src_path.suffix == ".S":
            cmd: list[object] = [
                tc.clang,
                f"--target={TARGET_TRIPLE}",
                "-c",
                src_path,
                "-o",
                obj_path,
            ]
            cwd = REPO_ROOT
        elif src_path.suffix == ".c":
            use_osfmk = src_path.name == "Tb376fcVerifiedMemory.c"
            base_c_flags = xnu.osfmk_c_flags if use_osfmk else xnu.c_flags
            cmd = [
                tc.clang,
                *base_c_flags,
                *KERNEL_SAFETY_FLAGS,
                *prefix_maps,
                *defines,
                *comp.extra_flags,
                *repo_includes,
                *xnu.c_unixnu_includes,
                *extra_hid,
                "-c",
                src_path,
                "-o",
                obj_path,
            ]
            cwd = xnu.osfmk_c_cwd if use_osfmk else xnu.c_cwd
        else:
            cmd = [
                tc.clang,
                *xnu.cxx_flags,
                *KERNEL_SAFETY_FLAGS,
                *prefix_maps,
                *defines,
                *comp.extra_flags,
                *repo_includes,
                *xnu.cxx_unixnu_includes,
                *extra_hid,
                "-c",
                src_path,
                "-o",
                obj_path,
            ]
            cwd = xnu.cxx_cwd

        run_cmd(cmd, cwd=cwd, env=env, verbose=verbose)
        audit = audit_kernel_object(src_rel, obj_path, tc, env, verbose)
        os.chmod(obj_path, 0o644)
        os.utime(obj_path, (0, 0))
        return obj_path, audit

    objs: list[Path] = []
    audits: list[ObjectAudit] = []
    max_w = max(1, min(jobs, len(comp.sources)))
    with ThreadPoolExecutor(max_workers=max_w) as ex:
        futures = [ex.submit(compile_one, src) for src in comp.sources]
        for fut in as_completed(futures):
            obj_p, aud = fut.result()
            objs.append(obj_p)
            audits.append(aud)

    # Sort deterministically by object basename before archiving.
    objs.sort(key=lambda p: p.name)
    audits.sort(key=lambda a: a.source)

    kernel_out_dir = out_dir / "kernel"
    kernel_out_dir.mkdir(parents=True, exist_ok=True)
    archive_path = kernel_out_dir / comp.output_name
    if archive_path.exists():
        archive_path.unlink()

    run_cmd([tc.ar, "rcs", archive_path, *objs], env=env, verbose=verbose)
    run_cmd([tc.ranlib, archive_path], env=env, verbose=verbose)

    # Final archive-level __mod_init_func / __mod_term_func verification.
    ot_ar = run_cmd([tc.otool, "-l", archive_path], env=env)
    if "__mod_init_func" in ot_ar or "__mod_term_func" in ot_ar:
        raise BuildError(f"Archive safety gate FAIL ({archive_path.name}): __mod_init_func present")

    # Write-combining builtin safety gate on WC-sensitive kernel archives (matches tools/pack.py).
    if comp.name in WC_AUDITED_COMPONENTS:
        nm_u_ar = {
            ln.strip()
            for ln in run_cmd([tc.nm, "-j", "-u", archive_path], env=env).splitlines()
            if ln.strip() and not ln.strip().endswith(":")
        }
        bad_wc = sorted(nm_u_ar & WC_FORBIDDEN_BUILTINS)
        if bad_wc:
            raise BuildError(
                f"Archive safety gate FAIL ({archive_path.name}): WC-unsafe builtin import(s) {bad_wc}"
            )

    rel = str(archive_path.relative_to(out_dir))
    rec = ArtifactRecord(
        rel_path=rel,
        size_bytes=archive_path.stat().st_size,
        sha256=sha256_file(archive_path),
    )
    all_ctors = sorted({sym for a in audits for sym in a.globalized_ctors})
    return ComponentResult(
        name=comp.name,
        kind=comp.kind,
        elapsed_s=time.monotonic() - t0,
        artifacts=[rec],
        tu_count=len(audits),
        total_insns=sum(a.insns for a in audits),
        stripped_mod_init_tus=sum(1 for a in audits if a.stripped_mod_init),
        globalized_ctors=all_ctors,
    )


def _parse_tbd_v4(tbd_path: Path) -> tuple[str, str, str, list[str], list[str]]:
    """Minimal pure-stdlib parser for Apple TBD v4 framework stubs (e.g., CoreMediaIO.tbd)."""
    text = tbd_path.read_text(encoding="utf-8")

    def _scalar(key: str, default: str) -> str:
        m = re.search(rf"(?m)^{re.escape(key)}:\s*['\"]?([^'\"\r\n]+)['\"]?\s*$", text)
        return m.group(1).strip() if m else default

    def _bracket_list(key: str) -> list[str]:
        items: list[str] = []
        for m in re.finditer(rf"(?s)\b{re.escape(key)}:\s*\[(.*?)\]", text):
            for tok in m.group(1).split(","):
                s = tok.strip().strip("'\"")
                if s:
                    items.append(s)
        return items

    install_name = _scalar("install-name", "/System/Library/Frameworks/CoreMediaIO.framework/CoreMediaIO")
    cur_ver = _scalar("current-version", "1.0.0")
    compat_ver = _scalar("compatibility-version", "1.0.0")

    syms: list[str] = _bracket_list("symbols")
    for cls in _bracket_list("objc-classes"):
        syms.append(f"_OBJC_CLASS_$_{cls}")
        syms.append(f"_OBJC_METACLASS_$_{cls}")
    weak_syms: list[str] = _bracket_list("weak-symbols")

    return install_name, cur_ver, compat_ver, sorted(set(syms)), sorted(set(weak_syms))


def _materialize_coremediaio_stub(
    stage_dir: Path,
    tc: Toolchain,
    sdk: SdkContext,
    env: dict[str, str],
    verbose: bool,
) -> Path:
    tbd_path = sdk.sdk_src / "System/Library/Frameworks/CoreMediaIO.framework/CoreMediaIO.tbd"
    if not tbd_path.is_file():
        raise BuildError(f"Missing CoreMediaIO.tbd in SDK: {tbd_path}")

    install_name, cur_ver, compat_ver, syms, weak_syms = _parse_tbd_v4(tbd_path)
    fw_root = stage_dir / "frameworks"
    out_dylib = fw_root / "CoreMediaIO.framework/CoreMediaIO"
    out_dylib.parent.mkdir(parents=True, exist_ok=True)

    data_prefixes = (
        "_OBJC_",
        "_kCMIO",
        "_CMIOExtensionProperty",
        "_CMIOExtensionInfoDictionaryKey",
        "_CMIOExtensionMachServiceNameKey",
        "_CMIOExtensionDevicesChangedNotification",
    )
    func_overrides = (
        "_CMIOExtensionPropertyAddressFromProperty",
        "_CMIOExtensionPropertyForPropertyAddressInDictionary",
        "_CMIOExtensionPropertyForPropertyAddressInSet",
        "_CMIOExtensionPropertyFromControl",
        "_CMIOExtensionPropertyFromFeatureControl",
        "_CMIOExtensionPropertyFromPropertyAddress",
        "_CMIOExtensionPropertyIs4CC",
    )

    text_lines = [".section __TEXT,__text,regular,pure_instructions", ".p2align 2"]
    data_lines = [".section __DATA,__data", ".p2align 3"]
    for s in syms:
        esc = s.replace("\\", "\\\\").replace('"', '\\"')
        is_data = s.startswith(data_prefixes) and not s.startswith(func_overrides)
        if is_data:
            data_lines.append(f'.globl "{esc}"')
            data_lines.append(f'"{esc}": .quad 0')
        else:
            text_lines.append(f'.globl "{esc}"')
            text_lines.append(f'"{esc}": nop')
    for s in weak_syms:
        esc = s.replace("\\", "\\\\").replace('"', '\\"')
        text_lines.append(f'.globl "{esc}"')
        text_lines.append(f'.weak_definition "{esc}"')
        text_lines.append(f'"{esc}": nop')
    text_lines.extend(data_lines)
    text_lines.append("")

    asm_path = stage_dir / "CoreMediaIO_stub.s"
    obj_path = stage_dir / "CoreMediaIO_stub.o"
    asm_path.write_text("\n".join(text_lines), encoding="utf-8")

    run_cmd([tc.clang, "-target", TARGET_TRIPLE, "-c", asm_path, "-o", obj_path], env=env, verbose=verbose)
    if tc.ld64_lld is not None:
        run_cmd(
            [
                tc.ld64_lld,
                "-dylib",
                "-arch",
                "arm64e",
                "-platform_version",
                "ios",
                "27.0",
                "26.2",
                "-syslibroot",
                sdk.sdk_ld64,
                "-install_name",
                install_name,
                "-current_version",
                cur_ver,
                "-compatibility_version",
                compat_ver,
                "-o",
                out_dylib,
                obj_path,
            ],
            env=env,
            verbose=verbose,
        )
        # Stamp CPU_SUBTYPE_ARM64E | CPU_SUBTYPE_PTRAUTH_ABI (0x80000002) for ld64 compatibility.
        raw = bytearray(out_dylib.read_bytes())
        if raw[0:4] != b"\xcf\xfa\xed\xfe":
            raise BuildError("CoreMediaIO stub is not a 64-bit Mach-O binary")
        raw[8:12] = (0x80000002).to_bytes(4, "little")
        out_dylib.write_bytes(bytes(raw))
    else:
        run_cmd(
            [
                tc.ld64,
                "-dylib",
                "-arch",
                "arm64e",
                "-platform_version",
                "ios",
                "27.0",
                "26.2",
                "-syslibroot",
                sdk.sdk_ld64,
                "-install_name",
                install_name,
                "-current_version",
                cur_ver,
                "-compatibility_version",
                compat_ver,
                "-o",
                out_dylib,
                obj_path,
            ],
            env=env,
            verbose=verbose,
        )

    return fw_root


def build_camera_ext_component(
    comp: ComponentSpec,
    out_dir: Path,
    stage_dir: Path,
    tc: Toolchain,
    sdk: SdkContext,
    verbose: bool,
) -> ComponentResult:
    t0 = time.monotonic()
    env = deterministic_env(tc.clt_bin)

    ext_dir = REPO_ROOT / "drivers/camera/extension"
    shim_dir = REPO_ROOT / "drivers/camera/h6isp-shim"
    cam_kernel_dir = REPO_ROOT / "drivers/camera/kernel"
    info_plist = ext_dir / "Info.plist"
    if not info_plist.is_file():
        raise BuildError(f"Missing Info.plist for camera-ext: {info_plist}")

    comp_stage = stage_dir / comp.name
    comp_stage.mkdir(parents=True, exist_ok=True)
    fw_root = _materialize_coremediaio_stub(comp_stage, tc, sdk, env, verbose)

    common_flags = [
        "-target",
        TARGET_TRIPLE,
        "-fptrauth-calls",
        "-fptrauth-intrinsics",
        "-isysroot",
        str(sdk.sdk_ld64),
        "-iframework",
        str(sdk.sdk_src / "System/Library/Frameworks"),
        "-Os",
        "-g0",
        "-fvisibility=hidden",
        "-fno-rtti",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wno-unused-command-line-argument",
        "-fstack-protector-strong",
        f"-ffile-prefix-map={REPO_ROOT}=.",
        f"-fdebug-prefix-map={REPO_ROOT}=.",
        "-fdebug-compilation-dir=.",
        "-I",
        str(cam_kernel_dir),
        "-I",
        str(ext_dir),
    ]

    obj_isp = comp_stage / "Tb376fcCameraIsp.o"
    obj_ipc = comp_stage / "Tb376fcCameraIpcClient.o"
    obj_diag = comp_stage / "Tb376fcCameraDiagCore.o"
    obj_mtl = comp_stage / "Tb376fcCameraMetalIsp.o"
    obj_ext = comp_stage / "Tb376fcCameraExtension.o"
    obj_h6 = comp_stage / "Tb376fcH6IspShim.o"

    run_cmd(
        [
            tc.clangxx,
            *common_flags,
            "-O3",
            "-std=c++17",
            "-fno-exceptions",
            "-c",
            ext_dir / "Tb376fcCameraIsp.cpp",
            "-o",
            obj_isp,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd(
        [
            tc.clangxx,
            *common_flags,
            "-std=c++17",
            "-fno-exceptions",
            "-c",
            ext_dir / "Tb376fcCameraIpcClient.cpp",
            "-o",
            obj_ipc,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd(
        [
            tc.clangxx,
            *common_flags,
            "-Oz",
            "-std=c++17",
            "-fno-exceptions",
            "-c",
            ext_dir / "Tb376fcCameraDiagCore.cpp",
            "-o",
            obj_diag,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd(
        [
            tc.clangxx,
            *common_flags,
            "-ObjC++",
            "-std=c++17",
            "-fobjc-arc",
            "-c",
            ext_dir / "Tb376fcCameraMetalIsp.mm",
            "-o",
            obj_mtl,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd(
        [
            tc.clangxx,
            *common_flags,
            "-ObjC++",
            "-std=c++17",
            "-fobjc-arc",
            "-c",
            ext_dir / "Tb376fcCameraExtension.mm",
            "-o",
            obj_ext,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd(
        [
            tc.clang,
            "-target",
            TARGET_TRIPLE,
            "-fptrauth-calls",
            "-fptrauth-intrinsics",
            "-isysroot",
            str(sdk.sdk_ld64),
            "-Oz",
            "-g0",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-x",
            "objective-c",
            "-std=c11",
            "-fno-objc-arc",
            "-fvisibility=hidden",
            f"-ffile-prefix-map={REPO_ROOT}=.",
            f"-fdebug-prefix-map={REPO_ROOT}=.",
            "-fdebug-compilation-dir=.",
            "-I",
            str(shim_dir),
            "-c",
            shim_dir / "Tb376fcH6IspShim.m",
            "-o",
            obj_h6,
        ],
        env=env,
        verbose=verbose,
    )

    ext_out_dir = out_dir / comp.output_name
    ext_out_dir.mkdir(parents=True, exist_ok=True)

    ext_bin = ext_out_dir / "Tb376fcCameraExtension"
    run_cmd(
        [
            tc.clangxx,
            "-target",
            TARGET_TRIPLE,
            "-isysroot",
            str(sdk.sdk_ld64),
            f"-F{fw_root}",
            obj_isp,
            obj_ipc,
            obj_diag,
            obj_mtl,
            obj_ext,
            f"--ld-path={tc.ld64}",
            "-Wl,-pie",
            "-Wl,-dead_strip",
            "-Wl,-platform_version,ios,27.0,26.2",
            "-Wl,-fixup_chains",
            "-Wl,-headerpad,0x400",
            "-Wl,-sectcreate,__TEXT,__info_plist," + str(info_plist),
            f"-L{sdk.darwin_rt}",
            "-lclang_rt.ios",
            "-framework",
            "CoreMediaIO",
            "-framework",
            "CoreMedia",
            "-framework",
            "CoreVideo",
            "-framework",
            "IOSurface",
            "-framework",
            "Metal",
            "-framework",
            "Foundation",
            "-framework",
            "IOKit",
            "-framework",
            "CoreFoundation",
            "-o",
            ext_bin,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd([tc.strip, "-x", ext_bin], env=env, verbose=verbose)
    ext_bin.chmod(0o755)

    h6_bin = ext_out_dir / "H6ISP.mediacapture"
    run_cmd(
        [
            tc.clang,
            "-target",
            TARGET_TRIPLE,
            "-isysroot",
            str(sdk.sdk_ld64),
            obj_h6,
            f"--ld-path={tc.ld64}",
            "-dynamiclib",
            f"-Wl,-install_name,{H6ISP_INSTALL_NAME}",
            "-Wl,-dead_strip",
            "-Wl,-platform_version,ios,27.0,26.2",
            "-Wl,-fixup_chains",
            "-Wl,-headerpad,0x400",
            f"-L{sdk.darwin_rt}",
            "-lclang_rt.ios",
            "-lobjc",
            "-o",
            h6_bin,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd([tc.strip, "-x", h6_bin], env=env, verbose=verbose)
    h6_bin.chmod(0o755)

    # Sanity-check Mach-O 64-bit little-endian headers on both binaries.
    artifacts: list[ArtifactRecord] = []
    for bin_path in (ext_bin, h6_bin):
        hdr = bin_path.read_bytes()[:12]
        if len(hdr) < 12 or hdr[:4] != b"\xcf\xfa\xed\xfe":
            raise BuildError(f"Output binary is not 64-bit Mach-O: {bin_path.name}")
        artifacts.append(
            ArtifactRecord(
                rel_path=str(bin_path.relative_to(out_dir)),
                size_bytes=bin_path.stat().st_size,
                sha256=sha256_file(bin_path),
            )
        )

    return ComponentResult(
        name=comp.name,
        kind=comp.kind,
        elapsed_s=time.monotonic() - t0,
        artifacts=artifacts,
        tu_count=len(comp.sources),
    )


def _materialize_videotoolbox_stub(
    stage_dir: Path,
    tc: Toolchain,
    sdk: SdkContext,
    env: dict[str, str],
    verbose: bool,
) -> Path:
    tbd_path = sdk.sdk_src / "System/Library/Frameworks/VideoToolbox.framework/VideoToolbox.tbd"
    if not tbd_path.is_file():
        raise BuildError(f"Missing VideoToolbox.tbd in SDK: {tbd_path}")

    install_name, cur_ver, compat_ver, syms, weak_syms = _parse_tbd_v4(tbd_path)
    fw_root = stage_dir / "frameworks"
    out_dylib = fw_root / "VideoToolbox.framework/VideoToolbox"
    out_dylib.parent.mkdir(parents=True, exist_ok=True)

    data_prefixes = ("_OBJC_", "_kVT", "_kCM")
    text_lines = [".section __TEXT,__text,regular,pure_instructions", ".p2align 2"]
    data_lines = [".section __DATA,__data", ".p2align 3"]
    for s in syms:
        esc = s.replace("\\", "\\\\").replace('"', '\\"')
        if s.startswith(data_prefixes):
            data_lines.append(f'.globl "{esc}"')
            data_lines.append(f'"{esc}": .quad 0')
        else:
            text_lines.append(f'.globl "{esc}"')
            text_lines.append(f'"{esc}": nop')
    for s in weak_syms:
        esc = s.replace("\\", "\\\\").replace('"', '\\"')
        text_lines.append(f'.globl "{esc}"')
        text_lines.append(f'.weak_definition "{esc}"')
        text_lines.append(f'"{esc}": nop')
    text_lines.extend(data_lines)
    text_lines.append("")

    asm_path = stage_dir / "VideoToolbox_stub.s"
    obj_path = stage_dir / "VideoToolbox_stub.o"
    asm_path.write_text("\n".join(text_lines), encoding="utf-8")

    run_cmd([tc.clang, "-target", TARGET_TRIPLE, "-c", asm_path, "-o", obj_path], env=env, verbose=verbose)
    linker = tc.ld64_lld if tc.ld64_lld is not None else tc.ld64
    run_cmd(
        [
            linker,
            "-dylib",
            "-arch",
            "arm64e",
            "-platform_version",
            "ios",
            "27.0",
            "26.2",
            "-syslibroot",
            sdk.sdk_ld64,
            "-install_name",
            install_name,
            "-current_version",
            cur_ver,
            "-compatibility_version",
            compat_ver,
            "-o",
            out_dylib,
            obj_path,
        ],
        env=env,
        verbose=verbose,
    )
    if tc.ld64_lld is not None:
        raw = bytearray(out_dylib.read_bytes())
        if raw[0:4] != b"\xcf\xfa\xed\xfe":
            raise BuildError("VideoToolbox stub is not a 64-bit Mach-O binary")
        raw[8:12] = (0x80000002).to_bytes(4, "little")
        out_dylib.write_bytes(bytes(raw))

    return fw_root


def build_vpu_vt_component(
    comp: ComponentSpec,
    out_dir: Path,
    stage_dir: Path,
    tc: Toolchain,
    sdk: SdkContext,
    verbose: bool,
) -> ComponentResult:
    t0 = time.monotonic()
    env = deterministic_env(tc.clt_bin)

    vt_dir = REPO_ROOT / "drivers/video/vt"
    power_dir = REPO_ROOT / "drivers/power"
    info_plist = vt_dir / "Info.plist"
    if not info_plist.is_file():
        raise BuildError(f"Missing Info.plist for vpu-vt: {info_plist}")

    comp_stage = stage_dir / comp.name
    comp_stage.mkdir(parents=True, exist_ok=True)
    fw_root = _materialize_videotoolbox_stub(comp_stage, tc, sdk, env, verbose)

    common_flags = [
        "-target",
        TARGET_TRIPLE,
        "-fptrauth-calls",
        "-fptrauth-intrinsics",
        "-isysroot",
        str(sdk.sdk_ld64),
        "-iframework",
        str(sdk.sdk_src / "System/Library/Frameworks"),
        "-Os",
        "-g0",
        "-fvisibility=hidden",
        "-fno-rtti",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wno-unused-command-line-argument",
        "-fstack-protector-strong",
        f"-ffile-prefix-map={REPO_ROOT}=.",
        f"-fdebug-prefix-map={REPO_ROOT}=.",
        "-fdebug-compilation-dir=.",
        "-I",
        str(power_dir),
        "-I",
        str(vt_dir),
    ]

    obj_fmt = comp_stage / "Tb376fcVpuFmt.o"
    obj_ipc = comp_stage / "Tb376fcVpuIpcClient.o"
    obj_core = comp_stage / "Tb376fcVpuVtCore.o"
    obj_plugin = comp_stage / "Tb376fcVpuVtPlugin.o"
    obj_probe = comp_stage / "vpu_vt_probe.o"

    for src_p, out_o in (
        (power_dir / "Tb376fcVpuFmt.cpp", obj_fmt),
        (vt_dir / "Tb376fcVpuIpcClient.cpp", obj_ipc),
        (vt_dir / "Tb376fcVpuVtCore.cpp", obj_core),
    ):
        run_cmd(
            [tc.clangxx, *common_flags, "-std=c++17", "-fno-exceptions", "-c", src_p, "-o", out_o],
            env=env,
            verbose=verbose,
        )

    for src_p, out_o in (
        (vt_dir / "Tb376fcVpuVtPlugin.mm", obj_plugin),
        (vt_dir / "vpu_vt_probe.mm", obj_probe),
    ):
        run_cmd(
            [tc.clangxx, *common_flags, "-ObjC++", "-std=c++17", "-fobjc-arc", "-c", src_p, "-o", out_o],
            env=env,
            verbose=verbose,
        )

    vt_out_dir = out_dir / comp.output_name
    vt_out_dir.mkdir(parents=True, exist_ok=True)

    link_fws = [
        "-framework",
        "VideoToolbox",
        "-framework",
        "CoreMedia",
        "-framework",
        "CoreVideo",
        "-framework",
        "IOSurface",
        "-framework",
        "IOKit",
        "-framework",
        "CoreFoundation",
    ]

    plugin_bin = vt_out_dir / "H8.videodecoder"
    run_cmd(
        [
            tc.clangxx,
            "-target",
            TARGET_TRIPLE,
            "-isysroot",
            str(sdk.sdk_ld64),
            f"-F{fw_root}",
            obj_fmt,
            obj_ipc,
            obj_core,
            obj_plugin,
            f"--ld-path={tc.ld64}",
            "-dynamiclib",
            "-Wl,-install_name,/System/Library/VideoDecoders/H8.videodecoder",
            "-Wl,-dead_strip",
            "-Wl,-platform_version,ios,27.0,26.2",
            "-Wl,-fixup_chains",
            "-Wl,-headerpad,0x400",
            "-Wl,-sectcreate,__TEXT,__info_plist," + str(info_plist),
            f"-L{sdk.darwin_rt}",
            "-lclang_rt.ios",
            *link_fws,
            "-o",
            plugin_bin,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd([tc.strip, "-x", plugin_bin], env=env, verbose=verbose)
    plugin_bin.chmod(0o755)

    probe_bin = vt_out_dir / "vpu_vt_probe"
    run_cmd(
        [
            tc.clangxx,
            "-target",
            TARGET_TRIPLE,
            "-isysroot",
            str(sdk.sdk_ld64),
            f"-F{fw_root}",
            obj_fmt,
            obj_ipc,
            obj_core,
            obj_plugin,
            obj_probe,
            f"--ld-path={tc.ld64}",
            "-Wl,-pie",
            "-Wl,-dead_strip",
            "-Wl,-platform_version,ios,27.0,26.2",
            "-Wl,-fixup_chains",
            "-Wl,-headerpad,0x400",
            f"-L{sdk.darwin_rt}",
            "-lclang_rt.ios",
            *link_fws,
            "-o",
            probe_bin,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd([tc.strip, "-x", probe_bin], env=env, verbose=verbose)
    probe_bin.chmod(0o755)

    artifacts: list[ArtifactRecord] = []
    for bin_path in (plugin_bin, probe_bin):
        hdr = bin_path.read_bytes()[:12]
        if len(hdr) < 12 or hdr[:4] != b"\xcf\xfa\xed\xfe":
            raise BuildError(f"Output binary is not 64-bit Mach-O: {bin_path.name}")
        artifacts.append(
            ArtifactRecord(
                rel_path=str(bin_path.relative_to(out_dir)),
                size_bytes=bin_path.stat().st_size,
                sha256=sha256_file(bin_path),
            )
        )

    return ComponentResult(
        name=comp.name,
        kind=comp.kind,
        elapsed_s=time.monotonic() - t0,
        artifacts=artifacts,
        tu_count=len(comp.sources),
    )


def build_gpu_metal_shim_component(
    comp: ComponentSpec,
    out_dir: Path,
    stage_dir: Path,
    tc: Toolchain,
    sdk: SdkContext,
    verbose: bool,
) -> ComponentResult:
    t0 = time.monotonic()
    env = deterministic_env(tc.clt_bin)

    comp_stage = stage_dir / comp.name
    comp_stage.mkdir(parents=True, exist_ok=True)
    src_path = REPO_ROOT / comp.sources[0]
    if not src_path.is_file():
        raise BuildError(f"Missing Metal shim source: {src_path}")
    obj_path = comp_stage / f"{src_path.stem}.o"

    run_cmd(
        [
            tc.clangxx,
            "-target",
            TARGET_TRIPLE,
            "-fptrauth-calls",
            "-fptrauth-intrinsics",
            "-isysroot",
            str(sdk.sdk_ld64),
            "-iframework",
            str(sdk.sdk_src / "System/Library/Frameworks"),
            "-Os",
            "-g0",
            "-std=c++17",
            "-fobjc-arc",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-deprecated-declarations",
            "-Wno-unused-command-line-argument",
            "-Wno-unused-but-set-global",
            f"-ffile-prefix-map={REPO_ROOT}=.",
            f"-fdebug-prefix-map={REPO_ROOT}=.",
            "-fdebug-compilation-dir=.",
            "-x",
            "objective-c++",
            "-c",
            src_path,
            "-o",
            obj_path,
        ],
        env=env,
        verbose=verbose,
    )
    os.chmod(obj_path, 0o644)
    os.utime(obj_path, (0, 0))

    shim_out_dir = out_dir / "gpu-metal"
    shim_out_dir.mkdir(parents=True, exist_ok=True)
    archive_path = shim_out_dir / comp.output_name
    if archive_path.exists():
        archive_path.unlink()
    run_cmd([tc.ar, "rcs", archive_path, obj_path], env=env, verbose=verbose)
    run_cmd([tc.ranlib, archive_path], env=env, verbose=verbose)

    rec = ArtifactRecord(
        rel_path=str(archive_path.relative_to(out_dir)),
        size_bytes=archive_path.stat().st_size,
        sha256=sha256_file(archive_path),
    )
    return ComponentResult(
        name=comp.name,
        kind=comp.kind,
        elapsed_s=time.monotonic() - t0,
        artifacts=[rec],
        tu_count=len(comp.sources),
    )


def build_bt_userspace_component(
    comp: ComponentSpec,
    out_dir: Path,
    stage_dir: Path,
    tc: Toolchain,
    sdk: SdkContext,
    verbose: bool,
) -> ComponentResult:
    t0 = time.monotonic()
    env = deterministic_env(tc.clt_bin)

    src_path = REPO_ROOT / comp.sources[0]
    if not src_path.is_file():
        raise BuildError(f"Missing BlueTool source: {src_path}")

    comp_stage = stage_dir / comp.name
    comp_stage.mkdir(parents=True, exist_ok=True)
    obj_path = comp_stage / "BlueTool.o"

    run_cmd(
        [
            tc.clang,
            "-target",
            TARGET_TRIPLE,
            "-fptrauth-calls",
            "-fptrauth-intrinsics",
            "-isysroot",
            str(sdk.sdk_ld64),
            "-I",
            str(sdk.sdk_src / "usr/include"),
            "-Os",
            "-g0",
            "-std=c11",
            "-fblocks",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-unused-command-line-argument",
            f"-ffile-prefix-map={REPO_ROOT}=.",
            f"-fdebug-prefix-map={REPO_ROOT}=.",
            "-fdebug-compilation-dir=.",
            "-c",
            src_path,
            "-o",
            obj_path,
        ],
        env=env,
        verbose=verbose,
    )

    bt_out_dir = out_dir / comp.output_name
    bt_out_dir.mkdir(parents=True, exist_ok=True)
    bt_bin = bt_out_dir / "BlueTool"
    run_cmd(
        [
            tc.clang,
            "-target",
            TARGET_TRIPLE,
            "-isysroot",
            str(sdk.sdk_ld64),
            obj_path,
            f"--ld-path={tc.ld64}",
            "-Wl,-pie",
            "-Wl,-dead_strip",
            "-Wl,-platform_version,ios,27.0,26.2",
            "-Wl,-fixup_chains",
            "-Wl,-headerpad,0x400",
            f"-L{sdk.darwin_rt}",
            "-lSystem",
            "-o",
            bt_bin,
        ],
        env=env,
        verbose=verbose,
    )
    run_cmd([tc.strip, "-x", bt_bin], env=env, verbose=verbose)
    bt_bin.chmod(0o755)

    raw = bt_bin.read_bytes()
    if len(raw) < 12 or raw[:4] != b"\xcf\xfa\xed\xfe":
        raise BuildError("BlueTool output is not a 64-bit Mach-O binary")
    if b"com.apple.BlueTool" not in raw or b"kern.qbt_power_on" not in raw:
        raise BuildError("BlueTool missing expected MachService or sysctl strings")

    rec = ArtifactRecord(
        rel_path=str(bt_bin.relative_to(out_dir)),
        size_bytes=bt_bin.stat().st_size,
        sha256=sha256_file(bt_bin),
    )
    return ComponentResult(
        name=comp.name,
        kind=comp.kind,
        elapsed_s=time.monotonic() - t0,
        artifacts=[rec],
        tu_count=len(comp.sources),
    )


def verify_source_coverage() -> list[str]:
    """Return any non-test source files under drivers/ not covered by COMPONENTS."""
    registered = {src for comp in COMPONENTS for src in comp.sources}
    uncovered: list[str] = []
    for p in sorted((REPO_ROOT / "drivers").rglob("*")):
        if p.suffix not in (".c", ".cpp", ".m", ".mm", ".S"):
            continue
        if "tests" in p.parts or p.name.startswith("test_"):
            continue
        rel = str(p.relative_to(REPO_ROOT))
        if rel not in registered:
            uncovered.append(rel)
    return uncovered


def resolve_selection(only_args: Sequence[str] | None) -> list[ComponentSpec]:
    if not only_args:
        return list(COMPONENTS)
    selected_names: list[str] = []
    for raw in only_args:
        for tok in raw.split(","):
            name = tok.strip()
            if not name:
                continue
            if name in GROUP_ALIASES:
                for member in GROUP_ALIASES[name]:
                    if member not in selected_names:
                        selected_names.append(member)
            elif name in COMPONENT_MAP:
                if name not in selected_names:
                    selected_names.append(name)
            else:
                valid = ", ".join(list(COMPONENT_MAP) + sorted(GROUP_ALIASES))
                raise BuildError(f"Unknown component or group '{name}'. Valid values: {valid}")
    if not selected_names:
        raise BuildError("Empty --only selection")
    return [COMPONENT_MAP[n] for n in selected_names]


def run_build_pass(
    selected: Sequence[ComponentSpec],
    out_dir: Path,
    tc: Toolchain,
    xnu: XnuContext | None,
    sdk: SdkContext | None,
    hid_abi_dir: Path | None,
    ufs_trust_anchors: Path | None,
    jobs: int,
    verbose: bool,
) -> list[ComponentResult]:
    out_dir.mkdir(parents=True, exist_ok=True)
    results: list[ComponentResult] = []
    with tempfile.TemporaryDirectory(prefix="tb376fc-stage-") as td:
        stage_dir = Path(td)
        eff_hid_abi_dir = hid_abi_dir
        if eff_hid_abi_dir is None and any(c.kind == "kernel" for c in selected):
            tools_dir = str(REPO_ROOT / "tools")
            if tools_dir not in sys.path:
                sys.path.insert(0, tools_dir)
            import abi_gen  # local tools/abi_gen.py

            eff_hid_abi_dir = abi_gen.generate_headers(
                REPO_ROOT / "tools/abi/ipados-27.0.1-24A446",
                stage_dir / "abi",
            )
        for comp in selected:
            if comp.kind == "kernel":
                assert xnu is not None
                res = build_kernel_component(
                    comp=comp,
                    out_dir=out_dir,
                    stage_dir=stage_dir,
                    tc=tc,
                    xnu=xnu,
                    hid_abi_dir=eff_hid_abi_dir,
                    ufs_trust_anchors=ufs_trust_anchors,
                    jobs=jobs,
                    verbose=verbose,
                )
            elif comp.name == "camera-ext":
                assert sdk is not None
                res = build_camera_ext_component(
                    comp=comp,
                    out_dir=out_dir,
                    stage_dir=stage_dir,
                    tc=tc,
                    sdk=sdk,
                    verbose=verbose,
                )
            elif comp.name == "gpu-metal-shim":
                assert sdk is not None
                res = build_gpu_metal_shim_component(
                    comp=comp,
                    out_dir=out_dir,
                    stage_dir=stage_dir,
                    tc=tc,
                    sdk=sdk,
                    verbose=verbose,
                )
            elif comp.name == "vpu-vt":
                assert sdk is not None
                res = build_vpu_vt_component(
                    comp=comp,
                    out_dir=out_dir,
                    stage_dir=stage_dir,
                    tc=tc,
                    sdk=sdk,
                    verbose=verbose,
                )
            elif comp.name == "bt-userspace":
                assert sdk is not None
                res = build_bt_userspace_component(
                    comp=comp,
                    out_dir=out_dir,
                    stage_dir=stage_dir,
                    tc=tc,
                    sdk=sdk,
                    verbose=verbose,
                )
            else:
                raise BuildError(f"Unsupported userspace component: {comp.name}")
            results.append(res)
            art_summary = ", ".join(
                f"{a.rel_path} ({a.size_bytes:,} B, sha256={a.sha256[:12]})"
                for a in res.artifacts
            )
            if res.kind == "kernel":
                print(
                    f"[PASS] {res.name:<20} {res.tu_count:2d} TUs  {res.total_insns:6d} insns  "
                    f"({res.elapsed_s:4.1f}s) -> {art_summary}",
                    flush=True,
                )
            else:
                print(
                    f"[PASS] {res.name:<20} {res.tu_count:2d} TUs  userspace     "
                    f"({res.elapsed_s:4.1f}s) -> {art_summary}",
                    flush=True,
                )
    return results


def write_manifest(out_dir: Path, results: Sequence[ComponentResult], determinism_verified: bool) -> Path:
    manifest = {
        "target_triple": TARGET_TRIPLE,
        "determinism_verified_2x": determinism_verified,
        "components": [
            {
                "name": r.name,
                "kind": r.kind,
                "tu_count": r.tu_count,
                "total_insns": r.total_insns,
                "stripped_mod_init_tus": r.stripped_mod_init_tus,
                "globalized_ctors": r.globalized_ctors,
                "safety_gates": {
                    "fp_simd_count": r.fp_simd_count,
                    "dc_zva_count": r.dc_zva_count,
                    "stack_chk_count": r.stack_chk_count,
                    "mod_init_func_count": r.mod_init_func_count,
                }
                if r.kind == "kernel"
                else None,
                "artifacts": [
                    {
                        "path": a.rel_path,
                        "size_bytes": a.size_bytes,
                        "sha256": a.sha256,
                    }
                    for a in r.artifacts
                ],
            }
            for r in results
        ],
    }
    manifest_path = out_dir / "build-manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest_path


def print_component_list() -> None:
    print("Available components:")
    for c in COMPONENTS:
        print(f"  {c.name:<20} [{c.kind:<9}] ({len(c.sources):2d} TUs)  {c.description}")
    print("\nGroup aliases for --only:")
    for alias, members in GROUP_ALIASES.items():
        print(f"  {alias:<14} -> {', '.join(members)}")


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Standalone arm64e cross-compiler and safety auditor for UniXNU-tb376fc.",
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="List all buildable components and group aliases, then exit.",
    )
    parser.add_argument(
        "--unixnu-root",
        default=os.environ.get("UNIXNU_ROOT", ""),
        help="Path to UniXNU checkout (or set UNIXNU_ROOT env var).",
    )
    parser.add_argument(
        "--xnu-obj-dir",
        default="",
        help="Optional explicit path to XNU DEVELOPMENT_ARM64_* object directory.",
    )
    parser.add_argument(
        "--out-dir",
        default="",
        help="Output directory for built archives and binaries (default: system temp dir).",
    )
    parser.add_argument(
        "--only",
        action="append",
        help="Build only specific component(s) or group alias(es) (repeatable or comma-separated).",
    )
    parser.add_argument(
        "--jobs",
        "-j",
        type=int,
        default=max(1, min(os.cpu_count() or 4, 8)),
        help="Parallel compiler jobs per component (default: min(nproc, 8)).",
    )
    parser.add_argument(
        "--verify-determinism",
        action="store_true",
        help="Run a second isolated build in a separate temp directory and verify 2x bit-exact SHA-256.",
    )
    parser.add_argument(
        "--sdk-root",
        default="",
        help="Path to iOS SDK directory containing iPhoneOS.sdk, iPhoneOS-ld64.sdk, and darwin/ (or IPHONEOS_SDK_ROOT).",
    )
    parser.add_argument(
        "--llvm-bin",
        default="",
        help=f"Directory containing arm64e clang/clang++ (default: UNIXNU_LLVM_BIN or {DEFAULT_LLVM_BIN}).",
    )
    parser.add_argument(
        "--clt-bin",
        default="",
        help=f"Directory containing Mach-O cctools ar/ranlib/nm/otool/ld/strip (default: UNIXNU_CLT_BIN or {DEFAULT_CLT_BIN}).",
    )
    parser.add_argument(
        "--hid-abi-dir",
        default="",
        help="Optional directory containing OriginalHidDeviceABI.h/OriginalHidEventDriverABI.h/EventDriverEdgeABI.h (auto-generated via tools/abi_gen.py when omitted).",
    )
    parser.add_argument(
        "--ufs-trust-anchors",
        default="",
        help="Optional override .inc file replacing drivers/storage/Tb376fcUfsTrustAnchors.inc for custom UFS VerifiedRoot keys.",
    )
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="Print underlying compiler, objcopy, and linker invocations.",
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    if args.list:
        print_component_list()
        return 0

    uncovered = verify_source_coverage()
    if uncovered:
        raise BuildError(f"Unregistered non-test driver source files detected: {uncovered}")

    selected = resolve_selection(args.only)
    needs_kernel = any(c.kind == "kernel" for c in selected)
    needs_userspace = any(c.kind == "userspace" for c in selected)

    unixnu_root = Path(args.unixnu_root).resolve() if args.unixnu_root else None
    if needs_kernel and unixnu_root is None:
        raise BuildError(
            "Building kernel components requires --unixnu-root <path> (or UNIXNU_ROOT env var)."
        )

    out_dir = (
        Path(args.out_dir).resolve()
        if args.out_dir
        else (Path(tempfile.gettempdir()) / "tb376fc-build").resolve()
    )
    # Prevent accidentally writing build artifacts into tracked repo directories.
    try:
        rel_out = out_dir.relative_to(REPO_ROOT)
        if not rel_out.parts or rel_out.parts[0] not in ("build", "out"):
            raise BuildError(
                f"Refusing to write build outputs into tracked repository path: {out_dir}. "
                "Use an external --out-dir (e.g. under /tmp) or build/."
            )
    except ValueError:
        pass

    tc = discover_toolchain(args.llvm_bin or None, args.clt_bin or None)
    xnu_obj_override = Path(args.xnu_obj_dir).resolve() if args.xnu_obj_dir else None
    xnu = discover_xnu_context(unixnu_root, xnu_obj_override) if needs_kernel and unixnu_root else None
    sdk = discover_sdk_context(args.sdk_root or None, unixnu_root) if needs_userspace else None
    hid_abi_dir = Path(args.hid_abi_dir).resolve() if args.hid_abi_dir else None
    if hid_abi_dir is not None and not hid_abi_dir.is_dir():
        raise BuildError(f"--hid-abi-dir does not exist: {hid_abi_dir}")
    ufs_trust_anchors = Path(args.ufs_trust_anchors).resolve() if args.ufs_trust_anchors else None
    if ufs_trust_anchors is not None and not ufs_trust_anchors.is_file():
        raise BuildError(f"--ufs-trust-anchors file does not exist: {ufs_trust_anchors}")

    t_total = time.monotonic()
    print(
        f"Building {len(selected)} component(s) for {TARGET_TRIPLE} -> {out_dir}",
        flush=True,
    )
    results_1 = run_build_pass(
        selected=selected,
        out_dir=out_dir,
        tc=tc,
        xnu=xnu,
        sdk=sdk,
        hid_abi_dir=hid_abi_dir,
        ufs_trust_anchors=ufs_trust_anchors,
        jobs=max(1, args.jobs),
        verbose=args.verbose,
    )

    det_ok = False
    if args.verify_determinism:
        print("\nRunning isolated 2nd build pass for 2x bit-exact SHA-256 verification...", flush=True)
        with tempfile.TemporaryDirectory(prefix="tb376fc-det-verify-") as det_td:
            det_out = Path(det_td)
            results_2 = run_build_pass(
                selected=selected,
                out_dir=det_out,
                tc=tc,
                xnu=xnu,
                sdk=sdk,
                hid_abi_dir=hid_abi_dir,
                ufs_trust_anchors=ufs_trust_anchors,
                jobs=max(1, args.jobs),
                verbose=args.verbose,
            )
            map_1 = {a.rel_path: a.sha256 for r in results_1 for a in r.artifacts}
            map_2 = {a.rel_path: a.sha256 for r in results_2 for a in r.artifacts}
            if set(map_1) != set(map_2):
                raise BuildError("Determinism check failed: artifact set mismatch between passes")
            mismatches = [
                f"{p}: pass1={map_1[p]} pass2={map_2[p]}"
                for p in sorted(map_1)
                if map_1[p] != map_2[p]
            ]
            if mismatches:
                raise BuildError("Determinism check FAILED:\n  " + "\n  ".join(mismatches))
            det_ok = True
            print(
                f"DETERMINISM PASS: {len(map_1)}/{len(map_1)} artifacts 2x bit-exact SHA-256 identical!",
                flush=True,
            )

    manifest_path = write_manifest(out_dir, results_1, determinism_verified=det_ok)
    total_tus = sum(r.tu_count for r in results_1)
    total_insns = sum(r.total_insns for r in results_1)
    total_arts = sum(len(r.artifacts) for r in results_1)
    print(
        f"\nSUMMARY: {len(results_1)} component(s), {total_tus} TUs, {total_arts} artifact(s), "
        f"{total_insns:,} kernel insns (0 FP/SIMD, 0 dc zva, 0 stack-chk, 0 __mod_init_func) "
        f"in {time.monotonic() - t_total:.1f}s",
        flush=True,
    )
    print(f"Manifest: {manifest_path}", flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except BuildError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
