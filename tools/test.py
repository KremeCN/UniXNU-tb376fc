#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Unified host test, header syntax, and repository hygiene runner for UniXNU-tb376fc.

Compiles and executes all 65 standalone driver/XNU ASan+UBSan suites, 11 strict ISO C11/C++17
header checks, and 12 repository hygiene/tooling gates (88 total targets) strictly inside a
temporary directory (leaving zero build artifacts in the working tree).
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass, field
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class SuiteSpec:
    name: str
    subsystem: str
    kind: str  # "hygiene" | "header" | "test"
    description: str
    needs_shared: tuple[str, ...] = ()
    # For "test" suites:
    lang: str = "c++"  # "c" | "c++"
    std: str = "c++17"
    pedantic: bool = False
    extra_flags: tuple[str, ...] = ()
    defines: tuple[str, ...] = ()
    includes: tuple[str, ...] = ()
    sources: tuple[str, ...] = ()
    libs: tuple[str, ...] = ()
    env: tuple[tuple[str, str], ...] = ()
    patch_headers: tuple[tuple[str, str], ...] = ()
    # For "header" syntax checks:
    header_code: str = ""
    header_source: str = ""
    # For "hygiene" checks:
    py_cmd: tuple[str, ...] = ()


@dataclass
class SuiteResult:
    spec: SuiteSpec
    passed: bool
    elapsed_s: float
    summary: str
    output: str = ""
    commands: list[str] = field(default_factory=list)


def _find_tool(env_var: str, candidates: tuple[str, ...]) -> str:
    override = os.environ.get(env_var, "").strip()
    if override:
        return override
    for cand in candidates:
        found = shutil.which(cand)
        if found:
            return found
    raise RuntimeError(f"Required compiler not found (tried {env_var} or {', '.join(candidates)})")


def _build_registry() -> list[SuiteSpec]:
    suites: list[SuiteSpec] = [
        # --- Hygiene ---
        SuiteSpec(
            name="check_hygiene",
            subsystem="hygiene",
            kind="hygiene",
            description="Repository hygiene & privacy scan",
            py_cmd=("tools/check_hygiene.py",),
        ),
        SuiteSpec(
            name="test_check_hygiene",
            subsystem="hygiene",
            kind="hygiene",
            description="Hygiene checker unit tests",
            py_cmd=("-m", "unittest", "tests/test_check_hygiene.py"),
        ),
        SuiteSpec(
            name="test_ext_disp_pack_guard",
            subsystem="hygiene",
            kind="hygiene",
            description="Prod fail-closed guard for tb376fc-ext-disp-test & XNU bitmask invariants",
            py_cmd=("-m", "unittest", "tests/test_ext_disp_pack_guard.py"),
        ),
        SuiteSpec(
            name="test_pack_and_codesign",
            subsystem="tools",
            kind="hygiene",
            description="Pack boot-arg/header gates & codesign4k digest verifier unit tests",
            py_cmd=("-m", "unittest", "tests/test_pack_and_codesign.py"),
        ),
        SuiteSpec(
            name="test_build_rust_bridge",
            subsystem="tools",
            kind="hygiene",
            description="Deterministic Rust Metal2Vulkan bridge lockfile, patch-series & PAC symbol self-test",
            py_cmd=("tools/build_rust_bridge.py", "--self-test"),
        ),
        SuiteSpec(
            name="test_prepare_app_cryptex_addon",
            subsystem="tools",
            kind="hygiene",
            description="App Cryptex & wallpaper NGPUADD2 / TrustCache v2 preparation helper self-test",
            py_cmd=("tools/prepare_app_cryptex_addon.py", "--self-test"),
        ),
        SuiteSpec(
            name="check_camera_metallib",
            subsystem="camera",
            kind="hygiene",
            description="Deterministic Metal ISP MTLB v2.8 AIR64 generator check",
            py_cmd=("drivers/camera/extension/gen_camera_isp_metallib.py", "--check"),
        ),
        SuiteSpec(
            name="test_analyze_perf_trace",
            subsystem="common",
            kind="hygiene",
            description="PRF1 binary trace analyzer synthetic self-test (JSON/CSV/Perfetto/root-cause)",
            py_cmd=("tools/perf/analyze_perf_trace.py", "--self-test"),
        ),
        SuiteSpec(
            name="test_compare_ab_runs",
            subsystem="tools",
            kind="hygiene",
            description="A/B PerfTrace run aggregator & regression detector synthetic self-test",
            py_cmd=("tools/perf/compare_ab_runs.py", "--self-test"),
        ),
        SuiteSpec(
            name="test_usb_perf_client",
            subsystem="tools",
            kind="hygiene",
            description="TDBG v1 USB perf-trace client offline mock-transport self-test (10 checks)",
            py_cmd=("tools/perf/usb_perf_client.py", "--self-test"),
        ),
        SuiteSpec(
            name="test_perf_tools",
            subsystem="tools",
            kind="hygiene",
            description="PerfTrace validity, active-freeze, userspace attribution, A/B INVALID gating & soak unit tests",
            py_cmd=("-m", "unittest", "tools/perf/test_perf_tools.py"),
        ),

        # --- Strict C11 / C++17 Header & Host-Stub Syntax Checks ---
        SuiteSpec(
            name="headers_shared_abi_c11",
            subsystem="headers",
            kind="header",
            description="Tb376fcSharedAbi.h ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/common",),
            header_code='#include "Tb376fcSharedAbi.h"\nint shared_abi_c11_ok(void) { return 0; }\n',
        ),
        SuiteSpec(
            name="headers_shared_abi_cxx17",
            subsystem="headers",
            kind="header",
            description="Tb376fcSharedAbi.h C++17",
            lang="c++",
            std="c++17",
            includes=("drivers/common",),
            header_code='#include "Tb376fcSharedAbi.h"\nint shared_abi_cxx_ok() { return 0; }\n',
        ),
        SuiteSpec(
            name="headers_perf_trace_c11",
            subsystem="headers",
            kind="header",
            description="Tb376fcPerfTrace.h ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/common",),
            header_code='#include "Tb376fcPerfTrace.h"\nuint32_t perf_c11_ok(void) { return TB376FC_PERF_TRACE_MAGIC; }\n',
        ),
        SuiteSpec(
            name="headers_perf_trace_cxx17",
            subsystem="headers",
            kind="header",
            description="Tb376fcPerfTrace.h C++17",
            lang="c++",
            std="c++17",
            includes=("drivers/common",),
            header_code='#include "Tb376fcPerfTrace.h"\nuint32_t perf_cxx_ok() { return TB376FC_PERF_TRACE_MAGIC; }\n',
        ),
        SuiteSpec(
            name="headers_dpu_scaler_c11",
            subsystem="headers",
            kind="header",
            description="Tb376fcDpuScaler.h ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/display/dpu",),
            header_code='#include "Tb376fcDpuScaler.h"\nuint32_t dpu_scaler_c11_ok(void) { return TB376FC_DPU_SCALER_MODE1_WIDTH; }\n',
        ),
        SuiteSpec(
            name="headers_ufs_storage_c11",
            subsystem="headers",
            kind="header",
            description="Tb376fcUfsStorage.h ISO C11",
            lang="c",
            std="c11",
            includes=("drivers/storage", "drivers/common"),
            header_code='#include "Tb376fcUfsStorage.h"\nint ufs_hdr_c11_ok(void) { return TB376FC_UFS_OK; }\n',
        ),
        SuiteSpec(
            name="headers_audio_host_stub",
            subsystem="headers",
            kind="header",
            description="Tb376fcAudio.cpp host-stub TU syntax",
            lang="c++",
            std="c++17",
            defines=("TB376FC_AUDIO_HOST_TEST=1",),
            includes=("drivers/audio", "drivers/common"),
            header_source="drivers/audio/Tb376fcAudio.cpp",
        ),
        SuiteSpec(
            name="headers_display_dp_c11",
            subsystem="headers",
            kind="header",
            description="Display + DP Alt-Mode ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/display/dpu", "drivers/display/dp", "drivers/connectivity/usb"),
            header_code=(
                '#include "Tb376fcProMotion.h"\n'
                '#include "Tb376fcDispUlps.h"\n'
                '#include "Tb376fcDpuLlcc.h"\n'
                '#include "Tb376fcDispPacing.h"\n'
                '#include "Tb376fcUsbOtg.h"\n'
                '#include "Tb376fcDpAltMode.h"\n'
                "uint32_t disp_dp_c11_ok(void) {\n"
                "    return TB376FC_OTG_GLINK_OWNER_ALTMODE | TB376FC_OTGR_MAGIC |\n"
                "           TB376FC_DP_CTL_FLUSH_SINGLE_LM | TB376FC_DP_AUDIO_NAUD_DEFAULT |\n"
                "           TB376FC_DISP_PERF_EVT_LATCH;\n"
                "}\n"
            ),
        ),
        SuiteSpec(
            name="headers_camera_c11",
            subsystem="headers",
            kind="header",
            description="Camera IPC/Core/ISP/H6ISP ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/camera/kernel", "drivers/camera/extension", "drivers/camera/h6isp-shim"),
            header_code=(
                '#include "Tb376fcCameraIpc.h"\n'
                '#include "Tb376fcCamera.h"\n'
                '#include "Tb376fcCameraIsp.h"\n'
                '#include "Tb376fcH6IspShimLogic.h"\n'
                "int cam_c11_ok(void) { return TB376FC_CAM_IPC_ABI_VERSION; }\n"
            ),
        ),
        SuiteSpec(
            name="headers_sensors_input_c11",
            subsystem="headers",
            kind="header",
            description="Sensors + Touch/Stylus/LPWG ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/sensors/imu", "drivers/sensors/sensors", "drivers/input/touch"),
            header_code=(
                '#include "Tb376fcImu.h"\n'
                '#include "Tb376fcSensorsAndPeripherals.h"\n'
                '#include "Tb376fcAlsColor.h"\n'
                '#include "Tb376fcTapWake.h"\n'
                '#include "Tb376fcStylus.h"\n'
                '#include "Tb376fcTddiLpwg.h"\n'
                '#include "Tb376fcTouchFilter.h"\n'
                '#include "Tb376fcNt36536Protocol.h"\n'
                "int sens_in_c11_ok(void) { return TB376FC_IMU_OK; }\n"
            ),
        ),
        SuiteSpec(
            name="headers_vpu_vt_c11",
            subsystem="headers",
            kind="header",
            description="Iris 3.3 VPU + VideoToolbox bridge ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/power", "drivers/video/vt"),
            header_code=(
                '#include "Tb376fcVpu.h"\n'
                '#include "Tb376fcVpuIpcClient.h"\n'
                '#include "Tb376fcVpuVtCore.h"\n'
                '#include "Tb376fcVpuVtPlugin.h"\n'
                "uint32_t vpu_vt_c11_ok(void) {\n"
                "    return TB376FC_VPU_ABI_VERSION | TB376FC_VT_CODEC_AVC1 | TB376FC_VT_CODEC_HVC1;\n"
                "}\n"
            ),
        ),

        # --- Common (6 suites) ---
        SuiteSpec(
            name="test_perf_trace",
            subsystem="common",
            kind="test",
            description="PRF1 binary perf trace ring wrap, MT stress, zero-cost disabled path & USB framing (7 tests)",
            needs_shared=("perf_trace",),
            defines=("TB376FC_PERF_HOST_TEST=1",),
            includes=("drivers/common",),
            sources=("drivers/common/tests/test_perf_trace.cpp",),
            libs=("-lpthread",),
        ),
        SuiteSpec(
            name="test_qcom_ipc_smmu",
            subsystem="common",
            kind="test",
            description="QCOM IPC/SMMU page-table, EXIDS SMR, IPCC, GLINK, SMEM & DRV2 RPMh (23 tests)",
            needs_shared=("qcom_ipc",),
            defines=("TB376FC_IPC2_HOST_TEST=1",),
            includes=("drivers/common",),
            sources=("drivers/common/tests/test_qcom_ipc_smmu.cpp",),
        ),
        SuiteSpec(
            name="test_warm_ls_stamp",
            subsystem="common",
            kind="test",
            description="XNU 0005/0010/0016 warm_ls manifest stamp, apps-onevol VFS invariants & FSM ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            sources=("tests/test_warm_ls_stamp.c",),
            patch_headers=(
                ("patches/xnu/0005-vfs-apfs-unencrypted-cprot-and-root-union.patch", "bsd/vfs/tb376fc_apps_onevol.h"),
                ("patches/xnu/0010-bsd-kern-exec-boot-runtime-hooks.patch", "bsd/kern/tb376fc_ngpu_stamp.h"),
            ),
        ),
        SuiteSpec(
            name="test_ui_identity_and_ext_disp",
            subsystem="common",
            kind="test",
            description="XNU 0005/0010/0011/0014 fine-grained UI identity bitmask & ext-disp test FSM ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            sources=("tests/test_ui_identity_and_ext_disp.c",),
            patch_headers=(
                ("patches/xnu/0010-bsd-kern-exec-boot-runtime-hooks.patch", "bsd/kern/tb376fc_ngpu_stamp.h"),
            ),
        ),
        SuiteSpec(
            name="test_psci_deep_idle",
            subsystem="common",
            kind="test",
            description="XNU 0002 PSCI deep-idle opt-in def-IPI resolver, S2Idle user-idle slop & FSM ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            sources=("tests/test_psci_deep_idle.c",),
            patch_headers=(
                ("patches/xnu/0002-arm64-psci-deep-idle-and-osi-memtimer.patch", "osfmk/arm64/tb376fc_standby_core.h"),
                ("patches/xnu/0002-arm64-psci-deep-idle-and-osi-memtimer.patch", "osfmk/arm64/tb376fc_psci_stage4b.h"),
                ("patches/xnu/0002-arm64-psci-deep-idle-and-osi-memtimer.patch", "osfmk/arm64/tb376fc_psci_deep_idle.h"),
            ),
        ),
        SuiteSpec(
            name="test_native_swap_guard",
            subsystem="common",
            kind="test",
            description="XNU 0017 native swap lazy-create, failed-create Jetsam/breather & recovery ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            sources=("tests/test_native_swap_guard.c",),
            patch_headers=(
                ("patches/xnu/0017-vm-native-swap-compressor-and-backing-store.patch", "osfmk/vm/tb376fc_swap_guard.h"),
            ),
        ),

        # --- Audio (2 suites) ---
        SuiteSpec(
            name="test_audio",
            subsystem="audio",
            kind="test",
            description="Quad-speaker AW88461, SPF, DSP, ZeroTS & 3-way DP GPR demux (19 suites)",
            needs_shared=("audio_acf", "qcom_ipc"),
            defines=("TB376FC_AUDIO_HOST_TEST=1", "TB376FC_IPC2_HOST_TEST=1"),
            includes=("drivers/audio", "drivers/common"),
            sources=(
                "drivers/audio/test_audio.cpp",
                "drivers/audio/Tb376fcAudioAw882xx.cpp",
                "drivers/audio/Tb376fcAudioDsp.cpp",
                "drivers/audio/Tb376fcAudioSpf.cpp",
                "drivers/audio/Tb376fcAudioStageA1.cpp",
            ),
        ),
        SuiteSpec(
            name="test_mic_tx",
            subsystem="audio",
            kind="test",
            description="WCD939x/SWR2/VA-TX microphone capture & SPF TX graph (9 suites)",
            defines=("TB376FC_MIC_HOST_TEST=1",),
            includes=("drivers/audio", "drivers/common"),
            sources=(
                "drivers/audio/test_mic_tx.cpp",
                "drivers/audio/Tb376fcMicTxCodec.cpp",
                "drivers/audio/Tb376fcMicTxDsp.cpp",
                "drivers/audio/Tb376fcMicTxSpf.cpp",
                "drivers/audio/Tb376fcMicTx.cpp",
            ),
        ),

        # --- Power (4 suites) ---
        SuiteSpec(
            name="test_smart_battery",
            subsystem="power",
            kind="test",
            description="Smart Battery, SPMI RO, GLINK firewall, 45W PD & PWR1 ring (14 suites)",
            defines=("TB376FC_PWR_HOST_TEST=1",),
            includes=("drivers/power", "drivers/common"),
            sources=(
                "drivers/power/test_smart_battery.cpp",
                "drivers/power/Tb376fcSmartBattery.cpp",
            ),
        ),
        SuiteSpec(
            name="test_backlight",
            subsystem="power",
            kind="test",
            description="PMK8550 RTC, NT36536 backlight ramp & S2Idle coordinator (5 suites)",
            defines=("TB376FC_RTC_HOST_TEST=1",),
            includes=("drivers/power", "drivers/common"),
            sources=(
                "drivers/power/test_backlight.cpp",
                "drivers/power/Tb376fcBacklight.cpp",
            ),
        ),
        SuiteSpec(
            name="test_epss_smooth",
            subsystem="power",
            kind="test",
            description="EPSS smooth governor, sub-ms touch boost, CPU-busy floor, hysteresis & placement (8 suites)",
            defines=("TB376FC_RTC_HOST_TEST=1",),
            includes=("drivers/power", "drivers/common"),
            sources=(
                "drivers/power/test_epss_smooth.cpp",
                "drivers/power/Tb376fcEpssSmooth.cpp",
            ),
        ),
        SuiteSpec(
            name="test_vpu",
            subsystem="power",
            kind="test",
            description="Iris 3.3 VPU unclocked barrier, PAS ELF, HFI v4, multi-session & VT helpers (14 suites)",
            defines=("TB376FC_VPU_HOST_TEST=1",),
            includes=("drivers/power", "drivers/common"),
            sources=(
                "drivers/power/test_vpu.cpp",
                "drivers/power/Tb376fcVpuHw.cpp",
                "drivers/power/Tb376fcVpuCtrl.cpp",
                "drivers/power/Tb376fcVpuHfi.cpp",
                "drivers/power/Tb376fcVpuPas.cpp",
                "drivers/power/Tb376fcVpuFmt.cpp",
            ),
        ),

        # --- Video / VideoToolbox Bridge (2 suites) ---
        SuiteSpec(
            name="test_vpu_vt",
            subsystem="video",
            kind="test",
            description="Userspace VideoToolbox H.264/HEVC bridge, SPS validation, B-frame reorder & seek reset (13 suites)",
            defines=("TB376FC_VPU_HOST_TEST=1",),
            includes=("drivers/video/vt", "drivers/power", "drivers/common"),
            sources=(
                "drivers/video/vt/test_vpu_vt.cpp",
                "drivers/video/vt/Tb376fcVpuIpcClient.cpp",
                "drivers/video/vt/Tb376fcVpuVtCore.cpp",
                "drivers/power/Tb376fcVpuFmt.cpp",
            ),
        ),
        SuiteSpec(
            name="test_vpu_vt_pack",
            subsystem="video",
            kind="hygiene",
            description="VideoToolbox 4K signing, NGPUADD2/TrustCache packing & prod probe-exclusion guard",
            py_cmd=("-m", "unittest", "tests/test_vpu_vt_pack.py"),
        ),

        # --- Storage (2 suites) ---
        SuiteSpec(
            name="test_ufs_storage",
            subsystem="storage",
            kind="test",
            description="UFS 4.0 QD=8 fast read, write-firewall, quiesce & VerifiedRoot (10 suites)",
            needs_shared=("verified_root",),
            extra_flags=("-Wno-deprecated-declarations",),
            defines=("TB376FC_UFS_HOST_TEST=1",),
            includes=("drivers/storage", "drivers/common"),
            sources=("drivers/storage/test_ufs_storage.cpp",),
            libs=("-lcrypto", "-lpthread"),
        ),
        SuiteSpec(
            name="test_nvram_cow_persist",
            subsystem="storage",
            kind="test",
            description="NVRAM/COW atomic capacity, persist worker backoff & Jetsam bounds (4 suites)",
            defines=("TB376FC_NVRAM_HOST_TEST=1",),
            includes=("drivers/storage", "drivers/common"),
            sources=(
                "drivers/storage/Tb376fcNvramAndCow.cpp",
                "drivers/storage/tests/test_nvram_cow_persist.cpp",
            ),
        ),

        # --- Connectivity / Wi-Fi (6 suites) ---
        SuiteSpec(
            name="test_wifi_ps_c11",
            subsystem="connectivity/wifi",
            kind="test",
            description="WCN7750 Wi-Fi power-save ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/connectivity/wifi",),
            sources=("drivers/connectivity/wifi/test_wifi_ps_c11.c",),
        ),
        SuiteSpec(
            name="test_wifi_ps",
            subsystem="connectivity/wifi",
            kind="test",
            description="WCN7750 S2Idle power-save, WFR1 ring & SRNG guards (18 suites)",
            needs_shared=("wifi_core", "wifi_a11", "qcom_ipc"),
            defines=("TB376FC_WIFI_HOST_TEST=1",),
            includes=("drivers/connectivity/wifi", "drivers/common"),
            sources=("drivers/connectivity/wifi/test_wifi_ps.cpp",),
        ),
        SuiteSpec(
            name="test_wifi_apple80211",
            subsystem="connectivity/wifi",
            kind="test",
            description="Apple80211 ioctl bridge ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/connectivity/wifi",),
            sources=(
                "drivers/connectivity/wifi/Tb376fcWifiApple80211.c",
                "drivers/connectivity/wifi/test_wifi_apple80211.c",
            ),
        ),
        SuiteSpec(
            name="test_wifi_c11",
            subsystem="connectivity/wifi",
            kind="test",
            description="WCN7750 pure C11 ABI & fail-closed guards",
            needs_shared=("wifi_c11_obj", "wifi_core", "qcom_ipc"),
        ),
        SuiteSpec(
            name="test_wifi_core",
            subsystem="connectivity/wifi",
            kind="test",
            description="WCN7750 WLFW/QMI, CE/HTC/WMI scan & WPA2/WPA3 crypto",
            needs_shared=("wifi_core", "qcom_ipc"),
            defines=("TB376FC_WIFI_HOST_TEST=1",),
            includes=("drivers/connectivity/wifi", "drivers/common"),
            sources=("drivers/connectivity/wifi/test_wifi_core.cpp",),
        ),
        SuiteSpec(
            name="test_wifi_connect",
            subsystem="connectivity/wifi",
            kind="test",
            description="WCN7750 end-to-end connect & SRNG datapath",
            needs_shared=("wifi_core", "wifi_a11", "qcom_ipc"),
            defines=("TB376FC_WIFI_HOST_TEST=1",),
            includes=("drivers/connectivity/wifi", "drivers/common"),
            sources=("drivers/connectivity/wifi/test_wifi_connect.cpp",),
        ),

        # --- Connectivity / Bluetooth (5 suites) ---
        SuiteSpec(
            name="test_bt_audio_sco",
            subsystem="connectivity/bt",
            kind="test",
            description="BT Audio, SCO, mSBC, BLE HOGP & Wi-Fi coex ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/connectivity/bt",),
            sources=(
                "drivers/connectivity/bt/Tb376fcBtMsbc.c",
                "drivers/connectivity/bt/Tb376fcBtHciBridge.c",
                "drivers/connectivity/bt/test_bt_audio_sco.c",
            ),
        ),
        SuiteSpec(
            name="test_bt_hci_bridge",
            subsystem="connectivity/bt",
            kind="test",
            description="BT HCI bridge, SMP RPA & BLE HID tuning",
            lang="c",
            std="c11",
            includes=("drivers/connectivity/bt",),
            sources=(
                "drivers/connectivity/bt/Tb376fcBtMsbc.c",
                "drivers/connectivity/bt/Tb376fcBtHciBridge.c",
                "drivers/connectivity/bt/test_bt_hci_bridge.c",
            ),
        ),
        SuiteSpec(
            name="test_bt_uart_nvm",
            subsystem="connectivity/bt",
            kind="test",
            description="Async GENI UART & WCN7750 NVM TLV loader",
            lang="c++",
            std="c++20",
            defines=("TB376FC_BT_HOST_TEST=1",),
            includes=("drivers/connectivity/bt",),
            sources=(
                "drivers/connectivity/bt/Tb376fcBt.cpp",
                "drivers/connectivity/bt/test_bt_uart_nvm.cpp",
            ),
        ),
        SuiteSpec(
            name="test_bt_prodid_gate",
            subsystem="connectivity/bt",
            kind="test",
            description="BT Product-ID isolation gate ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            sources=("drivers/connectivity/bt/test_bt_prodid_gate.c",),
        ),
        SuiteSpec(
            name="test_bt_hid",
            subsystem="connectivity/bt",
            kind="test",
            description="BT HID engine, SMP c1/s1 & GATT HOGP",
            lang="c++",
            std="c++20",
            includes=("drivers/connectivity/bt",),
            sources=(
                "drivers/connectivity/bt/Tb376fcBtEngine.cpp",
                "drivers/connectivity/bt/test_bt_hid.cpp",
            ),
        ),

        # --- Connectivity / USB (4 suites) ---
        SuiteSpec(
            name="test_usb_vbus_c11",
            subsystem="connectivity/usb",
            kind="test",
            description="DWC3 VBUS-track & PHY suspend ISO C11 -pedantic",
            lang="c",
            std="c11",
            pedantic=True,
            includes=("drivers/connectivity/usb",),
            sources=("drivers/connectivity/usb/test_usb_vbus_c11.c",),
        ),
        SuiteSpec(
            name="test_usb_vbus",
            subsystem="connectivity/usb",
            kind="test",
            description="DWC3 VBUS debounce, firewall & replug re-enum (1,166 checks)",
            extra_flags=("-Wno-unused-parameter",),
            defines=("TB376FC_USB_HOST_TEST=1",),
            includes=("drivers/connectivity/usb",),
            sources=(
                "drivers/connectivity/usb/test_usb_vbus.cpp",
                "drivers/connectivity/usb/Tb376fcDwc3Usb.cpp",
            ),
        ),
        SuiteSpec(
            name="test_usb_otg",
            subsystem="connectivity/usb",
            kind="test",
            description="USB-OTG DRD, SPMI Type-C CC, UCSI v2 & xHCI host (7 tests)",
            defines=("TB376FC_OTG_HOST_TEST=1",),
            includes=("drivers/connectivity/usb",),
            sources=(
                "drivers/connectivity/usb/Tb376fcUsbOtg.cpp",
                "drivers/connectivity/usb/test_usb_otg.cpp",
            ),
        ),
        SuiteSpec(
            name="test_usb_net_dbg",
            subsystem="connectivity/usb",
            kind="test",
            description="USB DebugLog framed packetizer, 0x8E/0x8F perf pull, 0x86 swipe & CDC-NCM NTB16 (16 tests)",
            needs_shared=("perf_trace",),
            extra_flags=("-Wno-unused-parameter",),
            defines=("TB376FC_USB_HOST_TEST=1", "TB376FC_PERF_HOST_TEST=1"),
            includes=("drivers/connectivity/usb", "drivers/audio", "drivers/common"),
            sources=(
                "drivers/connectivity/usb/test_usb_net_dbg.cpp",
                "drivers/connectivity/usb/Tb376fcUsbDebugLog.cpp",
                "drivers/connectivity/usb/Tb376fcUsbNcm.cpp",
                "drivers/connectivity/usb/Tb376fcDwc3Usb.cpp",
            ),
            env=(("TB376FC_DBG_CAPTURE_OUT", "{tmpdir}/dbg_capture.bin"),),
        ),

        # --- Connectivity / microSD (1 suite) ---
        SuiteSpec(
            name="test_sdcard",
            subsystem="connectivity/sdcard",
            kind="test",
            description="SDCC2 SDHCI hotplug, block I/O & S2Idle (9 suites)",
            includes=("drivers/connectivity/sdcard",),
            sources=(
                "drivers/connectivity/sdcard/Tb376fcSdcardCore.cpp",
                "drivers/connectivity/sdcard/test_sdcard.cpp",
            ),
        ),

        # --- Display / DPU (7 suites) ---
        SuiteSpec(
            name="test_dpu_scaler",
            subsystem="display/dpu",
            kind="test",
            description="SM8735P DPU QSEED4 2560x1600/2880x1800 hardware scaling & snapshot/restore (4 suites)",
            includes=("drivers/display/dpu",),
            sources=("drivers/display/dpu/test_dpu_scaler.cpp",),
        ),
        SuiteSpec(
            name="test_dpu_pacing",
            subsystem="display/dpu",
            kind="test",
            description="DPU per-surface fence pacing, VBlank phase alignment & early-retire invariants (9 suites)",
            includes=("drivers/display/dpu",),
            sources=("drivers/display/dpu/test_dpu_pacing.cpp",),
        ),
        SuiteSpec(
            name="test_dpu_pcc",
            subsystem="display/dpu",
            kind="test",
            description="DPU linear color pipeline (UCSC_IGC + PCC + GC_HPM)",
            includes=("drivers/display/dpu",),
            sources=("drivers/display/dpu/test_dpu_pcc.cpp",),
        ),
        SuiteSpec(
            name="test_disp_ulps",
            subsystem="display/dpu",
            kind="test",
            description="Dual-DSI ULPS sleep/wake sequencing (6 suites)",
            includes=("drivers/display/dpu",),
            sources=("drivers/display/dpu/test_disp_ulps.cpp",),
        ),
        SuiteSpec(
            name="test_promotion",
            subsystem="display/dpu",
            kind="test",
            description="Adaptive 120 Hz ProMotion, VBlank guard & 2-stage latch timer (20 tests)",
            includes=("drivers/display/dpu",),
            sources=("drivers/display/dpu/test_promotion.cpp",),
        ),
        SuiteSpec(
            name="test_bl_wake_ramp",
            subsystem="display/dpu",
            kind="test",
            description="Backlight wake soft-ramp policy (4 suites)",
            includes=("drivers/display/dpu",),
            sources=("drivers/display/dpu/test_bl_wake_ramp.cpp",),
        ),
        SuiteSpec(
            name="test_dpu_llcc",
            subsystem="display/dpu",
            kind="test",
            description="DPU LLCC & VBIF Stage-1 cache policy (4 suites)",
            includes=("drivers/display/dpu",),
            sources=("drivers/display/dpu/test_dpu_llcc.cpp",),
        ),

        # --- Display / DP Alt-Mode (2 suites) ---
        SuiteSpec(
            name="test_dp_ext",
            subsystem="display/dp",
            kind="test",
            description="DP Alt-Mode external display, PM & DP Audio (15 suites)",
            defines=("TB376FC_DP_HOST_TEST=1",),
            includes=("drivers/display/dp", "drivers/connectivity/usb", "drivers/common"),
            sources=(
                "drivers/display/dp/Tb376fcDpAltMode.cpp",
                "drivers/display/dp/Tb376fcDpAudio.cpp",
                "drivers/display/dp/test_dp_ext.cpp",
            ),
        ),
        SuiteSpec(
            name="test_usb_dp",
            subsystem="display/dp",
            kind="test",
            description="USB-OTG + DP Alt-Mode + Hub/Dock integration (12 suites)",
            defines=("TB376FC_OTG_HOST_TEST=1", "TB376FC_DP_HOST_TEST=1"),
            includes=("drivers/display/dp", "drivers/connectivity/usb", "drivers/common"),
            sources=(
                "drivers/connectivity/usb/Tb376fcUsbOtg.cpp",
                "drivers/display/dp/Tb376fcDpAltMode.cpp",
                "drivers/display/dp/test_usb_dp.cpp",
            ),
        ),

        # --- Camera (2 suites) ---
        SuiteSpec(
            name="test_camera_kernel",
            subsystem="camera",
            kind="test",
            description="CAMSS IFE/CSIPHY/CCI/VCM kernel core (11 suites)",
            includes=("drivers/camera/kernel",),
            sources=(
                "drivers/camera/kernel/Tb376fcCameraCore.cpp",
                "drivers/camera/tests/test_camera_kernel.cpp",
            ),
        ),
        SuiteSpec(
            name="test_camera_ext",
            subsystem="camera",
            kind="test",
            description="UVC extension, RAW10->NV12 ISP, IPC & H6ISP shim (28 suites)",
            includes=("drivers/camera/kernel", "drivers/camera/extension", "drivers/camera/h6isp-shim"),
            sources=(
                "drivers/camera/extension/Tb376fcCameraIsp.cpp",
                "drivers/camera/extension/Tb376fcCameraIpcClient.cpp",
                "drivers/camera/extension/Tb376fcCameraDiagCore.cpp",
                "drivers/camera/tests/test_camera_ext.cpp",
            ),
        ),

        # --- GPU (9 suites) ---
        SuiteSpec(
            name="test_gpu_ifpc",
            subsystem="gpu",
            kind="test",
            description="Adreno 825 GMU IFPC, thermal ladder, Tier-2 BW11 & CamPace",
            extra_flags=("-O2", "-pthread"),
            defines=("TB376FC_A825_HOST_TEST=1",),
            includes=("drivers/gpu/kmd",),
            sources=("drivers/gpu/tests/test_gpu_ifpc.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_gpu_ptpool",
            subsystem="gpu",
            kind="test",
            description="Adreno 825 SMMU page-table pool (50,000 cycles)",
            extra_flags=("-O2",),
            defines=("TB376FC_A825_HOST_TEST=1",),
            includes=("drivers/gpu/kmd",),
            sources=("drivers/gpu/tests/test_gpu_ptpool.cpp", "drivers/gpu/kmd/Tb376fcAdreno825Core.cpp"),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_gpu_pool",
            subsystem="gpu",
            kind="test",
            description="NativeAdrenoPool zero-init & cross-PID security",
            extra_flags=("-O2",),
            includes=("drivers/gpu/tests/host_inc", "drivers/gpu/kmd"),
            sources=("drivers/gpu/tests/test_gpu_pool.cpp", "drivers/gpu/kmd/NativeAdrenoPool.cpp"),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_gpu_thermal_gov",
            subsystem="gpu",
            kind="test",
            description="Adreno 825 governor, EPSS LUT & TSENS v2.8.0",
            extra_flags=("-O2",),
            defines=("TB376FC_A825_HOST_TEST=1",),
            includes=("drivers/gpu/kmd",),
            sources=("drivers/gpu/tests/test_gpu_thermal_gov.cpp", "drivers/gpu/kmd/Tb376fcAdreno825Core.cpp"),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_gpu_coherence",
            subsystem="gpu",
            kind="test",
            description="Adreno 825 LLCC coherence, RangeAlign & PMAP WIMG",
            extra_flags=("-O2",),
            defines=("TB376FC_A825_HOST_TEST=1",),
            includes=("drivers/gpu/kmd",),
            sources=("drivers/gpu/tests/test_gpu_coherence.cpp", "drivers/gpu/kmd/Tb376fcAdreno825Core.cpp"),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_gpu_guard",
            subsystem="gpu",
            kind="test",
            description="Adreno 825 BoMap overlap, iova0 reject & fault-recovery guard",
            extra_flags=("-O2",),
            defines=("TB376FC_A825_HOST_TEST=1",),
            includes=("drivers/gpu/kmd",),
            sources=("drivers/gpu/tests/test_gpu_guard.cpp", "drivers/gpu/kmd/Tb376fcAdreno825ZapScanout.cpp"),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_gpu_scheduler",
            subsystem="gpu",
            kind="test",
            description="Adreno 825 KMD dependency-preserving SW priority scheduler, PI, aging & perf packing",
            extra_flags=("-O2",),
            defines=("TB376FC_A825_HOST_TEST=1",),
            includes=("drivers/gpu/kmd",),
            sources=("drivers/gpu/kmd/test_gpu_scheduler.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_gpu_metal_addon",
            subsystem="gpu",
            kind="test",
            description="AdrenoMetal, Turnip, metal2vulkan & Lock Screen clock 25-suite host verifier",
            extra_flags=("-O2", "-pthread"),
            includes=("drivers/gpu/metal",),
            sources=("drivers/gpu/metal/test_gpu_addon.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_metal_perf_trace",
            subsystem="gpu",
            kind="test",
            description="Userspace Metal/Turnip PRF1 batching & KMD 0x7104 ingestion/sanitization verifier",
            needs_shared=("perf_trace",),
            extra_flags=("-O2",),
            defines=("TB376FC_A825_HOST_TEST=1", "TB376FC_PERF_HOST_TEST=1"),
            includes=("drivers/common", "drivers/gpu/kmd", "drivers/gpu/metal"),
            sources=("drivers/gpu/metal/test_metal_perf_trace.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_backdrop_opt",
            subsystem="gpu",
            kind="test",
            description="AdrenoMetal compositor encode pipelining, 2-way OwnMemo & backdrop opt policy (6 suites)",
            extra_flags=("-O2",),
            pedantic=True,
            includes=("drivers/gpu/metal",),
            sources=("drivers/gpu/metal/test_backdrop_opt.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_metal_hot_path",
            subsystem="gpu",
            kind="test",
            description="AdrenoMetal OwnerTable, deferred keep, cross-thread batch link & Turnip tiling cache",
            extra_flags=("-O2", "-pthread"),
            pedantic=True,
            includes=("drivers/gpu/metal",),
            patch_headers=(
                ("patches/turnip/0011-cpu-hotpath-lazy-ralloc-and-tiling-cache.patch", "src/freedreno/vulkan/tu_tiling_cache.h"),
            ),
            sources=("drivers/gpu/metal/test_metal_hot_path.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_gpu_gmem_policy",
            subsystem="gpu",
            kind="test",
            description="Turnip Adreno 825 GMEM NoBin policy, shader tuning, BO cache & StoreDontCare verifier",
            extra_flags=("-O2",),
            pedantic=True,
            patch_headers=(
                ("patches/turnip/0005-gmem-store-dontcare-and-nobin-policy.patch", "src/freedreno/vulkan/tu_gmem_policy.h"),
                ("patches/turnip/0006-a825-fp16-and-bo-cache-tuning.patch", "src/freedreno/vulkan/tu_a825_tuning.h"),
            ),
            sources=("drivers/gpu/tests/test_gpu_gmem_policy.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_turnip_cc_opt",
            subsystem="gpu",
            kind="test",
            description="Turnip Adreno 825 fragment FP16/sam.f16, barrier pruning, autotune prior & clear-only tiles (8 suites)",
            extra_flags=("-O2",),
            pedantic=True,
            includes=("drivers/gpu/metal",),
            sources=("drivers/gpu/metal/test_turnip_cc_opt.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_turnip_exact_height",
            subsystem="gpu",
            kind="test",
            description="Turnip Adreno 825 exact-height linear layout & bandwidth small-RP autotune verifier",
            extra_flags=("-O2",),
            pedantic=True,
            patch_headers=(
                ("patches/turnip/0005-gmem-store-dontcare-and-nobin-policy.patch", "src/freedreno/vulkan/tu_gmem_policy.h"),
                ("patches/turnip/0009-explicit-linear-exact-height.patch", "src/freedreno/vulkan/tu_exact_height_linear.h"),
                ("patches/turnip/0010-autotune-bandwidth-and-small-rp.patch", "src/freedreno/vulkan/tu_autotune_small_rp_policy.h"),
            ),
            sources=("drivers/gpu/tests/test_turnip_exact_height.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),
        SuiteSpec(
            name="test_tu_tiling_cache",
            subsystem="gpu",
            kind="test",
            description="Turnip legacy VkFramebuffer per-CB tiling cache, shared-FB thread safety & inline attachments (4 suites)",
            extra_flags=("-O2", "-pthread"),
            pedantic=True,
            patch_headers=(
                ("patches/turnip/0011-cpu-hotpath-lazy-ralloc-and-tiling-cache.patch", "src/freedreno/vulkan/tu_tiling_cache.h"),
            ),
            sources=("drivers/gpu/metal/test_tu_tiling_cache.cpp",),
            env=(("ASAN_OPTIONS", "detect_leaks=0"),),
        ),

        # --- Sensors (3 suites) ---
        SuiteSpec(
            name="test_imu",
            subsystem="sensors",
            kind="test",
            description="ADSP QSH IMU, FastRPC sensorspd, ALS & Hall QSH (13 suites)",
            defines=("TB376FC_IMU_HOST_TEST=1",),
            includes=("drivers/sensors/imu", "drivers/sensors/sensors"),
            sources=("drivers/sensors/imu/Tb376fcImu.cpp", "drivers/sensors/imu/test_imu.cpp"),
        ),
        SuiteSpec(
            name="test_als_color",
            subsystem="sensors",
            kind="test",
            description="Pure-integer ALS mLux -> CIE XYZ color bridge",
            includes=("drivers/sensors/sensors",),
            sources=("drivers/sensors/sensors/test_als_color.cpp",),
        ),
        SuiteSpec(
            name="test_sensors_peripherals",
            subsystem="sensors",
            kind="test",
            description="Hall RO, cover-open wake, boot-flat & post-SB orient sync (12 suites)",
            defines=("TB376FC_HID2_HOST_TEST=1",),
            includes=("drivers/sensors/sensors",),
            sources=(
                "drivers/sensors/sensors/Tb376fcSensorsAndPeripherals.cpp",
                "drivers/sensors/sensors/test_sensors_peripherals.cpp",
            ),
        ),

        # --- Input (5 suites) ---
        SuiteSpec(
            name="test_multitouch",
            subsystem="input",
            kind="test",
            description="10-finger Parallel Mode multi-touch HID & palm-rejection concurrency (10 suites)",
            includes=("drivers/input/touch",),
            sources=("drivers/input/touch/test_multitouch.cpp",),
        ),
        SuiteSpec(
            name="test_tap_wake",
            subsystem="input",
            kind="test",
            description="Tap-to-Wake & SmartCover interlock (9 assertions)",
            includes=("drivers/input/touch",),
            sources=("drivers/input/touch/test_tap_wake.cpp",),
        ),
        SuiteSpec(
            name="test_stylus",
            subsystem="input",
            kind="test",
            description="Active Stylus tilt/pressure/palm rejection (15 suites)",
            includes=("drivers/input/touch",),
            sources=("drivers/input/touch/test_stylus.cpp",),
        ),
        SuiteSpec(
            name="test_tddi_lpwg",
            subsystem="input",
            kind="test",
            description="NT36536 TDDI LPWG & sleep-teardown guard (11 suites)",
            includes=("drivers/input/touch",),
            sources=("drivers/input/touch/test_tddi_lpwg.cpp",),
        ),
        SuiteSpec(
            name="test_spmi_keys",
            subsystem="input",
            kind="test",
            description="SPMI v7.0.2 physical keys & PSCI shutdown/restart (8 tests)",
            defines=("TB376FC_KEYS_HOST_TEST=1",),
            includes=("drivers/input/keys", "drivers/common"),
            sources=("drivers/input/keys/Tb376fcSpmiKeys.cpp", "drivers/input/keys/test_spmi_keys.cpp"),
        ),
    ]
    return suites


def _run_cmd(cmd: list[str], env: dict[str, str] | None = None, stdin_text: str | None = None) -> tuple[int, str]:
    proc = subprocess.run(
        cmd,
        cwd=str(REPO_ROOT),
        env=env,
        input=stdin_text,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=180,
    )
    return proc.returncode, proc.stdout


def _build_shared_objects(
    needed: set[str],
    tmpdir: Path,
    cc: str,
    cxx: str,
    jobs: int,
) -> dict[str, list[Path]]:
    """Build reusable .o dependencies once inside tmpdir in parallel."""
    obj_dir = tmpdir / "shared_objs"
    obj_dir.mkdir(parents=True, exist_ok=True)
    tasks: list[tuple[str, Path, list[str]]] = []

    if "audio_acf" in needed:
        out = obj_dir / "Tb376fcAudioAcfBlob.o"
        tasks.append((
            "audio_acf", out,
            [cc, "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
             "-c", "drivers/audio/Tb376fcAudioAcfBlob.c", "-o", str(out)],
        ))

    if "verified_root" in needed:
        out = obj_dir / "verified_root.o"
        tasks.append((
            "verified_root", out,
            [cc, "-std=c11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
             "-Idrivers/common", "-c", "drivers/common/verified_root.c", "-o", str(out)],
        ))

    if "perf_trace" in needed:
        out = obj_dir / "Tb376fcPerfTrace.o"
        tasks.append((
            "perf_trace", out,
            [cc, "-std=c11", "-pedantic", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
             "-DTB376FC_PERF_HOST_TEST=1",
             "-Idrivers/common", "-c", "drivers/common/Tb376fcPerfTrace.c", "-o", str(out)],
        ))

    if "qcom_ipc" in needed:
        out = obj_dir / "Tb376fcQcomIpcSmmu.o"
        tasks.append((
            "qcom_ipc", out,
            [cxx, "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
             "-DTB376FC_IPC2_HOST_TEST=1", "-Idrivers/common",
             "-c", "drivers/common/Tb376fcQcomIpcSmmu.cpp", "-o", str(out)],
        ))

    if "wifi_a11" in needed:
        out = obj_dir / "Tb376fcWifiApple80211.o"
        tasks.append((
            "wifi_a11", out,
            [cc, "-std=c11", "-pedantic", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
             "-Idrivers/connectivity/wifi",
             "-c", "drivers/connectivity/wifi/Tb376fcWifiApple80211.c", "-o", str(out)],
        ))

    if "wifi_c11_obj" in needed:
        out = obj_dir / "test_wifi_c11.o"
        tasks.append((
            "wifi_c11_obj", out,
            [cc, "-std=c11", "-pedantic", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
             "-Idrivers/connectivity/wifi", "-Idrivers/common",
             "-c", "drivers/connectivity/wifi/test_wifi_c11.c", "-o", str(out)],
        ))

    if "wifi_core" in needed:
        wifi_srcs = (
            "Tb376fcWcn7750WlfwQmi.cpp",
            "Tb376fcWcn7750Scan.cpp",
            "Tb376fcWcn7750Assoc.cpp",
            "Tb376fcWifiProto.cpp",
            "Tb376fcWcn7750Datapath.cpp",
            "Tb376fcWifiProbe.cpp",
            "Tb376fcWcn7750.cpp",
        )
        for src in wifi_srcs:
            out = obj_dir / f"{Path(src).stem}.o"
            tasks.append((
                "wifi_core", out,
                [cxx, "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                 "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                 "-DTB376FC_WIFI_HOST_TEST=1",
                 "-Idrivers/connectivity/wifi", "-Idrivers/common",
                 "-c", f"drivers/connectivity/wifi/{src}", "-o", str(out)],
            ))

    result: dict[str, list[Path]] = {}
    if not tasks:
        return result

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        futs = {pool.submit(_run_cmd, cmd): (group, out, cmd) for group, out, cmd in tasks}
        for fut in as_completed(futs):
            group, out, cmd = futs[fut]
            rc, output = fut.result()
            if rc != 0:
                raise RuntimeError(
                    f"Failed building shared object {out.name}:\n  cmd: {' '.join(cmd)}\n{output}"
                )
            result.setdefault(group, []).append(out)

    for grp in result:
        result[grp].sort()
    return result


def _extract_patch_new_file(patch_path: Path, rel_path: str) -> str:
    """Extract a newly added file verbatim from a unified git diff patch."""
    target_hdr = f"diff --git a/{rel_path} b/{rel_path}"
    lines = patch_path.read_text(encoding="utf-8").splitlines(keepends=True)
    in_file = False
    in_body = False
    out: list[str] = []
    for ln in lines:
        if ln.startswith("diff --git "):
            if in_file:
                break
            in_file = (ln.rstrip("\n") == target_hdr)
            continue
        if not in_file:
            continue
        if not in_body:
            if ln.startswith("@@ -0,0 "):
                in_body = True
            continue
        if ln.startswith("+"):
            out.append(ln[1:])
        elif ln.startswith("\\"):
            continue
        else:
            break
    if not out:
        raise RuntimeError(f"Failed to extract {rel_path!r} from {patch_path}")
    return "".join(out)


def _summarize_line(output: str, fallback: str) -> str:
    lines = [ln.strip() for ln in output.splitlines() if ln.strip()]
    if not lines:
        return fallback
    for ln in reversed(lines):
        if any(k in ln for k in ("PASS", "OK", "SUMMARY", "FAIL", "ERROR")):
            return ln[:92]
    return lines[-1][:92]


def _run_suite(
    spec: SuiteSpec,
    tmpdir: Path,
    cc: str,
    cxx: str,
    shared_objs: dict[str, list[Path]],
) -> SuiteResult:
    t0 = time.monotonic()
    cmds: list[str] = []

    if spec.kind == "hygiene":
        cmd = [sys.executable, "-B", *spec.py_cmd]
        cmds.append(" ".join(cmd))
        rc, out = _run_cmd(cmd)
        elapsed = time.monotonic() - t0
        return SuiteResult(
            spec=spec,
            passed=(rc == 0),
            elapsed_s=elapsed,
            summary=_summarize_line(out, "OK" if rc == 0 else f"exit {rc}"),
            output=out,
            commands=cmds,
        )

    if spec.kind == "header":
        compiler = cc if spec.lang == "c" else cxx
        cmd = [compiler, f"-std={spec.std}", "-Wall", "-Wextra", "-Werror", "-fsyntax-only"]
        if spec.pedantic:
            cmd.append("-pedantic")
        for d in spec.defines:
            cmd.append(f"-D{d}")
        for inc in spec.includes:
            cmd.append(f"-I{inc}")
        stdin_text: str | None = None
        if spec.header_source:
            cmd.append(spec.header_source)
        else:
            cmd.extend(["-x", "c" if spec.lang == "c" else "c++", "-"])
            stdin_text = spec.header_code
        cmds.append(" ".join(cmd))
        rc, out = _run_cmd(cmd, stdin_text=stdin_text)
        elapsed = time.monotonic() - t0
        return SuiteResult(
            spec=spec,
            passed=(rc == 0),
            elapsed_s=elapsed,
            summary="syntax clean" if rc == 0 else _summarize_line(out, f"exit {rc}"),
            output=out,
            commands=cmds,
        )

    # Compiled ASan + UBSan host test suite
    suite_dir = tmpdir / spec.name
    suite_dir.mkdir(parents=True, exist_ok=True)
    bin_path = suite_dir / spec.name

    extra_includes: list[str] = []
    if spec.patch_headers:
        hdr_dir = suite_dir / "patch_headers"
        hdr_dir.mkdir(parents=True, exist_ok=True)
        for patch_rel, file_rel in spec.patch_headers:
            content = _extract_patch_new_file(REPO_ROOT / patch_rel, file_rel)
            (hdr_dir / Path(file_rel).name).write_text(content, encoding="utf-8")
        extra_includes.append(str(hdr_dir))

    compiler = cc if spec.lang == "c" else cxx
    cmd = [compiler, f"-std={spec.std}"]
    has_opt = any(f.startswith("-O") for f in spec.extra_flags)
    if not has_opt:
        cmd.extend(["-O1", "-g"])
    cmd.extend(["-Wall", "-Wextra", "-Werror"])
    if spec.pedantic:
        cmd.append("-pedantic")
    cmd.extend(["-fsanitize=address,undefined", "-fno-omit-frame-pointer"])
    cmd.extend(spec.extra_flags)
    for d in spec.defines:
        cmd.append(f"-D{d}")
    for inc in (*spec.includes, *extra_includes):
        cmd.append(f"-I{inc}")
    cmd.extend(spec.sources)
    for grp in spec.needs_shared:
        cmd.extend(str(p) for p in shared_objs.get(grp, []))
    cmd.extend(spec.libs)
    cmd.extend(["-o", str(bin_path)])

    cmds.append(" ".join(cmd))
    rc, comp_out = _run_cmd(cmd)
    if rc != 0:
        elapsed = time.monotonic() - t0
        return SuiteResult(
            spec=spec,
            passed=False,
            elapsed_s=elapsed,
            summary=f"compile failed (exit {rc})",
            output=comp_out,
            commands=cmds,
        )

    run_env = os.environ.copy()
    for k, v in spec.env:
        run_env[k] = v.replace("{tmpdir}", str(suite_dir))
    run_cmd = [str(bin_path)]
    cmds.append(" ".join(run_cmd))
    rc, run_out = _run_cmd(run_cmd, env=run_env)
    elapsed = time.monotonic() - t0
    combined = (comp_out + "\n" + run_out).strip() if comp_out.strip() else run_out
    return SuiteResult(
        spec=spec,
        passed=(rc == 0),
        elapsed_s=elapsed,
        summary=_summarize_line(run_out, "PASS" if rc == 0 else f"exit {rc}"),
        output=combined,
        commands=cmds,
    )


def _select_suites(all_suites: list[SuiteSpec], filters: list[str], hygiene_only: bool) -> list[SuiteSpec]:
    if hygiene_only:
        return [s for s in all_suites if s.kind == "hygiene"]
    if not filters:
        return all_suites

    selected: list[SuiteSpec] = []
    seen: set[str] = set()
    for flt in filters:
        norm = flt.strip().strip("/")
        matched = False
        for s in all_suites:
            if (
                s.name == norm
                or s.subsystem == norm
                or s.subsystem.startswith(norm + "/")
                or s.subsystem.split("/")[-1] == norm
            ):
                matched = True
                if s.name not in seen:
                    selected.append(s)
                    seen.add(s.name)
        if not matched:
            raise SystemExit(f"ERROR: unknown suite or subsystem {flt!r} (run --list to inspect)")
    return selected


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Unified host ASan+UBSan, header syntax, and hygiene test runner."
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="List all registered suites and exit.",
    )
    parser.add_argument(
        "--suite",
        action="append",
        default=[],
        metavar="NAME",
        help="Run only matching suite name or subsystem prefix (repeatable).",
    )
    parser.add_argument(
        "--jobs",
        "-j",
        type=int,
        default=min(os.cpu_count() or 4, 8),
        help="Parallel worker count (default: min(nproc, 8)).",
    )
    parser.add_argument(
        "--hygiene-only",
        action="store_true",
        help="Run only repository hygiene checker and its unit tests.",
    )
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="Print full output for every suite.",
    )
    args = parser.parse_args(argv)

    all_suites = _build_registry()
    if args.list:
        print(f"{'SUBSYSTEM':<20} {'SUITE':<28} {'KIND':<8} DESCRIPTION")
        print("-" * 96)
        for s in all_suites:
            print(f"{s.subsystem:<20} {s.name:<28} {s.kind:<8} {s.description}")
        driver_cnt = sum(1 for s in all_suites if s.kind == "test")
        hdr_cnt = sum(1 for s in all_suites if s.kind == "header")
        hyg_cnt = sum(1 for s in all_suites if s.kind == "hygiene")
        print(f"\nTotal: {len(all_suites)} targets ({driver_cnt} driver ASan+UBSan suites, "
              f"{hdr_cnt} header checks, {hyg_cnt} hygiene checks)")
        return 0

    selected = _select_suites(all_suites, args.suite, args.hygiene_only)
    needs_compiler = any(s.kind in ("header", "test") for s in selected)
    cc = _find_tool("CC", ("clang", "cc", "gcc")) if needs_compiler else ""
    cxx = _find_tool("CXX", ("clang++", "c++", "g++")) if needs_compiler else ""

    t_start = time.monotonic()
    needed_shared: set[str] = set()
    for s in selected:
        needed_shared.update(s.needs_shared)

    results_by_name: dict[str, SuiteResult] = {}
    with tempfile.TemporaryDirectory(prefix="tb376fc-test-") as td:
        tmpdir = Path(td)
        shared_objs = _build_shared_objects(needed_shared, tmpdir, cc, cxx, args.jobs) if needed_shared else {}

        with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
            futs = {
                pool.submit(_run_suite, s, tmpdir, cc, cxx, shared_objs): s
                for s in selected
            }
            for fut in as_completed(futs):
                res = fut.result()
                results_by_name[res.spec.name] = res

    ordered_results = [results_by_name[s.name] for s in selected]
    total_s = time.monotonic() - t_start

    # Print crisp per-suite and per-subsystem summary table
    print(f"\n{'SUBSYSTEM':<20} {'SUITE':<28} {'STATUS':<6} {'TIME':>6}  SUMMARY")
    print("=" * 112)
    by_sub: dict[str, list[SuiteResult]] = {}
    for res in ordered_results:
        by_sub.setdefault(res.spec.subsystem, []).append(res)
        st = "PASS" if res.passed else "FAIL"
        print(f"{res.spec.subsystem:<20} {res.spec.name:<28} {st:<6} {res.elapsed_s:5.2f}s  {res.summary}")

    print("\n--- Per-Subsystem Summary ---")
    print(f"{'SUBSYSTEM':<22} {'PASSED':>8} {'FAILED':>8} {'TIME':>8}")
    print("-" * 52)
    for sub, items in by_sub.items():
        ok_n = sum(1 for r in items if r.passed)
        bad_n = len(items) - ok_n
        sub_t = sum(r.elapsed_s for r in items)
        print(f"{sub:<22} {ok_n:>8} {bad_n:>8} {sub_t:7.2f}s")

    failures = [r for r in ordered_results if not r.passed]
    if args.verbose:
        for res in ordered_results:
            print(f"\n=== {res.spec.name} ({'PASS' if res.passed else 'FAIL'}) ===")
            for c in res.commands:
                print(f"$ {c}")
            if res.output.strip():
                print(res.output.rstrip())
    elif failures:
        for res in failures:
            print(f"\n!!! FAILURE: {res.spec.subsystem}/{res.spec.name} !!!", file=sys.stderr)
            for c in res.commands:
                print(f"  cmd: {c}", file=sys.stderr)
            print(res.output.rstrip(), file=sys.stderr)

    passed_n = len(ordered_results) - len(failures)
    driver_ok = sum(1 for r in ordered_results if r.spec.kind == "test" and r.passed)
    driver_tot = sum(1 for r in ordered_results if r.spec.kind == "test")
    print(
        f"\nRESULT: {'PASS' if not failures else 'FAIL'} — "
        f"{passed_n}/{len(ordered_results)} targets passed "
        f"({driver_ok}/{driver_tot} driver ASan+UBSan suites) in {total_s:.2f}s"
    )
    return 0 if not failures else 1


if __name__ == "__main__":
    raise SystemExit(main())
