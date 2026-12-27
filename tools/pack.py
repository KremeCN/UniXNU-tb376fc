#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Deterministic TB376FC iPadOS 27 (24A446) Android v4 boot-image packer.

Compiles and links a bootable Android v4 boot.img from:
  1. This repository (UniXNU-tb376fc/{drivers,patches,tools})
  2. UEFI firmware built from uefi-tb376fc (--uefi-sec / --uefi-fd)
  3. An external UniXNU checkout (--unixnu-root / UNIXNU_ROOT)
  4. External stock/prepared OS & partition assets (--assets-dir)
  5. External extracted device firmware blobs (--firmware-dir)
  6. Userspace GPU addon & trustcache built by tools/build_gpu_addon.py
  7. An iOS SDK root (--sdk-root / IPHONEOS_SDK_ROOT) for userspace helpers

Two strict build modes:
  --mode verify : Full engineering verification image enforcing STRICT_SILENT_PASS
                  (tb376fc-audio-hw-mute=1, 0 chime, bounded watchdog), USB debug
                  console/PerfTrace transport (tb376fc-usb-dbg=1), standby telemetry
                  (tb376fc-standby-log=1), and optional --extra-addon test probes.
  --mode prod   : Clean daily-use boot image stripping all debug/verify/telemetry/mute
                  boot-args (including tb376fc-usb-dbg and tb376fc-standby-log while
                  retaining tb376fc-usb-ncm=1; <= 900 B), forbidding --extra-addon /
                  --extra-trustcache and test probe binaries, and scanning final
                  boot.img bytes before writing --out.
"""
from __future__ import annotations

import argparse
from collections.abc import Mapping, Sequence
from concurrent.futures import ThreadPoolExecutor, as_completed
import copy
import hashlib
import json
import lzma
import os
from pathlib import Path
import plistlib
import re
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import tomllib
import uuid
import zlib

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = REPO_ROOT / "tools"
BOOT_STUB_DIR = TOOLS_DIR / "boot_stub"
ABI_DIR = TOOLS_DIR / "abi/ipados-27.0.1-24A446"
PRELINK_POLICY_JSON = TOOLS_DIR / "policies/ipados-27.0.1-24A446/prelink-regression.json"

DEFAULT_LLVM_BIN = Path("/opt/unixnu-linux/llvm/bin")
DEFAULT_CLT_BIN = Path("/opt/unixnu-linux/CommandLineTools/usr/bin")

TARGET_TRIPLE = "arm64e-apple-ios27.0"
EXPECTED_BOOT_IMG_BYTES = 110_071_808
MIN_HEADROOM_BYTES = 120 * 1024 * 1024
MIN_FAT32_FREE_BYTES = 2 * 1024 * 1024
FAT_SECTORS = 98304
FAT_EPOCH = 315532800
IMAGE_BASE = 0xA8000000
FDT_FLOOR = 0xB6800000
FOOTPRINT_MARGIN = 4 * 1024 * 1024
MAX_FOOTPRINT = FDT_FLOOR - IMAGE_BASE - FOOTPRINT_MARGIN
MAX_LZMA_OUTPUT = 384 * 1024 * 1024
BOOT_PAGE_SIZE = 4096
BOOT_V4_HEADER_SIZE = 1584
TRAILING_PAYLOAD_TAG = b"TB376FCPAYLOAD1\x00"
KERNEL_DATA_VMSIZE_LIMIT = 0x1E8000
KERNEL_TEXT_EXEC_KLD_LIMIT = 0xB90000
PROD_MAX_BOOT_ARGS_BYTES = 900

DEFAULT_ROOT_VOLUME_UUID = "2F8E6EED-68D5-4261-B8A3-12571BAA2DD4"
DEFAULT_CACHE_VOLUME_UUID = "F914C62A-AD00-47C6-8281-5746291C339A"
DEFAULT_DATA_VOLUME_UUID = "61706673-7575-6964-0000-766F6C756D00"

CAM_EXT_BUNDLE_ID = "com.apple.cmio.uvcassistantextension"
CAM_EXT_ADDON_BIN_PATH = "libexec/UVCAssistant"
H6ISP_BUNDLE_ID = "org.tb376fc.H6ISP.mediacapture"
H6ISP_ADDON_PATH = "mediacapture/H6ISP.mediacapture"
VPU_VT_BUNDLE_ID = "com.tb376fc.vpu.videotoolbox"
VPU_VT_ADDON_PATH = "videodecoders/H8.videodecoder"
VPU_VT_PROBE_BUNDLE_ID = "com.tb376fc.vpu.vtprobe"
VPU_VT_PROBE_ADDON_PATH = "libexec/vpu_vt_probe"
BT_BLUETOOL_BUNDLE_ID = "com.apple.BlueTool"
BT_BLUETOOL_ADDON_PATH = "sbin/BlueTool"
VPU_FW_FILENAME = "vpu30_2v.mbn"
VPU_FW_ADDON_PATH = "usr/local/share/vpu30_2v.mbn"

BLUETOOL_ENTITLEMENTS: dict[str, object] = {
    "com.apple.bluetooth.control": True,
    "com.apple.developer.driverkit.userclient-access": ["com.apple.driver.AppleCentauriBeta"],
    "com.apple.driver.AppleBluetoothModule.user-access": True,
    "com.apple.driver.AppleConvergedIPC.user-access": True,
    "com.apple.keystore.sik.access": True,
    "com.apple.private.ZhuGeSupport.CopyValue": True,
    "com.apple.security.exception.iokit-user-client-class": [
        "AppleBTHciUC",
        "AppleBTMgmtUC",
        "AppleBluetoothModuleUserClient",
        "AppleConvergedIPCUserClient",
    ],
    "seatbelt-profiles": ["BlueTool"],
}

PROD_FORBIDDEN_ADDON_TOKENS: tuple[str, ...] = (
    "e2e-probe",
    "e2e_probe",
    "vpu_vt_probe",
    "vpu-vt-probe",
    "vpu_decode_test",
    "vpu-decode-test",
    "libtb376fcvpuvtbridge",
)

# Clean TB376FC default verify boot-args (scrubbed keys matching drivers/*)
DEFAULT_VERIFY_BOOT_ARGS: tuple[str, ...] = (
    "serial=0",
    "smp=1",
    "wdt=-1",
    "vsync=120",
    "vm_compressor=2",
    "fb-bgra=1",
    "tum=n",
    "tb376fc-lite=8",
    "tb376fc-touch=1",
    "tb376fc-epss=1",
    "tb376fc-dfps=120",
    "tb376fc-usb-dbg=1",
    "tb376fc-usb-ncm=1",
    "tb376fc-ufs-data=1",
    "tb376fc-audio=1",
    "tb376fc-wifi=2",
    "tb376fc-wifi-settings=1",
    "tb376fc-bt=1",
    "tb376fc-bt-settings=1",
    "timebase-hz=24000000",
    "tb376fc-swap=1",
    "tb376fc-vpu=2",
    "tb376fc-mic=1",
    "tb376fc-loop-timeout=240",
    "tb376fc-audio-hw-mute=1",
    "tb376fc-fbcap-preclean=1",
    "tb376fc-a1-tier=4",
    "tb376fc-usb-vbus-track=1",
    "tb376fc-wifi-ps=3",
    "tb376fc-gpu-ifpc=2",
    "tb376fc-chg-ctrl=0",
    "tb376fc-touch-lpwg=1",
    "tb376fc-psci-idle=4",
    "tb376fc-cs4k-par=8",
    "tb376fc-audio-delay-ms=8500",
    "tb376fc-stylus=1",
    "tb376fc-bt-pen-snoop=1",
    "tb376fc-promotion=1",
    "tb376fc-standby-log=1",
    "tb376fc-vpu-idle=1",
    "tb376fc-ufs-ahit=1",
    "tb376fc-sdcard=2",
    "tb376fc-dp=3",
    "tb376fc-dp-pm=1",
    "tb376fc-dp-audio=2",
    "tb376fc-dp-aud-ladder=1",
    "tb376fc-otg-host=2",
    "tb376fc-cam=7",
    "-apfs_shared_datavolume",
)

PROD_FORBIDDEN_TEST_KEYS: tuple[str, ...] = (
    "tb376fc-usb-dbg",
    "tb376fc-usb-dbg-probe",
    "usb-dbg",
    "tb376fc-standby-log",
    "standby-log",
    "tb376fc-loop-timeout",
    "tb376fc-audio-hw-mute",
    "tb376fc-audio-qa",
    "tb376fc-audio-test",
    "tb376fc-dp-audio-tone",
    "tb376fc-dp-aud-sim",
    "tb376fc-dp-sim",
    "tb376fc-ext-disp-test",
    "tb376fc-fbcap-preclean",
    "tb376fc-e2e-probe",
    "tb376fc-perf-trace",
    "tb376fc-cam-cbar",
    "tb376fc-fbcap",
    "tb376fc-rot-diag",
    "tb376fc-icon-vfs",
    "tb376fc-apps-diag",
    "tb376fc-disk-diag",
    "tb376fc-is-diag",
    "tb376fc-lifs-diag",
    "tb376fc-union-diag",
    "tb376fc-wp-diag",
    "tb376fc-imu-test-rot",
    "tb376fc-touch-sim",
    "tb376fc-touch-bench",
    "tb376fc-touch-mt-selftest",
    "tb376fc-settings-bench",
    "tb376fc-s2idle-test",
    "tb376fc-swap-test",
    "tb376fc-pcc-test",
    "tb376fc-data-persist-test",
    "tb376fc-bt-hid-selftest",
    "tb376fc-bt-udp-ctrl",
    "tb376fc-bt-scan",
    "tb376fc-bt-tag27-ds",
    "tb376fc-bt-tag28",
    "tb376fc-bt-target-mac",
    "tb376fc-bt-target-name",
    "tb376fc-wifi-coex",
    "tb376fc-wifi-txstress",
    "tb376fc-wifi-band",
    "tb376fc-wifi-ssid",
    "tb376fc-wifi-psk",
)
PROD_FORBIDDEN_TEST_PREFIXES: tuple[str, ...] = (
    "tb376fc-bench-",
)

STACK_CHK_FORBIDDEN = frozenset({"___chkstk_darwin", "___stack_chk_fail", "___stack_chk_guard"})
WC_FORBIDDEN_BUILTINS = frozenset({"_bzero", "___bzero", "_memset", "_memcpy", "_memmove", "_bcopy"})
FP_SIMD_RE = re.compile(
    r"\b(?:fadd|fsub|fmul|fdiv|fmadd|fmsub|fnmadd|fnmsub|fmov|fcvt\w*|fcmp\w*|fcsel|fabs|fneg|fsqrt|frint\w*|"
    r"scvtf|ucvtf|fcvtzs|fcvtzu|ld1r?|st1|ld2|st2|ld3|st3|ld4|st4|movi|mvni|dup|ins|umov|smov|addv|uaddlv|tbl|tbx|"
    r"zip1|zip2|uzp1|uzp2|trn1|trn2|ext|cnt|bsl|bit|bif|bic|orr|eor|and)\b.*\b[vqsdhb](?:3[01]|[12]?[0-9])\b|"
    r"\b(?:ldr|str|ldp|stp|ldur|stur|ldnp|stnp)\s+[vqsdhb](?:3[01]|[12]?[0-9])\b",
    re.IGNORECASE,
)
INSN_LINE_RE = re.compile(r"^\s*[0-9a-fA-F]+:\s+(.*)$")
DC_ZVA_RE = re.compile(r"\bdc\s+zva\b", re.IGNORECASE)

# All 31 patched XNU overlays + verbatim KernelConfigTables.cpp (-UXNU_NATIVE_VIRTIO_BLOCK -DXNU_NATIVE_RAM_BLOCK=1).
# Each tuple: (rel_src, recipe_rel, fl_suffix, extra_defs, extra_flags, allow_mod_init, opt_override, needs_owner_hdr)
XNU_OVERLAY_SPECS: tuple[tuple[str, str, str, dict[str, object], tuple[str, ...], bool, str | None, bool], ...] = (
    ("osfmk/arm/pmap/pmap.c", "osfmk/DEVELOPMENT/pmap.o.json", "/pmap.o", {}, (), False, None, False),
    ("osfmk/arm64/machine_routines.c", "osfmk/DEVELOPMENT/machine_routines.o.json", "/osfmk/DEVELOPMENT/machine_routines.o", {}, (), False, None, False),
    ("bsd/kern/ubc_subr.c", "bsd/DEVELOPMENT/ubc_subr.o.json", "/bsd/DEVELOPMENT/ubc_subr.o", {}, (), False, None, False),
    ("osfmk/kern/host.c", "osfmk/DEVELOPMENT/host.o.json", "/osfmk/DEVELOPMENT/host.o", {}, (), False, None, False),
    ("bsd/vfs/kpi_vfs.c", "bsd/DEVELOPMENT/kpi_vfs.o.json", "/bsd/DEVELOPMENT/kpi_vfs.o", {}, (), False, None, False),
    ("bsd/kern/proc_info.c", "bsd/DEVELOPMENT/proc_info.o.json", "/bsd/DEVELOPMENT/proc_info.o", {}, (), False, None, False),
    ("bsd/vfs/vfs_attrlist.c", "bsd/DEVELOPMENT/vfs_attrlist.o.json", "/bsd/DEVELOPMENT/vfs_attrlist.o", {}, (), False, None, False),
    ("bsd/vfs/vfs_subr.c", "bsd/DEVELOPMENT/vfs_subr.o.json", "/bsd/DEVELOPMENT/vfs_subr.o", {}, (), False, None, False),
    ("bsd/vfs/vfs_syscalls.c", "bsd/DEVELOPMENT/vfs_syscalls.o.json", "/bsd/DEVELOPMENT/vfs_syscalls.o", {}, (), False, None, False),
    ("bsd/vfs/vfs_vnops.c", "bsd/DEVELOPMENT/vfs_vnops.o.json", "/bsd/DEVELOPMENT/vfs_vnops.o", {}, (), False, None, False),
    ("libkern/c++/OSKext.cpp", "libkern/DEVELOPMENT/OSKext.cpo.json", "/libkern/DEVELOPMENT/OSKext.cpo", {"XNU_M4_QEMU_STORAGE": 1}, (), True, "-Os", False),
    ("osfmk/prng/prng_random.c", "osfmk/DEVELOPMENT/prng_random.o.json", "/osfmk/DEVELOPMENT/prng_random.o", {"XNU_M4_RETAINED_CRYPTO": 1}, (), False, None, False),
    ("bsd/kern/bsd_init.c", "bsd/DEVELOPMENT/bsd_init.o.json", "/bsd/DEVELOPMENT/bsd_init.o", {"XNU_OWNER_ROOT_AUDIT": 1, "XNU_OWNER_ROOT_TRUST": 1}, (), False, None, False),
    ("bsd/kern/kern_memorystatus.c", "bsd/DEVELOPMENT/kern_memorystatus.o.json", "/kern_memorystatus.o", {}, (), False, None, False),
    (
        "bsd/kern/kern_exec.c",
        "bsd/DEVELOPMENT/kern_exec.o.json",
        "/kern_exec.o",
        {
            "XNU_OWNER_CACHE_MOUNT": 1,
            "XNU_OWNER_CACHE_STARTUP": 1,
            "XNU_OWNER_BOOT_MANIFEST": 1,
            "XNU_OWNER_DATA_MOUNT": 1,
            "XNU_OWNER_UNION_SYSTEMOS": 1,
            "XNU_NATIVE_RAM_BLOCK": 1,
        },
        (),
        False,
        None,
        True,
    ),
    ("bsd/kern/hvg_sysctl.c", "bsd/DEVELOPMENT/hvg_sysctl.o.json", "/hvg_sysctl.o", {}, (), False, None, False),
    ("bsd/kern/kern_exit.c", "bsd/DEVELOPMENT/kern_exit.o.json", "/kern_exit.o", {}, (), False, None, False),
    ("iokit/bsddev/IOKitBSDInit.cpp", "iokit/DEVELOPMENT/IOKitBSDInit.cpo.json", "/iokit/DEVELOPMENT/IOKitBSDInit.cpo", {"XNU_OWNER_BOOT_MANIFEST": 1}, (), True, None, False),
    ("iokit/Kernel/IOUserClient.cpp", "iokit/DEVELOPMENT/IOUserClient.cpo.json", "/IOUserClient.cpo", {}, (), True, None, False),
    ("osfmk/kern/ipc_kobject.c", "osfmk/DEVELOPMENT/ipc_kobject.o.json", "/ipc_kobject.o", {}, (), False, None, False),
    ("libkern/libclosure/runtime.cpp", "libkern/DEVELOPMENT/runtime.cpo.json", "/runtime.cpo", {}, (), True, None, False),
    ("bsd/miscfs/bindfs/bind_vnops.c", "bsd/DEVELOPMENT/bind_vnops.o.json", "/bsd/DEVELOPMENT/bind_vnops.o", {}, (), False, None, False),
    ("osfmk/vm/vm_compressor.c", "osfmk/DEVELOPMENT/vm_compressor.o.json", "/osfmk/DEVELOPMENT/vm_compressor.o", {}, (), False, None, False),
    ("osfmk/vm/vm_compressor_backing_store.c", "osfmk/DEVELOPMENT/vm_compressor_backing_store.o.json", "/osfmk/DEVELOPMENT/vm_compressor_backing_store.o", {}, (), False, None, False),
    ("bsd/vm/vm_compressor_backing_file.c", "bsd/DEVELOPMENT/vm_compressor_backing_file.o.json", "/vm_compressor_backing_file.o", {}, (), False, None, False),
    ("osfmk/vm/vm_pageout.c", "osfmk/DEVELOPMENT/vm_pageout.o.json", "/vm_pageout.o", {}, (), False, None, False),
    ("pexpert/gen/bootargs.c", "pexpert/DEVELOPMENT/bootargs.o.json", "/pexpert/DEVELOPMENT/bootargs.o", {}, (), False, None, False),
    ("pexpert/arm/pe_identify_machine.c", "pexpert/DEVELOPMENT/pe_identify_machine.o.json", "/pexpert/DEVELOPMENT/pe_identify_machine.o", {}, (), False, None, False),
    ("osfmk/console/serial_console.c", "osfmk/DEVELOPMENT/serial_console.o.json", "/osfmk/DEVELOPMENT/serial_console.o", {}, (), False, None, False),
    ("bsd/kern/kern_proc.c", "bsd/DEVELOPMENT/kern_proc.o.json", "/bsd/DEVELOPMENT/kern_proc.o", {}, (), False, None, False),
    ("iokit/Kernel/IOService.cpp", "iokit/DEVELOPMENT/IOService.cpo.json", "/iokit/DEVELOPMENT/IOService.cpo", {}, (), True, None, False),
    ("iokit/KernelConfigTables.cpp", "iokit/DEVELOPMENT/KernelConfigTables.cpo.json", "/iokit/DEVELOPMENT/KernelConfigTables.cpo", {"XNU_NATIVE_RAM_BLOCK": 1}, ("-UXNU_NATIVE_VIRTIO_BLOCK",), True, None, False),
)

# All 14 kernel driver components built by tools/build.py
KERNEL_COMPONENTS: tuple[str, ...] = (
    "common",
    "audio",
    "power",
    "storage",
    "connectivity-wifi",
    "connectivity-bt",
    "connectivity-usb",
    "connectivity-sdcard",
    "display-dpu",
    "display-dp",
    "camera-kernel",
    "gpu-kmd",
    "sensors",
    "input",
)

# GPU KMD touches write-combining / Normal-NC memory and must import zero WC-unsafe builtins
# (_bzero/_memset/_memcpy/_memmove/_bcopy may execute `dc zva` or unaligned SIMD accesses).
WC_AUDITED_ARCHIVES: tuple[str, ...] = (
    "libtb376fc_gpu_kmd.a",
)


def require(cond: bool, msg: str) -> None:
    if not cond:
        raise SystemExit(f"FATAL: {msg}")


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _align_up(value: int, alignment: int) -> int:
    return (value + alignment - 1) // alignment * alignment


def _pad8(data: bytes) -> bytes:
    return data + bytes(-len(data) % 8)


def resolve_tool(name: str, search_dirs: list[Path], *, required: bool = True) -> Path | None:
    for d in search_dirs:
        cand = d / name
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand
    found = shutil.which(name)
    if found:
        return Path(found)
    if required:
        raise SystemExit(f"FATAL: required tool not found: {name}")
    return None


def run_cmd(
    cmd: list[object],
    *,
    cwd: Path | None = None,
    env: dict[str, str] | None = None,
    check: bool = True,
) -> subprocess.CompletedProcess[str]:
    argv = [str(c) for c in cmd]
    res = subprocess.run(
        argv,
        cwd=str(cwd) if cwd else None,
        env=env,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if check and res.returncode != 0:
        raise SystemExit(f"FATAL: command failed (rc={res.returncode}): {' '.join(argv[:8])}\n{res.stdout[-4000:]}")
    return res


def deterministic_env(clt_bin: Path) -> dict[str, str]:
    env = dict(os.environ)
    env["PATH"] = f"{clt_bin}:{env.get('PATH', '')}"
    env["ZERO_AR_DATE"] = "1"
    env["LC_ALL"] = "C"
    env["TZ"] = "UTC"
    return env


# ---------------------------------------------------------------------------
# Boot-args & audio/prod policy gates
# ---------------------------------------------------------------------------

def _parse_xnu_int_strict(tok: str, raw_val: str) -> int:
    """Parse XNU PE_parse_boot_argn integer syntax (decimal, 0x hex, 0-prefixed octal, 0b binary)."""
    s = raw_val.strip()
    require(bool(s), f"empty numeric boot-arg value: {tok}")
    sign = -1 if s[0] == "-" else 1
    body = s[1:] if s[0] in ("+", "-") else s
    require(bool(body), f"invalid numeric boot-arg value: {tok}")
    try:
        if body.startswith(("0x", "0X")):
            return sign * int(body, 16)
        if body.startswith(("0b", "0B")):
            return sign * int(body, 2)
        if body.startswith(("0o", "0O")):
            return sign * int(body, 8)
        if len(body) > 1 and body.startswith("0"):
            return sign * int(body, 8)
        return sign * int(body, 10)
    except ValueError as exc:
        raise SystemExit(f"FATAL: invalid integer boot-arg value: {tok}") from exc


def parse_overrides(extra: list[str]) -> dict[str, str | None]:
    overrides: dict[str, str | None] = {}
    for tok in extra:
        require(
            bool(tok)
            and tok.isascii()
            and not any(ch.isspace() or ch in '"\\' or ord(ch) < 0x21 or ord(ch) > 0x7E for ch in tok),
            f"invalid --extra boot-arg token (whitespace/quotes/control chars forbidden): {tok!r}",
        )
        if "=" in tok:
            k, v = tok.split("=", 1)
            require(bool(k), f"empty boot-arg key in --extra token: {tok!r}")
            overrides[k] = None if v in ("", "NONE") else v
        else:
            overrides[tok] = "1"
    return overrides


def update_boot_args(base_args: list[str], overrides: dict[str, str | None]) -> list[str]:
    out: list[str] = []
    seen: set[str] = set()
    for tok in base_args:
        key = tok.split("=", 1)[0]
        if key in overrides:
            val = overrides[key]
            if val is not None and key not in seen:
                out.append(f"{key}={val}")
                seen.add(key)
        else:
            out.append(tok)
    for key, val in overrides.items():
        if val is not None and key not in seen:
            out.append(f"{key}={val}")
            seen.add(key)
    return out


def validate_boot_arg_tokens(tokens: list[str], *, is_prod: bool, watchdog: int | None = None) -> None:
    """Enforce audio/chime/prod fail-closed policy on tokenized XNU boot-args."""
    for tok in tokens:
        k, sep, v = tok.partition("=")
        if k == "tb376fc-audio-chime":
            if not sep or _parse_xnu_int_strict(tok, v) != 0:
                raise SystemExit(f"FATAL: forbidden chime boot-arg: {tok}")
        if k == "tb376fc-audio":
            if sep and _parse_xnu_int_strict(tok, v) == 2:
                raise SystemExit(f"FATAL: forbidden live audio boot-arg: {tok}")
        if not is_prod and k == "tb376fc-audio-hw-mute":
            if sep and _parse_xnu_int_strict(tok, v) != 1:
                raise SystemExit(f"FATAL: verify mode forbids disabling tb376fc-audio-hw-mute: {tok}")

    if is_prod:
        leaked = []
        for tok in tokens:
            k = tok.split("=", 1)[0]
            if k in PROD_FORBIDDEN_TEST_KEYS or any(k.startswith(pfx) for pfx in PROD_FORBIDDEN_TEST_PREFIXES):
                leaked.append("tb376fc-wifi-psk=<REDACTED>" if k == "tb376fc-wifi-psk" else tok)
        require(not leaked, f"prod mode forbids test/debug/mute boot-args: {leaked}")
    else:
        require("tb376fc-audio-hw-mute=1" in tokens, "verify mode missing tb376fc-audio-hw-mute=1")
        if watchdog is not None:
            require(f"tb376fc-loop-timeout={watchdog}" in tokens, f"verify mode missing tb376fc-loop-timeout={watchdog}")


def validate_packed_boot_img(
    boot_img: bytes,
    unixnu_toml_text: str,
    *,
    is_prod: bool,
    watchdog: int,
) -> None:
    """Post-pack fail-closed audit of both tokenized unixnu.toml boot-args and raw boot.img bytes."""
    toml_bytes = unixnu_toml_text.encode("utf-8")
    require(toml_bytes in boot_img, "POST-PACK ABORT: rendered unixnu.toml not found verbatim in boot.img")
    parsed = tomllib.loads(unixnu_toml_text)
    entries = parsed.get("entry") or []
    xnu_entries = [e for e in entries if isinstance(e, dict) and e.get("id") == "xnu"]
    require(len(xnu_entries) == 1 and isinstance(xnu_entries[0].get("args"), str), "POST-PACK ABORT: missing xnu entry args")
    tokens = xnu_entries[0]["args"].split()
    validate_boot_arg_tokens(tokens, is_prod=is_prod, watchdog=None if is_prod else watchdog)
    require("timebase-hz=24000000" in tokens and b"timebase-hz=24000000" in boot_img, "POST-PACK ABORT: missing timebase-hz=24000000")

    require(
        not re.search(rb"tb376fc-audio-chime=(?!(?:[+-]?(?:0[xXoObB]?)?0+)\b)\S+", boot_img),
        "POST-PACK ABORT: chime token found in boot.img",
    )
    require(
        not re.search(rb"tb376fc-audio=[+-]?(?:0[xXoObB]?)?0*2\b", boot_img),
        "POST-PACK ABORT: tb376fc-audio=2 found in boot.img",
    )
    if is_prod:
        for fk in PROD_FORBIDDEN_TEST_KEYS:
            require(f"{fk}=".encode("ascii") not in boot_img, f"PROD LEAK: {fk}= found in boot.img bytes")
        for pfx in PROD_FORBIDDEN_TEST_PREFIXES:
            require(pfx.encode("ascii") not in boot_img, f"PROD LEAK: {pfx}* found in boot.img bytes")
        require(b"libexec/tb376fc-e2e-probe" not in boot_img, "PROD LEAK: e2e-probe path found in boot.img bytes")
        require(b"libexec/vpu_vt_probe" not in boot_img, "PROD LEAK: vpu_vt_probe path found in boot.img bytes")
        require(b"usr/local/bin/vpu_decode_test" not in boot_img, "PROD LEAK: vpu_decode_test path found in boot.img bytes")
        require(b"libTb376fcVpuVTBridge" not in boot_img, "PROD LEAK: legacy VPU test bridge found in boot.img bytes")
    else:
        require(b"tb376fc-audio-hw-mute=1" in boot_img, "STRICT_SILENT_PASS: missing tb376fc-audio-hw-mute=1 in boot.img")
        require(f"tb376fc-loop-timeout={watchdog}".encode("ascii") in boot_img, "missing watchdog in boot.img")


def build_and_validate_boot_args(
    mode: str,
    watchdog: int,
    extra: list[str],
    persistent_storage: bool,
) -> tuple[list[str], str]:
    is_prod = mode == "prod"
    base = [tok for tok in DEFAULT_VERIFY_BOOT_ARGS if tok != "-apfs_shared_datavolume"]
    overrides: dict[str, str | None] = {
        "tb376fc-audio-chime": None,
        "tb376fc-audio": "1",
        "timebase-hz": "24000000",
    }
    if is_prod:
        for fk in PROD_FORBIDDEN_TEST_KEYS:
            overrides[fk] = None
    else:
        require(60 <= watchdog <= 7200, f"watchdog out of safe bounds (60..7200): {watchdog}")
        overrides["tb376fc-loop-timeout"] = str(watchdog)
        overrides["tb376fc-audio-hw-mute"] = "1"
        overrides["tb376fc-fbcap-preclean"] = "1"

    user_ov = parse_overrides(extra)
    if not is_prod:
        if "tb376fc-audio-hw-mute" in user_ov:
            hwm_v = user_ov["tb376fc-audio-hw-mute"]
            require(
                hwm_v is not None and _parse_xnu_int_strict(f"tb376fc-audio-hw-mute={hwm_v}", hwm_v) == 1,
                "verify mode forbids disabling tb376fc-audio-hw-mute",
            )
            user_ov["tb376fc-audio-hw-mute"] = "1"
        if "tb376fc-audio-chime" in user_ov and user_ov["tb376fc-audio-chime"] is not None:
            ch_v = user_ov["tb376fc-audio-chime"]
            require(
                _parse_xnu_int_strict(f"tb376fc-audio-chime={ch_v}", ch_v) == 0,
                "verify mode forbids tb376fc-audio-chime",
            )
        if "tb376fc-audio" in user_ov and user_ov["tb376fc-audio"] is not None:
            au_v = user_ov["tb376fc-audio"]
            require(
                _parse_xnu_int_strict(f"tb376fc-audio={au_v}", au_v) != 2,
                "verify mode forbids tb376fc-audio=2",
            )
        require(
            "tb376fc-loop-timeout" not in user_ov,
            "verify mode forbids overriding tb376fc-loop-timeout via --extra (use --watchdog instead)",
        )
    overrides.update(user_ov)

    args = update_boot_args(base, overrides)
    if persistent_storage and "-apfs_shared_datavolume" not in args:
        args.append("-apfs_shared_datavolume")

    validate_boot_arg_tokens(args, is_prod=is_prod, watchdog=None if is_prod else watchdog)

    args_str = " ".join(args)
    args_len = len(args_str.encode("ascii"))
    require(args_len <= 1023, f"BOOT_LINE_LENGTH overflow: {args_len}/1023 B")

    if is_prod:
        require(args_len <= PROD_MAX_BOOT_ARGS_BYTES, f"prod boot-args exceed {PROD_MAX_BOOT_ARGS_BYTES} B: {args_len}")
        gate = "PROD_CLEAN_NO_CHIME"
    else:
        gate = "STRICT_SILENT_PASS"

    return args, gate


# ---------------------------------------------------------------------------
# XNU overlay + ArmCpu + upstream support compilation
# ---------------------------------------------------------------------------

def audit_kernel_obj(
    obj: Path,
    *,
    nm: Path,
    otool: Path,
    objdump: Path,
    allow_mod_init: bool = False,
) -> None:
    if not allow_mod_init:
        ot = run_cmd([otool, "-l", obj]).stdout
        require("__mod_init_func" not in ot, f"forbidden __mod_init_func in {obj.name}")
    nm_u = {ln.strip() for ln in run_cmd([nm, "-j", "-u", obj]).stdout.splitlines() if ln.strip()}
    bad_stk = sorted(nm_u & STACK_CHK_FORBIDDEN)
    require(not bad_stk, f"forbidden stack-chk imports in {obj.name}: {bad_stk}")
    dis = run_cmd([objdump, "-d", "--no-show-raw-insn", obj]).stdout
    fp_hits: list[str] = []
    zva_hits: list[str] = []
    for ln in dis.splitlines():
        m = INSN_LINE_RE.match(ln)
        if not m:
            continue
        ins = m.group(1).strip()
        if DC_ZVA_RE.search(ins):
            zva_hits.append(ins)
        cleaned = re.sub(r"0x[0-9a-fA-F]+|<[^>]*>|//.*$", "", ins)
        if FP_SIMD_RE.search(cleaned):
            fp_hits.append(ins)
    require(not fp_hits, f"forbidden FP/SIMD in {obj.name}: {fp_hits[:3]}")
    require(not zva_hits, f"forbidden dc zva in {obj.name}: {zva_hits[:3]}")


def strip_mod_init_globalize(obj: Path, *, nm: Path, otool: Path, objcopy: Path, env: dict[str, str]) -> list[str]:
    ot = run_cmd([otool, "-l", obj], env=env).stdout
    if "__mod_init_func" not in ot and "__mod_term_func" not in ot:
        return []
    nm_out = run_cmd([nm, obj], env=env).stdout
    ctors: list[str] = []
    for ln in nm_out.splitlines():
        parts = ln.split()
        if len(parts) >= 3 and parts[1] == "t" and parts[2].startswith("__GLOBAL__sub_I_"):
            ctors.append(parts[2])
    ctors = sorted(set(ctors))
    cmd: list[object] = [
        objcopy,
        "--remove-section=__DATA,__mod_init_func",
        "--remove-section=__DATA_CONST,__mod_init_func",
        "--remove-section=__DATA,__mod_term_func",
        "--remove-section=__DATA_CONST,__mod_term_func",
    ]
    for sym in ctors:
        cmd.append(f"--globalize-symbol={sym}")
    cmd.extend([obj, obj])
    run_cmd(cmd, env=env)
    ot2 = run_cmd([otool, "-l", obj], env=env).stdout
    require("__mod_init_func" not in ot2 and "__mod_term_func" not in ot2, f"failed stripping mod_init in {obj.name}")
    return ctors


def apply_xnu_patch_series(
    xnu_src_orig: Path,
    work_xnu: Path,
    *,
    patch_bin: Path | str = "patch",
    patch_dir: Path | None = None,
    expected_count: int | None = 23,
) -> list[str]:
    """Copy only the files touched by patches/xnu/series into work_xnu and apply all patches at --fuzz=0."""
    resolved_patch_dir = patch_dir if patch_dir is not None else (REPO_ROOT / "patches/xnu")
    series = [
        ln.strip()
        for ln in (resolved_patch_dir / "series").read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.lstrip().startswith("#")
    ]
    if expected_count is not None:
        require(
            len(series) == expected_count,
            f"expected {expected_count} XNU patches in series, found {len(series)}",
        )

    # Pre-seed work_xnu with real copies for every patched file.
    touched_files: set[str] = set()
    for pname in series:
        ptxt = (resolved_patch_dir / pname).read_text(encoding="utf-8")
        for m in re.finditer(r"^\+\+\+ b/(.+)$", ptxt, re.M):
            touched_files.add(m.group(1))
    if patch_dir is None:
        touched_files.add("iokit/KernelConfigTables.cpp")

    work_xnu.mkdir(parents=True, exist_ok=True)
    for rel in sorted(touched_files):
        orig = xnu_src_orig / rel
        dst = work_xnu / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        if orig.is_file():
            shutil.copy2(orig, dst)

    # Probe reverse-application sequentially inside an isolated scratch copy so
    # even multi-patch hunks touching the same file reverse accurately.
    already_applied = True
    with tempfile.TemporaryDirectory(dir=str(work_xnu.parent), prefix=f".{work_xnu.name}-revprobe-") as probe_root_s:
        probe_xnu = Path(probe_root_s) / "xnu"
        shutil.copytree(work_xnu, probe_xnu, symlinks=True)
        for pname in reversed(series):
            pfile = resolved_patch_dir / pname
            probe = subprocess.run(
                [str(patch_bin), "-p1", "-R", "-f", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(pfile)],
                cwd=str(probe_xnu),
                stdin=subprocess.DEVNULL,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            if probe.returncode != 0:
                already_applied = False
                break
    if already_applied:
        return series

    for pname in series:
        pfile = resolved_patch_dir / pname
        res = subprocess.run(
            [str(patch_bin), "-p1", "-N", "-f", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(pfile)],
            cwd=str(work_xnu),
            stdin=subprocess.DEVNULL,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        require(res.returncode == 0, f"XNU patch failed (--fuzz=0): {pname}\n{res.stdout}")
    return series


def _work_xnu_overlay_include(inc_dir: str, work_xnu: Path, orig_xnu: Path) -> Path | None:
    """Return matching work_xnu/<subdir> when inc_dir points into orig_xnu or EXPORT_HDRS."""
    p = Path(inc_dir)
    for base_p, cand_p in ((orig_xnu, p), (orig_xnu.resolve(), p.resolve())):
        try:
            rel = cand_p.relative_to(base_p)
            ovl = work_xnu / rel
            if ovl.is_dir():
                return ovl
        except ValueError:
            pass
    parts = p.parts
    if len(parts) >= 2 and parts[-2] == "EXPORT_HDRS":
        ovl = work_xnu / parts[-1]
        if ovl.is_dir():
            return ovl
    return None


def _substitute_compiler_argv0(orig_cmd0: str, clang: Path, clangxx: Path) -> str:
    """Substitute recorded compiler argv[0] with the active resolved clang/clang++ binary."""
    return str(clangxx if "++" in Path(orig_cmd0).name else clang)


def compile_xnu_overlay_from_recipe(
    recipe_path: Path,
    src_file: Path,
    out_obj: Path,
    work_xnu: Path,
    orig_xnu: Path,
    *,
    clang: Path,
    clangxx: Path,
    extra_defs: dict[str, object],
    extra_flags: tuple[str, ...],
    force_include: Path | None,
    opt_override: str | None,
    env: dict[str, str],
) -> None:
    require(recipe_path.is_file(), f"missing XNU compile recipe: {recipe_path}")
    rec = json.loads(recipe_path.read_text(encoding="utf-8").strip().rstrip(","))
    orig_src = rec["file"]
    args = list(rec["arguments"])
    require(bool(args), f"empty arguments in XNU compile recipe: {recipe_path}")
    cmd: list[str] = []
    i = 0
    saw_fi = False
    while i < len(args):
        arg = args[i]
        if i == 0:
            cmd.append(_substitute_compiler_argv0(arg, clang, clangxx))
            i += 1
            continue
        if arg == orig_src:
            cmd.append(str(src_file))
            i += 1
            continue
        if arg == "-o":
            cmd.extend(["-o", str(out_obj)])
            i += 2
            continue
        if arg in ("-MF", "-MT", "-MQ", "-MJ"):
            i += 2
            continue
        if arg in ("-MD", "-MMD", "-MP"):
            i += 1
            continue
        if arg.startswith("-fstack-protector"):
            i += 1
            continue
        if arg == "-I" and i + 1 < len(args):
            ovl_inc = _work_xnu_overlay_include(args[i + 1], work_xnu, orig_xnu)
            if ovl_inc is not None:
                cmd.extend(["-I", str(ovl_inc)])
            cmd.extend(["-I", args[i + 1]])
            i += 2
            continue
        if arg.startswith("-I") and len(arg) > 2:
            ovl_inc = _work_xnu_overlay_include(arg[2:], work_xnu, orig_xnu)
            if ovl_inc is not None:
                cmd.extend(["-I", str(ovl_inc)])
            cmd.append(arg)
            i += 1
            continue
        if force_include is not None and arg == "-include" and i + 1 < len(args) and args[i + 1].endswith("owner-data-volume.h"):
            cmd.extend(["-include", str(force_include)])
            saw_fi = True
            i += 2
            continue
        if arg == "-D" and i + 1 < len(args) and args[i + 1].split("=", 1)[0] in extra_defs:
            i += 2
            continue
        if arg.startswith("-D") and arg[2:].split("=", 1)[0] in extra_defs:
            i += 1
            continue
        if opt_override is not None and arg in ("-O0", "-O1", "-O2", "-O3", "-Os", "-Oz"):
            cmd.append(opt_override)
            i += 1
            continue
        cmd.append(arg)
        i += 1

    if force_include is not None and not saw_fi:
        cmd.extend(["-include", str(force_include)])

    cmd.extend(["-iquote", str(src_file.parent), "-iquote", str(Path(orig_src).parent)])
    for k, v in extra_defs.items():
        cmd.extend(["-D", f"{k}={v}"])
    cmd.extend(extra_flags)
    for flg in ("-mgeneral-regs-only", "-fno-builtin", "-fno-stack-protector", "-g0"):
        if flg not in cmd:
            cmd.append(flg)
    cmd.extend([
        f"-ffile-prefix-map={work_xnu}=xnu",
        f"-ffile-prefix-map={orig_xnu}=xnu",
        "-fdebug-compilation-dir=.",
    ])
    run_cmd(cmd, cwd=Path(rec["directory"]), env=env)
    os.chmod(out_obj, 0o644)
    os.utime(out_obj, (0, 0))


def build_xnu_overlays_and_armcpu(
    unixnu_root: Path,
    tree_root: Path,
    ios_obj: Path,
    tmp: Path,
    *,
    clang: Path,
    clangxx: Path,
    ar: Path,
    nm: Path,
    otool: Path,
    objdump: Path,
    patch_bin: Path | str = "patch",
    root_uuid: str,
    cache_uuid: str,
    data_uuid: str,
    jobs: int,
    env: dict[str, str],
) -> tuple[dict[str, Path], Path, Path]:
    orig_xnu = tree_root / ".cache/xnu-work"
    work_xnu = tmp / "xnu-patched"
    apply_xnu_patch_series(orig_xnu, work_xnu, patch_bin=patch_bin)

    owner_hdr = tmp / "owner-data-volume.h"
    owner_hdr.write_text(
        "#ifndef XNU_OWNER_DATA_VOLUME_H\n"
        "#define XNU_OWNER_DATA_VOLUME_H\n"
        f'#define XNU_OWNER_ROOT_VOLUME_UUID "{root_uuid}"\n'
        f'#define XNU_OWNER_CACHE_VOLUME_UUID "{cache_uuid}"\n'
        f'#define XNU_OWNER_DATA_VOLUME_UUID "{data_uuid}"\n'
        "#endif\n",
        encoding="utf-8",
    )

    ovl_dir = tmp / "xnu-overlays"
    ovl_dir.mkdir(parents=True, exist_ok=True)
    fl_swaps: dict[str, Path] = {}

    def build_one_ovl(spec: tuple[str, str, str, dict[str, object], tuple[str, ...], bool, str | None, bool]) -> tuple[str, Path]:
        rel_src, rec_rel, fl_suf, defs, flags, allow_mi, opt_ov, needs_oh = spec
        src_p = work_xnu / rel_src
        out_o = ovl_dir / Path(fl_suf).name
        compile_xnu_overlay_from_recipe(
            ios_obj / rec_rel,
            src_p,
            out_o,
            work_xnu,
            orig_xnu,
            clang=clang,
            clangxx=clangxx,
            extra_defs=defs,
            extra_flags=flags,
            force_include=owner_hdr if needs_oh else None,
            opt_override=opt_ov,
            env=env,
        )
        audit_kernel_obj(out_o, nm=nm, otool=otool, objdump=objdump, allow_mod_init=allow_mi)
        return fl_suf, out_o

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as ex:
        futs = [ex.submit(build_one_ovl, sp) for sp in XNU_OVERLAY_SPECS]
        for fut in as_completed(futs):
            suf, obj_p = fut.result()
            fl_swaps[suf] = obj_p

    # Compile tb376fc_weak_defaults.c (from patch 0008 -> writable __DATA _arm64_platform_sleep_hook)
    wd_src = work_xnu / "osfmk/arm64/tb376fc_weak_defaults.c"
    require(wd_src.is_file(), f"missing patched weak defaults source: {wd_src}")
    wd_obj = ovl_dir / "tb376fc_weak_defaults.o"
    run_cmd(
        [
            clang,
            f"--target={TARGET_TRIPLE}",
            "-arch", "arm64e",
            "-fptrauth-function-pointer-type-discrimination",
            "-mbranch-protection=bti",
            "-mkernel", "-O2", "-g0", "-c",
            "-mgeneral-regs-only", "-fno-builtin", "-fno-stack-protector", "-fno-common",
            "-Wall", "-Wextra", "-Werror",
            f"-ffile-prefix-map={work_xnu}=xnu",
            wd_src, "-o", wd_obj,
        ],
        env=env,
    )
    audit_kernel_obj(wd_obj, nm=nm, otool=otool, objdump=objdump, allow_mod_init=False)

    # Patch & compile ArmCpu (patches/unixnu/submodules/drivers-ArmCpu.patch).
    # Support all three valid UniXNU checkout states:
    #   1. Already has full drivers-ArmCpu.patch applied -> skip re-patching cleanly.
    #   2. Has only the multi-range GICv3 mapGic hunk applied -> apply remaining hunks at --fuzz=0.
    #   3. Unpatched upstream ArmCpu@7620b65 -> apply full patch at --fuzz=0.
    arm_work = tmp / "armcpu-work"
    arm_work.mkdir(parents=True, exist_ok=True)
    arm_src_p = arm_work / "ArmCpu.cpp"
    shutil.copy2(unixnu_root / "drivers/ArmCpu/ArmCpu.cpp", arm_src_p)
    arm_patch = REPO_ROOT / "patches/unixnu/submodules/drivers-ArmCpu.patch"
    require(arm_patch.is_file(), f"missing ArmCpu patch: {arm_patch}")
    arm_markers = (
        "unsigned matches = 0;",
        "armcpu_smp_step[logicalId] < 2",
        "CleanPoC_Dcache ();",
        "cleanToMemory (bootstrap_pagetables, 0x18000);",
    )
    arm_txt = arm_src_p.read_text(encoding="utf-8")
    if not all(marker in arm_txt for marker in arm_markers):
        patch_to_apply = arm_patch
        if "unsigned matches = 0;" in arm_txt and "ranges->getLength () % sizeof (bus) == 0" in arm_txt:
            raw_patch = arm_patch.read_text(encoding="utf-8")
            parts = re.split(r"(?m)(?=^@@ )", raw_patch)
            kept = [parts[0]] + [h for h in parts[1:] if "unsigned matches = 0;" not in h]
            patch_to_apply = arm_work / "drivers-ArmCpu-filtered.patch"
            patch_to_apply.write_text("".join(kept), encoding="utf-8")
        res = subprocess.run(
            [str(patch_bin), "-p1", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(patch_to_apply)],
            cwd=str(arm_work),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        require(res.returncode == 0, f"ArmCpu patch failed:\n{res.stdout}")
    patched_arm = arm_src_p.read_text(encoding="utf-8")
    for marker in arm_markers:
        require(marker in patched_arm, f"ArmCpu post-patch invariant missing: {marker}")

    cc_json = tree_root / "build/armcpu/compile-command.json"
    require(cc_json.is_file(), f"missing ArmCpu compile-command.json: {cc_json}")
    arm_args = list(json.loads(cc_json.read_text(encoding="utf-8")))
    require(bool(arm_args), f"empty ArmCpu compile-command.json: {cc_json}")
    arm_obj = arm_work / "ArmCpu.o"
    arm_cmd: list[str] = []
    i = 0
    while i < len(arm_args):
        tok = arm_args[i]
        if i == 0:
            arm_cmd.append(_substitute_compiler_argv0(tok, clang, clangxx))
            i += 1
            continue
        if tok.endswith("/ArmCpu.cpp"):
            arm_cmd.append(str(arm_work / "ArmCpu.cpp"))
            i += 1
            continue
        if tok == "-o":
            arm_cmd.extend(["-o", str(arm_obj)])
            i += 2
            continue
        if tok.startswith("-fstack-protector"):
            i += 1
            continue
        arm_cmd.append(tok)
        i += 1
    arm_cmd.extend([
        "-Wno-missing-designated-field-initializers",
        "-Wno-unused-but-set-global",
        "-mgeneral-regs-only",
        "-fno-builtin",
        "-fno-stack-protector",
        "-g0",
        "-I", str(unixnu_root / "drivers/ArmCpu"),
        f"-ffile-prefix-map={arm_work}=armcpu",
    ])
    run_cmd(arm_cmd, cwd=ios_obj / "iokit/DEVELOPMENT", env=env)
    audit_kernel_obj(arm_obj, nm=nm, otool=otool, objdump=objdump, allow_mod_init=True)
    os.chmod(arm_obj, 0o644)
    os.utime(arm_obj, (0, 0))

    arm_ar = ovl_dir / "libArmCpu_tb376fc.a"
    run_cmd([ar, "rcs", arm_ar, arm_obj], env=env)
    return fl_swaps, wd_obj, arm_ar


def render_patched_native_ram_block(src_path: Path) -> str:
    txt = src_path.read_text(encoding="utf-8")
    decl_target = "  bool start(IOService *) override;"
    require(txt.count(decl_target) == 1, "NativeRamBlock::start decl anchor mismatch")
    txt = txt.replace(decl_target, "  bool importAndPublish();\n  bool start(IOService *) override;", 1)

    start_target = (
        "bool NativeRamBlock::start(IOService *provider)\n"
        "{\n"
        "  if (!IOBlockStorageDevice::start(provider)) return false;\n"
    )
    require(txt.count(start_target) == 1, "NativeRamBlock::start def anchor mismatch")
    start_repl = """extern "C" {
extern bool tb376fc_ufs_data_boot_arg_enabled(void);
extern volatile int32_t tb376fc_ufs_data_decision;
extern int tb376fc_ufs_data_seed_info(IOService *provider, uint64_t *outBase, uint64_t *outBytes, uint8_t outHash[32]);
}

static NativeRamBlock *gDeferredNativeRamBlock = nullptr;
static uint32_t gDeferredRamSpin = 0;
static uint32_t gPackedRamDiskReleased = 0;

static inline void lockDeferredRam(void) {
  while (__atomic_test_and_set(&gDeferredRamSpin, __ATOMIC_ACQUIRE)) {}
}
static inline void unlockDeferredRam(void) {
  __atomic_clear(&gDeferredRamSpin, __ATOMIC_RELEASE);
}

static void releasePackedRamDiskOnce(void)
{
  if (__atomic_exchange_n(&gPackedRamDiskReleased, 1u, __ATOMIC_ACQ_REL) != 0u) {
    return;
  }
  uint32_t release = 0;
  if (PE_parse_boot_argn("boot-payload-release", &release, sizeof(release)) && release == 1 && ml_static_mfree_prepare) {
    IORegistryEntry *mm = IORegistryEntry::fromPath("/chosen/memory-map", gIODTPlane);
    if (mm) {
      OSData *packed = OSDynamicCast(OSData, mm->getProperty("PackedRAMDisk"));
      uint64_t physical = 0, bytes = 0;
      if (packed && packed->getLength() == 16) {
        memcpy(&physical, packed->getBytesNoCopy(), 8);
        memcpy(&bytes, static_cast<const uint8_t *>(packed->getBytesNoCopy()) + 8, 8);
      }
      mm->release();
      if (bytes && bytes <= INT32_MAX && !(physical & 4095) &&
          physical >= gPhysBase && bytes <= gPhysSize && physical - gPhysBase <= gPhysSize - bytes &&
          ml_static_mfree_prepare(ml_static_ptovirt(physical), bytes)) {
        IODTFreeLoaderInfo("PackedRAMDisk", reinterpret_cast<void *>(physical), static_cast<int>(bytes));
        native_ram_block_seed_released = static_cast<uint32_t>(bytes >> 12);
      }
    }
  }
}

extern "C" void tb376fc_native_ram_block_activate_fallback(void)
{
  lockDeferredRam();
  NativeRamBlock *ram = gDeferredNativeRamBlock;
  gDeferredNativeRamBlock = nullptr;
  unlockDeferredRam();
  if (ram) {
    (void)ram->importAndPublish();
    ram->release();
  }
}

extern "C" void tb376fc_native_ram_block_discard_deferred(void)
{
  lockDeferredRam();
  NativeRamBlock *ram = gDeferredNativeRamBlock;
  gDeferredNativeRamBlock = nullptr;
  unlockDeferredRam();
  releasePackedRamDiskOnce();
  if (ram) {
    ram->release();
  }
}

bool NativeRamBlock::start(IOService *provider)
{
  if (!IOBlockStorageDevice::start(provider)) return false;
  if (tb376fc_ufs_data_boot_arg_enabled()) {
    const int32_t dec = __atomic_load_n(&tb376fc_ufs_data_decision, __ATOMIC_ACQUIRE);
    if (dec == 1) {
      releasePackedRamDiskOnce();
      return false;
    }
    if (dec == 0) {
      lockDeferredRam();
      const int32_t dec2 = __atomic_load_n(&tb376fc_ufs_data_decision, __ATOMIC_ACQUIRE);
      if (dec2 == 0) {
        retain();
        gDeferredNativeRamBlock = this;
        unlockDeferredRam();
        return true;
      }
      unlockDeferredRam();
      if (dec2 == 1) {
        releasePackedRamDiskOnce();
        return false;
      }
    }
  }
  return importAndPublish();
}

bool NativeRamBlock::importAndPublish()
{
"""
    txt = txt.replace(start_target, start_repl, 1)

    sel_old = (
        "static int selectVolumeSeed(const char *uuid, dev_t *device, char *path, size_t size,\n"
        "    uint64_t *seedBase,uint64_t *seedBytes,uint8_t seedDigest[32])\n"
        "{\n"
        "  if (!uuid || strlen(uuid) != 36 || !device || !path || size < 6) return 0;\n"
        "  *device = NODEV;\n"
        "  path[0] = 0;"
    )
    require(txt.count(sel_old) == 1, "NativeRamBlock selectVolumeSeed anchor mismatch")
    old_end = txt.index('extern "C" int native_ram_block_volume_device')
    old_block = txt[txt.index(sel_old) : old_end]

    sel_new = """static int selectVolumeSeed(const char *uuid, dev_t *device, char *path, size_t size,
    uint64_t *seedBase,uint64_t *seedBytes,uint8_t seedDigest[32])
{
  if (!uuid || strlen(uuid) != 36 || !device || !path || size < 6) return 0;
  *device = NODEV;
  path[0] = 0;

  uint64_t deadline = 0;
  clock_interval_to_deadline(15000, kMillisecondScale, &deadline);
  for (;;) {
    OSDictionary *matching = IOService::serviceMatching("IOMedia");
    OSDictionary *properties = OSDictionary::withCapacity(1);
    OSString *wanted = OSString::withCString(uuid);
    if (!matching || !properties || !wanted) {
      OSSafeReleaseNULL(wanted); OSSafeReleaseNULL(properties); OSSafeReleaseNULL(matching);
      return 0;
    }
    bool ready = properties->setObject("UUID", wanted) && matching->setObject("IOPropertyMatch", properties);
    wanted->release(); properties->release();
    OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
    matching->release();
    if (iterator) {
      bool selected = false;
      unsigned matches = 0;
      dev_t candidate = NODEV;
      char candidatePath[64] = {};
      uint64_t base = 0, bytes = 0;
      uint8_t hash[32] = {};
      while (OSObject *object = iterator->getNextObject()) {
        IOService *media = OSDynamicCast(IOService, object);
        if (!media) continue;
        if (++matches != 1) { selected = false; break; }
        OSString *identity = OSDynamicCast(OSString, media->getProperty("UUID"));
        OSString *name = OSDynamicCast(OSString, media->getProperty(kIOBSDNameKey));
        OSNumber *mjr = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMajorKey));
        OSNumber *mnr = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMinorKey));
        if (!identity || strcmp(identity->getCStringNoCopy(), uuid) || !name || !mjr || !mnr ||
            !name->getLength() || name->getLength() >= sizeof(candidatePath) - 6 || name->getLength() >= size - 6 ||
            mjr->unsigned64BitValue() > 255 || mnr->unsigned64BitValue() > 0xffffff) continue;
        unsigned depth = 0;
        for (IOService *provider = media; provider && depth++ < 64; provider = provider->getProvider()) {
          int ufsData = tb376fc_ufs_data_seed_info(provider, &base, &bytes, hash);
          if (ufsData == 1) {
            candidate = static_cast<dev_t>(makedev(mjr->unsigned32BitValue(), mnr->unsigned32BitValue()));
            snprintf(candidatePath, sizeof(candidatePath), "/dev/%s", name->getCStringNoCopy());
            selected = true;
            break;
          }
          NativeRamBlock *ram = OSDynamicCast(NativeRamBlock, provider);
          if (!ram) continue;
          ram->attachStore();
          if (!ram->seedInfo(&base, &bytes, hash)) continue;
          candidate = static_cast<dev_t>(makedev(mjr->unsigned32BitValue(), mnr->unsigned32BitValue()));
          snprintf(candidatePath, sizeof(candidatePath), "/dev/%s", name->getCStringNoCopy());
          selected = true;
          break;
        }
      }
      iterator->release();
      if (selected && matches == 1) {
        *device = candidate;
        strlcpy(path, candidatePath, size);
        if (seedBase) *seedBase = base;
        if (seedBytes) *seedBytes = bytes;
        if (seedDigest) memcpy(seedDigest, hash, 32);
        return 1;
      }
    }
    if (mach_absolute_time() >= deadline) break;
    IOSleep(10);
  }
  return 0;
}

"""
    return txt.replace(old_block, sel_new, 1)


def render_ram_block_weak_defaults(src_path: Path) -> str:
    seen: set[str] = set()
    lines: list[str] = []
    for raw_line in src_path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if line.startswith("#") or line.startswith("//"):
            continue
        if not line.endswith("__attribute__((weak_import));"):
            continue
        decl = line[: -len("__attribute__((weak_import));")]
        if decl.startswith("extern "):
            decl = decl[len("extern ") :].strip()
        if decl.startswith('"C"'):
            decl = decl[len('"C"') :].strip()
        decl = decl.replace("__attribute__((weak_import))", "").strip()
        call = re.match(r"^(.*?[\s*])([A-Za-z_]\w*)\s*\((.*)\)$", decl)
        if call and "(*" not in decl.split(call.group(2))[0]:
            ret = call.group(1).strip()
            name = call.group(2)
            if name in seen:
                continue
            seen.add(name)
            body = "" if ret == "void" else (" return false;" if ret == "bool" else (' return "";' if ret.replace(" ", "") in ("constchar*", "char*") else " return 0;"))
            lines.append(f'extern "C" __attribute__((weak, visibility("hidden"))) {decl} {{{body} }}')
    return (
        "// SPDX-License-Identifier: BSD-2-Clause-Patent\n"
        "#include <stdint.h>\n"
        "#include <mach/vm_types.h>\n"
        + "\n".join(lines)
        + "\n"
    )


def build_upstream_support_archive(
    unixnu_root: Path,
    tree_root: Path,
    ios_obj: Path,
    tmp: Path,
    *,
    clang: Path,
    ar: Path,
    nm: Path,
    otool: Path,
    objcopy: Path,
    objdump: Path,
    env: dict[str, str],
) -> Path:
    """Compile the 8 UniXNU-side support units cleanly into libtb376fc_unixnu_support.a."""
    sup_dir = tmp / "unixnu-support"
    sup_dir.mkdir(parents=True, exist_ok=True)

    # Locate IOStorageFamily IOBlockStorageDevice.cpp inside tree/refer or out/feeds/
    refer_ioblk = tree_root / "refer/IOStorageFamily/IOBlockStorageDevice.cpp"
    feed_cands: list[Path] = [refer_ioblk] if refer_ioblk.is_file() else []
    if not feed_cands and len(tree_root.parents) > 3:
        feed_cands = sorted((tree_root.parents[3] / "feeds").glob("IOStorageFamily-*/IOBlockStorageDevice.cpp"))
    if not feed_cands:
        feed_cands = sorted((unixnu_root / "out/feeds").glob("IOStorageFamily-*/IOBlockStorageDevice.cpp"))
    require(bool(feed_cands), f"missing IOStorageFamily IOBlockStorageDevice.cpp under {tree_root / 'refer'} or {unixnu_root / 'out/feeds'}")
    orig_ioblk = feed_cands[0].read_text(encoding="utf-8")
    macro = "OSDefineMetaClassAndAbstractStructors(IOBlockStorageDevice,IOService)"
    require(orig_ioblk.count(macro) == 1, "IOBlockStorageDevice.cpp macro anchor mismatch")
    ioblk_src = sup_dir / "IOBlockStorageDevice.cpp"
    ioblk_src.write_text(
        orig_ioblk.replace(
            macro,
            'extern "C" const OSMetaClass *native_source_storage_parent(void);\n'
            "OSDefineMetaClassWithInit(IOBlockStorageDevice, IOService, )\n"
            "IOBlockStorageDevice::MetaClass::MetaClass()\n"
            '    : OSMetaClass("UniXNUBlockStorageDevice", native_source_storage_parent(), sizeof(IOBlockStorageDevice)) {}\n'
            "OSDefineAbstractStructors(IOBlockStorageDevice, IOService)\n"
            "OSDefineOperatorMethods(IOBlockStorageDevice)\n",
            1,
        ),
        encoding="utf-8",
    )

    ram_orig = unixnu_root / "drivers/RamBlock/NativeRamBlock.cpp"
    ram_src = sup_dir / "NativeRamBlock.cpp"
    ram_src.write_text(render_patched_native_ram_block(ram_orig), encoding="utf-8")
    ram_wd_src = sup_dir / "NativeRamBlockWeakDefaults.cpp"
    ram_wd_src.write_text(render_ram_block_weak_defaults(ram_orig), encoding="utf-8")

    # Parse clean XNU C++ and OSFMK C compile recipes
    import build as tb_build  # local tools/build.py

    xnu_ctx = tb_build.discover_xnu_context(unixnu_root, ios_obj)
    gop_override = os.environ.get("UNIXNU_GOP_INCLUDE_DIR", "").strip()
    gop_inc_args = ["-isystem", gop_override] if gop_override else []
    common_inc = [
        "-isystem", str(tree_root / ".cache/xnu-work/osfmk"),
        "-isystem", str(tree_root / "build/storage-abi/include"),
        "-isystem", str(unixnu_root / "kits/VerifiedRoot/include"),
        "-isystem", str(unixnu_root / "drivers/RamBlock"),
        *gop_inc_args,
        "-isystem", str(unixnu_root / "drivers/GopFramebuffer"),
        "-isystem", str(unixnu_root / "drivers/QcomGeniSpi"),
        "-isystem", str(unixnu_root / "drivers/SoftwareAES"),
        "-isystem", str(unixnu_root / "drivers/AppleKeyStoreState"),
    ]
    common_safe = [
        "-mgeneral-regs-only",
        "-fno-builtin",
        "-fno-stack-protector",
        "-g0",
        "-Wno-error",
        "-Wno-missing-designated-field-initializers",
        "-Wno-unused-but-set-global",
        "-Wno-deprecated-declarations",
        "-Wno-unused-parameter",
        f"-ffile-prefix-map={unixnu_root}=unixnu",
        f"-ffile-prefix-map={sup_dir}=support",
    ]

    units: list[tuple[str, Path, str, bool, list[str]]] = [
        ("GeniSpi", unixnu_root / "drivers/QcomGeniSpi/GeniSpi.c", "c", False, []),
        ("xnu_crypto", unixnu_root / "kits/VerifiedRoot/adapters/xnu_crypto.c", "c", False, []),
        ("IOBlockStorageDevice", ioblk_src, "cpp", True, ["-DNATIVE_VERIFIED_BLOCK=1", "-DXNU_NATIVE_RAM_BLOCK=1"]),
        ("NativeRamBlock", ram_src, "cpp", True, ["-DNATIVE_VERIFIED_BLOCK=1", "-DXNU_NATIVE_RAM_BLOCK=1"]),
        ("NativeRamBlockWeakDefaults", ram_wd_src, "cpp", False, ["-DNATIVE_VERIFIED_BLOCK=1", "-DXNU_NATIVE_RAM_BLOCK=1"]),
        ("NativeAES", unixnu_root / "drivers/SoftwareAES/NativeAES.cpp", "cpp", True, []),
        ("NativeKeyStoreEvents", unixnu_root / "drivers/AppleKeyStoreState/NativeKeyStoreEvents.cpp", "cpp", True, []),
        ("NativeGOPPresenter", unixnu_root / "drivers/GopFramebuffer/NativeGOPPresenter.cpp", "cpp", True, []),
    ]

    objs: list[Path] = []
    for name, src, kind, is_late, extra_defs in units:
        require(src.is_file(), f"missing upstream support source: {src}")
        obj = sup_dir / f"{name}.o"
        if kind == "c":
            cmd: list[object] = [clang, *xnu_ctx.osfmk_c_flags, *common_safe, *extra_defs, *common_inc, "-c", src, "-o", obj]
            cwd = xnu_ctx.osfmk_c_cwd
        else:
            cmd = [clang, *xnu_ctx.cxx_flags, *common_safe, *extra_defs, *common_inc, "-c", src, "-o", obj]
            cwd = xnu_ctx.cxx_cwd
        run_cmd(cmd, cwd=cwd, env=env)
        if is_late:
            strip_mod_init_globalize(obj, nm=nm, otool=otool, objcopy=objcopy, env=env)
        audit_kernel_obj(obj, nm=nm, otool=otool, objdump=objdump, allow_mod_init=False)
        os.chmod(obj, 0o644)
        os.utime(obj, (0, 0))
        objs.append(obj)

    out_ar = sup_dir / "libtb376fc_unixnu_support.a"
    run_cmd([ar, "rcs", out_ar, *[str(o) for o in sorted(objs)]], env=env)
    return out_ar


# ---------------------------------------------------------------------------
# Firmware & manifest binary blob assembly (external --firmware-dir / --assets-dir)
# ---------------------------------------------------------------------------

def assemble_blobs_archive(
    firmware_dir: Path,
    shngext1: Path,
    shngdat1: Path,
    shngfw01: Path,
    tmp: Path,
    *,
    clang: Path,
    ar: Path,
    env: dict[str, str],
) -> Path:
    blob_dir = tmp / "blobs"
    blob_dir.mkdir(parents=True, exist_ok=True)

    # Validate manifest headers
    for p, magic in ((shngext1, b"SHNGEXT1"), (shngdat1, b"SHNGDAT1"), (shngfw01, b"SHNGFW01")):
        raw = p.read_bytes()
        require(len(raw) >= 96 and raw[:8] == magic, f"invalid {magic.decode()} blob: {p} (len={len(raw)})")

    # (filename_or_path, data_sym, size_sym, size_width_bits, section)
    # Section split balances XNU fileset segment ceilings (__TEXT hole, __DATA_CONST, __TEXT_EXEC):
    # - GPU + Touch firmware -> __TEXT,__const
    # - Bluetooth firmware   -> __TEXT_EXEC,__const (read-only executable segment)
    # - Storage manifests    -> __DATA_CONST,__const
    specs: list[tuple[Path, str, str, int, str]] = [
        (firmware_dir / "gpu_gmu.bin", "_tb376fc_gpu_gmu_bin", "_tb376fc_gpu_gmu_bin_len", 32, "__TEXT,__const"),
        (firmware_dir / "gpu_sqe.fw", "_tb376fc_gpu_sqe_fw", "_tb376fc_gpu_sqe_fw_len", 32, "__TEXT,__const"),
        (firmware_dir / "gpu_aqe.fw", "_tb376fc_gpu_aqe_fw", "_tb376fc_gpu_aqe_fw_len", 32, "__TEXT,__const"),
        (firmware_dir / "gpu_zap.mbn", "_tb376fc_gpu_zap_mbn", "_tb376fc_gpu_zap_mbn_len", 32, "__TEXT,__const"),
        (firmware_dir / "bt_tlv.bin", "_tb376fc_orne_fw_tlv", "_tb376fc_orne_fw_tlv_len", 32, "__TEXT_EXEC,__const"),
        (firmware_dir / "bt_nvm.bin", "_tb376fc_orne_fw_nvm", "_tb376fc_orne_fw_nvm_len", 32, "__TEXT_EXEC,__const"),
        (firmware_dir / "bt_ver.bin", "_tb376fc_orne_fw_ver", "_tb376fc_orne_fw_ver_len", 32, "__TEXT_EXEC,__const"),
        (firmware_dir / "touch_novatek.bin", "_tb376fc_novatek_fw_blob", "_tb376fc_novatek_fw_bytes", 64, "__TEXT,__const"),
        (firmware_dir / "qsh_sensor_registry.bin", "_tb376fc_qsh_reg_blob", "_tb376fc_qsh_reg_bytes", 64, "__TEXT,__const"),
        (firmware_dir / "aw882xx_acf.bin", "_tb376fc_audio_acf_bin", "_tb376fc_audio_acf_bin_len", 32, "__DATA_CONST,__const"),
        (shngext1, "_tb376fc_shngext1_blob", "_tb376fc_shngext1_bytes", 64, "__DATA_CONST,__const"),
        (shngdat1, "_tb376fc_shngdat1_blob", "_tb376fc_shngdat1_bytes", 64, "__DATA_CONST,__const"),
        (shngfw01, "_tb376fc_shngfw01_blob", "_tb376fc_shngfw01_bytes", 64, "__DATA_CONST,__const"),
    ]

    lines: list[str] = []
    for path, data_sym, size_sym, bits, section in specs:
        require(path.is_file(), f"missing external firmware/manifest blob: {path}")
        size = path.stat().st_size
        require(size > 0, f"empty blob: {path}")
        lines.extend([
            f".section {section}",
            ".p2align 3",
            f".globl {data_sym}",
            f"{data_sym}:",
            f'.incbin "{path.resolve()}"',
            ".p2align 3",
            f".globl {size_sym}",
            f"{size_sym}:",
            f".quad {size}" if bits == 64 else f".long {size}",
            "",
        ])

    asm_p = blob_dir / "external_blobs.S"
    obj_p = blob_dir / "external_blobs.o"
    asm_p.write_text("\n".join(lines), encoding="utf-8")
    run_cmd([clang, f"--target={TARGET_TRIPLE}", "-arch", "arm64e", "-mios-version-min=27.0", "-c", asm_p, "-o", obj_p], env=env)
    os.chmod(obj_p, 0o644)
    os.utime(obj_p, (0, 0))
    ar_p = blob_dir / "libtb376fc_external_blobs.a"
    run_cmd([ar, "rcs", ar_p, obj_p], env=env)
    return ar_p


# ---------------------------------------------------------------------------
# NGPUADD2, TrustCache v2, ADT, ZBoot, FAT32, DynamicBoot, Android boot.img v4
# ---------------------------------------------------------------------------

def pack_ngpuadd2(entries: list[tuple[str, int, bytes]]) -> bytes:
    body = bytearray()
    for name, mode, data in entries:
        enc = name.encode("utf-8") + b"\x00"
        require(2 <= len(enc) <= 160, f"invalid NGPUADD2 path length: {name!r}")
        packed = zlib.compress(data, 9)
        body.extend(struct.pack("<IIQQ", len(enc), mode, len(data), len(packed)))
        body.extend(_pad8(enc))
        body.extend(_pad8(packed))
    return struct.pack("<8sIIQ", b"NGPUADD2", len(entries), 0, 24 + len(body)) + bytes(body)


def validate_ngpuadd2(blob: bytes, label: str) -> tuple[int, set[str]]:
    require(len(blob) >= 24 and blob[:8] == b"NGPUADD2", f"{label}: invalid NGPUADD2 magic/length")
    count, rsv, total = struct.unpack_from("<IIQ", blob, 8)
    require(rsv == 0 and total == len(blob) and 1 <= count <= 4096, f"{label}: bad NGPUADD2 header")
    at = 24
    names: set[str] = set()
    for i in range(count):
        require(len(blob) - at >= 24, f"{label}: truncated entry {i}")
        nb, mode, _size, packed = struct.unpack_from("<IIQQ", blob, at)
        at += 24
        npad = (nb + 7) & ~7
        spad = (packed + 7) & ~7
        require(2 <= nb <= 160 and len(blob) - at >= npad + spad, f"{label}: bad entry {i}")
        raw_name = blob[at : at + nb]
        require(raw_name[-1] == 0 and 0 not in raw_name[:-1], f"{label}: non-NUL name at {i}")
        name = raw_name[:-1].decode("utf-8")
        require(not name.startswith("/") and ".." not in name and (mode & ~0o777) == 0 and packed > 0, f"{label}: unsafe entry {name!r}")
        require(len(f"/private/var/ngpu/{name}") < 192, f"{label}: path too long: {name}")
        names.add(name)
        at += npad + spad
    require(at == len(blob), f"{label}: trailing bytes")
    return count, names


def merge_ngpuadd2(base_blob: bytes, extra_blob: bytes) -> tuple[bytes, dict[str, int]]:
    c1, n1 = validate_ngpuadd2(base_blob, "base_ngpuadd2")
    c2, n2 = validate_ngpuadd2(extra_blob, "extra_ngpuadd2")
    overlap = n1 & n2
    require(not overlap, f"overlapping NGPUADD2 paths: {sorted(overlap)[:5]}")
    merged_count = c1 + c2
    require(merged_count <= 4096, f"merged NGPUADD2 count exceeds 4096: {merged_count}")
    body = base_blob[24:] + extra_blob[24:]
    merged = struct.pack("<8sIIQ", b"NGPUADD2", merged_count, 0, 24 + len(body)) + body
    validate_ngpuadd2(merged, "merged_ngpuadd2")
    return merged, {"base_entries": c1, "extra_entries": c2, "merged_entries": merged_count, "merged_bytes": len(merged)}


def recompress_ngpuadd2_lossless(blob: bytes) -> tuple[bytes, dict[str, int]]:
    count, orig_names = validate_ngpuadd2(blob, "recompress_in")
    at = 24
    out_chunks = bytearray()
    recompressed = 0
    for _ in range(count):
        nb, mode, size, packed = struct.unpack_from("<IIQQ", blob, at)
        at += 24
        npad = (nb + 7) & ~7
        spad = (packed + 7) & ~7
        name_padded = blob[at : at + npad]
        orig_payload = blob[at + npad : at + npad + packed]
        at += npad + spad
        new_payload = orig_payload
        try:
            raw = zlib.decompress(orig_payload)
            if len(raw) == size:
                cand = zlib.compress(raw, level=9)
                if len(cand) < len(orig_payload):
                    require(zlib.decompress(cand) == raw, "NGPUADD2 lossless verify failed")
                    new_payload = cand
                    recompressed += 1
        except zlib.error:
            pass
        new_packed = len(new_payload)
        out_chunks += struct.pack("<IIQQ", nb, mode, size, new_packed)
        out_chunks += name_padded
        out_chunks += _pad8(new_payload)
    out_blob = struct.pack("<8sIIQ", b"NGPUADD2", count, 0, 24 + len(out_chunks)) + bytes(out_chunks)
    c2, n2 = validate_ngpuadd2(out_blob, "recompress_out")
    require(c2 == count and n2 == orig_names, "NGPUADD2 recompress name mismatch")
    return out_blob, {
        "orig_bytes": len(blob),
        "new_bytes": len(out_blob),
        "saved_bytes": len(blob) - len(out_blob),
        "entries_recompressed": recompressed,
        "entries_total": count,
    }


def _parse_v2_tc_module(mod: bytes) -> tuple[bytes, dict[bytes, tuple[int, int, int]]]:
    require(len(mod) >= 24, f"truncated trustcache module ({len(mod)} B)")
    ver, uuid_b, num = struct.unpack_from("<I16sI", mod, 0)
    require(ver == 2 and len(mod) == 24 + 24 * num, f"bad v2 trustcache module ver={ver} len={len(mod)} num={num}")
    entries: dict[bytes, tuple[int, int, int]] = {}
    prev: bytes | None = None
    for i in range(num):
        cd, ht, fl, cat = struct.unpack_from("<20sBBH", mod, 24 + 24 * i)
        require(prev is None or prev < cd, f"unsorted trustcache at {i}")
        prev = cd
        entries[cd] = (ht, fl, cat)
    return uuid_b, entries


def _load_extra_cdhashes(extra_path: Path) -> dict[bytes, tuple[int, int, int]]:
    out: dict[bytes, tuple[int, int, int]] = {}
    if extra_path.suffix.lower() == ".json":
        obj = json.loads(extra_path.read_text(encoding="utf-8"))
        if isinstance(obj, list):
            items = obj
        elif isinstance(obj, dict):
            items = obj.get("entries") or obj.get("cdhashes") or obj.get("cdhashes_hex") or []
            if not items and isinstance(obj.get("binaries"), list):
                items = [b["cdhash"] for b in obj["binaries"] if isinstance(b, dict) and b.get("cdhash")]
        else:
            items = []
        for it in items:
            if isinstance(it, str):
                cd = bytes.fromhex(it.strip())
                ht, fl, cat = 2, 0, 0
            elif isinstance(it, dict):
                cd = bytes.fromhex(str(it.get("cdhash") or it.get("hash") or "").strip())
                ht = int(it.get("hash_type", it.get("ht", 2)))
                fl = int(it.get("flags", it.get("fl", 0)))
                cat = int(it.get("constraint_category", it.get("category", it.get("cat", 0))))
            else:
                raise SystemExit(f"FATAL: unsupported trustcache entry in {extra_path}: {it!r}")
            require(len(cd) == 20, f"bad CDHash length in {extra_path}")
            out[cd] = (ht, fl, cat)
        return out
    _, ents = _parse_v2_tc_module(extra_path.read_bytes())
    return ents


def merge_v2_trustcache_bundle(base_bundle: bytes, extra_entries: dict[bytes, tuple[int, int, int]]) -> tuple[bytes, dict[str, int]]:
    require(len(base_bundle) >= 8, "truncated trustcache bundle")
    (count,) = struct.unpack_from("<I", base_bundle, 0)
    require(1 <= count <= 8, f"bad trustcache bundle module count: {count}")
    offs = struct.unpack_from(f"<{count}I", base_bundle, 4)
    require(offs[0] == 4 + 4 * count, "bad trustcache first offset")
    modules = [
        base_bundle[offs[i] : (offs[i + 1] if i + 1 < count else len(base_bundle))]
        for i in range(count)
    ]
    existing_other: set[bytes] = set()
    for mod in modules[1:]:
        if struct.unpack_from("<I", mod, 0)[0] == 2:
            _, ents = _parse_v2_tc_module(mod)
            existing_other.update(ents.keys())

    uuid0, mod0 = _parse_v2_tc_module(modules[0])
    before = len(mod0)
    added = 0
    for cd, meta in extra_entries.items():
        if cd not in existing_other and cd not in mod0:
            mod0[cd] = meta
            added += 1

    sorted_cds = sorted(mod0.keys())
    new_mod0 = bytearray(struct.pack("<I16sI", 2, uuid0, len(sorted_cds)))
    for cd in sorted_cds:
        ht, fl, cat = mod0[cd]
        new_mod0.extend(struct.pack("<20sBBH", cd, ht, fl, cat))
    _parse_v2_tc_module(bytes(new_mod0))

    rebuilt = [bytes(new_mod0), *modules[1:]]
    cur = 4 + 4 * count
    new_offs = []
    for mod in rebuilt:
        new_offs.append(cur)
        cur += len(mod)
    out = struct.pack(f"<I{count}I", count, *new_offs) + b"".join(rebuilt)
    return out, {
        "base_mod0_entries": before,
        "extra_source_entries": len(extra_entries),
        "added_entries": added,
        "final_mod0_entries": len(sorted_cds),
        "bundle_bytes": len(out),
    }


def _parse_adt_node(buf: bytes, off: int) -> tuple[dict, int]:
    require(off + 8 <= len(buf), f"ADT truncated at {off}")
    nprops, nchildren = struct.unpack_from("<II", buf, off)
    off += 8
    props = []
    node_name = ""
    for _ in range(nprops):
        require(off + 36 <= len(buf), f"ADT property truncated at {off}")
        raw_name = buf[off : off + 32]
        raw_size = struct.unpack_from("<I", buf, off + 32)[0]
        sz = raw_size & 0x7FFFFFFF
        padded = (sz + 3) & ~3
        require(off + 36 + padded <= len(buf), f"ADT property payload truncated at {off}")
        val = buf[off + 36 : off + 36 + sz]
        pad = buf[off + 36 + sz : off + 36 + padded]
        pname = raw_name.split(b"\x00", 1)[0].decode("ascii", "strict")
        if pname == "name":
            node_name = val.split(b"\x00", 1)[0].decode("ascii", "strict")
        props.append((raw_name, raw_size, val, pad))
        off += 36 + padded
    children = []
    for _ in range(nchildren):
        ch, off = _parse_adt_node(buf, off)
        children.append(ch)
    return {"name": node_name, "props": props, "children": children}, off


def _serialize_adt_node(node: dict) -> bytes:
    out = bytearray(struct.pack("<II", len(node["props"]), len(node["children"])))
    for raw_name, raw_size, val, pad in node["props"]:
        out += raw_name
        out += struct.pack("<I", raw_size)
        out += val
        out += pad
    for ch in node["children"]:
        out += _serialize_adt_node(ch)
    return bytes(out)


def _make_adt_prop(name: str, val: bytes) -> tuple[bytes, int, bytes, bytes]:
    nb = name.encode("ascii")
    require(1 <= len(nb) <= 31, f"bad ADT prop name: {name!r}")
    pad_len = ((len(val) + 3) & ~3) - len(val)
    return (nb.ljust(32, b"\x00"), len(val), val, b"\x00" * pad_len)


def patch_adt(adt_bytes: bytes, *, persistent_storage: bool, acoustic_id: int | None) -> tuple[bytes, dict]:
    orig_root, end = _parse_adt_node(adt_bytes, 0)
    require(end == len(adt_bytes) and _serialize_adt_node(orig_root) == adt_bytes, "ADT baseline round-trip failed")
    root = copy.deepcopy(orig_root)

    # Ensure /chosen/memory-map has GpuAddon slot and optional ephemeral-storage=0
    chosen_list = [c for c in root["children"] if c["name"] == "chosen"]
    require(len(chosen_list) == 1, "missing unique /chosen node in ADT")
    chosen = chosen_list[0]
    if persistent_storage:
        updated_eph = False
        new_cprops = []
        for prop in chosen["props"]:
            if prop[0].split(b"\x00", 1)[0] == b"ephemeral-storage":
                new_cprops.append(_make_adt_prop("ephemeral-storage", struct.pack("<I", 0)))
                updated_eph = True
            else:
                new_cprops.append(prop)
        require(updated_eph, "missing /chosen/ephemeral-storage in ADT")
        chosen["props"] = new_cprops

    mm_list = [c for c in chosen["children"] if c["name"] == "memory-map"]
    require(len(mm_list) == 1, "missing unique /chosen/memory-map in ADT")
    mm = mm_list[0]
    if not any(p[0].split(b"\x00", 1)[0] == b"GpuAddon" for p in mm["props"]):
        mm["props"].append(_make_adt_prop("GpuAddon", bytes(16)))

    aid_info: dict | None = None
    if acoustic_id is not None:
        require(1 <= acoustic_id <= 0x7FFFFFFF, f"bad acoustic-id: {acoustic_id}")
        prod_list = [c for c in root["children"] if c["name"] == "product"]
        require(len(prod_list) == 1, "missing unique /product node in ADT")
        prod = prod_list[0]
        aid_prop = _make_adt_prop("acoustic-id", struct.pack("<I", acoustic_id))
        aud_list = [c for c in prod["children"] if c["name"] == "audio"]
        if aud_list:
            aud = aud_list[0]
            replaced = False
            new_p = []
            for p in aud["props"]:
                if p[0].split(b"\x00", 1)[0] == b"acoustic-id":
                    new_p.append(aid_prop)
                    replaced = True
                else:
                    new_p.append(p)
            if not replaced:
                new_p.append(aid_prop)
            aud["props"] = new_p
            action = "updated"
        else:
            prod["children"].append({
                "name": "audio",
                "props": [_make_adt_prop("name", b"audio\x00"), aid_prop],
                "children": [],
            })
            action = "inserted"
        aid_info = {"acoustic_id": acoustic_id, "action": action}

    out = _serialize_adt_node(root)
    rt_root, rt_end = _parse_adt_node(out, 0)
    require(rt_end == len(out) and _serialize_adt_node(rt_root) == out, "patched ADT round-trip mismatch")
    if aid_info is not None:
        aid_info["sha256"] = sha256_bytes(out)
    return out, aid_info or {}


def compress_zboot_lzma(raw_kernel: bytes, *, extreme: bool = True) -> bytes:
    preset = (9 | lzma.PRESET_EXTREME) if extreme else 6
    stream = bytearray(
        lzma.compress(
            raw_kernel,
            format=lzma.FORMAT_ALONE,
            filters=[{"id": lzma.FILTER_LZMA1, "preset": preset, "dict_size": 8 << 20}],
        )
    )
    stream[5:13] = struct.pack("<Q", len(raw_kernel))
    # Verify LZMA-alone header invariants & lossless decode
    require(len(stream) >= 18 and stream[0] == 0x5D, "invalid LZMA-alone header (lc3/lp0/pb2)")
    dsize, out_sz = struct.unpack_from("<IQ", stream, 1)
    require(4096 <= dsize <= 64 * 1024 * 1024 and out_sz == len(raw_kernel) <= MAX_LZMA_OUTPUT, "bad LZMA bounds")
    decoded = lzma.decompress(bytes(stream), format=lzma.FORMAT_ALONE)
    require(decoded == raw_kernel, "ZBOOTLZ1 round-trip decode mismatch")
    return struct.pack("<8sIIQQ32s", b"ZBOOTLZ1", 1, 64, len(raw_kernel), len(stream), hashlib.sha256(raw_kernel).digest()) + bytes(stream)


def build_fat32_esp(
    stage_dir: Path,
    sectors: int,
    tmp: Path,
    *,
    mformat: Path,
    mmd: Path,
    mcopy: Path,
    mdir: Path,
    fsck_fat: Path,
) -> tuple[bytes, int]:
    env = dict(os.environ, MTOOLS_SKIP_CHECK="1", TZ="UTC", SOURCE_DATE_EPOCH=str(FAT_EPOCH))
    for p in [stage_dir, *stage_dir.rglob("*")]:
        os.utime(p, (FAT_EPOCH, FAT_EPOCH))
    fat_path = tmp / "esp.fat"
    fat_path.unlink(missing_ok=True)
    run_cmd([mformat, "-C", "-F", "-T", str(sectors), "-v", "TB376FC", "-N", "53484e47", "-i", fat_path, "::"], env=env)
    for d in sorted(p for p in stage_dir.rglob("*") if p.is_dir()):
        rel = d.relative_to(stage_dir).as_posix()
        run_cmd([mmd, "-i", fat_path, f"::/{rel}"], env=env)
    for f in sorted(p for p in stage_dir.rglob("*") if p.is_file()):
        rel = f.relative_to(stage_dir).as_posix()
        run_cmd([mcopy, "-i", fat_path, "-Q", "-m", f, f"::/{rel}"], env=env)

    # Insert deterministic VFAT LFN entry for shngext1.bin (exact lowercase match expected by UEFI)
    fat_buf = bytearray(fat_path.read_bytes())
    bps, spc, rsvd, num_fats = struct.unpack_from("<HBHB", fat_buf, 11)
    (fat_sz32,) = struct.unpack_from("<I", fat_buf, 36)
    data_start = (rsvd + num_fats * fat_sz32) * bps
    clus_bytes = bps * spc
    idx = fat_buf.find(b"SHNGEXT1BIN")
    require(idx > data_start and idx % 32 == 0, "SHNGEXT1BIN directory entry not found in FAT32")
    clus_off = idx - ((idx - data_start) % clus_bytes)
    clus_end = clus_off + clus_bytes
    require(fat_buf[clus_end - 32 : clus_end] == bytes(32), "FAT32 directory cluster full")
    sfn_11 = bytes(fat_buf[idx : idx + 11])
    csum = 0
    for b in sfn_11:
        csum = (((csum & 1) << 7) + (csum >> 1) + b) & 0xFF
    enc = "shngext1.bin".encode("utf-16-le") + b"\x00\x00"
    while len(enc) % 26 != 0:
        enc += b"\xff\xff"
    lfn = struct.pack("<B", 0x41) + enc[0:10] + struct.pack("<BBB", 0x0F, 0, csum) + enc[10:22] + struct.pack("<H", 0) + enc[22:26]
    fat_buf[idx + 32 : clus_end] = fat_buf[idx : clus_end - 32]
    fat_buf[idx : idx + 32] = lfn

    fat_bytes = bytes(fat_buf)
    require(len(fat_bytes) == sectors * 512 and fat_bytes[510:512] == b"\x55\xaa" and fat_bytes[82:87] == b"FAT32", "invalid FAT32 image")
    fat_path.write_bytes(fat_bytes)
    run_cmd([fsck_fat, "-n", fat_path], env=env)
    mdir_out = run_cmd([mdir, "-i", fat_path, "-/", "::"], env=env).stdout
    m = re.search(r"([\d\s]+)\s+bytes free", mdir_out)
    require(m is not None, f"failed parsing mdir free space:\n{mdir_out}")
    free_bytes = int(m.group(1).replace(" ", ""))
    return fat_bytes, free_bytes


def _boot_v4_layout(data: bytes | bytearray) -> dict[str, tuple[int, int] | int]:
    require(
        len(data) >= BOOT_PAGE_SIZE
        and data[:8] == b"ANDROID!"
        and struct.unpack_from("<I", data, 40)[0] == 4
        and struct.unpack_from("<I", data, 20)[0] == BOOT_V4_HEADER_SIZE,
        "expected complete Android boot image v4 header",
    )
    require(not any(data[BOOT_V4_HEADER_SIZE:BOOT_PAGE_SIZE]), "nonzero padding in v4 boot header")
    k_sz = struct.unpack_from("<I", data, 8)[0]
    r_sz = struct.unpack_from("<I", data, 12)[0]
    s_sz = struct.unpack_from("<I", data, 1580)[0]
    k_off = BOOT_PAGE_SIZE
    r_off = k_off + _align_up(k_sz, BOOT_PAGE_SIZE)
    s_off = r_off + _align_up(r_sz, BOOT_PAGE_SIZE)
    end = s_off + _align_up(s_sz, BOOT_PAGE_SIZE)
    require(end <= len(data) and k_sz > 0, "truncated Android boot v4 image")
    return {"kernel": (k_off, k_sz), "ramdisk": (r_off, r_sz), "signature": (s_off, s_sz), "end": end}


def _linux_image_extent(kernel: bytes) -> int:
    require(len(kernel) >= 64 and kernel[:4] == bytes.fromhex("4d5a40fa") and kernel[56:60] == b"ARM\x64", "unsupported stock Linux ARM64 Image")
    size = struct.unpack_from("<Q", kernel, 16)[0]
    require(len(kernel) <= size <= 96 * 1024 * 1024 and size % 16 == 0, "bad stock Linux Image extent")
    old = struct.unpack_from("<I", kernel, 4)[0]
    require((old & 0xFC000000) == 0x14000000, "bad stock Linux entry branch")
    return size


def _compile_dynamic_boot_stub(
    stub_dir: Path,
    append: int,
    descriptor: list[int],
    *,
    clang: Path,
    lld: Path,
    llvm_nm: Path,
) -> tuple[bytes, dict[str, int]]:
    c_sources = [
        BOOT_STUB_DIR / name
        for name in (
            "DynamicBoot.c",
            "FdtBootInfo.c",
            "ProductionEntry.c",
            "ProductionFlow.c",
            "ProductionDescriptor.c",
            "ImageLoader.c",
            "ProductionRuntime.c",
            "MinimalDxeLayout.c",
        )
    ]
    objs: list[Path] = []
    for src in c_sources:
        require(src.is_file(), f"missing boot_stub source: {src}")
        obj = stub_dir / f"{src.stem}.o"
        run_cmd([
            clang, "--target=aarch64-none-elf", "-O2", "-ffreestanding", "-fno-builtin",
            "-fno-stack-protector", "-mgeneral-regs-only", "-mstrict-align",
            "-Wall", "-Wextra", "-Werror", "-I", BOOT_STUB_DIR, "-c", src, "-o", obj,
        ])
        objs.append(obj)

    for sname in ("ProductionBoot.S", "ProductionTransfer.S"):
        obj = stub_dir / f"{Path(sname).stem}Arch.o"
        run_cmd([clang, "--target=aarch64-none-elf", "-c", BOOT_STUB_DIR / sname, "-o", obj])
        objs.append(obj)

    frozen_s = stub_dir / "FrozenDynamic.S"
    frozen_s.write_text(
        '.section .data.frozen,"aw",%progbits\n.balign 8\n'
        ".global production_descriptor\nproduction_descriptor:\n"
        + "".join(f".quad {v}\n" for v in descriptor)
        + f".global production_append_offset\nproduction_append_offset:\n.quad {append}\n",
        encoding="utf-8",
    )
    frozen_o = stub_dir / "FrozenDynamic.o"
    run_cmd([clang, "--target=aarch64-none-elf", "-c", frozen_s, "-o", frozen_o])
    objs.append(frozen_o)

    ld_script = stub_dir / "DynamicBoot.ld"
    ld_script.write_text(
        "OUTPUT_ARCH(aarch64)\n"
        "ENTRY(production_boot)\n"
        "SECTIONS {\n"
        " . = 0;\n"
        " .text : { *(.text.entry) *(.text*) }\n"
        " .data : { *(.data*) *(.rodata*) }\n"
        " . = ALIGN(4096);\n"
        " .control : { production_control_start = .; BYTE(0); . += 4095; production_control_end = .; }\n"
        " .stack : { production_caller_stack = .; BYTE(0); . += 65535; production_caller_stack_top = .; }\n"
        " /DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }\n"
        "}\n",
        encoding="utf-8",
    )
    elf_p = stub_dir / "DynamicBoot.elf"
    run_cmd([lld, "--no-undefined", "--emit-relocs", "-T", ld_script, "-o", elf_p, *objs])
    require(run_cmd([llvm_nm, "--undefined-only", elf_p]).stdout.strip() == "", "unresolved symbols in DynamicBoot.elf")

    elf = elf_p.read_bytes()
    shoff, _, _ = struct.unpack_from("<QHH", elf, 40)
    stride, count = struct.unpack_from("<HH", elf, 58)
    sections = [struct.unpack_from("<IIQQQQIIQQ", elf, shoff + i * stride) for i in range(count)]
    allocated = [s for s in sections if (s[2] & 2) and s[5]]
    require(bool(allocated) and all(s[1] == 1 for s in allocated), "DynamicBoot sections must be file-backed")
    size = max(s[3] + s[5] for s in allocated)
    require(size <= 1024 * 1024, "DynamicBoot stub exceeds 1 MiB")
    data = bytearray(size)
    for s in allocated:
        data[s[3] : s[3] + s[5]] = elf[s[4] : s[4] + s[5]]

    syms: dict[str, int] = {}
    for ln in run_cmd([llvm_nm, "--defined-only", elf_p]).stdout.splitlines():
        parts = ln.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)
    require(syms.get("production_boot") == 0, "DynamicBoot entry must be at offset 0")
    return bytes(data), syms


def build_stage6_dynamic_image_and_boot_v4(
    stock_boot: bytes,
    pe_bytes: bytes,
    fd_bytes: bytes,
    fat_bytes: bytes,
    tmp: Path,
    *,
    host_clang: Path,
    lld: Path,
    llvm_nm: Path,
) -> tuple[bytes, int, dict[str, object]]:
    src_layout = _boot_v4_layout(stock_boot)
    k_off, k_sz = src_layout["kernel"]  # type: ignore[misc]
    linux_kernel = stock_boot[k_off : k_off + k_sz]
    kernel_size = _linux_image_extent(linux_kernel)

    require(len(pe_bytes) >= 64 and pe_bytes[:2] == b"MZ", "invalid Stage6 SEC PE")
    nt = struct.unpack_from("<I", pe_bytes, 60)[0]
    require(pe_bytes[nt : nt + 4] == b"PE\0\0" and struct.unpack_from("<H", pe_bytes, nt + 4)[0] == 0xAA64, "bad Stage6 PE64+ header")
    sec_size = struct.unpack_from("<I", pe_bytes, nt + 24 + 56)[0]
    sec_capacity = _align_up(sec_size, 4096)

    fv_offset = 0x100000
    fv_size = len(fd_bytes) - fv_offset
    require(
        len(fd_bytes) >= 0x200000
        and len(fd_bytes) % 4096 == 0
        and fd_bytes[fv_offset + 0x28 : fv_offset + 0x2C] == b"_FVH"
        and struct.unpack_from("<Q", fd_bytes, fv_offset + 0x20)[0] == fv_size,
        "unexpected Stage6 DXE FV layout",
    )

    image = bytearray(linux_kernel + bytes(kernel_size - len(linux_kernel)))
    ranges: dict[str, tuple[int, int]] = {}

    def reserve(name: str, sz: int, content: bytes = b"") -> None:
        image.extend(bytes(-len(image) % 4096))
        ranges[name] = (len(image), sz)
        image.extend(content + bytes(sz - len(content)))

    reserve("file", len(pe_bytes), pe_bytes)
    reserve("fd", len(fd_bytes), fd_bytes)
    reserve("sec", sec_capacity)
    reserve("context", 4096)
    reserve("trace", 4096)
    reserve("stack", 65536)
    reserve("arena", 16 * 1024 * 1024)
    append = len(image)

    descriptor = [
        0x31524450424D4254, 208, 0,
        *ranges["file"],
        ranges["sec"][0], sec_capacity, sec_size, 4096,
        ranges["context"][0], ranges["trace"][0],
        *ranges["stack"], *ranges["arena"], *ranges["fd"],
        fv_offset, fv_size, kernel_size, append, 0,
        0, 2 * 1024 * 1024, 0, 0,
    ]

    stub_dir = tmp / "boot-stub-build"
    stub_dir.mkdir(parents=True, exist_ok=True)
    first_body, first_syms = _compile_dynamic_boot_stub(stub_dir, append, descriptor, clang=host_clang, lld=lld, llvm_nm=llvm_nm)
    wrapper_end = append + len(first_body)
    require(wrapper_end % 4096 == 0, "DynamicBoot wrapper alignment error")
    trailing_hdr_off = _align_up(wrapper_end, 4096)
    trailing_fat_off = trailing_hdr_off + 4096
    trailing_fat_padded = _align_up(len(fat_bytes), 4096)
    descriptor[2] = trailing_fat_off + trailing_fat_padded
    descriptor[21] = first_syms["production_control_start"]
    body, _ = _compile_dynamic_boot_stub(stub_dir, append, descriptor, clang=host_clang, lld=lld, llvm_nm=llvm_nm)
    require(len(body) == len(first_body), "unstable DynamicBoot stub size")

    image.extend(body)
    image.extend(bytes(-len(image) % 4096))
    require(len(image) == trailing_hdr_off, "trailing header offset mismatch")
    fat_phys = IMAGE_BASE + trailing_fat_off
    hdr_page = struct.pack("<16sQQ", TRAILING_PAYLOAD_TAG, fat_phys, len(fat_bytes)) + bytes(4096 - 32)
    image.extend(hdr_page)
    image.extend(fat_bytes + bytes(trailing_fat_padded - len(fat_bytes)))
    require(len(image) == descriptor[2] <= MAX_FOOTPRINT, f"dynamic image exceeds footprint: {len(image)} > {MAX_FOOTPRINT}")

    margin = FDT_FLOOR - IMAGE_BASE - len(image)
    require(margin >= MIN_HEADROOM_BYTES, f"boot.img headroom < 120 MiB: {margin}")

    delta = append - 4
    struct.pack_into("<I", image, 4, 0x14000000 | ((delta // 4) & 0x3FFFFFF))
    struct.pack_into("<Q", image, 16, len(image))

    # Repack unsigned Android v4 boot.img
    header = bytearray(stock_boot[:BOOT_PAGE_SIZE])
    struct.pack_into("<I", header, 8, len(image))
    struct.pack_into("<I", header, 12, 0)
    struct.pack_into("<I", header, 1580, 0)
    boot_img = bytes(header) + bytes(image) + bytes(-len(image) % BOOT_PAGE_SIZE)
    out_layout = _boot_v4_layout(boot_img)
    require(out_layout["end"] == len(boot_img) and out_layout["signature"][1] == 0, "repacked v4 boot layout error")  # type: ignore[index]
    return boot_img, margin, {"fat_offset": trailing_fat_off, "fat_byte_size": len(fat_bytes)}


# ---------------------------------------------------------------------------
# Camera-ext 4K signing & clean NGPUADD2 packaging (ZERO e2e-probe!)
# ---------------------------------------------------------------------------

def sign_and_pack_camera_ext(cam_dir: Path, tmp: Path) -> tuple[bytes, dict[bytes, tuple[int, int, int]], dict[str, object]]:
    import codesign4k  # local tools/codesign4k.py

    cam_bin = tmp / "Tb376fcCameraExtension.signed"
    h6_bin = tmp / "H6ISP.mediacapture.signed"
    shutil.copyfile(cam_dir / "Tb376fcCameraExtension", cam_bin)
    shutil.copyfile(cam_dir / "H6ISP.mediacapture", h6_bin)
    cam_bin.chmod(0o755)
    h6_bin.chmod(0o755)

    ent_plist = REPO_ROOT / "drivers/camera/extension/Tb376fcCameraExtension.entitlements.plist"
    daemon_plist = REPO_ROOT / f"drivers/camera/extension/{CAM_EXT_BUNDLE_ID}.plist"
    require(ent_plist.is_file() and daemon_plist.is_file(), "missing camera-ext plists in drivers/camera/extension/")

    ent_dict = plistlib.loads(ent_plist.read_bytes())
    cam_cd = codesign4k.sign_macho_4k(cam_bin, CAM_EXT_BUNDLE_ID, ent_dict)
    h6_cd = codesign4k.sign_macho_4k(h6_bin, H6ISP_BUNDLE_ID, None)
    require(len(cam_cd) == 40 and len(h6_cd) == 40, "invalid 4K CDHash length for camera-ext")

    cam_raw = cam_bin.read_bytes()
    h6_raw = h6_bin.read_bytes()
    addon_blob = pack_ngpuadd2([
        (CAM_EXT_ADDON_BIN_PATH, 0o755, cam_raw),
        (H6ISP_ADDON_PATH, 0o755, h6_raw),
        (f"daemons/{CAM_EXT_BUNDLE_ID}.plist", 0o644, daemon_plist.read_bytes()),
    ])
    cd_map = {
        bytes.fromhex(cam_cd): (2, 0, 0),
        bytes.fromhex(h6_cd): (2, 0, 0),
    }
    meta = {
        "uvc_bytes": len(cam_raw),
        "uvc_cdhash": cam_cd,
        "h6isp_bytes": len(h6_raw),
        "h6isp_cdhash": h6_cd,
        "addon_bytes": len(addon_blob),
        "addon_sha256": sha256_bytes(addon_blob),
        "e2e_probe_included": False,
    }
    return addon_blob, cd_map, meta


# ---------------------------------------------------------------------------
# VideoToolbox runtime 4K signing & clean NGPUADD2 packaging (ZERO vpu_vt_probe!)
# ---------------------------------------------------------------------------

def validate_prod_addon_names(names: object) -> None:
    """Fail-closed guard ensuring prod NGPUADD2 never ships diagnostic probe binaries."""
    bad_names = [
        n for n in names  # type: ignore[union-attr]
        if any(tok in n.lower() for tok in PROD_FORBIDDEN_ADDON_TOKENS)
    ]
    require(not bad_names, f"prod mode addon must not contain diagnostic probe binaries: {bad_names}")


def sign_and_pack_vpu_vt(vt_dir: Path, tmp: Path) -> tuple[bytes, dict[bytes, tuple[int, int, int]], dict[str, object]]:
    import codesign4k  # local tools/codesign4k.py

    src_decoder = vt_dir / "H8.videodecoder"
    require(src_decoder.is_file(), f"missing built VideoToolbox decoder: {src_decoder}")

    vt_bin = tmp / "H8.videodecoder.signed"
    shutil.copyfile(src_decoder, vt_bin)
    vt_bin.chmod(0o755)

    vt_cd = codesign4k.sign_macho_4k(vt_bin, VPU_VT_BUNDLE_ID, None)
    require(len(vt_cd) == 40, "invalid 4K CDHash length for vpu-vt decoder")

    vt_raw = vt_bin.read_bytes()
    addon_blob = pack_ngpuadd2([
        (VPU_VT_ADDON_PATH, 0o755, vt_raw),
    ])
    _, packed_names = validate_ngpuadd2(addon_blob, "vpu_vt_runtime_addon")
    validate_prod_addon_names(packed_names)

    cd_map = {
        bytes.fromhex(vt_cd): (2, 0, 0),
    }
    meta = {
        "decoder_path": VPU_VT_ADDON_PATH,
        "decoder_bytes": len(vt_raw),
        "decoder_cdhash": vt_cd,
        "addon_bytes": len(addon_blob),
        "addon_sha256": sha256_bytes(addon_blob),
        "vpu_vt_probe_included": False,
    }
    return addon_blob, cd_map, meta


def sign_and_pack_vpu_vt_probe_verify_only(
    vt_dir: Path,
    tmp: Path,
) -> tuple[bytes, dict[bytes, tuple[int, int, int]], dict[str, object]]:
    """Sign and pack verify-only vpu_vt_probe for explicit --extra-addon staging (never prod)."""
    import codesign4k  # local tools/codesign4k.py

    src_probe = vt_dir / "vpu_vt_probe"
    require(src_probe.is_file(), f"missing built vpu_vt_probe: {src_probe}")

    probe_bin = tmp / "vpu_vt_probe.signed"
    shutil.copyfile(src_probe, probe_bin)
    probe_bin.chmod(0o755)

    probe_entitlements = {
        "com.apple.private.security.no-container": True,
        "com.apple.private.security.no-sandbox": True,
        "com.apple.security.iokit-user-client-class": [
            "Tb376fcIrisVpuUserClient",
            "IOSurfaceRootUserClient",
        ],
        "com.apple.security.exception.iokit-user-client-class": [
            "Tb376fcIrisVpuUserClient",
            "IOSurfaceRootUserClient",
        ],
    }
    probe_cd = codesign4k.sign_macho_4k(probe_bin, VPU_VT_PROBE_BUNDLE_ID, probe_entitlements)
    require(len(probe_cd) == 40, "invalid 4K CDHash length for vpu_vt_probe")

    probe_raw = probe_bin.read_bytes()
    addon_blob = pack_ngpuadd2([
        (VPU_VT_PROBE_ADDON_PATH, 0o755, probe_raw),
    ])
    cd_map = {
        bytes.fromhex(probe_cd): (2, 0, 0),
    }
    meta = {
        "probe_path": VPU_VT_PROBE_ADDON_PATH,
        "probe_bytes": len(probe_raw),
        "probe_cdhash": probe_cd,
        "addon_bytes": len(addon_blob),
        "addon_sha256": sha256_bytes(addon_blob),
        "verify_only": True,
    }
    return addon_blob, cd_map, meta


def sign_and_pack_bt_userspace(bt_dir: Path, tmp: Path) -> tuple[bytes, dict[bytes, tuple[int, int, int]], dict[str, object]]:
    import codesign4k  # local tools/codesign4k.py

    src_bt = bt_dir / "BlueTool"
    require(src_bt.is_file(), f"missing built BlueTool binary: {src_bt}")

    bt_bin = tmp / "BlueTool.signed"
    shutil.copyfile(src_bt, bt_bin)
    bt_bin.chmod(0o755)

    bt_cd = codesign4k.sign_macho_4k(bt_bin, BT_BLUETOOL_BUNDLE_ID, BLUETOOL_ENTITLEMENTS)
    require(len(bt_cd) == 40, "invalid 4K CDHash length for BlueTool")

    bt_raw = bt_bin.read_bytes()
    addon_blob = pack_ngpuadd2([
        (BT_BLUETOOL_ADDON_PATH, 0o755, bt_raw),
    ])
    _, packed_names = validate_ngpuadd2(addon_blob, "bt_userspace_addon")
    validate_prod_addon_names(packed_names)

    cd_map = {
        bytes.fromhex(bt_cd): (2, 0, 0),
    }
    meta = {
        "binary_path": BT_BLUETOOL_ADDON_PATH,
        "binary_bytes": len(bt_raw),
        "binary_cdhash": bt_cd,
        "addon_bytes": len(addon_blob),
        "addon_sha256": sha256_bytes(addon_blob),
    }
    return addon_blob, cd_map, meta


def pack_vpu_firmware_addon(firmware_dir: Path) -> tuple[bytes, dict[str, object]]:
    fw_path = firmware_dir / VPU_FW_FILENAME
    require(fw_path.is_file(), f"missing extracted VPU firmware blob: {fw_path}")
    fw_raw = fw_path.read_bytes()
    require(len(fw_raw) >= 4096 and fw_raw[:4] == b"\x7fELF", f"invalid VPU ELF firmware blob: {fw_path}")
    addon_blob = pack_ngpuadd2([
        (VPU_FW_ADDON_PATH, 0o644, fw_raw),
    ])
    _, packed_names = validate_ngpuadd2(addon_blob, "vpu_fw_addon")
    validate_prod_addon_names(packed_names)
    meta = {
        "firmware_path": VPU_FW_ADDON_PATH,
        "raw_bytes": len(fw_raw),
        "raw_sha256": sha256_bytes(fw_raw),
        "addon_bytes": len(addon_blob),
        "addon_sha256": sha256_bytes(addon_blob),
    }
    return addon_blob, meta


# ---------------------------------------------------------------------------
# Kernel linking & segment/symbol verification
# ---------------------------------------------------------------------------

REQUIRED_STRONG_EXTERNAL_SYMBOLS: tuple[str, ...] = (
    "_tb376fc_display_gpu_fence_signal",
    "_tb376fc_fbcap_init",
    "_tb376fc_hid2_feed_hall_state",
    "_tb376fc_hid2_build_als_device_report",
    "_tb376fc_als_live_samples",
    "_tb376fc_touch_tap_wakes",
    "_tb376fc_touch_stylus_active",
    "_tb376fc_promo_request_boost",
    "_tb376fc_pwr_ring_pull",
    "_tb376fc_pwr_ring_set_active",
    "_tb376fc_pwr_ring_note_wake",
    "_tb376fc_ufs_persist_wake",
    "_tb376fc_hid2_poll_standby_hall_gpio",
    "_tb376fc_hid2_consume_hall_wake_hint",
    "_tb376fc_psci_pc_ok",
    "_tb376fc_audio_start",
    "_tb376fc_wifi_start",
    "_tb376fc_gpu_provider_start",
    "_tb376fc_epss_eval_governor_v2",
    "_arm64_icache_check_cpu_ctr",
    "_thread_group_mark_ui_critical",
    "_armcpu_sleep_register",
    "_armcpu_sleep_stats",
    "__Z21m4_storage_after_loadP9kmod_infob",
    "_native_verified_block_root_authorized",
    "_native_owner_root_accepted",
    "_tb376fc_perf_emit",
    "_tb376fc_perf_read_chunk",
    "_tb376fcPerfTraceRecord",
    "_tb376fcPerfTraceEnabled",
    "_tb376fcPerfTraceKmdStatus",
)

NM_MACHO_LINE_RE = re.compile(r"^\s*(?:[0-9a-fA-F]+\s+)?\(([^)]+)\)\s+(.+?)\s+(\S+)\s*$")


def parse_nm_macho_symbols(nm_m_lines: Sequence[str]) -> list[tuple[str, str, str]]:
    """Parse `nm -m` lines into exact `(location, normalized_binding, symbol_name)` tuples."""
    records: list[tuple[str, str, str]] = []
    for raw in nm_m_lines:
        stripped = raw.strip()
        if not stripped or stripped.endswith(":"):
            continue
        m = NM_MACHO_LINE_RE.match(raw)
        require(m is not None, f"unrecognized nm -m symbol record: {raw!r}")
        assert m is not None
        location = m.group(1).strip()
        binding = re.sub(r"\[[^\]]*\]\s*", "", m.group(2)).strip()
        symbol = m.group(3).strip()
        records.append((location, binding, symbol))
    return records


def verify_kernel_symbol_contract(
    nm_m_lines: Sequence[str],
    required_external_symbols: Sequence[str] = REQUIRED_STRONG_EXTERNAL_SYMBOLS,
) -> None:
    """Verify exact strong external symbol definitions and writable `__DATA` placement of `_arm64_platform_sleep_hook`."""
    records = parse_nm_macho_symbols(nm_m_lines)
    strong_externals = {
        sym
        for location, binding, sym in records
        if location != "undefined" and "," in location and binding == "external"
    }
    missing = [sym for sym in required_external_symbols if sym not in strong_externals]
    require(
        not missing,
        f"missing required strong external kernel symbol(s): {', '.join(missing)}",
    )

    hook_records = [rec for rec in records if rec[2] == "_arm64_platform_sleep_hook"]
    require(
        len(hook_records) == 1 and hook_records[0][0].startswith("__DATA,"),
        f"_arm64_platform_sleep_hook must reside uniquely in writable __DATA, got: {hook_records}",
    )


def get_segment_vmsizes(macho: Path, otool: Path) -> dict[str, int]:
    out = run_cmd([otool, "-l", macho]).stdout
    res: dict[str, int] = {}
    cur: str | None = None
    for ln in out.splitlines():
        s = ln.strip()
        if s.startswith("segname "):
            cur = s.split()[1]
        elif cur and s.startswith("vmsize "):
            res[cur] = int(s.split()[1], 16)
    require("__DATA" in res and "__TEXT_EXEC" in res, f"missing __DATA/__TEXT_EXEC in {macho}")
    return res


def link_kernel(
    tree_root: Path,
    ios_obj: Path,
    fl_swaps: dict[str, Path],
    wd_obj: Path,
    armcpu_ar: Path,
    abi_ar: Path,
    support_ar: Path,
    blobs_ar: Path,
    driver_ars: list[Path],
    out_kernel: Path,
    tmp: Path,
    *,
    clang: Path,
    clangxx: Path,
    nm: Path,
    otool: Path,
    env: dict[str, str],
) -> dict[str, object]:
    up_fl = (ios_obj / "link.filelist").read_text(encoding="utf-8").splitlines()
    require(len(up_fl) == 1067, f"unexpected link.filelist count: {len(up_fl)}")

    hits = {s: 0 for s in fl_swaps}
    new_fl: list[str] = []
    direct_cnt = 0
    for ln in up_fl:
        matched = None
        for suf in fl_swaps:
            if ln.endswith(suf):
                require(matched is None, f"overlapping overlay suffix on {ln}")
                matched = suf
        if matched is not None:
            new_fl.append(str(fl_swaps[matched]))
            hits[matched] += 1
        else:
            new_fl.append(ln)
            direct_cnt += 1
    for suf, c in hits.items():
        require(c == 1, f"expected 1 link.filelist match for {suf}, got {c}")

    merged_fl = tmp / "kernel-link.filelist"
    merged_fl.write_text("\n".join(new_fl) + "\n", encoding="utf-8")

    # Build clean link command straight from UniXNU's .LDFLAGS (zero legacy link.command.json!)
    ldflags_raw = (ios_obj / ".LDFLAGS").read_bytes().replace(b"\x00", b"").decode("utf-8").strip()
    ldflags_tokens = shlex.split(ldflags_raw)
    require(bool(ldflags_tokens), f"empty .LDFLAGS file: {ios_obj / '.LDFLAGS'}")
    fakeroot_lib = tree_root / ".cache/fakeroot/usr/local/lib/kernel"
    armdt_ar = tree_root / "build/armdt-platform/libArmDTPlatform.a"
    require(armdt_ar.is_file(), f"missing libArmDTPlatform.a: {armdt_ar}")

    # Substitute recorded compiler executable with the active --llvm-bin / UNIXNU_LLVM_BIN toolchain.
    link_compiler = _substitute_compiler_argv0(ldflags_tokens[0], clang, clangxx)
    dot_config = tree_root.parent / ".config"
    oso_prefix_flags = (
        [f"-Wl,-oso_prefix,{tree_root}/"]
        if dot_config.is_file() and "CONFIG_XNU_DETERMINISTIC_BUILD=y" in dot_config.read_text(encoding="utf-8")
        else []
    )
    link_cmd: list[str] = [
        link_compiler,
        "-target", TARGET_TRIPLE,
        f"-B{Path(link_compiler).parent}",
        *ldflags_tokens[1:],
        *oso_prefix_flags,
        "-filelist", str(merged_fl),
        "lastkerneldataconst.o",
        "lastkernelconstructor.o",
        "nonlto.o",
        "version.o",
        "-o", str(out_kernel),
        f"-L{fakeroot_lib}",
        "-lfirehose_kernel",
        str(wd_obj),
        f"-Wl,-force_load,{armdt_ar}",
        f"-Wl,-force_load,{armcpu_ar}",
        f"-Wl,-force_load,{abi_ar}",
        f"-Wl,-force_load,{support_ar}",
        f"-Wl,-force_load,{blobs_ar}",
    ]
    for ar_p in driver_ars:
        link_cmd.append(f"-Wl,-force_load,{ar_p}")

    link_log = tmp / "kernel-link.log"
    res = subprocess.run(link_cmd, cwd=str(ios_obj), env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    link_log.write_text(res.stdout, encoding="utf-8")
    require(res.returncode == 0, f"kernel link failed:\n{res.stdout[-4000:]}")

    undefs = [ln.strip() for ln in run_cmd([nm, "-u", out_kernel], env=env).stdout.splitlines() if ln.strip()]
    require(len(undefs) == 0, f"unresolved kernel symbols ({len(undefs)}): {undefs[:20]}")

    seg_vms = get_segment_vmsizes(out_kernel, otool)
    data_vm = seg_vms["__DATA"]
    text_vm = seg_vms["__TEXT_EXEC"]
    kld_vm = seg_vms.get("__KLD", 0)
    require(data_vm < KERNEL_DATA_VMSIZE_LIMIT, f"__DATA {data_vm:#x} >= {KERNEL_DATA_VMSIZE_LIMIT:#x}")
    require(text_vm + kld_vm <= KERNEL_TEXT_EXEC_KLD_LIMIT, f"__TEXT_EXEC+__KLD ({text_vm:#x}+{kld_vm:#x}) > {KERNEL_TEXT_EXEC_KLD_LIMIT:#x}")

    nm_m = run_cmd([nm, "-m", out_kernel], env=env).stdout.splitlines()
    verify_kernel_symbol_contract(nm_m, REQUIRED_STRONG_EXTERNAL_SYMBOLS)

    return {
        "direct_upstream_objects": direct_cnt,
        "patched_overlay_objects": len(fl_swaps),
        "kernel_bytes": out_kernel.stat().st_size,
        "kernel_sha256": sha256_file(out_kernel),
        "text_exec_vmsize_hex": f"{text_vm:#x}",
        "kld_vmsize_hex": f"{kld_vm:#x}",
        "text_exec_margin_hex": f"{KERNEL_TEXT_EXEC_KLD_LIMIT - (text_vm + kld_vm):#x}",
        "data_vmsize_hex": f"{data_vm:#x}",
        "unresolved_symbols": 0,
        "strong_symbols_verified": len(REQUIRED_STRONG_EXTERNAL_SYMBOLS),
    }


def render_unixnu_toml(boot_args_str: str, uefi_timeout: int, uefi_console: str) -> str:
    require(0 <= uefi_timeout <= 30, f"invalid --uefi-timeout: {uefi_timeout}")
    want_none = (uefi_console == "none") or (uefi_console == "auto" and uefi_timeout == 0)
    if want_none:
        ui_block = '[ui]\nconsole = "none"\n'
    else:
        ui_block = '[ui]\ntitle = "UniXNU"\nconsole = "graphics"\nlayout = "landscape"\nscale = 2\nlogo = true\n'
    toml_txt = (
        "version = 1\n"
        "[boot]\n"
        f"timeout = {uefi_timeout}\n"
        'default = "xnu"\n'
        f"{ui_block}"
        "[kits]\n"
        "autoload = false\n"
        "[[entry]]\n"
        'id = "xnu"\n'
        'title = "UniXNU TB376FC"\n'
        'type = "xnu"\n'
        'path = "Payloads/kernel.macho"\n'
        'initrd = "Payloads/owner-data-1g.packed"\n'
        f'args = "{boot_args_str}"\n'
        "[[entry]]\n"
        'id = "reset"\n'
        'title = "Restart"\n'
        'type = "action"\n'
        'action = "reset"\n'
        "[[entry]]\n"
        'id = "shutdown"\n'
        'title = "Power off"\n'
        'type = "action"\n'
        'action = "shutdown"\n'
    )
    parsed = tomllib.loads(toml_txt)
    require(parsed["boot"]["timeout"] == uefi_timeout, "unixnu.toml parse verification failed")
    return toml_txt


def _guard_output_path(path: Path, label: str) -> None:
    try:
        rel = path.relative_to(REPO_ROOT)
        if not rel.parts or rel.parts[0] not in ("build", "out"):
            raise SystemExit(
                f"FATAL: refusing to write {label} into tracked repository path: {path}. "
                "Use an external path (e.g. under /tmp) or build/."
            )
    except ValueError:
        pass


def _redact_boot_args_for_report(args_str: str) -> str:
    redacted = re.sub(r"\btb376fc-wifi-psk=\S+", "tb376fc-wifi-psk=<REDACTED>", args_str)
    return re.sub(r"\btb376fc-bt-target-mac=\S+", "tb376fc-bt-target-mac=<REDACTED>", redacted)


def resolve_xnu_build_tree(
    unixnu_root: Path,
    *,
    unixnu_out: Path | None = None,
    xnu_obj_dir: Path | None = None,
    environ: Mapping[str, str] | None = None,
) -> tuple[Path, Path]:
    """Resolve `(tree_root, ios_obj)` without silent fallback or ambiguous candidate selection."""
    if xnu_obj_dir is not None:
        ios_obj = xnu_obj_dir.expanduser().resolve()
        cpo = ios_obj / "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json"
        require(cpo.is_file(), f"explicit --xnu-obj-dir missing IOPlatformExpert.cpo.json: {cpo}")
        require(len(ios_obj.parents) >= 4, f"invalid --xnu-obj-dir depth: {ios_obj}")
        tree_root = ios_obj.parents[3].resolve()
        require((tree_root / ".cache/xnu-work").is_dir(), f"missing .cache/xnu-work under {tree_root}")
        return tree_root, ios_obj

    env_map = os.environ if environ is None else environ
    env_out = env_map.get("UNIXNU_OUT", "").strip()
    if unixnu_out is not None:
        out_root = unixnu_out.expanduser().resolve()
        require(out_root.is_dir(), f"explicit --unixnu-out directory does not exist: {out_root}")
    elif env_out:
        out_root = Path(env_out).expanduser().resolve()
        require(out_root.is_dir(), f"UNIXNU_OUT directory does not exist: {out_root}")
    else:
        out_root = (unixnu_root / "out").resolve()
        require(
            out_root.is_dir(),
            f"UniXNU build output directory not found at {out_root}; pass --unixnu-out or --xnu-obj-dir",
        )

    cpo_cands = sorted(
        out_root.glob("**/build/xnu/ios-obj/DEVELOPMENT_ARM64_*/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json")
    )
    require(
        bool(cpo_cands),
        f"could not locate built DEVELOPMENT_ARM64_* XNU tree under {out_root} (pass --unixnu-out or --xnu-obj-dir)",
    )
    tb_cands = [p for p in cpo_cands if "tb376fc" in p.relative_to(out_root).parts]
    chosen_cpos = tb_cands if tb_cands else cpo_cands
    unique_ios_objs: list[Path] = []
    for cpo in chosen_cpos:
        obj = cpo.parents[2].resolve()
        if obj not in unique_ios_objs:
            unique_ios_objs.append(obj)
    if len(unique_ios_objs) != 1:
        formatted = ", ".join(str(p) for p in unique_ios_objs)
        raise SystemExit(
            f"FATAL: multiple built XNU object directories found under {out_root} ({formatted}); "
            "pass --unixnu-out or --xnu-obj-dir explicitly to avoid selecting a stale build tree"
        )
    ios_obj = unique_ios_objs[0]
    tree_root = ios_obj.parents[3].resolve()
    require((tree_root / ".cache/xnu-work").is_dir(), f"missing .cache/xnu-work under {tree_root}")
    return tree_root, ios_obj


def prepare_gop_header_overlay(
    unixnu_root: Path,
    tree_root: Path,
    tmp: Path,
    patch_bin: Path,
) -> Path | None:
    gop_dir = tree_root / "drivers/GopFramebuffer"
    if not gop_dir.is_dir():
        gop_dir = unixnu_root / "drivers/GopFramebuffer"
    req_hdr = gop_dir / "NativeLegacyRequest.h"
    require(req_hdr.is_file(), f"missing GopFramebuffer NativeLegacyRequest.h: {req_hdr}")
    if "native_legacy_opaque_layer1_state" in req_hdr.read_text(encoding="utf-8"):
        return None
    gop_patch = REPO_ROOT / "patches/unixnu/submodules/drivers-GopFramebuffer.patch"
    require(gop_patch.is_file(), f"missing GopFramebuffer patch: {gop_patch}")
    ovl = tmp / "gop-overlay"
    shutil.copytree(gop_dir, ovl, symlinks=True, ignore=shutil.ignore_patterns(".git"))
    res = subprocess.run(
        [str(patch_bin), "-p1", "-N", "-f", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(gop_patch)],
        cwd=str(ovl),
        stdin=subprocess.DEVNULL,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    require(res.returncode == 0, f"GopFramebuffer patch failed:\n{res.stdout}")
    return ovl


def prepare_xnu_prelink_dir(
    unixnu_root: Path,
    tree_root: Path,
    tmp: Path,
    patch_bin: Path,
) -> Path:
    src_dir = tree_root / "kits/XnuPrelink"
    if not (src_dir / "fileset_match.py").is_file():
        src_dir = unixnu_root / "kits/XnuPrelink"
    require((src_dir / "fileset_match.py").is_file(), f"missing XnuPrelink directory: {src_dir}")
    patch_file = REPO_ROOT / "patches/unixnu/submodules/kits-XnuPrelink.patch"
    if not patch_file.is_file():
        return src_dir.resolve()
    work_dir = tmp / "XnuPrelink"
    shutil.copytree(src_dir, work_dir, symlinks=False, ignore=shutil.ignore_patterns(".git", "__pycache__"))
    rev_check = subprocess.run(
        [str(patch_bin), "-p1", "-R", "--dry-run", "--fuzz=0", "-s", "-i", str(patch_file)],
        cwd=str(work_dir),
        stdin=subprocess.DEVNULL,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if rev_check.returncode == 0:
        return src_dir.resolve()
    fwd = subprocess.run(
        [str(patch_bin), "-p1", "-N", "-f", "--no-backup-if-mismatch", "--fuzz=0", "-s", "-i", str(patch_file)],
        cwd=str(work_dir),
        stdin=subprocess.DEVNULL,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    require(fwd.returncode == 0, f"kits-XnuPrelink.patch failed to apply:\n{fwd.stdout[-3000:]}")
    return work_dir


def main(argv: list[str] | None = None) -> int:
    t0 = time.monotonic()
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--unixnu-root", type=Path, default=None, help="External UniXNU checkout (or UNIXNU_ROOT env)")
    ap.add_argument(
        "--unixnu-out",
        type=Path,
        default=None,
        help="UniXNU build output root (e.g. Format 2 --out directory, or UNIXNU_OUT env; default: <unixnu-root>/out)",
    )
    ap.add_argument(
        "--xnu-obj-dir",
        type=Path,
        default=None,
        help="Explicit built XNU DEVELOPMENT_ARM64_* object directory (disambiguates multiple builds)",
    )
    ap.add_argument("--assets-dir", type=Path, required=True, help="Directory of external non-OSS stock/device assets")
    ap.add_argument("--firmware-dir", type=Path, required=True, help="Directory of external extracted device firmware blobs")
    ap.add_argument("--gpu-addon", type=Path, required=True, help="NGPUADD2 GPU addon from tools/build_gpu_addon.py")
    ap.add_argument("--gpu-trustcache", type=Path, required=True, help="TrustCache v2 bundle from tools/build_gpu_addon.py")
    ap.add_argument("--sdk-root", type=Path, default=None, help="iOS SDK root for userspace camera-ext build")
    ap.add_argument("--kernelcache", type=Path, default=None)
    ap.add_argument("--stock-boot", type=Path, default=None)
    ap.add_argument("--adt", type=Path, default=None)
    ap.add_argument("--data-seed", type=Path, default=None)
    ap.add_argument("--shngext1", type=Path, default=None)
    ap.add_argument("--shngdat1", type=Path, default=None)
    ap.add_argument("--shngfw01", type=Path, default=None)
    ap.add_argument("--ufs-trust-anchors", type=Path, default=None, help="Optional override .inc file for UFS VerifiedRoot trust anchors")
    ap.add_argument("--uefi-sec", "--stage6-sec", dest="stage6_sec", type=Path, default=None)
    ap.add_argument("--uefi-fd", "--stage6-fd", dest="stage6_fd", type=Path, default=None)
    ap.add_argument("--base-addon", type=Path, action="append", default=[])
    ap.add_argument("--base-trustcache", type=Path, action="append", default=[])
    ap.add_argument("--extra-addon", type=Path, action="append", default=[], help="Verify-only extra addon (forbidden in --mode prod)")
    ap.add_argument("--extra-trustcache", type=Path, action="append", default=[], help="Verify-only extra trustcache/cdhashes JSON")
    ap.add_argument("--mode", choices=("verify", "prod"), default="verify")
    ap.add_argument("--watchdog", type=int, default=240)
    ap.add_argument("--uefi-timeout", type=int, default=2)
    ap.add_argument("--uefi-console", choices=("auto", "graphics", "none"), default="auto")
    ap.add_argument("--acoustic-id", type=int, default=2028)
    ap.add_argument("--root-volume-uuid", default=DEFAULT_ROOT_VOLUME_UUID)
    ap.add_argument("--cache-volume-uuid", default=DEFAULT_CACHE_VOLUME_UUID)
    ap.add_argument("--data-volume-uuid", default=DEFAULT_DATA_VOLUME_UUID)
    ap.add_argument("--no-persistent-storage", action="store_true")
    ap.add_argument("--no-zboot-extreme", action="store_true")
    ap.add_argument("--no-recompress-addon", action="store_true")
    ap.add_argument("--extra-kext-root", action="append", default=[])
    ap.add_argument("--extra", nargs="*", default=[], help="Extra boot-arg overrides (key=val or key= to remove)")
    ap.add_argument("--llvm-bin", type=Path, default=None)
    ap.add_argument("--clt-bin", type=Path, default=None)
    ap.add_argument("-j", "--jobs", type=int, default=max(1, os.cpu_count() or 4))
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--report-out", type=Path, required=True)
    args = ap.parse_args(argv)

    is_prod = args.mode == "prod"
    if len(args.base_addon) != len(args.base_trustcache):
        ap.error("--base-addon and --base-trustcache must be paired 1:1")
    if len(args.extra_addon) != len(args.extra_trustcache):
        ap.error("--extra-addon and --extra-trustcache must be paired 1:1")
    if is_prod and (args.extra_addon or args.extra_trustcache):
        ap.error("FATAL: --extra-addon / --extra-trustcache are strictly forbidden in --mode prod!")

    out_img_target = args.out.resolve()
    rep_target = args.report_out.resolve()
    _guard_output_path(out_img_target, "--out")
    _guard_output_path(rep_target, "--report-out")

    unixnu_raw = args.unixnu_root or (Path(os.environ["UNIXNU_ROOT"]) if os.environ.get("UNIXNU_ROOT") else None)
    require(unixnu_raw is not None and unixnu_raw.is_dir(), "pass --unixnu-root or set UNIXNU_ROOT")
    unixnu_root = unixnu_raw.resolve()
    assets_dir = args.assets_dir.resolve()
    firmware_dir = args.firmware_dir.resolve()

    llvm_env = os.environ.get("UNIXNU_LLVM_BIN", "").strip()
    clt_env = os.environ.get("UNIXNU_CLT_BIN", "").strip()
    llvm_dir = args.llvm_bin or Path(llvm_env or str(DEFAULT_LLVM_BIN))
    clt_dir = args.clt_bin or Path(clt_env or str(DEFAULT_CLT_BIN))
    clang = resolve_tool("clang", [llvm_dir])
    clangxx = resolve_tool("clang++", [llvm_dir])
    host_clang = resolve_tool("clang", [Path("/usr/bin"), llvm_dir])
    lld = resolve_tool("ld.lld", [Path("/usr/bin"), llvm_dir])
    llvm_nm = resolve_tool("llvm-nm", [Path("/usr/bin"), llvm_dir])
    ar = resolve_tool("ar", [clt_dir, llvm_dir])
    nm = resolve_tool("nm", [clt_dir, llvm_dir])
    otool = resolve_tool("otool", [clt_dir])
    objcopy = resolve_tool("llvm-objcopy", [llvm_dir, Path("/usr/bin")])
    objdump = resolve_tool("llvm-objdump", [llvm_dir, Path("/usr/bin")])
    host_sys_dirs = [Path("/usr/bin"), Path("/usr/sbin"), Path("/sbin")]
    patch_bin = resolve_tool("patch", host_sys_dirs)
    mformat_bin = resolve_tool("mformat", host_sys_dirs)
    mmd_bin = resolve_tool("mmd", host_sys_dirs)
    mcopy_bin = resolve_tool("mcopy", host_sys_dirs)
    mdir_bin = resolve_tool("mdir", host_sys_dirs)
    fsck_fat_bin = resolve_tool("fsck.fat", host_sys_dirs)
    assert clang and clangxx and host_clang and lld and llvm_nm and ar and nm and otool and objcopy and objdump
    assert patch_bin and mformat_bin and mmd_bin and mcopy_bin and mdir_bin and fsck_fat_bin

    env = deterministic_env(clt_dir)
    if str(TOOLS_DIR) not in sys.path:
        sys.path.insert(0, str(TOOLS_DIR))
    import abi_gen  # local tools/abi_gen.py

    # Discover UniXNU build tree & Stage6M6 UEFI binaries
    tree_root, ios_obj = resolve_xnu_build_tree(
        unixnu_root,
        unixnu_out=args.unixnu_out,
        xnu_obj_dir=args.xnu_obj_dir,
    )
    ref_dir = tree_root / "build/xnu/fileset-reference"
    ref_kernel = ref_dir / "mach.release.bcm2837.unstripped.noctf"
    if not ref_kernel.is_file():
        ref_cands = sorted(ref_dir.glob("mach.release.*.unstripped.noctf"))
        if ref_cands:
            ref_kernel = ref_cands[0]
    profile_toml = unixnu_root / "profiles/os/ipados-27.0.1-24A446/profile.toml"
    raw_prelink_dir = (
        tree_root / "kits/XnuPrelink"
        if (tree_root / "kits/XnuPrelink/fileset_match.py").is_file()
        else unixnu_root / "kits/XnuPrelink"
    )
    uefi_dir = unixnu_root / "out/uefi-stage6m6/Build/TB376FCStage6M6/RELEASE_CLANGDWARF"
    stage6_sec = (args.stage6_sec or (uefi_dir / "AARCH64/TB376FCMinimalSec.efi")).resolve()
    stage6_fd = (args.stage6_fd or (uefi_dir / "FV/TB376FC_MINIMAL_DXE.fd")).resolve()

    kernelcache = (args.kernelcache or (assets_dir / "kernelcache.decompressed")).resolve()
    stock_boot = (args.stock_boot or (assets_dir / "stock-boot.img")).resolve()
    adt_path = (args.adt or (assets_dir / "kernel.macho.adt")).resolve()
    data_seed = (args.data_seed or (assets_dir / "owner-data.packed")).resolve()
    shngext1 = (args.shngext1 or (assets_dir / "shngext1.bin")).resolve()
    shngdat1 = (args.shngdat1 or (assets_dir / "shngdat1.bin")).resolve()
    shngfw01 = (args.shngfw01 or (assets_dir / "shngfw01.bin")).resolve()
    gpu_addon_p = args.gpu_addon.resolve()
    gpu_tc_p = args.gpu_trustcache.resolve()

    # Auto-discover optional app-cryptex addon inside assets_dir if not explicitly passed
    base_addons: list[Path] = [p.resolve() for p in args.base_addon]
    base_tcs: list[Path] = [p.resolve() for p in args.base_trustcache]
    if not base_addons:
        a = assets_dir / "app-cryptex-addon.ngpuadd2"
        t = assets_dir / "app-cryptex-cdhashes.json"
        if a.is_file() and t.is_file():
            base_addons.append(a.resolve())
            base_tcs.append(t.resolve())

    for req_p in (
        ref_kernel, profile_toml, raw_prelink_dir / "fileset_match.py", PRELINK_POLICY_JSON,
        stage6_sec, stage6_fd, kernelcache, stock_boot, adt_path, data_seed,
        shngext1, shngdat1, shngfw01, firmware_dir / VPU_FW_FILENAME, gpu_addon_p, gpu_tc_p,
        *base_addons, *base_tcs, *[p.resolve() for p in args.extra_addon], *[p.resolve() for p in args.extra_trustcache],
    ):
        require(req_p.is_file(), f"missing required input: {req_p}")
    if args.ufs_trust_anchors is not None:
        require(args.ufs_trust_anchors.resolve().is_file(), f"missing --ufs-trust-anchors: {args.ufs_trust_anchors}")

    # 1. Boot-args validation
    persistent_storage = not args.no_persistent_storage
    candidate_args, audio_gate = build_and_validate_boot_args(args.mode, args.watchdog, args.extra, persistent_storage)
    args_str = " ".join(candidate_args)
    args_len = len(args_str.encode("ascii"))
    print(f"[1/8] Boot-args ({args.mode}): {args_len}/1023 B ({1023 - args_len} B headroom) gate={audio_gate}", flush=True)

    with tempfile.TemporaryDirectory(prefix="tb376fc-pack-") as tmp_s:
        tmp = Path(tmp_s)
        gop_ovl = prepare_gop_header_overlay(unixnu_root, tree_root, tmp, patch_bin)
        if gop_ovl is not None:
            env["UNIXNU_GOP_INCLUDE_DIR"] = str(gop_ovl)
        prelink_dir = prepare_xnu_prelink_dir(unixnu_root, tree_root, tmp, patch_bin)

        # 2. Patch & compile all 32 XNU overlays + weak defaults + ArmCpu
        fl_swaps, wd_obj, armcpu_ar = build_xnu_overlays_and_armcpu(
            unixnu_root, tree_root, ios_obj, tmp,
            clang=clang, clangxx=clangxx, ar=ar, nm=nm, otool=otool, objdump=objdump, patch_bin=patch_bin,
            root_uuid=args.root_volume_uuid, cache_uuid=args.cache_volume_uuid, data_uuid=args.data_volume_uuid,
            jobs=args.jobs, env=env,
        )
        print(f"[2/8] XNU overlays PASS: {len(fl_swaps)} overlays + weak_defaults + libArmCpu", flush=True)

        # 3. Generate 24A446 ABI headers & PAC branch bindings
        abi_out = tmp / "abi"
        abi_inc = abi_gen.generate_headers(ABI_DIR, abi_out)
        abi_meta = abi_gen.generate_bindings(ABI_DIR, abi_out, clang=clang, ar=ar)
        abi_ar = Path(str(abi_meta["archive"]))
        print(f"[3/8] ABI gen PASS: {abi_ar.name} ({abi_meta['archive_bytes']} B, 5 families)", flush=True)

        # 4. Build all 14 kernel driver archives + userspace camera-ext, vpu-vt & bt-userspace via tools/build.py
        drv_out = tmp / "drivers-build"
        build_cmd: list[object] = [
            sys.executable, "-B", TOOLS_DIR / "build.py",
            "--unixnu-root", unixnu_root,
            "--xnu-obj-dir", ios_obj,
            "--hid-abi-dir", abi_inc,
            "--out-dir", drv_out,
            "--only", ",".join([*KERNEL_COMPONENTS, "camera-ext", "vpu-vt", "bt-userspace"]),
            "-j", str(args.jobs),
        ]
        if args.ufs_trust_anchors is not None:
            build_cmd.extend(["--ufs-trust-anchors", args.ufs_trust_anchors.resolve()])
        if args.sdk_root is not None:
            build_cmd.extend(["--sdk-root", args.sdk_root.resolve()])
        if args.llvm_bin is not None:
            build_cmd.extend(["--llvm-bin", args.llvm_bin.resolve()])
        if args.clt_bin is not None:
            build_cmd.extend(["--clt-bin", args.clt_bin.resolve()])
        run_cmd(build_cmd, env=env)

        driver_ars = sorted((drv_out / "kernel").glob("libtb376fc_*.a"))
        require(len(driver_ars) == len(KERNEL_COMPONENTS), f"expected {len(KERNEL_COMPONENTS)} kernel archives, got {len(driver_ars)}")

        # WC safety gate on WC-sensitive driver archives
        for wc_name in WC_AUDITED_ARCHIVES:
            ar_p = drv_out / "kernel" / wc_name
            nm_u = {
                ln.strip()
                for ln in run_cmd([nm, "-j", "-u", ar_p], env=env).stdout.splitlines()
                if ln.strip() and not ln.strip().endswith(":")
            }
            bad_wc = sorted(nm_u & WC_FORBIDDEN_BUILTINS)
            require(not bad_wc, f"{wc_name} imports WC-unsafe builtins: {bad_wc}")

        support_ar = build_upstream_support_archive(
            unixnu_root, tree_root, ios_obj, tmp,
            clang=clang, ar=ar, nm=nm, otool=otool, objcopy=objcopy, objdump=objdump, env=env,
        )
        blobs_ar = assemble_blobs_archive(
            firmware_dir, shngext1, shngdat1, shngfw01, tmp, clang=clang, ar=ar, env=env,
        )
        print(f"[4/8] Drivers PASS: {len(driver_ars)} kernel archives + upstream support + external blobs", flush=True)

        # 5. Sign & pack clean userspace camera-ext, vpu-vt, bt-userspace & VPU firmware (0 probe binaries!)
        cam_addon_bytes, cam_cd_map, cam_meta = sign_and_pack_camera_ext(drv_out / "camera-ext", tmp)
        vt_addon_bytes, vt_cd_map, vt_meta = sign_and_pack_vpu_vt(drv_out / "vpu-vt", tmp)
        bt_addon_bytes, bt_cd_map, bt_meta = sign_and_pack_bt_userspace(drv_out / "bt-userspace", tmp)
        vpu_fw_addon_bytes, vpu_fw_meta = pack_vpu_firmware_addon(firmware_dir)
        print(
            f"[5/8] Userspace PASS: UVCAssistant={cam_meta['uvc_bytes']} B (cd={str(cam_meta['uvc_cdhash'])[:12]}...), "
            f"H6ISP={cam_meta['h6isp_bytes']} B (cd={str(cam_meta['h6isp_cdhash'])[:12]}...), "
            f"H8.videodecoder={vt_meta['decoder_bytes']} B (cd={str(vt_meta['decoder_cdhash'])[:12]}...), "
            f"BlueTool={bt_meta['binary_bytes']} B (cd={str(bt_meta['binary_cdhash'])[:12]}...), "
            f"vpu_fw={vpu_fw_meta['raw_bytes']} B",
            flush=True,
        )

        # 6. Link kernel & enforce segment/symbol gates
        kdir = tmp / "kernel"
        kdir.mkdir()
        out_kernel = kdir / "native.unstripped.noctf"
        link_meta = link_kernel(
            tree_root, ios_obj, fl_swaps, wd_obj, armcpu_ar, abi_ar, support_ar, blobs_ar,
            driver_ars, out_kernel, kdir, clang=clang, clangxx=clangxx, nm=nm, otool=otool, env=env,
        )
        print(
            f"[6/8] Kernel link PASS: {link_meta['kernel_bytes']} B, __TEXT_EXEC={link_meta['text_exec_vmsize_hex']} "
            f"(margin={link_meta['text_exec_margin_hex']}), __DATA={link_meta['data_vmsize_hex']}, undef=0",
            flush=True,
        )

        # 7. Prelink fileset_match + tools/retained_emit.py + regression policy
        cfg = tomllib.loads(profile_toml.read_text(encoding="utf-8"))["kernel"]["prelink"]
        map_json = kdir / "map.json"
        run_cmd(
            [
                sys.executable, "-B", prelink_dir / "fileset_match.py",
                kernelcache, out_kernel, "--out", map_json, "--reference-kernel", ref_kernel,
            ],
            env=env,
        )
        fileset = kdir / "normal.fileset"
        emit_cmd: list[object] = [
            sys.executable, "-B", TOOLS_DIR / "retained_emit.py",
            "--xnu-prelink-dir", prelink_dir,
            kernelcache, out_kernel,
            "--map", map_json,
            "--output", fileset,
            "--allow-missing",
            "--unmapped-stub", "_unixnu_fileset_unmapped",
            "--early-security-init", cfg["early_security_init"],
        ]
        seen_roots = set(cfg["roots"])
        for r in cfg["roots"]:
            emit_cmd.extend(["--root", r])
        extra_roots = list(args.extra_kext_root) if args.extra_kext_root else ["com.apple.filesystems.lifs"]
        for er in extra_roots:
            if er and er not in seen_roots:
                seen_roots.add(er)
                emit_cmd.extend(["--root", er])
        run_cmd(emit_cmd, env=env)

        if str(unixnu_root / "scripts") not in sys.path:
            sys.path.insert(0, str(unixnu_root / "scripts"))
        from unixnu.kernel import check_prelink_regressions  # type: ignore

        normal_rec = json.loads((kdir / "normal.json").read_text(encoding="utf-8"))
        check_prelink_regressions(normal_rec, json.loads(PRELINK_POLICY_JSON.read_text(encoding="utf-8")))
        missing_c = sum(sum(v.values()) for v in normal_rec["missing"].values())
        stubbed_c = sum(sum(v.values()) for v in normal_rec["stubbed"].values())
        require(missing_c == 1 and stubbed_c == 11, f"unexpected prelink counts: {missing_c}/{stubbed_c}")
        fs_sha = sha256_file(fileset)
        print(f"[7/8] Prelink PASS: normal.fileset ({fileset.stat().st_size} B, {missing_c}/{stubbed_c}, sha256={fs_sha[:16]}...)", flush=True)

        # 8. Stage ESP FAT32 + ZBoot + ADT + Addons + TrustCache + Stage6M6 DynamicBoot -> Android v4 boot.img
        esp_root = tmp / "esp"
        pay_dir = esp_root / "EFI/UniXNU/Payloads"
        pay_dir.mkdir(parents=True, exist_ok=True)

        zboot_bytes = compress_zboot_lzma(fileset.read_bytes(), extreme=not args.no_zboot_extreme)
        (pay_dir / "kernel.macho.z").write_bytes(zboot_bytes)

        adt_bytes, adt_aid_info = patch_adt(adt_path.read_bytes(), persistent_storage=persistent_storage, acoustic_id=args.acoustic_id)
        (pay_dir / "kernel.macho.adt").write_bytes(adt_bytes)

        addon_bytes = gpu_addon_p.read_bytes()
        addon_merges: list[dict] = []
        for idx, b_add in enumerate(base_addons):
            addon_bytes, st = merge_ngpuadd2(addon_bytes, b_add.read_bytes())
            addon_merges.append({"label": f"base_{idx}", "name": b_add.name, **st})
        addon_bytes, st = merge_ngpuadd2(addon_bytes, cam_addon_bytes)
        addon_merges.append({"label": "camera_ext", **st})
        addon_bytes, st = merge_ngpuadd2(addon_bytes, vt_addon_bytes)
        addon_merges.append({"label": "vpu_vt", **st})
        addon_bytes, st = merge_ngpuadd2(addon_bytes, bt_addon_bytes)
        addon_merges.append({"label": "bt_userspace", **st})
        addon_bytes, st = merge_ngpuadd2(addon_bytes, vpu_fw_addon_bytes)
        addon_merges.append({"label": "vpu_firmware", **st})
        for idx, e_add in enumerate(args.extra_addon):
            addon_bytes, st = merge_ngpuadd2(addon_bytes, e_add.resolve().read_bytes())
            addon_merges.append({"label": f"extra_{idx}", "name": e_add.name, **st})
        if not args.no_recompress_addon:
            addon_bytes, rc_st = recompress_ngpuadd2_lossless(addon_bytes)
            addon_merges.append({"label": "recompress_z9", **rc_st})

        if is_prod:
            _, final_names = validate_ngpuadd2(addon_bytes, "prod_final_addon")
            validate_prod_addon_names(final_names)
        (pay_dir / "kernel.macho.gpuaddon").write_bytes(addon_bytes)

        tc_bytes = gpu_tc_p.read_bytes()
        tc_merges: list[dict] = []
        for idx, b_tc in enumerate(base_tcs):
            tc_bytes, st = merge_v2_trustcache_bundle(tc_bytes, _load_extra_cdhashes(b_tc))
            tc_merges.append({"label": f"base_{idx}", "name": b_tc.name, **st})
        tc_bytes, st = merge_v2_trustcache_bundle(tc_bytes, cam_cd_map)
        tc_merges.append({"label": "camera_ext", **st})
        tc_bytes, st = merge_v2_trustcache_bundle(tc_bytes, vt_cd_map)
        tc_merges.append({"label": "vpu_vt", **st})
        tc_bytes, st = merge_v2_trustcache_bundle(tc_bytes, bt_cd_map)
        tc_merges.append({"label": "bt_userspace", **st})
        for idx, e_tc in enumerate(args.extra_trustcache):
            tc_bytes, st = merge_v2_trustcache_bundle(tc_bytes, _load_extra_cdhashes(e_tc.resolve()))
            tc_merges.append({"label": f"extra_{idx}", "name": e_tc.name, **st})
        (pay_dir / "kernel.macho.trustcache").write_bytes(tc_bytes)

        shutil.copyfile(data_seed, pay_dir / "owner-data-1g.packed")
        shutil.copyfile(shngext1, pay_dir / "shngext1.bin")
        unixnu_toml_text = render_unixnu_toml(args_str, args.uefi_timeout, args.uefi_console)
        (esp_root / "EFI/UniXNU/unixnu.toml").write_text(unixnu_toml_text, encoding="utf-8")

        fat_bytes, fat_free = build_fat32_esp(
            esp_root,
            FAT_SECTORS,
            tmp,
            mformat=mformat_bin,
            mmd=mmd_bin,
            mcopy=mcopy_bin,
            mdir=mdir_bin,
            fsck_fat=fsck_fat_bin,
        )
        require(fat_free >= MIN_FAT32_FREE_BYTES, f"FAT32 free space < 2.00 MiB: {fat_free} B")

        boot_img, margin, trailing_meta = build_stage6_dynamic_image_and_boot_v4(
            stock_boot.read_bytes(), stage6_sec.read_bytes(), stage6_fd.read_bytes(), fat_bytes, tmp,
            host_clang=host_clang, lld=lld, llvm_nm=llvm_nm,
        )
        require(len(boot_img) == EXPECTED_BOOT_IMG_BYTES, f"unexpected boot.img size: {len(boot_img)} != {EXPECTED_BOOT_IMG_BYTES}")

        # Post-pack tokenized unixnu.toml + binary byte safety scan on boot.img
        validate_packed_boot_img(boot_img, unixnu_toml_text, is_prod=is_prod, watchdog=args.watchdog)

        out_img = args.out.resolve()
        out_img.parent.mkdir(parents=True, exist_ok=True)
        out_tmp = out_img.with_suffix(out_img.suffix + ".tmp")
        out_tmp.write_bytes(boot_img)
        os.replace(out_tmp, out_img)

        img_sha = sha256_bytes(boot_img)
        elapsed_s = round(time.monotonic() - t0, 2)
        report = {
            "status": "PASS",
            "mode": args.mode,
            "production_mode": is_prod,
            "audio_gate": audio_gate,
            "elapsed_s": elapsed_s,
            "boot_args": _redact_boot_args_for_report(args_str),
            "boot_args_bytes": args_len,
            "boot_args_headroom_bytes": 1023 - args_len,
            "kernel": link_meta,
            "prelink": {
                "fileset_bytes": fileset.stat().st_size,
                "fileset_sha256": fs_sha,
                "missing": missing_c,
                "stubbed": stubbed_c,
                "crypto_owner": (
                    normal_rec.get("statistics", {}).get("retained_crypto_seal_owner")
                    if isinstance(normal_rec.get("statistics"), dict)
                    else None
                )
                or normal_rec.get("retained_crypto_seal_owner"),
            },
            "payloads": {
                "zboot_bytes": len(zboot_bytes),
                "adt_bytes": len(adt_bytes),
                "adt_sha256": sha256_bytes(adt_bytes),
                "adt_acoustic_id": adt_aid_info,
                "camera_ext": cam_meta,
                "vpu_vt": vt_meta,
                "bt_userspace": bt_meta,
                "vpu_firmware": vpu_fw_meta,
                "addon_bytes": len(addon_bytes),
                "addon_merges": addon_merges,
                "trustcache_bytes": len(tc_bytes),
                "trustcache_merges": tc_merges,
            },
            "fat32_free_bytes": fat_free,
            "fat32_free_mib": round(fat_free / (1024 * 1024), 4),
            "boot_img": {
                "name": out_img.name,
                "bytes": len(boot_img),
                "sha256": img_sha,
                "margin_bytes": margin,
                **trailing_meta,
            },
        }
        rep_p = args.report_out.resolve()
        rep_p.parent.mkdir(parents=True, exist_ok=True)
        rep_p.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(
            f"[8/8] PACK PASS ({elapsed_s:.1f}s): {out_img} ({len(boot_img)} B, sha256={img_sha[:16]}..., "
            f"__DATA={link_meta['data_vmsize_hex']}, prelink={missing_c}/{stubbed_c}, "
            f"fat32_free={fat_free / (1024 * 1024):.2f} MiB, gate={audio_gate})",
            flush=True,
        )
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
