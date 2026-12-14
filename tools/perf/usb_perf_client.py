#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host-side TDBG v1 USB Performance Trace & Benchmark Client for TB376FC.

Communicates with Tb376fcUsbDebugLog over SM8735 DWC3.1 Interface 1 Bulk
endpoints EP 0x02 (OUT) / EP 0x82 (IN) using the 28-byte CRC-32 TDBG v1 wire
protocol:
  - 0x81 CMD_PING      : connectivity check ("PONG" + echo)
  - 0x82 CMD_STATUS    : 40-byte debuglog ring/session telemetry
  - 0x86 CMD_SWIPE     : trigger deterministic benchmark profiles (1..15)
  - 0x8A CMD_PWRKEY    : trigger synthetic 120 ms power-key pulse ("KEY1" -> "OKKY")
  - 0x8E CMD_PERF_CTRL : "PRF0" header, "PRFE" enable, "PRFD" disable, "PRFR" reset
  - 0x8F CMD_PERF_PULL : "PRFP" [+ le32(startOffset)] -> "OKPP" + le32(totalBytes)
                         followed by PKT_PERF_DATA (0x0B) chunks

Run `--self-test` for strictly offline verification using the built-in
MockTdbgTransport (touches ZERO USB devices).
"""

from __future__ import annotations

import argparse
import ctypes
import dataclasses
import errno
import fcntl
import json
import os
import struct
import sys
import tempfile
import time
import zlib
from pathlib import Path
from typing import Callable, Optional, Sequence

sys.dont_write_bytecode = True

# =============================================================================
# TDBG v1 Wire Protocol Constants (drivers/connectivity/usb/Tb376fcUsbDebugLog.h)
# =============================================================================
USB_VID_APPLE = 0x05AC
USB_PID_TB376FC = 0x12A8
USB_DBG_INTERFACE = 1
USB_EP_DBG_OUT = 0x02
USB_EP_DBG_IN = 0x82

TDBG_MAGIC = 0x47424454  # "TDBG" little-endian
TDBG_MAGIC_BYTES = b"TDBG"
TDBG_VERSION = 1
TDBG_HEADER_BYTES = 28
TDBG_HEADER_FMT = "<IBBBBIQHHI"  # 28 B: magic, ver, type, level, flags, seq, ts, len, rsv, crc32
TDBG_HEADER_NOCRC_FMT = "<IBBBBIQHH"  # first 24 B covered by CRC-32
TDBG_ABS_MAX_PAYLOAD = 4068

# Device -> Host packet types (0x01..0x7F)
PKT_LOG_DATA = 0x01
PKT_HEARTBEAT = 0x02
PKT_CMD_REPLY = 0x03
PKT_PANIC_FLUSH = 0x04
PKT_DROP_NOTICE = 0x05
PKT_PERF_DATA = 0x0B

# Host -> Device command opcodes (0x80..0xFF)
CMD_PING = 0x81
CMD_STATUS = 0x82
CMD_FLUSH = 0x83
CMD_SET_LEVEL = 0x84
CMD_SWIPE = 0x86
CMD_PWRKEY = 0x8A
CMD_PERF_CTRL = 0x8E
CMD_PERF_PULL = 0x8F

# Severity levels
LVL_INFO = 6

# Frame header flags
FLAG_TRUNCATED = 1 << 0
FLAG_PANIC = 1 << 1
FLAG_DROPPED_BEFORE = 1 << 2
FLAG_REPLY_ERROR = 1 << 3
FLAG_CHUNK_LAST = 0x80

# PerfTrace binary format ("PRF1") & USB control/pull opcodes
PERF_MAGIC = 0x50524631  # "PRF1" little-endian
PERF_VERSION = 1
PERF_HEADER_BYTES = 64
PERF_EVENT_BYTES = 32
PERF_HEADER_FMT = "<8I3Q2I"  # 64 B packed LE
PERF_EVENT_FMT = "<QIHHIIQ"  # 32 B packed LE
PERF_PULL_MAX_DATA = 3520
PERF_DEFAULT_TIMEBASE_HZ = 24_000_000
PERF_DEFAULT_GPU_CLK_HZ = 19_200_000
PERF_DEFAULT_RING_CAP = 65536

PERF_CTRL_HEADER = b"PRF0"
PERF_CTRL_ENABLE = b"PRFE"
PERF_CTRL_DISABLE = b"PRFD"
PERF_CTRL_RESET = b"PRFR"
PERF_PULL_MAGIC = b"PRFP"
PWRKEY_MAGIC = b"KEY1"

# PerfTrace event types relevant to benchmark harness
EVT_TOUCH_REPORT = 1
EVT_SCENARIO_MARKER = 16
MARKER_START = 1
MARKER_END = 2

# Canonical benchmark profile & scenario maps (matches Tb376fcBenchGestures.h)
BENCH_PROFILES: dict[str, int] = {
    "full": 5,
    "full_suite": 5,
    "pure": 6,
    "pure_suite": 6,
    "home_swipe": 10,
    "control_center": 11,
    "today_view": 12,
    "multitask_switch": 13,
    "vertical_scroll": 14,
    "pinch_pan": 15,
}

BENCH_PROFILE_DURATION_S: dict[int, float] = {
    5: 67.0,
    6: 64.0,
    10: 17.0,
    11: 12.0,
    12: 12.0,
    13: 12.5,
    14: 17.5,
    15: 14.0,
}

SCENARIO_NAMES: dict[int, str] = {
    1: "HOME_SWIPE",
    2: "CONTROL_CENTER",
    3: "TODAY_VIEW",
    4: "MULTITASK_SWITCH",
    5: "VERTICAL_SCROLL",
    6: "PINCH_PAN",
}


class TdbgProtocolError(RuntimeError):
    """Raised on wire-protocol framing, CRC, or device reply errors."""


@dataclasses.dataclass(frozen=True)
class TdbgFrame:
    pkt_type: int
    payload: bytes
    seq: int = 0
    timestamp: int = 0
    level: int = LVL_INFO
    flags: int = 0
    version: int = TDBG_VERSION


@dataclasses.dataclass(frozen=True)
class PerfHeader:
    magic: int
    version: int
    header_bytes: int
    event_bytes: int
    timebase_hz: int
    gpu_clk_hz: int
    ring_cap: int
    count: int
    total_written: int
    dropped: int
    start_seq: int
    flags: int
    reserved: int

    @classmethod
    def from_bytes(cls, raw: bytes) -> "PerfHeader":
        if len(raw) < PERF_HEADER_BYTES:
            raise TdbgProtocolError(
                f"PerfHeader truncated: expected {PERF_HEADER_BYTES} B, got {len(raw)} B"
            )
        vals = struct.unpack_from(PERF_HEADER_FMT, raw, 0)
        hdr = cls(*vals)
        if hdr.magic != PERF_MAGIC:
            raise TdbgProtocolError(f"Bad PerfHeader magic: 0x{hdr.magic:08x}")
        if hdr.version != PERF_VERSION:
            raise TdbgProtocolError(f"Unsupported PerfHeader version: {hdr.version}")
        if hdr.header_bytes != PERF_HEADER_BYTES or hdr.event_bytes != PERF_EVENT_BYTES:
            raise TdbgProtocolError(
                f"Unexpected PerfHeader geometry: hdr={hdr.header_bytes} evt={hdr.event_bytes}"
            )
        return hdr

    def to_bytes(self) -> bytes:
        return struct.pack(
            PERF_HEADER_FMT,
            self.magic,
            self.version,
            self.header_bytes,
            self.event_bytes,
            self.timebase_hz,
            self.gpu_clk_hz,
            self.ring_cap,
            self.count,
            self.total_written,
            self.dropped,
            self.start_seq,
            self.flags,
            self.reserved,
        )

    def expected_blob_bytes(self) -> int:
        return self.header_bytes + self.count * self.event_bytes

    def to_dict(self) -> dict[str, int]:
        return dataclasses.asdict(self)


@dataclasses.dataclass(frozen=True)
class PerfEvent:
    ts_ticks: int
    pid: int
    event_type: int
    cpu_flags: int
    arg0: int
    arg1: int
    aux: int

    @classmethod
    def from_bytes(cls, raw: bytes, offset: int = 0) -> "PerfEvent":
        if len(raw) - offset < PERF_EVENT_BYTES:
            raise TdbgProtocolError("PerfEvent truncated")
        return cls(*struct.unpack_from(PERF_EVENT_FMT, raw, offset))

    def to_bytes(self) -> bytes:
        return struct.pack(
            PERF_EVENT_FMT,
            self.ts_ticks,
            self.pid,
            self.event_type,
            self.cpu_flags,
            self.arg0,
            self.arg1,
            self.aux,
        )


@dataclasses.dataclass(frozen=True)
class DebugStatus:
    total_written: int
    dropped_bytes: int
    tx_frames_sent: int
    rx_cmds_processed: int
    smmu_fault_count: int
    min_log_level: int
    panic_flag: int
    ring_used: int

    @classmethod
    def from_bytes(cls, raw: bytes) -> "DebugStatus":
        if len(raw) < 40:
            raise TdbgProtocolError(f"CMD_STATUS reply too short: {len(raw)} B")
        tw, db, tx, rx, sf, lvl, pf, used = struct.unpack_from("<4QIBBH", raw, 0)
        return cls(tw, db, tx, rx, sf, lvl, pf, used)

    def to_dict(self) -> dict[str, int]:
        return dataclasses.asdict(self)


# =============================================================================
# TDBG Frame Codec
# =============================================================================
def compute_tdbg_crc32(hdr24: bytes, payload: bytes) -> int:
    crc = zlib.crc32(hdr24, 0)
    if payload:
        crc = zlib.crc32(payload, crc)
    return crc & 0xFFFFFFFF


def encode_tdbg_frame(
    pkt_type: int,
    payload: bytes = b"",
    *,
    seq: int = 1,
    timestamp: int = 0,
    level: int = LVL_INFO,
    flags: int = 0,
    version: int = TDBG_VERSION,
) -> bytes:
    if len(payload) > TDBG_ABS_MAX_PAYLOAD:
        raise TdbgProtocolError(
            f"TDBG payload {len(payload)} exceeds max {TDBG_ABS_MAX_PAYLOAD}"
        )
    hdr24 = struct.pack(
        TDBG_HEADER_NOCRC_FMT,
        TDBG_MAGIC,
        version & 0xFF,
        pkt_type & 0xFF,
        level & 0xFF,
        flags & 0xFF,
        seq & 0xFFFFFFFF,
        timestamp & 0xFFFFFFFFFFFFFFFF,
        len(payload),
        0,
    )
    crc = compute_tdbg_crc32(hdr24, payload)
    return hdr24 + struct.pack("<I", crc) + payload


def decode_tdbg_frame(buf: bytes, offset: int = 0) -> tuple[TdbgFrame, int]:
    if len(buf) - offset < TDBG_HEADER_BYTES:
        raise TdbgProtocolError(
            f"Incomplete TDBG header: {len(buf) - offset} < {TDBG_HEADER_BYTES}"
        )
    magic, version, pkt_type, level, flags, seq, ts, pay_len, reserved, crc = (
        struct.unpack_from(TDBG_HEADER_FMT, buf, offset)
    )
    if magic != TDBG_MAGIC:
        raise TdbgProtocolError(f"Bad TDBG magic: 0x{magic:08x}")
    if version != TDBG_VERSION:
        raise TdbgProtocolError(f"Unsupported TDBG version: {version}")
    if reserved != 0:
        raise TdbgProtocolError(f"Non-zero TDBG reserved field: 0x{reserved:04x}")
    if pay_len > TDBG_ABS_MAX_PAYLOAD:
        raise TdbgProtocolError(f"TDBG payloadLen {pay_len} exceeds max {TDBG_ABS_MAX_PAYLOAD}")
    total_len = TDBG_HEADER_BYTES + pay_len
    if len(buf) - offset < total_len:
        raise TdbgProtocolError(
            f"Truncated TDBG payload: need {total_len} B, have {len(buf) - offset} B"
        )
    hdr24 = buf[offset : offset + 24]
    payload = buf[offset + TDBG_HEADER_BYTES : offset + total_len]
    calc_crc = compute_tdbg_crc32(hdr24, payload)
    if calc_crc != crc:
        raise TdbgProtocolError(
            f"TDBG CRC-32 mismatch: wire=0x{crc:08x} calc=0x{calc_crc:08x}"
        )
    return (
        TdbgFrame(
            pkt_type=pkt_type,
            payload=payload,
            seq=seq,
            timestamp=ts,
            level=level,
            flags=flags,
            version=version,
        ),
        offset + total_len,
    )


def decode_tdbg_stream(raw: bytes) -> list[TdbgFrame]:
    """Decode one or more concatenated TDBG frames from a single USB read."""
    frames: list[TdbgFrame] = []
    pos = 0
    while pos < len(raw):
        # Resync to next "TDBG" magic if stray padding precedes a frame.
        if raw[pos : pos + 4] != TDBG_MAGIC_BYTES:
            nxt = raw.find(TDBG_MAGIC_BYTES, pos)
            if nxt < 0:
                raise TdbgProtocolError(f"No TDBG magic found in {len(raw) - pos} trailing bytes")
            pos = nxt
        frame, pos = decode_tdbg_frame(raw, pos)
        frames.append(frame)
    return frames


def resolve_profile(spec: str | int) -> int:
    if isinstance(spec, int):
        prof = spec
    else:
        key = spec.strip().lower().replace("-", "_")
        if key in BENCH_PROFILES:
            prof = BENCH_PROFILES[key]
        else:
            try:
                prof = int(key, 0)
            except ValueError as exc:
                valid = ", ".join(sorted(BENCH_PROFILES.keys()))
                raise ValueError(f"Unknown swipe profile '{spec}' (valid: 1..15 or {valid})") from exc
    if prof < 1 or prof > 15:
        raise ValueError(f"CMD_SWIPE profile {prof} out of valid range 1..15")
    return prof


# =============================================================================
# Pluggable USB Transport Abstraction
# =============================================================================
class UsbTransport:
    def write_ep(self, data: bytes, timeout_ms: int = 2000) -> int:
        raise NotImplementedError

    def read_ep(self, max_bytes: int = 4096, timeout_ms: int = 2000) -> bytes:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def __enter__(self) -> "UsbTransport":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


class PyUsbTransport(UsbTransport):
    """Live USB Bulk EP 0x02/0x82 transport backed by pyusb (lazy-imported)."""

    def __init__(
        self,
        vid: int = USB_VID_APPLE,
        pid: int = USB_PID_TB376FC,
        interface: int = USB_DBG_INTERFACE,
        ep_out: int = USB_EP_DBG_OUT,
        ep_in: int = USB_EP_DBG_IN,
    ) -> None:
        import usb.core  # type: ignore
        import usb.util  # type: ignore

        self._usb_core = usb.core
        self._usb_util = usb.util
        self._interface = interface
        self._ep_out = ep_out
        self._ep_in = ep_in

        dev = usb.core.find(idVendor=vid, idProduct=pid)
        if dev is None:
            raise TdbgProtocolError(f"USB device {vid:04x}:{pid:04x} not found")
        self._dev = dev
        try:
            if dev.is_kernel_driver_active(interface):
                dev.detach_kernel_driver(interface)
        except (NotImplementedError, usb.core.USBError):
            pass
        usb.util.claim_interface(dev, interface)

    def write_ep(self, data: bytes, timeout_ms: int = 2000) -> int:
        return int(self._dev.write(self._ep_out, data, timeout=timeout_ms))

    def read_ep(self, max_bytes: int = 4096, timeout_ms: int = 2000) -> bytes:
        try:
            return bytes(self._dev.read(self._ep_in, max_bytes, timeout=timeout_ms))
        except self._usb_core.USBTimeoutError:
            return b""

    def close(self) -> None:
        if getattr(self, "_dev", None) is not None:
            try:
                self._usb_util.release_interface(self._dev, self._interface)
            except Exception:
                pass
            try:
                self._usb_util.dispose_resources(self._dev)
            except Exception:
                pass
            self._dev = None


class _UsbdevfsBulkTransfer(ctypes.Structure):
    _fields_ = [
        ("ep", ctypes.c_uint32),
        ("len", ctypes.c_uint32),
        ("timeout", ctypes.c_uint32),
        ("data", ctypes.c_void_p),
    ]


class LinuxUsbfsTransport(UsbTransport):
    """Pure-stdlib Linux usbdevfs transport fallback when pyusb is absent."""

    _IOCTL_CLAIMINTERFACE = 0x8004550F
    _IOCTL_RELEASEINTERFACE = 0x80045510
    _IOCTL_BULK = 0xC0185502

    def __init__(
        self,
        vid: int = USB_VID_APPLE,
        pid: int = USB_PID_TB376FC,
        interface: int = USB_DBG_INTERFACE,
        ep_out: int = USB_EP_DBG_OUT,
        ep_in: int = USB_EP_DBG_IN,
        dev_path: Optional[str] = None,
    ) -> None:
        self._interface = interface
        self._ep_out = ep_out
        self._ep_in = ep_in
        path = dev_path or self._find_usbfs_device(vid, pid)
        if not path:
            raise TdbgProtocolError(f"USB device {vid:04x}:{pid:04x} not found in /sys/bus/usb")
        self._fd = os.open(path, os.O_RDWR)
        try:
            iface_buf = struct.pack("<I", interface)
            fcntl.ioctl(self._fd, self._IOCTL_CLAIMINTERFACE, iface_buf)
        except OSError:
            os.close(self._fd)
            self._fd = -1
            raise

    @staticmethod
    def _find_usbfs_device(vid: int, pid: int) -> Optional[str]:
        usb_root = Path("/sys/bus/usb/devices")
        if not usb_root.exists():
            return None
        want_v = f"{vid:04x}"
        want_p = f"{pid:04x}"
        for entry in sorted(usb_root.iterdir()):
            v_file = entry / "idVendor"
            p_file = entry / "idProduct"
            b_file = entry / "busnum"
            d_file = entry / "devnum"
            if not (v_file.exists() and p_file.exists() and b_file.exists() and d_file.exists()):
                continue
            try:
                if v_file.read_text().strip().lower() == want_v and p_file.read_text().strip().lower() == want_p:
                    bus = int(b_file.read_text().strip())
                    dev = int(d_file.read_text().strip())
                    return f"/dev/bus/usb/{bus:03d}/{dev:03d}"
            except OSError:
                continue
        return None

    def write_ep(self, data: bytes, timeout_ms: int = 2000) -> int:
        buf = ctypes.create_string_buffer(data, len(data))
        xfer = _UsbdevfsBulkTransfer(
            ep=self._ep_out,
            len=len(data),
            timeout=timeout_ms,
            data=ctypes.addressof(buf),
        )
        return int(fcntl.ioctl(self._fd, self._IOCTL_BULK, xfer))

    def read_ep(self, max_bytes: int = 4096, timeout_ms: int = 2000) -> bytes:
        buf = ctypes.create_string_buffer(max_bytes)
        xfer = _UsbdevfsBulkTransfer(
            ep=self._ep_in,
            len=max_bytes,
            timeout=timeout_ms,
            data=ctypes.addressof(buf),
        )
        try:
            n = int(fcntl.ioctl(self._fd, self._IOCTL_BULK, xfer))
            return buf.raw[:n]
        except OSError as exc:
            if exc.errno in (errno.ETIMEDOUT, errno.EAGAIN):
                return b""
            raise

    def close(self) -> None:
        if getattr(self, "_fd", -1) >= 0:
            try:
                fcntl.ioctl(self._fd, self._IOCTL_RELEASEINTERFACE, struct.pack("<I", self._interface))
            except OSError:
                pass
            os.close(self._fd)
            self._fd = -1


def open_live_transport(
    transport_kind: str = "auto",
    *,
    vid: int = USB_VID_APPLE,
    pid: int = USB_PID_TB376FC,
    dev_path: Optional[str] = None,
) -> UsbTransport:
    if transport_kind == "pyusb":
        return PyUsbTransport(vid=vid, pid=pid)
    if transport_kind == "usbfs":
        return LinuxUsbfsTransport(vid=vid, pid=pid, dev_path=dev_path)
    if transport_kind == "auto":
        try:
            return PyUsbTransport(vid=vid, pid=pid)
        except ImportError:
            return LinuxUsbfsTransport(vid=vid, pid=pid, dev_path=dev_path)
        except ValueError as exc:
            if type(exc).__name__ == "NoBackendError":
                return LinuxUsbfsTransport(vid=vid, pid=pid, dev_path=dev_path)
            raise
    raise ValueError(f"Unsupported transport kind: {transport_kind}")


# =============================================================================
# High-Level TDBG Perf Client
# =============================================================================
class UsbPerfClient:
    """Clean client for TDBG v1 perf-trace control, trace pull, swipe & pwrkey."""

    def __init__(
        self,
        transport: UsbTransport,
        *,
        log_callback: Optional[Callable[[bytes], None]] = None,
    ) -> None:
        self._tp = transport
        self._seq = 0
        self._log_cb = log_callback
        self._rx_queue: list[TdbgFrame] = []

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        return self._seq

    def _send_cmd(self, opcode: int, payload: bytes = b"", timeout_ms: int = 2000) -> None:
        frame = encode_tdbg_frame(opcode, payload, seq=self._next_seq())
        written = self._tp.write_ep(frame, timeout_ms=timeout_ms)
        if written != len(frame):
            raise TdbgProtocolError(f"Short Bulk OUT write: {written}/{len(frame)} B")

    def _read_next_frame(self, timeout_ms: int = 2000) -> Optional[TdbgFrame]:
        if self._rx_queue:
            return self._rx_queue.pop(0)
        raw = self._tp.read_ep(4096, timeout_ms=timeout_ms)
        if not raw:
            return None
        frames = decode_tdbg_stream(raw)
        if not frames:
            return None
        self._rx_queue.extend(frames[1:])
        return frames[0]

    def _handle_background_frame(self, frame: TdbgFrame) -> None:
        if frame.pkt_type in (PKT_LOG_DATA, PKT_PANIC_FLUSH) and self._log_cb is not None:
            self._log_cb(frame.payload)

    def _await_cmd_reply(self, timeout_s: float = 5.0) -> TdbgFrame:
        deadline = time.monotonic() + timeout_s
        while True:
            rem_ms = max(50, int((deadline - time.monotonic()) * 1000))
            frame = self._read_next_frame(timeout_ms=min(rem_ms, 500))
            if frame is None:
                if time.monotonic() >= deadline:
                    raise TdbgProtocolError("Timed out waiting for PKT_CMD_REPLY")
                continue
            if frame.pkt_type == PKT_CMD_REPLY:
                return frame
            self._handle_background_frame(frame)
            if time.monotonic() >= deadline:
                raise TdbgProtocolError("Timed out waiting for PKT_CMD_REPLY (only background traffic)")

    def _cmd_exchange(self, opcode: int, payload: bytes = b"", timeout_s: float = 5.0) -> TdbgFrame:
        self._send_cmd(opcode, payload, timeout_ms=int(timeout_s * 1000))
        return self._await_cmd_reply(timeout_s=timeout_s)

    def ping(self, echo: bytes = b"", timeout_s: float = 3.0) -> bytes:
        rep = self._cmd_exchange(CMD_PING, echo, timeout_s=timeout_s)
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or not rep.payload.startswith(b"PONG"):
            raise TdbgProtocolError(f"CMD_PING failed: flags=0x{rep.flags:02x} payload={rep.payload!r}")
        return rep.payload[4:]

    def status(self, timeout_s: float = 3.0) -> DebugStatus:
        rep = self._cmd_exchange(CMD_STATUS, b"", timeout_s=timeout_s)
        if (rep.flags & FLAG_REPLY_ERROR) != 0:
            raise TdbgProtocolError(f"CMD_STATUS failed: flags=0x{rep.flags:02x}")
        return DebugStatus.from_bytes(rep.payload)

    def swipe(self, profile: str | int, timeout_s: float = 5.0) -> int:
        prof = resolve_profile(profile)
        rep = self._cmd_exchange(CMD_SWIPE, bytes([prof]), timeout_s=timeout_s)
        expected = b"OKSW" + bytes([prof])
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or rep.payload != expected:
            raise TdbgProtocolError(
                f"CMD_SWIPE({prof}) rejected: flags=0x{rep.flags:02x} payload={rep.payload!r}"
            )
        return prof

    def pwrkey(self, timeout_s: float = 5.0) -> None:
        rep = self._cmd_exchange(CMD_PWRKEY, PWRKEY_MAGIC, timeout_s=timeout_s)
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or rep.payload != b"OKKY":
            raise TdbgProtocolError(
                f"CMD_PWRKEY rejected: flags=0x{rep.flags:02x} payload={rep.payload!r}"
            )

    def _perf_ctrl(self, req: bytes, ok_prefix: bytes, timeout_s: float = 5.0) -> PerfHeader:
        rep = self._cmd_exchange(CMD_PERF_CTRL, req, timeout_s=timeout_s)
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or not rep.payload.startswith(ok_prefix):
            detail = rep.payload[:4].decode("ascii", errors="replace")
            if len(rep.payload) >= 8 and rep.payload.startswith(b"NOPE"):
                err_code = struct.unpack_from("<i", rep.payload, 4)[0]
                raise TdbgProtocolError(
                    f"CMD_PERF_CTRL({req.decode('ascii')}) failed: {detail} err={err_code}"
                )
            raise TdbgProtocolError(
                f"CMD_PERF_CTRL({req.decode('ascii')}) failed: flags=0x{rep.flags:02x} payload={rep.payload!r}"
            )
        if len(rep.payload) < 4 + PERF_HEADER_BYTES:
            raise TdbgProtocolError(
                f"CMD_PERF_CTRL({req.decode('ascii')}) reply truncated: {len(rep.payload)} B"
            )
        return PerfHeader.from_bytes(rep.payload[4 : 4 + PERF_HEADER_BYTES])

    def perf_header(self, timeout_s: float = 5.0) -> PerfHeader:
        return self._perf_ctrl(PERF_CTRL_HEADER, b"OKP0", timeout_s=timeout_s)

    def perf_enable(self, timeout_s: float = 5.0) -> PerfHeader:
        return self._perf_ctrl(PERF_CTRL_ENABLE, b"OKPE", timeout_s=timeout_s)

    def perf_disable(self, timeout_s: float = 5.0) -> PerfHeader:
        return self._perf_ctrl(PERF_CTRL_DISABLE, b"OKPD", timeout_s=timeout_s)

    def perf_reset(self, timeout_s: float = 5.0) -> PerfHeader:
        return self._perf_ctrl(PERF_CTRL_RESET, b"OKPR", timeout_s=timeout_s)

    def _start_pull_stream(self, start_offset: int, timeout_s: float) -> int:
        if start_offset < 0:
            raise ValueError(f"Invalid start_offset: {start_offset}")
        payload = PERF_PULL_MAGIC if start_offset == 0 else (PERF_PULL_MAGIC + struct.pack("<I", start_offset))
        rep = self._cmd_exchange(CMD_PERF_PULL, payload, timeout_s=timeout_s)
        if len(rep.payload) < 8:
            raise TdbgProtocolError(
                f"CMD_PERF_PULL reply invalid: flags=0x{rep.flags:02x} payload={rep.payload!r}"
            )
        tag = rep.payload[:4]
        total_bytes = struct.unpack_from("<I", rep.payload, 4)[0]
        if (rep.flags & FLAG_REPLY_ERROR) != 0 or tag != b"OKPP":
            raise TdbgProtocolError(
                f"CMD_PERF_PULL(offset={start_offset}) rejected: "
                f"tag={tag!r} total_bytes={total_bytes} flags=0x{rep.flags:02x}"
            )
        if total_bytes < PERF_HEADER_BYTES:
            raise TdbgProtocolError(f"CMD_PERF_PULL returned implausible total_bytes={total_bytes}")
        return total_bytes

    def perf_pull(
        self,
        *,
        start_offset: int = 0,
        resume_retries: int = 3,
        timeout_s: float = 30.0,
        validate_blob: bool = True,
    ) -> tuple[bytes, PerfHeader | None]:
        """Pull the full `.prf1` binary trace (or slice from `start_offset`) with gap recovery."""
        total_bytes = self._start_pull_stream(start_offset, timeout_s=min(timeout_s, 5.0))
        expected_slice_len = total_bytes - start_offset
        buf = bytearray(total_bytes)
        received = bytearray(total_bytes)  # 1 per byte received
        for idx in range(start_offset):
            received[idx] = 1

        def first_missing_offset() -> int:
            try:
                return received.index(0, start_offset)
            except ValueError:
                return total_bytes

        attempts_left = max(0, resume_retries)
        deadline = time.monotonic() + timeout_s
        while True:
            got_last = False
            stall_deadline = min(deadline, time.monotonic() + 3.0)
            while True:
                rem_ms = max(25, int((stall_deadline - time.monotonic()) * 1000))
                frame = self._read_next_frame(timeout_ms=min(rem_ms, 250))
                if frame is None:
                    if time.monotonic() >= stall_deadline or time.monotonic() >= deadline:
                        break
                    continue
                if frame.pkt_type != PKT_PERF_DATA:
                    self._handle_background_frame(frame)
                    continue
                if len(frame.payload) < 5:
                    raise TdbgProtocolError(f"Malformed PKT_PERF_DATA chunk len={len(frame.payload)}")
                chunk_off = struct.unpack_from("<I", frame.payload, 0)[0]
                chunk_data = frame.payload[4:]
                chunk_end = chunk_off + len(chunk_data)
                if chunk_off >= total_bytes or chunk_end > total_bytes:
                    raise TdbgProtocolError(
                        f"PKT_PERF_DATA out of bounds: off={chunk_off} len={len(chunk_data)} total={total_bytes}"
                    )
                buf[chunk_off:chunk_end] = chunk_data
                received[chunk_off:chunk_end] = b"\x01" * len(chunk_data)
                stall_deadline = min(deadline, time.monotonic() + 3.0)
                if (frame.flags & FLAG_CHUNK_LAST) != 0:
                    got_last = True
                    break

            missing_at = first_missing_offset()
            if missing_at >= total_bytes:
                break
            if attempts_left <= 0 or time.monotonic() >= deadline:
                missing_cnt = received[start_offset:].count(0)
                raise TdbgProtocolError(
                    f"Incomplete perf trace pull: missing {missing_cnt}/{expected_slice_len} B "
                    f"(first gap at offset {missing_at}, got_last={got_last})"
                )
            attempts_left -= 1
            retry_total = self._start_pull_stream(missing_at, timeout_s=min(5.0, max(0.5, deadline - time.monotonic())))
            if retry_total != total_bytes:
                raise TdbgProtocolError(
                    f"Trace size changed during resume pull: {total_bytes} -> {retry_total}"
                )

        out = bytes(buf[start_offset:total_bytes])
        hdr: Optional[PerfHeader] = None
        if start_offset == 0 and validate_blob:
            hdr = PerfHeader.from_bytes(out)
            if hdr.expected_blob_bytes() != len(out):
                raise TdbgProtocolError(
                    f"Pulled .prf1 size mismatch: header expects {hdr.expected_blob_bytes()} B, got {len(out)} B"
                )
        return out, hdr

    def run_benchmark(
        self,
        profile: str | int,
        out_path: Path,
        *,
        wait_s: Optional[float] = None,
        settle_s: float = 0.5,
        reset_before: bool = True,
        disable_after: bool = True,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> dict[str, object]:
        """Run a full enable -> reset -> swipe -> wait -> disable -> pull cycle."""
        prof = resolve_profile(profile)
        self.perf_enable()
        if reset_before:
            self.perf_reset()
        self.swipe(prof)
        dur_s = BENCH_PROFILE_DURATION_S.get(prof, 15.0) if wait_s is None else wait_s
        if dur_s > 0.0:
            sleep_fn(dur_s)
        if settle_s > 0.0:
            sleep_fn(settle_s)
        if disable_after:
            self.perf_disable()
        blob, hdr = self.perf_pull()
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_bytes(blob)
        return {
            "profile": prof,
            "output_path": str(out_path),
            "bytes_written": len(blob),
            "header": hdr.to_dict() if hdr is not None else None,
        }


# =============================================================================
# Offline Mock Transport (exact device-side TDBG + PerfTrace state machine)
# =============================================================================
class MockTdbgTransport(UsbTransport):
    """In-memory emulator of Tb376fcUsbDebugLog + Tb376fcPerfTrace for --self-test."""

    def __init__(
        self,
        *,
        inject_log_chatter: bool = True,
        drop_chunk_once_index: int = -1,
        fail_enable_oom: bool = False,
        header_unavailable: bool = False,
    ) -> None:
        self.inject_log_chatter = inject_log_chatter
        self.drop_chunk_once_index = drop_chunk_once_index
        self.fail_enable_oom = fail_enable_oom
        self.header_unavailable = header_unavailable

        self.enabled = False
        self.ring_allocated = False
        self.events: list[PerfEvent] = []
        self.total_written = 0
        self.dropped = 0
        self.start_seq = 0
        self.swipe_history: list[int] = []
        self.pwrkey_count = 0
        self.tx_seq = 0
        self.rx_cmds = 0
        self.tx_queue: list[bytes] = []
        self._tick = 24_000_000
        self._chunks_dropped = 0

    def _next_tx_seq(self) -> int:
        self.tx_seq += 1
        return self.tx_seq

    def _enqueue(self, pkt_type: int, payload: bytes, flags: int = 0, level: int = LVL_INFO) -> None:
        frame = encode_tdbg_frame(
            pkt_type, payload, seq=self._next_tx_seq(), timestamp=self._tick, level=level, flags=flags
        )
        self.tx_queue.append(frame)

    def _build_header(self) -> PerfHeader:
        flags = 0x1 if self.enabled else 0x0
        if self.dropped > 0:
            flags |= 0x2
        return PerfHeader(
            magic=PERF_MAGIC,
            version=PERF_VERSION,
            header_bytes=PERF_HEADER_BYTES,
            event_bytes=PERF_EVENT_BYTES,
            timebase_hz=PERF_DEFAULT_TIMEBASE_HZ,
            gpu_clk_hz=PERF_DEFAULT_GPU_CLK_HZ,
            ring_cap=PERF_DEFAULT_RING_CAP,
            count=len(self.events),
            total_written=self.total_written,
            dropped=self.dropped,
            start_seq=self.start_seq,
            flags=flags,
            reserved=0,
        )

    def _serialize_perf_blob(self) -> bytes:
        parts = [self._build_header().to_bytes()]
        for ev in self.events:
            parts.append(ev.to_bytes())
        return b"".join(parts)

    def record_event(
        self,
        event_type: int,
        *,
        pid: int = 0,
        cpu_flags: int = 0,
        arg0: int = 0,
        arg1: int = 0,
        aux: int = 0,
        dt_ticks: int = 200_000,
    ) -> None:
        if not self.enabled:
            return
        self._tick += dt_ticks
        self.events.append(
            PerfEvent(self._tick, pid, event_type, cpu_flags, arg0, arg1, aux)
        )
        self.total_written += 1

    def _simulate_swipe_events(self, profile: int) -> None:
        if not self.enabled:
            return
        if profile in (5, 6):
            scenarios = [1, 2, 3, 4, 5]
        elif 10 <= profile <= 15:
            scenarios = [profile - 9]
        else:
            scenarios = []
        for sid in scenarios:
            self.record_event(EVT_SCENARIO_MARKER, arg0=sid, arg1=MARKER_START, aux=(profile << 32))
            for step in range(4):
                x = 630 + step * 500
                y = 1095
                self.record_event(
                    EVT_TOUCH_REPORT,
                    arg0=(x << 16) | y,
                    arg1=(1 << 24) | (1 << 16) | (2 << 8),
                    aux=step + 1,
                    dt_ticks=192_000,
                )
            self.record_event(EVT_SCENARIO_MARKER, arg0=sid, arg1=MARKER_END, aux=(profile << 32) | 1000)

    def _enqueue_pull_chunks(self, blob: bytes, start_offset: int) -> None:
        off = start_offset
        total = len(blob)
        chunk_idx = 0
        while off < total:
            rem = total - off
            take = min(rem, PERF_PULL_MAX_DATA)
            # Match firmware ZLP-avoidance rule: never emit exact 512B USB HS multiple
            if ((TDBG_HEADER_BYTES + 4 + take) & 511) == 0 and take > 1:
                take -= 1
            chunk_payload = struct.pack("<I", off) + blob[off : off + take]
            off += take
            is_last = off >= total
            flags = FLAG_CHUNK_LAST if is_last else 0
            if self.inject_log_chatter and (chunk_idx % 3 == 1):
                self._enqueue(PKT_LOG_DATA, f"[mock-log] chunk={chunk_idx}\n".encode("ascii"))
            if chunk_idx == self.drop_chunk_once_index and self._chunks_dropped == 0:
                self._chunks_dropped += 1
            else:
                self._enqueue(PKT_PERF_DATA, chunk_payload, flags=flags)
            chunk_idx += 1

    def write_ep(self, data: bytes, timeout_ms: int = 2000) -> int:
        frame, _ = decode_tdbg_frame(data, 0)
        self.rx_cmds += 1
        if self.inject_log_chatter:
            self._enqueue(PKT_LOG_DATA, b"[mock-log] background line\n")
            if (self.rx_cmds % 2) == 0:
                self._enqueue(PKT_HEARTBEAT, b"HB")

        op = frame.pkt_type
        pay = frame.payload

        if op == CMD_PING:
            self._enqueue(PKT_CMD_REPLY, b"PONG" + pay[:240])
        elif op == CMD_STATUS:
            status_pay = struct.pack("<4QIBBH", 4096, 0, self.tx_seq, self.rx_cmds, 0, 7, 0, 128)
            self._enqueue(PKT_CMD_REPLY, status_pay)
        elif op == CMD_SWIPE:
            if len(pay) == 1 and 1 <= pay[0] <= 15:
                self.swipe_history.append(pay[0])
                self._simulate_swipe_events(pay[0])
                self._enqueue(PKT_CMD_REPLY, b"OKSW" + pay)
            else:
                self._enqueue(PKT_CMD_REPLY, b"ERR", flags=FLAG_REPLY_ERROR)
        elif op == CMD_PWRKEY:
            if pay == PWRKEY_MAGIC:
                self.pwrkey_count += 1
                self._enqueue(PKT_CMD_REPLY, b"OKKY")
            else:
                self._enqueue(PKT_CMD_REPLY, b"ERR", flags=FLAG_REPLY_ERROR)
        elif op == CMD_PERF_CTRL:
            if pay == PERF_CTRL_HEADER:
                if self.header_unavailable:
                    self._enqueue(PKT_CMD_REPLY, b"NOP0", flags=FLAG_REPLY_ERROR)
                else:
                    self._enqueue(PKT_CMD_REPLY, b"OKP0" + self._build_header().to_bytes())
            elif pay == PERF_CTRL_ENABLE:
                if self.fail_enable_oom:
                    self._enqueue(PKT_CMD_REPLY, b"NOPE" + struct.pack("<i", -15), flags=FLAG_REPLY_ERROR)
                else:
                    self.ring_allocated = True
                    self.enabled = True
                    self._enqueue(PKT_CMD_REPLY, b"OKPE" + self._build_header().to_bytes())
            elif pay == PERF_CTRL_DISABLE:
                self.enabled = False
                self._enqueue(PKT_CMD_REPLY, b"OKPD" + self._build_header().to_bytes())
            elif pay == PERF_CTRL_RESET:
                self.events.clear()
                self.total_written = 0
                self.dropped = 0
                self.start_seq = 0
                self._enqueue(PKT_CMD_REPLY, b"OKPR" + self._build_header().to_bytes())
            else:
                self._enqueue(PKT_CMD_REPLY, b"ERR", flags=FLAG_REPLY_ERROR)
        elif op == CMD_PERF_PULL:
            if len(pay) == 4 and pay == PERF_PULL_MAGIC:
                start_off = 0
            elif len(pay) == 8 and pay[:4] == PERF_PULL_MAGIC:
                start_off = struct.unpack_from("<I", pay, 4)[0]
            else:
                self._enqueue(PKT_CMD_REPLY, b"ERR", flags=FLAG_REPLY_ERROR)
                return len(data)
            blob = self._serialize_perf_blob()
            total = len(blob)
            if start_off >= total:
                self._enqueue(PKT_CMD_REPLY, b"NOPP" + struct.pack("<I", total), flags=FLAG_REPLY_ERROR)
            else:
                self._enqueue(PKT_CMD_REPLY, b"OKPP" + struct.pack("<I", total))
                self._enqueue_pull_chunks(blob, start_off)
        else:
            self._enqueue(PKT_CMD_REPLY, b"UNK", flags=FLAG_REPLY_ERROR)
        return len(data)

    def read_ep(self, max_bytes: int = 4096, timeout_ms: int = 2000) -> bytes:
        if not self.tx_queue:
            return b""
        # Occasionally concatenate two small frames to verify multi-frame stream decoding.
        first = self.tx_queue.pop(0)
        if self.tx_queue and len(first) + len(self.tx_queue[0]) <= max_bytes and len(first) < 256:
            first = first + self.tx_queue.pop(0)
        return first


# =============================================================================
# Offline Self-Test Suite (zero USB hardware access)
# =============================================================================
def run_self_test() -> int:
    # 1. Codec round-trip, CRC rejection, malformed header rejection, multi-frame stream
    raw = encode_tdbg_frame(CMD_PING, b"hello-perf", seq=42, timestamp=123456789)
    assert len(raw) == TDBG_HEADER_BYTES + 10
    dec, next_off = decode_tdbg_frame(raw, 0)
    assert next_off == len(raw)
    assert dec.pkt_type == CMD_PING and dec.payload == b"hello-perf" and dec.seq == 42

    corrupted = bytearray(raw)
    corrupted[-1] ^= 0x01
    try:
        decode_tdbg_frame(bytes(corrupted), 0)
        raise AssertionError("Corrupted CRC should have failed")
    except TdbgProtocolError as exc:
        assert "CRC-32 mismatch" in str(exc)

    for bad_hdr, want_err in (
        (b"XXXX" + raw[4:], "Bad TDBG magic"),
        (raw[:4] + b"\x02" + raw[5:], "Unsupported TDBG version"),
        (raw[:22] + b"\x01\x00" + raw[24:], "Non-zero TDBG reserved"),
    ):
        try:
            decode_tdbg_frame(bad_hdr, 0)
            raise AssertionError(f"Expected failure: {want_err}")
        except TdbgProtocolError as exc:
            assert want_err in str(exc)

    f1 = encode_tdbg_frame(PKT_LOG_DATA, b"line1\n", seq=1)
    f2 = encode_tdbg_frame(PKT_CMD_REPLY, b"PONG", seq=2)
    stream_frames = decode_tdbg_stream(f1 + f2)
    assert len(stream_frames) == 2 and stream_frames[1].payload == b"PONG"

    # 2. Basic commands: PING, STATUS, PWRKEY, SWIPE (1..15 valid, 0 & 16 rejected)
    logs: list[bytes] = []
    mock = MockTdbgTransport(inject_log_chatter=True)
    client = UsbPerfClient(mock, log_callback=logs.append)
    assert client.ping(b"abc") == b"abc"
    st = client.status()
    assert st.total_written == 4096 and st.rx_cmds_processed >= 2
    client.pwrkey()
    assert mock.pwrkey_count == 1
    assert len(logs) >= 2  # Interleaved log chatter was delivered cleanly

    for prof in (1, 5, 6, 10, 11, 12, 13, 14, 15):
        assert client.swipe(prof) == prof
    assert client.swipe("pinch_pan") == 15
    assert client.swipe("home-swipe") == 10
    for bad_prof in (0, 16, 255):
        try:
            resolve_profile(bad_prof)
            raise AssertionError(f"Expected bad profile {bad_prof} to fail")
        except ValueError:
            pass
    # Also verify raw wire rejection for out-of-range profile
    bad_rep = client._cmd_exchange(CMD_SWIPE, bytes([16]))
    assert (bad_rep.flags & FLAG_REPLY_ERROR) != 0 and bad_rep.payload == b"ERR"

    # 3. CMD_PERF_CTRL: PRF0, PRFE, PRFD, PRFR + error paths (NOPE / NOP0 / ERR)
    h0 = client.perf_header()
    assert h0.magic == PERF_MAGIC and h0.count == 0
    he = client.perf_enable()
    assert (he.flags & 0x1) != 0
    mock.record_event(EVT_TOUCH_REPORT, arg0=(1752 << 16) | 1095, arg1=0x01010100, aux=1)
    hd = client.perf_disable()
    assert (hd.flags & 0x1) == 0 and hd.count == 1  # disable preserves ring
    hr = client.perf_reset()
    assert hr.count == 0 and hr.total_written == 0

    oom_client = UsbPerfClient(MockTdbgTransport(fail_enable_oom=True))
    try:
        oom_client.perf_enable()
        raise AssertionError("Expected NOPE OOM error")
    except TdbgProtocolError as exc:
        assert "NOPE" in str(exc) and "-15" in str(exc)

    unavail_client = UsbPerfClient(MockTdbgTransport(header_unavailable=True))
    try:
        unavail_client.perf_header()
        raise AssertionError("Expected NOP0 error")
    except TdbgProtocolError as exc:
        assert "NOP0" in str(exc)

    # 4. Empty-ring pull (count=0, 64B header-only .prf1) & out-of-range NOPP
    empty_blob, empty_hdr = client.perf_pull()
    assert empty_hdr is not None and empty_hdr.count == 0 and len(empty_blob) == PERF_HEADER_BYTES
    try:
        client.perf_pull(start_offset=PERF_HEADER_BYTES)
        raise AssertionError("Expected NOPP for start_offset == total_bytes")
    except TdbgProtocolError as exc:
        assert "NOPP" in str(exc)

    # 5. Large multi-chunk pull (> 70 KiB, > 20 chunks) with ZLP-avoidance check
    big_mock = MockTdbgTransport(inject_log_chatter=True)
    big_client = UsbPerfClient(big_mock)
    big_client.perf_enable()
    for i in range(2200):  # 64 + 2200*32 = 70,464 B (> 20 chunks)
        big_mock.record_event(
            EVT_TOUCH_REPORT,
            pid=100 + (i % 7),
            arg0=i,
            arg1=i ^ 0x5A5A,
            aux=i * 17,
        )
    # Verify ZLP-avoidance: no raw PKT_PERF_DATA frame is an exact 512B USB HS multiple
    zlp_check_mock = MockTdbgTransport(inject_log_chatter=False)
    zlp_check_mock._enqueue_pull_chunks(b"\x00" * (512 * 10 - 32), 0)
    assert len(zlp_check_mock.tx_queue) >= 2
    for raw_chunk_frame in zlp_check_mock.tx_queue:
        assert (len(raw_chunk_frame) % 512) != 0, f"Exact 512B frame emitted: {len(raw_chunk_frame)}"

    big_client.perf_disable()
    blob, hdr = big_client.perf_pull()
    assert hdr is not None and hdr.count == 2200 and len(blob) == 64 + 2200 * 32
    ev_last = PerfEvent.from_bytes(blob, 64 + 2199 * 32)
    assert ev_last.arg0 == 2199 and ev_last.aux == 2199 * 17

    # Also test explicit resume slice from arbitrary offset
    slice_off = 4096
    partial, partial_hdr = big_client.perf_pull(start_offset=slice_off)
    assert partial_hdr is None and partial == blob[slice_off:]

    # 6. Automatic gap-recovery resume when a chunk is dropped mid-stream!
    drop_mock = MockTdbgTransport(inject_log_chatter=True, drop_chunk_once_index=3)
    drop_client = UsbPerfClient(drop_mock)
    drop_client.perf_enable()
    for i in range(800):  # 25,664 B (~8 chunks)
        drop_mock.record_event(EVT_TOUCH_REPORT, arg0=i, aux=i + 1)
    drop_client.perf_disable()
    recovered_blob, recovered_hdr = drop_client.perf_pull(resume_retries=2)
    assert recovered_hdr is not None and recovered_hdr.count == 800
    assert drop_mock._chunks_dropped == 1
    assert recovered_blob == drop_mock._serialize_perf_blob()

    # 7. End-to-end run_benchmark(profile=5) -> verified .prf1 file with markers 1..5
    bench_mock = MockTdbgTransport(inject_log_chatter=True)
    bench_client = UsbPerfClient(bench_mock)
    with tempfile.TemporaryDirectory(prefix="tb376fc_perf_client_test_") as td:
        out_file = Path(td) / "full_suite.prf1"
        summary = bench_client.run_benchmark(
            "full",
            out_file,
            wait_s=0.0,
            settle_s=0.0,
            sleep_fn=lambda _: None,
        )
        assert summary["profile"] == 5
        assert out_file.exists()
        raw_out = out_file.read_bytes()
        parsed_hdr = PerfHeader.from_bytes(raw_out)
        assert parsed_hdr.count == 30  # 5 scenarios * (START + 4 touch + END)
        starts: list[int] = []
        ends: list[int] = []
        touches = 0
        for idx in range(parsed_hdr.count):
            ev = PerfEvent.from_bytes(raw_out, PERF_HEADER_BYTES + idx * PERF_EVENT_BYTES)
            if ev.event_type == EVT_SCENARIO_MARKER and ev.arg1 == MARKER_START:
                starts.append(ev.arg0)
            elif ev.event_type == EVT_SCENARIO_MARKER and ev.arg1 == MARKER_END:
                ends.append(ev.arg0)
            elif ev.event_type == EVT_TOUCH_REPORT:
                touches += 1
        assert starts == [1, 2, 3, 4, 5] and ends == [1, 2, 3, 4, 5] and touches == 20

    print(
        "[PASS] usb_perf_client.py --self-test: 7/7 checks passed "
        "(TDBG codec/CRC, 0x81/0x82/0x86/0x8A/0x8E/0x8F, 70 KiB chunk pull, "
        "gap-recovery resume, mock full-suite .prf1 capture)"
    )
    return 0


# =============================================================================
# CLI Entrypoint
# =============================================================================
def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="TB376FC TDBG v1 USB Performance Trace & Benchmark Client"
    )
    p.add_argument(
        "--self-test",
        action="store_true",
        help="Run strictly offline mock-transport verification suite (zero USB access)",
    )
    p.add_argument(
        "--transport",
        choices=("auto", "pyusb", "usbfs"),
        default="auto",
        help="USB backend for live hardware commands (default: auto)",
    )
    p.add_argument("--dev-path", default=None, help="Explicit /dev/bus/usb/BBB/DDD path for usbfs")
    p.add_argument("--json", action="store_true", help="Emit machine-readable JSON output")

    sub = p.add_subparsers(dest="cmd")
    sub.add_parser("ping", help="Send CMD_PING (0x81)")
    sub.add_parser("status", help="Query CMD_STATUS (0x82)")
    sub.add_parser("header", help="Query 64B PerfTrace header via CMD_PERF_CTRL PRF0 (0x8E)")
    sub.add_parser("enable", help="Enable PerfTrace capture via CMD_PERF_CTRL PRFE (0x8E)")
    sub.add_parser("disable", help="Disable PerfTrace capture via CMD_PERF_CTRL PRFD (0x8E)")
    sub.add_parser("reset", help="Reset PerfTrace ring via CMD_PERF_CTRL PRFR (0x8E)")

    p_pull = sub.add_parser("pull", help="Pull .prf1 trace via CMD_PERF_PULL PRFP (0x8F)")
    p_pull.add_argument("-o", "--output", required=True, help="Output .prf1 file path")
    p_pull.add_argument("--offset", type=int, default=0, help="Resume byte offset (default: 0)")
    p_pull.add_argument("--timeout-s", type=float, default=30.0, help="Pull timeout in seconds")

    p_swipe = sub.add_parser("swipe", help="Trigger CMD_SWIPE (0x86) gesture profile 1..15")
    p_swipe.add_argument(
        "profile",
        help="Profile number (1..15) or name (full, pure, home_swipe, control_center, "
        "today_view, multitask_switch, vertical_scroll, pinch_pan)",
    )

    sub.add_parser("pwrkey", help="Send CMD_PWRKEY (0x8A KEY1) 120 ms synthetic power key")

    p_bench = sub.add_parser(
        "bench",
        help="Run enable -> reset -> swipe -> wait -> disable -> pull into a .prf1 trace file",
    )
    p_bench.add_argument("profile", help="Benchmark profile number (5, 6, 10..15) or scenario name")
    p_bench.add_argument("-o", "--output", required=True, help="Output .prf1 trace path")
    p_bench.add_argument("--wait-s", type=float, default=None, help="Override gesture wait seconds")
    p_bench.add_argument("--settle-s", type=float, default=0.5, help="Post-gesture settle seconds")
    p_bench.add_argument("--no-reset", action="store_true", help="Do not reset ring before swipe")
    p_bench.add_argument("--keep-enabled", action="store_true", help="Keep PerfTrace enabled after pull")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        return run_self_test()
    if not args.cmd:
        parser.print_help()
        return 2

    with open_live_transport(args.transport, dev_path=args.dev_path) as tp:
        client = UsbPerfClient(tp)
        result: object
        if args.cmd == "ping":
            echo = client.ping(b"TB376FC")
            result = {"pong": echo.decode("ascii", errors="replace")}
        elif args.cmd == "status":
            result = client.status().to_dict()
        elif args.cmd == "header":
            result = client.perf_header().to_dict()
        elif args.cmd == "enable":
            result = client.perf_enable().to_dict()
        elif args.cmd == "disable":
            result = client.perf_disable().to_dict()
        elif args.cmd == "reset":
            result = client.perf_reset().to_dict()
        elif args.cmd == "pull":
            blob, hdr = client.perf_pull(start_offset=args.offset, timeout_s=args.timeout_s)
            out_path = Path(args.output)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_bytes(blob)
            result = {
                "output": str(out_path),
                "bytes": len(blob),
                "offset": args.offset,
                "header": hdr.to_dict() if hdr is not None else None,
            }
        elif args.cmd == "swipe":
            prof = client.swipe(args.profile)
            result = {"profile": prof, "ok": True}
        elif args.cmd == "pwrkey":
            client.pwrkey()
            result = {"pwrkey": "OKKY"}
        elif args.cmd == "bench":
            result = client.run_benchmark(
                args.profile,
                Path(args.output),
                wait_s=args.wait_s,
                settle_s=args.settle_s,
                reset_before=not args.no_reset,
                disable_after=not args.keep_enabled,
            )
        else:
            parser.error(f"Unknown command: {args.cmd}")
            return 2

    if args.json:
        print(json.dumps(result, indent=2, sort_keys=True))
    else:
        print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
