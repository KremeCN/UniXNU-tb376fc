#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Generate 24A446 arm64e IOKit ABI headers and PAC branch-binding objects.

Reads pure JSON descriptors under tools/abi/ipados-27.0.1-24A446/ and emits:
  - include/OriginalHidDeviceABI.h       (207-slot IOHIDDevice base class)
  - include/OriginalHidEventDriverABI.h  (220-slot IOHIDEventDriver diversities)
  - include/EventDriverEdgeABI.h         (220-slot edge-gesture wrapper diversities)
  - obj/<family>-{addresses,bindings}.o  (BTI+branch PAC stubs for retained Apple kexts)
  - libtb376fc_abi_bindings.a            (combined deterministic archive of all 5 families)
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

sys.dont_write_bytecode = True

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_ABI_DIR = REPO_ROOT / "tools/abi/ipados-27.0.1-24A446"
DEFAULT_LLVM_BIN = Path("/opt/unixnu-linux/llvm/bin")
DEFAULT_CLT_BIN = Path("/opt/unixnu-linux/CommandLineTools/usr/bin")
TARGET_TRIPLE = "arm64e-apple-ios27.0"

FAMILIES: tuple[str, ...] = (
    "hid-device",
    "ioaudio2",
    "iogpu",
    "legacy-display",
    "software-aes",
)

ORIGINAL_HID_DEVICE_HEADER = """// SPDX-License-Identifier: BSD-2-Clause-Patent
// Generated from tools/abi/ipados-27.0.1-24A446/hid-device.json; opaque private storage only.
#pragma once
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>

class IOHIDElementPrivate;
class IOHIDEventQueue;
class OSAction;
struct IOHIDCompletion;
typedef uint32_t IOHIDElementCookie;

enum IOHIDReportType {
    kIOHIDReportTypeInput = 0,
    kIOHIDReportTypeOutput,
    kIOHIDReportTypeFeature,
    kIOHIDReportTypeCount
};

class IOHIDDevice : public IOService {
    OSDeclareAbstractStructors(IOHIDDevice)
    unsigned char originalPrivate[0xd0 - sizeof(IOService)];
public:
    using IOService::setProperty;
    IOReturn Dispatch(IORPC) override;
    void free() override;
    bool init(OSDictionary *properties = nullptr) override;
    bool setProperty(const OSSymbol *, OSObject *) override;
    bool willTerminate(IOService *, IOOptionBits) override;
    bool didTerminate(IOService *, IOOptionBits, bool *) override;
    IOReturn configureReport(IOReportChannelList *, IOReportConfigureAction, void *, void *) override;
    IOReturn updateReport(IOReportChannelList *, IOReportUpdateAction, void *, void *) override;
    bool start(IOService *) override;
    void stop(IOService *) override;
    bool handleOpen(IOService *, IOOptionBits, void *) override;
    void handleClose(IOService *, IOOptionBits) override;
    bool handleIsOpen(const IOService *) const override;
    bool matchPropertyTable(OSDictionary *, SInt32 *) override;
    IOReturn message(UInt32, IOService *, void *) override;
    IOReturn newUserClient(task_t, void *, UInt32, OSDictionary *, IOUserClient **) override;
    virtual bool handleStart(IOService *provider);
    virtual void handleStop(IOService *provider);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) bool publishProperties(IOService *);
    virtual OSString *newTransportString() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSString *newManufacturerString() const;
    virtual OSString *newProductString() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newVendorIDNumber() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newProductIDNumber() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newVersionNumber() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newSerialNumber() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newPrimaryUsageNumber() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newPrimaryUsagePageNumber() const;
    virtual IOReturn newReportDescriptor(IOMemoryDescriptor **) const = 0;
    virtual IOReturn handleReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits);
    inline IOReturn handleReport(IOMemoryDescriptor *report, unsigned reportType, IOOptionBits options = 0) {
        return handleReport(report, static_cast<IOHIDReportType>(reportType), options);
    }
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn getReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn setReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOMemoryDescriptor *getMemoryWithCurrentElementValues() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) bool registerElement(IOHIDElementPrivate *, IOHIDElementCookie *);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn startEventDelivery(IOHIDEventQueue *, IOHIDElementCookie, IOOptionBits);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn stopEventDelivery(IOHIDEventQueue *, IOHIDElementCookie);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn checkEventDelivery(IOHIDEventQueue *, IOHIDElementCookie, bool *);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn updateElementValues(IOHIDElementCookie *, UInt32);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn postElementValues(IOHIDElementCookie *, UInt32);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSString *newSerialNumberString() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newLocationIDNumber() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn getReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits, UInt32, IOHIDCompletion *);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn setReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits, UInt32, IOHIDCompletion *);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newVendorIDSourceNumber() const;
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newCountryCodeNumber() const;
    virtual IOReturn handleReportWithTime(AbsoluteTime, IOMemoryDescriptor *, IOHIDReportType, IOOptionBits);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSNumber *newReportIntervalNumber() const;
    virtual IOReturn handleReportWithTimeAsync(AbsoluteTime, IOMemoryDescriptor *, IOHIDReportType, IOOptionBits, UInt32, IOHIDCompletion *);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) OSArray *newDeviceUsagePairs();
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) bool createInterface(IOOptionBits);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) void destroyInterface(IOOptionBits);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) bool conformsTo(UInt32, UInt32);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) void completeReport(OSAction *, IOReturn, uint32_t);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn updateElementValues(IOHIDElementCookie *, UInt32, IOOptionBits, UInt32, IOHIDCompletion *, IOBufferMemoryDescriptor *);
    virtual __attribute__((deprecated("Unqualified prototype: never call from source"))) IOReturn postElementValues(IOHIDElementCookie *, UInt32, IOOptionBits, UInt32, IOHIDCompletion *);
};
static_assert(sizeof(IOHIDDevice) == 0xd0, "Original 24A446 IOHIDDevice instance size");
"""


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def resolve_tool(name: str, dirs: list[Path]) -> Path:
    for d in dirs:
        cand = d / name
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand
    found = shutil.which(name)
    if found:
        return Path(found)
    raise SystemExit(f"FATAL: required tool not found: {name}")


def generate_headers(abi_dir: Path, out_dir: Path) -> Path:
    hid_path = abi_dir / "hid-device.json"
    if not hid_path.is_file():
        raise SystemExit(f"FATAL: missing ABI descriptor: {hid_path}")
    hid = json.loads(hid_path.read_text(encoding="utf-8"))
    ed = hid.get("event_driver_vtable")
    if not isinstance(ed, dict) or int(ed.get("total_slots", 0)) != 220 or len(ed.get("diversities", [])) != 220:
        raise SystemExit(f"FATAL: invalid event_driver_vtable in {hid_path}")

    inc_dir = out_dir / "include"
    inc_dir.mkdir(parents=True, exist_ok=True)
    (inc_dir / "OriginalHidDeviceABI.h").write_text(ORIGINAL_HID_DEVICE_HEADER, encoding="utf-8")

    divs_u = ", ".join(f"{int(d, 16):#06x}U" for d in ed["diversities"])
    divs_raw = ", ".join(f"{int(d, 16):#06x}" for d in ed["diversities"])
    dispatch_slot = int(ed["dispatch_event_slot"])
    dispatch_div = int(ed["dispatch_event_diversity"], 16)
    copy_div = int(ed["diversities"][201], 16)

    (inc_dir / "OriginalHidEventDriverABI.h").write_text(
        "// SPDX-License-Identifier: BSD-2-Clause-Patent\n"
        "// Generated from pinned 24A446 IOHIDEventDriver vtable (220 IA+addrDiv slots).\n"
        "#pragma once\n"
        "#include <stdint.h>\n"
        f"static constexpr uint32_t kTb376fcEventDriverVtableSlots = {int(ed['total_slots'])}U;\n"
        f"static constexpr uint32_t kTb376fcEventDriverDispatchSlot = {dispatch_slot}U;\n"
        f"static constexpr uint16_t kTb376fcEventDriverDispatchDiv = {dispatch_div:#06x}U;\n"
        "static constexpr uint32_t kTb376fcEventDriverCopyEventSlot = 201U;\n"
        f"static constexpr uint16_t kTb376fcEventDriverCopyEventDiv = {copy_div:#06x}U;\n"
        "static constexpr uint16_t kTb376fcEventDriverVtableDivs[kTb376fcEventDriverVtableSlots] = {\n"
        f"    {divs_u}\n"
        "};\n",
        encoding="utf-8",
    )

    (inc_dir / "EventDriverEdgeABI.h").write_text(
        "// SPDX-License-Identifier: BSD-2-Clause-Patent\n"
        "// Generated from pinned 24A446 IOHIDEventDriver vtable (220 IA+addrDiv slots).\n"
        "#pragma once\n"
        "#include <stdint.h>\n"
        f"static constexpr uint32_t kTb376fcEventDriverVtableSlots = {int(ed['total_slots'])}U;\n"
        f"static constexpr uint32_t kTb376fcEventDriverDispatchSlot = {dispatch_slot}U;\n"
        f"static constexpr uint16_t kTb376fcEventDriverDispatchDiv = {dispatch_div:#06x}U;\n"
        "static constexpr uint16_t kTb376fcEventDriverVtableDivs[kTb376fcEventDriverVtableSlots] = {\n"
        f"    {divs_raw}\n"
        "};\n",
        encoding="utf-8",
    )
    return inc_dir


def generate_bindings(
    abi_dir: Path,
    out_dir: Path,
    *,
    clang: Path,
    ar: Path,
) -> dict[str, object]:
    asm_dir = out_dir / "asm"
    obj_dir = out_dir / "obj"
    asm_dir.mkdir(parents=True, exist_ok=True)
    obj_dir.mkdir(parents=True, exist_ok=True)

    env = dict(os.environ)
    env["ZERO_AR_DATE"] = "1"
    env["LC_ALL"] = "C"
    env["TZ"] = "UTC"

    all_objs: list[Path] = []
    family_summary: dict[str, dict[str, int]] = {}

    for fam in FAMILIES:
        desc_path = abi_dir / f"{fam}.json"
        if not desc_path.is_file():
            raise SystemExit(f"FATAL: missing ABI descriptor: {desc_path}")
        desc = json.loads(desc_path.read_text(encoding="utf-8"))
        data_syms: dict[str, str] = desc.get("data_symbols", {})
        text_syms: dict[str, str] = desc.get("text_symbols", {})

        addr_lines: list[str] = []
        bind_lines: list[str] = [".text", ".p2align 2"]
        for sym, va in sorted(data_syms.items()):
            addr_lines.append(f".globl {sym}")
            addr_lines.append(f".set {sym}, {int(va, 16):#x}")
        for sym, va in sorted(text_syms.items()):
            addr_lines.append(f".globl {sym}.original")
            addr_lines.append(f".set {sym}.original, {int(va, 16):#x}")
            bind_lines.append(f".globl {sym}")
            bind_lines.append(f"{sym}:")
            bind_lines.append("  bti c")
            bind_lines.append(f"  b {sym}.original")

        addr_s = asm_dir / f"{fam}-addresses.S"
        bind_s = asm_dir / f"{fam}-bindings.S"
        addr_s.write_text("\n".join(addr_lines) + "\n", encoding="utf-8")
        bind_s.write_text("\n".join(bind_lines) + "\n", encoding="utf-8")

        for src_s in (addr_s, bind_s):
            obj_p = obj_dir / f"{src_s.stem}.o"
            res = subprocess.run(
                [
                    str(clang),
                    f"--target={TARGET_TRIPLE}",
                    "-arch",
                    "arm64e",
                    "-mios-version-min=27.0",
                    "-c",
                    str(src_s),
                    "-o",
                    str(obj_p),
                ],
                env=env,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            if res.returncode != 0:
                raise SystemExit(f"FATAL: failed assembling {src_s}:\n{res.stdout}")
            os.chmod(obj_p, 0o644)
            os.utime(obj_p, (0, 0))
            all_objs.append(obj_p)

        family_summary[fam] = {
            "data_symbols": len(data_syms),
            "text_symbols": len(text_syms),
        }

    ar_path = out_dir / "libtb376fc_abi_bindings.a"
    ar_path.unlink(missing_ok=True)
    res = subprocess.run(
        [str(ar), "rcs", str(ar_path), *[str(o) for o in sorted(all_objs)]],
        env=env,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if res.returncode != 0:
        raise SystemExit(f"FATAL: failed archiving {ar_path}:\n{res.stdout}")

    return {
        "archive": str(ar_path),
        "archive_bytes": ar_path.stat().st_size,
        "archive_sha256": sha256_file(ar_path),
        "objects": [str(o) for o in sorted(all_objs)],
        "families": family_summary,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--abi-dir", type=Path, default=DEFAULT_ABI_DIR)
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--llvm-bin", type=Path, default=None)
    ap.add_argument("--clt-bin", type=Path, default=None)
    ap.add_argument("--headers-only", action="store_true")
    args = ap.parse_args(argv)

    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    inc_dir = generate_headers(args.abi_dir.resolve(), out_dir)
    result: dict[str, object] = {"include_dir": str(inc_dir)}

    if not args.headers_only:
        llvm_env = os.environ.get("UNIXNU_LLVM_BIN", "").strip()
        clt_env = os.environ.get("UNIXNU_CLT_BIN", "").strip()
        llvm_dir = args.llvm_bin or Path(llvm_env or str(DEFAULT_LLVM_BIN))
        clt_dir = args.clt_bin or Path(clt_env or str(DEFAULT_CLT_BIN))
        clang = resolve_tool("clang", [llvm_dir])
        ar = resolve_tool("ar", [clt_dir, llvm_dir])
        result.update(generate_bindings(args.abi_dir.resolve(), out_dir, clang=clang, ar=ar))

    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
