#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Pure-Python 4 KiB page ad-hoc Apple Mach-O code signer (LC_CODE_SIGNATURE).

Produces Apple XNU / AMFI / CoreEntitlements compatible signatures:
  - CSMAGIC_EMBEDDED_SIGNATURE (0xfade0cc0) SuperBlob
  - CSMAGIC_CODEDIRECTORY (0xfade0c02) v0x20400, CS_ADHOC (0x2), SHA-256, pageSize=12 (4096 B)
  - execSegBase / execSegLimit / execSegFlags (incl. CS_EXECSEG_MAIN_BINARY)
  - Optional CSMAGIC_EMBEDDED_ENTITLEMENTS (0xfade7171, slot 5)
    + CSMAGIC_EMBEDDED_DER_ENTITLEMENTS (0xfade7172, slot 7, CoreEntitlements DER)
  - Computes and self-verifies the exact 20-byte TrustCache CDHash = SHA256(CodeDirectory)[:20].
"""
from __future__ import annotations

import argparse
import hashlib
from pathlib import Path
import plistlib
import struct
import sys

sys.dont_write_bytecode = True

CSMAGIC_CODEDIRECTORY = 0xFADE0C02
CSMAGIC_EMBEDDED_SIGNATURE = 0xFADE0CC0
CSMAGIC_EMBEDDED_ENTITLEMENTS = 0xFADE7171
CSMAGIC_EMBEDDED_DER_ENTITLEMENTS = 0xFADE7172

CSSLOT_CODEDIRECTORY = 0
CSSLOT_ENTITLEMENTS = 5
CSSLOT_DER_ENTITLEMENTS = 7

CS_ADHOC = 0x00000002
CS_EXECSEG_MAIN_BINARY = 0x1
CS_EXECSEG_ALLOW_UNSIGNED = 0x10
CS_EXECSEG_DEBUGGER = 0x20
CS_EXECSEG_JIT = 0x40
CS_EXECSEG_SKIP_LV = 0x80
CS_EXECSEG_CAN_LOAD_CDHASH = 0x100
CS_EXECSEG_CAN_EXEC_CDHASH = 0x200

MH_MAGIC_64 = 0xFEEDFACF
MH_EXECUTE = 2
LC_SEGMENT_64 = 0x19
LC_CODE_SIGNATURE = 0x1D


def _der_len(n: int) -> bytes:
    if n < 0x80:
        return bytes([n])
    b = n.to_bytes((n.bit_length() + 7) // 8, "big")
    return bytes([0x80 | len(b)]) + b


def _der_tlv(tag: int, body: bytes) -> bytes:
    return bytes([tag]) + _der_len(len(body)) + body


def _der_int(v: int) -> bytes:
    mag = ~v if v < 0 else v
    nbytes = (mag.bit_length() + 8) // 8
    b = v.to_bytes(nbytes, "big", signed=True)
    return _der_tlv(0x02, b)


def _der_val(v: object) -> bytes:
    if isinstance(v, bool):
        return _der_tlv(0x01, b"\xff" if v else b"\x00")
    if isinstance(v, int):
        return _der_int(v)
    if isinstance(v, str):
        return _der_tlv(0x0C, v.encode("utf-8"))
    if isinstance(v, list):
        return _der_tlv(0x30, b"".join(_der_val(x) for x in v))
    if isinstance(v, dict):
        items = []
        for k in sorted(v.keys()):
            items.append(_der_tlv(0x30, _der_tlv(0x0C, str(k).encode("utf-8")) + _der_val(v[k])))
        return _der_tlv(0xB0, b"".join(items))
    raise TypeError(f"Unsupported entitlement type: {type(v)}")


def encode_der_entitlements(ent: dict) -> bytes:
    """Encode Apple CoreEntitlements APPLICATION 16 { INTEGER 1, CONTEXT 16 { ... } }."""
    return _der_tlv(0x70, _der_int(1) + _der_val(ent))


def _align(val: int, align: int) -> int:
    return (val + align - 1) & ~(align - 1)


def _exec_seg_flags(filetype: int, ent: dict | None) -> int:
    flags = CS_EXECSEG_MAIN_BINARY if filetype == MH_EXECUTE else 0
    if ent:
        if ent.get("get-task-allow") or ent.get("run-unsigned-code"):
            flags |= CS_EXECSEG_ALLOW_UNSIGNED
        if ent.get("com.apple.private.cs.debugger"):
            flags |= CS_EXECSEG_DEBUGGER
        if ent.get("dynamic-codesigning"):
            flags |= CS_EXECSEG_JIT
        if ent.get("com.apple.private.skip-library-validation"):
            flags |= CS_EXECSEG_SKIP_LV
        if ent.get("com.apple.private.amfi.can-load-cdhash"):
            flags |= CS_EXECSEG_CAN_LOAD_CDHASH
        if ent.get("com.apple.private.amfi.can-execute-cdhash"):
            flags |= CS_EXECSEG_CAN_EXEC_CDHASH
    return flags


def sign_macho_4k(path: Path, identifier: str, entitlements: dict | None = None) -> str:
    raw = bytearray(path.read_bytes())
    if len(raw) < 32:
        raise ValueError(f"{path}: file too small for 64-bit Mach-O header ({len(raw)} B)")
    magic, _cputype, _cpusubtype, filetype, ncmds, sizeofcmds, _mh_flags, _reserved = struct.unpack_from(
        "<8I", raw, 0
    )
    if magic != MH_MAGIC_64:
        raise ValueError(f"{path}: not a 64-bit Mach-O")
    cmds_end = 32 + sizeofcmds
    if cmds_end > len(raw):
        raise ValueError(f"{path}: Mach-O load commands extend past EOF ({cmds_end} > {len(raw)})")

    off = 32
    text_seg = None
    linkedit_off = None
    linkedit_seg = None
    existing_cs = None
    first_sect_off = len(raw)

    for _ in range(ncmds):
        if off + 8 > cmds_end:
            raise ValueError(f"{path}: truncated load command header at offset {off}")
        cmd, cmdsize = struct.unpack_from("<II", raw, off)
        if cmdsize < 8 or off + cmdsize > cmds_end:
            raise ValueError(f"{path}: invalid load command size {cmdsize} at offset {off}")
        if cmd == LC_SEGMENT_64:
            if cmdsize < 72:
                raise ValueError(f"{path}: truncated LC_SEGMENT_64 at offset {off}")
            segname = raw[off + 8 : off + 24].split(b"\x00")[0].decode("ascii", errors="ignore")
            vmaddr, vmsize, fileoff, filesize, _maxp, _initp, nsects, _segflags = struct.unpack_from(
                "<4Q4I", raw, off + 24
            )
            if 72 + nsects * 80 > cmdsize:
                raise ValueError(f"{path}: LC_SEGMENT_64 {segname!r} section count {nsects} exceeds cmdsize {cmdsize}")
            if segname == "__TEXT":
                text_seg = (vmaddr, vmsize, fileoff, filesize)
            elif segname == "__LINKEDIT":
                linkedit_off = off
                linkedit_seg = (vmaddr, vmsize, fileoff, filesize)
            for si in range(nsects):
                soff = off + 72 + si * 80
                sect_fileoff = struct.unpack_from("<I", raw, soff + 48)[0]
                if 0 < sect_fileoff < first_sect_off:
                    first_sect_off = sect_fileoff
        elif cmd == LC_CODE_SIGNATURE:
            if cmdsize < 16:
                raise ValueError(f"{path}: truncated LC_CODE_SIGNATURE at offset {off}")
            existing_cs = (off, *struct.unpack_from("<II", raw, off + 8))
        off += cmdsize

    if text_seg is None or linkedit_off is None or linkedit_seg is None:
        raise ValueError(f"{path}: missing __TEXT or __LINKEDIT segment")

    le_vmaddr, _le_vmsize, le_fileoff, _le_filesize = linkedit_seg
    if le_fileoff > len(raw):
        raise ValueError(f"{path}: __LINKEDIT fileoff {le_fileoff:#x} exceeds file size {len(raw):#x}")

    if existing_cs is not None:
        cs_lc_off, old_sig_off, old_sig_sz = existing_cs
        if old_sig_off > 0:
            if old_sig_off < le_fileoff or old_sig_off > len(raw):
                raise ValueError(
                    f"{path}: invalid existing LC_CODE_SIGNATURE dataoff {old_sig_off:#x} "
                    f"(expected within [{le_fileoff:#x}, {len(raw):#x}])"
                )
            raw = raw[:old_sig_off]
        elif old_sig_sz != 0:
            raise ValueError(f"{path}: invalid LC_CODE_SIGNATURE (dataoff=0, datasize={old_sig_sz})")
    else:
        if cmds_end + 16 > first_sect_off:
            raise ValueError(
                f"{path}: insufficient header padding for LC_CODE_SIGNATURE ({cmds_end} vs {first_sect_off})"
            )
        cs_lc_off = cmds_end
        ncmds += 1
        sizeofcmds += 16
        struct.pack_into("<2I", raw, 16, ncmds, sizeofcmds)
        struct.pack_into("<4I", raw, cs_lc_off, LC_CODE_SIGNATURE, 16, 0, 0)

    pad_len = _align(len(raw), 16) - len(raw)
    if pad_len:
        raw.extend(b"\x00" * pad_len)
    code_limit = len(raw)

    special_blobs: list[tuple[int, bytes]] = []
    special_hashes: dict[int, bytes] = {}
    if entitlements:
        xml_bytes = plistlib.dumps(entitlements, fmt=plistlib.FMT_XML, sort_keys=True)
        xml_blob = struct.pack(">2I", CSMAGIC_EMBEDDED_ENTITLEMENTS, 8 + len(xml_bytes)) + xml_bytes
        special_blobs.append((CSSLOT_ENTITLEMENTS, xml_blob))
        special_hashes[CSSLOT_ENTITLEMENTS] = hashlib.sha256(xml_blob).digest()

        der_bytes = encode_der_entitlements(entitlements)
        der_blob = struct.pack(">2I", CSMAGIC_EMBEDDED_DER_ENTITLEMENTS, 8 + len(der_bytes)) + der_bytes
        special_blobs.append((CSSLOT_DER_ENTITLEMENTS, der_blob))
        special_hashes[CSSLOT_DER_ENTITLEMENTS] = hashlib.sha256(der_blob).digest()

    n_special = max(special_hashes.keys()) if special_hashes else 0
    n_code = (code_limit + 4095) // 4096
    ident_bytes = identifier.encode("utf-8") + b"\x00"

    cd_hdr_size = 88
    ident_offset = cd_hdr_size
    hash_offset = ident_offset + len(ident_bytes) + n_special * 32
    cd_len = hash_offset + n_code * 32

    blob_count = 1 + len(special_blobs)
    sb_hdr_size = 12 + blob_count * 8
    sig_size = sb_hdr_size + cd_len + sum(len(b) for _, b in special_blobs)
    sig_size_aligned = _align(sig_size, 16)

    struct.pack_into("<4I", raw, cs_lc_off, LC_CODE_SIGNATURE, 16, code_limit, sig_size_aligned)
    le_vmaddr, _le_vmsize, le_fileoff, _le_filesize = linkedit_seg
    new_le_filesize = (code_limit + sig_size_aligned) - le_fileoff
    new_le_vmsize = _align(new_le_filesize, 16384)
    struct.pack_into("<4Q", raw, linkedit_off + 24, le_vmaddr, new_le_vmsize, le_fileoff, new_le_filesize)

    special_hash_bytes = b"".join(special_hashes.get(slot, b"\x00" * 32) for slot in range(n_special, 0, -1))
    code_hash_bytes = b"".join(
        hashlib.sha256(raw[i * 4096 : min((i + 1) * 4096, code_limit)]).digest() for i in range(n_code)
    )

    exec_seg_base = text_seg[2]
    exec_seg_limit = text_seg[3]
    exec_seg_flags = _exec_seg_flags(filetype, entitlements)

    cd_hdr = struct.pack(
        ">9I4B4IQQQQ",
        CSMAGIC_CODEDIRECTORY,
        cd_len,
        0x00020400,
        CS_ADHOC,
        hash_offset,
        ident_offset,
        n_special,
        n_code,
        code_limit & 0xFFFFFFFF,
        32,
        2,
        0,
        12,
        0,
        0,
        0,
        0,
        0,
        exec_seg_base,
        exec_seg_limit,
        exec_seg_flags,
    )
    if len(cd_hdr) != cd_hdr_size:
        raise RuntimeError("Internal CodeDirectory header size mismatch")
    cd_blob = cd_hdr + ident_bytes + special_hash_bytes + code_hash_bytes
    if len(cd_blob) != cd_len:
        raise RuntimeError("Internal CodeDirectory length mismatch")

    all_blobs = [(CSSLOT_CODEDIRECTORY, cd_blob), *special_blobs]
    cursor = sb_hdr_size
    idx_bytes = bytearray()
    for slot, b in all_blobs:
        idx_bytes.extend(struct.pack(">2I", slot, cursor))
        cursor += len(b)
    if cursor != sig_size:
        raise RuntimeError("Internal SuperBlob size mismatch")

    superblob = (
        struct.pack(">3I", CSMAGIC_EMBEDDED_SIGNATURE, sig_size, len(all_blobs))
        + bytes(idx_bytes)
        + b"".join(b for _, b in all_blobs)
    )
    superblob += b"\x00" * (sig_size_aligned - len(superblob))
    raw.extend(superblob)
    path.write_bytes(bytes(raw))

    final = path.read_bytes()
    for i in range(n_code):
        actual = hashlib.sha256(final[i * 4096 : min((i + 1) * 4096, code_limit)]).digest()
        expected = cd_blob[hash_offset + i * 32 : hash_offset + (i + 1) * 32]
        if actual != expected:
            raise RuntimeError(f"Code page {i} hash mismatch after signing {path}")
    return hashlib.sha256(cd_blob).hexdigest()[:40]


def verify_macho_4k_signature(path: Path) -> dict[str, object]:
    """Validate a 4 KiB Mach-O CodeSignature blob (bounds, all code-page & special-slot SHA-256 digests)."""
    data = path.read_bytes()
    if len(data) < 32 or struct.unpack_from("<I", data, 0)[0] != MH_MAGIC_64:
        raise ValueError(f"Not a 64-bit little-endian Mach-O: {path}")
    ncmds = struct.unpack_from("<I", data, 16)[0]
    off = 32
    sig_off = sig_size = 0
    for _ in range(ncmds):
        if off + 8 > len(data):
            raise ValueError(f"Truncated load commands in {path}")
        cmd, cmdsize = struct.unpack_from("<II", data, off)
        if cmdsize < 8 or off + cmdsize > len(data):
            raise ValueError(f"Invalid load command size in {path}")
        if cmd == LC_CODE_SIGNATURE:
            if cmdsize < 16:
                raise ValueError(f"Truncated LC_CODE_SIGNATURE in {path}")
            sig_off, sig_size = struct.unpack_from("<II", data, off + 8)
            break
        off += cmdsize
    if sig_off <= 0 or sig_size <= 0 or sig_off + sig_size > len(data):
        raise ValueError(f"Missing LC_CODE_SIGNATURE in {path}")
    sb = data[sig_off : sig_off + sig_size]
    if len(sb) < 12:
        raise ValueError(f"Truncated SuperBlob in {path}")
    sb_magic, sb_len, sb_cnt = struct.unpack_from(">III", sb, 0)
    if sb_magic != CSMAGIC_EMBEDDED_SIGNATURE or sb_len < 12 + sb_cnt * 8 or sb_len > sig_size:
        raise ValueError(f"Invalid SuperBlob in {path}")

    cd_blob = None
    slot_blobs: dict[int, bytes] = {}
    for i in range(sb_cnt):
        btype, boff = struct.unpack_from(">II", sb, 12 + i * 8)
        if boff + 8 > sb_len:
            raise ValueError(f"SuperBlob entry {i} offset out of bounds in {path}")
        bmagic, blen = struct.unpack_from(">II", sb, boff)
        if blen < 8 or boff + blen > sb_len:
            raise ValueError(f"SuperBlob entry {i} length out of bounds in {path}")
        blob = sb[boff : boff + blen]
        if btype == CSSLOT_CODEDIRECTORY:
            if bmagic != CSMAGIC_CODEDIRECTORY:
                raise ValueError(f"Invalid CodeDirectory magic in {path}")
            cd_blob = blob
        else:
            slot_blobs[btype] = blob

    if cd_blob is None or len(cd_blob) < 40:
        raise ValueError(f"Missing or truncated CodeDirectory in {path}")
    cd_ver, _flags, hash_off, ident_off, n_special, n_code, code_limit, hash_size, hash_type, _plat, page_shift = (
        struct.unpack_from(">IIIIIIIBBBB", cd_blob, 8)
    )
    expected_n_code = (code_limit + 4095) // 4096
    if (
        page_shift != 12
        or hash_type != 2
        or hash_size != 32
        or code_limit != sig_off
        or n_code != expected_n_code
    ):
        raise ValueError(f"Unexpected CodeDirectory format in {path}")
    if hash_off < n_special * 32 or hash_off + n_code * 32 > len(cd_blob):
        raise ValueError(f"CodeDirectory hash table out of bounds in {path}")
    if ident_off >= len(cd_blob):
        raise ValueError(f"CodeDirectory ident offset out of bounds in {path}")

    # Fail-closed verification of every 4 KiB code page SHA-256 digest
    for i in range(n_code):
        actual = hashlib.sha256(data[i * 4096 : min((i + 1) * 4096, code_limit)]).digest()
        expected = cd_blob[hash_off + i * 32 : hash_off + (i + 1) * 32]
        if actual != expected:
            raise ValueError(f"Code page {i} SHA-256 mismatch in {path}")

    # Fail-closed verification of every special-slot blob SHA-256 digest
    for btype in slot_blobs:
        if btype > n_special:
            raise ValueError(f"Unbound special slot {btype} exceeds nSpecialSlots ({n_special}) in {path}")
    for slot in range(1, n_special + 1):
        slot_hash_off = hash_off - slot * 32
        expected = cd_blob[slot_hash_off : slot_hash_off + 32]
        if slot in slot_blobs:
            actual = hashlib.sha256(slot_blobs[slot]).digest()
            if actual != expected:
                raise ValueError(f"Special slot {slot} SHA-256 mismatch in {path}")
        elif expected != b"\x00" * 32:
            raise ValueError(f"Missing special slot {slot} blob referenced by CodeDirectory in {path}")

    try:
        ident_end = cd_blob.index(0, ident_off)
    except ValueError as exc:
        raise ValueError(f"Unterminated CodeDirectory identifier in {path}") from exc
    ident = cd_blob[ident_off:ident_end].decode("utf-8")
    return {
        "name": path.name,
        "size_bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "cdhash": hashlib.sha256(cd_blob).digest()[:20].hex(),
        "identifier": ident,
        "cd_version": f"0x{cd_ver:x}",
        "n_code_pages_4k": n_code,
        "n_special_slots": n_special,
        "hash_offset": hash_off,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Sign a 64-bit Mach-O with 4 KiB ad-hoc CodeDirectory.")
    ap.add_argument("--identifier", required=True)
    ap.add_argument("--entitlements", type=Path)
    ap.add_argument("binary", type=Path)
    args = ap.parse_args()
    ent = plistlib.loads(args.entitlements.read_bytes()) if args.entitlements else None
    cdhash = sign_macho_4k(args.binary, args.identifier, ent)
    print(f"SIGNED 4K {args.binary} id={args.identifier} cdhash={cdhash}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
