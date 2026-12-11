#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Retained-corecrypto fileset emitter wrapper for UniXNU XnuPrelink.

Locates XnuPrelink strictly via --xnu-prelink-dir or UNIXNU_ROOT/kits/XnuPrelink,
enforces the exact FIPS HMAC contract on retained com.apple.kec.corecrypto, and
delegates fileset emission to upstream XnuPrelink/fileset_emit.py.
"""
from __future__ import annotations

import hashlib
import hmac
import inspect
import os
from pathlib import Path
import sys
import textwrap

sys.dont_write_bytecode = True


def _print_help() -> None:
    print(
        "usage: retained_emit.py [--xnu-prelink-dir PATH] [fileset_emit.py args...]\n\n"
        "Retained-corecrypto fileset emitter wrapper for UniXNU XnuPrelink.\n\n"
        "options:\n"
        "  -h, --help                show this help message and exit\n"
        "  --xnu-prelink-dir PATH    path to UniXNU kits/XnuPrelink (or set UNIXNU_ROOT)\n\n"
        "All remaining arguments are forwarded verbatim to XnuPrelink/fileset_emit.py."
    )


def _resolve_xnu_prelink(argv: list[str]) -> tuple[Path, list[str]]:
    prelink_dir = None
    remaining: list[str] = []
    i = 0
    while i < len(argv):
        if argv[i] == "--xnu-prelink-dir" and i + 1 < len(argv):
            prelink_dir = Path(argv[i + 1]).resolve()
            i += 2
            continue
        if argv[i].startswith("--xnu-prelink-dir="):
            val = argv[i].split("=", 1)[1].strip()
            if val:
                prelink_dir = Path(val).resolve()
            i += 1
            continue
        remaining.append(argv[i])
        i += 1

    if prelink_dir is None:
        unixnu_root = os.environ.get("UNIXNU_ROOT", "").strip()
        if unixnu_root:
            prelink_dir = (Path(unixnu_root) / "kits/XnuPrelink").resolve()
    if prelink_dir is None or not prelink_dir.is_dir():
        raise SystemExit(
            "ERROR: XnuPrelink directory not found. Pass --xnu-prelink-dir <path> or set UNIXNU_ROOT."
        )
    return prelink_dir, remaining


def main() -> int:
    if any(arg in ("-h", "--help") for arg in sys.argv[1:]):
        _print_help()
        return 0
    prelink_dir, forwarded = _resolve_xnu_prelink(sys.argv[1:])
    sys.path.insert(0, str(prelink_dir))
    sys.argv = [sys.argv[0], *forwarded]

    from kc_image import Image  # type: ignore
    import fileset_emit  # type: ignore
    import fileset_segmented  # type: ignore

    original_cls = fileset_segmented.SegmentedEmit

    class RetainedCorecryptoEmit(original_cls):
        def patch_entry_header(self):
            if any(s["name"] == "__fips_hmacs" for s in self.native.sections):
                return super().patch_entry_header()
            name = "com.apple.kec.corecrypto"
            if self.closure is None or name not in self.closure:
                raise ValueError("Retained corecrypto closure is required")
            im = Image(self.cache.data, self.cache.entries[name][1])
            seals = [s for s in im.sections if s["name"] == "__fips_hmacs"]
            code = [s for s in im.sections if s["segment"] == "__TEXT_EXEC" and s["name"] == "__text"]
            if len(seals) != 1 or seals[0]["size"] != 32 or len(code) != 1:
                raise ValueError("Retained corecrypto exact HMAC contract failed")
            seal = seals[0]
            c = code[0]
            expected = hmac.new(b"\0", im.read(c["va"], c["size"]), hashlib.sha256).digest()
            if im.read(seal["va"], 32) != expected:
                raise ValueError("Original corecrypto FIPS HMAC seal mismatch")
            at = self.cache.offset(c["va"], c["size"])
            sa = self.cache.offset(seal["va"], 32)
            if self.data[sa : sa + 32] != hmac.new(b"\0", self.data[at : at + c["size"]], hashlib.sha256).digest():
                raise ValueError("Emitted retained corecrypto FIPS HMAC seal mismatch")
            source = inspect.getsource(original_cls.patch_entry_header)
            prefix = source[: source.index("        # corecrypto authenticates")]
            namespace: dict = {}
            exec(textwrap.dedent(prefix), fileset_segmented.__dict__, namespace)
            namespace["patch_entry_header"](self)
            self.report["retained_crypto_seal_owner"] = name

    fileset_segmented.SegmentedEmit = RetainedCorecryptoEmit
    fileset_emit.main()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
