#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host unit tests for tools/build-support/macho-weak-self-binds.py."""
import hashlib
from pathlib import Path
import runpy
import struct
import tempfile
import unittest

REPO = Path(__file__).resolve().parents[2]
MOD = runpy.run_path(str(REPO / 'tools/build-support/macho-weak-self-binds.py'))


def _build_macho(bind_stream, *, with_sig=True, page_shift=12, undefined_syms=None):
    ncmds = 1 + int(with_sig) + int(undefined_syms is not None)
    lc_dyld_size = 48
    lc_sig_size = 16 if with_sig else 0
    lc_sym_size = 24 if undefined_syms is not None else 0
    sizeofcmds = lc_dyld_size + lc_sig_size + lc_sym_size
    bind_off = 32 + sizeofcmds
    bind_padded = bind_stream + b'\x00' * ((-len(bind_stream)) % 16)
    sym_bytes = b''
    str_bytes = b''
    sym_off = bind_off + len(bind_padded)
    if undefined_syms is not None:
        str_buf = bytearray(b'\x00')
        entries = bytearray()
        for name in undefined_syms:
            strx = len(str_buf)
            str_buf.extend(name + b'\x00')
            entries.extend(struct.pack('<IBBHQ', strx, 0x01, 0, 0x40, 0))
        sym_bytes = bytes(entries)
        str_bytes = bytes(str_buf)
        pad = b'\x00' * ((-(len(sym_bytes) + len(str_bytes))) % 16)
        str_bytes += pad
    str_off = sym_off + len(sym_bytes)
    code_limit = str_off + len(str_bytes)

    header = struct.pack('<IIIIIIII', 0xfeedfacf, 0x0100000c, 2, 6, ncmds, sizeofcmds, 0, 0)
    lc_dyld = struct.pack('<II10I', 0x80000022, lc_dyld_size,
                          0, 0, bind_off, len(bind_stream), 0, 0, 0, 0, 0, 0)
    lc_sym = (struct.pack('<IIIIII', 0x2, lc_sym_size, sym_off, len(undefined_syms), str_off, len(str_bytes))
              if undefined_syms is not None else b'')
    if not with_sig:
        return bytearray(header + lc_dyld + lc_sym + bind_padded + sym_bytes + str_bytes)

    page = code_limit if page_shift == 0 else (1 << page_shift)
    code_slots = 1 if page_shift == 0 else (code_limit + page - 1) // page
    cd_header_size = 44
    hash_size = 32
    cd_size = cd_header_size + code_slots * hash_size
    super_size = 12 + 8 + cd_size
    sig_off = code_limit
    lc_sig = struct.pack('<IIII', 0x1d, lc_sig_size, sig_off, super_size)
    image = bytearray(header + lc_dyld + lc_sym + lc_sig + bind_padded + sym_bytes + str_bytes)
    assert len(image) == code_limit

    hashes = bytearray()
    for slot in range(code_slots):
        s = slot * page
        e = min(s + page, code_limit)
        hashes += hashlib.sha256(image[s:e]).digest()
    cd = struct.pack('>IIIIIIIII',
                     0xfade0c02, cd_size, 0x20100, 0,
                     cd_header_size, 0, 0, code_slots, code_limit)
    cd += bytes([hash_size, 2, 0, page_shift]) + b'\x00' * (cd_header_size - 40) + hashes
    superblob = struct.pack('>IIIII', 0xfade0cc0, super_size, 1, 0, 20) + cd
    image += superblob
    return image


class WeakSelfBindsTest(unittest.TestCase):
    def test_rewrites_all_weak_flat_run_and_refreshes_signature(self):
        # Run 1: flat-lookup (-2 = 0x3e), two weak symbols -> rewritten to 0x30
        # Run 2: flat-lookup (0x3e), one weak + one strong -> untouched
        # Run 3: ordinary dylib ordinal 1 (0x11) + uleb ordinal (0x20 0x02) + addend/offset/times -> untouched
        stream = (
            b'\x3e'
            b'\x41_weak_a\x00\x51\x71\x10\x90'
            b'\x41_weak_b\x00\x80\x08\xa0\x04\xc0\x02\x08'
            b'\x3e'
            b'\x41_weak_c\x00\x90'
            b'\x40_strong_d\x00\x90'
            b'\x11\x40_ext_e\x00\x60\x00\x90'
            b'\x20\x02\x41_ext_f\x00\xd0\x00\x01\xd1\x00'
        )
        with tempfile.TemporaryDirectory() as tmp:
            img = Path(tmp) / 'libtest.dylib'
            raw = _build_macho(stream, with_sig=True)
            img.write_bytes(raw)
            syms, ords, skipped, pages = MOD['rewrite_weak_flat_binds'](img)
            self.assertEqual((syms, ords, skipped, pages), (2, 1, 2, 1))
            updated = img.read_bytes()
            bind_off = 32 + 48 + 16
            self.assertEqual(updated[bind_off], 0x30)
            # Second 0x3e run (mixed weak+strong) must remain 0x3e.
            second_run_off = bind_off + stream.index(b'\x3e', 1)
            self.assertEqual(updated[second_run_off], 0x3e)
            # Re-running is idempotent and recomputes zero pages.
            self.assertEqual(MOD['rewrite_weak_flat_binds'](img), (0, 0, 2, 0))

    def test_rewrites_weak_symbols_the_image_does_not_define(self):
        # Mesa's entrypoint tables: the symbol table lists the weak symbol as undefined.
        stream = b'\x3e\x41_undefined_weak\x00\x90\x3e\x40_undefined_strong\x00\x90'
        with tempfile.TemporaryDirectory() as tmp:
            img = Path(tmp) / 'libundef.dylib'
            img.write_bytes(_build_macho(stream, with_sig=True, page_shift=0,
                                         undefined_syms=[b'_undefined_weak', b'_undefined_strong']))
            self.assertEqual(MOD['rewrite_weak_flat_binds'](img), (1, 1, 1, 1))
            updated = img.read_bytes()
            bind_off = 32 + 48 + 24 + 16
            self.assertEqual(updated[bind_off], 0x30)
            self.assertEqual(updated[bind_off + stream.index(b'\x3e', 1)], 0x3e)

    def test_rejects_non_macho_and_missing_dyld_info(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / 'bad.bin'
            bad.write_bytes(b'not-a-macho' * 4)
            with self.assertRaises(ValueError):
                MOD['rewrite_weak_flat_binds'](bad)
            no_dyld = Path(tmp) / 'nodyld.bin'
            no_dyld.write_bytes(struct.pack('<IIIIIIII', 0xfeedfacf, 0x0100000c, 2, 6, 0, 0, 0, 0))
            with self.assertRaises(ValueError):
                MOD['rewrite_weak_flat_binds'](no_dyld)


if __name__ == '__main__':
    unittest.main()
