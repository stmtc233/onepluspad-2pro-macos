#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Rewrite weak flat-namespace dyld-info binds in a 64-bit Mach-O image to self-binds.

Turnip links with -undefined dynamic_lookup because Mesa's entrypoint tables reference weak
symbols that nothing defines. ld64 gives the flat-lookup dylib ordinal (-2) only to symbols that
neither the image nor a library it links defines, and dyld then searches every loaded image for
each of them before binding NULL. Rewriting each all-weak flat-lookup ordinal byte to
BIND_SPECIAL_DYLIB_SELF (0) binds the same NULL after a search of this image alone; any embedded
CodeDirectory page hashes that changed are refreshed.
"""
import hashlib
from pathlib import Path
import struct
import sys

LC_CODE_SIGNATURE = 0x1d
LC_DYLD_INFO = 0x22
LC_DYLD_INFO_ONLY = 0x80000022
BIND_OPCODE_MASK = 0xf0
BIND_IMMEDIATE_MASK = 0x0f
BIND_OPCODE_SET_DYLIB_ORDINAL_ULEB = 0x20
BIND_OPCODE_SET_DYLIB_SPECIAL_IMM = 0x30
BIND_OPCODE_SET_SYMBOL_TRAILING_FLAGS_IMM = 0x40
BIND_SPECIAL_DYLIB_FLAT_LOOKUP_IMM = 0x0e  # -2 in 4-bit two's complement
BIND_SYMBOL_FLAGS_WEAK_IMPORT = 0x1


def _read_uleb128(buf, pos, end):
    value = shift = 0
    while True:
        if pos >= end:
            raise ValueError('truncated LEB128 in dyld bind opcodes')
        byte = buf[pos]
        pos += 1
        value |= (byte & 0x7f) << shift
        if (byte & 0x80) == 0:
            return value, pos
        shift += 7


def _refresh_code_signature(buf, sig_off, sig_size):
    magic, _, count = struct.unpack_from('>III', buf, sig_off)
    if magic != 0xfade0cc0:
        raise ValueError('invalid embedded signature superblob')
    updated = 0
    for idx in range(count):
        _, blob_rel = struct.unpack_from('>II', buf, sig_off + 12 + idx * 8)
        cd_off = sig_off + blob_rel
        if struct.unpack_from('>I', buf, cd_off)[0] != 0xfade0c02:
            continue
        hash_off, _, _, code_slots, code_limit = struct.unpack_from('>IIIII', buf, cd_off + 16)
        hash_size, hash_type, _, page_shift = buf[cd_off + 36:cd_off + 40]
        algo = {1: hashlib.sha1, 2: hashlib.sha256, 3: hashlib.sha256, 4: hashlib.sha384}.get(hash_type)
        if algo is None:
            raise ValueError(f'unsupported CodeDirectory hash type {hash_type}')
        page_size = code_limit if page_shift == 0 else (1 << page_shift)
        for slot in range(code_slots):
            start = slot * page_size
            end = min(start + page_size, code_limit)
            digest = algo(buf[start:end]).digest()[:hash_size]
            slot_off = cd_off + hash_off + slot * hash_size
            if buf[slot_off:slot_off + hash_size] != digest:
                buf[slot_off:slot_off + hash_size] = digest
                updated += 1
    return updated


def rewrite_weak_flat_binds(path):
    path = Path(path)
    buf = bytearray(path.read_bytes())
    if len(buf) < 32 or struct.unpack_from('<I', buf, 0)[0] != 0xfeedfacf:
        raise ValueError(f'{path}: expected thin 64-bit Mach-O')
    ncmds = struct.unpack_from('<I', buf, 16)[0]
    cursor = 32
    dyld_info = None
    code_sig = None
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from('<II', buf, cursor)
        if cmd in (LC_DYLD_INFO, LC_DYLD_INFO_ONLY):
            dyld_info = struct.unpack_from('<10I', buf, cursor + 8)
        elif cmd == LC_CODE_SIGNATURE:
            code_sig = struct.unpack_from('<II', buf, cursor + 8)
        cursor += cmdsize
    if dyld_info is None:
        raise ValueError(f'{path}: missing LC_DYLD_INFO/LC_DYLD_INFO_ONLY')

    bind_off, bind_size = dyld_info[2], dyld_info[3]
    end = bind_off + bind_size
    pos = bind_off
    flat_runs = []
    active = None
    while pos < end:
        opcode = buf[pos] & BIND_OPCODE_MASK
        imm = buf[pos] & BIND_IMMEDIATE_MASK
        pos += 1
        if opcode in (0x10, BIND_OPCODE_SET_DYLIB_ORDINAL_ULEB, BIND_OPCODE_SET_DYLIB_SPECIAL_IMM):
            active = None
            if opcode == BIND_OPCODE_SET_DYLIB_ORDINAL_ULEB:
                _, pos = _read_uleb128(buf, pos, end)
            elif opcode == BIND_OPCODE_SET_DYLIB_SPECIAL_IMM and imm == BIND_SPECIAL_DYLIB_FLAT_LOOKUP_IMM:
                active = [pos - 1, True, 0]
                flat_runs.append(active)
        elif opcode == BIND_OPCODE_SET_SYMBOL_TRAILING_FLAGS_IMM:
            pos = buf.index(0, pos, end) + 1
            if active is not None:
                active[1] &= bool(imm & BIND_SYMBOL_FLAGS_WEAK_IMPORT)
                active[2] += 1
        elif opcode in (0x00, 0x50, 0x90, 0xb0):
            pass
        elif opcode in (0x60, 0x70, 0x80, 0xa0):
            _, pos = _read_uleb128(buf, pos, end)
        elif opcode == 0xc0:
            _, pos = _read_uleb128(buf, pos, end)
            _, pos = _read_uleb128(buf, pos, end)
        elif opcode == 0xd0:
            if imm == 0:
                _, pos = _read_uleb128(buf, pos, end)
            elif imm != 1:
                raise ValueError(f'unsupported threaded bind subopcode {imm:#x}')
        else:
            raise ValueError(f'unsupported dyld bind opcode {opcode:#x}')

    rewritten_ordinals = rewritten_symbols = skipped_symbols = 0
    for offset, all_weak, count in flat_runs:
        if all_weak and count:
            buf[offset] = BIND_OPCODE_SET_DYLIB_SPECIAL_IMM  # ordinal 0 = BIND_SPECIAL_DYLIB_SELF
            rewritten_ordinals += 1
            rewritten_symbols += count
        elif count:
            skipped_symbols += count

    refreshed_pages = _refresh_code_signature(buf, *code_sig) if code_sig else 0
    path.write_bytes(buf)
    return rewritten_symbols, rewritten_ordinals, skipped_symbols, refreshed_pages


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: macho-weak-self-binds.py IMAGE')
    syms, ords, skipped, pages = rewrite_weak_flat_binds(sys.argv[1])
    print(f'{sys.argv[1]}: {syms} weak flat imports bound to self ({ords} ordinals); '
          f'{skipped} left; {pages} page hashes recomputed')


if __name__ == '__main__':
    main()
