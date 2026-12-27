#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host tests for tools/boot-splash.py DSPL encoding, Assets.car parsing, and DarwinBundle.h contract."""
import importlib.util
import io
from pathlib import Path
import re
import struct
import sys
import tarfile
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "tools/boot-splash.py"
HEADER = ROOT / "boot/darwin/DarwinBundle.h"

sys.path.insert(0, str(ROOT / "image"))
import apfs_vm

spec = importlib.util.spec_from_file_location("boot_splash", SCRIPT)
boot_splash = importlib.util.module_from_spec(spec)
spec.loader.exec_module(boot_splash)


def header_const(text, name):
    match = re.search(rf"\b{re.escape(name)}\s*=\s*(\d+)U?\b", text)
    assert match is not None, f"missing {name} in {HEADER}"
    return int(match.group(1))


def make_synthetic_assets_car() -> bytes:
    """Build a minimal BOMStore Assets.car with one INLK rendition pointing into a raw GA8 atlas."""
    blocks: list[bytes] = [b""]

    def add_block(data: bytes) -> int:
        blocks.append(data)
        return len(blocks) - 1

    def make_tree(entries: list[tuple[bytes, bytes]]) -> int:
        leaf_entries = b"".join(struct.pack(">II", add_block(v), add_block(k)) for k, v in entries)
        leaf = struct.pack(">HHII", 1, len(entries), 0, 0) + leaf_entries
        leaf_idx = add_block(leaf)
        return add_block(struct.pack(">4sIIII", b"tree", 1, leaf_idx, 1024, len(entries)))

    # KEYFORMAT: attr 1 (element), attr 12 (scale), attr 9 (atlas id)
    kf_attrs = (1, 12, 9)
    kf_idx = add_block(struct.pack("<4sII", b"fmtk", 1, len(kf_attrs)) + struct.pack(f"<{len(kf_attrs)}I", *kf_attrs))
    facet_val = struct.pack("<HHH", 0, 0, 1) + struct.pack("<HH", 1, 85)
    facet_idx = make_tree([(b"LUIIMAGE_APPLELOGO_WHITE", facet_val)])

    # 4x3 GA8 atlas (premultiplied gray, alpha); crop rect (1, 1, 2, 2) -> pixels (0, 85), (170, 255)
    aw, ah = 4, 3
    atlas_px = bytearray(aw * ah * 2)
    sample = {(1, 1): 0, (2, 1): 85, (1, 2): 170, (2, 2): 255}
    for (x, y), g in sample.items():
        off = (y * aw + x) * 2
        atlas_px[off] = g
        atlas_px[off + 1] = 255
    celm = struct.pack("<4sIII", b"MLEC", 0, 0, len(atlas_px)) + bytes(atlas_px)
    atlas_csi = bytearray(176)
    atlas_csi[:4] = b"ISTC"
    struct.pack_into("<II", atlas_csi, 12, aw, ah)
    atlas_csi[24:28] = b" 8AG"
    struct.pack_into("<II", atlas_csi, 168, 0, 1)
    atlas_csi.extend(struct.pack("<II", 4, 1))
    atlas_csi.extend(celm)
    atlas_key = struct.pack("<3H", 0, 0, 7)

    # INLK rendition referencing atlas_key with rect (1, 1, 2, 2)
    ref_pairs = struct.pack("<HH", 9, 7) + struct.pack("<HH", 0, 0)
    inlk = struct.pack("<4sIIIIIHHH", b"KLNI", 0, 1, 1, 2, 2, 12, len(ref_pairs), 0) + ref_pairs
    tlv = struct.pack("<II", 0x3F2, len(inlk)) + inlk
    rend_csi = bytearray(176)
    rend_csi[:4] = b"ISTC"
    struct.pack_into("<II", rend_csi, 12, 2, 2)
    rend_csi[24:28] = b" 8AG"
    struct.pack_into("<II", rend_csi, 168, len(tlv), 0)
    rend_csi.extend(tlv)
    rend_key = struct.pack("<3H", 85, 2, 0)

    rend_idx = make_tree([(atlas_key, bytes(atlas_csi)), (rend_key, bytes(rend_csi))])

    header_len = 512
    buf = bytearray(header_len)
    table = []
    for data in blocks:
        addr = len(buf)
        buf.extend(data)
        table.append((addr, len(data)))
    index_off = len(buf)
    buf.extend(struct.pack(">I", len(table)))
    for addr, length in table:
        buf.extend(struct.pack(">II", addr, length))
    index_len = len(buf) - index_off

    vars_entries = [("KEYFORMAT", kf_idx), ("FACETKEYS", facet_idx), ("RENDITIONS", rend_idx)]
    vars_off = len(buf)
    buf.extend(struct.pack(">I", len(vars_entries)))
    for name, bidx in vars_entries:
        nb = name.encode("ascii")
        buf.extend(struct.pack(">IB", bidx, len(nb)) + nb)
    vars_len = len(buf) - vars_off

    struct.pack_into(">8sIIIIII", buf, 0, b"BOMStore", 1, len(blocks), index_off, index_len, vars_off, vars_len)
    return bytes(buf)


def volume_job(_tools, _name, container, volume, _script, _log, inputs, writable):
    """apfs_vm.volume_job for a System volume that holds the synthetic Assets.car."""
    assert (container, volume, writable) == (("disk.img", 4096, 8192), 0, False)
    archive, kind = inputs["out"]
    assert kind == "output"
    car = make_synthetic_assets_car()
    member = tarfile.TarInfo(boot_splash.ASSETS_CAR_REL)
    member.size = len(car)
    with archive.open("r+b") as dest, tarfile.open(fileobj=dest, mode="w") as tar:
        tar.addfile(member, io.BytesIO(car))


class TestBootSplash(unittest.TestCase):
    def test_header_constants_match_darwin_bundle(self):
        header = HEADER.read_text(encoding="utf-8")
        self.assertEqual(boot_splash.HEADER_BYTES, header_const(header, "DARWIN_SPLASH_HDR_BYTES"))
        self.assertEqual(boot_splash.VERSION, header_const(header, "DARWIN_SPLASH_VERSION"))
        self.assertEqual(boot_splash.MAX_DIM, header_const(header, "DARWIN_SPLASH_MAX_DIM"))
        self.assertEqual(boot_splash.MAX_RLE, header_const(header, "DARWIN_SPLASH_MAX_RLE"))

    def test_encode_decode_roundtrip_and_run_split(self):
        # 130 identical pixels must split into runs of 64, 64, and 2.
        levels = bytes([3] * 130 + [0, 1, 2, 3] + [2] * 10)
        blob = boot_splash.encode_dspl(12, 12, levels)
        magic, ver, w, h, reserved, rle_len = struct.unpack("<4sHHHHI", blob[:16])
        self.assertEqual((magic, ver, w, h, reserved), (b"DSPL", 1, 12, 12, 0))
        self.assertEqual(rle_len, len(blob) - 16)
        self.assertEqual(rle_len, 3 + 4 + 1)
        self.assertEqual(boot_splash.decode_dspl(blob), (12, 12, levels))

    def test_validation_rejects_bad_inputs(self):
        with self.assertRaises(ValueError):
            boot_splash.encode_dspl(0, 4, b"")
        with self.assertRaises(ValueError):
            boot_splash.encode_dspl(513, 1, bytes(513))
        with self.assertRaises(ValueError):
            boot_splash.encode_dspl(2, 1, bytes([0, 4]))

        good = boot_splash.encode_dspl(2, 2, bytes([0, 0, 1, 2]))
        cases = [
            good[:16],
            b"XXXX" + good[4:],
            good[:4] + struct.pack("<H", 2) + good[6:],
            good[:10] + struct.pack("<H", 1) + good[12:],
            good[:12] + struct.pack("<I", 99) + good[16:],
            good[:16] + bytes([(5 << 2) | 1]) + good[17:],
            good[:16] + bytes([(0 << 2) | 1]) + good[17:],
        ]
        for bad in cases:
            with self.assertRaises(ValueError):
                boot_splash.decode_dspl(bad)

    def test_extract_from_assets_car_bytes_inlk_raw_ga8(self):
        car = make_synthetic_assets_car()
        w, h, levels = boot_splash.extract_from_assets_car_bytes(car, "LUIIMAGE_APPLELOGO_WHITE", 2.0)
        self.assertEqual((w, h, levels), (2, 2, bytes([0, 1, 2, 3])))
        with self.assertRaises(ValueError):
            boot_splash.extract_from_assets_car_bytes(car, "MISSING_ASSET", 2.0)
        with self.assertRaises(ValueError):
            boot_splash.extract_from_assets_car_bytes(b"NOTABOM" + b"\x00" * 64)

    def test_extract_from_system_volume(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(apfs_vm, "volume_job", volume_job):
            work = Path(tmp)
            splash = boot_splash.extract_splash_from_system_disk(
                None, ("disk.img", 4096, 8192), work, work / "SPLASH.BIN")
            self.assertEqual(boot_splash.decode_dspl(splash.read_bytes()), (2, 2, bytes([0, 1, 2, 3])))
            self.assertEqual([path.name for path in work.iterdir()], ["SPLASH.BIN"])

    def test_a_system_volume_without_the_logo_is_an_error(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(apfs_vm, "volume_job"):
            with self.assertRaises(KeyError):
                boot_splash.extract_splash_from_system_disk(None, ("disk.img", 4096, 8192), Path(tmp), Path(tmp) / "SPLASH.BIN")
            self.assertEqual(list(Path(tmp).iterdir()), [])

if __name__ == "__main__":
    unittest.main()
