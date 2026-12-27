#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build optional EFI/DARWIN/SPLASH.BIN from macOS LoginUIKit Assets.car."""
import argparse
import ctypes
import ctypes.util
import os
from pathlib import Path
import shlex
import struct
import sys
import tarfile
import tempfile

REPO = Path(__file__).resolve().parents[1]
MAGIC = b"DSPL"
VERSION = 1
HEADER_BYTES = 16
MAX_DIM = 512
MAX_RLE = 262144
ASSETS_CAR_REL = "System/Library/PrivateFrameworks/LoginUIKit.framework/Versions/A/Resources/Assets.car"
DEFAULT_NAME = "LUIIMAGE_APPLELOGO_WHITE"
DEFAULT_SCALE = 2.0

# LoginUIKit's Assets.car is 294744 bytes in macOS 27.3 (26C91).
_ARCHIVE_BYTES = 4 << 20

# Apple publishes no description of the CAR format. The numbers here and the offsets in the functions below are those of
# the Assets.car of macOS 27.3 (26C91); a file laid out otherwise is refused, and the bundle goes without a splash.
_ATTR_SCALE = 12
_TAG_INLK = 0x3F2
_CELM_RAW = 0
_CELM_LZFSE = 0x04
_CELM_DEEPMAP2 = 0x0B
_COMPRESSION_LZFSE = 0x801  # COMPRESSION_LZFSE in the SDK's compression.h


def encode_dspl(width: int, height: int, levels: bytes) -> bytes:
    """Encode 2-bit pixel levels (0..3) into the DarwinLoader DSPL v1 RLE format."""
    if width <= 0 or height <= 0 or width > MAX_DIM or height > MAX_DIM:
        raise ValueError(f"invalid dimensions: {width}x{height} (max {MAX_DIM}x{MAX_DIM})")
    expected = width * height
    if len(levels) != expected:
        raise ValueError(f"pixel count mismatch: got {len(levels)}, expected {expected}")
    rle = bytearray()
    i = 0
    while i < expected:
        level = levels[i]
        if level > 3:
            raise ValueError(f"invalid pixel level {level} at index {i}")
        run = 1
        while i + run < expected and run < 64 and levels[i + run] == level:
            run += 1
        rle.append(((run - 1) << 2) | level)
        i += run
    if not rle or len(rle) > MAX_RLE:
        raise ValueError(f"encoded RLE size out of bounds: {len(rle)} bytes")
    return struct.pack("<4sHHHHI", MAGIC, VERSION, width, height, 0, len(rle)) + bytes(rle)


def decode_dspl(data: bytes) -> tuple[int, int, bytes]:
    """Decode and validate a DSPL v1 blob matching boot/darwin/DarwinBundle.c."""
    if len(data) <= HEADER_BYTES:
        raise ValueError("DSPL blob too short")
    magic, ver, width, height, reserved, rle_bytes = struct.unpack("<4sHHHHI", data[:HEADER_BYTES])
    if magic != MAGIC:
        raise ValueError("invalid DSPL magic")
    if ver != VERSION or reserved != 0:
        raise ValueError(f"unsupported DSPL version/reserved: {ver}/{reserved}")
    if width == 0 or height == 0 or width > MAX_DIM or height > MAX_DIM:
        raise ValueError(f"invalid DSPL dimensions: {width}x{height}")
    if rle_bytes == 0 or rle_bytes > MAX_RLE or rle_bytes != len(data) - HEADER_BYTES:
        raise ValueError(f"invalid DSPL RLE length: {rle_bytes}")
    expected = width * height
    out = bytearray()
    for byte in data[HEADER_BYTES:]:
        run = (byte >> 2) + 1
        level = byte & 3
        if run > expected - len(out):
            raise ValueError("DSPL RLE overflow")
        out.extend([level] * run)
    if len(out) != expected:
        raise ValueError("DSPL RLE short")
    return width, height, bytes(out)


def _decode_lzfse(data: bytes, out_size: int) -> bytes:
    name = ctypes.util.find_library("lzfse") or ("liblzfse.dylib" if sys.platform == "darwin" else "liblzfse.so.1")
    try:
        lib = ctypes.CDLL(name)
        lib.lzfse_decode_buffer.restype = ctypes.c_size_t
        lib.lzfse_decode_buffer.argtypes = [
            ctypes.c_void_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_void_p,
        ]
        lib.lzfse_decode_scratch_size.restype = ctypes.c_size_t
        scratch = ctypes.create_string_buffer(lib.lzfse_decode_scratch_size())
        out = ctypes.create_string_buffer(out_size + 1)  # one spare byte, so that longer data is seen
        n = lib.lzfse_decode_buffer(out, len(out), data, len(data), scratch)
    except OSError as exc:
        if sys.platform != "darwin":
            raise RuntimeError("liblzfse is required to decode Assets.car (Debian/Ubuntu: liblzfse1)") from exc
        try:
            lib = ctypes.CDLL("/usr/lib/libcompression.dylib")
            lib.compression_decode_buffer.restype = ctypes.c_size_t
            lib.compression_decode_buffer.argtypes = [
                ctypes.c_void_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_int,
            ]
            out = ctypes.create_string_buffer(out_size + 1)
            n = lib.compression_decode_buffer(out, len(out), data, len(data), None, _COMPRESSION_LZFSE)
        except OSError as mac_exc:
            raise RuntimeError("neither liblzfse nor /usr/lib/libcompression.dylib is available") from mac_exc
    if n != out_size:
        raise ValueError(f"LZFSE decoded {n} bytes, expected {out_size}")
    return out.raw[:n]


def _bom_walk_tree(car: bytes, blocks: list[tuple[int, int]], bidx: int) -> list[tuple[bytes, bytes]]:
    addr, length = blocks[bidx]
    if length < 20:
        raise ValueError("truncated BOM tree header")
    sig, _tver, root, _block_size, _entry_count = struct.unpack_from(">4sIIII", car, addr)
    if sig != b"tree":
        raise ValueError(f"unexpected BOM tree signature: {sig!r}")
    cur = root
    seen = set()
    while True:
        if cur in seen or cur >= len(blocks):
            raise ValueError("invalid BOM tree node")
        seen.add(cur)
        na, nl = blocks[cur]
        if nl < 12:
            raise ValueError("truncated BOM node")
        is_leaf, cnt, _fwd, _bwd = struct.unpack_from(">HHII", car, na)
        if is_leaf:
            break
        if cnt == 0 or nl < 16:
            raise ValueError("empty BOM interior node")
        cur = struct.unpack_from(">I", car, na + 12)[0]
    results: list[tuple[bytes, bytes]] = []
    seen.clear()
    while cur:
        if cur in seen or cur >= len(blocks):
            raise ValueError("cyclic BOM leaf chain")
        seen.add(cur)
        na, nl = blocks[cur]
        if nl < 12:
            raise ValueError("truncated BOM leaf node")
        _is_leaf, cnt, fwd, _bwd = struct.unpack_from(">HHII", car, na)
        if nl < 12 + cnt * 8:
            raise ValueError("truncated BOM leaf entries")
        for k in range(cnt):
            val_idx, key_idx = struct.unpack_from(">II", car, na + 12 + k * 8)
            ka, kl = blocks[key_idx]
            va, vl = blocks[val_idx]
            results.append((car[ka : ka + kl], car[va : va + vl]))
        cur = fwd
    return results


def _decode_celm_pixels(csi: bytes) -> tuple[int, int, int, bytes]:
    if len(csi) < 176 or csi[:4] != b"ISTC":
        raise ValueError("invalid CSI header")
    aw, ah = struct.unpack_from("<II", csi, 12)
    pixfmt = csi[24:28]
    if pixfmt == b" 8AG":
        bpp = 2
    elif pixfmt == b"BGRA":
        bpp = 4
    else:
        raise ValueError(f"unsupported CSI pixel format: {pixfmt!r}")
    info_len, bmap_cnt = struct.unpack_from("<II", csi, 168)
    celm_off = 176 + info_len + (bmap_cnt + 1) * 4
    if celm_off + 16 > len(csi) or csi[celm_off : celm_off + 4] != b"MLEC":
        raise ValueError("missing or invalid CELM payload")
    encoding, celm_len = struct.unpack_from("<II", csi, celm_off + 8)
    payload = csi[celm_off + 16 : celm_off + 16 + celm_len]
    if len(payload) != celm_len:
        raise ValueError("truncated CELM payload")
    expected = aw * ah * bpp
    if encoding == _CELM_RAW:
        if len(payload) < expected:
            raise ValueError(f"raw CELM too short: {len(payload)} < {expected}")
        return aw, ah, bpp, payload[:expected]
    if encoding == _CELM_LZFSE:
        return aw, ah, bpp, _decode_lzfse(payload, expected)
    if encoding == _CELM_DEEPMAP2:
        if len(payload) < 32 or payload[16:20] != b"dmp2":
            raise ValueError("invalid Deepmap2 CELM payload")
        dw, dh, comp_len = struct.unpack_from("<HHI", payload, 24)
        if dw != aw or dh != ah or 32 + comp_len > len(payload):
            raise ValueError(f"invalid Deepmap2 header: {dw}x{dh}, comp_len={comp_len}")
        return aw, ah, bpp, _decode_lzfse(payload[32 : 32 + comp_len], dw * dh * bpp)
    raise ValueError(f"unsupported CELM encoding: {encoding:#x}")


def extract_from_assets_car_bytes(car: bytes, name: str = DEFAULT_NAME, scale: float = DEFAULT_SCALE) -> tuple[int, int, bytes]:
    """Decode a monochrome image asset directly from Assets.car bytes into 2-bit levels (0..3)."""
    if len(car) < 32:
        raise ValueError("Assets.car too short")
    magic, _ver, _num_blocks, index_off, _index_len, vars_off, _vars_len = struct.unpack_from(">8sIIIIII", car, 0)
    if magic != b"BOMStore":
        raise ValueError(f"invalid Assets.car magic: {magic!r}")
    count = struct.unpack_from(">I", car, index_off)[0]
    blocks = [struct.unpack_from(">II", car, index_off + 4 + i * 8) for i in range(count)]
    vcount = struct.unpack_from(">I", car, vars_off)[0]
    pos = vars_off + 4
    vars_map: dict[str, int] = {}
    for _ in range(vcount):
        bidx = struct.unpack_from(">I", car, pos)[0]
        nlen = car[pos + 4]
        vars_map[car[pos + 5 : pos + 5 + nlen].decode("ascii", "replace")] = bidx
        pos += 5 + nlen

    for required in ("KEYFORMAT", "FACETKEYS", "RENDITIONS"):
        if required not in vars_map:
            raise ValueError(f"Assets.car missing {required}")

    kf_addr, _kf_len = blocks[vars_map["KEYFORMAT"]]
    _kf_tag, _kf_ver, kf_cnt = struct.unpack_from("<4sII", car, kf_addr)
    kf_attrs = list(struct.unpack_from(f"<{kf_cnt}I", car, kf_addr + 12))

    facet_key_bytes = name.encode("utf-8")
    facet_attrs: dict[int, int] | None = None
    for k, v in _bom_walk_tree(car, blocks, vars_map["FACETKEYS"]):
        if k == facet_key_bytes:
            _hx, _hy, acnt = struct.unpack_from("<HHH", v, 0)
            facet_attrs = dict(struct.unpack_from("<HH", v, 6 + i * 4) for i in range(acnt))
            break
    if facet_attrs is None:
        raise ValueError(f"asset not found in FACETKEYS: {name}")

    wanted_scale = int(round(scale))
    rends = _bom_walk_tree(car, blocks, vars_map["RENDITIONS"])
    rend_by_key = dict(rends)
    match_csi = None
    for k, v in rends:
        if len(k) < kf_cnt * 2:
            continue
        rk = dict(zip(kf_attrs, struct.unpack_from(f"<{kf_cnt}H", k, 0)))
        if all(rk.get(aid) == aval for aid, aval in facet_attrs.items()) and rk.get(_ATTR_SCALE) == wanted_scale:
            match_csi = v
            break
    if match_csi is None or len(match_csi) < 176 or match_csi[:4] != b"ISTC":
        raise ValueError(f"rendition not found for {name} @ {wanted_scale}x")

    w, h = struct.unpack_from("<II", match_csi, 12)
    info_len, _bmap_cnt = struct.unpack_from("<II", match_csi, 168)
    inlk = None
    tp = 176
    tend = min(len(match_csi), 176 + info_len)
    while tp + 8 <= tend:
        tag, tlen = struct.unpack_from("<II", match_csi, tp)
        if tag == _TAG_INLK:
            inlk = match_csi[tp + 8 : tp + 8 + tlen]
            break
        tp += 8 + tlen

    if inlk is not None:
        if len(inlk) < 30 or inlk[:4] != b"KLNI":
            raise ValueError("invalid INLK TLV")
        _sig, _flags, rx, ry, rw, rh, _layout, klen, _pad = struct.unpack_from("<4sIIIIIHHH", inlk, 0)
        ref_pairs: dict[int, int] = {}
        kp = 30
        while kp + 4 <= min(len(inlk), 30 + klen):
            aid, aval = struct.unpack_from("<HH", inlk, kp)
            kp += 4
            if aid == 0 and aval == 0:
                break
            ref_pairs[aid] = aval
        atlas_key = struct.pack(f"<{kf_cnt}H", *(ref_pairs.get(a, 0) for a in kf_attrs))
        if atlas_key not in rend_by_key:
            raise ValueError("INLK atlas rendition not found")
        atlas_csi = rend_by_key[atlas_key]
    else:
        atlas_csi = match_csi
        rx, ry, rw, rh = 0, 0, w, h

    if rw == 0 or rh == 0 or rw > MAX_DIM or rh > MAX_DIM:
        raise ValueError(f"invalid asset dimensions: {rw}x{rh}")
    aw, ah, bpp, raw = _decode_celm_pixels(atlas_csi)
    if rx + rw > aw or ry + rh > ah:
        raise ValueError(f"asset rect ({rx},{ry},{rw},{rh}) outside atlas {aw}x{ah}")

    levels = bytearray(rw * rh)
    for y in range(rh):
        sy = ry + y
        row_base = sy * aw * bpp
        dst_base = y * rw
        for x in range(rw):
            off = row_base + (rx + x) * bpp
            if bpp == 2:
                lum = raw[off]
            else:
                lum = max(raw[off], raw[off + 1], raw[off + 2])
            levels[dst_base + x] = (lum * 3 + 127) // 255
    return rw, rh, bytes(levels)


def write_splash(car: bytes, output_path: Path) -> Path:
    """Write the logo in Assets.car bytes to output_path as DSPL, atomically."""
    image = extract_from_assets_car_bytes(car)
    blob = encode_dspl(*image)
    if decode_dspl(blob) != image:
        raise RuntimeError("DSPL roundtrip verification failed")
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=output_path.parent, delete=False) as tmp:
        tmp.write(blob)
    os.replace(tmp.name, output_path)
    return output_path


def extract_splash_from_system_disk(tools, container, work: Path, output_path: Path) -> Path:
    """Read LoginUIKit Assets.car from a macOS System APFS volume via apfs_vm and write DSPL SPLASH.BIN."""
    image_dir = str(REPO / "image")
    if image_dir not in sys.path:
        sys.path.insert(0, image_dir)
    import apfs_vm
    import build_volumes

    work = Path(work)
    with tempfile.TemporaryDirectory(dir=work) as temp:
        archive = Path(temp) / "splash-assets.tar"
        build_volumes.empty(archive, _ARCHIVE_BYTES)
        apfs_vm.volume_job(
            tools, "boot-splash", container, 0, f'/usr/bin/tar -cf "$out" {shlex.quote(ASSETS_CAR_REL)}\n',
            work / "boot-splash.log", inputs={"out": (archive, "output")}, writable=False,
        )
        with tarfile.open(archive) as tar:
            return write_splash(tar.extractfile(ASSETS_CAR_REL).read(), output_path)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="destination SPLASH.BIN path")
    parser.add_argument("--assets-car", type=Path, default=Path("/" + ASSETS_CAR_REL),
                        help="path to macOS LoginUIKit Assets.car (default: this Mac's)")
    args = parser.parse_args()
    print(write_splash(args.assets_car.read_bytes(), args.output))
    print("Note: the image is Apple's. Keep SPLASH.BIN local and do not commit it.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
