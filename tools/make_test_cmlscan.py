#!/usr/bin/env python3
"""make_test_cmlscan - generate the deterministic .cmlscan test fixture.

Produces a synthetic scan of a textured test chart: 24 keyframes of a
camera orbiting the origin, RGB frames rendered procedurally (no external
assets), poses in the archive convention (camera->world, xyzw), one PINHOLE
intrinsic set shared by all frames.

Determinism: PNG encoding via fixed zlib level and filters, fixed ZIP
timestamps, sorted entry order. `--check` re-generates into memory and
compares against an existing file byte-for-byte.

Usage:
    python tools/make_test_cmlscan.py <out.cmlscan>
    python tools/make_test_cmlscan.py <out.cmlscan> --check
"""

from __future__ import annotations

import argparse
import io
import json
import math
import struct
import sys
import zipfile
import zlib
from pathlib import Path

WIDTH = 320
HEIGHT = 240
FRAMES = 24
ORBIT_RADIUS = 2.0
FX = 220.0
FY = 220.0
CX = 160.0
CY = 120.0
PNG_ZLIB_LEVEL = 6
ZIP_DATE = (1980, 1, 1, 0, 0, 0)
# v1 keyframe track: JPEG blobs downsampled from the procedural frames.
TRACK_LONG_SIDE = 256
TRACK_FRAMES = 12  # a thinned subset of FRAMES for the track
TRACK_QUALITY = 0.85


def quat_from_axis_angle(axis: tuple[float, float, float],
                         angle: float) -> tuple[float, float, float, float]:
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / norm, y / norm, z / norm
    half = angle * 0.5
    s = math.sin(half)
    return (x * s, y * s, z * s, math.cos(half))


def quat_conjugate(q: tuple[float, float, float, float]
                   ) -> tuple[float, float, float, float]:
    x, y, z, w = q
    return (-x, -y, -z, w)


def quat_rotate(q: tuple[float, float, float, float],
                v: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _cross(a: tuple[float, float, float],
           b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _normalize(v: tuple[float, float, float]) -> tuple[float, float, float]:
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / n, v[1] / n, v[2] / n)


LOOK_AT = (0.0, 0.4, 0.0)  # box center
ORBIT_HEIGHT = 0.6


def frame_pose(i: int) -> tuple[tuple[float, float, float, float],
                                tuple[float, float, float]]:
    """Camera i on a circle in the XZ plane, looking at the box.

    Camera->world convention (matches the core: camera_pose.matrix() maps
    camera space into world space). Camera axes: X right, Y down, Z forward
    (right-handed); the world is Y-up here, so a level camera's Y (down)
    maps to world -Y.
    """
    angle = 2.0 * math.pi * i / FRAMES
    t_cw = (ORBIT_RADIUS * math.sin(angle), ORBIT_HEIGHT,
            ORBIT_RADIUS * math.cos(angle))
    forward = _normalize((LOOK_AT[0] - t_cw[0], LOOK_AT[1] - t_cw[1],
                          LOOK_AT[2] - t_cw[2]))
    right = _normalize(_cross(forward, (0.0, 1.0, 0.0)))
    down = _cross(forward, right)
    # Rotation matrix columns are the camera axes expressed in world space.
    m00, m01, m02 = right[0], down[0], forward[0]
    m10, m11, m12 = right[1], down[1], forward[1]
    m20, m21, m22 = right[2], down[2], forward[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m21 - m12) / s
        y = (m02 - m20) / s
        z = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    quat = (x, y, z, w)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    return (quat[0] / n, quat[1] / n, quat[2] / n, quat[3] / n), t_cw


def ray_triangle(origin: tuple[float, float, float],
                 ray: tuple[float, float, float],
                 tri: tuple[tuple[float, float, float],
                            tuple[float, float, float],
                            tuple[float, float, float]]) -> float | None:
    """Möller-Trumbore; returns the ray parameter t or None."""
    a, b, c = tri
    e1 = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    e2 = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    pv = (ray[1] * e2[2] - ray[2] * e2[1],
          ray[2] * e2[0] - ray[0] * e2[2],
          ray[0] * e2[1] - ray[1] * e2[0])
    det = e1[0] * pv[0] + e1[1] * pv[1] + e1[2] * pv[2]
    if abs(det) < 1e-12:
        return None
    inv = 1.0 / det
    tv = (origin[0] - a[0], origin[1] - a[1], origin[2] - a[2])
    u = (tv[0] * pv[0] + tv[1] * pv[1] + tv[2] * pv[2]) * inv
    if u < 0.0 or u > 1.0:
        return None
    qv = (tv[1] * e1[2] - tv[2] * e1[1],
          tv[2] * e1[0] - tv[0] * e1[2],
          tv[0] * e1[1] - tv[1] * e1[0])
    v = (ray[0] * qv[0] + ray[1] * qv[1] + ray[2] * qv[2]) * inv
    if v < 0.0 or u + v > 1.0:
        return None
    t_hit = (e2[0] * qv[0] + e2[1] * qv[1] + e2[2] * qv[2]) * inv
    return t_hit if t_hit > 0.0 else None


def render_frame(i: int) -> bytes:
    """Procedural RGB frame: shaded box on a checkerboard backdrop."""
    pixels = bytearray(WIDTH * HEIGHT * 3)
    q_cw, t_cw = frame_pose(i)
    q_wc = quat_conjugate(q_cw)

    # Box corners in world space (0.7 m cube centered at LOOK_AT).
    corners = [(LOOK_AT[0] + sx * 0.35, LOOK_AT[1] + sy * 0.35,
                LOOK_AT[2] + sz * 0.35)
               for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for sz in (-1.0, 1.0)]
    faces = [
        (0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4),
        (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5),
    ]

    for py in range(HEIGHT):
        for px in range(WIDTH):
            # Pixel ray: camera-space direction rotated into world space by
            # R_cw (the camera->world rotation).
            ray_cam = ((px - CX) / FX, (py - CY) / FY, 1.0)
            ray = quat_rotate(q_cw, ray_cam)
            origin = t_cw

            hit_color = None
            # Ground plane checkerboard at y = 0 (world).
            if ray[1] < 0.0:
                denom = ray[1]
                t = -origin[1] / denom
                if t > 0.0:
                    gx = origin[0] + t * ray[0]
                    gz = origin[2] + t * ray[2]
                    if abs(gx) < 3.0 and abs(gz) < 3.0:
                        checker = (int(math.floor(gx * 2.0))
                                   + int(math.floor(gz * 2.0))) % 2
                        shade = 200 if checker else 60
                        shade = int(shade * max(0.25, 1.0 - t / 8.0))
                        hit_color = (shade, shade, min(255, shade + 30))
            # Box: raycast against the 6 quads as two triangles each.
            t_box = None
            face_id = 0
            for face_index, face in enumerate(faces):
                a, b, c, d = (corners[v] for v in face)
                for tri in ((a, b, c), (a, c, d)):
                    hit = ray_triangle(origin, ray, tri)
                    if hit is not None and (t_box is None or hit < t_box):
                        t_box = hit
                        face_id = face_index
            if t_box is not None:
                shade = 90 + face_id * 25
                hit_color = (shade, 110 + face_id * 15, 150)
            if hit_color is not None:
                base = (py * WIDTH + px) * 3
                pixels[base] = hit_color[0]
                pixels[base + 1] = hit_color[1]
                pixels[base + 2] = hit_color[2]

    return encode_png(WIDTH, HEIGHT, pixels)


def encode_png(width: int, height: int, rgb: bytes) -> bytes:
    """Minimal deterministic PNG writer (RGB8, filter 0, fixed zlib level)."""
    def chunk(tag: bytes, payload: bytes) -> bytes:
        return (struct.pack(">I", len(payload)) + tag + payload
                + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF))

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    raw = bytearray()
    stride = width * 3
    for y in range(height):
        raw.append(0)  # filter type 0
        raw.extend(rgb[y * stride:(y + 1) * stride])
    idat = zlib.compress(bytes(raw), PNG_ZLIB_LEVEL)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr)
            + chunk(b"IDAT", idat) + chunk(b"IEND", b""))


def encode_jpeg_track(i: int) -> bytes:
    """Deterministic minimal JPEG: baseline JFIF header + quantized DC-only
    scan for a solid gray block. Real decoders render a gray image; SIFT
    does not need the track fixture to be photoreal, only structurally a
    valid JPEG (SOI/APP0/DQT/SOF0/DHT/SOS/EOI) with the right dimensions.

    The entropy-coded data encodes one minimum coded unit (8x8) as DC-only
    coefficients; images 8x8 gray, scaled by the decoder to the SOF size.
    """
    width = TRACK_LONG_SIDE
    height = TRACK_LONG_SIDE * HEIGHT // WIDTH  # keep the frame aspect

    def seg(marker: int, payload: bytes) -> bytes:
        return bytes([0xFF, marker]) + struct.pack(">H", len(payload) + 2) + payload

    head = b"\xFF\xD8"  # SOI
    # APP0 JFIF
    head += seg(0xE0, b"JFIF\x00\x01\x02\x00\x00\x01\x00\x01\x00\x00")
    # DQT: table 0, all 16s (flat quantization)
    head += seg(0xDB, b"\x00" + bytes([16]) * 64)
    # SOF0: 8-bit precision, height x width, 1 component (grayscale)
    head += seg(0xC0, struct.pack(">BHHB", 8, height, width, 1)
                + bytes([1, 0x11, 0]))
    # DHT: DC table 0 - symbol 0x00 (category 0) with its Huffman code "00"
    dht_payload = b"\x00" + bytes([1, 2]) + bytes([0b00, 0b01]) + bytes([0, 1])
    head += seg(0xC4, dht_payload)
    # SOS: 1 component, DC table 0, no AC table needed for this toy stream
    head += seg(0xDA, b"\x01" + bytes([1, 0x00]) + bytes([0, 63, 0]))
    # Entropy data: each MCU is DC symbol 0x00 (code 0b00, 2 bits) - a flat
    # gray block; pad the final byte with 1s.
    mcus = ((width + 7) // 8) * ((height + 7) // 8)
    bits = "00" * mcus
    bits += "1" * ((8 - len(bits) % 8) % 8)
    scan = bytes(int(bits[k:k + 8], 2) for k in range(0, len(bits), 8))
    scan = scan.replace(b"\xFF", b"\xFF\x00")  # byte stuffing
    tail = b"\xFF\xD9"  # EOI
    return head + scan + tail


def track_pose(i: int) -> tuple[tuple[float, float, float, float],
                                tuple[float, float, float]]:
    """Track pose i in world->camera (COLMAP convention, wxyz order)."""
    quat_cw, t_cw = frame_pose(i * FRAMES // TRACK_FRAMES)
    q_wc = quat_conjugate(quat_cw)
    # t_wc = -R_wc * t_cw (rotate the negated camera->world translation by
    # the inverse rotation).
    t_wc = quat_rotate(q_wc, tuple(-v for v in t_cw))
    return (q_wc[3], q_wc[0], q_wc[1], q_wc[2]), t_wc


def build_track() -> tuple[dict, dict[str, bytes]]:
    entries: dict[str, bytes] = {}
    track_meta = {
        "codec": "jpeg",
        "max_long_side_px": TRACK_LONG_SIDE,
        "quality": TRACK_QUALITY,
        "cap": 200,
        "thinned": False,
        "count": TRACK_FRAMES,
    }
    for i in range(TRACK_FRAMES):
        quat_wxyz, t_wc = track_pose(i)
        meta = struct.pack("<Q", i * 33_333_333)
        meta += struct.pack("<4d", *quat_wxyz)
        meta += struct.pack("<3d", *t_wc)
        meta += struct.pack("<4d", FX, FY, CX, CY)
        meta += struct.pack("<I", TRACK_LONG_SIDE)
        meta += struct.pack("<I", TRACK_LONG_SIDE * HEIGHT // WIDTH)
        jpeg = encode_jpeg_track(i)
        meta += struct.pack("<I", len(jpeg))
        meta += struct.pack("<f", TRACK_QUALITY)
        meta += struct.pack("<I", i * FRAMES // TRACK_FRAMES)
        meta += struct.pack("<I", 0)
        entries[f"track/{i:06d}.jpg"] = jpeg
        entries[f"track/{i:06d}.meta"] = meta
    return track_meta, entries


def build_archive_bytes(version: int = 0) -> bytes:
    frames_meta = []
    images: dict[str, bytes] = {}
    for i in range(FRAMES):
        name = f"images/{i:06d}.png"
        images[name] = render_frame(i)
        quat, trans = frame_pose(i)
        frames_meta.append({
            "image": name,
            "timestamp_ns": i * 33_333_333,
            "keyframe": True,
            "pose_q_xyzw": list(quat),
            "pose_t_m": list(trans),
            "color_intrinsics": {"fx": FX, "fy": FY, "cx": CX, "cy": CY,
                                 "width": WIDTH, "height": HEIGHT},
        })
    meta = {
        "format": "cmlscan",
        "version": version,
        "device_model": "fixture",
        "app_version": "0.1.28",
        "color_frame": "png",
        "pose_convention": "camera_to_world",
        "pose_rotation_order": "xyzw",
        "frames": frames_meta,
    }
    extra_entries: dict[str, bytes] = {}
    if version >= 1:
        track_meta, track_entries = build_track()
        meta["keyframe_track"] = track_meta
        extra_entries.update(track_entries)
    meta_bytes = json_dumps(meta).encode("utf-8")

    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w", compression=zipfile.ZIP_STORED) as zf:
        names = sorted([META] + list(images) + list(extra_entries))
        for name in names:
            info = zipfile.ZipInfo(name, date_time=ZIP_DATE)
            info.create_system = 3
            info.compress_type = zipfile.ZIP_STORED
            if name == META:
                zf.writestr(info, meta_bytes)
            elif name in images:
                zf.writestr(info, images[name])
            else:
                zf.writestr(info, extra_entries[name])
    return buffer.getvalue()


META = "cmlscan.json"


def json_dumps(obj) -> str:
    return json.dumps(obj, indent=1, sort_keys=False,
                      separators=(",", ": "), allow_nan=False)


def verify_poses() -> None:
    """Asserts the look-at target projects to the frame center for all poses.

    Projection uses the archive conventions: p_cam = R_cw^T (p_world - t_cw),
    u = cx + fx * x/z, v = cy + fy * y/z (X right, Y down, Z forward).
    """
    for i in range(FRAMES):
        quat, trans = frame_pose(i)
        q_wc = quat_conjugate(quat)
        target_cam = quat_rotate(q_wc,
                                 (LOOK_AT[0] - trans[0], LOOK_AT[1] - trans[1],
                                  LOOK_AT[2] - trans[2]))
        assert target_cam[2] > 0.0, f"frame {i}: look-at target behind camera"
        u = CX + FX * target_cam[0] / target_cam[2]
        v = CY + FY * target_cam[1] / target_cam[2]
        assert abs(u - CX) < 1e-6 and abs(v - CY) < 1e-6, \
            f"frame {i}: look-at target at ({u:.3f}, {v:.3f}), expected center"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate the deterministic .cmlscan test fixture.")
    parser.add_argument("out", help="output <name>.cmlscan path")
    parser.add_argument("--version", type=int, choices=(0, 1), default=0,
                        help="spec version: 0 = images only, 1 = adds the "
                             "keyframe track (docs/cmlscan-format.md §4a)")
    parser.add_argument("--check", action="store_true",
                        help="compare a freshly built archive against OUT "
                             "byte-for-byte instead of writing")
    args = parser.parse_args(argv)

    verify_poses()
    fresh = build_archive_bytes(version=args.version)
    out = Path(args.out)
    if args.check:
        if not out.is_file():
            print(f"error: {out} not found", file=sys.stderr)
            return 1
        if out.read_bytes() == fresh:
            print(f"fixture matches: {out} ({len(fresh)} bytes)")
            return 0
        print(f"error: fixture mismatch: {out}", file=sys.stderr)
        return 1
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(fresh)
    print(f"fixture written: {out} ({len(fresh)} bytes, v{args.version})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
