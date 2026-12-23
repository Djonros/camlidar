#!/usr/bin/env python3
"""cmlscan2colmap - export a .cmlscan archive into a COLMAP dataset.

Reads the .cmlscan v0 container (docs/cmlscan-format.md) and writes:

    <out>/images/NNNNNN.<ext>  keyframe RGB frames, byte-identical copies
    <out>/cameras.txt          ONE PINHOLE camera from the shared intrinsics
    <out>/poses_prior.txt      world->camera pose priors, COLMAP images.txt
                               format (qw-first quaternions, blank 2nd line)
    <out>/sparse-prior/        cameras.txt + images.txt + empty points3D.txt
                               (ready for point_triangulator --input_path)
    <out>/export_summary.txt   counters + prior-ingestion notes

Why Python (not C++): stdlib-only (zipfile/json/math), zero build system
surface for CI, direct reuse of the CDF/pose knowledge as a standalone
spike tool; the core stays C++ and this tool never links it.

Usage:
    python tools/cmlscan2colmap.py <scan.cmlscan> <out_dir>
    python tools/cmlscan2colmap.py --self-test
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import zipfile
from pathlib import Path, PurePosixPath

FORMAT_NAME = "cmlscan"
FORMAT_VERSION = 0
IMAGE_DIR = "images"
META_NAME = "cmlscan.json"
CAMERA_ID = 1
KNOWN_EXTENSIONS = {"png", "jpeg", "jpg"}
POSE_CONVENTION = "camera_to_world"
ROTATION_ORDER = "xyzw"
QUATERNION_NORM_TOLERANCE = 1e-6


class ExportError(Exception):
    """Fatal, user-facing export failure."""


# --- quaternion helpers (pure math, no numpy) -------------------------------


def quat_normalize(q: tuple[float, float, float, float]
                   ) -> tuple[float, float, float, float]:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    return (x / n, y / n, z / n, w / n)


def quat_conjugate(q: tuple[float, float, float, float]
                   ) -> tuple[float, float, float, float]:
    x, y, z, w = q
    return (-x, -y, -z, w)


def quat_rotate(q: tuple[float, float, float, float],
                v: tuple[float, float, float]) -> tuple[float, float, float]:
    """Rotate v by unit quaternion q (Hamilton product v' = q * v * q*)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 * (q_vec x v)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    # v' = v + w*t + q_vec x t
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def quat_norm_error(q: tuple[float, float, float, float]) -> float:
    x, y, z, w = q
    return abs(math.sqrt(x * x + y * y + z * z + w * w) - 1.0)


# --- archive validation -----------------------------------------------------


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ExportError(message)


def load_archive(scan_path: Path) -> tuple[dict, dict[str, bytes]]:
    """Reads and validates the container; returns (meta, {name: bytes})."""
    _require(scan_path.is_file(), f"scan file not found: {scan_path}")
    with zipfile.ZipFile(scan_path, "r") as zf:
        infos = zf.infolist()
        _require(infos, "archive is empty")
        try:
            meta_bytes = zf.read(META_NAME)
        except KeyError:
            raise ExportError(f"missing {META_NAME} at the archive root") from None
        try:
            meta = json.loads(meta_bytes.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ExportError(f"{META_NAME} is not valid UTF-8 JSON: {exc}") from None

        _require(meta.get("format") == FORMAT_NAME,
                 f'bad "format": expected "{FORMAT_NAME}"')
        _require(meta.get("version") == FORMAT_VERSION,
                 f'unsupported "version": {meta.get("version")!r} '
                 f"(expected {FORMAT_VERSION})")
        _require(meta.get("pose_convention") == POSE_CONVENTION,
                 f'unsupported "pose_convention": {meta.get("pose_convention")!r}')
        _require(meta.get("rotation_order", meta.get("pose_rotation_order"))
                 == ROTATION_ORDER,
                 f'unsupported "pose_rotation_order": '
                 f'{meta.get("pose_rotation_order")!r}')
        color_frame = meta.get("color_frame")
        _require(color_frame in ("png", "jpeg"),
                 f'unsupported "color_frame": {color_frame!r}')

        frames = meta.get("frames")
        _require(isinstance(frames, list) and len(frames) >= 1,
                 '"frames" must be a non-empty list')

        payloads: dict[str, bytes] = {}
        names = set()
        for info in infos:
            pure = PurePosixPath(info.filename)
            if info.filename == META_NAME:
                continue
            _require(len(pure.parts) == 2 and pure.parts[0] == IMAGE_DIR,
                     f"unexpected entry outside {IMAGE_DIR}/: {info.filename!r}")
            _require(info.filename not in names,
                     f"duplicate archive entry: {info.filename!r}")
            names.add(info.filename)
            data = zf.read(info.filename)
            _require(len(data) > 0, f"empty archive entry: {info.filename!r}")
            payloads[info.filename] = data

        return meta, payloads


def select_keyframes(meta: dict, payloads: dict[str, bytes]) -> list[dict]:
    """Validates per-frame records; returns keyframes in capture order."""
    frames = meta["frames"]
    color_ext = {"png": "png", "jpeg": "jpeg"}[meta["color_frame"]]
    allowed_exts = {"png", "jpeg", "jpg"}
    keyframes: list[dict] = []
    last_ts = None
    for index, frame in enumerate(frames):
        _require(isinstance(frame, dict), f"frame #{index} is not an object")
        name = frame.get("image")
        _require(isinstance(name, str) and name.startswith(IMAGE_DIR + "/"),
                 f'frame #{index}: bad "image" path: {name!r}')
        rel = name[len(IMAGE_DIR) + 1:]
        _require("/" not in rel and "\\" not in rel and rel not in ("", ".", ".."),
                 f'frame #{index}: unsafe image path: {name!r}')
        stem, _, ext = rel.rpartition(".")
        _require(ext.lower() in allowed_exts and stem != "",
                 f'frame #{index}: unsupported image extension: {name!r}')
        _require(stem.isdigit() and len(stem) == 6,
                 f'frame #{index}: image name must be NNNNNN.<ext>: {name!r}')
        _require(int(stem) == index,
                 f"frame #{index}: image index must match order: {name!r}")
        _require(ext.lower() == color_ext or (ext.lower() == "jpg"
                 and color_ext == "jpeg"),
                 f"frame #{index}: extension disagrees with color_frame: {name!r}")
        _require(name in payloads, f"frame #{index}: {name} missing from archive")

        ts = frame.get("timestamp_ns")
        _require(isinstance(ts, int) and ts >= 0,
                 f"frame #{index}: bad timestamp_ns: {ts!r}")
        if last_ts is not None:
            _require(ts >= last_ts,
                     f"frame #{index}: timestamp_ns must be non-decreasing")
        last_ts = ts

        if frame.get("keyframe", True) is not True:
            continue  # v0 stores keyframes only; skip non-keyframes (v1 hook)

        quat = frame.get("pose_q_xyzw")
        _require(_is_number_list(quat, 4),
                 f"frame #{index}: pose_q_xyzw must be 4 numbers")
        quat_t = tuple(float(v) for v in quat)  # type: ignore[arg-type]
        _require(quat_norm_error(quat_t) <= QUATERNION_NORM_TOLERANCE,
                 f"frame #{index}: pose_q_xyzw is not a unit quaternion")

        trans = frame.get("pose_t_m")
        _require(_is_number_list(trans, 3),
                 f"frame #{index}: pose_t_m must be 3 numbers")

        intr = frame.get("color_intrinsics")
        _require(isinstance(intr, dict), f"frame #{index}: missing color_intrinsics")
        for key in ("fx", "fy", "cx", "cy", "width", "height"):
            _require(key in intr, f"frame #{index}: color_intrinsics.{key} missing")
        _require(float(intr["fx"]) > 0.0 and float(intr["fy"]) > 0.0,
                 f"frame #{index}: focal lengths must be positive")
        _require(int(intr["width"]) > 0 and int(intr["height"]) > 0,
                 f"frame #{index}: intrinsics size must be positive")

        keyframes.append({
            "index": index,
            "image": name,
            "rel": rel,
            "quat": quat_t,
            "trans": tuple(float(v) for v in trans),  # type: ignore[arg-type]
            "intr": intr,
            "bytes": payloads[name],
        })

    _require(len(keyframes) >= 2,
             "fewer than 2 keyframes: COLMAP has nothing to work with")

    first = keyframes[0]["intr"]
    for kf in keyframes[1:]:
        _require(_intrinsics_equal(first, kf["intr"]),
                 "color_intrinsics differ across keyframes: one camera per "
                 "device is required by the v0 export")
    return keyframes


def _is_number_list(value: object, length: int) -> bool:
    return (isinstance(value, list) and len(value) == length
            and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                    and math.isfinite(float(v)) for v in value))


def _intrinsics_equal(a: dict, b: dict) -> bool:
    return all(a[k] == b[k] for k in ("fx", "fy", "cx", "cy", "width", "height"))


# --- COLMAP writers ---------------------------------------------------------


def cam_to_world_to_world_to_cam(
        quat_cw: tuple[float, float, float, float],
        t_cw: tuple[float, float, float]
        ) -> tuple[tuple[float, float, float, float], tuple[float, float, float]]:
    """Converts the archive pose (camera->world) to COLMAP world->camera.

    R_wc = R_cw^T, t_wc = -R_cw^T * t_cw. With unit quaternions R^T is the
    conjugate; the inverse rotation applies as the conjugate product.
    """
    quat_wc = quat_conjugate(quat_normalize(quat_cw))
    t_wc = quat_rotate(quat_wc, tuple(-v for v in t_cw))
    return quat_wc, t_wc


def write_cameras_txt(path: Path, intr: dict) -> None:
    # Model PINHOLE: fx fy cx cy (no distortion parameters).
    line = (f"{CAMERA_ID} PINHOLE {int(intr['width'])} {int(intr['height'])} "
            f"{float(intr['fx']):.10g} {float(intr['fy']):.10g} "
            f"{float(intr['cx']):.10g} {float(intr['cy']):.10g}\n")
    path.write_text("# Camera list with one image every line.\n" + line,
                    encoding="utf-8")


def format_images_txt(image_id: int, quat_wc, t_wc, camera_id: int,
                      name: str) -> str:
    qw, qx, qy, qz = quat_wc
    tx, ty, tz = t_wc
    return (f"{image_id} {qw:.10g} {qx:.10g} {qy:.10g} {qz:.10g} "
            f"{tx:.10g} {ty:.10g} {tz:.10g} {camera_id} {name}\n\n")


def write_poses_prior(path: Path, keyframes: list[dict]) -> None:
    chunks = ["# Pose priors in COLMAP images.txt format (world->camera, "
              "qw-first).\n# Second line of every record is intentionally "
              "empty (no 2D points yet).\n"]
    for image_id, kf in enumerate(keyframes, start=1):
        quat_wc, t_wc = cam_to_world_to_world_to_cam(kf["quat"], kf["trans"])
        chunks.append(format_images_txt(image_id, quat_wc, t_wc, CAMERA_ID,
                                        kf["rel"]))
    path.write_text("".join(chunks), encoding="utf-8")


def write_sparse_prior(out_dir: Path, intr: dict, keyframes: list[dict]) -> Path:
    sparse = out_dir / "sparse-prior"
    sparse.mkdir(parents=True, exist_ok=True)
    write_cameras_txt(sparse / "cameras.txt", intr)
    chunks = []
    for image_id, kf in enumerate(keyframes, start=1):
        quat_wc, t_wc = cam_to_world_to_world_to_cam(kf["quat"], kf["trans"])
        chunks.append(format_images_txt(image_id, quat_wc, t_wc, CAMERA_ID,
                                        kf["rel"]))
    (sparse / "images.txt").write_text("".join(chunks), encoding="utf-8")
    (sparse / "points3D.txt").write_text(
        "# 3D point list with one line per point (empty: nothing triangulated "
        "yet).\n", encoding="utf-8")
    return sparse


def write_summary(path: Path, scan_path: Path, keyframes: list[dict],
                  skipped: int, intr: dict) -> None:
    total_bytes = sum(len(kf["bytes"]) for kf in keyframes)
    lines = [
        f"scan: {scan_path.name}",
        f"frames in archive: {len(keyframes) + skipped}",
        f"keyframes exported: {len(keyframes)}",
        f"non-keyframes skipped: {skipped}",
        f"camera: 1 PINHOLE {int(intr['width'])}x{int(intr['height'])} "
        f"fx={float(intr['fx']):.6g} fy={float(intr['fy']):.6g} "
        f"cx={float(intr['cx']):.6g} cy={float(intr['cy']):.6g}",
        f"image bytes copied: {total_bytes} (no re-encode)",
        "pose priors: poses_prior.txt is in COLMAP images.txt format "
        "(world->camera, qw-first). COLMAP CLI has no direct prior "
        "ingestion; use point_triangulator with sparse-prior/ as "
        "--input_path, or mapper with --Mapper.fix_existing_images 1 "
        "(COLMAP 3.8+).",
    ]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


# --- export -----------------------------------------------------------------


def export(scan_path: Path, out_dir: Path) -> dict:
    meta, payloads = load_archive(scan_path)
    keyframes = select_keyframes(meta, payloads)
    skipped = len(meta["frames"]) - len(keyframes)
    intr = keyframes[0]["intr"]

    images_dir = out_dir / IMAGE_DIR
    images_dir.mkdir(parents=True, exist_ok=True)

    ext_by_frame = {"png": "png", "jpeg": "jpeg"}[meta["color_frame"]]
    written = 0
    for position, kf in enumerate(keyframes):
        target = images_dir / f"{position:06d}.{ext_by_frame}"
        # Byte-identical copy: the archive bytes were stored uncompressed
        # and are written out without any decode/encode step.
        target.write_bytes(kf["bytes"])
        written += 1

    write_cameras_txt(out_dir / "cameras.txt", intr)
    write_poses_prior(out_dir / "poses_prior.txt", keyframes)
    sparse = write_sparse_prior(out_dir, intr, keyframes)
    write_summary(out_dir / "export_summary.txt", scan_path, keyframes,
                  skipped, intr)

    return {
        "keyframes": written,
        "skipped": skipped,
        "camera": f"PINHOLE {int(intr['width'])}x{int(intr['height'])}",
        "sparse": str(sparse),
    }


# --- self test ---------------------------------------------------------------


def self_test() -> int:
    """Unit checks for the pure math and formatting paths."""
    failures = 0

    def check(name: str, ok: bool) -> None:
        nonlocal failures
        print(f"[{'ok' if ok else 'FAIL'}] {name}")
        failures += 0 if ok else 1

    # Identity pose must survive the round trip unchanged.
    q_wc, t_wc = cam_to_world_to_world_to_cam((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    check("identity pose round trip",
          q_wc == (0.0, 0.0, 0.0, 1.0) and t_wc == (0.0, 0.0, 0.0))

    # Pure translation camera->world (camera at +Z, looking at origin):
    # world->camera translation must be -t_cw rotated into camera axes.
    q_cw = (0.0, 0.0, 0.0, 1.0)
    t_cw = (0.0, 0.0, 2.0)
    q_wc, t_wc = cam_to_world_to_world_to_cam(q_cw, t_cw)
    check("translation inversion", q_wc == (0.0, 0.0, 0.0, 1.0)
          and all(abs(a - b) < 1e-12 for a, b in zip(t_wc, (0.0, 0.0, -2.0))))

    # 90-degree rotation about Z: camera->world maps x->y. The inverse must
    # map y->-x; verify against an analytic quaternion.
    half_sqrt = math.sqrt(0.5)
    q_cw = (0.0, 0.0, half_sqrt, half_sqrt)  # +90 deg about Z
    q_wc, _ = cam_to_world_to_world_to_cam(q_cw, (0.0, 0.0, 0.0))
    rotated = quat_rotate(q_wc, (1.0, 0.0, 0.0))
    check("rotation inverse maps x->-y",
          abs(rotated[0]) < 1e-12 and abs(rotated[1] - (-1.0)) < 1e-12)

    # Composed transform: applying cw then wc is identity.
    q_cw = (0.1, 0.2, 0.3, 0.9)
    t_cw = (1.0, -2.0, 3.0)
    q_wc, t_wc = cam_to_world_to_world_to_cam(q_cw, t_cw)
    q_cw_n = quat_normalize(q_cw)
    world = quat_rotate(q_cw_n, (0.5, -0.25, 4.0))
    world = tuple(w + t for w, t in zip(world, t_cw))
    camera = quat_rotate(q_wc, world)
    camera = tuple(c + t for c, t in zip(camera, t_wc))
    check("cw then wc composes to identity",
          all(abs(a - b) < 1e-9 for a, b in zip(camera, (0.5, -0.25, 4.0))))

    # Non-unit quaternion must be rejected at validation level.
    check("non-unit quaternion detected",
          quat_norm_error((0.0, 0.0, 0.0, 1.5)) > QUATERNION_NORM_TOLERANCE)

    # images.txt record shape: qw-first, blank second line.
    record = format_images_txt(1, (1.0, 0.0, 0.0, 0.0), (0.1, 0.2, 0.3),
                               CAMERA_ID, "000000.png")
    lines = record.split("\n")
    check("images.txt record shape",
          lines[0].split()[0] == "1" and lines[0].split()[-1] == "000000.png"
          and lines[0].split()[1] == "1"  # qw-first, %.10g drops trailing zeros
          and lines[1] == "" and lines[2] == "")

    return 1 if failures else 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Export a .cmlscan archive into a COLMAP dataset.")
    parser.add_argument("scan", nargs="?", help="path to <scan>.cmlscan")
    parser.add_argument("out", nargs="?", help="output dataset directory")
    parser.add_argument("--self-test", action="store_true",
                        help="run built-in unit checks and exit")
    args = parser.parse_args(argv)

    if args.self_test:
        return self_test()

    if not args.scan or not args.out:
        parser.error("both <scan.cmlscan> and <out_dir> are required "
                     "(or use --self-test)")

    try:
        summary = export(Path(args.scan), Path(args.out))
    except ExportError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    print(f"exported {summary['keyframes']} keyframes "
          f"({summary['skipped']} skipped) as {summary['camera']} -> "
          f"{args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
