#!/usr/bin/env python3
"""cmlscan2colmap - export a .cmlscan archive into a COLMAP dataset.

Reads the .cmlscan container (docs/cmlscan-format.md; v0 images/ or the
v1 keyframe track track/) and writes:

    <out>/images/NNNNNN.<ext>  keyframe RGB frames, byte-identical copies
    <out>/cameras.txt          ONE PINHOLE camera from the shared intrinsics
    <out>/poses_prior.txt      world->camera pose priors, COLMAP images.txt
                               format (qw-first quaternions, blank 2nd line)
    <out>/sparse-prior/        cameras.txt + images.txt + empty points3D.txt
                               (ready for point_triangulator --input_path)
    <out>/export_summary.txt   counters + prior-ingestion notes

Two pipelines (spike/run_colmap.ps1 dispatch):
    sfm     (default) plain SfM: feature_extractor -> sequential_matcher
            -> mapper. Works on v0 scans (no track) and v1 alike.
    priors  v1 scans with a keyframe track: SIFT on keyframe images,
            guided matching (camera centers < 15 m apart OR view-axis
            angle < 20 deg), geometric verification, then
            point_triangulator with the poses FIXED from the priors.
            Reports registered share, mean reprojection, and the Sim(3)
            Umeyama scale of the SfM result vs the priors (report only).

Why Python (not C++): stdlib-only (zipfile/json/math), zero build system
surface for CI, direct reuse of the CDF/pose knowledge as a standalone
spike tool; the core stays C++ and this tool never links it.

Usage:
    python tools/cmlscan2colmap.py <scan.cmlscan> <out_dir> [--pipeline=sfm|priors]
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
FORMAT_VERSION = 0          # minimum supported archive version
FORMAT_VERSION_V1 = 1       # adds the keyframe track (docs §4a)
IMAGE_DIR = "images"
TRACK_DIR = "track"
DEPTH_DIR = "depth"         # raw CDF3 depth frames (docs §4b), not exported
META_NAME = "cmlscan.json"
CAMERA_ID = 1
KNOWN_EXTENSIONS = {"png", "jpeg", "jpg"}
POSE_CONVENTION = "camera_to_world"
ROTATION_ORDER = "xyzw"
QUATERNION_NORM_TOLERANCE = 1e-6
KEYFRAME_META_BYTES = 120
INTRINSICS_DRIFT_TOLERANCE = 0.05  # share of the image width
# Guided-matching pair gates (docs §6, priors pipeline): meters / radians.
PRIOR_PAIR_MAX_CENTER_DIST_M = 0.15
PRIOR_PAIR_MAX_AXIS_ANGLE_RAD = math.radians(20.0)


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
    """Reads and validates the container; returns (meta, {name: bytes}).

    v1 compatibility rule (docs §4a): entries under track/ are always
    returned so the v1 path can use them; v0-only consumers filter them
    out via select_keyframes (which only walks meta["frames"]).
    """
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
        version = meta.get("version")
        _require(version in (FORMAT_VERSION, FORMAT_VERSION_V1),
                 f'unsupported "version": {version!r} '
                 f"(supported: {FORMAT_VERSION}, {FORMAT_VERSION_V1})")
        _require(meta.get("pose_convention") == POSE_CONVENTION,
                 f'unsupported "pose_convention": {meta.get("pose_convention")!r}')
        _require(meta.get("rotation_order", meta.get("pose_rotation_order"))
                 == ROTATION_ORDER,
                 f'unsupported "pose_rotation_order": '
                 f'{meta.get("pose_rotation_order")!r}')
        color_frame = meta.get("color_frame")
        _require(color_frame in ("png", "jpeg"),
                 f'unsupported "color_frame": {color_frame!r}')

        track = meta.get("keyframe_track")
        if version >= FORMAT_VERSION_V1:
            _require(isinstance(track, dict),
                     'v1 archive requires "keyframe_track" metadata')
            _require(track.get("codec") == "jpeg",
                     f'unsupported keyframe track codec: {track.get("codec")!r}')
            _require(isinstance(track.get("count"), int),
                     '"keyframe_track.count" must be an integer')

        frames = meta.get("frames")
        _require(isinstance(frames, list) and len(frames) >= 1,
                 '"frames" must be a non-empty list')

        payloads: dict[str, bytes] = {}
        names = set()
        for info in infos:
            pure = PurePosixPath(info.filename)
            if info.filename == META_NAME:
                continue
            prefix = pure.parts[0] if len(pure.parts) > 1 else ""
            _require(prefix in (IMAGE_DIR, TRACK_DIR, DEPTH_DIR),
                     f"unexpected entry outside {IMAGE_DIR}/, {TRACK_DIR}/ "
                     f"and {DEPTH_DIR}/: "
                     f"{info.filename!r}")
            _require(len(pure.parts) == 2,
                     f"unexpected nested entry: {info.filename!r}")
            _require(info.filename not in names,
                     f"duplicate archive entry: {info.filename!r}")
            names.add(info.filename)
            if prefix == DEPTH_DIR:
                continue  # diagnostics only: COLMAP has no use for them
            data = zf.read(info.filename)
            _require(len(data) > 0, f"empty archive entry: {info.filename!r}")
            payloads[info.filename] = data

        if version >= FORMAT_VERSION_V1:
            # The track is a subset of the capture stream: keyframe gating
            # (1 deg / 1 cm) admits a subset, the cap may thin it further.
            _require(2 <= track.get("count", 0) <= len(frames),
                     '"keyframe_track.count" must be within [2, len(frames)]')
            for i in range(track.get("count", 0)):
                for suffix in (".jpg", ".meta"):
                    name = f"{TRACK_DIR}/{i:06d}{suffix}"
                    _require(name in payloads,
                             f"v1 track entry missing: {name}")

        return meta, payloads


def parse_keyframe_meta(data: bytes, index: int) -> dict:
    """Parses one 120-byte track/*.meta record (docs §4a layout)."""
    _require(len(data) == KEYFRAME_META_BYTES,
             f"track meta #{index}: expected {KEYFRAME_META_BYTES} bytes, "
             f"got {len(data)}")
    import struct as _struct
    (ts,) = _struct.unpack_from("<Q", data, 0)
    quat_wxyz = _struct.unpack_from("<4d", data, 8)
    trans = _struct.unpack_from("<3d", data, 40)
    fx, fy, cx, cy = _struct.unpack_from("<4d", data, 64)
    (width,) = _struct.unpack_from("<I", data, 96)
    (height,) = _struct.unpack_from("<I", data, 100)
    (jpeg_size,) = _struct.unpack_from("<I", data, 104)
    (quality,) = _struct.unpack_from("<f", data, 108)
    (stream_index,) = _struct.unpack_from("<I", data, 112)

    _require(fx > 0.0 and fy > 0.0 and width > 0 and height > 0,
             f"track meta #{index}: bad intrinsics/size")
    _require(0.0 <= quality <= 1.0, f"track meta #{index}: quality out of range")
    norm = math.sqrt(sum(q * q for q in quat_wxyz))
    _require(abs(norm - 1.0) <= QUATERNION_NORM_TOLERANCE,
             f"track meta #{index}: quaternion is not unit ({norm})")
    return {
        "timestamp_ns": ts,
        # meta stores world->camera (qw-first) ready for COLMAP; the JSON
        # poses stay camera->world (spec §4). Track records carry both.
        "quat_wxyz_w2c": list(quat_wxyz),
        "trans_w2c": list(trans),
        "fx": fx, "fy": fy, "cx": cx, "cy": cy,
        "width": width, "height": height,
        "jpeg_size": jpeg_size, "quality": quality,
        "stream_index": stream_index,
    }


def load_keyframe_track(meta: dict, payloads: dict[str, bytes]) -> list[dict]:
    """Reads the v1 track: pairs track/NNNNNN.meta with track/NNNNNN.jpg."""
    track = meta["keyframe_track"]
    count = track["count"]
    records: list[dict] = []
    for i in range(count):
        parsed = parse_keyframe_meta(payloads[f"{TRACK_DIR}/{i:06d}.meta"], i)
        blob = payloads[f"{TRACK_DIR}/{i:06d}.jpg"]
        _require(len(blob) == parsed["jpeg_size"],
                 f"track #{i}: jpeg size {len(blob)} != meta {parsed['jpeg_size']}")
        parsed["bytes"] = blob
        records.append(parsed)
    first = records[0]
    for r in records[1:]:
        _require(r["width"] == first["width"] and r["height"] == first["height"],
                 "keyframe track image sizes differ across records")
    # Autofocus shifts the focal length slightly from frame to frame. COLMAP
    # gets one shared camera: use the median, reject only real mismatches.
    shared = {}
    for key in ("fx", "fy", "cx", "cy"):
        values = sorted(r[key] for r in records)
        shared[key] = values[len(values) // 2]
        limit = INTRINSICS_DRIFT_TOLERANCE * first["width"]
        _require(all(abs(v - shared[key]) <= limit for v in values),
                 "keyframe track intrinsics differ across records")
    for r in records:
        r.update(shared)
    return records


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
    # quat_wc comes from cam_to_world_to_world_to_cam in (x, y, z, w) order.
    qx, qy, qz, qw = quat_wc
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
    # COLMAP 4.2.1 model loader requires the full rig-schema set
    # (frames.txt + rigs.txt): a txt model without them crashes
    # IncrementalPipeline silently (exit 0xC0000409-class).
    rig_lines = [
        "# Rig list with one line of data per rig:",
        "#   RIG_ID, NUM_SENSORS, REF_SENSOR_TYPE, REF_SENSOR_ID, "
        "SENSORS[] as (SENSOR_TYPE, SENSOR_ID, HAS_POSE, [QW, QX, QY, QZ, "
        "TX, TY, TZ])",
        "# Number of rigs: 1",
        "1 1 CAMERA 1",
    ]
    (sparse / "rigs.txt").write_text("\n".join(rig_lines) + "\n",
                                     encoding="utf-8")
    frame_lines = [
        "# Frame list with one line of data per frame:",
        "#   FRAME_ID, RIG_ID, RIG_FROM_WORLD[QW, QX, QY, QZ, TX, TY, TZ], "
        "NUM_DATA_IDS, DATA_IDS[] as (SENSOR_TYPE, SENSOR_ID, DATA_ID)",
        f"# Number of frames: {len(keyframes)}",
    ]
    for image_id, kf in enumerate(keyframes, start=1):
        quat_wc, t_wc = cam_to_world_to_world_to_cam(kf["quat"], kf["trans"])
        chunks.append(format_images_txt(image_id, quat_wc, t_wc, CAMERA_ID,
                                        kf["rel"]))
        qwc_str = " ".join(f"{v:.16g}" for v in (quat_wc[3], quat_wc[0],
                                                 quat_wc[1], quat_wc[2],
                                                 t_wc[0], t_wc[1], t_wc[2]))
        frame_lines.append(
            f"{image_id} 1 {qwc_str} 1 CAMERA 1 {image_id}")
    (sparse / "images.txt").write_text("".join(chunks), encoding="utf-8")
    (sparse / "frames.txt").write_text("\n".join(frame_lines) + "\n",
                                       encoding="utf-8")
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


def export(scan_path: Path, out_dir: Path, pipeline: str = "sfm") -> dict:
    meta, payloads = load_archive(scan_path)
    version = meta["version"]
    has_track = version >= FORMAT_VERSION_V1 and "keyframe_track" in meta

    if pipeline == "priors" and not has_track:
        raise ExportError(
            "--pipeline=priors needs a v1 scan with a keyframe track; "
            "this archive has none (fallback: --pipeline=sfm)")

    if pipeline == "priors":
        return export_from_track(meta, payloads, out_dir, scan_path)
    return export_from_images(meta, payloads, out_dir, scan_path)


def export_from_images(meta: dict, payloads: dict[str, bytes], out_dir: Path,
                       scan_path: Path) -> dict:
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
        "pipeline": "sfm",
    }


def export_from_track(meta: dict, payloads: dict[str, bytes], out_dir: Path,
                      scan_path: Path) -> dict:
    """v1 track export: images + cameras + images.txt priors from the track.

    The track meta stores world->camera poses (COLMAP convention); the
    shared writers expect camera->world records, so each record is
    inverted exactly once here and the writer stays authoritative.
    """
    records = load_keyframe_track(meta, payloads)
    _require(len(records) >= 2,
             "fewer than 2 keyframes in the track: nothing to triangulate")
    intr = records[0]

    images_dir = out_dir / IMAGE_DIR
    images_dir.mkdir(parents=True, exist_ok=True)

    keyframes = []
    for position, r in enumerate(records):
        target = images_dir / f"{position:06d}.jpeg"
        target.write_bytes(r["bytes"])
        q_wxyz = tuple(r["quat_wxyz_w2c"])  # world->camera, (qw,qx,qy,qz)
        q_xyzw_cw = quat_conjugate((q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]))
        keyframes.append({
            "rel": f"{position:06d}.jpeg",
            "quat": q_xyzw_cw,
            "trans": _t_wc_to_t_cw(q_wxyz, tuple(r["trans_w2c"])),
            "intr": {"fx": r["fx"], "fy": r["fy"], "cx": r["cx"],
                     "cy": r["cy"], "width": r["width"], "height": r["height"]},
            "bytes": r["bytes"],
        })

    write_cameras_txt(out_dir / "cameras.txt", keyframes[0]["intr"])
    write_poses_prior(out_dir / "poses_prior.txt", keyframes)
    sparse = write_sparse_prior(out_dir, keyframes[0]["intr"], keyframes)

    track_meta = meta["keyframe_track"]
    write_summary_track(out_dir / "export_summary.txt", scan_path, keyframes,
                        track_meta, intr)
    return {
        "keyframes": len(keyframes),
        "skipped": 0,
        "camera": f"PINHOLE {int(intr['width'])}x{int(intr['height'])}",
        "sparse": str(sparse),
        "pipeline": "priors",
    }


def _t_wc_to_t_cw(quat_wxyz_w2c: tuple, t_wc: tuple) -> tuple:
    """Recovers the camera->world translation from a world->camera record.

    t_cw = -R_wc^T * t_wc; the inverse rotation applies as the conjugate.
    """
    q_wc = quat_normalize((quat_wxyz_w2c[1], quat_wxyz_w2c[2],
                           quat_wxyz_w2c[3], quat_wxyz_w2c[0]))
    q_cw = quat_conjugate(q_wc)
    return quat_rotate(q_cw, tuple(-v for v in t_wc))


def write_summary_track(path: Path, scan_path: Path, keyframes: list[dict],
                        track_meta: dict, intr: dict) -> None:
    total_bytes = sum(len(kf["bytes"]) for kf in keyframes)
    lines = [
        f"scan: {scan_path.name}",
        "pipeline: priors (v1 keyframe track)",
        f"keyframes in track: {len(keyframes)}",
        f"track thinned on device: {bool(track_meta.get('thinned', False))}",
        f"track cap: {track_meta.get('cap', 'n/a')}",
        f"camera: 1 PINHOLE {int(intr['width'])}x{int(intr['height'])} "
        f"fx={float(intr['fx']):.6g} fy={float(intr['fy']):.6g} "
        f"cx={float(intr['cx']):.6g} cy={float(intr['cy']):.6g}",
        f"image bytes copied: {total_bytes} (no re-encode)",
        "poses: world->camera from the track (COLMAP convention); "
        "point_triangulator keeps them fixed.",
    ]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")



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
    record = format_images_txt(1, (0.0, 0.0, 0.0, 1.0), (0.1, 0.2, 0.3),
                               CAMERA_ID, "000000.png")
    lines = record.split("\n")
    check("images.txt record shape",
          lines[0].split()[0] == "1" and lines[0].split()[-1] == "000000.png"
          and lines[0].split()[1] == "1"  # qw-first, %.10g drops trailing zeros
          and lines[1] == "" and lines[2] == "")

    # Track meta round trip: serialize a world->camera pose the way the C++
    # writer does, parse it, and check the w2c->c2w inversion is exact.
    import struct as _struct
    qw, qx, qy, qz = 0.1, 0.2, 0.3, 0.9
    q_wxyz = quat_normalize((qw, qx, qy, qz))
    t_wc = (0.5, -1.0, 2.5)
    meta = _struct.pack("<Q", 12345) + _struct.pack("<4d", *q_wxyz) \
        + _struct.pack("<3d", *t_wc) \
        + _struct.pack("<4d", 800.0, 800.0, 640.0, 480.0) \
        + _struct.pack("<I", 1280) + _struct.pack("<I", 960) \
        + _struct.pack("<I", 100) + _struct.pack("<f", 0.85) \
        + _struct.pack("<I", 7) + _struct.pack("<I", 0)
    check("track meta layout is 120 bytes", len(meta) == KEYFRAME_META_BYTES)
    parsed = parse_keyframe_meta(meta, 0)
    check("track meta parse keeps w2c pose",
          parsed["quat_wxyz_w2c"] == list(q_wxyz)
          and parsed["trans_w2c"] == list(t_wc))
    t_cw = _t_wc_to_t_cw(q_wxyz, t_wc)
    # t_cw = -R_wc^T t_wc, so R_wc * t_cw must give back -t_wc exactly.
    q_wc = quat_normalize((q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]))
    back = quat_rotate(q_wc, t_cw)
    check("w2c->c2w translation inversion",
          all(abs(a + b) < 1e-12 for a, b in zip(back, t_wc)))

    # Guided-matching gate constants are wired to the spec.
    check("guided matching gates",
          abs(PRIOR_PAIR_MAX_CENTER_DIST_M - 0.15) < 1e-12
          and abs(PRIOR_PAIR_MAX_AXIS_ANGLE_RAD - math.radians(20.0)) < 1e-12)

    return 1 if failures else 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Export a .cmlscan archive into a COLMAP dataset.")
    parser.add_argument("scan", nargs="?", help="path to <scan>.cmlscan")
    parser.add_argument("out", nargs="?", help="output dataset directory")
    parser.add_argument("--pipeline", choices=("sfm", "priors"), default="sfm",
                        help="sfm: plain SfM dataset (default); priors: v1 "
                             "keyframe-track dataset for point_triangulator")
    parser.add_argument("--self-test", action="store_true",
                        help="run built-in unit checks and exit")
    args = parser.parse_args(argv)

    if args.self_test:
        return self_test()

    if not args.scan or not args.out:
        parser.error("both <scan.cmlscan> and <out_dir> are required "
                     "(or use --self-test)")

    try:
        summary = export(Path(args.scan), Path(args.out), args.pipeline)
    except ExportError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    print(f"exported {summary['keyframes']} keyframes "
          f"({summary['skipped']} skipped) as {summary['camera']} "
          f"[{summary['pipeline']}] -> {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
