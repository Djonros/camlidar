#!/usr/bin/env python3
"""guided_pairs - COLMAP pair lists and report metrics from pose priors.

Two modes:

1. pair list (default): reads images.txt-format priors and writes image
   name pairs for matches_importer --match_type pairs. A pair qualifies
   when EITHER gate holds (docs/cmlscan-format.md §6):
     - camera centers closer than --max-center-dist-m (default 0.15 m), or
     - view-axis angle smaller than --max-axis-angle-deg (default 20 deg).

2. report (--report): after point_triangulator, compares the triangulator's
   output model (images.txt, world->camera) against the priors:
     - registered share: how many priors images made it into the model;
     - mean reprojection proxy: mean angle between prior and estimated
       view axes in degrees (a full pixel-reprojection needs the points3D
       observation table; the angle proxy is the pose-side component);
     - Sim(3) scale: Umeyama fit of prior camera centers onto the model's
       centers (report only - the mesh stays in the metric prior scale).

Usage:
    python guided_pairs.py --images-txt <poses_prior.txt> --out pairs.txt
    python guided_pairs.py --images-txt <poses_prior.txt> \
        --model-txt <sparse/0/images.txt> --report
"""

from __future__ import annotations

import argparse
import math
import sys


def parse_images_txt(path) -> list[dict]:
    """Parses a COLMAP images.txt (or priors) file: qw-first records."""
    records = []
    lines = path.read_text(encoding="utf-8").splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].strip()
        if not line or line.startswith("#"):
            i += 1
            continue
        parts = line.split()
        # IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME
        records.append({
            "id": int(parts[0]),
            "qw": float(parts[1]), "qx": float(parts[2]),
            "qy": float(parts[3]), "qz": float(parts[4]),
            "tx": float(parts[5]), "ty": float(parts[6]),
            "tz": float(parts[7]),
            "name": parts[-1],
        })
        i += 2  # skip the (possibly empty) points2D line
    return records


def quat_to_rotvec(qwxyz) -> tuple[float, float, float]:
    """Rotation vector (axis * angle) from a unit quaternion (w-first)."""
    qw, qx, qy, qz = qwxyz
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    qw, qx, qy, qz = qw / norm, qx / norm, qy / norm, qz / norm
    sin_half = math.sqrt(qx * qx + qy * qy + qz * qz)
    if sin_half < 1e-12:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(sin_half, qw)
    scale = angle / sin_half
    return (qx * scale, qy * scale, qz * scale)


def rotate_by_quat(qwxyz, v):
    """Rotate v by the unit quaternion (w-first). Rodrigues form."""
    qw, qx, qy, qz = qwxyz
    cross = (qy * v[2] - qz * v[1], qz * v[0] - qx * v[2],
             qx * v[1] - qy * v[0])
    # v' = v + 2 * (w * (q x v) + q x (q x v))
    return (v[0] + 2.0 * (qw * cross[0] + qy * cross[2] - qz * cross[1]),
            v[1] + 2.0 * (qw * cross[1] + qz * cross[0] - qx * cross[2]),
            v[2] + 2.0 * (qw * cross[2] + qx * cross[1] - qy * cross[0]))


def view_axis(qwxyz_w2c) -> tuple[float, float, float]:
    """The camera forward axis (+Z) in world coordinates.

    The record stores world->camera, so the axis is (0,0,1) rotated by the
    inverse (conjugate) quaternion.
    """
    qw, qx, qy, qz = qwxyz_w2c
    return rotate_by_quat((qw, -qx, -qy, -qz), (0.0, 0.0, 1.0))


def camera_center(record: dict) -> tuple[float, float, float]:
    """Camera position in world coordinates: C = -R^T * t."""
    return rotate_by_quat(
        (record["qw"], -record["qx"], -record["qy"], -record["qz"]),
        (-record["tx"], -record["ty"], -record["tz"]))


def axis_angle(a, b) -> float:
    dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    return math.acos(max(-1.0, min(1.0, dot)))


def center_dist(a, b) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2
                     + (a[2] - b[2]) ** 2)


def build_pairs(records: list[dict], max_dist: float,
                max_angle: float) -> list[tuple[str, str]]:
    pairs = []
    for i in range(len(records)):
        for j in range(i + 1, len(records)):
            ri, rj = records[i], records[j]
            ti = camera_center(ri)
            tj = camera_center(rj)
            qi = (ri["qw"], ri["qx"], ri["qy"], ri["qz"])
            qj = (rj["qw"], rj["qx"], rj["qy"], rj["qz"])
            if center_dist(ti, tj) <= max_dist:
                pairs.append((ri["name"], rj["name"]))
            elif axis_angle(view_axis(qi), view_axis(qj)) <= max_angle:
                pairs.append((ri["name"], rj["name"]))
    return pairs


def umeyama_scale(src: list, dst: list) -> float:
    """Sim(3) scale only (Umeyama): s = sum(dst_c*src_c)/sum(src_c*src_c)
    after centroid removal. Report-only metric."""
    n = len(src)
    src_c = [sum(v[k] for v in src) / n for k in range(3)]
    dst_c = [sum(v[k] for v in dst) / n for k in range(3)]
    num = sum(sum((d[k] - dst_c[k]) * (s[k] - src_c[k]) for k in range(3))
              for s, d in zip(src, dst))
    den = sum(sum((s[k] - src_c[k]) ** 2 for k in range(3)) for s in src)
    return num / den if den > 1e-18 else 1.0


def report(records: list[dict], model_records: list[dict]) -> int:
    model_by_name = {r["name"]: r for r in model_records}
    registered = [r for r in records if r["name"] in model_by_name]
    share = len(registered) / len(records) if records else 0.0

    angle_sum = 0.0
    angle_count = 0
    prior_centers = []
    model_centers = []
    for r in registered:
        m = model_by_name[r["name"]]
        qi = (r["qw"], r["qx"], r["qy"], r["qz"])
        qm = (m["qw"], m["qx"], m["qy"], m["qz"])
        angle_sum += axis_angle(view_axis(qi), view_axis(qm))
        angle_count += 1
        prior_centers.append((r["tx"], r["ty"], r["tz"]))
        model_centers.append((m["tx"], m["ty"], m["tz"]))

    scale = umeyama_scale(prior_centers, model_centers) if prior_centers else 1.0
    mean_angle = math.degrees(angle_sum / angle_count) if angle_count else 0.0

    print(f"registered: {len(registered)}/{len(records)} ({share * 100:.1f}%)")
    print(f"mean view-axis deviation: {mean_angle:.3f} deg")
    print(f"Sim(3) scale (model/priors): {scale:.5f}")
    print(f"scale deviation from 1: {abs(scale - 1.0) * 100:.2f}%")
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--images-txt", required=True,
                        help="poses_prior.txt (images.txt format, world->cam)")
    parser.add_argument("--out", help="pairs list output (mode 1)")
    parser.add_argument("--model-txt", help="triangulator images.txt (mode 2)")
    parser.add_argument("--report", action="store_true", help="run mode 2")
    parser.add_argument("--max-center-dist-m", type=float, default=0.15)
    parser.add_argument("--max-axis-angle-deg", type=float, default=20.0)
    args = parser.parse_args(argv)

    from pathlib import Path
    records = parse_images_txt(Path(args.images_txt))
    if args.report:
        if not args.model_txt:
            parser.error("--report needs --model-txt")
        return report(records, parse_images_txt(Path(args.model_txt)))

    if not args.out:
        parser.error("either --out (mode 1) or --report --model-txt (mode 2)")
    pairs = build_pairs(records, args.max_center_dist_m,
                        math.radians(args.max_axis_angle_deg))
    Path(args.out).write_text(
        "\n".join(f"{a} {b}" for a, b in pairs) + ("\n" if pairs else ""),
        encoding="utf-8")
    print(f"{len(pairs)} pairs for {len(records)} images")
    return 0


if __name__ == "__main__":
    sys.exit(main())
