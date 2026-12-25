#!/usr/bin/env python3
"""Fake COLMAP/OpenMVS binaries for CI orchestration tests.

Each subcommand creates the files the studio expects next, sleeps a
configurable moment (CAMLIDAR_STUB_SLEEP seconds per stage - the resume
test kills mid-stage), appends its name to a probe log (proves the call
order), and exits 0. `densify` exits 42 if CAMLIDAR_STUB_FAIL_DENSIFY=1 -
the resume test kills the pipeline there.
"""
import json
import os
import sys
import time
from pathlib import Path

PROBE = "camlidar_stub_probe.log"


def log(workdir: str, name: str) -> None:
    ts = time.time()
    with open(Path(workdir) / PROBE, "a", encoding="utf-8") as f:
        f.write(f"{ts:.6f} {name}\n")


def argv_value(flag: str) -> str | None:
    argv = sys.argv
    if flag in argv:
        return argv[argv.index(flag) + 1]
    return None


def workdir() -> str:
    for flag in ("--working-folder", "--workspace_path", "--out",
                 "--database_path", "--output_path"):
        v = argv_value(flag)
        if v:
            return str(Path(v).parent if flag == "--database_path" else v)
    return os.getcwd()


def images_count(dataset: Path) -> int:
    images = dataset / "images"
    return len(list(images.glob("*"))) if images.is_dir() else 3


def write_images_txt(path: Path, count: int) -> None:
    lines = []
    for i in range(count):
        lines.append(f"{i + 1} 1 0 0 0 {i} 0 -2 1 {i:06d}.jpeg")
        lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    argv = sys.argv[1:]
    if not argv:
        print("stub: no command", file=sys.stderr)
        return 1
    cmd = argv[0]
    sleep = float(os.environ.get("CAMLIDAR_STUB_SLEEP", "0"))
    wd = workdir()
    dataset = Path(argv_value("--image_path") or ".")
    dataset = Path(argv_value("--output_path") or dataset)
    Path(wd).mkdir(parents=True, exist_ok=True)

    def finish(code: int = 0) -> int:
        if sleep:
            time.sleep(sleep)
        return code

    if cmd in ("-h", "--help", "version"):
        print("COLMAP 4.2.1 (stub)")
        return 0

    if cmd == "feature_extractor":
        log(wd, "feature_extractor")
        (Path(wd) / "database.db").touch()
        return finish()

    if cmd == "matches_importer":
        log(wd, "matches_importer")
        return finish()

    if cmd == "geometric_verifier":
        log(wd, "geometric_verifier")
        return finish()

    if cmd == "sequential_matcher":
        log(wd, "sequential_matcher")
        return finish()

    if cmd == "mapper":
        log(wd, "mapper")
        out = Path(argv_value("--output_path") or (Path(wd) / "sparse"))
        model = out / "0"
        model.mkdir(parents=True, exist_ok=True)
        write_images_txt(model / "images.txt", images_count(dataset))
        (model / "cameras.txt").write_text("1 PINHOLE 256 192 220 220 160 120\n")
        (model / "points3D.txt").write_text("# empty\n")
        return finish()

    if cmd == "model_converter":
        log(wd, "model_to_txt")
        out = Path(argv_value("--output_path"))
        out.mkdir(parents=True, exist_ok=True)
        write_images_txt(out / "images.txt", images_count(out))
        (out / "cameras.txt").write_text("1 PINHOLE 256 192 220 220 160 120\n")
        (out / "points3D.txt").write_text("# converted\n")
        return finish()

    if cmd == "point_triangulator":
        log(wd, "point_triangulator")
        out = Path(argv_value("--output_path") or (Path(wd) / "sparse"))
        out.mkdir(parents=True, exist_ok=True)
        write_images_txt(out / "images.txt", images_count(Path(argv_value("--image_path") or ".")))
        (out / "cameras.txt").write_text("1 PINHOLE 256 192 220 220 160 120\n")
        (out / "points3D.txt").write_text("# triangulated\n")
        return finish()

    if cmd == "image_undistorter":
        log(wd, "image_undistorter")
        out = Path(argv_value("--output_path"))
        (out / "images").mkdir(parents=True, exist_ok=True)
        (out / "sparse").mkdir(parents=True, exist_ok=True)
        write_images_txt(out / "sparse" / "images.txt", images_count(out))
        (out / "sparse" / "cameras.txt").write_text(
            "1 PINHOLE 256 192 220 220 160 120\n")
        return finish()

    if cmd in ("InterfaceCOLMAP", "InterfaceCOLMAP.exe"):
        log(wd, "interface_colmap")
        out = Path(argv_value("--output-file") or (Path(wd) / "scene.mvs"))
        out.write_text("stub mvs\n")
        return finish()

    if cmd in ("DensifyPointCloud", "DensifyPointCloud.exe"):
        log(wd, "densify")
        if os.environ.get("CAMLIDAR_STUB_FAIL_DENSIFY") == "1":
            # Simulate a hard kill mid-stage (the resume test expects this).
            time.sleep(float(os.environ.get("CAMLIDAR_STUB_SLEEP", "30")))
            os._exit(137)
        (Path(wd) / "scene_dense.mvs").write_text("stub dense\n")
        (Path(wd) / "scene_dense.ply").write_text("ply\n")
        return finish()

    if cmd in ("ReconstructMesh", "ReconstructMesh.exe"):
        log(wd, "mesh")
        (Path(wd) / "scene_dense_mesh.ply").write_text("ply\n")
        return finish()

    if cmd in ("RefineMesh", "RefineMesh.exe"):
        log(wd, "refine")
        (Path(wd) / "scene_dense_mesh_refined.ply").write_text(
            "ply\nformat ascii 1.0\nelement vertex 8\n"
            "property float x\nproperty float y\nproperty float z\n"
            "end_header\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n"
            "1 1 0\n1 0 1\n0 1 1\n1 1 1\n")
        return finish()

    if cmd in ("TextureMesh", "TextureMesh.exe"):
        log(wd, "texture")
        wd_path = Path(wd)
        (wd_path / "scene_textured.mvs").write_text("stub\n")
        (wd_path / "scene_textured.obj").write_text(
            "# stub obj\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
        (wd_path / "scene_textured.mtl").write_text(
            "newmtl atlas\nmap_Kd scene_textured_material_0_map_Kd.png\n")
        (wd_path / "scene_textured_material_0_map_Kd.png").write_bytes(
            b"\x89PNG\r\n\x1a\nstub")
        (wd_path / "scene_textured.glb").write_bytes(b"glTF-stub")
        return finish()

    print(f"stub: unknown command {cmd}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
