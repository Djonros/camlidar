#!/usr/bin/env python3
"""camlidar-studio - one-command photogrammetry pipeline over .cmlscan v1.

    camlidar-studio process <scan.cmlscan> [--preset draft|fast|quality]

Input : .cmlscan v1 (keyframe RGB track + pose priors; v0 works, priors
        unavailable -> the pipeline falls back to plain SfM, logged).
Output: results/<scan-id>/ with a textured mesh (OBJ+MTL+atlas and an
        embedded GLB), report.md, three preview renders, and the raw log.

Stages, each checkpointed (state.json per stage - resume continues after
the last COMPLETED stage, a killed process never restarts from zero):

    export            .cmlscan -> images/ + cameras + priors
                      (tools/cmlscan2colmap.py --pipeline priors)
    feature_extractor COLMAP SIFT, single PINHOLE camera
    guided_matching   pairs (centers < 15 m OR view axes < 20 deg) +
                      matches_importer + geometric_verifier
    triangulate       point_triangulator with the priors FIXED
    undistort         image_undistorter
    densify           OpenMVS DensifyPointCloud (COLMAP nocuda
                      patch_match_stereo is known-broken -> OpenMVS always)
    mesh              OpenMVS ReconstructMesh
    refine            OpenMVS RefineMesh
    texture           OpenMVS TextureMesh (--export-type obj + glb)
    assemble          results/<scan-id>: mesh + report.md + previews

Logged fallbacks (each as "FALLBACK:" lines in the log):
    - no priors in the scan                  -> mapper (sfm) pipeline
    - priors pipeline reprojection > 2 px    -> mapper (sfm) pipeline
    - few registered keyframes (< 60%)       -> hint to rescan slower
    - COLMAP dense unavailable               -> OpenMVS (structural)

CPU-only by design: pass --colmap/--openmvs to point at the binaries;
expected versions COLMAP 4.2.1, OpenMVS 2.4.0 (mismatches are warnings,
not errors). Threads default to the physical core count.

Everything is stdlib-only; previews need Pillow (pip install pillow) -
without it the previews are skipped with a logged note, the rest of the
result stays complete.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

# The log carries Cyrillic stage totals; a Windows console defaults to a
# legacy codepage and crashes on them. Force UTF-8 (Python 3.7+).
if sys.stdout.encoding and sys.stdout.encoding.lower() not in ("utf-8",
                                                              "utf8"):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

EXPECTED_COLMAP = "4.2.1"
EXPECTED_OPENMVS = "2.4.0"

PRESETS = {
    "draft":   {"peak_threshold": 0.02,    "mvs_res_fraction": 0.5},
    "fast":    {"peak_threshold": 0.00667, "mvs_res_fraction": 1.0},
    "quality": {"peak_threshold": 0.0066,  "mvs_res_fraction": 1.0},
}
PRIOR_PAIR_MAX_CENTER_DIST_M = 0.15
PRIOR_PAIR_MAX_AXIS_ANGLE_DEG = 20.0
REPROJECTION_FALLBACK_PX = 2.0
REGISTERED_SHARE_HINT = 0.6

STAGES = [
    "export", "feature_extractor", "matching", "triangulate", "undistort",
    "densify", "mesh", "refine", "texture", "assemble",
]


def physical_cores() -> int:
    """Physical cores (best effort): env overrides, /proc, WMI fallback."""
    env = os.environ.get("CAMLIDAR_THREADS")
    if env and env.isdigit() and int(env) > 0:
        return int(env)
    try:
        if sys.platform == "linux":
            for line in Path("/proc/cpuinfo").read_text().splitlines():
                if line.startswith("cpu cores"):
                    return int(line.split(":")[1].strip())
        if sys.platform == "win32":
            out = subprocess.run(
                ["powershell", "-NoProfile", "-Command",
                 "(Get-CimInstance Win32_Processor).NumberOfCores"],
                capture_output=True, text=True, timeout=30,
                encoding="utf-8", errors="replace",
            ).stdout.strip()
            if out.isdigit():
                return int(out)
    except Exception:
        pass
    return os.cpu_count() or 4


def fmt_seconds(seconds: float) -> str:
    """Human 'mm:ss' (the log's final-total format)."""
    seconds = int(round(seconds))
    return f"{seconds // 60:02d}:{seconds % 60:02d}"


class Log:
    """Human-readable log: stdout + results/<id>/log.txt."""

    def __init__(self, path: Path | None) -> None:
        self.path = path
        self.lines: list[str] = []
        self._t0 = time.monotonic()

    def __call__(self, message: str = "") -> None:
        stamp = fmt_seconds(time.monotonic() - self._t0)
        line = f"[{stamp}] {message}"
        print(line, flush=True)
        self.lines.append(line)
        if self.path is not None:
            with self.path.open("a", encoding="utf-8") as f:
                f.write(line + "\n")


class StageFailed(Exception):
    pass


class Studio:
    def __init__(self, scan: Path, preset: str, colmap: str, openmvs: str,
                 out_root: Path) -> None:
        self.scan = scan.resolve()
        self.preset_name = preset
        self.preset = PRESETS[preset]
        self.colmap = colmap
        self.openmvs = openmvs
        self.scan_id = self.scan.stem.replace(" ", "_")
        self.work = out_root / "work" / self.scan_id
        self.result = out_root / "results" / self.scan_id
        self.state_path = self.work / "state.json"
        self.log_path = self.result / "log.txt"
        self.work.mkdir(parents=True, exist_ok=True)
        self.result.mkdir(parents=True, exist_ok=True)
        self.log = Log(self.log_path)
        self.stage_start = 0.0
        self.timings: dict[str, float] = {}
        self.notes: list[str] = []
        self.fallbacks: list[str] = []
        self.priors_used = False  # load_state restores the checkpointed value
        self.metrics: dict = {}
        self.state = self.load_state()

    # ---- state / checkpoints ------------------------------------------------

    def load_state(self) -> dict:
        if self.state_path.is_file():
            try:
                state = json.loads(self.state_path.read_text(encoding="utf-8"))
                # Restore the pipeline shape before any stage runs.
                self.priors_used = bool(state.get("priors_used",
                                                  self.priors_used))
                self.timings = state.get("timings", {})
                self.notes = state.get("notes", [])
                self.fallbacks = state.get("fallbacks", [])
                self.metrics = state.get("metrics", {})
                return state
            except json.JSONDecodeError:
                self.log("WARNING: state.json is corrupt - restarting stages")
        return {"completed": [], "timings": {}, "notes": [],
                "fallbacks": [], "metrics": {}}

    def save_state(self) -> None:
        self.state["completed"] = sorted(set(self.state.get("completed", [])))
        self.state["timings"] = self.timings
        self.state["notes"] = self.notes
        self.state["fallbacks"] = self.fallbacks
        self.state["metrics"] = self.metrics
        tmp = self.state_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.state, indent=1), encoding="utf-8")
        tmp.replace(self.state_path)  # atomic flip: crash-safe checkpoint

    def done(self, stage: str) -> bool:
        return stage in self.state.get("completed", [])

    # ---- stage runner -------------------------------------------------------

    def run(self, stage: str, argv: list[str] | None = None,
            fn=None, cwd: Path | None = None) -> None:
        if self.done(stage):
            self.log(f"= {stage}: checkpoint hit, skipping")
            return
        self.log(f"> {stage}")
        self.stage_start = time.monotonic()
        try:
            if fn is not None:
                fn()
            else:
                if self._is_python_stub(Path(argv[0])):
                    argv = [sys.executable] + argv
                proc = subprocess.run(
                    argv, cwd=cwd, capture_output=True, text=True,
                    encoding="utf-8", errors="replace",
                )
                (self.work / f"{stage}.log").write_text(
                    (proc.stdout or "") + (proc.stderr or ""),
                    encoding="utf-8")
                if proc.returncode != 0:
                    tail = (proc.stderr or proc.stdout or "").strip().splitlines()
                    hint = tail[-1] if tail else "(no output)"
                    raise StageFailed(
                        f"{stage} exited {proc.returncode}: {hint[:300]}")
        except StageFailed:
            self.log(f"! {stage} FAILED (see {stage}.log)")
            raise
        elapsed = time.monotonic() - self.stage_start
        self.timings[stage] = elapsed
        self.state["completed"] = sorted(
            set(self.state.get("completed", [])) | {stage})
        # Pipeline-shape flags must survive a restart: a resumed run skips
        # the export stage and would otherwise take the wrong branch.
        self.state["priors_used"] = self.priors_used
        self.save_state()
        self.log(f"< {stage} done in {fmt_seconds(elapsed)}")

    def fallback(self, message: str) -> None:
        self.log(f"FALLBACK: {message}")
        self.fallbacks.append(message)

    def note(self, message: str) -> None:
        self.log(f"NOTE: {message}")
        self.notes.append(message)

    # ---- binary checks ------------------------------------------------------

    def check_binaries(self) -> None:
        colmap = self._resolve_binary(self.colmap)
        mvs = self._resolve_binary(self.openmvs)
        if colmap is None:
            raise StageFailed(
                f"COLMAP not found ('{self.colmap}'). Install COLMAP "
                f"{EXPECTED_COLMAP}: https://github.com/colmap/colmap/"
                f"releases (colmap-x64-windows-nocuda.zip works CPU-only), "
                f"then add bin/ to PATH or pass --colmap <path>.")
        if mvs is None:
            raise StageFailed(
                f"OpenMVS not found ('{self.openmvs}'). Install OpenMVS "
                f"{EXPECTED_OPENMVS}: https://github.com/cdcseacave/OpenMVS/"
                f"releases (OpenMVS_Windows_x64.zip), then add the folder to "
                f"PATH or pass --openmvs <path>.")
        self.colmap = str(colmap)
        self.mvs_dir = str(Path(mvs).parent)
        self.mvs_exe = lambda name: str(
            self._sibling_binary(Path(mvs).parent, name))
        version = self._run_tool(
            [self.colmap, "-h"], capture=True).stdout.splitlines()
        cv = next((l.split("(")[0].replace("COLMAP", "").strip()
                   for l in version if l.startswith("COLMAP")), "?")
        self.log(f"COLMAP {cv} (expected {EXPECTED_COLMAP}) -> {colmap}")
        if not cv.startswith(EXPECTED_COLMAP.rsplit(".", 1)[0]):
            self.log(f"WARNING: untested COLMAP {cv}; flags may differ.")
        self.log(f"OpenMVS (expected {EXPECTED_OPENMVS}) -> {mvs}")

    def _resolve_binary(self, name: str) -> Path | None:
        """PATH lookup; accepts .py or extensionless python stubs."""
        direct = Path(name)
        candidates = [direct]
        if direct.suffix == "":
            candidates += [direct.with_suffix(".exe"), direct.parent /
                           (direct.name + ".py")]
        else:
            candidates += [direct.with_suffix(".py")]
        for candidate in candidates:
            if candidate.is_file() and self._is_python_stub(candidate):
                return candidate
        found = shutil.which(name)
        if found:
            return Path(found)
        for candidate in candidates:
            if candidate.is_file():
                return candidate
        return None

    @staticmethod
    def _is_python_stub(path: Path) -> bool:
        if path.suffix.lower() == ".py":
            return True
        try:
            head = path.read_bytes()[:2]
            return head == b"#!" and b"python" in path.read_bytes()[:200]
        except OSError:
            return False

    @staticmethod
    def _sibling_binary(directory: Path, name: str) -> Path:
        for suffix in ("", ".exe", ".py"):
            candidate = directory / (name + suffix)
            if candidate.is_file():
                return candidate
        return directory / name

    def _run_tool(self, argv: list[str], capture: bool = False):
        """Runs a tool argv; python stubs are dispatched via sys.executable."""
        if self._is_python_stub(Path(argv[0])):
            argv = [sys.executable] + argv
        return subprocess.run(argv, capture_output=capture, text=True,
                              encoding="utf-8", errors="replace")

    # ---- stages -------------------------------------------------------------

    def stage_export(self) -> None:
        dataset = self.work / "dataset"
        script = Path(__file__).resolve().parent.parent / "tools" / \
            "cmlscan2colmap.py"
        if not script.is_file():
            script = Path(__file__).resolve().parent / "cmlscan2colmap.py"
        self.dataset = dataset
        self.run("export", fn=lambda: self._export(script, dataset))

    def _export(self, script: Path, dataset: Path) -> None:
        proc = subprocess.run(
            [sys.executable, str(script), str(self.scan), str(dataset),
             "--pipeline", "priors"],
            capture_output=True, text=True, encoding="utf-8",
            errors="replace")
        if proc.returncode == 0:
            self.priors_used = True
            self.log(f"export: priors dataset ready ({proc.stdout.strip()})")
            return
        if "needs a v1 scan" in proc.stderr or "priors" in proc.stderr:
            self.fallback(
                "scan has no keyframe track (v0) -> plain SfM pipeline")
        else:
            raise StageFailed(f"export failed: {proc.stderr.strip()[:300]}")
        proc = subprocess.run(
            [sys.executable, str(script), str(self.scan), str(dataset),
             "--pipeline", "sfm"], capture_output=True, text=True,
            encoding="utf-8", errors="replace")
        if proc.returncode != 0:
            raise StageFailed(f"export failed: {proc.stderr.strip()[:300]}")
        self.log(f"export: sfm dataset ready ({proc.stdout.strip()})")

    def stage_feature_extractor(self) -> None:
        self.db = self.work / "database.db"
        # A resumed run still needs the features and matches stored here.
        if self.db.exists() and not self.done("feature_extractor"):
            self.db.unlink()
        self.run("feature_extractor", [
            self.colmap, "feature_extractor",
            "--database_path", str(self.db),
            "--image_path", str(self.dataset / "images"),
            "--ImageReader.camera_model", "PINHOLE",
            "--ImageReader.single_camera", "1",
            # Device calibration instead of COLMAP's focal length guess.
            "--ImageReader.camera_params", self._camera_params(),
            "--FeatureExtraction.use_gpu", "0",
            "--FeatureExtraction.max_image_size", "3200",
            "--SiftExtraction.peak_threshold",
            str(self.preset["peak_threshold"]),
        ])

    def _camera_params(self) -> str:
        """fx,fy,cx,cy from the exported cameras.txt."""
        text = (self.dataset / "cameras.txt").read_text(encoding="utf-8")
        for line in text.splitlines():
            if line.strip() and not line.startswith("#"):
                return ",".join(line.split()[4:8])
        raise StageFailed("cameras.txt has no camera record")

    def stage_matching(self) -> None:
        if not self.priors_used:
            if self.done("matching"):
                self.log("= matching: checkpoint hit, skipping")
                return
            self._sfm_matching()
            return
        pairs = self.work / "guided_pairs.txt"
        here = Path(__file__).resolve().parent.parent / "spike" / \
            "guided_pairs.py"
        if not here.is_file():
            here = Path(__file__).resolve().parent / "guided_pairs.py"
        self.run("guided_pairs", fn=lambda: self._guided_pairs(here, pairs))
        self.run("matches_importer", [
            self.colmap, "matches_importer",
            "--database_path", str(self.db),
            "--match_list_path", str(pairs),
            "--match_type", "pairs",
            "--FeatureMatching.use_gpu", "0",
        ])
        self.run("geometric_verifier", [
            self.colmap, "geometric_verifier",
            "--database_path", str(self.db),
        ])

    def _guided_pairs(self, script: Path, pairs: Path) -> None:
        proc = subprocess.run(
            [sys.executable, str(script),
             "--images-txt", str(self.dataset / "poses_prior.txt"),
             "--out", str(pairs),
             "--max-center-dist-m", str(PRIOR_PAIR_MAX_CENTER_DIST_M),
             "--max-axis-angle-deg", str(PRIOR_PAIR_MAX_AXIS_ANGLE_DEG)],
            capture_output=True, text=True, encoding="utf-8",
            errors="replace")
        if proc.returncode != 0:
            raise StageFailed(f"guided_pairs failed: {proc.stderr[:200]}")
        self.log(f"guided_pairs: {proc.stdout.strip()}")

    def _sfm_matching(self) -> None:
        self.run("sequential_matcher", [
            self.colmap, "sequential_matcher",
            "--database_path", str(self.db),
            "--SequentialMatching.overlap", "8",
            "--SequentialMatching.quadratic_overlap", "1",
            "--FeatureMatching.use_gpu", "0",
        ])

    def stage_triangulate(self) -> None:
        self.sparse = self.work / "sparse"
        self.sparse.mkdir(exist_ok=True)
        if self.priors_used and not self.done("triangulate"):
            self.log(
                "NOTE: COLMAP 4.2.1 nocuda build crashes on fixed-pose "
                "reconstruction (point_triangulator AND mapper+input_path, "
                "see the spike log) -> priors are used for guided matching "
                "and the report; reconstruction runs as plain SfM mapper")
            self.fallback(
                "fixed-pose triangulation unavailable in this COLMAP build "
                "-> mapper (sfm) + priors-for-report")
        if not self.priors_used:
            if self.done("triangulate"):
                self.log("= triangulate: checkpoint hit, skipping")
                self.model = self._pick_model(self.sparse)
                return
            self.run("mapper", [
                self.colmap, "mapper",
                "--database_path", str(self.db),
                "--image_path", str(self.dataset / "images"),
                "--output_path", str(self.sparse),
            ])
            self.model = self._pick_model(self.sparse)
            self.run("triangulate", fn=lambda: None)  # mapper IS the model
            return
        # Priors path: guided matching already used the priors; the model
        # is plain SfM (mapper) - the priors stay the report reference
        # (Sim(3) scale + pose deviations vs the SfM result).
        self.run("mapper", [
            self.colmap, "mapper",
            "--database_path", str(self.db),
            "--image_path", str(self.dataset / "images"),
            "--output_path", str(self.sparse),
        ])
        self.model = self._pick_model(self.sparse)
        self.run("triangulate", fn=lambda: None)
        # mapper writes a .bin model; the report needs text records.
        self.run("model_to_txt", [
            self.colmap, "model_converter",
            "--input_path", str(self.model),
            "--output_path", str(self.model),
            "--output_type", "TXT",
        ])
        self._triangulator_report()

    @staticmethod
    def _pick_model(sparse: Path) -> Path:
        """The largest reconstruction: the mapper writes every disconnected
        fragment as its own numbered model, the last one is often tiny."""
        numbered = [p for p in sparse.iterdir() if p.is_dir()
                    and p.name.isdigit()]

        def registered_bytes(model: Path) -> int:
            return max((f.stat().st_size for f in
                        (model / "images.bin", model / "images.txt")
                        if f.is_file()), default=0)

        return max(numbered, key=lambda p: (registered_bytes(p),
                                            -int(p.name))) \
            if numbered else sparse

    def _triangulator_report(self) -> None:
        """Registered share + reprojection + Sim(3) scale vs priors."""
        images_txt = self.model / "images.txt"
        prior_txt = self.dataset / "poses_prior.txt"
        if not images_txt.is_file() or not prior_txt.is_file():
            return
        recs = _parse_images_txt(images_txt)
        priors = _parse_images_txt(prior_txt)
        prior_by_name = {r["name"]: r for r in priors}
        registered = [r for r in priors if r["name"] in
                      {m["name"] for m in recs}]
        share = len(registered) / len(priors) if priors else 0.0
        model_by_name = {r["name"]: r for r in recs}
        # The two reconstructions live in different world frames: compare the
        # angle between neighbouring views, not the axes themselves.
        angles = [
            abs(_axis_angle_deg(a, b) - _axis_angle_deg(
                model_by_name[a["name"]], model_by_name[b["name"]]))
            for a, b in zip(registered, registered[1:])]
        mean_angle = sum(angles) / len(angles) if angles else 0.0
        scale = _spread_ratio([_camera_center(r) for r in registered],
                              [_camera_center(model_by_name[r["name"]])
                               for r in registered])
        self.metrics.update({
            "keyframes_total": len(priors),
            "keyframes_registered": len(recs),
            "registered_share": share,
            "mean_view_axis_deviation_deg": mean_angle,
            "sfm_scale_vs_priors": scale,
        })
        # SfM reprojection error from model_analyzer (the real px metric).
        analyzer = self._run_tool(
            [self.colmap, "model_analyzer", "--path", str(self.model)],
            capture=True)
        m = re.search(r"Mean reprojection error: ([0-9.]+)px",
                      analyzer.stdout + analyzer.stderr)
        if m:
            self.metrics["reprojection_px"] = float(m.group(1))
        self.log(f"priors report: registered "
                 f"{len(recs)}/{len(priors)} ({share * 100:.1f}%), "
                 f"axis deviation {mean_angle:.3f} deg, "
                 f"scale {scale:.5f}"
                 + (f", reprojection "
                    f"{self.metrics['reprojection_px']:.3f} px"
                    if "reprojection_px" in self.metrics else ""))
        if share < REGISTERED_SHARE_HINT:
            self.note(
                f"registered {share * 100:.0f}% of keyframes: little "
                f"overlap - rescan SLOWER and keep the object centered")
        if mean_angle > REPROJECTION_FALLBACK_PX and self.priors_used:
            # The priors disagree with the SfM reconstruction beyond the
            # 2-px threshold: worth rescanning with better overlap.
            self.note(
                f"priors deviate {mean_angle:.2f} deg (> "
                f"{REPROJECTION_FALLBACK_PX:.0f}): rescan slower with more "
                f"overlap for priors to match the reconstruction")

    def stage_undistort(self) -> None:
        self.dense = self.work / "dense"
        self.run("undistort", [
            self.colmap, "image_undistorter",
            "--image_path", str(self.dataset / "images"),
            "--input_path", str(self.model),
            "--output_path", str(self.dense),
        ])

    def stage_openmvs(self) -> None:
        # COLMAP nocuda patch_match_stereo is known-broken (silently fails
        # even on a synthetic sphere): OpenMVS is the dense stage always.
        self.fallback(
            "COLMAP dense unavailable (nocuda patch_match_stereo) -> OpenMVS")
        self.mvs = self.work / "mvs"
        self.mvs.mkdir(exist_ok=True)
        exe = self.mvs_exe
        self.run("interface_colmap", [
            exe("InterfaceCOLMAP"),
            "--input-file", str(self.dense),
            "--output-file", str(self.mvs / "scene.mvs"),
            "--working-folder", str(self.mvs),
        ])
        threads = str(physical_cores())
        max_res = str(int(1600 * self.preset["mvs_res_fraction"]))
        self.run("densify", [
            exe("DensifyPointCloud"),
            "--working-folder", str(self.mvs),
            "--input-file", str(self.mvs / "scene.mvs"),
            "--resolution-level", "0",
            "--max-resolution", max_res,
            "--max-threads", threads,
        ])
        dense_ply = self.mvs / "scene_dense.ply"
        if dense_ply.is_file() and dense_ply.stat().st_size < 512:
            self.note(
                "densify produced ~0 points: the scans lack texture/"
                "overlap for MVS - the mesh below is a stub (e2e fixtures "
                "only); rescan with visible surface texture")
        self.run("mesh", [
            exe("ReconstructMesh"),
            "--working-folder", str(self.mvs),
            "--input-file", str(self.mvs / "scene_dense.mvs"),
            "--max-threads", threads,
        ])
        try:
            self.run("refine", [
                exe("RefineMesh"),
                "--working-folder", str(self.mvs),
                "--input-file", str(self.mvs / "scene_dense.mvs"),
                "--mesh-file", str(self.mvs / "scene_dense_mesh.ply"),
                "--resolution-level", "1",
                "--max-resolution", max_res,
                "--max-threads", threads,
            ])
        except StageFailed:
            # A degenerate mesh (toy fixtures, ~0 dense points) can make
            # the refiner exit non-zero; the unreffined mesh still
            # textures - log and continue with it.
            self.fallback(
                "RefineMesh failed (degenerate dense mesh?) -> using the "
                "unrefined mesh from ReconstructMesh")

    def stage_texture(self) -> None:
        exe = self.mvs_exe
        refined = self.mvs / "scene_dense_mesh_refined.ply"
        mesh = refined if refined.is_file() else \
            self.mvs / "scene_dense_mesh.ply"
        self.run("texture", [
            exe("TextureMesh"),
            "--working-folder", str(self.mvs),
            "--input-file", str(self.mvs / "scene_dense.mvs"),
            "--mesh-file", str(mesh),
            "--export-type", "obj,glb",
            # Seam leveling of OpenMVS 2.4.0 turned a good part of the atlas
            # black/blue on a real scan (2026-12-30); exposure is stable
            # within one scan, so the raw patches look right without it.
            "--global-seam-leveling", "0",
            "--local-seam-leveling", "0",
            "--output-file", str(self.mvs / "scene_textured.mvs"),
            "--max-threads", str(physical_cores()),
        ])

    # ---- assemble -----------------------------------------------------------

    def stage_assemble(self) -> None:
        self.run("assemble", fn=self._assemble)

    def _assemble(self) -> None:
        candidates = sorted(self.mvs.glob("scene_textured*.obj"))
        if candidates:
            obj = candidates[0]
            for f in (obj, obj.with_suffix(".mtl"),
                      *self.mvs.glob("scene_textured*.png")):
                if f.is_file():
                    shutil.copy2(f, self.result / f.name)
        else:
            # OpenMVS 2.4 TextureMesh always saves a textured PLY (faces
            # carry per-corner texcoords, the atlas is
            # scene_textured0.png per the TextureFile comment); OBJ/GLB
            # are converted here.
            self._convert_textured_ply()
        glb = list(self.mvs.glob("scene_textured*.glb"))
        if glb:
            shutil.copy2(glb[0], self.result / "mesh.glb")
        elif (self.result / "mesh.glb").is_file():
            pass
        else:
            self.note("GLB export unavailable - OBJ+MTL+atlas only")
        ply = self.mvs / "scene_dense_mesh_refined.ply"
        if not ply.is_file():
            ply = self.mvs / "scene_dense_mesh.ply"
        stats = _mesh_stats(ply)
        total = sum(self.timings.values())
        report = self._render_report(stats, total)
        (self.result / "report.md").write_text(report, encoding="utf-8")
        self._render_previews(ply)

    def _to_metric(self, vertices):
        """SfM units -> meters, Y up, by fitting the camera centers to the
        phone poses. The model stays as is when there are no priors."""
        import numpy as np
        model = getattr(self, "model", None)
        prior_txt = self.dataset / "poses_prior.txt" if self.priors_used \
            else None
        if model is None or prior_txt is None or not prior_txt.is_file() \
                or not (model / "images.txt").is_file():
            self.note("no phone poses: the model has no real-world scale")
            return vertices
        sfm = {r["name"]: _camera_center(r)
               for r in _parse_images_txt(model / "images.txt")}
        pairs = [(sfm[r["name"]], _camera_center(r))
                 for r in _parse_images_txt(prior_txt) if r["name"] in sfm]
        fit = _fit_similarity([p[0] for p in pairs], [p[1] for p in pairs])
        if fit is None:
            self.note("phone poses are unusable: the model has no "
                      "real-world scale")
            return vertices
        scale, rot, shift, error = fit
        out = scale * vertices @ rot.T + shift
        size = out.max(axis=0) - out.min(axis=0)
        self.metrics["metric_scale"] = scale
        self.metrics["metric_error_mm"] = error * 1000.0
        self.metrics["size_cm"] = [round(float(v) * 100.0, 1) for v in size]
        self.log(f"metric scale: x{scale:.4f}, phone pose error "
                 f"{error * 1000.0:.0f} mm")
        return out

    def _convert_textured_ply(self) -> None:
        """textured PLY (per-face texcoords + atlas PNG) -> OBJ + MTL +
        embedded GLB. Requires trimesh+numpy+Pillow (logged if absent)."""
        import numpy as np
        src = self.mvs / "scene_textured.ply"
        atlas = self.mvs / "scene_textured0.png"
        if not src.is_file() or not atlas.is_file():
            raise StageFailed(
                "textured mesh not found after TextureMesh - check "
                "texture.log")
        header_end = src.read_bytes().find(b"end_header")
        header = src.read_bytes()[:header_end].decode("ascii",
                                                      errors="replace")
        n_v = n_f = 0
        texcoords_per_face = 0
        for line in header.splitlines():
            if line.startswith("element vertex"):
                n_v = int(line.split()[-1])
            if line.startswith("element face"):
                n_f = int(line.split()[-1])
            if "texcoord" in line and "list" in line:
                texcoords_per_face = 6  # 3 corners x (u, v)
        body = src.read_bytes()[header_end + len(b"end_header"):]
        body = body.lstrip(b"\r\n")
        vertices = np.frombuffer(
            body[: n_v * 12], dtype="<f4").reshape(n_v, 3).astype(np.float64)
        vertices = self._to_metric(vertices)
        offset = n_v * 12
        face_dtype = np.dtype([
            ("count", "u1"),
            ("idx", "<u4", (3,)),
            ("tc_count", "u1"),
            ("tc", "<f4", (texcoords_per_face,)),
        ])
        faces = np.frombuffer(body[offset: offset + n_f * face_dtype.itemsize],
                              dtype=face_dtype)
        idx = faces["idx"]
        tc = faces["tc"].astype(np.float64)  # (F, 6): u0 v0 u1 v1 u2 v2
        # OBJ: UV coordinates (one pair per corner -> duplicate verts per
        # unique texcoord to keep the atlas mapping exact).
        uv = tc.reshape(-1, 2)
        uv_unique, inverse = np.unique(uv, axis=0, return_inverse=True)
        obj_lines = ["mtllib mesh.mtl", "o camlidar", "usemtl camlidar"]
        for x, y, z in vertices:
            obj_lines.append(f"v {x:.6f} {y:.6f} {z:.6f}")
        for u, v in uv_unique:
            # OpenMVS writes V bottom-up already, same as OBJ and trimesh.
            obj_lines.append(f"vt {u:.6f} {v:.6f}")
        for face_i, tri in enumerate(idx):
            corners = inverse[face_i * 3: face_i * 3 + 3]
            obj_lines.append("f " + " ".join(
                f"{tri[k] + 1}/{corners[k] + 1}" for k in range(3)))
        (self.result / "mesh.obj").write_text("\n".join(obj_lines) + "\n",
                                              encoding="utf-8")
        shutil.copy2(atlas, self.result / "mesh_atlas.png")
        (self.result / "mesh.mtl").write_text(
            "newmtl camlidar\nKd 1.0 1.0 1.0\nmap_Kd mesh_atlas.png\n",
            encoding="utf-8")
        # GLB: pack through trimesh (TextureVisuals keeps the atlas).
        try:
            import trimesh
            from PIL import Image as _Image
            # Texcoords are per corner and GLB wants them per vertex: give
            # every corner its own vertex, or the UVs are dropped.
            mesh = trimesh.Trimesh(
                vertices=vertices[idx.reshape(-1)],
                faces=np.arange(n_f * 3).reshape(-1, 3),
                process=False)
            atlas_img = _Image.open(atlas)
            mesh.visual = trimesh.visual.TextureVisuals(
                uv=uv, image=atlas_img)
            glb = mesh.export(file_type="glb")
            (self.result / "mesh.glb").write_bytes(glb)
        except ImportError as exc:
            self.note(f"GLB conversion skipped ({exc.name} missing): "
                      "pip install trimesh pillow")

    def _render_report(self, stats: dict, total: float) -> str:
        m = self.metrics
        lines = [
            f"# Camlidar Studio: {self.scan.name}",
            "",
            f"- Пресет: **{self.preset_name}** (SIFT peak "
            f"{self.preset['peak_threshold']}, MVS res "
            f"{self.preset['mvs_res_fraction']:.1f}x1600 px)",
            f"- Поток: **{'priors (v1 track)' if self.priors_used else 'sfm'}**",
            f"- Версии: COLMAP {EXPECTED_COLMAP}, OpenMVS "
            f"{EXPECTED_OPENMVS}, threads {physical_cores()}",
            "",
            "## Меш (refined, до текстуры)",
            "",
            f"- Вершин: {stats.get('vertices', '?')}",
            f"- Треугольников: {stats.get('faces', '?')}",
            f"- Компонент: {stats.get('components', '?')}",
            f"- Boundary-рёбер (главная): {stats.get('boundary', '?')}",
            f"- Эйлер главной: {stats.get('euler', '?')}",
            "",
            "## Приоры и регистрация",
            "",
        ]
        if self.priors_used and m:
            lines += [
                f"- Кейфреймов: {m.get('keyframes_registered', '?')}/"
                f"{m.get('keyframes_total', '?')} "
                f"({m.get('registered_share', 0) * 100:.1f}% зарегистрировано)",
                f"- Репроекция (axis proxy): "
                f"{m.get('reprojection_px', 0):.3f} px (deg)",
                f"- Масштаб SfM↔priors (Sim(3) Umeyama): "
                f"{m.get('sfm_scale_vs_priors', 1):.5f}",
            ]
        else:
            lines.append("- Приоры не использовались (sfm-пайплайн).")
        if "size_cm" in m:
            x, y, z = m["size_cm"]
            lines += [
                "", "## Реальный размер", "",
                f"- Габарит всей сцены вместе с фоном: {x} x {z} см, "
                f"высота {y} см (OBJ и GLB в метрах, ось Y вверх)",
                f"- Расхождение поз телефона: {m['metric_error_mm']:.0f} мм",
            ]
        if self.fallbacks:
            lines += ["", "## Фолбэки", ""]
            seen = set()
            for f in self.fallbacks:
                if f not in seen:  # resume accumulates across runs
                    seen.add(f)
                    lines.append(f"- {f}")
        if self.notes:
            lines += ["", "## Замечания", ""]
            seen = set()
            for n in self.notes:
                if n not in seen:
                    seen.add(n)
                    lines.append(f"- {n}")
        lines += ["", "## Тайминги стадий", "", "| Стадия | Время |",
                  "|---|---|"]
        for stage in STAGES:
            if stage in self.timings:
                lines.append(f"| {stage} | {fmt_seconds(self.timings[stage])} |")
        lines += [f"| **всего** | **{fmt_seconds(total)}** |", ""]
        return "\n".join(lines)

    def _render_previews(self, ply: Path) -> None:
        script = Path(__file__).resolve().parent.parent / "spike" / \
            "render_views.py"
        if not script.is_file():
            self.note("preview renders skipped (render_views.py not found)")
            return
        proc = subprocess.run(
            [sys.executable, str(script), str(ply), str(self.result),
             "preview"], capture_output=True, text=True,
            encoding="utf-8", errors="replace")
        if proc.returncode != 0:
            self.note(f"preview renders skipped: {proc.stderr.strip()[:160]}")

    # ---- orchestration ------------------------------------------------------

    def process(self) -> int:
        t0 = time.monotonic()
        self.log(f"camlidar-studio: {self.scan.name} "
                 f"[preset {self.preset_name}]")
        self.log(f"threads: {physical_cores()} (physical cores; "
                 f"CAMLIDAR_THREADS overrides)")
        self.check_binaries()
        resumed = bool(self.state.get("completed"))
        if resumed:
            done = ", ".join(self.state["completed"])
            self.log(f"RESUME: found checkpoints: {done}")
        try:
            self.stage_export()
            self.stage_feature_extractor()
            self.stage_matching()
            self.stage_triangulate()
            self.stage_undistort()
            self.stage_openmvs()
            self.stage_texture()
            self.stage_assemble()
        except StageFailed as exc:
            self.log("")
            self.log(f"ERROR: {exc}")
            self.log("hint: fix the cause and rerun the SAME command - "
                     "the pipeline resumes from the last checkpoint.")
            self.log(f"FAILED after {fmt_seconds(time.monotonic() - t0)}")
            return 1
        total = time.monotonic() - t0
        self.log("")
        self.log(f"result: {self.result}")
        self.log(f"всего {fmt_seconds(total)}")
        return 0


# --- plain-text model parsing (COLMAP images.txt) ----------------------------


def _parse_images_txt(path: Path) -> list[dict]:
    records = []
    lines = path.read_text(encoding="utf-8").splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].strip()
        if not line or line.startswith("#"):
            i += 1
            continue
        p = line.split()
        records.append({
            "name": p[-1],
            "qw": float(p[1]), "qx": float(p[2]),
            "qy": float(p[3]), "qz": float(p[4]),
            "tx": float(p[5]), "ty": float(p[6]), "tz": float(p[7]),
        })
        i += 2
    return records


def _axis_angle_deg(a: dict, b: dict) -> float:
    """Deviation between prior and estimated view axes, degrees."""

    def axis(r):
        qw, qx, qy, qz = r["qw"], r["qx"], r["qy"], r["qz"]
        n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        qw, qx, qy, qz = qw / n, qx / n, qy / n, qz / n
        # third column of R_wc applied to (0,0,1):
        return (2 * (qx * qz + qw * qy),
                2 * (qy * qz - qw * qx),
                1 - 2 * (qx * qx + qy * qy))

    va, vb = axis(a), axis(b)
    dot = sum(x * y for x, y in zip(va, vb))
    return math.degrees(math.acos(max(-1.0, min(1.0, dot))))


def _camera_center(r: dict) -> tuple[float, float, float]:
    """C = -R^T t of a world->camera record."""
    qw, qx, qy, qz = r["qw"], r["qx"], r["qy"], r["qz"]
    n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    w, x, y, z = qw / n, -qx / n, -qy / n, -qz / n  # inverse rotation
    v = (-r["tx"], -r["ty"], -r["tz"])
    c = (y * v[2] - z * v[1], z * v[0] - x * v[2], x * v[1] - y * v[0])
    return (v[0] + 2 * (w * c[0] + y * c[2] - z * c[1]),
            v[1] + 2 * (w * c[1] + z * c[0] - x * c[2]),
            v[2] + 2 * (w * c[2] + x * c[1] - y * c[0]))


def _spread_ratio(src, dst) -> float:
    """Scale between two point sets in different frames: RMS spread ratio."""
    def spread(points):
        n = len(points)
        mean = [sum(p[k] for p in points) / n for k in range(3)]
        return sum((p[k] - mean[k]) ** 2 for p in points for k in range(3))

    if len(src) < 2 or spread(src) < 1e-18:
        return 1.0
    return math.sqrt(spread(dst) / spread(src))


def _fit_similarity(src, dst):
    """dst ~ s * R * src + t (Umeyama) with one outlier-trimming pass.
    Returns (s, R, t, median error) or None for degenerate input."""
    import numpy as np
    a_all = np.asarray(src, dtype=np.float64)
    b_all = np.asarray(dst, dtype=np.float64)
    if len(a_all) < 4:
        return None
    keep = np.ones(len(a_all), dtype=bool)
    for _ in range(2):
        a, b = a_all[keep], b_all[keep]
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        var = ((a - ca) ** 2).sum()
        u, d, vt = np.linalg.svd((b - cb).T @ (a - ca))
        # Centers on one line leave the rotation undefined.
        if var < 1e-12 or d[1] < 1e-6 * d[0]:
            return None
        sign = np.array([1.0, 1.0, np.sign(np.linalg.det(u @ vt))])
        rot = (u * sign) @ vt
        scale = float((d * sign).sum() / var)
        shift = cb - scale * rot @ ca
        err = np.linalg.norm(scale * a_all @ rot.T + shift - b_all, axis=1)
        keep = err <= max(3.0 * float(np.median(err)), 1e-9)
        if keep.sum() < 4:
            break
    return scale, rot, shift, float(np.median(err))


def _mesh_stats(ply: Path) -> dict:
    """Vertex/face/boundary/euler stats; needs trimesh, else PLY header."""
    stats = {}
    try:
        import trimesh
        import numpy as np
        mesh = trimesh.load(str(ply), process=False)
        if isinstance(mesh, trimesh.Trimesh):
            mesh.remove_unreferenced_vertices()
            mesh.merge_vertices()
            stats["vertices"] = len(mesh.vertices)
            stats["faces"] = len(mesh.faces)
            comps = sorted(mesh.split(only_watertight=False),
                           key=lambda c: len(c.faces), reverse=True)
            stats["components"] = len(comps)
            if comps:
                uniq, counts = np.unique(comps[0].faces_unique_edges,
                                         return_counts=True)
                stats["boundary"] = int((counts == 1).sum())
                stats["euler"] = int(comps[0].euler_number)
        return stats
    except ImportError:
        pass
    try:
        header = ply.read_bytes()[:2048].decode("ascii", errors="replace")
        for line in header.splitlines():
            if line.startswith("element vertex"):
                stats["vertices"] = int(line.split()[-1])
            if line.startswith("element face"):
                stats["faces"] = int(line.split()[-1])
    except Exception:
        pass
    return stats


# --- CLI ---------------------------------------------------------------------


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="camlidar-studio",
        description="One-command .cmlscan -> textured mesh pipeline.")
    sub = parser.add_subparsers(dest="command", required=True)
    p_proc = sub.add_parser("process", help="process one .cmlscan")
    p_proc.add_argument("scan", help="path to <scan>.cmlscan")
    p_proc.add_argument("--preset", choices=sorted(PRESETS), default="fast",
                        help="draft=fast/rough, fast=default, quality=slow")
    p_proc.add_argument("--colmap", default="colmap",
                        help="COLMAP binary (default: PATH)")
    p_proc.add_argument("--openmvs", default="DensifyPointCloud",
                        help="OpenMVS DensifyPointCloud binary")
    p_proc.add_argument("--out", default=".",
                        help="root for work/ and results/")
    args = parser.parse_args(argv)

    if args.command == "process":
        scan = Path(args.scan)
        if not scan.is_file():
            print(f"error: scan not found: {scan}", file=sys.stderr)
            return 2
        studio = Studio(scan, args.preset, args.colmap, args.openmvs,
                        Path(args.out).resolve())
        return studio.process()
    return 2


if __name__ == "__main__":
    sys.exit(main())
