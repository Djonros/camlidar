#!/usr/bin/env python3
"""Studio orchestration tests against stub binaries.

Covers the CI DoD:
  - stage order matches the spec (probe log);
  - checkpoints: a rerun skips completed stages;
  - resume: killing the pipeline mid-densify continues from densify,
    NOT from zero;
  - the log format: stage lines, timings, the final 'всего мм:сс';
  - the results contract: mesh.obj/.mtl/atlas + mesh.glb + report.md
    with the required sections and preview files.
"""
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

if sys.stdout.encoding and sys.stdout.encoding.lower() not in ("utf-8",
                                                              "utf8"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
STUDIO = ROOT / "tools" / "camlidar_studio.py"
FIXTURE = ROOT / "tools" / "make_test_cmlscan.py"
EXPORTER = ROOT / "tools" / "cmlscan2colmap.py"

failures = 0


def check(name: str, ok: bool, detail: str = "") -> None:
    global failures
    print(f"[{'ok' if ok else 'FAIL'}] {name}"
          + (f" - {detail}" if detail and not ok else ""))
    if not ok:
        failures += 1


def make_stub_bins(bin_dir: Path) -> None:
    """Launcher + dispatch logic installed under every binary name."""
    bin_dir.mkdir(parents=True, exist_ok=True)
    launcher = (HERE / "stub_launcher.py").read_text(encoding="utf-8")
    shutil.copy2(HERE / "stub_binaries.py", bin_dir / "stub_binaries.py")
    for name in ("colmap", "colmap.exe",
                 "DensifyPointCloud", "DensifyPointCloud.exe",
                 "ReconstructMesh", "ReconstructMesh.exe",
                 "RefineMesh", "RefineMesh.exe",
                 "TextureMesh", "TextureMesh.exe",
                 "InterfaceCOLMAP", "InterfaceCOLMAP.exe"):
        (bin_dir / name).write_text(launcher, encoding="utf-8")


def fixture(path: Path) -> Path:
    subprocess.run(
        [sys.executable, str(FIXTURE), str(path), "--version", "1"],
        check=True, capture_output=True)
    return path


def run_studio(scan: Path, out: Path, env: dict, timeout: int = 300):
    e = os.environ.copy()
    e.update(env)
    e["PYTHONIOENCODING"] = "utf-8"
    return subprocess.run(
        [sys.executable, str(STUDIO), "process", str(scan),
         "--preset", "fast", "--out", str(out),
         "--colmap", str(out / "bin" / "colmap"),
         "--openmvs", str(out / "bin" / "DensifyPointCloud")],
        capture_output=True, text=True, timeout=timeout, env=e,
        encoding="utf-8", errors="replace")


def read_probe(work: Path) -> list[str]:
    """Stub probe entries from every subdir in true global call order:
    each probe line is '<unix-ts> <stage>'."""
    entries: list[tuple[float, str]] = []
    for probe in work.rglob("camlidar_stub_probe.log"):
        for line in probe.read_text().splitlines():
            if not line.strip():
                continue
            ts, name = line.split(" ", 1)
            entries.append((float(ts), name))
    entries.sort(key=lambda e: e[0])
    return [name for _, name in entries]


def main() -> int:
    base = Path(__file__).resolve().parent / "studio_run"
    shutil.rmtree(base, ignore_errors=True)
    base.mkdir(parents=True)
    make_stub_bins(base / "bin")
    scan = fixture(base / "scan.cmlscan")

    env = {
        "CAMLIDAR_STUB_SLEEP": "0",
        "CAMLIDAR_THREADS": "4",
        "PYTHONPATH": str(HERE),
        "PYTHONIOENCODING": "utf-8",
    }

    # ---- run 1: full pipeline against stubs -----------------------------
    r1 = run_studio(scan, base, env)
    check("stub pipeline exits 0", r1.returncode == 0,
          r1.stdout[-400:] + r1.stderr[-400:])
    work = base / "work" / "scan"
    order = read_probe(work)
    expected = ["feature_extractor", "matches_importer",
                "geometric_verifier", "mapper", "model_to_txt",
                "image_undistorter", "interface_colmap",
                "densify", "mesh", "refine", "texture"]
    check("stage order", order == expected, f"got {order}")

    result = base / "results" / "scan"
    check("results/ exists", result.is_dir())
    for name in ("mesh_obj" if False else None,):
        pass
    obj = list(result.glob("*.obj"))
    check("result: mesh.obj", len(obj) == 1)
    check("result: mtl", len(list(result.glob("*.mtl"))) == 1)
    check("result: texture atlas png", len(list(result.glob("*.png"))) >= 1)
    check("result: mesh.glb", (result / "mesh.glb").is_file())
    check("result: report.md", (result / "report.md").is_file())
    check("result: log.txt", (result / "log.txt").is_file())
    previews = list(result.glob("preview-*.png"))
    check("result: 3 previews (skipped without Pillow is a note)",
          len(previews) in (0, 3))
    report = (result / "report.md").read_text(encoding="utf-8")
    for token in ("Вершин", "Треугольников", "Компонент", "Boundary",
                  "Эйлер", "Кейфреймов", "Масштаб SfM↔priors", "Тайминги",
                  "всего", "Пресет: **fast**"):
        check(f"report contains '{token}'", token in report)

    log_text = (result / "log.txt").read_text(encoding="utf-8")
    for token in ("> export", "> feature_extractor", "> densify",
                  "> texture", "COLMAP 4.2.1", "OpenMVS",
                  "FALLBACK:", "threads: 4", "всего "):
        check(f"log contains '{token}'", token in log_text)
    last = log_text.rstrip().splitlines()[-1]
    check("log final total 'всего мм:сс'",
          last.startswith("[") and "всего " in last and ":" in last,
          last)

    # ---- run 2: full rerun - every stage is a checkpoint hit ------------
    r2 = run_studio(scan, base, env)
    check("rerun exits 0", r2.returncode == 0, r2.stderr[-300:])
    order2 = read_probe(work)
    check("rerun: stubs NOT called again (all checkpoints hit)",
          order2 == order,
          f"before {len(order)}, after {len(order2)}")
    check("rerun log has checkpoint lines",
          log_text is not None and
          (result / "log.txt").read_text(encoding="utf-8").count(
              "checkpoint hit, skipping") >= len(expected))    # ---- run 3: kill mid-densify, then resume ---------------------------
    resume_base = Path(__file__).resolve().parent / "studio_resume"
    shutil.rmtree(resume_base, ignore_errors=True)
    resume_base.mkdir(parents=True)
    make_stub_bins(resume_base / "bin")
    scan2 = fixture(resume_base / "scan.cmlscan")
    slow_env = dict(env, CAMLIDAR_STUB_SLEEP="4",
                    CAMLIDAR_STUB_FAIL_DENSIFY="1")
    killed = subprocess.Popen(
        [sys.executable, str(STUDIO), "process", str(scan2),
         "--preset", "fast", "--out", str(resume_base),
         "--colmap", str(resume_base / "bin" / "colmap"),
         "--openmvs", str(resume_base / "bin" / "DensifyPointCloud")],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env={
            **os.environ, **slow_env})
    # Wait until densify has STARTED (probe file), then kill the tree.
    resume_work = resume_base / "work" / "scan"
    deadline = time.time() + 120
    while time.time() < deadline:
        if "densify" in " ".join(read_probe(resume_work)):
            break
        time.sleep(0.3)
    time.sleep(1.0)  # let it die inside densify, not before
    killed.kill()
    killed.wait(timeout=60)
    state = json.loads((resume_base / "work" / "scan" / "state.json")
                       .read_text(encoding="utf-8"))
    check("state before resume: priors stages completed",
          {"export", "feature_extractor", "triangulate", "undistort"}
          <= set(state.get("completed", [])),
          str(state.get("completed")))
    check("state: densify NOT completed", "densify" not in state["completed"])

    resume_env = dict(env, CAMLIDAR_STUB_SLEEP="0")
    r3 = run_studio(scan2, resume_base, resume_env)
    check("resume exits 0", r3.returncode == 0, r3.stdout[-400:])
    order3 = read_probe(resume_work)
    # DoD semantics: the resume continues FROM the checkpoint - the stages
    # before densify are not re-run, densify completes. (The killed stub
    # may or may not have written its probe before dying; the exact count
    # is 1 or 2 depending on that race.)
    check("resume: densify ran at most twice",
          order3.count("densify") in (1, 2),
          f"densify count {order3.count('densify')}")
    final_state = json.loads(
        (resume_work / "state.json").read_text(encoding="utf-8"))
    check("resume: densify completed", "densify" in
          final_state.get("completed", []))
    check("resume: export/extractor NOT re-run",
          order3.count("feature_extractor") == 1
          and order3.count("mapper") == 1)
    resume_log = (resume_base / "results" / "scan" / "log.txt").read_text(
        encoding="utf-8")
    check("resume log announces RESUME", "RESUME: found checkpoints" in
          resume_log)

    print()
    if failures:
        print(f"FAILURES: {failures}")
        return 1
    print("studio orchestration tests: all ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
