#!/usr/bin/env python3
"""Fake OpenMVS/COLMAP launcher for CI: dispatches by exe-name.

CI installs this ONE file as colmap.exe / colmap, DensifyPointCloud.exe,
ReconstructMesh.exe, RefineMesh.exe, TextureMesh.exe, InterfaceCOLMAP.exe
(symlinks or copies). The invoked file name picks the subcommand; the
real logic lives in stub_binaries.py next to this file.
"""
import os
import sys
from pathlib import Path

NAME_MAP = {
    "colmap": "colmap",
    "colmap.exe": "colmap",
    "densifypointcloud": "DensifyPointCloud",
    "densifypointcloud.exe": "DensifyPointCloud",
    "reconstructmesh": "ReconstructMesh",
    "reconstructmesh.exe": "ReconstructMesh",
    "refinemesh": "RefineMesh",
    "refinemesh.exe": "RefineMesh",
    "texturemesh": "TextureMesh",
    "texturemesh.exe": "TextureMesh",
    "interfacecolmap": "InterfaceCOLMAP",
    "interfacecolmap.exe": "InterfaceCOLMAP",
}

stub = Path(__file__).resolve().parent / "stub_binaries.py"
invoked = Path(sys.argv[0]).stem.lower()
cmd = NAME_MAP.get(invoked)
if cmd is None:
    print(f"stub launcher: unknown invocation '{invoked}'", file=sys.stderr)
    sys.exit(1)
if cmd == "colmap":
    # COLMAP receives its subcommand as argv[1]; pass through unchanged.
    os.execv(sys.executable, [sys.executable, str(stub)] + sys.argv[1:])
os.execv(sys.executable, [sys.executable, str(stub), cmd] + sys.argv[1:])
