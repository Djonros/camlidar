#!/usr/bin/env python3
"""Renders PLY meshes from three identical camera viewpoints (report v1/v2/v3)
with flat shading, no texture needed. Output: <out>/v1.png v2.png v3.png."""
import sys
from pathlib import Path

import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


def render(mesh: trimesh.Trimesh, azim: float, elev: float, dist_scale: float,
           path: Path, title: str) -> None:
    fig = plt.figure(figsize=(8, 8), dpi=110)
    ax = fig.add_subplot(111, projection="3d")

    # Simple Lambert shading from a fixed light direction in view space.
    tri_pts = mesh.vertices[mesh.faces]  # (F,3,3)
    normals = mesh.face_normals

    light = np.array([0.4, 0.5, 0.75])
    light = light / np.linalg.norm(light)
    lam = np.clip(normals @ light, 0.0, 1.0)
    base = np.array([0.45, 0.63, 0.85])
    colors = 0.18 + 0.8 * lam[:, None] * base[None, :]

    pc = Poly3DCollection(tri_pts, facecolors=np.clip(colors, 0, 1),
                          edgecolors="none")
    ax.add_collection3d(pc)

    # Uniform viewpoint: center at mesh centroid, distance = scale * radius.
    center = mesh.bounds.mean(axis=0)
    radius = float(np.linalg.norm(mesh.bounds[1] - mesh.bounds[0]) / 2.0)
    dist = radius * dist_scale

    ax.set_xlim(center[0] - radius, center[0] + radius)
    ax.set_ylim(center[1] - radius, center[1] + radius)
    ax.set_zlim(center[2] - radius, center[2] + radius)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(title, fontsize=10)
    # proj_type ortho keeps viewpoints comparable across meshes.
    ax.set_proj_type("ortho")
    fig.tight_layout()
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    mesh_path = Path(sys.argv[1])
    out_dir = Path(sys.argv[2])
    label = sys.argv[3] if len(sys.argv) > 3 else mesh_path.stem
    out_dir.mkdir(parents=True, exist_ok=True)

    mesh = trimesh.load(mesh_path, process=False)
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        print(f"SKIP {mesh_path.name}: no faces (point cloud)")
        return 0
    mesh.remove_unreferenced_vertices()

    print(f"{mesh_path.name}: {len(mesh.vertices)} v / {len(mesh.faces)} f, "
          f"extent {np.round(mesh.extents, 3)}")

    views = [
        ("v1", 0.0, 0.0),      # front
        ("v2", 45.0, 30.0),    # 3/4 from above
        ("v3", 180.0, 30.0),   # opposite side
    ]
    for name, azim, elev in views:
        render(mesh, azim, elev, 3.0, out_dir / f"{label}-{name}.png",
               f"{label} · {name} ({len(mesh.faces)} faces)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
