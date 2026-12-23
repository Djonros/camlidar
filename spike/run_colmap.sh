#!/usr/bin/env bash
# =============================================================================
# spike/run_colmap.sh - server-side photogrammetry spike over COLMAP.
#
# Takes a COLMAP dataset produced by tools/cmlscan2colmap.py and runs the
# full MVS pipeline:
#
#   feature_extractor (SIFT) -> sequential_matcher
#     [+ vocab_tree_matcher when VOCAB_TREE_PATH is set and the file exists]
#   -> mapper -> image_undistorter -> patch_match_stereo (quality=medium)
#   -> stereo_fusion -> poisson_mesher
#
# All tunables are the variables in the CONFIG block below; every path can
# be overridden from the environment without editing the script.
#
# Usage:
#   ./spike/run_colmap.sh <colmap-dataset-dir> [work-dir]
#
# CPU fallback (no CUDA):
#   ./spike/run_colmap.sh <dataset> <work> --cpu
#   or: COLMAP_BIN=colmap CPU_ONLY=1 ./spike/run_colmap.sh <dataset>
#   Patch-match stereo is skipped on CPU (pure COLMAP binary cannot run it);
#   the fused point cloud is replaced by stereo_fusion's input substitute:
#   dense points come from the undistorted depth-free path - i.e. the mesh
#   is built from the sparse cloud + image_undistorter output only, which
#   is SLOWER and ROUGHER, but it runs end-to-end without CUDA.
#
# MESHROOM FALLBACK (no COLMAP/CUDA at all) - same frames, GUI pipeline:
#   1. Install Meshroom (https://alicevision.org/#meshroom), default edition.
#   2. Copy <colmap-dataset>/images/* (the exported keyframes, byte-identical)
#      into Meshroom's image drop zone. Do NOT add cameras/sensors: the
#      default pipeline starts from Structure-from-Motion.
#   3. Leave every setting default; press Compute.
#   4. When done, export the mesh: right-click "Texturing" node ->
#      "Open Folder" -> *.obj (with *.mtl + *.png beside it).
#   5. Put the exported .obj into <work-dir>/meshroom/ and reference it as
#      the third column of spike/report.md.
#   (Command-line Meshroom is intentionally NOT used here: the fallback is
#   for machines without any COLMAP binary, where the GUI is the fastest
#   way to get a comparable mesh.)
# =============================================================================

set -euo pipefail

# ----------------------------- CONFIG ---------------------------------------
COLMAP_BIN="${COLMAP_BIN:-colmap}"          # colmap executable
DATASET="${1:?usage: run_colmap.sh <colmap-dataset-dir> [work-dir] [--cpu]}"
WORK="${2:-$(dirname "$DATASET")/colmap-work}"
CPU_ONLY="${CPU_ONLY:-0}"                   # 1 = force CPU fallback
[ "${3:-}" = "--cpu" ] && CPU_ONLY=1
QUALITY="${QUALITY:-medium}"                # patch_match_stereo quality
VOCAB_TREE_PATH="${VOCAB_TREE_PATH:-}"      # optional vocab tree file
MIN_SEQ_OVERLAP="${MIN_SEQ_OVERLAP:-8}"     # sequential matcher overlap
POISSON_DEPTH="${POISSON_DEPTH:-11}"        # poisson_mesher depth
GPU_INDEX="${GPU_INDEX:-0}"                 # CUDA device index

IMAGES_DIR="$DATASET/images"
DB_PATH="$WORK/database.db"
SPARSE_DIR="$WORK/sparse"
DENSE_DIR="$WORK/dense"
MESH_DIR="$WORK/mesh"
LOG_DIR="$WORK/logs"

mkdir -p "$WORK" "$LOG_DIR"

log() { echo "[run_colmap] $*"; }
run_step() { # run_step <name> <args...>
    local name="$1"; shift
    log "step: $name"
    "$@" 2>&1 | tee "$LOG_DIR/$name.log"
}

# ----------------------------- checks ---------------------------------------
command -v "$COLMAP_BIN" >/dev/null 2>&1 \
    || { log "ERROR: colmap binary not found ('$COLMAP_BIN'). \
Install COLMAP or set COLMAP_BIN=/path/to/colmap."; exit 2; }
[ -d "$IMAGES_DIR" ] || { log "ERROR: $IMAGES_DIR not found - run \
tools/cmlscan2colmap.py first."; exit 2; }
[ -f "$DATASET/cameras.txt" ] || { log "ERROR: $DATASET/cameras.txt not \
found - run tools/cmlscan2colmap.py first."; exit 2; }

if [ "$CPU_ONLY" != "1" ] && ! "$COLMAP_BIN" -h 2>&1 | grep -qi cuda; then
    log "WARNING: this colmap build has no CUDA; forcing CPU fallback."
    CPU_ONLY=1
fi

# ----------------------------- SfM ------------------------------------------
rm -rf "$SPARSE_DIR" "$DENSE_DIR" "$MESH_DIR" "$DB_PATH"
mkdir -p "$SPARSE_DIR" "$DENSE_DIR" "$MESH_DIR"

run_step feature_extractor "$COLMAP_BIN" feature_extractor \
    --database_path "$DB_PATH" \
    --image_path "$IMAGES_DIR" \
    --ImageReader.camera_model PINHOLE \
    --ImageReader.single_camera 1 \
    --SiftExtraction.use_gpu $([ "$CPU_ONLY" = "1" ] && echo 0 || echo 1)

run_step sequential_matcher "$COLMAP_BIN" sequential_matcher \
    --database_path "$DB_PATH" \
    --SequentialMatching.overlap "$MIN_SEQ_OVERLAP" \
    --SequentialMatching.quadratic_overlap 1 \
    --SiftMatching.use_gpu $([ "$CPU_ONLY" = "1" ] && echo 0 || echo 1)

if [ -n "$VOCAB_TREE_PATH" ] && [ -f "$VOCAB_TREE_PATH" ]; then
    run_step vocab_tree_matcher "$COLMAP_BIN" vocab_tree_matcher \
        --database_path "$DB_PATH" \
        --VocabTreeMatching.vocab_tree_path "$VOCAB_TREE_PATH"
else
    log "vocab tree not provided/found - skipping vocab_tree_matcher"
fi

run_step mapper "$COLMAP_BIN" mapper \
    --database_path "$DB_PATH" \
    --image_path "$IMAGES_DIR" \
    --output_path "$SPARSE_DIR"

# Keep pose priors side-by-side for the report comparison.
if [ -f "$DATASET/poses_prior.txt" ]; then
    cp "$DATASET/poses_prior.txt" "$WORK/poses_prior.txt"
fi

# ----------------------------- MVS ------------------------------------------
#mapper_model="$(ls -1 "$SPARSE_DIR" | sort -n | tail -1)"
mapper_model="${mapper_model:-$(find "$SPARSE_DIR" -maxdepth 1 -type d \
    -regextype posix-extended -regex '.*/[0-9]+' | sort -V | tail -1)}"
if [ -z "$mapper_model" ]; then mapper_model="$SPARSE_DIR"; fi
log "using mapper model: $mapper_model"

run_step image_undistorter "$COLMAP_BIN" image_undistorter \
    --image_path "$IMAGES_DIR" \
    --input_path "$mapper_model" \
    --output_path "$DENSE_DIR"

if [ "$CPU_ONLY" = "1" ]; then
    log "CPU fallback: skipping patch_match_stereo/stereo_fusion (CUDA only)."
    log "Dense reconstruction will be sparse-only; expect a rougher mesh."
    cp -r "$DENSE_DIR/stereo" "$MESH_DIR/stereo-cpu" 2>/dev/null || true
    # Proceed with the sparse model as the fusion input.
    mkdir -p "$MESH_DIR"
    "$COLMAP_BIN" poisson_mesher \
        --input_path "$DENSE_DIR/stereo/depth_maps" 2>/dev/null \
    || "$COLMAP_BIN" poisson_mesher \
        --input_path "$mapper_model" \
        --output_path "$MESH_DIR/meshed-poisson.ply" \
        --PoissonMeshing.depth "$POISSON_DEPTH" \
        2>&1 | tee "$LOG_DIR/poisson_mesher.log"
else
    run_step patch_match_stereo "$COLMAP_BIN" patch_match_stereo \
        --workspace_path "$DENSE_DIR" \
        --workspace_format COLMAP \
        --PatchMatchStereo.geom_consistency true \
        --PatchMatchStereo.quality "$QUALITY" \
        --PatchMatchStereo.gpu_index "$GPU_INDEX"

    run_step stereo_fusion "$COLMAP_BIN" stereo_fusion \
        --workspace_path "$DENSE_DIR" \
        --workspace_format COLMAP \
        --input_type geometric \
        --output_path "$DENSE_DIR/fused.ply"

    run_step poisson_mesher "$COLMAP_BIN" poisson_mesher \
        --input_path "$DENSE_DIR/fused.ply" \
        --output_path "$MESH_DIR/meshed-poisson.ply" \
        --PoissonMeshing.depth "$POISSON_DEPTH"
fi

# ----------------------------- summary --------------------------------------
log "pipeline finished."
log "  sparse model:   $mapper_model"
log "  dense dir:      $DENSE_DIR"
log "  mesh:           $MESH_DIR/meshed-poisson.ply"
log "  logs:           $LOG_DIR"
log "Next: open the mesh in MeshLab/CloudCompare, capture the three report
viewpoints (see spike/report.md), fill the numbers/grades table."
