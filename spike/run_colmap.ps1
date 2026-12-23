# =============================================================================
# spike/run_colmap.ps1 - server-side photogrammetry spike over COLMAP.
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
# Usage (PowerShell 5.1+):
#   .\spike\run_colmap.ps1 -Dataset <colmap-dataset-dir> [-Work <dir>] [-CpuOnly]
#
# CPU fallback (no CUDA):
#   .\spike\run_colmap.ps1 -Dataset <dataset> -CpuOnly
#   Patch-match stereo is skipped on CPU (pure COLMAP binary cannot run it);
#   the mesh is built from the sparse model only, which is SLOWER and
#   ROUGHER, but it runs end-to-end without CUDA.
#
# MESHROOM FALLBACK (no COLMAP/CUDA at all) - same frames, GUI pipeline:
#   1. Install Meshroom (https://alicevision.org/#meshroom), default edition.
#   2. Copy <dataset>\images\* (the exported keyframes, byte-identical)
#      into Meshroom's image drop zone. Do NOT add cameras/sensors: the
#      default pipeline starts from Structure-from-Motion.
#   3. Leave every setting default; press Compute.
#   4. When done, export the mesh: right-click "Texturing" node ->
#      "Open Folder" -> *.obj (with *.mtl + *.png beside it).
#   5. Put the exported .obj into <Work>\meshroom\ and reference it as
#      the third column of spike/report.md.
#   (Command-line Meshroom is intentionally NOT used here: the fallback is
#   for machines without any COLMAP binary, where the GUI is the fastest
#   way to get a comparable mesh.)
# =============================================================================

[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$Dataset,

    [string]$Work = "",

    [switch]$CpuOnly,

    [string]$ColmapBin = $env:COLMAP_BIN,
    [ValidateSet("low", "medium", "high", "extreme")]
    [string]$Quality = $env:QUALITY,
    [string]$VocabTreePath = $env:VOCAB_TREE_PATH,
    [int]$MinSeqOverlap = 8,
    [int]$PoissonDepth = 11,
    [string]$GpuIndex = "0"
)

$ErrorActionPreference = "Stop"

# ----------------------------- defaults -------------------------------------
if ([string]::IsNullOrEmpty($ColmapBin)) { $ColmapBin = "colmap" }
if ([string]::IsNullOrEmpty($Quality)) { $Quality = "medium" }
if ([string]::IsNullOrEmpty($Work)) {
    $Work = Join-Path (Split-Path -Parent $Dataset) "colmap-work"
}

$ImagesDir = Join-Path $Dataset "images"
$DbPath = Join-Path $Work "database.db"
$SparseDir = Join-Path $Work "sparse"
$DenseDir = Join-Path $Work "dense"
$MeshDir = Join-Path $Work "mesh"
$LogDir = Join-Path $Work "logs"

function Write-StepLog([string]$Message) {
    Write-Output "[run_colmap] $Message"
}

function Invoke-Step([string]$Name, [scriptblock]$Step) {
    Write-StepLog "step: $Name"
    $logFile = Join-Path $LogDir "$Name.log"
    & $Step 2>&1 | Tee-Object -FilePath $logFile
    if ($LASTEXITCODE -ne 0) {
        throw "step $Name failed (exit $LASTEXITCODE); see $logFile"
    }
}

# ----------------------------- checks ---------------------------------------
if (-not (Get-Command $ColmapBin -ErrorAction SilentlyContinue)) {
    throw "colmap binary not found ('$ColmapBin'). Install COLMAP or set " +
          "-ColmapBin / COLMAP_BIN to the full path."
}
if (-not (Test-Path $ImagesDir)) {
    throw "images dir not found: $ImagesDir - run tools/cmlscan2colmap.py first."
}
if (-not (Test-Path (Join-Path $Dataset "cameras.txt"))) {
    throw "cameras.txt not found: $Dataset - run tools/cmlscan2colmap.py first."
}

if (-not $CpuOnly) {
    $helpText = & $ColmapBin -h 2>&1 | Out-String
    if ($helpText -notmatch "cuda") {
        Write-StepLog "WARNING: this colmap build has no CUDA; forcing CPU fallback."
        $CpuOnly = $true
    }
}

foreach ($dir in @($Work, $SparseDir, $DenseDir, $MeshDir, $LogDir)) {
    if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir | Out-Null }
}
if (Test-Path $DbPath) { Remove-Item $DbPath -Force }
Remove-Item (Join-Path $SparseDir "*") -Force -Recurse -ErrorAction SilentlyContinue
Remove-Item (Join-Path $DenseDir "*") -Force -Recurse -ErrorAction SilentlyContinue
Remove-Item (Join-Path $MeshDir "*") -Force -Recurse -ErrorAction SilentlyContinue

$useGpu = if ($CpuOnly) { "0" } else { "1" }

# ----------------------------- SfM ------------------------------------------
Invoke-Step "feature_extractor" {
    & $ColmapBin feature_extractor `
        --database_path $DbPath `
        --image_path $ImagesDir `
        --ImageReader.camera_model PINHOLE `
        --ImageReader.single_camera 1 `
        --SiftExtraction.use_gpu $useGpu
}

Invoke-Step "sequential_matcher" {
    & $ColmapBin sequential_matcher `
        --database_path $DbPath `
        --SequentialMatching.overlap $MinSeqOverlap `
        --SequentialMatching.quadratic_overlap 1 `
        --SiftMatching.use_gpu $useGpu
}

if (-not [string]::IsNullOrEmpty($VocabTreePath) -and (Test-Path $VocabTreePath)) {
    Invoke-Step "vocab_tree_matcher" {
        & $ColmapBin vocab_tree_matcher `
            --database_path $DbPath `
            --VocabTreeMatching.vocab_tree_path $VocabTreePath
    }
} else {
    Write-StepLog "vocab tree not provided/found - skipping vocab_tree_matcher"
}

Invoke-Step "mapper" {
    & $ColmapBin mapper `
        --database_path $DbPath `
        --image_path $ImagesDir `
        --output_path $SparseDir
}

# Keep pose priors side-by-side for the report comparison.
$priors = Join-Path $Dataset "poses_prior.txt"
if (Test-Path $priors) {
    Copy-Item $priors (Join-Path $Work "poses_prior.txt") -Force
}

# ----------------------------- MVS ------------------------------------------
# Mapper writes sparse models into numbered subfolders (0, 1, ...); pick the
# largest (the last one) - it is the one with the most registered images.
$modelDirs = Get-ChildItem $SparseDir -Directory |
    Where-Object { $_.Name -match "^\d+$" } |
    Sort-Object { [int]$_.Name }
$mapperModel = if ($modelDirs) {
    ($modelDirs | Select-Object -Last 1).FullName
} else {
    $SparseDir
}
Write-StepLog "using mapper model: $mapperModel"

Invoke-Step "image_undistorter" {
    & $ColmapBin image_undistorter `
        --image_path $ImagesDir `
        --input_path $mapperModel `
        --output_path $DenseDir
}

if ($CpuOnly) {
    Write-StepLog "CPU fallback: skipping patch_match_stereo/stereo_fusion (CUDA only)."
    Write-StepLog "Dense reconstruction will be sparse-only; expect a rougher mesh."
    Invoke-Step "poisson_mesher" {
        & $ColmapBin poisson_mesher `
            --input_path (Join-Path $mapperModel "points3D.bin") `
            --output_path (Join-Path $MeshDir "meshed-poisson.ply") `
            --PoissonMeshing.depth $PoissonDepth
    }
} else {
    Invoke-Step "patch_match_stereo" {
        & $ColmapBin patch_match_stereo `
            --workspace_path $DenseDir `
            --workspace_format COLMAP `
            --PatchMatchStereo.geom_consistency true `
            --PatchMatchStereo.quality $Quality `
            --PatchMatchStereo.gpu_index $GpuIndex
    }

    Invoke-Step "stereo_fusion" {
        & $ColmapBin stereo_fusion `
            --workspace_path $DenseDir `
            --workspace_format COLMAP `
            --input_type geometric `
            --output_path (Join-Path $DenseDir "fused.ply")
    }

    Invoke-Step "poisson_mesher" {
        & $ColmapBin poisson_mesher `
            --input_path (Join-Path $DenseDir "fused.ply") `
            --output_path (Join-Path $MeshDir "meshed-poisson.ply") `
            --PoissonMeshing.depth $PoissonDepth
    }
}

# ----------------------------- summary --------------------------------------
Write-StepLog "pipeline finished."
Write-StepLog "  sparse model:   $mapperModel"
Write-StepLog "  dense dir:      $DenseDir"
Write-StepLog "  mesh:           $(Join-Path $MeshDir 'meshed-poisson.ply')"
Write-StepLog "  logs:           $LogDir"
Write-StepLog "Next: open the mesh in MeshLab/CloudCompare, capture the three report"
Write-StepLog "viewpoints (see spike/report.md), fill the numbers/grades table."
