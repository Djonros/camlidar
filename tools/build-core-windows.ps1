# Builds and tests camlidar_core on this Windows machine.
# Requires: VS Build Tools with C++ workload (vswhere locates it);
# CMake + Ninja bundled with VS are used when not present in PATH.
param(
    [string]$Preset = "win-x64",
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
if (-not (Test-Path -LiteralPath $vswhere)) {
    throw "vswhere not found; install Visual Studio Build Tools with C++ workload"
}
$vsPath = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vsPath) {
    throw "No VS installation with C++ toolset found"
}
& "$vsPath\Common7\Tools\Launch-VsDevShell.ps1" -Arch amd64 -SkipAutomaticLocation

$vsCMake = Join-Path $vsPath "Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
$vsCtest = Join-Path $vsPath "Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\ctest.exe"
$cmake = if (Get-Command cmake -ErrorAction SilentlyContinue) { "cmake" } else { $vsCMake }
$ctest = if (Get-Command ctest -ErrorAction SilentlyContinue) { "ctest" } else { $vsCtest }

$repoRoot = Split-Path -Parent $PSScriptRoot
Set-Location -LiteralPath $repoRoot

& $cmake --preset $Preset
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $cmake --build --preset $Preset
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

if (-not $SkipTests) {
    & $ctest --preset $Preset
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

Write-Output "OK: build ($Preset) complete"
