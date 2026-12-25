#!/usr/bin/env bash
# Camlidar Studio drag&drop wrapper (Linux/macOS): associate .cmlscan with
# this script in the file manager, or drop the file onto a terminal running
# `./camlidar-studio.sh <scan.cmlscan>`. Requires python3 on PATH; COLMAP
# and OpenMVS on PATH (override with COLMAP_BIN / OPENMVS_BIN env vars).

set -u

SCRIPTDIR="$(cd "$(dirname "$0")" && pwd)"
PYTHON="${PYTHON:-python3}"
COLMAP_BIN="${COLMAP_BIN:-colmap}"
OPENMVS_BIN="${OPENMVS_BIN:-DensifyPointCloud}"

if ! command -v "$PYTHON" >/dev/null 2>&1; then
    echo "python3 not found on PATH - install Python 3.10+ (python.org or"
    echo "your package manager)."
    read -r -p "Press Enter to close..."
    exit 1
fi

"$PYTHON" "$SCRIPTDIR/camlidar_studio.py" process "$@"
RC=$?
echo
if [ $RC -eq 0 ]; then
    echo "Done. Results are in results/ - this window can be closed."
else
    echo "Processing FAILED (rc=$RC). Read the log lines above."
fi
read -r -p "Press Enter to close..."
exit $RC
