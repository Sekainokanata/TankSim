#!/bin/bash
# Cloud run of the muzzle-brake case (serial). CASE defaults to /home/user/cfd_mb
# (local disk; the shared folder is too slow for 700 writes). See README.md.
CASE=${CASE:-/home/user/cfd_mb}
HERE="$(cd "$(dirname "$0")" && pwd)"
. /home/user/venv/bin/activate
[ -z "$WM_PROJECT_DIR" ] && . /usr/share/openfoam/etc/bashrc > /dev/null 2>&1
cd "$CASE"
[ -d constant/polyMesh ] || { NP=1 bash Allrun_mesh_only 2>/dev/null; }
python "$HERE/scale_inlet.py" "$CASE"
rm -f done; python "$HERE/sample.py" "$CASE" --watch > log.sample 2>&1 &
rhoCentralFoam > log.rhoCentralFoam 2>&1
touch done; wait
