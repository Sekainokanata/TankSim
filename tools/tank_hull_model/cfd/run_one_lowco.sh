#!/bin/bash
# run_one.sh CASE ALPHA END BOX(3) RADII... : mesh + serial run + sampling (cloud sweep)
CASE=$1; ALPHA=$2; END=$3; shift 3
HERE="$(cd "$(dirname "$0")" && pwd)"
. /home/user/venv/bin/activate
. /usr/share/openfoam/etc/bashrc > /dev/null 2>&1
python "$HERE/make_case2_lowco.py" "$CASE" --alpha "$ALPHA" --end "$END" --np 1 "$@" > /dev/null || exit 1
cd "$CASE"
blockMesh > log.blockMesh 2>&1 && topoSet > log.topoSet 2>&1 && subsetMesh fluid -patch walls -overwrite > log.subsetMesh 2>&1 \
 && topoSet -dict system/topoSetDict.patches > log.topoSet2 2>&1 && createPatch -overwrite > log.createPatch 2>&1 || exit 1
rm -rf 0 && cp -r 0.orig 0 && checkMesh > log.checkMesh 2>&1
python "$HERE/scale_inlet.py" "$CASE" > log.scale
rm -f done; python "$HERE/sample.py" "$CASE" --watch > log.sample 2>&1 &
rhoCentralFoam > log.rhoCentralFoam 2>&1
touch done; wait
