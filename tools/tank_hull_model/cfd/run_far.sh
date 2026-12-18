#!/bin/bash
# run_far.sh CASE ALPHA END NP [make_case2 args] : far-field run, decomposed, parallel sampling
CASE=$1; ALPHA=$2; END=$3; NP=$4; shift 4
HERE="$(cd "$(dirname "$0")" && pwd)"
. /home/user/venv/bin/activate
. /usr/share/openfoam/etc/bashrc > /dev/null 2>&1
python "$HERE/make_case2.py" "$CASE" --alpha "$ALPHA" --end "$END" --np "$NP" "$@" > /dev/null || exit 1
cd "$CASE"
blockMesh > log.blockMesh 2>&1 && topoSet > log.topoSet 2>&1 && subsetMesh fluid -patch walls -overwrite > log.subsetMesh 2>&1 \
 && topoSet -dict system/topoSetDict.patches > log.topoSet2 2>&1 && createPatch -overwrite > log.createPatch 2>&1 || exit 1
rm -rf 0 && cp -r 0.orig 0 && checkMesh > log.checkMesh 2>&1
python "$HERE/scale_inlet.py" "$CASE" > log.scale
decomposePar -force > log.decomposePar 2>&1 || exit 1
rm -f done; python "$HERE/sample_par.py" "$CASE" --watch > log.sample 2>&1 &
mpirun --allow-run-as-root --oversubscribe -np "$NP" rhoCentralFoam -parallel > log.rhoCentralFoam 2>&1
touch done; wait
