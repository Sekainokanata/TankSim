#!/bin/bash
# continue a decomposed far-field run from its latest time (samples go to samples.npz; keep earlier parts renamed)
CASE=$1; NP=$2; HERE="$(cd "$(dirname "$0")" && pwd)"
. /home/user/venv/bin/activate; . /usr/share/openfoam/etc/bashrc > /dev/null 2>&1
cd "$CASE"; rm -f done; python "$HERE/sample_par.py" "$CASE" --watch > log.sample2 2>&1 &
mpirun --allow-run-as-root --oversubscribe -np "$NP" rhoCentralFoam -parallel > log.rhoCentralFoam2 2>&1
touch done; wait
