#!/bin/bash
# continue run_far.sh from decomposePar (case already meshed)
CASE=$1; NP=$2; HERE="$(cd "$(dirname "$0")" && pwd)"
. /home/user/venv/bin/activate; . /usr/share/openfoam/etc/bashrc > /dev/null 2>&1
cd "$CASE"; decomposePar -force > log.decomposePar 2>&1 || exit 1
rm -f done; python "$HERE/sample_par.py" "$CASE" --watch > log.sample 2>&1 &
mpirun --allow-run-as-root --oversubscribe -np "$NP" rhoCentralFoam -parallel > log.rhoCentralFoam 2>&1
touch done; wait
