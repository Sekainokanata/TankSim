#!/bin/bash
# Coarse cloud run (see README.md 4). Logs in raw/run_*.log
. /home/user/venv/bin/activate
cd "$(dirname "$0")"
export NUMBA_NUM_THREADS=${NUMBA_NUM_THREADS:-4}
F_A="25 31.5 40 50 63 80 100 125"
[ -f raw/az000_h400_f0025.00.npz ] && F_A0="31.5 40 50 63 80 100 125" || F_A0="$F_A"
python -u run_bem.py --az 0   --h 0.4 --f $F_A0       > raw/run_az000_h400.log 2>&1
python -u run_bem.py --az 0   --h 0.2 --f 160 200 250 > raw/run_az000_h200.log 2>&1
python -u run_bem.py --az 180 --h 0.4 --f $F_A        > raw/run_az180_h400.log 2>&1
python -u run_bem.py --az 90  --h 0.4 --f 31.5 63 125 > raw/run_az090_h400.log 2>&1
python -u run_bem.py --az 270 --h 0.4 --f 31.5 63 125 > raw/run_az270_h400.log 2>&1
echo done > raw/run_cloud.done
