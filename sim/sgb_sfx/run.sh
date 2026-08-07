#!/bin/sh
# Build and run all SGB SFX verification with iverilog, then check captures.
# Usage:  ./run.sh [--wav /path/to/chromatic/wav]
set -e
cd "$(dirname "$0")"

RTL=../../rtl
mkdir -p out

echo "== [1/5] generate sim bank image + record table"
python3 make_sim_hex.py

echo "== [2/5] build testbenches"
iverilog -g2012 -o out/tb_sfx_trig.vvp  -I "$RTL" -I out \
    tb_sfx_trig.v "$RTL/sgb.v" sim_dpram.v
iverilog -g2012 -o out/tb_play.vvp      -I "$RTL" -I out \
    tb_sgb_sfx_play.v "$RTL/sgb_sfx_play.v"
iverilog -g2012 -o out/tb_dl.vvp        -I "$RTL" -I out \
    tb_sfx_bank_dl.v "$RTL/sfx_bank_dl.v"

echo "== [3/5] tb_sfx_trig (sgb.v packet engine -> sfx triggers)"
vvp out/tb_sfx_trig.vvp

echo "== [4/5] tb_sfx_bank_dl (download FSM)"
vvp out/tb_dl.vvp

echo "== [5/5] tb_sgb_sfx_play (full-bank playback; this is the long one)"
vvp out/tb_play.vvp

echo "== check captures (bit-exact BRR reference)"
python3 tb_check.py "$@"
