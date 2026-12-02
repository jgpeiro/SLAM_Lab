#!/bin/bash
# Open-source build: yosys (synth_gowin) -> nextpnr-himbaechel -> gowin_pack
# usage: scripts/run_pnr.sh <out_dir>        (run "make" in fw/ first)
set -e
cd "$(dirname "$0")/../rtl"
OUT="../$1"
mkdir -p "$OUT"
YOSYS=${YOSYS:-$(command -v yowasp-yosys || command -v yosys)}          # needs yosys >= 0.40
NEXTPNR=${NEXTPNR:-$(command -v yowasp-nextpnr-himbaechel-gowin || command -v nextpnr-himbaechel)}
SRC="tangprimer20k_top.v soc.v gpu.v slam.v slam_rcu.v slam_lfb.v slam_csm.v slam_gsu.v fpu.v slam_fpu.v encoder.v uart.v picorv32.v"
$YOSYS -q -l "$OUT/synth.log" -p "read_verilog $SRC; \
  synth_gowin -family gw2a -nowidelut -top tangprimer20k_top -json $OUT/slamlab.json; tee -q -o $OUT/stat.txt stat"
$NEXTPNR --json "$OUT/slamlab.json" --write "$OUT/slamlab_pnr.json" --device GW2A-LV18PG256C8/I7 \
  --vopt family=GW2A-18C --vopt cst=tangprimer20k.cst --freq 45 -l "$OUT/pnr.log"
gowin_pack -d GW2A-18C -o "$OUT/slamlab.fs" "$OUT/slamlab_pnr.json"
python3 ../tools/fs_header.py "$OUT/slamlab.fs"       # Gowin-style comment header (part number, device)
grep "Max frequency" "$OUT/pnr.log" | tail -1
echo "bitstream: $OUT/slamlab.fs"
