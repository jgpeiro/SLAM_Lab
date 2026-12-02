#!/bin/sh
# Builds and runs a testbench with Verilator 5.
#   scripts/run_tb.sh slam [jobs] [seed] [opmask]   SLAM engine against host/slam_model.c
#   scripts/run_tb.sh gpu  [lists] [seed]           renderer against host/raster.c
#   scripts/run_tb.sh soc  [frames] [script]        whole SoC with the firmware (fw must be built)
#   scripts/run_tb.sh fpu  [ops]                    CPU floating-point unit against fw/fp.c
#   scripts/run_tb.sh enc                           encoder decoder (Icarus Verilog)
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT/rtl"
V="verilator --cc --exe --build -O3 -Wno-fatal -Wno-WIDTH -Wno-lint -Wno-style -Wno-BLKSEQ"
CF="-O2 -DHOST -I$ROOT/host -I$ROOT/fw"
ENG="slam.v slam_rcu.v slam_lfb.v slam_csm.v slam_gsu.v"
case "$1" in
slam)
    $V --public-flat-rw --top-module slam -Mdir "$ROOT/build/tbslam" $ENG "$ROOT/tb/tb_slam.cpp" \
       "$ROOT/host/slam_model.c" "$ROOT/fw/fp.c" -CFLAGS "$CF" -o "$ROOT/build/tbslam/tbslam" >/dev/null
    "$ROOT/build/tbslam/tbslam" "${2:-300}" "${3:-7}" ${4:+"$4"} ;;
gpu)
    $V --public-flat-rw --top-module gpu_wrap -Mdir "$ROOT/build/tbgpu" gpu.v "$ROOT/tb/gpu_wrap.v" "$ROOT/tb/tb_gpu.cpp" \
       "$ROOT/host/raster.c" -CFLAGS "$CF" -o "$ROOT/build/tbgpu/tbgpu" >/dev/null
    "$ROOT/build/tbgpu/tbgpu" -random "${2:-100}" "${3:-21}" ;;
soc)
    S=${3:-tb/short.txt}; case "$S" in /*) ;; *) S="$ROOT/$S" ;; esac
    $V --public-flat-rw --top-module soc -Mdir "$ROOT/build/tbsoc" soc.v gpu.v $ENG fpu.v slam_fpu.v picorv32.v encoder.v uart.v \
       "$ROOT/tb/tb_soc.cpp" "$ROOT/host/raster.c" -CFLAGS "$CF" -o "$ROOT/build/tbsoc/tbsoc" >/dev/null
    "$ROOT/build/tbsoc/tbsoc" "${2:-300}" "$ROOT/build/lcd.raw" "$S" 1 ;;
fpu)
    $V --top-module fpu -Mdir "$ROOT/build/tbfpu" fpu.v slam_fpu.v "$ROOT/tb/tb_fpu_pcpi.cpp" "$ROOT/fw/fp.c" \
       -CFLAGS "$CF" -o "$ROOT/build/tbfpu/tbfpu" >/dev/null
    "$ROOT/build/tbfpu/tbfpu" "${2:-500000}" ;;
enc)
    iverilog -g2005 -o "$ROOT/build/tbenc" "$ROOT/tb/tb_encoder.v" encoder.v && vvp "$ROOT/build/tbenc" ;;
*)
    echo "usage: $0 slam|gpu|soc|fpu|enc [args]"; exit 1 ;;
esac
