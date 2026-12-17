#!/bin/bash
# Dùng: vl.sh <lint|sim> <thư_mục_dự_án>   (chạy trong WSL; build ở ~/orion_build để nhanh)
set -u
MODE=$1; SRC=$(realpath "$2"); NAME=$(basename "$SRC"); W=${ORION_WSL_BUILD_DIR:-"$HOME/orion_build"}/$NAME
TPL=$(dirname "$(realpath "$0")")/../template
rm -rf "$W"; mkdir -p "$W"; cp -r "$SRC"/. "$W"/; cd "$W"
if [ "$MODE" = lint ] || [ "$MODE" = lint-wrapper ]; then
  echo "------------------> LINT CHECK <------------------"
  if [ "$MODE" = lint-wrapper ]; then
    exec verilator --lint-only -Wall --top-module wrapper -f filelist quartus/wrapper.sv 2>&1
  fi
  verilator --lint-only -Wall -f filelist 2>&1
  exit ${PIPESTATUS[0]}
fi
if [ "$MODE" = live ]; then
  PORTS=$(realpath "$3"); TOP=${4:-wrapper}
  mkdir -p test; cp "$TPL/test/live.cpp" test/live.cpp; cp "$PORTS" test/live_ports.h
  verilator -Wall -Wno-fatal --x-initial 0 --cc --exe --build --trace --assert --top-module "$TOP" -Mdir obj     -CFLAGS "-I$W/test" -f filelist quartus/wrapper.sv test/live.cpp > build.log 2>&1 || { cat build.log >&2; exit 2; }
  exec ./obj/V$TOP
fi
echo "-------------------> BUILD <----------------------"
cp "$TPL/test/tb_top.cpp" test/tb_top.cpp
verilator -Wall -Wno-fatal --cc --exe --build --trace --assert --top-module top -Mdir obj \
  -CFLAGS "-I$W/test" -f filelist top.sv test/tb_top.cpp > build.log 2>&1 || { cat build.log; exit 2; }
echo "-----------------> SIMULATING <-------------------"
./obj/Vtop 2>&1; RC=$?
cp waveform.vcd "$SRC/waveform.vcd" 2>/dev/null
exit $RC
