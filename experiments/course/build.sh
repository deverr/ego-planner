#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
D="$PWD/experiments/navigation/build"
O="$PWD/experiments/online"
F="$PWD/experiments/course"
S=src/uav_simulator
A=experiments/age/build
mkdir -p "$F/build" "$F/results"
if [ ! -e "$O/build/bridge.o" ] || [ ! -e "$O/build/models.inc" ];then bash "$O/build.sh";fi
PY=$(command -v python3)
source "$D/setup"
incl=("-I$R/include" "-I$R/include/eigen3" -I/usr/include/eigen3 "-I$A" "-I$O/build")
for dir in "$S"/{so3_quadrotor_simulator,Utils/uav_utils,so3_control}/include;do incl+=("-I$dir");done
bin=course
if [[ ! -s "$F/build/reference.o" || "$F/reference.cpp" -nt "$F/build/reference.o" || "$F/reference.h" -nt "$F/build/reference.o" ]]; then
  g++ -O2 -std=c++14 -I"$F/third_party" -I"$R/include/eigen3" -I/usr/include/eigen3 -c "$F/reference.cpp" -o "$F/build/reference.o"
fi
if [[ ${1:-} == reference ]]; then exit 0; fi
(cd "$F" && PYTHONPATH=../recenter "$PY" -c 'import json,fit; fit.export(json.load(open("../recenter/results/models.json")))')
incl+=(-DLIVE)
incl+=(-I"$PWD/experiments/disturbance" "-I$PWD/experiments/retime")
g++ -O2 -std=c++17 "${incl[@]}" -I"$F/build" -I$S/so3_quadrotor_simulator/include/ode -c "$F/simulate.cpp" -o "$F/build/$bin.o"
g++ -L"$R/lib/x86_64-linux-gnu" -o "$F/build/$bin" "$F/build/$bin.o" "$F/build/reference.o" "$O/build/bridge.o" \
    "$D"/obj/{grid_map,raycast,bspline_optimizer,dyn_a_star}.o "$A"/{Quadrotor,SO3Control,uniform_bspline}.o \
    -lconsole_bridge -lxmlrpcpp -lboost_filesystem -ltf -ltf2 -ltf2_ros -lmessage_filters \
    -lpcl_filters -lpcl_search -lpcl_kdtree -lpcl_common -lcv_bridge -l:libopencv_core.so.410 \
    -l:libopencv_imgproc.so.410 -lpthread -lroscpp -lroscpp_serialization -lrostime -lrosconsole -lcpp_common
