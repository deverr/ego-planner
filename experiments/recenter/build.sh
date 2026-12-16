#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
D="$PWD/experiments/navigation/build"
O="$PWD/experiments/online"
F="$PWD/experiments/recenter"
S=src/uav_simulator
A=experiments/age/build
mkdir -p "$F/build" "$F/results"
if [ ! -e "$O/build/bridge.o" ] || [ ! -e "$O/build/models.inc" ];then bash "$O/build.sh";fi
source "$D/setup"
incl=("-I$R/include" "-I$R/include/eigen3" -I/usr/include/eigen3 "-I$A" "-I$O/build")
for dir in "$S"/{so3_quadrotor_simulator,Utils/uav_utils,so3_control}/include;do incl+=("-I$dir");done
bin=online
if [[ ${1:-} == screen ]]; then bin=screen; incl+=(-DLIVE -DSCREEN); fi
if [[ ${1:-} == live ]]; then bin=live; incl+=(-DLIVE); fi
if [[ ${1:-} == model ]]; then bin=model; incl+=(-DLIVE -DMODEL); fi
if [[ ${1:-} == prior ]]; then bin=prior; incl+=(-DLIVE -DMODEL -DPRIOR); fi
if [[ ${1:-} == detect ]]; then bin=detect; incl+=(-DLIVE -DMODEL -DDETECT); fi
if [[ ${1:-} == ood ]]; then bin=ood; incl+=(-DLIVE -DMODEL -DOOD); fi
if [[ ${1:-} == filt ]]; then bin=filt; incl+=(-DLIVE -DMODEL -DFILT); fi
if [[ ${1:-} == oodfilt ]]; then bin=oodfilt; incl+=(-DLIVE -DMODEL -DOOD -DFILT); fi
if [[ ${1:-} == blend ]]; then bin=blend; incl+=(-DLIVE -DMODEL -DOOD -DBLEND); fi
incl+=(-I"$PWD/experiments/disturbance" "-I$PWD/experiments/retime")
g++ -O2 -std=c++17 "${incl[@]}" -I"$F/build" -I$S/so3_quadrotor_simulator/include/ode -c "$F/simulate.cpp" -o "$F/build/$bin.o"
g++ -L"$R/lib/x86_64-linux-gnu" -o "$F/build/$bin" "$F/build/$bin.o" "$O/build/bridge.o" \
    "$D"/obj/{grid_map,raycast,bspline_optimizer,dyn_a_star}.o "$A"/{Quadrotor,SO3Control,uniform_bspline}.o \
    -lconsole_bridge -lxmlrpcpp -lboost_filesystem -ltf -ltf2 -ltf2_ros -lmessage_filters \
    -lpcl_filters -lpcl_search -lpcl_kdtree -lpcl_common -lcv_bridge -l:libopencv_core.so.410 \
    -l:libopencv_imgproc.so.410 -lpthread -lroscpp -lroscpp_serialization -lrostime -lrosconsole -lcpp_common
