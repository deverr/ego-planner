#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
N="$PWD/experiments/online"
D="$PWD/experiments/navigation/build"
mkdir -p "$N/build" "$N/results"
source "$D/setup"
S=src/uav_simulator
A=experiments/age/build
make -C experiments/age build/mixer.inc
incl=("-I$D/inc" "-I$R/include" -I/usr/include/eigen3 -I/usr/include/pcl-1.15 "-I$A" "-I$N/build")
for dir in src/planner/*/include "$S"/{so3_quadrotor_simulator,Utils/uav_utils,so3_control}/include; do
  incl+=("-I$dir")
done
for dir in eigen3 pluginlib class_loader rcutils rcpputils ament_index_cpp pcl-1.15 opencv4; do
  incl+=("-I$R/include/$dir" "-I/usr/include/$dir")
done
if [[ ! -f "$N/build/bridge.o" || "$N/bridge.cpp" -nt "$N/build/bridge.o" || "$N/bridge.h" -nt "$N/build/bridge.o" ]]; then
 g++ -std=c++17 -O2 -DBOOST_BIND_GLOBAL_PLACEHOLDERS -include deque -Wno-narrowing "${incl[@]}" -c "$N/bridge.cpp" -o "$N/build/bridge.o" &
 bridge_pid=$!
fi
if [[ ${1:-} == bridge ]]; then wait; exit; fi
/usr/bin/python3 "$N/export.py"
g++ -std=c++17 -O2 -DBOOST_BIND_GLOBAL_PLACEHOLDERS "${incl[@]}" -c "$N/online.cpp" -o "$N/build/online.o"
if [[ -n ${bridge_pid:-} ]]; then wait "$bridge_pid"; fi
g++ -L"$R/lib/x86_64-linux-gnu" -o "$N/build/online" "$N"/build/{online,bridge}.o \
    "$D"/obj/{grid_map,raycast,bspline_optimizer,dyn_a_star}.o "$A"/{Quadrotor,SO3Control,uniform_bspline}.o \
    -lconsole_bridge -lxmlrpcpp -lboost_filesystem -ltf -ltf2 -ltf2_ros -lmessage_filters \
    -lpcl_filters -lpcl_search -lpcl_kdtree -lpcl_common -lcv_bridge -l:libopencv_core.so.410 \
    -l:libopencv_imgproc.so.410 -lpthread -lroscpp -lroscpp_serialization -lrostime -lrosconsole -lcpp_common
