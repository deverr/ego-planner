#!/bin/bash
# Build the ROS-free 3-D gate simulator. Needs Eigen and Boost headers.
#   HEADERS=/opt/homebrew/include bash build3d.sh      (macOS, Homebrew)
#   bash build3d.sh                                   (Debian, /usr/include)
set -euo pipefail
cd "$(dirname "$0")"
H=${HEADERS:-/usr/include}
make -C ../age build/mixer.inc build/Quadrotor.o build/SO3Control.o HEADERS="$H" >/dev/null
mkdir -p ../online/build build
[ -f ../online/build/models.inc ] || python3 ../online/export.py
S=../../src/uav_simulator
g++ -O2 -std=c++17 -DBOOST_BIND_GLOBAL_PLACEHOLDERS -I"$H/eigen3" -I"$H" -I../age/build -I../online/build -Ibuild \
    -I$S/so3_quadrotor_simulator/include -I$S/so3_quadrotor_simulator/include/ode \
    -I$S/so3_control/include -I$S/Utils/uav_utils/include \
    sim3d.cpp ../age/build/Quadrotor.o ../age/build/SO3Control.o -o build/sim3d
