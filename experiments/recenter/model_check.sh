#!/bin/bash
# ROS-free check of model.h. Needs Eigen and Boost headers, nothing else.
# HEADERS defaults to /usr/include (Debian); on macOS with Homebrew use
#   HEADERS=/opt/homebrew/include bash model_check.sh
set -euo pipefail
cd "$(dirname "$0")"
H=${HEADERS:-/usr/include}
make -C ../age build/mixer.inc build/Quadrotor.o build/SO3Control.o HEADERS="$H" >/dev/null
S=../../src/uav_simulator
mkdir -p ../online/build
[ -f ../online/build/models.inc ] || python3 ../online/export.py
mkdir -p build
g++ -O2 -std=c++17 -DBOOST_BIND_GLOBAL_PLACEHOLDERS -I"$H/eigen3" -I"$H" -I../age/build -I../online/build \
    -I$S/so3_quadrotor_simulator/include -I$S/so3_quadrotor_simulator/include/ode \
    -I$S/so3_control/include -I$S/Utils/uav_utils/include \
    model_check.cpp ../age/build/Quadrotor.o ../age/build/SO3Control.o -o build/model_check
./build/model_check > build/model_check.csv
