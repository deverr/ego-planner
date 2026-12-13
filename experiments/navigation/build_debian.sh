#!/usr/bin/env bash
# Debian 13 amd64, bash, g++, make, Python 3, apt with trixie lists.
# All downloads and extractions go under an unprivileged build directory.
set -euo pipefail
cd "$(dirname "$0")/../.."
N="$PWD/experiments/navigation"
D="$N/build"
S=src/uav_simulator
mkdir -p "$D"/{archives/partial,extra,env,inc,py,bin,obj}
if [[ ! -f "$D/ready" ]]; then
  if [[ "$(dpkg --print-architecture)" != amd64 ]] || ! grep -q 'VERSION_CODENAME=trixie' /etc/os-release; then
    echo 'Requires Debian 13 amd64' >&2
    exit 1
  fi
  apt-get -o Dir::Cache::archives="$D/archives" -o Dir::Cache::pkgcache="" \
    -o Dir::Cache::srcpkgcache="" -y --download-only --no-install-recommends install \
    python3-roslaunch python3-rospy libnodeletlib-dev libtf-dev libnav-msgs-dev \
    libsensor-msgs-dev python3-gencpp ros-geometry-msgs python3-genpy python3-nav-msgs \
    python3-sensor-msgs libeigen3-dev cmake libpcl-common1.15 libpcl-kdtree1.15 \
    libpcl-search1.15 libpcl-filters1.15 libopencv-core410 libopencv-imgproc410 libcv-bridge2d
  (cd "$D/extra" && apt-get download libpcl-dev libpcl-conversions-dev libpcl-ros-dev \
    libopencv-core-dev libopencv-imgproc-dev libcv-bridge-dev libopencv-highgui-dev \
    libopencv-imgcodecs-dev libflann-dev libvisualization-msgs-dev libpcl-msgs-dev \
    libmessage-filters-dev libeigen3-dev python3-gencpp python3-genpy ros-geometry-msgs ros-std-msgs)
  for f in "$D"/{archives,extra}/*.deb; do
    if [[ -f "$f" ]]; then dpkg-deb -x "$f" "$D/env"; fi
  done
  touch "$D/ready"
fi
cat >"$D/setup" <<SETUP
export R="$D/env/usr"
export LD_LIBRARY_PATH="\$R/lib/x86_64-linux-gnu:\$R/lib"
export PYTHONPATH="$D/py:\$R/lib/python3/dist-packages"
export ROS_PACKAGE_PATH="\$R/share:$PWD/src:$PWD/experiments"
export PATH="\$R/bin:/usr/bin:\$PATH"
SETUP
source "$D/setup"
for pkg in ego_planner quadrotor_msgs; do
  if [[ $pkg = ego_planner ]]; then
    m=$PWD/src/planner/plan_manage/msg
    messages=(Bspline DataDisp)
  else
    m=$PWD/$S/Utils/quadrotor_msgs/msg
    messages=(AuxCommand Corrections PositionCommand SO3Command)
  fi
  mkdir -p "$D/inc/$pkg"
  options=(-p "$pkg" "-Igeometry_msgs:$R/share/geometry_msgs/msg" "-Istd_msgs:$R/share/std_msgs/msg" "-I$pkg:$m")
  for name in "${messages[@]}"; do
    python3 "$R/lib/gencpp/gen_cpp.py" "${options[@]}" -o "$D/inc/$pkg" -e "$R/share/gencpp" "$m/$name.msg"
  done
done
p="$D/py/quadrotor_msgs/msg"
mkdir -p "$p"
touch "$p/../__init__.py"
python3 "$R/lib/genpy/genmsg_py.py" "${options[@]}" -o "$p" "$m/PositionCommand.msg"
echo 'from ._PositionCommand import *' >"$p/__init__.py"
make -C experiments/age -B HEADERS="$R/include" build/Quadrotor.o build/SO3Control.o build/uniform_bspline.o
a=$PWD/experiments/age/build
incl=("-I$D/inc" "-I$R/include" -I/usr/include/eigen3 -I/usr/include/pcl-1.15
      "-I$S/so3_control/src" "-I$S/so3_quadrotor_simulator/include/ode")
for dir in src/planner/*/include "$S"/{mockamap,so3_quadrotor_simulator,Utils/uav_utils,so3_control}/include; do
  incl+=("-I$dir")
done
for dir in eigen3 pluginlib class_loader rcutils rcpputils ament_index_cpp pcl-1.15 opencv4; do
  incl+=("-I$R/include/$dir" "-I/usr/include/$dir")
done
for src in "$N/standalone.cpp" "$S"/{so3_quadrotor_simulator/src/quadrotor_simulator_so3,local_sensing/src/pointcloud_render_node,mockamap/src/*}.cpp \
    src/planner/{plan_env,path_searching,plan_manage,traj_utils}/src/*.cpp src/planner/bspline_opt/src/bspline_optimizer.cpp; do
  echo "$src"
  g++ -std=c++17 -O1 -DBOOST_BIND_GLOBAL_PLACEHOLDERS -include deque -Wno-narrowing \
    "${incl[@]}" -c "$src" -o "$D/obj/$(basename "$src" .cpp).o"
done
cd "$D/obj"
linknode() {
  local node=$1
  shift
  g++ -L"$R/lib/x86_64-linux-gnu" -o "$D/bin/$node" "$@" -lconsole_bridge -lxmlrpcpp \
    -lboost_filesystem -ltf -ltf2 -ltf2_ros -lmessage_filters -lpcl_filters -lpcl_search \
    -lpcl_kdtree -lpcl_common -lcv_bridge -l:libopencv_core.so.410 -l:libopencv_imgproc.so.410 \
    -lpthread -lroscpp -lroscpp_serialization -lrostime -lrosconsole -lnodeletlib \
    -lclass_loader -lrcutils -lboost_thread -lcpp_common
}
linknode so3_control standalone.o "$a/SO3Control.o"
linknode quadrotor_simulator_so3 quadrotor_simulator_so3.o "$a/Quadrotor.o"
linknode pcl_render_node pointcloud_render_node.o
linknode mockamap_node {mockamap,perlinnoise,maps,ces_randommap}.o
linknode traj_server traj_server.o "$a/uniform_bspline.o"
linknode ego_planner_node {ego_planner_node,ego_replan_fsm,planner_manager,grid_map,raycast,polynomial_traj,planning_visualization,bspline_optimizer,dyn_a_star}.o "$a/uniform_bspline.o"
