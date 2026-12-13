# EGO-Planner fork · Flight through narrow gaps

How much room does a quadrotor need when its position estimate arrives late? This research fork of [ZJU FAST Lab’s EGO-Planner](https://github.com/ZJU-FAST-Lab/ego-planner) tests how tracking error changes the clearance that a planned path leaves in flight.

[Experiment report · 中文](experiments/course/Findings.md) · [Prior work · 文献核查](experiments/course/PriorArt.md) · [Planner code](experiments/course/simulate.cpp) · [Validation data](experiments/course/results/confirm) · [Reproduce the experiments](experiments/course/README.md)

![Rendering of the recorded approach to gate 3 on map 10471. The corrected path clears the post by 7.64 mm. MINCO overlaps it by 5.94 mm.](experiments/showcase/gate.jpg)

*Simulation replay from recorded XY positions. The aircraft and vertical scene are illustrative. The numbers are minimum clearances over the full third crossing.* [How the images were made](experiments/showcase/README.md)

## Two corrections before each gate

The planner starts with a smooth cubic B-spline through the gate center. At 1.45 s and 1.70 s into each four-second segment, it uses the measurements received so far to predict which side will have less clearance. It shifts the unexecuted part of the curve and rechecks obstacle and motion constraints. The controller, vehicle state and message queue carry over across all three gates.

![Aligned replay of all three openings. MINCO enters the gray contact zone at gate 3 while the corrected path remains inside the opening.](experiments/showcase/crossings.gif)

The panels line up the two paths by distance to each gate. In this selected example, gate 3 leaves **38.7 mm** after subtracting the vehicle diameter. Orange crosses into the gray contact zone. Teal stays clear. The simulation measures geometric contact and continues without modeling an impact.

## Does the gain hold on new maps?

On **486 new maps** with newly recorded ROS 1 timing traces, the corrected spline safely finished **1,329 of 1,458 missions**. Fixed-time MINCO finished **1,254**. The paired improvement was **5.14 percentage points** (95% bootstrap interval 3.43–6.86). Each map ran with 0, 50 and 100 ms of extra feedback delay. The interval treats the three runs as one map.

![Safe completion rises from 86.01% to 91.15%. The mean clearance advantage falls from 2.57 mm at zero extra delay to 0.58 mm at 100 ms.](experiments/showcase/validation.png)

The corrected spline prevented 112 failures and introduced 37. All failures in this comparison were contacts. **The clearance advantage shrank as delay increased.** Compared with the earlier two-correction planner, the change in completion was only +0.41 points (95% interval −0.75 to +1.58). The evidence for online correction is stronger than the evidence for changing the initial spline.

The new spline variant solves directly for a gate-centered reference. The earlier variant uses EGO rebound candidates and a fallback. Both reuse the same frozen correction models. The [eight-method experiment](experiments/course/Findings.md) also includes the EGO rebound optimizer and [GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) with two corridor widths. These are closed-loop simulations with known gate geometry and replayed message timings. Hardware-in-the-loop and flight tests remain open.

### How this relates to prior work

[FaSTrack](https://arxiv.org/abs/1703.07373) accounts for tracking error in planning. [Falanga et al.](https://arxiv.org/abs/1612.00291) replan during the approach to narrow gaps. [Wang et al.](https://arxiv.org/abs/2109.04918) use a time-varying safety margin in B-spline optimization. Here the controller history and delayed observations help predict the **signed difference between the two posts’ minimum clearances**. A learned response converts that imbalance into a lateral adjustment. The [literature review](experiments/course/PriorArt.md) separates established ideas from the claims tested in this repository.

### What led to the three-gate experiment?

| Experiment | Finding |
|---|---|
| [Wind reversal](experiments/disturbance/Findings.md) | On 120 held-out maps, combining two estimation windows reduced the average clearance lost after force reversal from 21.95 to 5.85 mm. |
| [When to choose a route](experiments/decision/Findings.md) | Waiting 200 ms longer for observations added 0.845 mm to mean worst-case clearance on 160 maps with a fixed branching time. |
| [Feedback delay](experiments/links/Findings.md) | The experimental predictor stopped extrapolating above 120 ms. At +100 ms on a fresh ramp-delay test, quadratic extrapolation reduced contacts from 322 to 110 per 720 runs. |
| [Single-gate corrections](experiments/recenter/Findings.md) | With all missions admitted, safe completion rose from 94.86% for tree-based route choice to 96.74% for two continuous updates. |

<details>
<summary><strong>Earlier experiments · obstacle density and speed limits</strong></summary>

The upstream simulator hardcodes `seed = 127`, so every launch produces the
same map and repeated runs are not independent samples. The `c_num` / `p_num`
arguments only feed a `random_forest` node that is commented out inside a CDATA
block — they have no effect. I parameterised the `mockamap` noise instead and
swept obstacle density and velocity limits.

| fill (at 2 m/s) | success | flight time (s) | mean clearance (m) | replans |
|---|---|---|---|---|
| 0.12 | 10/12 | 59.9 ± 2.4 | 0.14 | 46 |
| 0.20 | 9/12 | 60.7 ± 2.3 | 0.12 | 63 |
| 0.28 | 9/10 | 62.1 ± 4.3 | 0.09 | 76 |

| max_vel (at fill 0.12) | success | flight time (s) | mean clearance (m) | replans |
|---|---|---|---|---|
| 2.0 | 10/12 | 59.9 ± 2.4 | 0.14 | 46 |
| 3.0 | 7/8 | 41.3 ± 1.2 | 0.12 | 61 |
| 4.0 | 6/8 | 35.1 ± 3.6 | 0.08 | 92 |

At 4 m/s, replans increased from 46 to 92 and mean clearance fell from 0.14 to 0.08 m. The sample is small.

See the [methods and excluded trials](experiments/README.md). Run `./experiments/run_all.sh` to reproduce the headless sweep.

</details>

---

The original EGO-Planner README follows.

# Note!
Our recently developed planner [EGO-Swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm) is an evolution from EGO-Planner. 
It is more robust and safe, and therefore, is more recommended to use.
If you have only one drone, just set the `drone_id` to `0` in EGO-Swarm's launch files.
Of course, some topic names are changed from EGO-Planner, check it using `rqt_graph` and `rosnode info <package name>`.

# ROS2 Support
For the ROS2 version, please refer to the branch [ros2_version](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/tree/ros2_version) of the repo ego-planner-swarm.

# Quick Start within 3 Minutes 
Compiling tests passed on ubuntu **16.04, 18.04 and 20.04** with ros installed.
You can just execute the following commands one by one.
```
sudo apt-get install libarmadillo-dev
git clone https://github.com/ZJU-FAST-Lab/ego-planner.git
cd ego-planner
catkin_make
source devel/setup.bash
roslaunch ego_planner simple_run.launch
```
If your network to github is slow, We recommend you to try the gitee repository [https://gitee.com/iszhouxin/ego-planner](https://gitee.com/iszhouxin/ego-planner). They synchronize automatically.

If you find this work useful or interesting, please kindly give us a star :star:, thanks!:grinning:

# Acknowledgements
- The framework of this repository is based on [Fast-Planner](https://github.com/HKUST-Aerial-Robotics/Fast-Planner) by Zhou Boyu who achieves impressive proformance on quadrotor local planning.

- The L-BFGS solver we use is from [LBFGS-Lite](https://github.com/ZJU-FAST-Lab/LBFGS-Lite). 
It is a C++ head-only single file, which is lightweight and easy to use.

- The map generated in simulation is from [mockamap](https://github.com/HKUST-Aerial-Robotics/mockamap) by William Wu.

- The hardware architecture is based on an open source implemation from [Teach-Repeat-Replan](https://github.com/HKUST-Aerial-Robotics/Teach-Repeat-Replan).

# EGO-Planner 
EGO-Planner: An ESDF-free Gradient-based Local Planner for Quadrotors

**EGO-Planner** is a lightweight gradient-based local planner without ESDF construction, which significantly reduces computation time compared to some state-of-the-art methods <!--(EWOK and Fast-Planner)-->. The total planning time is only **around 1ms** and don't need to compute ESDF.

<p align = "center">
<img src="pictures/title.gif" width = "413" height = "232" border="5" />
<img src="pictures/comp.jpg" width = "413" height = "232" border="5" />
<img src="pictures/indoor.gif" width = "413" height = "232" border="5" />
<img src="pictures/outdoor.gif" width = "413" height = "232" border="5" />
</p>

**Video Links:** [YouTube](https://youtu.be/UKoaGW7t7Dk), [bilibili](https://www.bilibili.com/video/BV1VC4y1t7F4/) (for Mainland China)

## 1. Related Paper
EGO-Planner: An ESDF-free Gradient-based Local Planner for Quadrotors, Xin Zhou, Zhepei Wang, Chao Xu and Fei Gao (Accepted by RA-L). [arXiv Preprint](https://arxiv.org/abs/2008.08835), [IEEE Xplore](https://ieeexplore.ieee.org/abstract/document/9309347), and [IEEE Spectrum report](https://spectrum.ieee.org/automaton/robotics/robotics-hardware/video-friday-mit-media-lab-tf8-bionic-ankle).

## 2. Standard Compilation

**Requirements**: ubuntu 16.04, 18.04 or 20.04 with ros-desktop-full installation.

**Step 1**. Install [Armadillo](http://arma.sourceforge.net/), which is required by **uav_simulator**.
```
sudo apt-get install libarmadillo-dev
``` 

**Step 2**. Clone the code from github or gitee. This two repositories synchronize automaticly.

From github,
```
git clone https://github.com/ZJU-FAST-Lab/ego-planner.git
```

Or from gitee,
```
git clone https://gitee.com/iszhouxin/ego-planner.git
```

**Step 3**. Compile,
```
cd ego-planner
catkin_make -DCMAKE_BUILD_TYPE=Release
```

**Step 4**. Run.

In a terminal at the _ego-planner/_ folder, open the rviz for visuallization and interactions
```
source devel/setup.bash
roslaunch ego_planner rviz.launch
```

In another terminal at the _ego-planner/_, run the planner in simulation by
```
source devel/setup.bash
roslaunch ego_planner run_in_sim.launch
```

Then you can follow the gif below to control the drone.

<p align = "center">
<img src="pictures/sim_demo.gif" width = "640" height = "438" border="5" />
</p>

## 3. Using an IDE
We recommend using [vscode](https://code.visualstudio.com/), the project file has been included in the code you have cloned, which is the _.vscode_ folder.
This folder is **hidden** by default.
Follow the steps below to configure the IDE for auto code completion & jump.
It will take 3 minutes.

**Step 1**. Install C++ and CMake extentions in vscode.

**Step 2**. Re-compile the code using command
```
catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=Yes
```
It will export a compile commands file, which can help vscode to determine the code architecture.

**Step 3**. Launch vscode and select the _ego-planner_ folder to open.
```
code ~/<......>/ego-planner/
```

Press **Ctrl+Shift+B** in vscode to compile the code. This command is defined in _.vscode/tasks.json_.
You can add customized arguments after **"args"**. The default is **"-DCMAKE_BUILD_TYPE=Release"**.

**Step 4**. Close and re-launch vscode, you will see the vscode has already understood the code architecture and can perform auto completion & jump.

 ## 4. Use GPU or Not
 Packages in this repo, **local_sensing** have GPU, CPU two different versions. By default, they are in CPU version for better compatibility. By changing
 
 ```
 set(ENABLE_CUDA false)
 ```
 
 in the _CMakeList.txt_ in **local_sensing** packages, to
 
 ```
 set(ENABLE_CUDA true)
 ```
 
CUDA will be turned-on to generate depth images as a real depth camera does. 

Please remember to also change the 'arch' and 'code' flags in the line of 
```
    set(CUDA_NVCC_FLAGS 
      -gencode arch=compute_61,code=sm_61;
    ) 
``` 
in _CMakeList.txt_. If you encounter compiling error due to different Nvidia graphics card you use or you can not see proper depth images as expected, you can check the right code via [link1](https://arnon.dk/matching-sm-architectures-arch-and-gencode-for-various-nvidia-cards/) or [link2](https://github.com/tpruvot/ccminer/wiki/Compatibility).
 
Don't forget to re-compile the code!

**local_sensing** is the simulated sensors. If ```ENABLE_CUDA``` **true**, it mimics the depth measured by stereo cameras and renders a depth image by GPU. If ```ENABLE_CUDA``` **false**, it will publish pointclouds with no ray-casting. Our local mapping module automatically selects whether depth images or pointclouds as its input.

For installation of CUDA, please go to [CUDA ToolKit](https://developer.nvidia.com/cuda-toolkit)

## 5. Utilize the Full Performance of CPU
The computation time of our planner is too short for the OS to increase CPU frequency, which makes the computation time tend to be longer and unstable.

Therefore, we recommend you to manually set the CPU frequency to the maximum.
Firstly, install a tool by
```
sudo apt install cpufrequtils
```
Then you can set the CPU frequency to the maximum allowed by
```
sudo cpufreq-set -g performance
```
More information can be found in [http://www.thinkwiki.org/wiki/How_to_use_cpufrequtils](http://www.thinkwiki.org/wiki/How_to_use_cpufrequtils).

Note that CPU frequency may still decrease due to high temperature in high load.

# Improved ROS-RealSense Driver

We modified the ros-relasense driver to enable the laser emitter strobe every other frame, allowing the device to output high quality depth images with the help of emitter, and along with binocular images free from laser interference.

<p align = "center">
<img src="pictures/realsense.PNG" width = "640" height = "158" border="5" />
</p>

This ros-driver is modified from [https://github.com/IntelRealSense/realsense-ros](https://github.com/IntelRealSense/realsense-ros) and is compatible with librealsense2 2.30.0.
Tests are performed on Intel RealSense D435 and D435i.

Parameter ```emitter_on_off``` is to turn on/off the added function.
Note that if this function is turned on, the output frame rate from the device will be reduced to half of the frame rate you set, since the device uses half of the stream for depth estimation and the other half as binocular grayscale outputs.
What's more, parameters ```depth_fps``` and ```infra_fps``` must be identical, and ```enable_emitter``` must be true as well under this setting.

##  Install

The driver of librealsense2 2.30.0 should be installed explicitly.
On a x86 CPU, this can be performed easily within 5 minutes.
Firstly, remove the currently installed driver by 
```
sudo apt remove librealsense2-utils
```
or manually remove the files if you have installed the librealsense from source.
Then, you can install the library of version 2.30.0 by
```
sudo apt-key adv --keyserver keys.gnupg.net --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE || sudo apt-key adv --keyserver hkp://keyserver.ubuntu.com:80 --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE
```
For ubuntu 16.04
```
sudo add-apt-repository "deb http://realsense-hw-public.s3.amazonaws.com/Debian/apt-repo xenial main" -u
```
For ubuntu 18.04
```
sudo add-apt-repository "deb http://realsense-hw-public.s3.amazonaws.com/Debian/apt-repo bionic main" -u
```
Then continue with
```
sudo apt-get install librealsense2-dkms
sudo apt install librealsense2=2.30.0-0~realsense0.1693
sudo apt install librealsense2-gl=2.30.0-0~realsense0.1693
sudo apt install librealsense2-utils=2.30.0-0~realsense0.1693
sudo apt install librealsense2-dev=2.30.0-0~realsense0.1693
sudo apt remove librealsense2-udev-rules
sudo apt install librealsense2-udev-rules=2.30.0-0~realsense0.1693
``` 
Here you can varify the installation by 
```
realsense-viewer
```

##  Run

If everything looks well, you can now compile the ros-realsense package named _modified_realsense2_camera.zip_ by ```catkin_make```, then run ros realsense node by 
```
roslaunch realsense_camera rs_camera.launch
```
Then you will receive depth stream along with binocular stream together at 30Hz by default.

<!--
# A Lightweight Quadrotor Simulator

The quadrotor simulator we use is inherited and modified from [Fast-Planner](https://github.com/HKUST-Aerial-Robotics/Fast-Planner). 
It is lightweight and super easy to use.
Only one topic is required to control the drone.
You can execute 
```
roslaunch so3_quadrotor_simulator simulator_example.launch 
```
to run a simple example in ego-planner/src/uav_simulator/so3/control/src/control_example.cpp.
If this simulator is helpful to you, plaease kindly give a star to [Fast-Planner](https://github.com/HKUST-Aerial-Robotics/Fast-Planner) as well.-->

# Licence
The source code is released under [GPLv3](http://www.gnu.org/licenses/) license.

# Maintaince
We are still working on extending the proposed system and improving code reliability. 

For any technical issues, please contact Xin Zhou (iszhouxin@zju.edu.cn) or Fei GAO (fgaoaa@zju.edu.cn).

For commercial inquiries, please contact Fei GAO (fgaoaa@zju.edu.cn).
