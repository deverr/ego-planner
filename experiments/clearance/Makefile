A=../age
S=../../src/uav_simulator
HEADERS ?= /usr/include
CPPFLAGS=-I$(HEADERS)/eigen3 -I$(HEADERS) -I$(A)/build -I$(S)/so3_control/include -I$(S)/so3_quadrotor_simulator/include -I$(S)/so3_quadrotor_simulator/include/ode -I$(S)/Utils/uav_utils/include -I../../src/planner/bspline_opt/include
CXXFLAGS=-std=c++14 -O2
.PHONY: all
all:
	mkdir -p build results
	$(MAKE) -C $(A) HEADERS=$(HEADERS) build/mixer.inc build/Quadrotor.o build/SO3Control.o build/linear.o build/uniform_bspline.o
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -c paired.cpp -o build/paired.o
	$(CXX) build/paired.o $(A)/build/Quadrotor.o $(A)/build/uniform_bspline.o $(A)/build/SO3Control.o -o build/paired
	$(CXX) build/paired.o $(A)/build/Quadrotor.o $(A)/build/uniform_bspline.o $(A)/build/linear.o -o build/no_ka
