ROOT := ../..
SIM := $(ROOT)/src/uav_simulator
QUAD := $(SIM)/so3_quadrotor_simulator
CTRL := $(SIM)/so3_control
SPLINE := $(ROOT)/src/planner/bspline_opt
HEADERS ?= /usr/include
CPPFLAGS += -I$(HEADERS)/eigen3 -I$(HEADERS) -I$(CTRL)/include -I$(QUAD)/include -I$(QUAD)/include/ode -I$(SPLINE)/include -I$(SIM)/Utils/uav_utils/include -Ibuild
CXXFLAGS := -std=c++14 -O2 -DBOOST_BIND_GLOBAL_PLACEHOLDERS
PRED := $(CTRL)/include/so3_control/age_predictor.h $(CTRL)/include/so3_control/age_residual.h
OBJS := build/Quadrotor.o build/SO3Control.o build/uniform_bspline.o
.PHONY: all check
all: build/replay build/closed_loop build/test
build:
	mkdir -p $@
# The three numerical sources have unused ROS includes. Strip only those
# in build copies so the same numerical code can be tested without ROS.
build/Quadrotor.cpp: $(QUAD)/src/dynamics/Quadrotor.cpp | build
	sed '/^#include <ros\/ros.h>/d' $< >$@
build/SO3Control.cpp: $(CTRL)/src/SO3Control.cpp | build
	sed '/^#include <ros\/ros.h>/d' $< >$@
build/uniform_bspline.cpp: $(SPLINE)/src/uniform_bspline.cpp | build
	sed '/^#include <ros\/ros.h>/d' $< >$@
build/%.o: build/%.cpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
# Keep the upstream motor mixer, excluding ROS declarations and callbacks.
build/mixer.inc: $(QUAD)/src/quadrotor_simulator_so3.cpp | build
	sed -n '/^typedef struct _Control/,/^} Command;/p; /^static Control$$/,/^}/p' $< >$@
	grep -q 'return control;' $@
build/closed_loop: closed_loop.cpp bench.h $(PRED) build/mixer.inc $(OBJS) | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< $(OBJS) -o $@
build/replay: replay.cpp bench.h $(PRED) | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@
build/test: test.cpp bench.h $(PRED) | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@
check: build/test
	./build/test

# Sensitivity test. Drop only the non-standard acceleration-error term
# in a generated build copy. No change to the ROS controller.
build/linear.cpp: build/SO3Control.cpp
	grep -q 'mass_ \* ka.asDiagonal()' $<
	sed 's/mass_ \* ka.asDiagonal() \* (des_acc - acc_) + //' $< >$@
build/linear_loop: closed_loop.cpp bench.h $(PRED) build/mixer.inc build/Quadrotor.o build/linear.o build/uniform_bspline.o | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< build/Quadrotor.o build/linear.o build/uniform_bspline.o -o $@
