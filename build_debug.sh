#!/bin/sh
# Build message packages first (no heavy optimization needed)
catkin_make --pkg state_estimator_msgs
catkin_make --pkg evaluation_msgs

catkin_make VERBOSE=1 -j$(nproc) 
#\
#  -DCMAKE_C_FLAGS_RELEASE="-O3" \
#  -DCMAKE_CXX_FLAGS_RELEASE="-O3"