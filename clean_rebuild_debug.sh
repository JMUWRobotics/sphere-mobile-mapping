#!/bin/sh

# Clean workspace
catkin_make clean
rm -rf build/ devel/

# Build message packages first (no heavy optimization needed)
catkin_make --pkg state_estimator_msgs
catkin_make --pkg evaluation_msgs

# Build the rest of the workspace with aggressive optimization
catkin_make VERBOSE=1 -j$(nproc)
# \
#  -DCMAKE_C_FLAGS_RELEASE="-O3 -g" \
#  -DCMAKE_CXX_FLAGS_RELEASE="-O3 -g"