#!/bin/sh
catkin_make --pkg state_estimator_msgs
catkin_make --pkg evaluation_msgs
catkin_make VERBOSE=1 -j$(nproc) \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_C_FLAGS_RELEASE="-O3 -flto -fno-math-errno -DEIGEN_UNROLLING_LIMIT=256" \
  -DCMAKE_CXX_FLAGS_RELEASE="-O3 -flto -fno-math-errno -DEIGEN_UNROLLING_LIMIT=256" \
  -DCMAKE_EXE_LINKER_FLAGS="-flto" \
  -DCMAKE_SHARED_LINKER_FLAGS="-flto"