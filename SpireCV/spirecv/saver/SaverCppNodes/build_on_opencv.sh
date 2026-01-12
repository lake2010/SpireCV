#!/bin/bash -e

rm -rf build
mkdir build
cd build 
cmake .. -DPLATFORM=OPENCV
make -j4

