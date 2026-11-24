#!/usr/bin/env bash
# usage: ./build_and_run.sh            (your my_test.cpp)
#        ./build_and_run.sh solution   (the solution)
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ~/jp_ws/install/setup.bash
SRC=my_test.cpp; [ "$1" = solution ] && SRC=../solutions/ex07_my_test.cpp
cmake -S . -B build -DSRC="$SRC" -DBUILD_TESTING=ON > /dev/null
cmake --build build -j2 2>&1 | grep -E "error|warning: unused|Built target" || true
./build/my_test
