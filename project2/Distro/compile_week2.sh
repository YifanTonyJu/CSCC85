#!/bin/sh
set -eu
cd "$(dirname "$0")"
build_dir=$(mktemp -d)
trap 'rm -rf "$build_dir"' EXIT INT TERM
g++ -std=c++11 -Wall -Wextra -Wno-unused-parameter -c EV3_Localization.c -o "$build_dir/main.o"
g++ -std=c++11 -c EV3_RobotControl/btcomm.c -o "$build_dir/bt.o"
g++ "$build_dir/main.o" "$build_dir/bt.o" -lbluetooth -o EV3_Localization
