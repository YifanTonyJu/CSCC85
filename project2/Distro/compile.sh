#!/bin/sh
set -eu
cd "$(dirname "$0")"
# CHANGED: Compile both .c files as ISO C11 (not C++11).
# POSIX/Linux Bluetooth and clock APIs remain necessary for the EV3.
gcc -std=c11 -D_DEFAULT_SOURCE -Wall -Wextra -Wpedantic \
    EV3_Localization.c ./EV3_RobotControl/btcomm.c \
    -lbluetooth -lm -o EV3_Localization
