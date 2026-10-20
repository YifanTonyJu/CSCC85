#!/bin/sh
set -eu
cd "$(dirname "$0")"
# CHANGED: Compile both .c files as ISO C11 (not C++11).
# POSIX/Linux Bluetooth and clock APIs remain necessary for the EV3.
# PROJECT2: offline builds are for check-map/tests and cannot connect to EV3.
case "${1:-}" in
  --offline)
    gcc -std=c11 -D_DEFAULT_SOURCE -DEV3_OFFLINE_TEST -Wall -Wextra -Wpedantic \
        EV3_Localization.c -lm -o EV3_Localization_offline
    ;;
  "")
    gcc -std=c11 -D_DEFAULT_SOURCE -Wall -Wextra -Wpedantic \
        EV3_Localization.c ./EV3_RobotControl/btcomm.c \
        -lbluetooth -lm -o EV3_Localization
    ;;
  *) echo "Usage: sh compile.sh [--offline]" >&2; exit 1 ;;
esac
