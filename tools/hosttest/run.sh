#!/usr/bin/env bash
#
# Host tests for the parts of Appli/App that do not need a board.
#
# Much of the App layer is pure logic - bit maps, debounce, command
# validation, the Lie-group maths - and all of it is currently only ever
# exercised by flashing a robot. These build and run on a workstation in under
# a second, so a mistake in that logic is caught before it reaches hardware.
#
#     tools/hosttest/run.sh
#
# Exits non-zero if any test fails, so it can gate a commit or a CI job.

set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
APP="$ROOT/Appli/App"
OUT="$HERE/build"
CC="${CC:-cc}"

# -Wconversion is deliberate: C1 (a joint index silently narrowed into a
# bitmask field) is exactly the class of bug it catches.
# -Wconversion and -Wshadow are deliberate, and -Werror keeps them honest.
# C1 - a joint index silently narrowed into a bitmask field - is exactly the
# class of bug the first catches, and the second found an estimator loop index
# shadowing the accelerometer vector in the same function.
CFLAGS="-std=c11 -O1 -g -Wall -Wextra -Wconversion -Wshadow -Werror
        -DNEXUS_HOSTTEST=1 -I$HERE/stub -I$APP"
LDLIBS="-lm"

# SAN=1 adds the address and undefined-behaviour sanitizers.
#
# Warnings catch what the compiler can see standing still; these catch what
# only happens when the code runs - an index that walks off the end of an
# array, a signed overflow, an alignment the target would fault on. Compiled
# code on the board has neither, so a mistake of that kind is silent there
# until it corrupts the variable next door.
#
# -fno-sanitize-recover makes the first report fail the run rather than print
# and carry on, so CI cannot go green with a warning buried in the log.
if [ "${SAN:-0}" != "0" ]; then
    CFLAGS="$CFLAGS -fsanitize=address,undefined -fno-sanitize-recover=all"
    export ASAN_OPTIONS="detect_leaks=0"
fi

mkdir -p "$OUT"
rm -f "$OUT"/*

fail=0

run_suite() {
    local name="$1"; shift
    local bin="$OUT/$name"

    # Skip a suite whose sources are not present, so the runner still works
    # on a checkout that predates it.
    for src in "$@"; do
        if [ ! -f "$src" ]; then
            echo "=== skipping $name (missing $(basename "$src")) ==="
            echo
            return
        fi
    done

    echo "=== building $name ==="
    if ! $CC $CFLAGS ${SUITE_CFLAGS:-} -o "$bin" "$@" $LDLIBS 2>&1; then
        echo "  BUILD FAILED"
        fail=1
        return
    fi

    echo "=== running $name ==="
    if ! "$bin"; then
        fail=1
    fi
    echo
}

run_suite test_enc_as5047p \
    "$HERE/test_enc_as5047p.c" \
    "$HERE/stub/hal_stub.c" \
    "$HERE/stub/spi_stub.c" \
    "$APP/enc_as5047p.c"

run_suite test_act_odrive \
    "$HERE/test_act_odrive.c" \
    "$HERE/stub/fdcan_stub.c" \
    "$APP/act_odrive.c" \
    "$APP/robot_config.c"

run_suite test_link_usb \
    "$HERE/test_link_usb.c" \
    "$HERE/stub/usb_stub.c" \
    "$APP/link_usb.c"

run_suite test_inekf \
    "$HERE/test_inekf.c" \
    "$APP/inekf.c" \
    "$APP/lie_group.c"

# Every stored gait the firmware can be built with (NEXUS_GAIT, one folder
# each under Appli/App/gait/) gets the gait suites - not only the default.
# A table that is only tested while it is NOT the one selected is a table
# that fails for the first time on the robot, the day someone switches back.
for gait_dir in "$APP"/gait/*/; do
    gait="$(basename "$gait_dir")"
    SUITE_CFLAGS="-I$gait_dir" run_suite "test_gait_ref_$gait" \
        "$HERE/test_gait_ref.c" \
        "$gait_dir/gait_ref.c"
done

run_suite test_health \
    "$HERE/test_health.c" \
    "$APP/health.c"

run_suite test_zeus_kinematics \
    "$HERE/test_zeus_kinematics.c" \
    "$APP/zeus_kinematics.c"

run_suite test_lie_group \
    "$HERE/test_lie_group.c" \
    "$APP/lie_group.c"

run_suite test_contact \
    "$HERE/test_contact.c" \
    "$HERE/stub/hal_stub.c" \
    "$APP/contact.c"

run_suite test_safety \
    "$HERE/test_safety.c" \
    "$APP/safety.c" \
    "$APP/robot_config.c"

run_suite test_soft_start \
    "$HERE/test_soft_start.c" \
    "$APP/soft_start.c"

run_suite test_leg_stream \
    "$HERE/test_leg_stream.c" \
    "$APP/leg_stream.c"

run_suite test_fusion \
    "$HERE/test_fusion.c" \
    "$APP/fusion.c" \
    "$APP/inekf.c" \
    "$APP/lie_group.c" \
    "$APP/zeus_kinematics.c" \
    "$APP/robot_config.c"

# The command envelope must cover every stored gait, for the same reason.
for gait_dir in "$APP"/gait/*/; do
    gait="$(basename "$gait_dir")"
    SUITE_CFLAGS="-I$gait_dir" run_suite "test_robot_config_$gait" \
        "$HERE/test_robot_config.c" \
        "$APP/robot_config.c" \
        "$gait_dir/gait_ref.c"
done

run_suite test_watchdog \
    "$HERE/test_watchdog.c" \
    "$HERE/stub/hal_stub.c" \
    "$APP/watchdog.c"

echo "=== protocol layout (C vs Python) ==="
if ! python3 "$ROOT/tools/check_proto.py" >/dev/null; then
    echo "  check_proto.py FAILED - run it directly for the field table"
    fail=1
else
    echo "  C and Python agree"
fi
echo

if [ "$fail" -ne 0 ]; then
    echo "HOST TESTS FAILED"
    exit 1
fi

echo "HOST TESTS PASSED"
