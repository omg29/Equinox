#!/bin/sh
# Compile Echo for this computer and run it against a simulated robot. Needs only g++ (12 or newer).
# ECHO_ROOT and CXXFLAGS can point it at another copy of the library.
cd "$(dirname "$0")" || exit 1
# on Windows, g++ has to find its own DLLs before Git's
PATH="$(dirname "$(command -v g++)"):$PATH"
root=${ECHO_ROOT:-..}
out=${TEST_BUILD:-build}
mkdir -p "$out/include/pros" "$out/logs" "$out/usd" # usd is the fake SD card
rm -f "$out"/usd/run*.csv "$out/usd/echo.txt"

# every PROS header Echo includes becomes the fake one
for h in abstract_motor.hpp adi.hpp device.hpp distance.h distance.hpp error.h imu.h imu.hpp misc.h misc.hpp \
    motor_group.hpp motors.h motors.hpp optical.h optical.hpp rotation.h rotation.hpp rtos.h rtos.hpp screen.hpp; do
    echo '#include "fake_pros.hpp"' >"$out/include/pros/$h"
done

flags="-std=gnu++23 -O1 -w -I$out/include -I. -I$root/include -iquote $root/include/echo -DECHO_USD=\"$out/usd/\" $CXXFLAGS"
echo "compiling"
list=$(find "$root/src/echo" -name '*.cpp'; echo tests.cpp; echo fake_pros.cpp)
# one compiler per core
printf '%s\n' "$list" | xargs -P "$(nproc 2>/dev/null || echo 4)" -I{} sh -c \
    'o="$1/$(echo "$3" | tr "/.:" "___").o"; g++ $2 -c "$3" -o "$o"' _ "$out" "$flags" {} || exit 1
objects=$(printf '%s\n' "$list" | while read -r f; do echo "$out/$(echo "$f" | tr '/.:' '___').o"; done)
g++ $objects -o "$out/tests.exe" -pthread || exit 1

# each test gets its own process, so they can all run at once
names=$("$out/tests.exe" | tr -d '\r')
for t in $names; do
    { timeout 60 "$out/tests.exe" "$t" >"$out/logs/$t.txt" 2>&1; echo $? >"$out/logs/$t.code"; } &
done
wait
failed=0
for t in $names; do
    code=$(cat "$out/logs/$t.code")
    if [ "$code" = 0 ]; then echo "ok      $t"; else
        failed=1
        echo "FAILED  $t (exit $code)"
        grep 'FAILED' "$out/logs/$t.txt"
    fi
done
exit $failed
