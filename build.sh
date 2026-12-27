#!/bin/sh
# Configure and build the library, the editor, the examples and the tests, in the folder build:
#
#   ./build.sh            # the first time takes a few minutes, since it downloads MuJoCo
#   ./build.sh --test     # and run the tests
#   ./build.sh --help
#
# The other options are for CMake, which keeps them for the next time:
#
#   ./build.sh -DMUJOCO_STAGE_BUILD_EXAMPLES=OFF -DCMAKE_INSTALL_PREFIX="$HOME/opt"
#
# It works on Linux and macOS. On Windows, which the library does not support yet, it would run in Git Bash.
set -eu

run_tests=no
for option do  # takes ours out of "$@"
    shift
    case $option in
        --test) run_tests=yes ;;
        -h | --help) sed -n '2,/^set/s/^# \{0,1\}//p' "$0"; exit 0 ;;
        *) set -- "$@" "$option" ;;
    esac
done

cd "$(dirname "$0")"

# The number of processors: nproc is not on macOS
jobs=$(nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)

cmake -S . -B build "$@"  # Release, unless another CMAKE_BUILD_TYPE is given
cmake --build build --config Release --parallel "$jobs"  # --config is for Visual Studio and Xcode

if [ "$run_tests" = yes ]; then
    run() { ctest --test-dir build -C Release --output-on-failure "$@" || failed=yes; }
    failed=no
    run -LE "window|real_time" --parallel "$(((jobs + 1) / 2))" --no-tests=error
    run -L window --parallel 3
    run -L real_time  # one by one, since they compare the simulation with the clock
    if [ "$failed" = yes ]; then
        echo "Some tests failed: see above" >&2
        exit 1
    fi
    echo "All the tests passed"
fi
