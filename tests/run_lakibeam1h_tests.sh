#!/bin/sh
set -eu
repo=$(CDPATH= cd -- "$(dirname "$0")/.." && pwd)
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT INT TERM
for variant in normal sanitized; do
    flags=""
    if [ "$variant" = sanitized ]; then
        flags="-fsanitize=address,undefined -fno-omit-frame-pointer"
    fi
    # Intentional splitting of compiler flags.
    ${CXX:-c++} -std=c++11 -Wall -Wextra -Werror $flags -I"$repo/include" \
        "$repo/src/lakibeam1h_decoder.cpp" "$repo/tests/test_lakibeam1h_decoder.cpp" \
        -o "$build/test"
    ASAN_OPTIONS=detect_leaks=0 "$build/test" "$@"
done
