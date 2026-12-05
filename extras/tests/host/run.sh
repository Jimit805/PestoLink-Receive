#!/bin/sh
# Builds and runs the host (computer) unit tests for the library's plain-C++ parts.
set -e
cd "$(dirname "$0")"
out="${TMPDIR:-/tmp}/pestolink-host-tests"
mkdir -p "$out"
for t in *_test.cpp; do
  c++ -std=c++11 -Wall -Wextra -Werror -o "$out/${t%.cpp}" "$t"
  "$out/${t%.cpp}"
done
