#!/bin/bash
set -euo pipefail
D="$(cd "$(dirname "$0")" && pwd)";T="$(mktemp -d)";trap 'rm -rf "$T"' EXIT
clang -std=c11 -O2 -Wall -Wextra -Werror "$D/pose_protocol.c" "$D/test_pose_protocol.c" -lm -o "$T/test"
"$T/test"
PYTHONPYCACHEPREFIX="$T/pycache" python3 -m py_compile "$D/../server.py"
