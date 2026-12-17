#!/bin/bash
set -euo pipefail
D="$(cd "$(dirname "$0")" && pwd)";OUT="$D/build/VRminXPlane"
if [ "$#" -ge 1 ] && [ -n "$1" ];then OUT="$1";fi
if [ "$(uname -s)" != "Darwin" ];then echo "Build the X-Plane macOS plugin on macOS." >&2;exit 1;fi
CC="$(xcrun --find clang)"
if [ -n "$(printenv CC_OVERRIDE 2>/dev/null || true)" ];then CC="$(printenv CC_OVERRIDE)";fi
mkdir -p "$OUT"
"$CC" -std=c11 -O2 -Wall -Wextra -Werror -fvisibility=hidden -fno-common -bundle -undefined dynamic_lookup -arch arm64 -arch x86_64 -mmacosx-version-min=10.13 "$D/xplane_plugin.c" "$D/pose_protocol.c" -lpthread -lm -o "$OUT/mac.xpl"
file "$OUT/mac.xpl";lipo -info "$OUT/mac.xpl"
