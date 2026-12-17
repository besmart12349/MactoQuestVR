#!/bin/bash
set -euo pipefail
D="$(cd "$(dirname "$0")" && pwd)"
TARGET=""
if [ "$#" -ge 1 ]; then TARGET="$1"; fi
if [ -z "$TARGET" ]; then echo 'Usage: $0 "/Applications/X-Plane 11.app"'; exit 2; fi
if [ -d "$TARGET/Contents/Resources/plugins" ]; then P="$TARGET/Contents/Resources/plugins"
elif [ -d "$TARGET/Resources/plugins" ]; then P="$TARGET/Resources/plugins"
else echo "Cannot find X-Plane Resources/plugins under: $TARGET" >&2; exit 1; fi

TMP=""
SOURCE="$D/VRminXPlane"
if [ ! -f "$SOURCE/mac.xpl" ]; then
  TMP="$(mktemp -d)"
  trap 'rm -rf "$TMP"' EXIT
  bash "$D/build-plugin.sh" "$TMP/VRminXPlane"
  SOURCE="$TMP/VRminXPlane"
fi
mkdir -p "$P/VRminXPlane"
cp "$SOURCE/mac.xpl" "$P/VRminXPlane/mac.xpl"
if [ -f "$D/README.md" ]; then cp "$D/README.md" "$P/VRminXPlane/README.md"; fi
echo "Installed VRmin X-Plane. Restart X-Plane and check Plugins > Plugin Admin."
