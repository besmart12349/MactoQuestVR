# VRmin X-Plane — experimental native macOS camera bridge

This initial slice uses X-Plane's plugin lifecycle and pilot-head datarefs. It
does not emulate Windows, patch X-Plane, or claim native stereoscopic VR.

## Data flow

- Quest sends VRmin its existing 77-number OpenXR pose packet.
- mac/server.py validates it and relays it to 127.0.0.1:9002 via loopback UDP.
- The Host forwards the packet to the fixed loopback UDP port 9002. The plugin validates the complete 77-number `xr` array before using the two eye poses. The X-Plane plugin receives it on a background thread.
- X-Plane's flight-loop callback applies head yaw, pitch, roll and bounded position.
- If poses stop for 400 ms, the saved pilot-head values are restored.

The UDP port is fixed at 9002 in both the Host and plugin; it is deliberately not independently configurable because the simulator plugin runs in a separate process. The UDP socket is loopback-only. XPLM calls run on the simulator callback, never
on the network receiver thread. The plugin verifies that the host exposes XPLM
2.0 or newer (required for the folder-style plugin package), and retries missing
or read-only pilot-head datarefs at one-second intervals rather than every frame.

## Build and test (on macOS)

    bash mac/xplane/test.sh
    bash mac/xplane/build-plugin.sh

The plugin is built universal for arm64 and x86_64 at
mac/xplane/build/VRminXPlane/mac.xpl.

## Install

Quit X-Plane and run one of these:

From the source repository:

    bash mac/xplane/install-plugin.sh "/Applications/X-Plane 11.app"

From the packaged VRmin Host app:

    bash "/Applications/VRmin Host.app/Contents/Resources/qvb/xplane/install-plugin.sh" "/Applications/X-Plane 11.app"

The Host package includes the compiled plugin, so the second command does not need to rebuild it. Restart X-Plane and check Plugins > Plugin Admin for VRmin X-Plane.

## Use

1. Launch X-Plane and confirm the plugin loads.
2. Launch VRmin Host and connect the Quest using the existing Quest app.
3. Enter the VRmin headset session so OpenXR pose packets begin.
4. Keep X-Plane visible on the Mac desktop; use VRmin's existing desktop stream.
5. Check X-Plane's log for pilot-head dataref availability and pose arrival.

## Limitations

This is head-tracked camera streaming, not full VR. It uses one captured macOS
X-Plane view. It does not provide independent left/right eye rendering,
per-eye projection, full-FOV presentation, controller mapping, or a dedicated
Host-mode selector. True stereoscopic VR remains a separate research gate.

Pilot-head dataref writability, units, axis signs and visible response must be
validated in the target X-Plane 11 build. The current bridge is intentionally a
head-tracked desktop view and does not promise stereoscopic output. Stale tracking restores saved view values.

The minimal XPLM ABI declarations are limited to the functions used here and
should be compared against Laminar Research's SDK headers for the target version.

References:
https://developer.x-plane.com/article/building-and-installing-plugins/
https://developer.x-plane.com/sdk/XPLMDataAccess/
https://developer.x-plane.com/sdk/XPLMProcessing/
https://developer.x-plane.com/sdk/XPLMPlugin/
