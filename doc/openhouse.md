# Lighthouse tracking with OpenHouse {#openhouse}

<!--
Copyright 2026, Block-Flock.
SPDX-License-Identifier: BSL-1.0
-->

[OpenHouse](https://github.com/YusufOzmen01/openhouse) is an open source
replacement for SteamVR's lighthouse driver. The `steamvr_lh` driver can load it
from any folder, so lighthouse controllers and trackers work next to a PS VR2
without Valve's driver, and without SteamVR being installed.

## Use

Nothing to do: its source is downloaded and built along with the driver, and installed in `share/openhouse` below the install
prefix. The driver looks there by itself. Its other programs, such as the viewer and the dongle manager,
are in `share/openhouse/apps`.

- `OPENHOUSE_PATH` uses another one: the folder with `driver_lighthouse.so` in it, or that file. With a wrong path no
  lighthouse devices are created.
- `OPENHOUSE_PATH=none` with `STEAMVR_LH_ENABLE=true` loads Valve's driver from the SteamVR install instead.
- `STEAMVR_LH_ENABLE=false` turns lighthouse devices off.
- Building with `-DXRT_BUNDLE_OPENHOUSE=OFF` leaves it out. Then `OPENHOUSE_PATH` has to be set.
- Turn controllers and trackers on before starting. Raise `LH_DISCOVER_WAIT_MS` (10000 by default) if some are missed.
- PS VR2 Sense controllers that are connected keep the left and right hand roles.

Lighthouse devices are in OpenHouse's room, the headset is in its own. See
@ref psvr2-lighthouse-sync to line the two up.

## Which version it is

Commit [e349aa7](https://github.com/YusufOzmen01/openhouse/commit/e349aa7446c07c3538ee819d1a788c5980f0e9f8) of 28 December
2026, 371 commits after release 1.0.5. It is the one this driver is used with.

- It is built for the processor of your PC. OpenHouse asks for AVX2 since 3e3aa6c (2026-12-23), and then crashes on older ones,
  so the build looks at `/proc/cpuinfo` and takes AVX2, AVX or SSE4. To build on one PC for another, set
  `-DXRT_OPENHOUSE_CPU=` to `avx2`, `avx` or `sse4`.
- It needs a few packages, which are in the [Linux guide](setup_linux.md). If one is missing, the build says so and uses a
  [ready-made, unofficial build](https://github.com/Block-Flock/psvr2-ohls/tree/openhouse-build) of the same commit. That one
  runs on every processor, but doesn't use AVX.
- Its apps with a window, such as the viewer and the dongle manager, need GLFW 3.4. Ubuntu 24.04 has an older one, so there
  you only get the driver and the command line tools. The official release has all of them.
- There is no firmware with it. To flash base stations or a dongle, use an
  [official release](https://github.com/YusufOzmen01/openhouse/releases).

Release 1.0.5 works too, with `OPENHOUSE_PATH`. To build another version for an older processor:

```sh
git clone --recursive https://github.com/YusufOzmen01/openhouse
cd openhouse
sed -i 's/-mavx2/-mno-avx2/; s/-mfma/-mno-fma/' \
	CMakeLists.txt cmake/triplets/x64-linux-static-release.cmake
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
ninja -C build
OPENHOUSE_PATH=$PWD/build/openvr/lighthouse monado-service
```

## Check it without hardware

`openhouse_replay` opens the PS VR2 builder without a headset and plays one of
OpenHouse's recordings through it:

```sh
LH_REPLAY=openhouse/tests/data/captures/ms-n2-all/input.lhraw \
build/tests/openhouse_replay
```
