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

Nothing to do: the build downloads release 1.0.5 from OpenHouse's own page, checks it, and installs it in `share/openhouse`
below the install prefix. The driver looks there by itself. Its other programs, such as the viewer and the dongle manager,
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

## CPUs without AVX2

Release 1.0.5, the one that comes with this, has no AVX2 or FMA code. Commit 3e3aa6c (2026-12-23), after that
release, turns both on, and a build with them crashes on a CPU without AVX2. Build
newer versions like this:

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
