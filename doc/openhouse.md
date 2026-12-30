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

Nothing to do: the build downloads it, checks it, and installs it in `share/openhouse` below the install prefix. The driver looks there by itself. Its other programs, such as the viewer and the dongle manager,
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

- It is an unofficial build. GitHub makes it with OpenHouse's own scripts, from
  [this recipe](https://github.com/Block-Flock/psvr2-ohls/tree/openhouse-build).
- AVX2 and FMA are off. OpenHouse turns them on since 3e3aa6c (2026-12-23), and then crashes on older processors.
- It has no firmware in it. To flash base stations or a dongle, use an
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
