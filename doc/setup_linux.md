# Setting it up on Linux {#psvr2-setup-linux}

<!--
Copyright 2026, Block-Flock and contributors
SPDX-License-Identifier: BSL-1.0
-->

Prefer clicking to typing? [Envision](setup_envision.md) builds and starts all of this from a window.

## What you need

- A PS VR2 on a PC adapter, or on a graphics card that drives it directly, with its USB plugged in.
- At least two base stations. 1.0 stations work best. 2.0 stations are experimental.
- A lighthouse controller or tracker, with its dongle.
- A graphics card with Vulkan. This was made and used on an NVIDIA RTX 3080. AMD and Intel are untested.

## 1. Install the build tools

Ubuntu 24.04 or newer, Debian 13 or newer:

```sh
sudo apt install build-essential cmake ninja-build git pkg-config python3 \
	libeigen3-dev glslang-tools libvulkan-dev libusb-1.0-0-dev libhidapi-dev libudev-dev \
	libdrm-dev libgl1-mesa-dev libwayland-dev wayland-protocols libx11-xcb-dev \
	libxcb-randr0-dev libxrandr-dev libxxf86vm-dev libbsd-dev libsdl2-dev xr-hardware \
	libceres-dev nlohmann-json3-dev zlib1g-dev libglfw3-dev libfreetype-dev
```

Arch and its relatives. `xr-hardware` comes from the AUR:

```sh
sudo pacman -S --needed base-devel cmake ninja git python eigen glslang vulkan-headers \
	vulkan-icd-loader libusb hidapi libdrm mesa wayland wayland-protocols libx11 libxcb \
	libxrandr libbsd sdl2 ceres-solver nlohmann-json zlib glfw freetype2
```

`xr-hardware` lets you use the headset's USB without being root. Plug the headset in again after installing it.

## 2. Access to the dongle

Your user needs access to the controllers' dongle. For Valve's and HTC's dongles, install the `steam-devices` package, or
Steam itself on Arch. For a Doorman dongle, see [OpenHouse](https://github.com/YusufOzmen01/openhouse).

OpenHouse itself is built along with the driver, for your processor.

## 3. Build

```sh
git clone https://github.com/Block-Flock/psvr2-ohls ~/psvr2-ohls/source
cd ~/psvr2-ohls/source
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
	-DCMAKE_INSTALL_PREFIX=$HOME/psvr2-ohls/install
ninja -C build install
```

If it runs out of memory, use `ninja -C build -j 4 install`. Add `-DXRT_BUILD_PSVR2_PASSTHROUGH_LAYER=ON` to also get
camera passthrough, which needs Rust. See [PSVR2_PASSTHROUGH.md](../PSVR2_PASSTHROUGH.md).

## 4. Start it

1. Turn on the base stations, then the controllers and trackers. Devices turned on later aren't picked up.
2. Close SteamVR, and turn off anything else that calibrates playspaces, such as motoc. If you have slimes, open
   [SlimeVR](slimevr.md) now.
3. Start the driver:

   ```sh
   ~/psvr2-ohls/source/tools/psvr2-openhouse/psvr2-driver start --no-record
   ```

   It says what it found, and `ready`. Without `--no-record` it also records what the sync sees, about 200 MB an hour,
   so that a problem can be replayed.
4. Put the headset on and look around the room, at each station. Check with:

   ```sh
   grep lighthouse: ~/psvr2-ohls/logs/latest.log | tail -3
   ```

   `LOCKED` means it is aligned, usually within a minute. Hold a controller up: it should be where your hand is.

`psvr2-driver stop` stops it. To use another OpenHouse, set `OPENHOUSE_PATH`.

## 5. Play

- OpenXR games and overlays: start them with
  `XR_RUNTIME_JSON=$HOME/psvr2-ohls/install/share/openxr/1/openxr_monado.json`.
- Steam games under Proton: put this in the game's launch options.

  ```
  PRESSURE_VESSEL_IMPORT_OPENXR_1_RUNTIMES=1 XR_RUNTIME_JSON=/home/YOU/psvr2-ohls/install/share/openxr/1/openxr_monado.json %command%
  ```

- SteamVR games, such as VRChat, also need [xrizer](https://github.com/Supreeeme/xrizer) to translate for them. Envision
  sets that up for you.

## Update

```sh
cd ~/psvr2-ohls/source && git pull && ninja -C build install
```

## If something is wrong

| What you see | What to do |
|---|---|
| `the headset is not on USB` | Turn the headset on and plug it in again. `lsusb` should list `054c:0cde`. |
| `another program has the headset open` | Close SteamVR or the other Monado. |
| `the headset's display is not connected` | Check the adapter's DisplayPort cable and power. |
| No base stations, or no controllers | Turn them on, then `stop` and `start`. |
| Never says `LOCKED` | See [If it doesn't align](psvr2_lighthouse_sync.md). |
