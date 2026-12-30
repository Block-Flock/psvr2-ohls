# Setting it up with Envision {#psvr2-setup-envision}

<!--
Copyright 2026, Block-Flock and contributors
SPDX-License-Identifier: BSL-1.0
-->

[Envision](https://gitlab.com/gabmus/envision) downloads, builds and starts the driver from a window. You only change one link.
These steps are for Envision 3.2. Its build commands were run with this repo, but nobody has clicked through this page with a
headset yet, so please report what doesn't match.

## 1. Before you start

1. Install Envision: `envision-xr-git` from the AUR on Arch, or the AppImage from
   [its page](https://gitlab.com/gabmus/envision).
2. Install `xr-hardware` from your distribution, or the AUR on Arch. It lets you use the headset's USB without being root. Plug
   the headset in again afterwards.
3. Your user needs access to the controllers' dongle too. For Valve's and HTC's dongles that is the `steam-devices` package, or
   Steam itself on Arch. For a Doorman dongle, see [OpenHouse](https://github.com/YusufOzmen01/openhouse).
4. Install what OpenHouse needs. Envision doesn't know about these, so it won't ask for them. On Arch:

   ```sh
   sudo pacman -S --needed ceres-solver nlohmann-json zlib glfw freetype2
   ```

   On Debian and Ubuntu:

   ```sh
   sudo apt install libceres-dev nlohmann-json3-dev zlib1g-dev libudev-dev libglfw3-dev libfreetype-dev
   ```

   Without them you get a ready-made OpenHouse, which works but is slower on processors with AVX2.
5. Close SteamVR.

You need an x86-64 PC and a distribution about as new as Ubuntu 24.04 or Debian 13. OpenHouse isn't made for others.

## 2. Make the profile

1. In Envision's main menu, turn on **Developer mode**. A second pane opens.
2. Choose the profile **Lighthouse Driver - Envision Default**.
3. Press the edit button next to it. Envision says that it isn't editable and offers a copy. Say yes, and edit that
   copy.
4. Set **XR Service Repo** to:

   ```
   https://github.com/Block-Flock/psvr2-ohls
   ```

5. Give it a name you like, such as `psvr2-ohls`, and press **Save**. Everything else stays as it is.

## 3. Build it

Press **Build profile**. If Envision says that something is missing, install what it lists and press it again. The first build
takes a while, because OpenHouse is built too. It is made for your processor: AVX2, AVX or SSE4.

If it then says **Capabilities not set**, press **Set capabilities**. It avoids stutter.

A card about **SteamVR room configuration not found** may show up. OpenHouse makes its own room, so you can ignore it.

## 4. Start it

1. Turn on the base stations, then the controllers and trackers.
2. If you have slimes: open SlimeVR and turn them on. More in [slimevr.md](slimevr.md).
3. Press **Start**. It takes about 15 seconds, most of it waiting for your controllers.
4. Put the headset on and look around the room, at each station.
5. In the log pane, search for `lighthouse:`. `LOCKED` means it is aligned, usually within a minute.

For Steam games, copy the launch options that Envision shows into the game's properties in Steam.

## Change a setting

Edit the profile. Under **Environment Variables**, press **+**, type the name, press Enter, and then fill in its value.

| Name | Built in | |
|---|---|---|
| `XRT_COMPOSITOR_SCALE_PERCENTAGE` | `155` | Render resolution. Lower is faster. |
| `LH_DISCOVER_WAIT_MS` | `10000` | How long controllers get to show up. |
| `PSVR2_LIGHTHOUSE_SYNC` | `1` | `0` turns the alignment off. |
| `PSVR2_SOLARXR_ENABLE` | `1` | `0` turns SlimeVR off. |
| `OPENHOUSE_PATH` | | Another OpenHouse: the whole path of its folder. `none` uses SteamVR's driver instead. |

[All of them](../src/xrt/targets/service/psvr2_ohls_defaults.h).

## Update

Choose **Build profile** again. It gets the newest version first. If that fails after a big update, choose **Clean build
profile**.

## If something is wrong

- *A controller is missing*: it has to be on before you press **Start**. The log says so if one came too late. Stop and start
  again.
- *It works, but the controllers are somewhere else in the room*: it is still aligning. The `lighthouse:` lines say what it waits
  for, and [this page](psvr2_lighthouse_sync.md) explains them.
- *No SlimeVR trackers*: open SlimeVR first, then stop and start.
- *The build can't get OpenHouse*: check the internet connection and build again.
- *You used motoc or another calibration before*: remove it. It is added on top.
