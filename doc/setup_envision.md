# Setting it up with Envision {#psvr2-setup-envision}

<!--
Copyright 2026, Block-Flock and contributors
SPDX-License-Identifier: BSL-1.0
-->

[Envision](https://gitlab.com/gabmus/envision) downloads, builds and starts Monado from a window. These steps are for
Envision 3.2. The settings were checked against its source, and the same build was configured outside of it. Nobody has
clicked through them with a headset yet, so please report what doesn't match.

## 1. Before you start

1. Install Envision: `envision-xr-git` from the AUR on Arch, or the AppImage from
   [its page](https://gitlab.com/gabmus/envision).
2. Get OpenHouse and access to your dongle, as in [step 2 of the Linux guide](setup_linux.md).
3. Close SteamVR.

## 2. Make a profile

1. In Envision's main menu, turn on **Developer mode**. A second pane opens, and only there you can make profiles.
2. Open the profile menu in that pane and choose **New profile**.
3. Fill this in, and leave the rest alone:

   | Setting | Value |
   |---|---|
   | Profile Name | `PS VR2 + lighthouse` |
   | Update on Build | on |
   | Lighthouse Driver | `SteamVR`. OpenHouse goes in its place. |
   | XR Service Repo | `https://github.com/Block-Flock/psvr2-lhsync` |
   | XR Service Branch | `main` |
   | OpenVR Module Type | `xrizer`, for SteamVR games such as VRChat |

   Libsurvive, OpenHMD, Basalt and Mercury all stay off.
4. Under **XR Service CMake Flags**, press **+**, type the name, press Enter, and then fill in its value:

   | Name | Value |
   |---|---|
   | `XRT_BUILD_PSVR2_PASSTHROUGH_LAYER` | `OFF` |

   Leave this one out if you want camera passthrough. It needs Rust.
5. Under **Environment Variables**, add these the same way:

   | Name | Value | |
   |---|---|---|
   | `OPENHOUSE_PATH` | `/home/YOU/openhouse-linux-x64` | Write the whole path. `~` doesn't work here. |
   | `PSVR2_LIGHTHOUSE_SYNC` | `1` | The part that lines everything up. |
   | `PSVR2_LOG` | `info` | Shows in the log how far it is. |
   | `LH_DISCOVER_WAIT_MS` | `10000` | Gives controllers 10 seconds to show up. |

6. Press **Save**.

## 3. Build it

Press **Build profile**. If Envision says that something is missing, install what it lists and press it again. The first
build takes a while.

If it then says **Capabilities not set**, press **Set capabilities**. It avoids stutter.

A card about **SteamVR room configuration not found** may show up. OpenHouse makes its own room, so you can ignore it.

## 4. Start it

1. Turn on the base stations, then the controllers and trackers.
2. Press **Start**.
3. Put the headset on and look around the room, at each station.
4. In the log pane, search for `lighthouse:`. `LOCKED` means it is aligned, usually within a minute.

For Steam games, copy the launch options that Envision shows into the game's properties in Steam.

## Update

Open the build menu in the developer pane and choose **Build profile**. It gets the newest version first. If that fails after
a big update, choose **Clean build profile**.

## If something is wrong

- *No controllers or trackers*: they have to be on before you press **Start**. Then check `OPENHOUSE_PATH`: the folder must
  have `driver_lighthouse.so` in it.
- *It works, but the controllers are somewhere else in the room*: `PSVR2_LIGHTHOUSE_SYNC` is missing, or it is still
  waiting. The `lighthouse:` lines say for what, and [this page](psvr2_lighthouse_sync.md) explains them.
- *You used motoc or another calibration before*: remove it. It is added on top.
