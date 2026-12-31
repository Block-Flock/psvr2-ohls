# psvr2-ohls

**PS VR2 + OpenHouse + lighthouse sync, in one driver for Linux.** Play with a PS VR2, Index controllers or other SteamVR
controllers and trackers, and SlimeVR full body tracking, all in the same space. Paste one link into Envision, build, start.

```
https://github.com/Block-Flock/psvr2-ohls
```

It is a complete [Monado](https://monado.freedesktop.org/), on top of Beyley Cardellio's PS VR2 driver, with everything
below already turned on.

## Quick start with Envision

1. In [Envision](https://gitlab.com/gabmus/envision)'s main menu, turn on **Developer mode**.
2. Choose the profile **Lighthouse Driver - Envision Default** and press the edit button. Envision offers to make a copy: say yes.
3. Paste the link above into **XR Service Repo**. Leave the rest alone, and save.
4. Press **Build profile**. OpenHouse is downloaded and installed as part of it.
5. Turn on your base stations and controllers, open SlimeVR if you use it, and press **Start**.

The [full guide](../doc/setup_envision.md) has what you need first, launch options, and what to do if something is wrong.
Without Envision: [from a terminal](../doc/setup_linux.md).

## What's in it

| | | |
|---|---|---|
| **PS VR2 headset** | Display, its own inside-out tracking, brightness, headset rumble (off unless you turn it on) | on |
| **Lighthouse controllers and trackers** | Index, Vive and Tundra, through [OpenHouse](../doc/openhouse.md), which is built along with it for your processor (AVX2, AVX or SSE4). It is the development version from 28 December 2026, much newer than release 1.0.5. SteamVR isn't needed for tracking | on |
| **Lighthouse sync** | The headset's cameras see your base stations flash, and line both tracking spaces up while you play. No tracker on your head, no manual calibration. [How it works](../doc/psvr2_lighthouse_sync.md) | on |
| **SlimeVR body tracking, through SolarXR** | Your slimes show up as trackers in games, and SlimeVR gets your head position. No SteamVR driver needed. [How to connect it](../doc/slimevr.md) | on |
| **PS VR2 Sense controllers** | **Not ready for playing yet.** Buttons, rumble and turning work over Bluetooth, but they don't move through space. See [below](#only-have-the-sense-controllers) | on |
| **Eye tracking** | Gaze for games that use it, and a [calibration](../doc/psvr2_eye_calibration.md) for your own eyes | on |
| **Eye camera pictures** | For face tracking software such as Baballonia. The plugin for it is in [`tools/baballonia-monado`](../tools/baballonia-monado) | on |
| **Headset camera view** | [See-through](../doc/psvr2_see_through.md) drawn by the headset itself | `PSVR2_SEE_THROUGH=1` |
| **Passthrough in games and WayVR** | [A layer](../PSVR2_PASSTHROUGH.md) that shows the cameras behind other things. Needs Rust | CMake flag `XRT_BUILD_PSVR2_PASSTHROUGH_LAYER=ON` |
| **Helpers** | Start and stop from a terminal, move the floor, serve the eye pictures: [`tools/psvr2-openhouse`](../tools/psvr2-openhouse) | |

Not in it: firmware for base stations and dongles (get [OpenHouse's own release](https://github.com/YusufOzmen01/openhouse/releases) to flash those), SlimeVR
itself, and xrizer for SteamVR games, which Envision sets up for you.

### The settings it comes with

They are the ones it is really used with, all in one file:
[`psvr2_ohls_defaults.h`](../src/xrt/targets/service/psvr2_ohls_defaults.h). Each is an environment variable, so you can
change it in your Envision profile. The one you're most likely to want: `XRT_COMPOSITOR_SCALE_PERCENTAGE` is `155`, which is
sharp but heavy. Try `100` to `140` if games are slow.

## What it works with

**Status: early.** The same driver and settings are used by one person with one headset, in one room, with three 1.0 base
stations, Index controllers and six SlimeVR trackers in VRChat, with the same version of OpenHouse. There it is built by hand and
started from a script. This package passed its tests without a headset, but nobody has worn it yet.
Reports are very welcome.

| | |
|---|---|
| PS VR2 on Linux, on a PC adapter or a graphics card that drives it directly | yes, used on an NVIDIA RTX 3080. AMD and Intel are untested |
| 1.0 base stations, 2 to 4 of them | yes. 3 in real use, 2 tested on recordings with one taken out, 4 only in simulation |
| 1.0 stations with stock firmware | simulation only |
| 2.0 base stations | experimental, with an older and slower method, simulation only |
| SlimeVR | yes, used with 21.1.0 in VRChat |
| PS VR2 Sense controllers | they turn, but don't move through space. Not tried by us |
| Windows | no, this is for Envision on Linux. Use [psvr2-lhsync](https://github.com/Block-Flock/psvr2-lhsync/releases/latest) |

Known limits:

- Controllers, trackers and SlimeVR have to be on before you press Start.
- While you sit still with two stations at eye level, devices can be 15 to 35 cm off until you move your head.
- In replays, a few cold starts locked on more than 40 cm off: about 1 in 240 with three stations, 6 in 430 with two. It
  keeps checking itself, and should correct that.

How well the sync does in numbers is in [psvr2-lhsync](https://github.com/Block-Flock/psvr2-lhsync), which has only that part,
for use in other projects.

### Only have the Sense controllers?

You don't need lighthouse gear to start this. Without a dongle plugged in it skips that part, and you get the headset and SlimeVR.

But the Sense controllers only turn here, they don't move through space, so it isn't fun to play with yet. For now use
[PSVR2-DriverKit](https://github.com/mkooner/PSVR2-DriverKit), which has full tracking for them on Linux according to its page (we
haven't tried it). It has the same licence as this, so its tracking could come here. If you have the controllers and want to test
that, please [open an issue](https://github.com/Block-Flock/psvr2-ohls/issues).

## Where things are

| | |
|---|---|
| `src/xrt/drivers/psvr2` | The headset, and the lighthouse sync (`psvr2_lighthouse_*`) |
| `src/xrt/drivers/steamvr_lh` | Loads OpenHouse, or Valve's lighthouse driver |
| `src/xrt/drivers/solarxr` | The connection to SlimeVR |
| `src/xrt/drivers/pssense` | Sense controllers |
| `src/xrt/targets/common/target_builder_psvr2.c` | Puts all of these together |
| `cmake/BundleOpenHouse.cmake` | Which OpenHouse is fetched, and its checksum |
| `src/xrt/passthrough` | The passthrough layer |
| `tests`, `.github/workflows` | Checks that run on every change, without a headset |

The rest is Monado. Its own readme is [here](../README.md).

## Reporting a problem

Open an issue with your base stations (1.0 or 2.0, how many, which firmware) and the `lighthouse:` lines of the log. Logs hold
the serial numbers of your devices, so look before you post them.

## Credits and licences

- [Monado](https://gitlab.freedesktop.org/monado/monado) and its contributors, BSL-1.0, with the SolarXR driver.
- The PS VR2 driver by Beyley Cardellio, Joel Valenciano and others.
- [OpenHouse](https://github.com/YusufOzmen01/openhouse) by YusufOzmen01, MIT. It is downloaded and built
  along with this, with its licences.
- [QuestLHSync](https://github.com/CreoleVR/QuestLHSync) by CreoleVR and
  [YusufOzmen01's fork](https://github.com/YusufOzmen01/QuestLHSync), MIT: the idea, and the solver still used for 2.0 stations.
- [PSVR2-DriverKit](https://github.com/mkooner/PSVR2-DriverKit) by Mehrab Kooner: the eye calibration.
- [xr_passthrough_layer](https://github.com/yshui/xr_passthrough_layer) by Yuxuan Shui, MIT.
- [SlimeVR](https://github.com/SlimeVR/SlimeVR-Server), which this only talks to.

New code here is BSL-1.0 like Monado, and was largely written with Claude. Not affiliated with Sony, Valve or SlimeVR.
