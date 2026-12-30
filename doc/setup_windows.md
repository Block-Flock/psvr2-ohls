# Windows {#psvr2-setup-windows}

<!--
Copyright 2026, Block-Flock and contributors
SPDX-License-Identifier: BSL-1.0
-->

**There is an add-on for SteamVR on Windows with the same camera based sync:
[psvr2-lhsync](https://github.com/Block-Flock/psvr2-lhsync/releases/latest).** It sits next to Sony's driver, and is not the
driver from this repo. The [guide](https://github.com/Block-Flock/psvr2-lhsync/blob/main/doc/windows.md) says how to install it.
It is new, and has been used on one real setup so far. If it doesn't work for you, use a calibration tool, as below.

## With a calibration tool

On Windows the PS VR2 runs in SteamVR with Sony's app. You can use lighthouse devices next to it with a calibration tool. The
steps come from these projects' own instructions. We only have Linux, so we haven't tried them with a PS VR2.

1. Install SteamVR and the [PlayStation VR2 App](https://store.steampowered.com/app/2580190/) from Steam. Start SteamVR once
   with the headset on, then close it.
2. Optional: install [OpenHouse](https://github.com/YusufOzmen01/openhouse/releases/latest). Download
   `openhouse-windows-x64.zip`, unpack it, run `openhouse-installer.exe` and press **Install Driver**. It replaces
   SteamVR's lighthouse driver. **Uninstall Driver** in the same window undoes it.
3. Install Space Calibrator, from [Steam](https://s.team/a/3368750) or
   [GitHub](https://github.com/hyblocker/OpenVR-SpaceCalibrator/releases).
4. Turn on the base stations and your controllers or trackers, start SteamVR, and calibrate:
   - **Without a tracker on the headset**: hold a PS VR2 controller and a lighthouse device firmly together. Pick the first
     under *Reference Space* and the second under *Target Space*, press **Start calibration** and move them around. You have to
     do it again when things drift apart.
   - **With a tracker fixed to the headset**: use *Continuous Calibration* instead, which keeps correcting.

[SpaceSync](https://github.com/shinyflvre/OpenVR-SpaceSync) is another tool for the second way. Use only one of them.

## Where it stands

| Part | State |
|---|---|
| OpenHouse on Windows | Exists, and shares where the base stations are |
| Finding the alignment | The same code as on Linux, builds and passes its tests on Windows |
| Reading what the headset's cameras see | Works on one real setup, with PSVR2 Toolkit and the Sense controllers on |
| Moving lighthouse devices in SteamVR | Works on one real setup |
| Aligning with a real headset | Works on one real setup. **Tell us how it goes on yours** |

The open question is whether the headset also reports lights while no Sense controllers are on. If you try it, tell us.
