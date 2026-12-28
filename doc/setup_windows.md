# Windows {#psvr2-setup-windows}

<!--
Copyright 2026, Block-Flock and contributors
SPDX-License-Identifier: BSL-1.0
-->

**The camera based sync doesn't work on Windows yet.** There is nothing to download from here for Windows. This page has
what you can use today, and what is missing.

## What works today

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

## What is missing

| Part | State |
|---|---|
| OpenHouse on Windows | Exists, and is made to share where the base stations are |
| Moving lighthouse devices inside SteamVR | [QuestLHSync](https://github.com/CreoleVR/QuestLHSync) does this for other headsets |
| Finding the alignment | Works on Linux. Mostly plain C++, not built for Windows yet |
| Getting what the headset's cameras see | **Not solved.** Sony's driver has that data, and it isn't known yet how to read it next to it |
| Someone to test it | **Needed** |

Do you have a PS VR2, base stations and Windows, and want to help test?
[Open an issue](https://github.com/Block-Flock/psvr2-lhsync/issues).
