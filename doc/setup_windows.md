# Windows {#psvr2-setup-windows}

<!--
Copyright 2026, Block-Flock and contributors
SPDX-License-Identifier: BSL-1.0
-->

**There is a test build of the camera based sync for SteamVR on Windows.** It is a small add-on next to Sony's driver,
not the driver from this repo. A tester's PS VR2 gave it all it needs, but the first two builds didn't align. The causes are fixed,
and their recordings align now. **Nobody has seen it align in a real headset on Windows yet.**

- **Want to test it?** The [guide for testers](https://github.com/Block-Flock/psvr2-lhsync/blob/main/doc/windows.md) has the
  download, what to try, and how to send us the logs.
- **Just want to play?** Use a calibration tool for now, as below.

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
| Reading what the headset's cameras see | Worked for one tester, with PSVR2 Toolkit and the Sense controllers on |
| Moving lighthouse devices in SteamVR | Written, tested with a stand-in for SteamVR only |
| Aligning with a real headset | Works with a tester's recordings, **not seen live yet. This is where you can help** |

The open question is whether the headset also reports lights while no Sense controllers are on. Logs from testers will tell.
