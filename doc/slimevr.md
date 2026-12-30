# Full body tracking with SlimeVR {#psvr2-slimevr}

<!--
Copyright 2026, Block-Flock and contributors
SPDX-License-Identifier: BSL-1.0
-->

The driver has SolarXR built in and turned on. That is the protocol SlimeVR's own server speaks. Your slimes become trackers in
VR, and SlimeVR gets the headset's position so it knows where your body is. SteamVR and SlimeVR's SteamVR driver aren't needed.

It was used with SlimeVR 21.1.0, six trackers on a USB receiver and VRChat.

## Connect it

1. Install [SlimeVR](https://github.com/SlimeVR/SlimeVR-Server/releases) and open it **before** the VR driver. Leave it open.
2. Turn on your trackers. Give each one its body part in SlimeVR, move them one at a time, and check that the right part of the
   skeleton follows.
3. Turn on your controllers, then start the driver: **Start** in Envision, or `psvr2-driver start`.
4. Put the headset on and do SlimeVR's resets, in the order that it shows.
5. In VRChat, choose **Calibrate FBT** in the quick menu, stand straight, line the balls up, and pull both triggers.

The driver's log says `Enumerated 11 SolarXR synthetic trackers` when it worked. The number can be another one: they are the body
parts that SlimeVR works out, not your physical trackers.

## Good to know

- The driver looks for SlimeVR once, when it starts. If you open SlimeVR later, close it, or give other body parts a tracker,
  restart the driver.
- Without SlimeVR everything else works the same. The log then says that there is no body tracking.
- SteamVR games such as VRChat need [xrizer](https://github.com/Supreeeme/xrizer) with Monado support to see the trackers. Envision
  can set it up for you.
- Don't give a body part to both a slime and a Vive or Tundra tracker.
- The Flatpak, the AppImage and the package of SlimeVR are all looked for. Only the AppImage was tried.

## Options

| Variable | Default | |
|---|---|---|
| `PSVR2_SOLARXR_ENABLE` | `1` | `0` turns it off. |
| `SOLARXR_RAW_TRACKERS` | `0` | `1` gives games your physical trackers instead of the body that SlimeVR works out. |
| `SOLARXR_LOG` | `info` | `debug` says more. |
