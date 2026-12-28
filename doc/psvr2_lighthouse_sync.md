# PS VR2 and lighthouse devices in one space {#psvr2-lighthouse-sync}

<!--
Copyright 2026, Block-Flock and contributors
SPDX-License-Identifier: BSL-1.0
-->

The PS VR2 tracks itself, and lighthouse controllers and trackers are tracked by their base stations. This keeps the two
spaces aligned while you play. The headset's tracking cameras see the flashes of the base stations, and their timing says
which station is which.

## Using it

1. Remove any playspace calibration you made by hand for these devices, such as with motoc. It would be added on top.
2. Start Monado with `STEAMVR_LH_ENABLE=1 PSVR2_LIGHTHOUSE_SYNC=1 PSVR2_LOG=debug`.
3. Wear the headset and at least one tracker, or hold a controller, and look and walk around the room.

At first the devices are where they are without this. Usually within a minute the log says `lighthouse: LOCKED`, and the
devices move into place.

At least two base stations must be set up. It works the same with SteamVR's lighthouse driver and with openhouse, and is
made for:

- 1.0 base stations on channels A, b and c, with the stock or openhouse's firmware.
- 1.0 base stations on channels 1 to 4 of openhouse's firmware.
- 2.0 base stations, with the older method and only tried in simulation.

## Options

| Variable | Default | |
|---|---|---|
| `PSVR2_LIGHTHOUSE_SYNC` | `false` | Turns it on. |
| `PSVR2_LIGHTHOUSE_SYNC_EXPOSURE_US` | `0` | Exposure of the cameras' LED detector, 100 to 2000, with the gain that Sony's driver uses. 0 leaves both as the headset has them. A longer one sees more flashes. |
| `PSVR2_LH_METHOD` | | `old` uses the method from before the timing based one. |
| `PSVR2_LIGHTHOUSE_SYNC_RECORD` | | A directory to record what the headset's cameras and the tracking saw to, with the bright spots but no pictures. `REPLAY=<file> tests_psvr2_lighthouse_sync "[replay]"` runs it again without a headset. |

What it learned is kept in `~/.config/monado/psvr2/lighthouse_sync`. Delete that directory to start over.

## If it doesn't align

The log has a `lighthouse:` line about every ten seconds or so until it is aligned, which says what it is waiting for.

- *waiting for flashes*: the headset doesn't see the stations. Look towards them. `PSVR2_LIGHTHOUSE_SYNC_EXPOSURE_US=1000`
  may help.
- *waiting for two stations to flash*: look at another station too.
- *waiting for two placed stations*: the lighthouse driver is still learning where the stations are. Move a tracker or
  controller around.
- *waiting to tell two answers apart*: look around or move.

## How it works

- The headset finds bright spots in its four cameras by itself, and the driver reads those.
- The cameras' LED detector runs at 59.94 Hz, and 1.0 stations flash at 120 Hz. So each station's flash drifts through the
  exposures, and is seen for about 1.1 seconds every 8.57 seconds. Lamps stay, and are ignored.
- Stations flash a fraction of a millisecond apart, which puts them a quarter to half a second apart in that rhythm. This
  names the station. Nothing has to be guessed from the shape of the room.
- Reflections come at the right time from the wrong direction. The dimmer of two is dropped, and flashes that don't fit
  are left out.
- `psvr2_lighthouse_timing.hpp` solves the turn and position from the named flashes, then follows them with a filter, as
  the headset's own space drifts. While locked it solves again from scratch every 15 seconds, and switches if another
  answer is clearly better.
- It also measures how the cameras really sit in this headset, and keeps that per headset.
- `psvr2_lighthouse_aligner.hpp` takes jumps of the headset's space along at once, and slips small corrections in slowly.
- 2.0 stations have no such flash. They use the older solver in `src/external/questlhsync`.

## Testing without a headset

`python3 tests/psvr2_lighthouse_sync_test.py` runs simulated rooms with two to four stations, lamps, blinking lights,
reflections, drift, jumps and restarts.
