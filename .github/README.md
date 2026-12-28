# PS VR2 + lighthouse sync for Linux

Use SteamVR base stations, trackers and lighthouse controllers together with a PS VR2 on Linux. The headset's own
tracking cameras see the flashes of the base stations, and this driver uses them to line the two tracking spaces up and
keep them lined up while you play. No tracker on your head, no manual calibration.

It is a fork of [Monado](https://monado.freedesktop.org/), on top of Beyley Cardellio's PS VR2 driver, and works with
[OpenHouse](https://github.com/YusufOzmen01/openhouse).

**Status: early.** It was tuned on one person's recordings and has been used live with one headset in one room, with three
1.0 base stations. Reports from other setups are very welcome.

| | |
|---|---|
| PS VR2 on Linux (PC adapter or a GPU that drives it directly) | yes |
| 1.0 base stations, 2 to 4 of them | yes. 2 were tested on recordings with one station taken out, 4 only in simulation |
| 1.0 stations with stock firmware | simulation only |
| 2.0 base stations | experimental, with the older and slower method, simulation only |
| Windows | not yet |

## How well it works

The same 28 recorded sessions, played through the old method and the new one:

| | Old | New |
|---|---|---|
| Sessions that ever aligned | 20 | 28 |
| Median time to first alignment | 168 s | 41 s |
| Aligned within a minute | 0 | 19 |
| Average share of a session spent aligned | 46 % | 84 % |
| Median miss, measured at the base stations | 3.8 cm | 0.9 cm |

17 of the 28 sessions were never used for tuning. All are from one room and one headset. The times only count sessions that
aligned, and the miss is from the 19 sessions where both methods could be scored. The old method ran without the
optional switches that were in daily use, three long sessions were left out because the old method's runs weren't
finished, and five more had no usable flashes or station positions.

Known limits:

- While you sit still with two stations at eye level, devices can be 15 to 35 cm off until you move your head.
- A few cold starts locked on more than 40 cm off in replays: about 1 in 240 with three stations, 6 in 430 with two. It
  keeps checking itself, and should correct that.

## Build

Install [Monado's dependencies](https://monado.freedesktop.org/getting-started.html), plus libusb and hidapi, then:

```sh
git clone https://github.com/Block-Flock/psvr2-lhsync
cd psvr2-lhsync
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
	-DCMAKE_INSTALL_PREFIX=$HOME/psvr2-lhsync/install \
	-DXRT_BUILD_PSVR2_PASSTHROUGH_LAYER=OFF
ninja -C build install
```

Leave the last option out to also get camera passthrough, which needs Rust. See
[PSVR2_PASSTHROUGH.md](../PSVR2_PASSTHROUGH.md).

## Use

1. Unpack an [OpenHouse release](https://github.com/YusufOzmen01/openhouse/releases) to `~/openhouse-linux-x64`.
2. Turn off any other playspace calibration for these devices, such as motoc.
3. Turn on the base stations and controllers, and close SteamVR. Then:

   ```sh
   tools/psvr2-openhouse/psvr2-driver start
   ```

   It records what the sync sees, about 200 MB an hour, so that a problem can be replayed. `start --no-record` doesn't.
4. Start your apps with `XR_RUNTIME_JSON` set to the path that `psvr2-driver status` prints as `runtime`.
5. Look around the room. The log says `lighthouse: LOCKED` when it is aligned, usually within a minute.

More in [doc/psvr2_lighthouse_sync.md](../doc/psvr2_lighthouse_sync.md) and [doc/openhouse.md](../doc/openhouse.md).

## Reporting a problem

Open an issue with your base stations (1.0 or 2.0, how many, which firmware) and the `lighthouse:` lines of the log. Logs
and recordings hold the serial numbers of your devices and the layout of your room, so look before you post them.

## Credits and licences

- [Monado](https://gitlab.freedesktop.org/monado/monado) and its contributors, BSL-1.0. The original readme is
  [here](../README.md).
- The PS VR2 driver by Beyley Cardellio, Joel Valenciano and others.
- [QuestLHSync](https://github.com/CreoleVR/QuestLHSync) by CreoleVR and
  [YusufOzmen01's fork](https://github.com/YusufOzmen01/QuestLHSync), MIT: the idea, and the solver still used for 2.0
  stations.
- [OpenHouse](https://github.com/YusufOzmen01/openhouse) by YusufOzmen01, MIT. Not included, get it from there.
- [xr_passthrough_layer](https://github.com/yshui/xr_passthrough_layer) by Yuxuan Shui, MIT.

New code here is BSL-1.0 like Monado, and was largely written with Claude. Not affiliated with Sony or Valve.
