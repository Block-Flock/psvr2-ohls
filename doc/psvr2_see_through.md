# PS VR2 see-through mode

<!--
Copyright 2026, Monado contributors
SPDX-License-Identifier: BSL-1.0
-->

Press the function button on the headset to see your room, and press it again to
go back. See-through also turns off when you take the headset off and when Monado
stops.

Applications do not receive the function button while this is in use. Start
Monado with `PSVR2_SEE_THROUGH=0` to turn see-through off and give the button
back to them. Set `PSVR2_LOG=info` to log what the headset reports.

Each time see-through is switched, the headset stops sending poses for about a
second and then starts again at zero, wherever the head is. The driver hides that
jump, so that the player stays in place. Without poses it follows the head with the
IMU. In simulation that is a few centimetres off after each switch. `PSVR2_LOG=debug`
logs the poses around each switch, and how far off the IMU would have been over the
last second before it.

## Built-in see-through or camera passthrough

|                      | Built-in see-through      | Camera passthrough (`XR_HTC_passthrough`)  |
| -------------------- | ------------------------- | ------------------------------------------ |
| Drawn by             | the headset               | the PC, through the bundled OpenXR layer    |
| Works without Monado | yes                       | no                                         |
| Games over the room  | no known way              | yes, in applications that support it        |
| Image adjustments    | no known way              | possible, the PC has the frames             |
| Good for             | a quick look at your room | mixed reality, a room behind WayVR          |

## Protocol

| Report | Direction | Subcommand | Data                                             |
| ------ | --------- | ---------- | ------------------------------------------------ |
| `0x17` | set       | 1          | on (1) or off (0), then `0x03` (meaning unknown) |
| `0x97` | get       | 1          | 1 byte, 1 while see-through is on, updates late  |

The command was found by reading Sony's PC driver. On 2026-12-25 it showed the
room on a headset with Monado stopped and no DisplayPort signal, so the headset
draws the picture itself. The function button also worked while Monado was running.

`tools/psvr2_see_through_probe.py` turns see-through on for 10 seconds without
Monado. Run it with `--off` if see-through ever stays on.
