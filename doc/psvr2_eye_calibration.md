# PS VR2 eye tracking calibration

The headset works out gaze by itself. `psvr2-eye-calibration` measures how far that is off for your eyes and saves a
correction. It needs no Sony software and no AVX2.

1. Start `monado-service`, close other VR apps and put the headset on.
2. Measure without changing anything: `psvr2-eye-calibration --check`
3. Calibrate (about 30 seconds): `psvr2-eye-calibration`. Follow the dots with your eyes and keep your head still.
4. Run `psvr2-eye-calibration --check` again to compare.

It saves only if the result is clearly better on four dots that were not used for the calibration. If your Monado isn't
the active OpenXR runtime, add `--runtime /path/to/openxr_monado.json`.

The file is `~/.config/monado/psvr2-eye-calibration.txt`. The driver rereads it while running, usually within a second.
Delete it to go back to the headset's own gaze.

## What it changes

The correction applies to the combined gaze pose (`XR_EXT_eye_gaze_interaction`). The separate left and right eye
directions used by the face tracking extensions are not corrected.

It is separate from `PSVR2_GAZE_CALIBRATION_PATH`, which stores the headset's own calibration data. If you use both,
restore that data first and calibrate afterwards.

## Origin and status

The correction, the fit and the tool come from [PSVR2-DriverKit](https://github.com/mkooner/PSVR2-DriverKit) (BSL-1.0).
Its author measured one person: gaze fell 10 % short sideways and 14 % short vertically. This port has been tested with
a simulated headset only.

The headset also has calibration commands of its own (reports 0x0D and 0x8D). They are not used, because the units and
axes of the points they expect are unconfirmed.
