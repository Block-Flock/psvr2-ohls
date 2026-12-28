# Helpers for PS VR2 with OpenHouse

- `psvr2-driver start | stop | status`: starts Monado with OpenHouse and the lighthouse sync. It expects this tree
  installed in `$PSVR2_ROOT/install` (`~/psvr2-lhsync/install` by default) and OpenHouse in `$OPENHOUSE_PATH`
  (`~/openhouse-linux-x64` by default). It records the sync's input unless told not to: `start --no-record`.
- `floor_height.py show | up | down | reset | interactive`: moves the floor while Monado runs.
- `psvr2_gaze_mjpeg.py`: serves the eye camera images on this computer for face tracking software.
