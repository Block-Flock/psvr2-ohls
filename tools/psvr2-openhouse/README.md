# Helpers for PS VR2 with OpenHouse

- `psvr2-driver start | stop | status`: starts Monado with OpenHouse and the lighthouse sync. It expects this tree
  installed in `$PSVR2_ROOT/install` (`~/psvr2-ohls/install` by default), and uses the OpenHouse that comes with it unless `$OPENHOUSE_PATH`
  is set. It records the sync's input unless told not to: `start --no-record`.
- `floor_height.py show | up | down | reset | interactive`: moves the floor while Monado runs.
- `psvr2_gaze_mjpeg.py`: serves the eye camera images on this computer for face tracking software.
