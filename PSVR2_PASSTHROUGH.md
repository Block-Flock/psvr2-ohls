# PSVR2 passthrough build

This branch contains the PSVR2 camera producer and the OpenXR passthrough API
layer in one Monado tree, so an Envision build does not need a separate layer
checkout or submodule. The layer needs Rust and is off by default. Turn it on with
`-DXRT_BUILD_PSVR2_PASSTHROUGH_LAYER=ON`, in Envision under **XR Service CMake
Flags**.

## Installed components

- Monado publishes 1016x1016 BC4 stereo frames to
  `$XDG_RUNTIME_DIR/psvr2-camera.bin`.
- `libxr_passthrough_layer.so` is built by Cargo and installed below the Monado
  prefix.
- `XR_APILAYER_YX_passthrough.json` is installed in the Monado prefix as an
  explicit layer and in `~/.local/share/openxr/1/api_layers/implicit.d` so
  Envision-launched WayVR processes load it without a separate environment
  variable.

The WayVR passthrough toggle uses `XR_HTC_passthrough`. No
`PSVR2_CAMERA_SHARE_PATH` setting is required for the default configuration.

## Build options

- `XRT_BUILD_PSVR2_PASSTHROUGH_LAYER=ON` builds and installs the bundled layer.
- `XRT_INSTALL_PSVR2_PASSTHROUGH_USER_MANIFEST=ON` installs the explicit user manifest.
- `XRT_INSTALL_PSVR2_PASSTHROUGH_IMPLICIT_MANIFEST=ON` installs the implicit user
  manifest that makes the WayVR passthrough toggle work when Envision does not set
  `XR_ENABLE_API_LAYERS`. Set `XR_DISABLE_PSVR2_PASSTHROUGH_LAYER=1` to disable it.
- `PSVR2_PASSTHROUGH_USE_INDEX_CAMERA=1` selects the original Valve Index
  camera path instead of the PSVR2 shared stream.

## Disconnect diagnosis

The runtime now survives transient swapchain acquisition failures and retries
on the next frame. Historical kernel logs on the development system also
contained USB protocol errors `-71`, timeouts `-110`, and "Maybe the USB cable
is bad?", so recurring USB disconnects still warrant testing a shorter
known-good USB 3 cable and a direct motherboard port.
