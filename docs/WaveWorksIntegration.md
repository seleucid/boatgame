# WaveWorks Integration

The project now has an optional WaveWorks bridge, but the NVIDIA SDK remains outside this
repository. The WaveWorks package is proprietary NVIDIA code and assets, so the repo references a
local SDK path instead of copying DLLs, shaders, or DDS files into source control.

Tested local SDK root:

```text
C:\Users\telius\Downloads\WaveWorks_example-2.0.0-win64\WaveWorks_example-2.0.0-win64
```

## Current Integration Layer

`BoatPhysics/WaveWorksInterop.h` exposes engine-agnostic configuration structs for:

- wind/swell spectral wave parameters,
- WaveWorks simulation/readback settings,
- local waves for wakes and prop wash,
- quadtree geometry parameters.

`MakeWaveWorksDemoLikeInteropConfig()` mirrors the NVIDIA sample defaults closely enough to use as
the starting point for the water look in the screenshot: Beaufort wind `4.7`, short base fetch
`0.1 km`, long swell fetch `520 km`, UV warping `0.03 / 2.0`, foam thresholds, a `512` local-wave
grid, and a `64` cell quadtree.

`MakeWaveWorksInteropConfig(WindSeaPreset)` maps this project's sea-state controls into the same
WaveWorks fields. That is the path to keep boat physics, wakes, and renderer water using the same
wind direction, roughness, swell, foam, and readback assumptions.

When CMake is configured with `BOATPHYSICS_ENABLE_WAVEWORKS=ON`, the bridge includes
`GFSDK_WaveWorks.h` and can build real GFSDK parameter structs. This intentionally stops before
creating a D3D12/Vulkan renderer; the current Win32 prototype is a dependency-free GDI window and
cannot render WaveWorks directly.

## First Driving Renderer

`WaveWorksDrivingViewD3D11` is the first real WaveWorks-powered playable view. It compiles the SDK's
D3D11/NVRHI ocean renderer, sky renderer, quadtree renderer, foam textures, and HLSL shaders from
the local SDK folder, then adds this project's offshore 47 physics controller and a lightweight
rendered chase-view boat.

Controls:

- `W/S`: throttle ahead/reverse.
- `A/D`: steer.
- `Q/E`: drive trim down/up.
- hold right mouse button: orbit chase camera.
- mouse wheel: chase-camera distance.
- `R`: reset boat.

Run it after the WaveWorks-enabled configure:

```powershell
cmake --build build-waveworks --config Release --target WaveWorksDrivingViewD3D11
.\tools\run_waveworks_driving_view.ps1
```

The launcher matters because the WaveWorks sample utility searches for `media/*.dds` relative to the
process working directory. Launching `.\build-waveworks\Release\WaveWorksDrivingViewD3D11.exe`
directly from the repo root can fail with `Unable to load texture file [media/sky_dome_1.dds]`.

This is a visual WaveWorks integration first. Boat physics still uses the existing deterministic CPU
`OpenWaterWaveSurface` as a startup fallback, but normal fixed-step physics in this target now uses
a WaveWorks readback-backed `IWaterSurface` adapter. The adapter advances the WaveWorks wind/local
readback cursors, maps this project's X/Z horizontal coordinates into WaveWorks X/Y coordinates,
uses WaveWorks `.z` displacement as water height, estimates local normals with finite differences,
and falls back to the CPU sea only while the asynchronous WaveWorks readback pipeline is not ready.

The current adapter samples WaveWorks point-by-point and performs one horizontal-displacement
inverse step so the hull is close to the choppy surface the shader draws. That is correct enough for
first gameplay feel testing. The next optimization step is batching all hull sample points per
physics tick so triangle clipping does not issue one WaveWorks readback call at a time.

For now the driving view uses WaveWorks render-synchronized staging. That makes the boat wait for a
current staged WaveWorks frame before sampling readback, which is preferable while validating that
the hull visually rides the rendered water instead of a different wave timeline.

## Configure

```powershell
cmake -S . -B build-waveworks `
  -DBOATPHYSICS_ENABLE_WAVEWORKS=ON `
  -DBOATPHYSICS_WAVEWORKS_ROOT="C:/Users/telius/Downloads/WaveWorks_example-2.0.0-win64/WaveWorks_example-2.0.0-win64"

cmake --build build-waveworks --config Release --target WaveWorksIntegrationProbe
.\build-waveworks\Release\WaveWorksIntegrationProbe.exe
```

The probe checks that the SDK root, D3D12 DLL, foam textures, wind texture, and ocean shaders are
present, then builds the GFSDK parameter structs. It does not open a graphics window.

## Runtime Architecture

For the real playable WaveWorks version, keep this split:

1. A renderer module owns WaveWorks wind waves, local waves, quadtree, shaders, textures, and DLL
   loading.
2. A water adapter implements `IWaterSurface` by using WaveWorks displacement readback, with a
   CPU-matched predictor/fallback while waiting for readback.
3. `BoatHydroController` continues to sample only `IWaterSurface`, so physics does not depend on
   D3D12/Vulkan objects.
4. Boat wakes, prop wash, and hull impacts feed WaveWorks local-wave disturbances and also feed the
   physics water sampler after readback latency is accounted for.

The important WaveWorks loop is:

1. Build wind/local/quadtree params from `WaveWorksInterop`.
2. Create WaveWorks wind and local simulations for D3D12, D3D11, or Vulkan.
3. Each fixed tick, set simulation time, kick the simulations, advance the readback cursor, and fetch
   displacements for the boat hull sample points.
4. Each render tick, advance the staging cursor, get WaveWorks rendering data, bind displacement,
   gradient, foam, foam-bubble, wind-gust, and sky textures, then draw quadtree nodes.

Readback is asynchronous. Treat sampled water as time-stamped data; otherwise the hull will appear to
drive on a different wave surface than the renderer shows.

## What To Use From The SDK

Useful assets and code paths from the local WaveWorks package:

- `include/waveworks/GFSDK_WaveWorks.h`: public API and readback functions.
- `bin/NVWaveWorks_shared.d3d12.dll`: D3D12 runtime DLL for the renderer target.
- `media/foam_intensity.dds`, `media/foam_bubbles.dds`, `media/wind_gusts.dds`: the foam breakup and
  wind-texture look from the sample.
- `src/shaders/OceanSurfaceDS.hlsl`: applies cascaded wind displacement, local displacement, and UV
  warping to the quadtree surface.
- `src/shaders/OceanSurfacePS.hlsl`: combines WaveWorks surface params, foam, Fresnel reflection,
  sun glitter, and sky color.

The current CPU visual water approximates these ideas for fast iteration, but the direct WaveWorks
renderer should reuse the SDK shader/material structure instead of trying to make the GDI prototype
look identical.
