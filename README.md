# ColaCowboy2 Boat Physics

This repository currently contains a standalone C++20 hydrodynamics module for a custom engine.
On Windows it also builds a minimal playable prototype window for direct driving tests.

The custom-ocean sample includes a shared render/physics near-shore model based
on finite-depth dispersion, shoaling, refraction, depth-limited breaking,
whitewater dissipation, setup, and empirical run-up. See
[`docs/NearShoreWaves.md`](docs/NearShoreWaves.md) for the equations, primary
sources, tuning order, and known limits.

The first controller is intentionally CPU-side and engine-agnostic. It assumes SI units, Y-up
coordinates, local `+Z` forward, local `+X` starboard/right, and water queried through
`IWaterSurface`. `FlatWaterSurface` gives the requested v1 water plane at `Y = 0`.

## What The Controller Computes

- Triangle-clipped submerged hull sections.
- Hydrostatic buoyancy using `pressure = rho * g * depth`, applied at a pressure-weighted center
  on each submerged triangle.
- ITTC-style viscous skin friction along submerged hull surfaces.
- Quadratic normal pressure drag.
- Crossflow/lateral hull drag for sideslip and realistic speed loss in turns.
- Optional keel/skeg-like hull lateral plane for centerline tracking and yaw damping through the hump.
- Hard-chine/strake rail grip for localized planing side bite, lift, drag, and turn moments.
- Triangle-based added-mass response for water inertia in heave, pitch, and roll.
- Hydrodynamic pitch/yaw/roll damping from wetted hull surfaces.
- Transient water-entry slamming force gated by triangle wetness rate, panel orientation, and V-bottom deadrise relief.
- Aerated-water density, prop-bite loss, trim-tab softening, and rudder/skeg authority loss when the wave sampler reports steep whitewater crests.
- Froude-based displacement/semi-displacement wave-making resistance.
- Wave-slope added resistance when the boat drives up local open-water wave faces.
- Localized bow wave-impact resistance when the forebody drives into steep rising wave faces.
- Following/quartering-sea surf push and stern-yaw tendency when running down wave faces.
- Bounded bow-flare reserve buoyancy and aft drag when the forebody stuffs into steep water.
- Bounded bow-steering side force when a buried forebody sideslips in quartering seas.
- Bounded pre-planing stern squat around the displacement resistance hump.
- Apparent-wind aerodynamic drag and side force above the waterline.
- Savitsky-style planing lift correction for the displacement-to-planing transition, using effective wetted length and beam.
- Finite response for added Savitsky lift so dynamic planing support builds over time instead of snapping on.
- Planing pressure-center plus pitch/roll-rate response terms so empirical running-surface support changes with finite torque-arm bandwidth.
- Savitsky-style planing drag and spray/chine resistance paired with added planing lift.
- Froude-based transom ventilation relief so aft suction fades as a planing hull dries out.
- Optional transom trim tabs/interceptors that add stern lift, bow-down trim moment, asymmetric roll moment, drag, and aerated-flow softening.
- Propeller thrust applied at the propeller point, with load-coupled engine RPM response, pitch/diameter advance-ratio falloff, transient ventilation, cavitation load loss, windmilling/overrun drag, steering, trim, prop walk, and prop-wash rudder authority.
- Optional rudder/skeg/fin hydrodynamic control surfaces for waterborne turn forces, with stall, prop-wash authority, near-surface ventilation loss, and aerated-flow softening.
- CPU-sampled open-water waves through `OpenWaterWaveSurface`, including spectrum-normalized wind-sea presets, bounded Stokes-style crest shaping, optional secondary long swell, sampleable boat wake pulses, and a reusable stern wake emitter.

Use a simplified, outward-wound physics hull. Do not feed the render mesh directly unless it is
already low-poly and clean.

`BoatHullFactory` can generate a starter low-poly planing monohull physics hull, and
`SimpleBoatSimulator` provides a tiny deterministic tuning harness. A real engine should still use
its own rigid-body solver and only treat the simulator as a reference/sample.
The built-in presets currently include a small planing speedboat, a heavier displacement motorboat,
and an original 47 ft offshore deep-V class inspired by offshore performance boats without copying
any proprietary CAD hull.

## Build

```powershell
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

Run the tuning sandbox:

```powershell
.\build\Debug\SpeedboatTuningSandbox.exe
```

It prints CSV telemetry with forward speed through water, speed over ground, Froude number, slip angle, trim, planing center of pressure and lag,
submerged area, aeration, planing ventilation, wave drag, wave-slope resistance, squat, aerodynamic drag, lateral/keel tracking loads, planing lift/drag, engine load, thrust, and height. The
sample run tucks drive trim for launch, then trims out after planing so cruise running trim is part
of the check. Use it to tune one boat before moving the same parameters into the engine.

Run the wave sandbox:

```powershell
.\build\Debug\WaveRideSandbox.exe
```

It uses a deterministic wind-sea plus long-swell wave set with sharper crest shoulders and prints the same boat running over moving water with
aeration, planing ventilation, slamming, bow-impact, bow-flare, bow-steering, and water-height telemetry.

Run the turn-handling sandbox:

```powershell
.\build\Debug\TurnHandlingSandbox.exe
```

It applies a step steering input after the boat is planing and prints slip angle, bank angle, yaw
rate, planing center of pressure, and control-surface force telemetry.

Run the automated handling benchmark:

```powershell
.\build\Debug\BoatHandlingBenchmark.exe
```

It runs static float, drop recovery, acceleration, porpoising stability, throttle-chop coast-down,
environment wind/current, trim, trim-tab, on-plane turn and turn-release recovery,
forward/reverse docking, beam-current docking drift, wake-crossing, moderate-wave, rough-water,
long-swell, directional head/beam/following sea, and quartering following-sea scenarios for the
speedboat, plus flat-water and rough-water displacement motorboat scenarios and dedicated offshore
47 acceleration/rough-water scenarios, with pass/fail target bands including vertical ride-load
harshness and pitch/roll rate checks in wake and wave cases.
Use this before and after tuning so better-looking forces do not hide worse boat feel.

Run the playable prototype on Windows:

```powershell
.\build\Release\PlayableBoatPrototypeWin32.exe
```

Debug builds are also runnable:

```powershell
.\build\Debug\PlayableBoatPrototypeWin32.exe
```

Controls: `W/S` throttle, `A/D` steer, `Q/E` manual drive trim, `Z/X` manual trim tabs,
`F/G/H` tab balance, `T` trim assist, `C` camera, `1/2/3` sea state, `4` flat water,
`5` boat cycle, `6` current modes, `7` wind modes, `8` visual debug mode, `9` wave direction,
`R` reset, `Esc` quit.
Boat cycle includes the built-in speedboat, displacement boat, offshore 47 deep-V, and an optional
Meshy-derived OBJ physics hull loaded from `assets/boats/meshy_model/boat_physics_hull.obj`.
The matching textured Meshy visual asset is staged as `assets/boats/meshy_model/boat_visual.glb`
for a future renderer; the current Win32 prototype uses a GLB-derived software mesh with
backface-corrected winding for the Meshy slot while remaining a dependency-free physics test
window.
The window uses the same hydrodynamics, reference boat presets, and wave sampler as the tests.
It also emits bounded physics wake pulses into the water sampler, so crossing your own wake in a
tight turn uses the same force path as wind waves.
The Meshy asset slot uses the offshore 47 mass/propulsion tuning with the imported low-poly OBJ
physics hull, which makes it useful for first-pass asset validation without disturbing benchmarked
reference presets.

View the textured Meshy livery in the browser asset viewer:

```powershell
python -m http.server 8123 --bind 127.0.0.1
```

Then open `http://127.0.0.1:8123/tools/boat_asset_viewer.html`.
The HUD separates speed through water, speed over ground, and air-relative speed so current and
wind modes can be tuned against the forces they actually feed.
The visual debug overlay can draw hydrodynamic force vectors, water-contact probes, pressure-center
markers, and local aeration samples directly over the playable view.
The normal chase-camera water view projects a tessellated surface from sampled wave heights, then
uses sampled normal, aeration, and wind to drive crest highlights, trough shadowing,
distance/horizon reflection, WaveWorks-style sun glitter, anisotropic glints, normal-driven
horizontal chop, wind-stretched broken whitecaps, bubble-scale foam, and contact foam, so the visible wave geometry, whitewater, and
water-texture cues are tied to the same `IWaterSurface::Sample` data that reduces prop, trim-tab,
and rudder/skeg bite.
The HUD includes per-physics-tick hydrodynamic water sampling counters captured before visual
spray/foam emitters sample the water, so hull complexity, wave component count, and wake capacity can
be tuned against actual CPU-side boat-force work. It also reports force-cap hits and lost force
magnitude, which helps catch unrealistic slamming, planing, or wave loads being hidden by numerical
safety limits.

See `docs/BoatPhysicsTuning.md` for the recommended tuning order and runtime integration notes.
See `docs/OpenWaterWaveSurface.md` for the current CPU wave model and the math behind its samples.
See `docs/WaveWorksIntegration.md` for the optional NVIDIA WaveWorks SDK bridge, sample-like ocean
settings, and the renderer/readback plan.
See `docs/PlayablePrototype.md` for the current interactive prototype scope.
See `docs/HandlingBenchmark.md` for the automated maneuver checks and current target bands.

Optional WaveWorks SDK bridge:

```powershell
cmake -S . -B build-waveworks `
  -DBOATPHYSICS_ENABLE_WAVEWORKS=ON `
  -DBOATPHYSICS_WAVEWORKS_ROOT="C:/Users/telius/Downloads/WaveWorks_example-2.0.0-win64/WaveWorks_example-2.0.0-win64"
cmake --build build-waveworks --config Release --target WaveWorksIntegrationProbe
.\build-waveworks\Release\WaveWorksIntegrationProbe.exe
```

This verifies the local SDK resources and compiles the GFSDK parameter conversion layer. The current
Win32/GDI playable prototype still uses the CPU water approximation; a true WaveWorks driving view
needs a D3D12, D3D11, or Vulkan renderer module.

Run the first D3D11 WaveWorks driving view:

```powershell
cmake --build build-waveworks --config Release --target WaveWorksDrivingViewD3D11
.\tools\run_waveworks_driving_view.ps1
```

Controls are `W/S` throttle, `A/D` steer, `Q/E` trim, hold right mouse to orbit the chase camera,
mouse wheel for camera distance, and `R` reset. This target uses the SDK ocean, sky, quadtree,
WaveWorks shaders, foam textures, local-wave disturbance path, and WaveWorks displacement readback
for physics water samples. It keeps the CPU wave model as a startup fallback while the async
WaveWorks readback pipeline is priming.

## Engine Integration

Each fixed physics tick:

1. Fill `RigidBodyState` from your engine body.
2. Fill `BoatInput`.
3. Call `BoatHydroController::ComputeForces`.
4. Apply `ForceTorque::force` at the center of mass and `ForceTorque::torque` as world torque.

For real oceans later, implement `IWaterSurface::Sample` with your wave system. Keep the physics
and renderer decoupled so servers and fixed-step simulation do not depend on graphics resources.
