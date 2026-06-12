# OpenFOAM Offline Calibration Notes

This project should not run OpenFOAM at gameplay runtime. Use it offline to produce reference data for tuning `BoatHydroController`, then keep the real-time game physics CPU-side and deterministic.

## Local Installs Found

- `C:\Users\telius\Downloads\OpenFOAM-3.0.1\OpenFOAM-3.0.1`
- `C:\Users\telius\Downloads\OpenFOAM-v2012-windows10\OpenFOAM\OpenFOAM-v2012`

## Useful Local Cases

- `OpenFOAM-v2012\tutorials\multiphase\overInterDyMFoam\boatAndPropeller`
  Overset free-surface boat, propeller, and rudder example. Useful for understanding rigid-body setup, prop/rudder patch separation, and coupled hull/prop flow. Its `dynamicMeshDict` uses rigid bodies for hull, propeller, and rudder.

- `OpenFOAM-v2012\tutorials\multiphase\overInterDyMFoam\floatingBody`
  Six-DOF free-surface floating-body setup. Useful for heave/pitch/roll damping targets and validating that a hull responds plausibly to buoyancy and wave excitation.

- `OpenFOAM-v2012\tutorials\multiphase\interFoam\RAS\DTCHull`
  Duisburg Test Case ship resistance benchmark. It is not a planing speedboat, but it is useful for free-surface resistance workflow, mesh strategy, and force extraction.

- `OpenFOAM-3.0.1\tutorials\multiphase\interDyMFoam\ras\DTCHull`
  Older moving-mesh DTC hull example. Useful as a simpler comparison case if v2012 overset setup is too heavy.

- `OpenFOAM-3.0.1\tutorials\multiphase\interDyMFoam\ras\floatingObject`
  Older floating object case. Useful for quick buoyancy and free-surface response checks.

- `OpenFOAM-v2012\tutorials\multiphase\interFoam\laminar\waves`
  Wave-maker examples, including solitary, cnoidal, piston/flap, and irregular multidirectional waves. Useful for generating repeatable wave profiles to compare with WaveWorks and the CPU water sampler.

The confirmed local full paths are:

- `C:\Users\telius\Downloads\OpenFOAM-v2012-windows10\OpenFOAM\OpenFOAM-v2012\tutorials\multiphase\overInterDyMFoam\boatAndPropeller`
- `C:\Users\telius\Downloads\OpenFOAM-v2012-windows10\OpenFOAM\OpenFOAM-v2012\tutorials\multiphase\overInterDyMFoam\floatingBody`
- `C:\Users\telius\Downloads\OpenFOAM-v2012-windows10\OpenFOAM\OpenFOAM-v2012\tutorials\multiphase\interFoam\RAS\DTCHull`
- `C:\Users\telius\Downloads\OpenFOAM-v2012-windows10\OpenFOAM\OpenFOAM-v2012\tutorials\multiphase\interFoam\RAS\DTCHullMoving`
- `C:\Users\telius\Downloads\OpenFOAM-v2012-windows10\OpenFOAM\OpenFOAM-v2012\tutorials\multiphase\interFoam\RAS\floatingObject`
- `C:\Users\telius\Downloads\OpenFOAM-v2012-windows10\OpenFOAM\OpenFOAM-v2012\tutorials\multiphase\interFoam\laminar\waves\irregularMultiDirection`
- `C:\Users\telius\Downloads\OpenFOAM-3.0.1\OpenFOAM-3.0.1\tutorials\multiphase\interDyMFoam\ras\DTCHull`
- `C:\Users\telius\Downloads\OpenFOAM-3.0.1\OpenFOAM-3.0.1\tutorials\multiphase\interFoam\ras\DTCHull`

## What To Extract

Use OpenFOAM runs to build CSV/reference curves:

- resistance vs speed and Froude number
- pitch/trim vs speed
- sinkage/heave vs speed
- pressure centers on bottom/aft running surfaces
- slamming pressure and impulse from drop or wave-entry cases
- wave height/time series at fixed probes for comparison against WaveWorks settings
- Kelvin wake angle, stern wave amplitude, and transom trough depth from free-surface height slices
- foam onset proxy regions from steep free-surface slope, breaking wave patches, or high turbulence near the free surface

## How This Maps To Runtime Tuning

- Tune `pressureDragCoefficient`, `viscousDragScale`, `waveResistanceScale`, and `waveResistanceCoefficient` from resistance curves.
- Tune `planingLiftScale`, `maxPlaningLiftToWeight`, and center-of-pressure response from trim and wetted-length data.
- Tune `slammingStrength`, `slammingEntryRateForFullForce`, and deadrise relief from impact-pressure and drop-test curves.
- Tune `hydrodynamicPitchDampingCoefficient`, `hydrodynamicRollDampingCoefficient`, and added-mass parameters from heave/pitch/roll decay.
- Tune WaveWorks sea presets by matching probe time series and significant wave height, not by visual appearance alone.
- Tune WaveWorks local wake disturbances from OpenFOAM free-surface height slices: center trough depth, first divergent wave height, wake spread angle, and decay length.
- Tune WaveWorks foam thresholds from CFD-derived free-surface steepness/turbulence zones, but keep foam rendering in WaveWorks for runtime.

## WaveWorks Runtime Boundary

For the playable prototype, WaveWorks owns the visible ocean:

- Wind/swell waves: WaveWorks FFT spectrum and local shader resources.
- Crest foam: WaveWorks foam generation thresholds and dissipation.
- Boat wake: WaveWorks local-wave disturbances injected behind the transom.
- Spray particles: custom runtime particles later, because WaveWorks foam is surface foam, not airborne spray.

OpenFOAM should only produce reference curves and snapshots. It is too expensive and too non-deterministic for per-frame gameplay physics, but it is valuable for checking whether our simplified planing lift, wake, sinkage, and trim curves are in the right range.

## Next Calibration Step

Start with `OpenFOAM-v2012` cases because it contains the richer marine examples. The first practical target is the DTC hull force-extraction workflow, then replace the benchmark hull with a simplified speedboat/offshore hull when the meshing pipeline is stable.
