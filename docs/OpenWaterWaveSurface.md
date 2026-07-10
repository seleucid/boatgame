# Open Water Wave Surface

`OpenWaterWaveSurface` is the first gameplay water model. It is CPU-side, deterministic, and
implements `IWaterSurface`, so the hydrodynamics code does not care whether the water later comes
from this model, an FFT ocean, or a server-side approximation.

## Wave Formula

Each component starts as a linear deep-water wave:

```text
theta = k * dot(direction, world_xz) - omega * time + phase
k     = 2*pi / wavelength
omega = sqrt(g * k)
height += amplitude * sin(theta)
```

An optional bounded second-order/Stokes-style shape term can be layered on top:

```text
shape = min(0.5 * crestSharpness * k * amplitude^2, 0.35 * amplitude)
height += -shape * cos(2 * theta)
```

With the sampler's sine-primary phase, this raises crests, makes troughs shallower, and steepens
the wave shoulders without changing the mean height. `WaveComponent::crestSharpness` controls this
per component; `WindSeaPreset::crestSharpness` and `swellCrestSharpness` set the generated wind-sea
and swell bands. Keep swell shape lower than wind chop unless you deliberately want steep rollers.

The normal is derived from the height gradient, including the same second-order slope when enabled:

```text
dh/dx += steepness * amplitude * k * direction.x * cos(theta)
dh/dz += steepness * amplitude * k * direction.z * cos(theta)
normal = normalize((-dh/dx, 1, -dh/dz))
```

The water velocity is an approximate deep-water orbital velocity:

```text
depth      = max(height - world_y, 0)
atten      = exp(-k * depth)
horizontal += direction * steepness * amplitude * omega * cos(theta) * atten
vertical   += steepness * amplitude * omega * sin(theta) * atten
```

Second-order orbital velocity uses the second harmonic and decays with `exp(-2 * k * depth)`, so
the shaped crest affects shallow running surfaces more than deep submerged panels. That velocity
matters for boat feel. The hull should interact with moving water, not just a moving height plane.
The exponential depth decay keeps short surface chop from unrealistically pushing deep submerged hull
panels, trim tabs, rudders, and propellers with full surface velocity.

`SampleFiltered(worldPosition, minWavelengthMeters)` uses the same math as `Sample`, but skips wind
waves and wake pulses shorter than the requested wavelength. The boat controller uses this for
`BoatHydroParams::physicsMinWavelength`, so hull-scale wave resistance and bow-impact probes can
ignore visual chop while the unfiltered surface remains available for visuals, foam, and close water
effects.

The sampler also reports a lightweight `WaterSample::aeration` value around steep crests:

```text
local_steepness = steepness * amplitude * k
aggregate_slope = length(grad(height))
aeration ~= max(component_steep_crest, aggregate_slope_crest) * exp(-depth / depth_scale)
```

This is not rendered foam or a breaking-wave solver. It is a deterministic physics cue for
whitewater/aerated flow, letting the controller soften local density, planing support, control-surface
loads, and propeller bite when a boat runs through a steep crest. The per-component check catches
explicit steep waves, while the aggregate-slope check catches sharp crests formed by several shorter
waves crossing at the same point. `WindSeaPreset` exposes `crestAerationSlopeStart`,
`crestAerationSlopeFull`, `crestAerationHeightStart`, `crestAerationHeightFull`,
`crestAerationScale`, and `aerationDepthScale` for tuning this cue.

The controller also fits a local water plane across the sampled hull footprint to estimate whether
the boat is climbing a wave face. The fit uses bow, stern, beam, and diagonal probes so quartering
swell changes the encounter slope instead of only appearing as texture. That drives a bounded
added-resistance term, separate from slamming, so head seas cost speed even when individual panel
impacts are small. `HydroDebugState::waveEncounterPathSlope` is the signed slope along the boat's
horizontal through-water travel, and
`HydroDebugState::waveClimbSlope` is the positive part that drives this resistance.

## Boat Wake Pulses

`OpenWaterWaveSurface` can also carry lightweight, sampleable boat wake pulses. `AddBoatWake`
emits one transverse stern wake and two Kelvin-style divergent arms from a stern point. Each pulse is
sampled with the same height, normal, orbital velocity, and aeration output as the wind sea:

```text
along = dot(world - origin, wake_direction)
cross = dot(world - origin, wake_right)
envelope = gaussian(cross / half_width) * fade_in(along) * fade_out(along, age)
height += envelope * amplitude * sin(k * along - omega * age + phase)
```

This is not a full ship-wave solver, but it gives the physics system a deterministic wake field that
other boats, or the same boat in a tight turn, can ride through using the existing `IWaterSurface`
contract. `AdvanceWakes` ages and advects pulses with the configured current, `SetWakeCapacity`
keeps runtime cost bounded, and `ClearWakes` resets the dynamic layer when changing sea state.
`CollectWakeVisualCrestSegments` turns those same emitted pulses into short crest bands for
lightweight renderers. The Win32 prototype uses this shared helper in both top-down and chase
views, and the tests verify that visible crest centers sit on the sampled wake surface and disappear
when the underlying pulse lifetime expires. This keeps the visible Kelvin-style wake tied to the
physics water samples rather than being a separate cosmetic trail.
`BoatWakeEmitter` is the small reusable cadence helper: feed it the current `RigidBodyState`,
`HydroDebugState`, and hull length each fixed tick, and it emits from the stern only after the boat
has enough horizontal speed through the local water, wetted area, and horizontal stern travel
distance. The emitted wake trails the water-relative travel direction, so reverse motion and sideslip
do not incorrectly reuse the bow-forward direction. Vertical heave in waves does not advance the
emission cadence by itself.

## Presets

`BuildWindSea` creates a deterministic spread of waves around a wind direction. It is still a small
CPU sampler, but the components now follow a compact JONSWAP/Pierson-Moskowitz-like frequency shape
and are normalized to the requested wind-sea energy:

```text
target_variance = (significant_wave_height / 4)^2
sum(amplitude_i^2 / 2) = target_variance
```

The peak wavelength is fetch-limited for gameplay tuning:

```text
peak_wavelength ~= peakWavelengthScale * windSpeed^2 / g
```

`spectralPeakEnhancement` controls how concentrated the wind-sea core is. `directionalSpreadDegrees`
controls how far components fan around the wind direction, `shortWaveFraction` injects shorter chop
into the same normalized energy budget, and `crestSharpness` shapes the generated wind-sea
components into sharper crests while keeping their linear energy normalization predictable.

`MakeOpenWaterSeaPreset` provides the shared flat, calm, moderate, and rough open-water ladder used
by the playable prototype, water visual probe, and sandbox runs. Keep broad gameplay or art tuning
there first, then use local `WindSeaPreset` overrides only for scenario-specific tests.

An optional long-swell system can be layered on top with `swellHeight`, `swellWavelength`,
`swellDirection`, `swellComponentCount`, `swellDirectionalSpreadDegrees`, `swellSteepness`, and
`swellCrestSharpness`. Swell energy is normalized independently:

```text
wind_variance  = (significantWaveHeight / 4)^2
swell_variance = (swellHeight / 4)^2
total_Hs       = 4 * sqrt(wind_variance + swell_variance)
```

Use this for slower, longer-period encounters that shape pitch, roll, surf timing, and wave-slope
resistance without increasing short chop. The playable prototype's wave presets include small calm
swell, readable quartering moderate swell, and rough longer rollers so the chase view and the hull
forces both show more than short wind texture.

Use the preset generator for:

- gameplay tuning,
- deterministic tests,
- server-side physics,
- early open-water feel before rendering exists.

The same preset also stores `windDirection * windSpeed` in `WaterSample::windVelocity`. The boat
controller uses that as the apparent-wind reference for aerodynamic drag and crosswind side force.

For a final visual ocean, keep the same `IWaterSurface` contract. Rendering can use an FFT ocean or
WaveWorks-like system as long as physics can query matching height, normal, and velocity at fixed
tick time. The local WaveWorks sample is a useful visual target: it combines a quadtree ocean mesh,
cascaded displacement textures, local wave displacement, horizontal/choppy displacement, whitecap
foam textures, wind-gust roughness variation, Fresnel sky reflection, and a broad sun-glitter path.
The Win32 prototype mirrors the low-cost parts of that stack through sampled-height geometry,
normal-driven visual chop, broken foam texture, wind streaks, horizon reflection, and sun glitter.

## Sample Cost Telemetry

`OpenWaterWaveSurface` has optional sample counters for profiling the CPU water path. Enable them
with `SetSampleStatsEnabled(true)`, call `ResetSampleStats` at the start of a fixed physics tick,
then read `GetSampleStats` immediately after `BoatHydroController::ComputeForces` if you are tuning
the hydrodynamic budget. Capture a second snapshot later if gameplay or visual effects also sample
water. The snapshot reports total `Sample` calls, wave height/velocity component evaluations, wake
envelope tests, and wake contributions that actually affected height or velocity.

Keep the counters disabled in shipping builds unless the telemetry is needed. The counters are
intentionally simple single-thread state on the water object, which matches the current deterministic
fixed-step prototype. If an engine samples the same water object from several worker threads, gather
per-thread stats outside this class or guard access at the integration layer.

## Current Limits

- No shallow-water dispersion.
- No overturning or geometric breaking-wave surface; steep crests expose a scalar aeration cue.
- No full nonlinear Kelvin wake solver; wake pulses are a bounded gameplay approximation.
- No spatial LOD or tiled rendering mesh.
- No full JONSWAP/PM spectral integration or FFT ocean grid; `BuildWindSea` is a normalized real-time approximation with an optional secondary swell band.

These are deliberate v1 limits. The important part is that boat physics now runs against a moving,
sampleable open-water surface.
