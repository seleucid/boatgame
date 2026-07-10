# Ocean Simulation References

This document translates the two baseline ocean references into concrete rules
for the ColaCowboy2 custom ocean sample. Use it before changing
`samples/CustomOceanDrivingViewD3D11.cpp`.

For implementation-level surf rules, read
`docs/OceanSurfImplementationGuidelines.md` first. That file is the practical
checklist for avoiding boat-speed-coupled surf, static shoreline foam, and
camera-relative wave phase.

## Source References

- Jerry Tessendorf, **Simulating Ocean Water**:
  `https://jtessen.people.clemson.edu/reports/papers_files/coursenotes2002.pdf`
- NVIDIA GPU Gems Chapter 1, **Effective Water Simulation from Physical Models**:
  `https://developer.nvidia.com/gpugems/gpugems/part-i-natural-effects/chapter-1-effective-water-simulation-physical-models`
- Emmanuelle Darles, Benoit Crespin, Djamchid Ghazanfarpour, Jean-Christophe
  Gonzato, **A Survey of Ocean Simulation and Rendering Techniques in Computer
  Graphics**:
  `https://arxiv.org/abs/1109.6494`
- KTH, **Simulating the Shallow Water Equations with an SBP-SAT scheme**:
  `https://kth.diva-portal.org/smash/record.jsf?pid=diva2:1980143`
- Solenthaler, Bucher, Chentanez, Muller, Gross, **SPH Based Shallow Water
  Simulation**:
  `https://matthias-research.github.io/pages/publications/SPHShallow.pdf`
- Yingst, Alford, Parberry, **Very Fast Real-Time Ocean Wave Foam Rendering
  Using Halftoning**:
  `https://ianparberry.com/techreports/LARC-2011-05.pdf`
- Algis, Bramas, Darles, Aveneau, **Arc Blanc: a real time ocean simulation
  framework**:
  `https://arxiv.org/abs/2503.03326`

## Project Guidelines

Use these rules before changing ocean, surf, foam, or boat-water interaction
code.

The short version:

- Use the current open-ocean grid for broad water, wakes, and normals.
- Use a future stationary surf domain for breakers.
- Use route SDF/depth as coastline state, not as a reason to paint foam.
- Use global time and world/shore coordinates.
- Do not put spatially varying depth/compression directly inside a wave phase.
- Treat whitewater as aeration caused by breaking geometry.

### 1. Separate Deep Water From Surf

Open ocean and breaking surf are different systems.

- Use the current analytic/Gerstner-style `kOceanGrid` for broad open water,
  local boat view, wakes, normals, and optical shading.
- Do not put broad beach breakers on the camera/boat-centered `kOceanGrid`.
  That grid follows the player and will make shoreline waves inherit boat speed
  or LOD motion.
- Implement true shore breakers on a stationary surf domain: an SDF-following
  ribbon mesh, a pinned local shoreline grid, or a tessellated surf band.

Good output:

- offshore waves keep a stable speed when the boat accelerates;
- surf keeps moving when the boat stops;
- breaker lines follow the coastline rather than the screen, camera, or route
  tile.

### 2. Keep Wave Phase Stable

Wave phase must be a function of stable world or surf-domain coordinates plus
global time.

Allowed:

```hlsl
float theta = k * dot(direction, worldXZ) - omega * globalTime;
```

Rejected:

```hlsl
float theta = k * shoal(worldXZ) * dot(direction, worldXZ) - omega * globalTime;
```

The rejected form changes the local wavelength by multiplying a periodic phase
with a spatially varying term. Its derivative includes the product-rule term
`worldXZ * gradient(shoal)`, which creates high-frequency spikes near shore and
makes waves appear tied to boat/camera motion.

### 3. Use Depth To Drive Surf Speed, Not Camera Motion

For a future surf ribbon or local SWE-style solver, wave speed should come from
local water depth:

```text
c ~= u +/- sqrt(g * h)
```

where `h` is water depth. This is the core reason surf waves slow, crowd, and
stand up in shallow water. A constant scrolling foam texture can never produce
that behavior.

Good output:

- wave spacing compresses toward shore on the stationary surf domain;
- swash/backwash moves up and down the beach slope;
- surf propagation is independent of boat speed.

### 4. Make Geometry Cause Whitewater

Whitewater should be the optical consequence of a wave event, not the cause.

Required order:

1. Surf geometry or surf-domain heightfield lifts and pitches a crest.
2. A breaker/aeration cue is produced from height/depth, slope, and front-face
   state.
3. `PSOcean` turns that cue into air entrainment: milky churn, plunge white, and
   residual lace.

Bad output:

- foam sits at the shoreline while no wave travels into shore;
- white patches remain stationary like pollution;
- `PSOcean` paints white over calm shallow water to fake a breaker.

### 5. Split Physical Occlusion From Visible Foam

Keep these signals separate:

- `surfaceCoveragePre`: physical density that hides seabed/refraction.
- `foamAlpha`: visible bubble brightness.

Dense plunge/swash should strongly occlude the bottom. Boat wake and residual
lace can be visually bright while remaining porous. Do not use final white color
as a late overlay to hide seabed shapes; suppress bottom/refraction before final
composition.

### 6. Use Foam As Dissipation, Not A Surf Substitute

Halftone/noise foam is useful only after the water state says bubbles exist.

- Foam density should come from breaker/aeration energy.
- Foam coordinates should advect with surf/swash velocity.
- Residual foam should dissipate behind the breaking event.
- Static shore foam is a failure, even if the texture looks detailed.

### 7. Couple Boat And Water Through Shared State

Boat wake, hydrodynamics, and rendered water should sample compatible water
height, velocity, and depth data.

- Boat wake should not drive shore-breaker speed.
- Shore breakers should not be evaluated from boat-centered phase.
- Future boat-fluid coupling should write/read a world-space disturbance layer
  or local fluid state, not only draw extra sprites.

### 8. Acceptance Gates For Any Surf Change

Do not accept a surf implementation unless these are true:

- Stop the boat: surf still propagates.
- Accelerate the boat: surf speed does not change.
- Disable foam color: wave geometry or surf-domain height still visibly stands
  up near shore.
- Disable surf geometry: whitewater disappears or drops to residual lace only.
- Move the camera: breaker phase stays locked to world/shore coordinates.
- Calm shallow water remains teal/clear, not a white sheet.
- Dense whitewater hides seabed/refraction before final color composition.

## What Each Reference Means Here

### Tessendorf

Tessendorf is the reference for a full spectral ocean. It models the ocean as a
time-evolving height field synthesized from many frequency-domain wave
components. The important production idea is not "add more noise"; it is that a
large ocean surface should have stable wave phase, energy distribution, and
dispersion over time.

In this project, Tessendorf is the future open-ocean target:

- FFT/spectral patch for broad ocean and swell.
- Stable phase independent of boat/camera motion.
- Choppy displacement derived from the wave spectrum, not arbitrary local
  texture offsets.
- Normal/detail fields that are mathematically tied to the same wave state.

Expected visual output:

- large-scale ocean motion remains coherent over kilometers;
- waves do not jitter or change speed when the boat moves;
- swell and chop have distinct scales but belong to one surface;
- the coastline surf is a separate shallow-water coupling layer, not a random
  modification of the deep-water spectrum.

### GPU Gems Chapter 1

GPU Gems is the reference for the current implementation style. The sample does
not currently use FFT; it uses an analytic mesh displaced by waves in `VSOcean`
and shaded by `PSOcean`.

The useful rules are:

- Sum a small number of geometric waves for the water mesh.
- Use smaller waves/normal detail for high-frequency ripples.
- Calculate surface orientation from analytical wave derivatives when possible.
- Use Gerstner/trochoidal displacement when sharper crests are needed.
- Control steepness; do not allow the displacement to loop over itself.
- Do not change the wavelength of an already active wave in place. Fade/reseed
  waves instead, or the crests expand/contract unnaturally.

Expected visual output:

- visible mesh waves have rounded troughs and sharper crests;
- vertices move horizontally toward crests instead of only moving up/down;
- normal detail provides small ripple motion without changing the main geometry;
- wave speed, direction, wavelength, amplitude, and steepness remain stable and
  independently tunable.

### Darles Survey

The Darles survey is the architectural warning for this project: deep-water
ocean and near-shore breaking water are not the same problem. Parametric,
spectral, and hybrid models are the right family for open water. Breaking waves
and shore interaction need a physically based shallow/near-shore treatment.

Project implication:

- Keep the existing analytic/Gerstner or future FFT surface for open water.
- Add a separate shore/surf layer for beach interaction.
- Do not keep trying to make `PSOcean` foam masks compensate for missing
  surf-zone geometry.

Expected visual output:

- offshore swells remain coherent and stable;
- near-shore surf behaves differently from deep water;
- whitewater appears because shore waves break, not because the shore SDF is
  painted white.

### Shallow Water Equations

SWE are the right simplified physics model for a future surf ribbon or local
shoreline heightfield. The important engineering idea is depth-dependent wave
speed. In shallow water, characteristic speed depends on local depth:

```text
c ~= u +/- sqrt(g * h)
```

where `h` is water depth and `u` is horizontal flow velocity. This is why waves
slow and crowd in shallow water.

Project implication:

- A dedicated surf ribbon should propagate in world space with speed derived
  from local route depth.
- The surf time variable must be global simulation time, never camera or boat
  movement.
- A surf train phase should be integrated on a stable shore domain, not by
  multiplying global world coordinates by a spatially varying depth factor.

Expected visual output:

- surf keeps moving when the boat stops;
- changing boat speed does not change surf speed;
- wave spacing compresses toward shore in a stable, continuous way;
- swash/backwash can run over the beach slope without the whole ocean mesh
  following the boat.

### SPH Shallow Water

The SPH shallow-water paper is relevant if the shoreline domain becomes sparse
or irregular. Its useful idea is not that this sample must use SPH immediately;
it is that arbitrary coast boundaries and partially filled domains are easier
when the surf layer is its own simulation domain.

Project implication:

- For a first version, use a stationary SDF-following surf ribbon mesh.
- If the coastline becomes complex, consider a particle or sparse-grid SWE layer
  for surf and swash.
- Keep this separate from the camera-centered open-ocean grid.

Expected visual output:

- surf conforms to coves, capes, and irregular shorelines;
- wave energy can collect and dissipate around geometry;
- no rectangular route-tile or moving-grid artifacts.

### Halftoned Foam

Parberry's foam work is a good guide for the residual bubble layer. It is not a
substitute for breaking-wave geometry. Use it after the physics or kinematic
surf cue says foam exists.

Project implication:

- Foam density should come from aeration/breaking energy.
- Halftone/dither masks are useful for making foam dissipate and avoid smooth
  alpha gradients.
- The foam mask should be advected with wave/swash velocity.
- Static shoreline foam is explicitly a failure case.

Expected visual output:

- residual lace breaks into granular, porous bubbles;
- foam fades out behind the breaking event;
- whitewater does not sit on the beach like pollution.

### Arc Blanc

Arc Blanc is the modern integration reference. The useful takeaway is that open
surface simulation, fluid-to-solid forces, and solid-to-fluid disturbance should
be connected through a framework rather than layered independently.

Project implication:

- Boat hydrodynamics should sample the same water state that renders the ocean.
- Boat wake and surf should use world-space fluid velocity/depth, not
  screen-space or camera-relative coordinates.
- Future wake coupling should feed a fluid disturbance layer, not just draw
  surface sprites.

Expected visual output:

- the boat wake is aerated but porous, not a solid slab;
- the wake does not change the speed of shore breakers;
- shore waves do not lock to the boat or camera;
- boat-water contact feels part of the same water system as the rendered ocean.

## Current Code Mapping

| Concept | Current Code |
| --- | --- |
| Open-ocean analytic waves | `VSOcean`, `OceanWaveHeightSlope` |
| Ocean mesh density | `kOceanGrid` in `CustomOceanDrivingViewD3D11.cpp` |
| Water optical volume | `BeerLambertCoastalWater` |
| Surface composition | `surfaceCoveragePre`, `churnCoveragePre`, `foamAlpha` |
| Route coastline state | `g_routeTexture`, `RouteDerivedWaterDepthMeters`, `RouteSdfNormal` |
| Disabled unstable surf train | `surfTrainRuntimeMask = 0.0` |

Useful search:

```powershell
rg "VSOcean|PSOcean|OceanWaveHeightSlope|surfTrainRuntimeMask|surfaceCoveragePre" samples/CustomOceanDrivingViewD3D11.cpp
```

## Stable Phase Rules

The ocean surface is currently camera/boat-centered. That is acceptable for
open-water rendering, but dangerous for shoreline wave trains.

Never put a spatially varying depth, SDF, or shoaling factor directly inside a
periodic phase:

```hlsl
// Wrong for this sample.
float theta = k * compression(worldXZ) * dot(direction, worldXZ) - omega * time;
```

The derivative of that expression contains a product-rule term proportional to
`worldXZ * gradient(compression)`. With large world coordinates and a
boat-centered grid, this creates high-frequency phase spikes that appear to move
with boat speed.

Allowed first-pass controls:

- stable base phase: `theta = k * dot(direction, worldXZ) - omega * time`;
- amplitude gain in shallow water;
- Gerstner steepness gain within safe bounds;
- clamped shoreward pitch;
- separate surf-domain geometry for true breaker trains.

Rejected visual output:

- bumps that speed up when the boat speeds up;
- white slabs attached to the camera-centered grid;
- surf bands that remain static on the shore while the water moves.

## Shoreline Architecture

Breaking surf should be a geometry event first and an optical event second.

Correct order:

1. A wave train travels toward shore on a stable domain.
2. Route depth/SDF defines the surf zone.
3. Wave height rises and horizontal displacement pitches the crest shoreward.
4. A breaker cue is emitted when height/depth approaches the breaking threshold.
5. `PSOcean` turns that breaker cue into aerated water, churn, and residual
   foam.

Wrong order:

1. Draw static foam/noise at the shoreline.
2. Try to make the foam look like a wave by tuning alpha.

That wrong order is what produced the "lake pollution" look.

## Required Surf Domain

The current `kOceanGrid` should not own broad shoreline breaker geometry. It is
boat-centered and too coarse for crisp plunging lips. The dedicated surf system
should be one of:

- a stationary SDF-following surf ribbon mesh;
- a stable local surf grid pinned to shoreline/world coordinates;
- a tessellated surf band generated from route SDF contours.

That domain should produce:

- parallel breaker lines that follow the coastline;
- independent shoreward travel speed;
- no coupling to boat speed;
- enough mesh density for broad crest lift and shoreward pitch;
- a breaker/aeration interpolator for `PSOcean`.

## Optical Consequences

White surf is air entrainment, not white paint. The pixel shader should treat
breaking water as a temporary optical state:

- clear teal water for calm volume;
- milky teal churn for partially aerated swash;
- dense white for plunge/breaker core;
- thin residual lace only after the main aeration decays.

Composition rules:

- `surfaceCoveragePre` controls physical occlusion of seabed/refraction.
- `foamAlpha` controls visible surface brightness.
- Do not use final foam color to hide seabed after the fact; suppress bottom and
  refraction before final water composition.
- Preserve teal water volume under churn; only seabed/refraction visibility
  should be reduced by coverage.

Expected visual output:

- seabed does not show through dense breaking surf;
- boat wake remains more porous than shoreline plunge foam;
- calm shallow water stays blue/teal, not white;
- foam travels with wave energy instead of sitting as a ring on the beach.

## Debug And Acceptance Gates

Before accepting a surf change:

- Key `9` should show breaker/aeration energy where waves physically stand up.
- The lit view must show wave geometry changing before whitewater appears.
- Pausing the boat must not stop surf propagation.
- Increasing boat speed must not change surf propagation speed.
- Whitewater must move shoreward with the crest or swash.
- Calm shallow water must remain teal/clear.
- Static shoreline foam without geometric wave motion is a failure.

Build/test gate:

```powershell
cmake --build build --config Debug --target CustomOceanDrivingViewD3D11
ctest --test-dir build -C Debug --output-on-failure
cmake --build build --config Release --target CustomOceanDrivingViewD3D11
```
