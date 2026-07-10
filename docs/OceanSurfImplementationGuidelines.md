# Ocean Surf Implementation Guidelines

This file is the practical guideline for coastline waves. Use it before editing
surf, foam, aeration, or shoreline wave code in
`samples/CustomOceanDrivingViewD3D11.cpp`.

The current failure mode is clear: shoreline "foam" has been used as a visual
patch for missing wave motion. That creates white pollution-like bands, static
shoreline rings, and boat-speed-coupled artifacts. The correct project direction
is a hybrid water system:

```text
open ocean surface + stationary surf domain + optical aeration layer
```

## Required Mental Model

## Project Direction From The Current References

Use this table as the default decision guide before editing coastline water.

| Area | Good For This Project | Avoid |
| --- | --- | --- |
| Open ocean | Keep the current analytic/Gerstner-style grid for broad swell, boat wakes, and optical shading. A future FFT/Tessendorf surface can replace this offshore layer. | Baking surf breakers into the boat-centered `kOceanGrid`. |
| Surf zone | Build and tune a stationary world-space surf domain or SDF-following ribbon that owns shore wave phase, crest lift, and breaker cues. | Screen-space, camera-relative, or boat-relative foam/wave coordinates. |
| Shallow-water physics | Use route depth/SDF to drive masks, amplitude, pitch, and eventually a shallow-water/travel-time solver where speed follows `sqrt(g*h)`. | Multiplying global wave phase by local depth/compression. That recreates boat-speed-coupled bumps. |
| Whitewater | Treat white as air entrainment from a breaking wave: plunge, milky swash, and residual lace. Feed it through `surfaceCoveragePre` and `foamAlpha`. | Static shoreline decals, sitting foam, or color tint used to hide missing geometry. |
| Boat interaction | Keep wakes as additive world-space disturbance/energy. Later, couple boat and water through shared height/velocity/depth state. | Letting boat speed, camera center, or wake foam drive shoreline breaker phase. |

The immediate project goal is not photorealistic barrels. It is a stable,
world-locked surf system where waves visibly approach shore, stand up, break,
and generate aeration without changing speed when the boat moves.

## Project Guideline Snapshot

Use these rules as the short checklist when a shoreline change looks wrong:

- If the artifact changes speed with the boat, inspect coordinate ownership
  first. Broad surf phase must not come from `kOceanGrid`, camera position,
  screen position, or boat velocity.
- If the artifact looks like a white slab or pollution ring, inspect the
  `PSOcean` coverage path. Visible whitewater must be gated by a moving
  surf-domain crest/breaker event, not by a broad shallow-water mask.
- If there is foam but no visible wave body, stop tuning foam. The missing
  feature is surf-domain geometry or a surf heightfield.
- If the wave body exists but whitewater is invisible, inspect the handoff from
  `VSSurfDomain` to `PSOcean`: `breakerCue`, `aeration`,
  `routePlungeFoamDensity`, `routeChurn`, `surfaceCoveragePre`, and
  `foamAlpha`.
- If shallow water becomes white everywhere, ambient surf-zone aeration is too
  visible. Keep broad aeration subtle; reserve dense white for plunge/breaker
  cores.

## Reference-Derived Engineering Guidelines

The survey/shallow-water/foam references all point to the same engineering
split: offshore waves and surf-zone waves are related, but they should not be
the same moving coordinate system.

### Resource-To-Decision Map

Use the new references this way:

- **Darles et al., ocean simulation survey**: justifies the split between
  parametric/spectral open-ocean waves and separate near-shore/surf simulation.
  Do not force one boat-centered Gerstner grid to solve both.
- **Shallow-water equation material**: use `c ~= sqrt(g*h)` as the long-term
  surf propagation rule. It requires a stationary surf state, travel-time field,
  or shallow-water/ribbon solver.
- **SPH/shallow-water boundary work**: use it as guidance for future solid/fluid
  and irregular-boundary coupling, not as an immediate shader noise trick.
- **Parberry foam rendering**: useful for residual foam density/halftoning after
  a wave breaks. It does not replace breaker geometry.
- **Integrated ocean frameworks such as Arc Blanc**: support the long-term goal
  of querying water velocity/height at any depth for boats and shore contact.
  That is future coupling work; current fixes should first remove boat-relative
  surf phase.

### Ocean Model Split

- Open water can stay parametric for now: analytic/Gerstner components are fine
  for broad swell, boat response, wake VFX, and visual normals.
- The surf zone needs its own stationary state: route SDF/depth define a
  shore-local coordinate system and ownership region.
- A future solver can use shallow-water equations or a sparse heightfield, but
  the first practical version should still obey the same ownership rule.

### Shallow-Water Speed

Shallow-water propagation speed is depth dependent:

```text
c ~= sqrt(g * h)
```

where `h` is local water depth. In code, this is a wave propagation rule, not a
safe one-line shader phase multiplier. A surf train should use this through a
stationary phase state, travel-time coordinate, or shallow-water/ribbon solver.

Do not do this:

```hlsl
// Bad: local speed/depth directly inside a global phase.
float theta = k * shoreV - k * time * sqrt(g * depth(worldXZ));
```

That phase changes as the route depth changes under the moving/camera-centered
mesh, so the visible bumps can inherit boat speed. If the project does not yet
have a stationary propagation state, use stable visual controls only:

- amplitude gain as depth becomes shallow;
- Gerstner steepness gain;
- clamped shoreward pitch;
- aeration from surf-domain breaker/height-depth cues.

### Foam And Aeration

Foam should be treated as a dissipation product, not the surf driver.

- Breaking geometry creates air entrainment.
- Air entrainment creates dense white plunge, milky swash, and residual lace.
- Foam density can use halftone/noise-style saturation to avoid flat decals, but
  it must remain advected by surf-domain velocity/phase.
- Static foam without water shape is a failed surf implementation, even if it is
  visually white.

Implementation split:

- `VSSurfDomain` emits the moving cause: broad crest lift, clamped shoreward
  pitch, `breakerCue`, and `aeration`.
- `PSOcean` renders the consequence: bottom/refraction occlusion, milky churn,
  plunge white, and residual lace.
- Broad ambient aeration may make water slightly turbid, but it must not become
  large visible foam patches. Visible white foam should be crest-phase gated.

### Boat Coupling

Boat wakes are local disturbance energy. They can add wake foam, surface
flattening, and spray, but they should not change shore breaker phase or speed.
If shoreline surf changes speed when the boat accelerates, inspect for:

- `g_oceanCenterDomainTimeCount.xy` or camera/ocean center used as surf owner;
- local vertex coordinates used instead of absolute `worldXZ`;
- local depth/speed inserted directly into a periodic phase;
- wake/boat speed reused as a shoreline surf time scale.

### Deep Ocean

Deep water is the broad open-ocean surface. The current sample uses an
analytical/Gerstner-style `kOceanGrid`. A future version may use an FFT spectrum.

Responsibilities:

- stable swell/chop motion;
- boat wakes and local normals;
- water volume shading;
- no broad beach breakers.

Do not solve surf by injecting coastline-specific phase changes into the
boat-centered open-ocean grid.

### Surf Domain

Surf is a near-shore wave system. It must be stationary in world or shore
coordinates, not attached to the camera, boat, or screen.

Responsibilities:

- depth-aware wave propagation toward shore;
- shoaling and crest lift;
- controlled shoreward pitch;
- breaker/aeration cues;
- swash/backwash movement on the beach slope.

The first implementation should be a stationary SDF-following surf ribbon or
stable local shore grid. A later implementation can become a shallow-water solver
or sparse fluid layer.

### Optical Aeration

Whitewater is not a texture. It is aerated water caused by a breaking wave.

Responsibilities:

- dense white plunge at the collapsing crest;
- milky teal swash/backwash;
- porous residual lace after the energy dissipates;
- occlusion of seabed/refraction where aeration is dense.

`PSOcean` should render the consequence of a wave event. It should not invent
the event from static shoreline noise.

## Non-Negotiable Rules

1. **World or shore coordinates only**

   Surf phase, foam advection, and aeration must be sampled from stable
   `worldXZ` or shoreline coordinates. When the route SDF is available, use the
   signed shore distance as the cross-shore coordinate:

   ```hlsl
   float s = RouteSignedShoreDistanceMeters(route); // cross shore, positive inland
   float2 n = RouteSdfNormal(worldXZ);              // inland
   float2 t = float2(-n.y, n.x);                    // along shore
   float shoreV = s;
   float shoreU = dot(worldXZ, t);
   ```

   `dot(worldXZ, n)` is only a fallback when no SDF distance is available. It is
   not equivalent on a curved coast because the normal field rotates and changes
   the phase coordinate. The same rule applies to pixel-layer foam and churn UVs:
   along-shore variation may use `dot(worldXZ, t)`, but cross-shore advection
   should advance the SDF distance directly.

   Never use camera position, screen position, boat-relative grid coordinates,
   or `center + localVertex` as the owner of a broad surf train.

2. **Global time only**

   Surf animation must use the global shader time, currently
   `g_oceanCenterDomainTimeCount.z`. It must keep moving when the boat stops and
   must not speed up when the boat accelerates.

3. **No spatial frequency explosion**

   Do not multiply a periodic phase by a spatially varying shoal/depth factor:

   ```hlsl
   // Bad.
   float theta = k * shoal(worldXZ) * dot(direction, worldXZ) - omega * time;
   ```

   The derivative contains `worldXZ * gradient(shoal)`, which creates extreme
   frequency spikes and boat-speed-coupled bumps on the current moving grid.

   First-pass safe controls are:

   - amplitude gain in shallow water;
   - controlled Gerstner steepness gain;
   - clamped shoreward pitch;
   - aeration from height/depth and front-face cues.

4. **Depth affects propagation through a solver or travel coordinate**

   Shallow-water theory gives wave speed:

   ```text
   c ~= u +/- sqrt(g * h)
   ```

   where `h` is local water depth. That does not mean "put
   `sqrt(g*h)` directly inside the phase at each pixel." For a moving wave train,
   depth-dependent speed must be integrated on a stationary surf domain or
   approximated with a stable travel-time coordinate. Direct local speed in a
   global phase will distort over time.

   Treat this as a hard implementation rule: `sqrt(g * h)` is a propagation
   speed, not a safe per-vertex phase multiplier. A correct depth-speed surf
   train needs one of these:

   - a stationary 1D/2D surf-domain state that integrates phase over time;
   - a precomputed travel-time field over route depth/SDF;
   - a conservative visual approximation that changes amplitude, steepness, and
     pitch without changing the periodic phase frequency.

   Do not put local depth, camera-relative center, or boat velocity into the
   denominator or phase of the breaker wave. That recreates boat-speed-coupled
   bumps instead of shore-propagating surf.

5. **Geometry before foam**

   A breaker must first exist as shape or heightfield state:

   ```text
   surf wave travels -> crest lifts/pitches -> height/depth trips breaker ->
   PSOcean renders aeration
   ```

   If foam is visible while the water surface stays flat, the implementation is
   not a breaking wave.

6. **Foam is dissipation**

   Foam appears after aeration and then decays. It is not the main surf signal.

   Good foam:

   - advects with shoreward swash/backwash;
   - stretches along the shore tangent;
   - fades behind the breaker;
   - participates in `surfaceCoveragePre` only according to physical density.

   Bad foam:

   - sits as a fixed white band;
   - appears in calm shallow water;
   - hides missing geometry;
   - changes speed with the boat.

7. **Separate physical coverage from visible brightness**

   Keep the existing compositing split:

   ```text
   surfaceCoveragePre = physical density hiding bottom/refraction
   foamAlpha          = visible surface bubble brightness
   ```

   Dense surf plunge should occlude the bottom. Boat wake and residual lace can
   remain bright but porous.

## Implemented Architecture

### Phase 1: Stationary Surf Domain Backbone (complete)

Build a new shore-focused mesh or domain that is not `kOceanGrid`.

Minimum requirements:

- vertices are in absolute world coordinates;
- generated from the route SDF/depth fields;
- covers only the surf band, not the whole ocean;
- samples `g_routeTexture` with `SampleLevel` in the surf vertex path;
- emits `breakerCue` and `aeration` to `PSOcean`;
- uses global time, not boat/camera-relative movement.

Acceptance:

- stopping the boat does not stop surf motion;
- accelerating the boat does not change surf speed;
- debug breaker signal stays attached to the coastline.

### Phase 2: Finite-Depth Surf Transformation (complete)

`NearShoreWaveModel` replaces the former fixed wave train and offshore
`handoffEnergy` heuristic. It bins route bathymetry, solves
`omega^2 = g*k*tanh(k*h)`, conserves energy flux while shoaling, applies Snell
refraction, caps height by the Miche and `0.78*h` limits, dissipates a broken
bore toward `0.40*h`, integrates radiation-stress setup, and retains decaying
whitewater memory. It bakes local direction/`k`/height/breaking/whitewater/setup
and integrated phase into the stationary mesh. `VSSurfDomain` only evaluates:

```hlsl
float theta = input.uv.x - g_nearShoreParams.x * time;
```

The same model supplies height, normal, finite-depth orbital velocity, and
aeration to `CustomOceanSurface::Sample`. Full equations and primary sources
are in `NearShoreWaves.md`.

Keep these layers distinct:

- broad geometry heave and shoreward surge;
- narrow moving crest-core breaker cue;
- crest-local plunge aeration plus lower decaying whitewater behind it.

Do not add a curling/plunging barrel until the surf mesh is dense enough for it.

### Phase 3: Aeration-Driven Optics

Use the surf-domain `breakerCue` and `aeration` as the cause of whitewater.

Minimum behavior:

- plunge: high aeration, dense white, strong bottom/refraction occlusion;
- swash: milky teal/white, shore-normal advection;
- residual lace: lower occlusion, lacy breakup, visible decay.

`PSOcean` should consume these signals through the existing composition stack,
not by adding late white paint.

Keep the stationary surf-domain band constants shared between `VSSurfDomain`
and `PSOcean`: `kSurfDomainDepthEnter`, `kSurfDomainDepthFull`,
`kSurfDomainDepthFadeStart`, `kSurfDomainDepthFadeEnd`,
`kSurfDomainSdfOffshoreEnter`, `kSurfDomainSdfOffshoreFull`,
`kSurfDomainSdfLandFadeStart`, and `kSurfDomainSdfLandFadeEnd`. Repeating those
numbers as independent literals in both shaders is not harmless; it lets the
geometry event and the optical event separate.

Do not recreate the surf crest phase in `PSOcean`. The pixel shader can only
break up, color, and occlude the whitewater event emitted by `VSSurfDomain`.
If `PSOcean` runs its own `sin(theta)` for shoreline foam, the foam can drift
out of phase with the displaced surf geometry and read as static pollution.

### Phase 4: Depth-Speed Solver (complete for the representative swell)

The stationary domain integrates the full finite-depth dispersion wave number,
not only the shallow approximation `sqrt(g*h)`. Future multi-band or interacting
surf should preserve one of these safe approaches:

- precompute or integrate phase/travel time across the surf domain;
- maintain phase state in a CPU/GPU surf solver;
- use a sparse Boussinesq/shallow-water heightfield or ribbon.

Unsafe approach:

- using `theta = k * shoreV - k * time * sqrt(g * depth(worldXZ))` directly as
  the full solution. It will distort because speed varies spatially.

## Code Search Map

Use these searches before changing implementation:

```powershell
rg "FEATURE: Coastline/BreakingWaveGeometry|VSOcean|surfTrainRuntimeMask" samples/CustomOceanDrivingViewD3D11.cpp docs
rg "PSOcean|surfaceCoveragePre|foamAlpha|routeChurn|aeration" samples/CustomOceanDrivingViewD3D11.cpp docs
rg "RouteSdfNormal|RouteDerivedWaterDepthMeters|g_routeTexture" samples/CustomOceanDrivingViewD3D11.cpp docs
rg "surfTheta|surfTrainBreakCue|surfTrainAerationCue" samples/CustomOceanDrivingViewD3D11.cpp
```

## Rejection Tests

Reject a surf change if any of these are true:

- surf speed changes when the boat speed changes;
- whitewater appears without wave shape;
- foam sits still against the beach;
- debug energy is tied to screen/camera coordinates;
- seabed polygons are visible through dense surf;
- calm shallow water becomes a white sheet;
- the route shoreline turns into disconnected white slabs.

Automated guardrail:

```powershell
cmake --build build --config Debug --target CustomOceanTests
build\Debug\CustomOceanTests.exe
```

`TestCoastlineSurfDomainOwnsRouteBreakingWaves` verifies the current source
ownership contract: route shoaling remains disabled on the boat-centered
`kOceanGrid`, the old `VSOcean` surf-train breaker/aeration cues are hard-zeroed
and do not evaluate a route `surfTheta`, `VSSurfDomain` uses fixed world-space
vertices plus `travelV`, and `PSOcean` consumes stationary surf-domain signals
while suppressing moving grid pixels in the surf ownership band.

`TestStationarySurfDomainBuildsDepthIntegratedTravelCoordinate` verifies that
`BuildSurfDomainMesh` uses `NearShoreWaveModel`, stores local physical state and
integrated phase in the stationary vertices, and does not restore a fixed shader
wavelength. The finite-depth unit tests independently verify the dispersion,
shoaling, refraction, breaking, and shared render/physics sampling contracts.

Implementation naming rule:

- `surfZoneAeration` is broad, phase-moving, shallow-water turbidity from the
  stationary surf domain. It should make surf water more opaque/milky through
  `routeSurfZoneKineticEnergy` and `routeChurn`.
- `breakerCue` is the crest/plunge event. It is the gate for dense visible
  whitewater and residual lace.
- If the coast looks like a lake with pollution, reduce direct foam brightness
  and check that `surfZoneAeration` is feeding churn instead of foam.
- If there is no visible break at all, key `9` should show whether
  `VSSurfDomain` is emitting `breakerCue` and `aeration` before changing
  `PSOcean` colors.
