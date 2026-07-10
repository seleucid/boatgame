# Ocean Rendering Pipeline

The custom D3D11 ocean sample renders water as a layered medium. The main code
is embedded HLSL in `samples/CustomOceanDrivingViewD3D11.cpp`.

Related docs:

- `docs/OceanSimulationReferences.md`: Tessendorf/GPU Gems theory mapped to
  this codebase, including acceptance gates for surf changes.
- `docs/OceanSurfImplementationGuidelines.md`: practical rules for building
  stationary surf waves, aeration, and whitewater without boat-speed artifacts.
- `docs/LandAndIslandGeneration.md`: route-map land, SDF, seabed, wet sand, and
  island-generation rules.
- `docs/FeatureIndex.md`: fastest symbol map for finding systems.

## Feature Markers

Search these markers first:

```powershell
rg "FEATURE: OceanRendering/PSOcean|FEATURE: Coastline/Foam" samples/CustomOceanDrivingViewD3D11.cpp
rg "Coastline/BreakingWaveGeometry|surfTrainRuntimeMask|OceanSurfImplementationGuidelines" samples docs
```

## Theory References

Use these as the baseline when changing the water architecture:

- Jerry Tessendorf, **Simulating Ocean Water**:
  `https://jtessen.people.clemson.edu/reports/papers_files/coursenotes2002.pdf`
  - Best reference for a future spectral/FFT open-ocean surface.
  - Treats the ocean as a time-evolving frequency spectrum, not as texture noise.
  - If the project moves to FFT, the route coastline should become a separate
    shallow-water/surf coupling layer rather than being baked into the deep-water
    spectrum.

- NVIDIA GPU Gems Chapter 1, **Effective Water Simulation from Physical Models**:
  `https://developer.nvidia.com/gpugems/gpugems/part-i-natural-effects/chapter-1-effective-water-simulation-physical-models`
  - Best reference for the current analytic/Gerstner style vertex path.
  - Gerstner waves move vertices toward crests horizontally and produce sharper,
    more physical peaks than pure sine displacement.
  - Do not randomly change live wavelengths in the shader. GPU Gems describes
    controlled wave creation/fading when wavelength or amplitude changes are
    needed; abrupt or spatially varying wavelength changes create visual popping
    and phase artifacts.

## Core Order

1. **Opaque scene**
   - Terrain, seabed, vegetation, and boat write color/depth first.
   - Ocean later samples scene color/depth for refraction and depth cues.

2. **Route sampling**
   - `PSOcean` reads route data:
     - `R = terrainHeightRelativeToSeaMeters`
     - `G = signedShoreDistanceMeters`
     - `B = materialBlend`
     - `A = foamWetnessMask`

3. **Base wave slopes**
   - Macro ocean slope comes from `OceanWaveHeightSlope`.
   - Wake slope comes from `WakeDisplacementSlope`.
   - Shallow shore ripples are added as slope detail, not as a separate mesh.

4. **Water volume**
   - `BeerLambertCoastalWater` computes teal/turquoise water volume.
   - The volume color should remain alive even when foam/churn coverage rises.
   - Only bottom/refraction visibility should be reduced by surface coverage.

5. **Seabed and refraction occlusion**
   - `surfaceCoveragePre` is physical opacity from shore churn, route foam, wake foam, and crest foam.
   - `bottomVisibilityScale = 1.0 - surfaceCoveragePre`.
   - `refractionVisibilityScale = 1.0 - surfaceCoveragePre`.
   - These suppress seabed/refraction before final color composition.

6. **Surface stack**
   - Clear water is composed first.
   - Churn is layered over clear water with `churnCoveragePre`.
   - Foam is layered over churned water with `foamAlpha`.

## Key Signals

| Signal | Meaning |
| --- | --- |
| `routeWaterCoverage` | Whether route water should exist at this pixel. |
| `routeFoamCoverage` | Route-map swash/foam budget from `EvaluateRouteSwash`. |
| `routeVisualFoamDensity` | Visible lacy shoreline foam density. |
| `routeShoreBreakActivity` | Shore-specific activity signal independent of macro breaker cues. |
| `routeChurn` | Dense, turbid surf opacity signal. |
| `surfaceCoveragePre` | Physical coverage used to hide seabed/refraction. |
| `foamAlpha` | Final visible foam brightness/appearance alpha. |
| `gatedWakeFoam` | Wake foam source, lower occlusion than shore churn. |
| `gatedCrestFoam` | Crest foam source, minimal occlusion. |

## Geometry-First Breaking Waves

The current sample does **not** use an FFT ocean. It uses a static ocean grid
(`kOceanGrid`) whose vertices are displaced in `VSOcean` by analytical
wave components. `OceanWaveHeightSlope` exposes matching analytical height and
slope for the pixel shader. That means the correct place to make waves stand
up, bunch together, and crash onto the beach is the vertex displacement path,
not another foam color pass in `PSOcean`.

The target surf behavior is:

1. Deep-water waves travel normally.
2. As depth decreases, the wave base slows on the seabed.
3. Wavelength compresses and crests crowd together.
4. Wave height rises as energy is squeezed into shallower water.
5. When height/depth exceeds the breaking threshold, the front face pitches
   forward.
6. After collapse, vertical crest energy becomes a thin swash/backwash layer
   moving up and down the beach.

Expected visual output:

- Deep water remains teal/blue and moves with broad ocean waves.
- Near shore, waves become taller and steeper before any whitewater appears.
- Whitewater appears only as the optical consequence of a crest breaking or
  turbulent swash, not as a static shoreline paint band.
- Foam/aeration travels with the wave body toward shore.
- Calm shallow water may be clear/turquoise, but it should not spawn sitting
  white patches.
- The waterline should not move with boat speed. Any surf pattern synchronized
  to boat velocity is a domain/phase bug, not a tuning problem.

## Visual Goal: Miami-Style Active Beach

The visual north star is a bright Miami/GTA-style beach seen from an elevated
game camera. The reference is the supplied aerial beach image with pale sand,
turquoise water, multiple broken surf lines, swimmers/boats for scale, and
whitewater moving as wave energy rather than sitting as a shore stain.

The latest supplied aerial crop is the explicit visual goal. Treat it as the
look-development target for coastline work, not just a loose inspiration. The
first read should be saturated teal-green water with active, irregular breaking
wave fronts; the second read should be pale beach sand, narrow damp swash, and
shore activity. The shoreline should feel like a moving surf system, not a
static material boundary.

Composition targets from that reference:

- Water is the dominant first read: saturated emerald/turquoise offshore, with
  depth variation and glitter, not a pale transparent sheet over white seabed.
- The shore has several active wave fronts. Whitewater appears as moving,
  irregular ribbons and broken patches that are roughly parallel to the beach,
  then fragments into turbulent swash near the sand.
- The beach is mostly pale cream, but the immediate swash line is a narrow,
  darker damp strip. The wet strip is under the active water reach, not a gray
  decal separated from the water.
- Whitewater density varies by energy source: shore breakers are thick and
  opaque, boat wakes are aerated trails, and residual lace is thin and porous.
- The surf zone has cross-shore motion. Foam and aeration must visibly travel
  toward the sand and then disperse; static shoreline foam is a failed result.

- Dry beach is pale cream sand with subtle warm/gray variation, not brown mud
  and not a flat white void.
- Wet sand is a narrow, darker, smoother transition at the swash line. It
  should sit under and slightly behind the active water edge, not move as a
  sliding decal.
- Shallow water stays saturated turquoise/teal. The seabed may influence the
  color, but it must never turn the water into a white sand sheet.
- Breaking waves form irregular white ribbons that travel toward the beach.
  Whitewater should read as aerated water from crashing crests and swash, not
  static foam pollution trapped along the shore.
- Multiple surf lines can exist in the near-shore zone: an offshore breaking
  line, broken turbulent water moving shoreward, and thinner residual lace near
  the sand.
- Foam density is discontinuous and directional. It is stretched along the
  wave crest and advected cross-shore, with teal water visible between broken
  patches.
- Boat wakes are separate, stronger local disturbances. They should create
  white aerated trails and cross over the teal water without defining the whole
  shoreline look.
- The beach/water transition is energetic but cohesive: teal water, white
  breaking crests, darker wet sand, and pale dry sand should blend through
  motion and aeration rather than hard color bands.

Reference acceptance gates:

- From an elevated camera, at least two readable breaker or residual whitewater
  lines should be visible in the near-shore water when sea state is active.
- Whitewater must be patchy and directional: stretched roughly along wave
  crests, moving cross-shore toward the beach, and dispersing into lace. It
  must not sit as a uniform border on the shoreline.
- Calm water between breaker lines should remain saturated turquoise/emerald,
  with dark depth variation and sun glitter. It must not become a white shallow
  shelf or flat cyan glass.
- The wet sand strip should live under the active water reach and just behind
  it. A gray strip separated from the water edge is a failed result.
- The surf must be independent of boat and camera speed. If breaker phase,
  foam, or wave bumps accelerate with the boat, the implementation is using the
  wrong domain or phase coordinate.
- Rectangular surf holes, route-tile silhouettes, or mesh-domain patches visible
  through the water are failures, even if the color palette is close.

Failure cases relative to this goal:

- White slabs or polygonal patches that do not travel like waves.
- Foam that remains glued to the shore while the water surface stays flat.
- Shallow water becoming transparent before the wet sand band, exposing
  geometric seabed shapes.
- Wet sand or surf masks changing speed with boat/camera movement.
- A coast that looks calm like a lake unless the boat wake is present.

Useful public-water approximations:

```hlsl
// McCowan-style breaker cue. gamma is commonly around 0.6-0.78.
float heightDepthRatio = waveHeight / max(depth, 0.25);
float breakCue = smoothstep(0.60, 0.78, heightDepthRatio);
```

For a Gerstner-like component, ordinary displacement is:

```hlsl
float theta = k * dot(direction, worldXZ) - omega * time;
worldXZ += direction * (steepness * amplitude * cos(theta));
worldY  += amplitude * sin(theta);
```

Near shore, the route SDF should redirect this into a surf-zone wave:

```hlsl
float2 shoreNormal = RouteSdfNormal(worldXZ); // inland
float shoal = 1.0 - smoothstep(0.6, 6.0, depth);
float localA = deepA * lerp(1.0, shoalGain, shoal);
float steepnessGain = lerp(1.0, 2.0, shoal);
float frontFace = smoothstep(0.0, 1.0, dot(waveDirection, shoreNormal));

worldXZ += shoreNormal * (pitchStrength * localA * breakCue * frontFace);
worldY  += localA * sin(deepK * dot(waveDirection, worldXZ) - omega * time);
```

Do **not** blindly push Gerstner steepness beyond 1.0 until the mesh folds over.
That can create self-intersection, depth fighting, and the same broken shoreline
artifacts that earlier clipping caused. Use controlled pitching, a clamped lip
shape, and local mesh resolution/tessellation before chasing visual foam.

Pixel shader foam/churn is secondary. It should only appear where the displaced
surface says a wave is breaking. If foam exists without the water surface first
standing up and moving into shore, the result reads as lake scum or pollution,
not surf.

The attempted dedicated `VSOcean` surf train is disabled in the lit path with
`surfTrainRuntimeMask = 0.0`, `surfTrainBreakCue = 0.0`, and
`surfTrainAerationCue = 0.0`. Do not evaluate a route `surfTheta` phase inside
`VSOcean`. The reason is architectural: the current ocean surface is the
camera/boat-centered `kOceanGrid`. A broad shoreline breaker evaluated on that
moving grid picks up boat-speed and LOD artifacts, so it reads as jumping slabs
instead of surf.

The correct implementation is the stationary shore/surf domain: a fixed
world-space surf band driven by the tested `NearShoreWaveModel`. The CPU solves
finite-depth dispersion and integrates phase across the bathymetry:

```text
omega^2 = g*k*tanh(k*h)
phase(s) = phase(s0) + integral(k(s) ds)
theta = bakedPhase - omega*time
```

Each surf vertex carries refracted direction and local `k` in `normal`, then
wave height, breaking loss, whitewater memory, and setup in `color`. `uv.x`
contains the stationary integrated phase. See `NearShoreWaves.md` for the full
shoaling, refraction, breaking, dissipation, setup, orbital-velocity, and run-up
equations. The result contributes:

- vertical crest lift;
- clamped shoreward pitch along the SDF normal;
- analytical shore-normal slope for lighting;
- stationary breaker cues, which can become whitecap/aeration;
- stationary aeration cues, which drive `PSOcean` opacity/churn/whitewater.

This is the minimum geometry signal required before `PSOcean` can make the wave
look like air entrainment instead of a static shoreline tint. Keep the
boat-centered surf-train diagnostic hard-zeroed; all route shoreline breaker
phase belongs to `VSSurfDomain`.

Current implementation entry points:

```text
Coastline/StationarySurfDomain
  kSurfDomainGrid           CPU grid resolution for the fixed surf band.
  NearShoreWaveModel        Builds the cross-shore physical transformation.
  BuildSurfDomainMesh       Builds absolute vertices and bakes the local wave state.
  VSSurfDomain              Shapes the baked state at theta = phase - omega*time.
  surfDomainVertexShader_   Pipeline object for the stationary surf domain.
  surfDomainVertexBuffer_   Fixed world-space surf-domain vertex buffer.
  surfDomainIndexBuffer_    Fixed world-space surf-domain index buffer.
```

The surf-domain depth/SDF bands are shared by `VSSurfDomain` and `PSOcean`
through named HLSL constants:

```text
kSurfDomainDepthEnter / kSurfDomainDepthFull
kSurfDomainDepthFadeStart / kSurfDomainDepthFadeEnd
kSurfDomainSdfOffshoreEnter / kSurfDomainSdfOffshoreFull
kSurfDomainSdfLandFadeStart / kSurfDomainSdfLandFadeEnd
```

Do not duplicate these values as local literals in the vertex and pixel paths.
If the masks diverge, the geometry can stand up in one band while foam/churn is
evaluated in another, which reads as missing breakers or shoreline pollution.

Manual visibility guardrail: the sample window title reports `surf V/I`.
If it shows `surf 0/0`, the stationary surf domain is absent and shoreline
breakers cannot be visible no matter how `PSOcean` is tuned.

The stationary domain is drawn after the boat-centered ocean grid and uses the
same `PSOcean` stack. Its phase is based on:

```hlsl
float localK = input.normal.y;
float2 direction = normalize(input.normal.xz);
float theta = input.uv.x - g_nearShoreParams.x * time;
```

`BuildSurfDomainMesh` bins route depth from 1200 m offshore to the foreshore,
then `NearShoreWaveModel::Build` solves `k`, group speed, conserved energy flux,
depth/Miche breaking limits, bore dissipation, radiation-stress setup, and
whitewater persistence. Local vertices apply Snell refraction and local-depth
correction before baking the state. Boat motion cannot change that phase.

The offshore significant height, period, and direction are the boundary
condition to `NearShoreWaveModel`; `VSSurfDomain` no longer samples a separate
open-ocean `handoffEnergy`. Energy and phase are transformed together once, so
geometry, breaker cues, and aeration cannot drift apart.

If surf speed changes when the boat accelerates, the bug is almost certainly a
regression back to the boat-centered `VSOcean` grid or a camera-relative phase
coordinate. Do not fix that by changing foam constants; fix the domain/phase.
On route water, the SDF supplies the cross-shore coordinate and normal. The
model anchors phase at the offshore boundary and integrates shoreward; it does
not use `dot(worldXZ,n)` as a periodic phase coordinate.

`PSOcean` also treats the stationary surf domain as the visual owner of the
near-shore SDF/depth band. The moving `kOceanGrid` is faded in that band through
`routeSurfOwnershipMask` / `movingGridSurfSuppression`, while the stationary
surf-domain pass keeps full alpha. This prevents the boat-centered grid from
showing through the surf region and reintroducing boat-speed-coupled coastline
motion.

`VSOcean` should not emit broad route-shoaling or route-aeration signals from
the boat-centered grid. It can still render open-ocean waves and wakes, but
coastal breaker/aeration ownership belongs to `VSSurfDomain`. If a future change
adds route depth gain, route ambient surf aeration, or shoreline foam gates back
to `VSOcean`, test boat acceleration immediately; that is the exact path that
made surf bumps move with vehicle speed.

The surf breaker cue must be part of the normal ocean breaker signal passed to
`PSOcean`:

```hlsl
float combinedBreakerCue = max(openOceanBreakerCue, stationarySurfBreakerCue);
output.breakerCue = combinedBreakerCue;
```

If the stationary surf breaker only affects `output.foam` or `output.aeration`, some
pixel-stage energy paths still read the surf as calm water. That disconnect
makes the break hard to see because `routeWaveEnergy`, churn, and diagnostics
are not using the same event.

## Aeration Optical State

The white in a crashing wave is not a flat material sitting on the shoreline.
It is air entrainment: the collapsing wave traps air under the surface and
breaks it into bubbles. Those bubbles scatter light broadly, so the water
changes from a teal absorbing volume into an opaque white/milky aerated volume.

`VSOcean` should eventually output or imply a breaker/aeration signal from the
shoaling geometry:

```text
aeration = 0.0 -> clear water
aeration ~= 0.3 -> milky teal swash/backwash
aeration ~= 1.0 -> dense white plunge at the breaking crest
```

`PSOcean` should interpret that signal as an optical state transition:

```hlsl
float aeration = saturate(vertexBreakCue + kineticSwashEnergy);

float3 aeratedColor = lerp(waterVolumeColor, float3(1.0, 0.96, 0.88), aeration);
float aeratedAlpha = lerp(waterAlpha, 1.0, aeration);
float bottomVisibilityScale = 1.0 - aeration;
float refractionVisibilityScale = 1.0 - aeration;
```

Do not use the same scalar for every visible white effect. Split aeration into
three phases:

| Phase | Meaning | Visual Treatment |
| --- | --- | --- |
| Plunge | The crest collapses because height/depth exceeds the break threshold. | Dense, opaque, mostly structureless white water that hides seabed/refraction. |
| Swash | Broken water runs up the beach and drains back. | Milky teal/white churn advected along the shore normal. |
| Residual lace | Bubbles rise and burst after the main energy decays. | Thin lacy foam/noise with lower opacity and persistence. |

Only the plunge and high-energy swash should strongly occlude the seabed.
Residual lace may be visually bright but should have lower physical occlusion,
especially for boat wake bubbles. This preserves the existing
occlusion/appearance split:

```text
surfaceCoveragePre = physical aeration density that hides bottom/refraction
foamAlpha          = visible bubble brightness on top of the water
```

The surf zone must not be treated as a single binary break point. Real surf has
a broad shallow-water aeration baseline plus a sharper plunging/breaking event:

```hlsl
// VSOcean concept, using route depth/SDF and stable analytical wave cues.
float surfBand = routeSurfBand;                         // broad SDF/depth surf region
float ambientSurf = surfBand * (1.0 - smoothstep(1.5, 6.0, depth));
float plunge = surfBand * smoothstep(0.50, 0.75, waveHeightProxy / max(depth, 0.22));

output.aeration = saturate(
    ambientSurf * lowMilkyWeight +   // shallow water looks agitated before it breaks
    plunge * crestAndSlopeCue);      // dense white air entrainment at collapse
```

`ambientSurf` should remain a low optical baseline, not a broad static white
paint layer. It makes the surf zone read as milky/agitated water while preserving
teal volume color. `plunge` is the high-energy cue that drives dense opacity,
bottom/refraction occlusion, and visible whitewater.

In `PSOcean`, use separate curves for those roles:

```hlsl
float visualAeration = smoothstep(0.045, 0.42, input.aeration);
float plungeAeration = smoothstep(0.48, 0.86, input.aeration);
float occlusionAeration = saturate(input.aeration * 0.34 + plungeAeration * 0.46);
```

This keeps calm shallow water from turning into shoreline pollution while making
the lead-up to a break visible before the actual white plunge appears.

LookDev warning: a correct `VSOcean` breaker cue can still be invisible if the
lit compositor applies conservative caps after interpolation. When validating a
new surf train, temporarily use lower `PSOcean` aeration thresholds and allow
plunge aeration to raise shoreline foam/churn opacity. The failure mode is a
shoreline that technically has `input.aeration > 0` but still reads as calm teal
water because `foamAlpha`, `churnCoveragePre`, or the route foam alpha cap keeps
the dense whitewater below perceptual visibility.

Aeration coordinates must be kinetic. Sample churn/foam noise in a coordinate
frame that moves with the breaking wave toward shore:

```hlsl
float2 n = routeShoreNormal;          // inland
float2 t = float2(-n.y, n.x);         // along shore
float2 advected = worldXZ - n * (time * swashSpeed * aeration);
float2 uv = float2(dot(advected, n), dot(advected, t) * tangentStretch);
```

Static world-space foam at the shoreline is explicitly the failure case. It
looks like pollution because it is not causally tied to a collapsing wave body.

Do **not** put a spatially varying shoaling/compression factor directly inside a
periodic wave phase:

```hlsl
// Bad: phase frequency includes x * compression'(x), which explodes near shore.
float theta = deepK * compression(worldXZ) * dot(direction, worldXZ) - omega * time;
```

The real derivative of that phase contains the product-rule term
`worldXZ * compressionGradient`. Since the ocean grid is camera-centered, those
large world coordinates slide as the boat moves, so the mistake appears as
boat-speed-synced bumps. The implemented stationary field instead integrates
`k(s)` on the CPU and stores the resulting phase at every surf vertex.

Implementation starting points:

```powershell
rg "VSOcean|OceanWaveHeightSlope|kOceanGrid|RouteSdfNormal" samples/CustomOceanDrivingViewD3D11.cpp
```

The route map SRV is already bound to the ocean vertex shader on slot `t5`
during ocean rendering, so `VSOcean` can sample route depth/SDF with
`SampleLevel` if the cost is acceptable. If the surf geometry needs to be
narrower than the current grid can represent, increase local mesh density or add
shore-focused tessellation before trying to fake the missing shape with foam.

Current broad-pass implementation characteristics:

```text
kOceanGrid                 = 384
kOceanRenderDomainMeters   = 5200
near-camera spacing        ~= 2.7m
kSurfDomainGrid            = 1537
stationary surf spacing    ~= 2.7m across the 4096m route tile
cross-shore solve          = -1200m..+12m, 1024 samples
wavelength/speed           = finite-depth dispersion at constant period
height                     = energy-flux shoaling plus depth/Miche limit
direction                  = Snell refraction plus directional-spread floor
breaking decay             = stable bore ratio 0.40, kappa 0.15
run-up                     = Stockdon R2 scale
stationary surf crest      = second harmonic plus bounded breaking pitch/lift
```

This still does not create detached overturning topology. A true plunging lip
will need adaptive surf tessellation plus spray/volume geometry.

The project rule remains: do not put local depth-dependent speed directly inside
periodic shader phase. The current implementation satisfies this with a
stationary integrated phase field. A future Boussinesq/SWE ribbon can replace
that field without changing the ownership contract.

## Pixel-Layer Breaking Cues

The existing pixel-layer cues are useful for diagnostics and for masking foam,
but they are not enough to create a breaking wave by themselves. Treat this
section as the visual consequence layer after `VSOcean` has created surf-zone
geometry.

The route shoreline SDF provides the local coordinate frame:

```hlsl
float2 n = routeShoreNormal;          // inland, from water toward land
float2 t = float2(-n.y, n.x);         // tangent along the beach
float shoreV = routeShoreDistanceMeters; // cross-shore SDF coordinate
float shoreU = dot(worldXZ, t);       // along-shore coordinate
```

The wave-height gradient comes from analytical wave slopes, not hardware
derivatives:

```hlsl
float4 ambientWave = OceanWaveHeightSlope(worldXZ, viewDistance);
float2 baseSlope = ambientWave.yz * routeShoalSwellWeight + WakeDisplacementSlope(worldXZ);
```

This avoids `ddx`/`ddy` pixel-quad noise and keeps the breaking mask stable at
grazing angles.

Breaking is approximated with a height-to-depth criterion:

```hlsl
float depthRatio = waveHeightProxy / max(routeDepthMeters, 0.22);
float heightDepthBreak = smoothstep(0.58, 0.86, depthRatio);
```

The front-face cue currently prefers the face where `-baseSlope` points inland:

```hlsl
float frontFace = smoothstep(0.010, 0.180, dot(-baseSlope, routeShoreNormal));
```

Key `9` shows the current stationary surf-domain diagnostic on route water:

- Red: stationary surf-domain breaker cue.
- Green: stationary surf-domain aeration cue, plus a faint surf-domain
  footprint so quiet surf-domain coverage is visible.
- Blue: stationary surf event, plus a faint surf-domain footprint.

Route water that remains black in this view is still the moving ocean grid or a
route pixel where the stationary surf domain does not own the surface. The
green/blue footprint must stay fixed to world/SDF coordinates while the boat
accelerates.

Important implementation detail: `VSSurfDomain` already multiplies its breaker
and aeration outputs by the surf-domain mask. `PSOcean` may use a tiny
`input.surfDomain` presence gate to reject the moving ocean grid, but it must
not multiply the breaker/aeration magnitude by the full surf mask again. Double
or triple gating makes real stationary surf events disappear before the
whitewater/aeration stack can see them.

`PSOcean` no longer owns a separate route-distance or dynamic shoreline foam
simulation. Those paths produced static "pollution" rings and camera/boat-relative
artifacts. The current ownership rule is:

- `VSSurfDomain` creates stationary, world/SDF-locked breaker and aeration
  interpolators.
- `PSOcean` converts those interpolators into `routePlungeFoamDensity`,
  `routeResidualFoamDensity`, and `routeChurn`.
- `routeVisualFoamDensity` and `routeChurn` feed `surfaceCoveragePre`, so surf
  aeration occludes seabed/refraction before the final color stack.

The required optical chain is:

```text
VSSurfDomain.breakerCue/aeration
  -> PSOcean routeVertexBreaker / routeVertexAeration
  -> routeSurfZoneKineticEnergy for broad milky churn
  -> stationarySurfCrestGate
  -> routePlungeFoamDensity + routeResidualFoamDensity
  -> routeVisualFoamDensity
  -> routeFoamCoverageForOcclusion
  -> surfaceCoveragePre
  -> bottomVisibilityScale / refractionVisibilityScale
  -> clearWater -> churnedWater -> coveredWater
```

`surfDomainChurn` is the matching dense-water path:

```text
routeVertexAeration + routeVertexBreaker
  -> surfDomainChurn
  -> routeChurn
  -> churnCoveragePre
  -> surfaceCoveragePre
```

This split is deliberate. `routeVisualFoamDensity` controls visible whitewater,
while `surfaceCoveragePre` controls physical occlusion of seabed/refraction.
Do not replace this with a final additive white overlay. If the bottom/refraction
terms are not suppressed before color integration, the shoreline returns to the
stained-glass artifact where seabed shapes remain visible inside whitewater.

Residual lace may still use anisotropic noise, but it is a visual breakup of the
stationary surf-domain aeration state, not an independent moving shoreline mask.
If shoreline whitewater appears while key `9` shows no stationary breaker/aeration
footprint, the wrong code path is active.

`PSOcean` must not reconstruct an independent surf sine/crest phase for
shoreline foam. The only crest gate for route whitewater is the interpolated
`VSSurfDomain` event state (`input.foam`, `routeVertexBreaker`, and
`routeAerationPlunge`). Noise in `PSOcean` may tear and lace that event, but it
cannot decide where the wave crest exists.

Important LookDev rule: broad surf-zone aeration is not visible foam. It can
make water slightly more turbid and more opaque, but it must not create large
white patches. Dense white should be gated by the moving crest-core breaker
phase from `VSSurfDomain`. If lit view shows white slabs while key `9` shows only
a broad green/blue footprint, `PSOcean` is treating ambient aeration as foam and
the output will look like pollution instead of breaking waves.

Current implementation names:

- `surfZoneAeration` in `VSSurfDomain`: broad shallow-water air entrainment
  proxy. It moves with the stationary surf phase and feeds churn/opacity.
- `breakerCue` in `VSSurfDomain`: crest/plunge event. It gates dense whitewater.
- `routeSurfZoneKineticEnergy` in `PSOcean`: broad surf-zone kinetic energy used
  for `routeChurn`, not for direct foam brightness.

## Common Failures

### No visible shore foam

Likely causes:

- `routeVisualFoamDensity` is near zero.
- Key `9` shows no stationary surf-domain breaker/aeration footprint.
- `foamAlpha` is capped too low.
- `routeShoreBreakActivity` is zero because the shore/depth gates are too narrow.

Search:

```powershell
rg "stationarySurfLace|routePlungeFoamDensity|routeResidualFoamDensity|routeVisualFoamDensity|foamAlpha|routeShoreBreakActivity" samples/CustomOceanDrivingViewD3D11.cpp
```

### White sheet over shallows

Likely causes:

- `foamAlpha` is too high across a broad area.
- `routeVisualFoamDensity` is not noise-broken.
- `surfaceCoveragePre` is being reused as foam brightness instead of only occlusion.

### Seabed shapes visible through surf

Likely causes:

- `bottomVisibilityScale` or `refractionVisibilityScale` is not applied before color integration.
- `surfaceCoveragePre` is too low for shore churn.
- Seabed mesh height/color is exposing dry terrain shapes underwater.

## Build And Test

```powershell
cmake --build build --config Debug --target CustomOceanDrivingViewD3D11
ctest --test-dir build -C Debug --output-on-failure
cmake --build build --config Release --target CustomOceanDrivingViewD3D11
```
