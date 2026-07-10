# Land and Island Generation

This note documents the current route-map based land system used by
`samples/CustomOceanDrivingViewD3D11.cpp`.

## Related Docs

- `docs/FeatureIndex.md`: fastest map from feature names to files and symbols.
- `docs/OceanRenderingPipeline.md`: ocean shader composition, foam, churn, and alpha.
- `docs/OceanSimulationReferences.md`: Tessendorf/GPU Gems theory-to-code rules
  for stable waves and future surf architecture.
- `docs/OceanSurfImplementationGuidelines.md`: implementation rules for
  stationary surf-domain waves, aeration, and rejection tests.
- `docs/DebugControls.md`: runtime debug keys and what each debug view means.
- `docs/PhysicsContact.md`: route land contact and future object-on-land behavior.

Useful searches:

```powershell
rg "FEATURE: RouteMap|FEATURE: Coastline|FEATURE: OceanRendering" samples src docs
rg "RouteTerrainHeightRelativeToSeaMeters|RouteSignedShoreDistanceMeters" samples/CustomOceanDrivingViewD3D11.cpp
rg "routeVisualFoamDensity|routeShoreBreakActivity|surfaceCoveragePre" samples/CustomOceanDrivingViewD3D11.cpp
```

## Goal

The island renderer should not treat land as a binary mask. A hard land/water
cutoff creates square or jagged coastlines because the visual shoreline becomes
the edge of terrain triangles. The intended model is:

- generate a continuous terrain height field;
- generate a signed distance field for shore logic;
- let terrain and ocean depth intersection define the visible shoreline;
- use the SDF for palms, wet sand, foam, and beach grounding/friction.

## Ocean Reference Implications For Land

The ocean references in `docs/OceanSimulationReferences.md` only work if the
land system provides stable world-space inputs. Tessendorf-style FFT water and
GPU Gems-style analytic/Gerstner waves should not invent coastline state from
camera-relative ocean vertices, screen-space depth alone, or foam masks. They
need a consistent route-derived shoreline frame.

For this project, land generation must produce:

- a continuous terrain height field relative to mean sea level;
- a signed shore distance field where negative is offshore and positive is
  inland;
- stable SDF normals for shore-facing motion, wet sand, breaker alignment, and
  future surf-ribbon coordinates;
- a smooth underwater shelf color/material transition so Beer-Lambert water does
  not reveal hard seabed polygons;
- narrow wet/dry beach bands that are material state, not animated wave decals;
- stationary surf-domain inputs for any future breaking-wave layer.

This means the route map should define the physical coast, while the ocean
renderer decides how water behaves around it. The land generator should not
encode broad white foam, moving breakers, or boat-speed-dependent wave phase.
Those are ocean simulation outputs. The expected result is a stable beach and
seabed that future surf geometry can sample without inheriting camera or boat
motion.

## Route Map Contract

The route texture is `R32G32B32A32_FLOAT`. Its channels are currently:

```text
R = terrainHeightRelativeToSeaMeters
G = signedShoreDistanceMeters
B = materialBlend
A = foamWetnessMask
```

The CPU and HLSL access these channels only through named helper functions.
Do not add direct `.x/.y/.z/.w` or `.r/.g/.b/.a` reads outside those helpers and
the route texture generator.

## Field Meanings

`terrainHeightRelativeToSeaMeters`

: Height of the terrain relative to mean sea level. Positive values are dry
  land. Negative values are underwater seabed. Water depth is derived with:

```cpp
derivedWaterDepthMeters = std::max(-terrainHeightRelativeToSeaMeters, 0.0f);
```

`signedShoreDistanceMeters`

: Signed distance to the shoreline. Positive values are inland. Negative values
  are offshore. Zero is the waterline. This field drives shore normals, palm
  placement, wet sand bands, and foam/wetness masks.

`materialBlend`

: A sand/reef material control. For the current sand-island test, values bias
  toward sand, with lower values reserved for shallow reef-flat tinting.

`foamWetnessMask`

: A narrow visual mask around the shoreline and shallow flats. It is intended
  for wet sand, shoreline foam, and shallow-water color emphasis. Keep this
  narrow. Do not encode the whole reef flat or nearshore shelf as foam, because
  the ocean shader will then draw white patches far away from the actual
  beach/swash zone.

## Current Test Island

The current generator intentionally creates a large single sand island rather
than an atoll. This is a test case for the SDF/height architecture:

- large rotated ellipse as the base island;
- sinusoidal shoreline perturbations for natural edges;
- cape and cove lobes through angular masks;
- shallow underwater shelf around the island;
- positive SDF values inland and negative values offshore.

The test island is intentionally a single connected landmass. Avoid unioning
independent sandbar or spit SDFs with `max(...)` unless they are explicitly
gated to the main island, because that can create detached extra islands and
make the map look like a chain or atoll again.

This makes errors obvious. If terrain culling, ocean depth, grounding, or palm
placement still assume a binary land mask, the large island exposes it quickly.

## Terrain Mesh

The terrain mesh uses the route height field directly. It is no longer clipped
exactly at the shoreline. Instead, it keeps the dry island plus a wide underwater
collar. This avoids defining the coastline with triangle culling while also
preventing the whole route tile from rendering as a rectangle.

The visible shoreline should come from the water plane intersecting the
continuous height field, not from a hard triangle edge.

The existing seabed pass also samples the route height field. To prevent
Z-fighting where the terrain collar and seabed overlap, the route seabed is
biased slightly below the terrain in `VSSeabed`. Keep that separation if the
terrain collar remains enabled. The collar should be only as wide as needed for
shoreline continuity; a very large collar makes underwater terrain patches
visually dominate the water.

The terrain color shader clips fragments below sea level. Without that clip, the
underwater collar renders as opaque brown sand and looks like broken detached
islands. Submerged sand should be represented by the seabed/ocean shading, not by
the opaque terrain pass.

The terrain pixel shader samples the route texture directly. It derives a local
height-field normal and SDF gradient from the same four neighboring route
samples, then layers generated sand detail on top. This avoids a flat brown plane
look even when the terrain grid is still relatively coarse.

The sand detail texture is generated at startup and is not an external asset.
It is bound as `g_sandDetailTexture` and packs:

```text
R/G = encoded sand micro-slope
B   = albedo/grain variation
A   = roughness variation
```

Sand material is route-aware:

- wet sand is darker, smoother, and gets a sky/specular reflection near the
  waterline/swash mask;
- dry inland sand is lighter and warmer;
- generated grain, shoreline-aligned ripples/cusps, and shell flecks break up
  uniform color;
- generated dune undulation is also written into the route height field so
  physics, shadows, and visuals use the same surface shape.

## Beach And Wave Model

Breaking waves are a geometry problem first. Route SDF and depth masks can tell
the renderer where the surf zone is, but a believable crash must start in the
ocean vertex displacement path (`VSOcean`), not in `PSOcean` foam color. The
pixel shader should add churn, spray, and foam only after the water surface has
already shoaled, steepened, and begun moving into shore.

The ocean shader should not render the global wave plane across dry land. Real
beaches have a surf zone offshore, where waves break as depth decreases, and a
thin swash zone where water briefly runs up and drains back down the foreshore.
For this renderer that means:

- ocean pixels are fully valid offshore;
- ordinary whitecaps are suppressed inside the route island except in the surf
  band near the shoreline;
- water may fade a few meters onto the beach as swash, but it must clip out
  quickly inland;
- dry terrain remains the depth/color authority above sea level.

`PSOcean` enforces this with `signedShoreDistanceMeters`: negative values are
water-side, small positive values are the dynamic swash fade, and larger
positive values clip the ocean fragment. The shared `EvaluateRouteSwash` helper
drives both `PSOcean` and `PSTerrain`, so the visible thin sheet, shoreline foam,
and terrain damp underlay are derived from the same animated runup state. The
dark wet core stays mostly static, but a broader damp underlay must reach the
same runup edge as the water sheet; otherwise swash appears to slide over dry
sand. The swash runup is time-varying, using wave scale, low-frequency noise,
and a sine pulse so the edge advances and retreats instead of staying as a
static mask.

The ocean alpha is depth-softened at the waterline. The shader compares the
water surface against `terrainHeightRelativeToSeaMeters`; when the surface is
nearly coplanar with the sand, alpha drops toward a thin transparent sheet
instead of producing a hard opaque edge. The final thin-sheet path must not use
a hard clip as the primary fade. It keeps a small swash alpha floor tied to the
same runup mask used by terrain dampness, then only clips when the coverage is
truly gone. Foam can still remain visible in its breaker/swash bands, which
keeps lace and wash readable without flooding inland terrain.

Foam is split into two route bands:

- narrow breaker foam just offshore from the shoreline;
- lacy swash foam around the waterline and active runup tip.

Those bands are budgets, not direct white paint. `PSOcean` feeds them into a
shoreline-space stochastic density function that aligns noise to the SDF
shore-normal/tangent frame. Breaker, swash lace, and bubble speckle layers use
fixed anti-aliased thresholds, then multiply by the breaker/swash bands. This
keeps foam porous and aerated while preventing world-space camouflage blobs or a
solid painted strip. The breaker and swash bands must stay narrow; route
wetness is allowed to tint/wet sand but must not become a broad foam source.
Route foam opacity is capped in the final blend so shallow water can never turn
into an opaque white carpet.

For the GTA-style coast preset, route water is blue/teal first and transparent
second. Do not expose a broad white or cream underwater shelf. The route seabed
pass uses muted teal/deep-water floor colors, and `RouteMapBaseColor` treats any
bottom contribution as a faint tint only in the thinnest water. Dry beach sand
may stay pale tan or cream, but submerged route pixels must not reuse the dry
sand albedo directly.

Water color is treated as an optical volume. The shader uses Beer-Lambert
attenuation to absorb red/green/blue at different rates across the water path,
then mixes in bottom albedo only where the bottom should remain subtly visible.
Off-route water uses the opaque depth buffer as the view-path length. Route
shoreline water blends that path with `terrainHeightRelativeToSeaMeters`-derived
vertical depth, but route bottom visibility is heavily suppressed so shallow
water stays blue/teal until the land edge. Foam density shields part of the
absorption pass, keeping froth visually on top of the water volume.

`PSOcean` also samples a resolved copy of the current opaque scene before the
transparent ocean pass. The screen-space sample is offset by the water normal,
attenuated by the same shallow-water absorption, and suppressed by foam/Fresnel.
On route shorelines this refraction is capped to a small influence and enabled
only in a tight thin-water zone. It should add motion and edge softness, not let
refracted sand dominate the whole shallow shelf.

Water normals use a separate shallow micro-ripple layer in addition to the base
waves and capillary detail. That layer is near-camera and shallow-water biased,
then attenuated by active swash/foam so the runup sheet stays comparatively
flat and transparent while the deeper near-shore water keeps specular chatter.
Fresnel is intentionally stronger at grazing angles to keep the water reflective
instead of milky.

The terrain shader treats the same swash runup as a saturated backwash band:
recently covered sand remains darker and glossier for a short distance inland
before returning to dry sand. This is intentionally a shader-side visual memory,
not a change to route texture semantics or CPU physics.

Sand albedo should stay in a pale tropical range. Wet sand is darker and
glossier, but the wetness mask should stay near the waterline/backwash zone and
should not cover the inland beach. It should not drift into brown dirt; dry sand
should remain close to cream/white only when it is actually dry land. Route
water should stay teal over the nearshore shelf instead of turning into a
transparent view of bright sand.

Current LookDev targets from the beach references:

```text
dry sand      ~= cream / white-gray, not golden brown
wet sand      ~= muted beige-gray with subtle sheen
inland        ~= muted coastal dune / scrub / soil, not continuous beach sand
shallow water ~= bright cyan / turquoise
mid water     ~= saturated teal-blue
deep water    ~= dark blue-teal
shore foam    ~= narrow, noisy, alpha-capped lace
```

Tune in this order: terrain sand constants, route shallow-water/scatter colors,
then foam frequency and opacity. Changing all three at once makes it hard to
tell whether a white shoreline is coming from sand, water, or foam.

The terrain shader uses the signed shore distance as a material zoning axis.
The dry beach is only a limited band inland from the waterline: roughly the
first 10-15 meters should read as beach, then the terrain aggressively blends
to muted dune/scrub/soil so large islands do not read as one continuous beach.
This transition must be noise-perturbed in world space; a clean SDF
`smoothstep` produces an artificial airbrushed line. Sand fingers and scrub
patches should break the border.
Wet sand is forced into the first few meters above the waterline and uses a
dark beige-gray albedo with low roughness so it visibly catches sky/sun
reflection. The wet-sand override must be applied after dry-sand flecks and
sun-bleach terms so it cannot be washed back to white. The red `CDBG8` channel
stays intentionally wide for alignment diagnostics, while lit mode uses a
narrower material mask around the actual contact edge. Wet sand clamps roughness
low, but sky reflection must stay subtle; otherwise the wet band reads as a blue
painted ribbon instead of damp beige sand. The ocean shader uses a strict final
edge fade:

```text
edgeAlpha = saturate(waterColumnDepthMeters / 0.5)
```

Route water multiplies its alpha by that edge fade so the last few centimeters
of water reveal the wet sand instead of intersecting as a hard teal polygon. The
temporary swash sheet may run up only a short distance onto land and should stay
low-alpha; broad multi-meter blue runup bands are treated as a rendering bug.
Foam is separately gated to a narrow shore-break zone and alpha-capped; foam must
not be used as the main water-to-sand transition.

The lit coastline also has a conservative temporal swash coordinate:

```text
dynamicS = staticS + centeredNoise * 0.4m + sin(time * 2 + shoreU * 0.5) * 0.8m
```

This moving coordinate can drive narrow break-line foam and ripple phase, but
not the terrain wet-sand material. Wet sand is a static SDF/height/noise material
mask so the beach does not "breathe" or slide. Static SDF and true depth still
gate the ocean so water cannot flood inland. Any procedural foam or churn noise
using `fwidth` should be evaluated before material branches, then masked
afterward, to avoid derivative artifacts across GPU pixel quads.

Dynamic surf energy is local to the ocean shader and is derived from existing
per-pixel wave cues:

```text
shallowPotential = 1 - smoothstep(0.4m, 4.0m, routeDepth)
shoreBand = smoothstep(-5m, -1m, s) * (1 - smoothstep(0m, 1.5m, s))
breakingCue = pixelBreakerCue * 0.75 + pixelCrestCue * pixelSlopeBand * 0.65
waveEnergy = shallowPotential * shoreBand * saturate(breakingCue)
```

Foam, churn, and boosted shore ripples are gated by this energy. Calm shallow
water should stay teal and clear; only active breaking zones may become noisy,
milky, or foam-heavy.

Wet sand reflections must remain energy-conserving. As grazing wet specular
rises, diffuse contribution is reduced, and the reflection uses a muted sky term
rather than raw saturated cyan sky. Wet and damp albedo are derived from the dry
sand palette instead of using unrelated gray constants. The material is
intentionally subtle: a very short noisy damp halo and a thin darker contact core
are allowed, but a broad gray ribbon along the shoreline is treated as a bug.
This keeps the material from becoming a blue ribbon while still letting it glint
at low viewing angles.

Near-shore route water should not become clear glass before the wet band. The
route alpha uses an exponential volume response and an offshore teal floor:

```text
routeVolumeAlpha = 1 - exp(-routeDepthMeters * density)
routeTealAlphaFloor = offshoreSdfGate * routeWaterCoverage * tealFloor
```

The teal floor is only on the water side of the static shoreline; it should not
cover dry land.

The exact water/land contact is covered by a narrow low-alpha churn veil. It is
allowed to appear at the static shoreline even when the main breaker-energy cue
is weak, but it must stay lacy and constrained so it masks the seam rather than
turning into a white carpet.

The underwater route seabed also uses the same SDF, not a separate depth-only
palette. The shelf under the waterline is:

```text
shelf = smoothstep(-22m, -2m, signedShoreDistanceMeters)
deep floor    = muted dark teal
shallow shelf = muted submerged teal
near-contact floor = subtle wet-sand influence only in a very narrow shore band
```

That shelf color is shared by the seabed pass, route base-water tint, and the
Beer-Lambert bottom color used by the ocean shader. It must not expose broad
cream or gray polygons through transparent shallow water; wet sand belongs to
the terrain swash material, while submerged floor color stays teal enough that
the water reads as water.

The route seabed mesh must never follow positive dry-land height. In the seabed
vertex pass, route floor height is clamped below the water plane from
`RouteDerivedWaterDepthMeters`; otherwise dry/near-dry land shapes render as
large hard-edged underwater silhouettes. Route ocean optics should prefer the
route height-field depth over screen-space opaque depth so submerged terrain
collars cannot punch visible holes in the water.

During coastline diagnostics the viewer starts in `CDBG8` mode. Press `8` to
toggle it. The debug colors are:

```text
R = wet sand band, roughly s = -2..6
G = underwater shelf, roughly s = -22..-2
B = dry beach band, roughly s = 6..18
```

Near shore, large wave normals are attenuated as route depth approaches zero,
while a small SDF-aligned ripple layer is boosted. The ripple basis uses the
shore normal and tangent, so shallow ripples run with the beach instead of
sliding through it in world axes. Do not flatten the final normal as a single
operation; keep ocean swell and shallow ripple normals separate, then compose
them so the shallow ripples remain visible.

The active Miami/KeyWest calibration preset should use bright coastal daylight,
not the older orange sunset lighting. If the title bar does not include
`CoastLD3`, the running executable is not the current LookDev build and visual
palette changes should not be trusted.

## Physics

CPU route sampling returns a `RouteSampleCpu` with explicit height/SDF fields.
Grounding uses one ground-height equation:

```cpp
groundY = meanWaterHeight + terrainHeightRelativeToSeaMeters;
penetration = groundY + margin - hullContactPoint.y;
```

Beaching uses route-backed point contacts. Dry land by itself should not behave
like an invisible wall: horizontal velocity is not cancelled just because a hull
point is inland. The sample builds hull contact points from the route terrain
height/normal, then applies local normal and friction impulses at those points.
That gives the hull a torque path, so a bow contact can pitch the boat instead
of simply translating the whole body upward. This is the first step toward a
shared land-contact layer for cars, peds, and other objects.

## Vegetation

Palms should be placed using both:

```text
terrainHeightRelativeToSeaMeters > dry threshold
signedShoreDistanceMeters > inland threshold
```

This prevents palms from spawning in shallow water, on the wet sand band, or on
the offshore shelf.

Bushes and mangrove roots are currently disabled for the sand-island test.

## Visual Checks

When changing the island generator, check:

- shoreline is not a rectangular route-tile edge;
- dry land is above the water plane;
- route water remains blue/teal until the land edge;
- waves/foam appear as a shore band, not as patches all over dry land;
- palms appear only on stable dry land;
- boat grounding does not jump or launch near shore;
- minimap matches the island shape.

## Next Steps

- Tune shoreline foam from `foamWetnessMask` and SDF distance.
- Tune procedural sand normal/noise in the terrain shader.
- Tune the wet-sand roughness/color band just above sea level.
- Consider a debug overlay for route fields: height, SDF, material, foam mask.
- Add a small golden screenshot harness if this sample needs automated visual
  regression testing.
