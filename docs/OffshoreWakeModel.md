# Offshore wake, spray and planing model

## Scope and evidence

This document records physical rules, approximations and validation criteria for
the offshore comparison reviewed on 12 December 2026. The supplied still image
supports attachment and shape observations, not measurements of speed,
trajectories or foam lifetime.

The current work corrects consistency between visible hull contact, effect
sources and persistent wake evolution. **It does not implement full CFD or
establish a motion-verified match to the reference footage.** The renderer source
is integrated; native Windows/D3D11 playback has not been validated here.

## 1. Universal rules and their limits

Water and the boat exchange momentum. For an incompressible, constant-density
fluid, the governing continuum framework is

\[
\nabla\cdot\mathbf u=0,\qquad
\rho(\partial_t\mathbf u+\mathbf u\cdot\nabla\mathbf u)
=-\nabla p+\mu\nabla^2\mathbf u+\rho\mathbf g.
\]

Boundary conditions couple the moving hull, free surface and air. The boat's
translation and rotation follow the integrated fluid forces, propulsion and
gravity. A heightfield additionally obeys the free-surface kinematic condition

\[
\partial_t\eta+u_x\partial_x\eta+u_z\partial_z\eta=u_y.
\]

A single-valued heightfield cannot represent overturning waves, entrained
bubbles and spray breakup; they require additional representation and resolution.

For a point on the moving hull, use water-relative velocity:

\[
\mathbf v_{rel}(\mathbf x)=\mathbf v_{body}
+\boldsymbol\omega\times(\mathbf x-\mathbf x_{COM})-\mathbf u(\mathbf x,t).
\]

Use water-relative speed, not camera-relative motion. Useful scales are dynamic
pressure \(q=\tfrac12\rho U^2\), planing lift
\(L\approx qS_wC_L\), and length Froude number
\(Fr_L=U/\sqrt{gL_h}\). Here \(S_w\) is the effective wetted area and \(L_h\)
is the chosen reference hull length. Coefficients and reference areas must be
defined consistently.

Savitsky's empirical model relates planing lift, drag, wetted area and pressure
center to speed, trim, deadrise and loading for prismatic planing surfaces [1].
There is no universal trim angle or wetted fraction. A small planing footprint
must follow hull geometry, support and running attitude.

Propeller loading uses advance ratio \(J=V_A/(nD)\), thrust
\(T=\rho n^2D^4K_T\) and torque \(Q=\rho n^2D^5K_Q\) [7]. Here \(n\) is
revolutions per second, \(D\) diameter and \(V_A\) axial inflow speed.
The definitions are general; coefficient curves depend on the propeller and
operating regime. Immersion and ventilation also matter. Propeller wash must
follow its own submerged, loaded source instead of inheriting hull contact.

A spray root belongs to the **locally deformed hull/water boundary**. It need not
coincide with the hull's intersection with an undisturbed horizontal water plane:
water rise and a forward/outward spray sheet can place visible spray beyond that
intersection [6]. Therefore, clip persistent trailing deposits upstream of their
source, while retaining physically motivated contact and impact spray.

The classical deep-water Kelvin wedge half-angle, 19.47 degrees, is not a
universal foam angle. Finite disturbance size can produce a narrower dominant
visible wake at high Froude number [5]. Wave crests, propeller wash and aerated
shoulders need distinct representations.

## 2. A shared model for this implementation

All layers should use the same world pose, simulation time, water query and unit
system. The code uses metres, +Y up, +Z forward and +X starboard.

| Layer | Shared inputs | Responsibility |
| --- | --- | --- |
| `BoatHydroController` | Physics hull, water height/normal/velocity, propulsion | Support, resistance, forces and torques. |
| `BoatVisualContactSampler` | Loaded visual geometry and exact rendered transform | Bound visible contact and attachment locations. |
| `BoatWaterVfxSystem` | Contact, hydrodynamic telemetry and water queries | Create spray, foam and ripples from local events. |
| `CustomOceanWakeBuffer` | World-space deposits, current and elapsed time | Preserve, transport, spread and decay old disturbance. |
| D3D11 renderer | The same sources and persistent state | Display geometry, aeration and surface foam coherently. |

The separation between physics and visual contact is intentional: a simplified
support hull may be wet when the displayed mesh is dry. Visual contact gates new
hull-origin emissions; it must not suppress a propeller jet solely because the
visible hull has lifted clear, nor erase previously emitted foam.

### Actual mesh and proxy mismatch

The preferred `boat_visual_80s_textured.btm` is normalized to approximately
14.33 m length and 2.85 m beam. With the preset's +0.18 m vertical visual offset
and -0.25 degree local pitch, its measured bounds are approximately
X = [-1.425, 1.425], Y = [-0.86646, 1.22405], Z = [-7.1664, 7.1626] m.
These are asset measurements, not real-boat specifications.

The actual lower hull reaches approximately Y=-0.866 m near Z=+0.72 m and
Y=-0.793 m near Z=+4.01 m. The former synthetic contact probes placed the central
keel around -0.574 m and the forward probe around -0.46 m. Equal overall length
and beam therefore did not imply equal water contact. Moving a generic emitter
aft cannot repair that geometry mismatch.

The new sampler intersects mesh triangles with 13 longitudinal sections at load
time, extracts a lower envelope and simplifies each to at most seven points.
Remaining probe slots split long spans once geometric shape error is exhausted.
Runtime sampling costs at most **101 water queries**: 91 profile points, up to
four refinements per side and two center heights. Contact is a smooth weight
from zero depth to 0.12 m submergence. Aft/mid/fore zone boundaries are 0.40 and
0.72 of hull length from the stern.

Side roots follow the forward boundary of the continuous wet region, preventing
an isolated bow slap from relocating the running spray. Fully submerged sections
retain contact weight but cannot invent a surface launch point without a
waterline crossing. This is a geometric approximation; section spacing can miss
small contact features, and no local pressure-raised spray sheet is solved.
The longitudinal root station is discrete (about hull length / 12); refinement
acts across a section, so moving inspection must also check for station changes.

### Whitewater must evolve after birth

Ihmsen et al. separate spray, foam and bubbles and use generation, transport and
dissipation rules [2]. Wretborn, Flynn and Stomakhin additionally model coupled
bubbles and surface-constrained wet foam [3]. These support a lifecycle model;
the project does not implement those complete solvers.

A useful surface-foam approximation is

\[
\partial_tF+\nabla_s\cdot(F\mathbf u_s)
=D\nabla^2F-F/\tau+S_{contact}+S_{propeller}+S_{breaking}.
\]

This describes transport, spreading, decay and distinct production sources.
It does not mean foam is stationary, that every channel has the same lifetime,
or that random texture scrolling supplies the missing dynamics.

`BoatWaterVfxSystem` now relaxes foam-patch velocity toward sampled local water
velocity at 1.8 s^-1. Radius growth is bounded by an additional 0.24 m over the
patch's life, and intensity dilutes with its increased area. These are visual
approximations, not measured physical constants. Spray remains a bounded
particle approximation with gravity and drag.

Full particle pools **drop new births; they do not evict old particles**.
`gridOwnsWakeFoam` defaults to false; enabling it omits stored running-surface,
wake-arm, stern-wave and propeller foam patches already owned by the grid, while
retaining their splat commands. `runningFoamEmissionHz` defaults to zero
(per-update); positive values pace continuous running-patch births, capped at
120 Hz and 16 catch-up births per source. Entry/exit events, impacts and spray
remain immediate. This separates budget management from physical lifetime.

`CustomOceanWakeSplat::trailingOnly` defaults to false. When enabled,
`direction` points downstream and cells with
\((\mathbf x-\mathbf x_s)\cdot\mathbf d<0\) receive no new contribution in any
wake channel. Existing state there is preserved. Running-surface, propeller,
wash, wake-arm, stern-wave, wake-ripple and low-LOD deposits opt in; bow/chine
contact deposits do not. Grid interpolation and subsequent spreading are still
finite-resolution effects, not exact continuous source boundaries.

The default buffer is 512 x 512 over 180 m, approximately 0.352 m per cell.
Displacement/foam/flattening/turbulence decay times are 4.6/5.8/3.2/1.8 s.
Current backtracing uses world X/Z velocity with empty inflow at the domain edge.
Diffusion retains the 120 Hz reference coefficients and scales with elapsed time;
catch-up is bounded to 120 substeps, with stable blends for longer gaps. Zero,
negative and nonfinite timesteps are no-ops. The hull mask remains a current-frame
footprint and is not advected. This buffer approximates disturbance transport;
it does not solve a velocity or pressure field.

## 3. Integrated renderer source changes

`CustomOceanDrivingViewD3D11.cpp` now builds the contact sampler once at mesh
load and samples contact only in fixed steps. Its VFX profile enables
`gridOwnsWakeFoam=true` and `runningFoamEmissionHz=30`. `EmitHullWakeSplats` uses
the measured aft root and its water-relative velocity, including angular motion.
It requires aft contact above 0.01 and relative speed above 2 m/s.

Deposit spacing in metres is
\(d=\max(\Delta x,\operatorname{clamp}(0.35+0.006U,0.35,0.70))\), where
\(\Delta x\) is the buffer cell size and \(U\) is in m/s. At most eight source
packets are deposited per tick. The intended downstream extent is
\(\max(2d,0.65B)\) for the center deposit and 0.8 times that for shoulders.
History creates the long trail. Trailing-only source masks replace the former
long, centered ellipses; the sample's separate Kelvin white-arm stamps are gone.
Other VFX retain reduced Kelvin-angle approximations, not a full dispersive wake
solution.

Historical foam/ripple visibility no longer depends on the boat's present wet
contact. Fresh chine/running spray has immediate root visibility. Scheduled
drive-trim authority no longer multiplies by a visual-contact estimate; this
changes control consistency without retuning hull forces. These are inspected
source changes, not a claim that the final animation has passed visual review.

A valid visual asset that cannot produce usable contact sections now reports an
initialization error instead of silently switching back to fixed-offset sources.

Tessendorf supplies an offshore wave/optics framework [4], not a ready-made
boat-contact or whitewater solver. Preserve the existing separation between open
ocean, stationary shoreline surf and local boat disturbance.

## 4. Reference footage status

**The three supplied real/render comparisons remain NOT motion-verified.** The top-left tan/blue #69
livery strongly resembles the 1984 Apache 41 Warpath. The seller's primary page
links these candidates: [Warpath page](https://fercomotors.com/warpath),
[video BZowUjBACTc](https://www.youtube.com/watch?v=BZowUjBACTc), and
[video gAf7wvdcxW4](https://www.youtube.com/watch?v=gAf7wvdcxW4).
The first video's poster and 53-second duration were visible; playback did not
decode, so no timestamp or trajectory match is established.

Additional discovery leads are
[Deremer footage](https://www.youtube.com/watch?v=PeHhlJtA_Ng),
[Apache footage](https://www.youtube.com/watch?v=647h-Zyxkr0), and
[Apache: U.S. Legend](https://www.youtube.com/watch?v=O-ZUffrUa3o).
The bottom-left watermark resembles Apache's emblem; the middle-left red-deck
clip remains unidentified. These are discovery leads, not verified matches.

### Supplementary footage actually inspected

The [Hunter Group / 222 Offshore primary page](https://huntergroup.net.au/powerboats-and-events/)
provides a directly hosted
[racing video](https://huntergroup.net.au/wp-content/uploads/2023/03/17984_HG-222-Offshore-and-Marine-Powerboats-Video-Final-2023-03-09_Compressed_2.mp4).
The file is 29.96 seconds, 1920 x 1080 at 25 fps. Timestamped frames were inspected
with the video inspection tool; audio was not used.

| Inspected interval | Visible evidence |
| --- | --- |
| 3.00-3.50 s | The forward hull is raised while a narrow contact region feeds a broader plume trailing behind the advancing boat. |
| 11.72-11.95 s | Near-side white bursts along the lower middle/aft hull change between frames; their scale and shape differ from the larger stern plume. |

This is a NAVY-branded 222 Offshore **catamaran**, with a different support and
contact geometry from an Apache deep-V monohull. It supports the qualitative
separation of local spray births and trailing whitewater. It cannot calibrate the
Apache's speed, trim, wetted length or wake width, and is not an exact match to the
supplied screenshot. The film also contains cuts and graphic overlays.

## 5. Acceptance criteria

CPU tests must establish dry-contact suppression, correct transformed roots,
isolated bow impacts, independent propeller activity, preserved historical
effects, downstream-only deposition, current transport, invalid-time no-ops and
comparable spreading/decay across 30/60/120/240 Hz updates. Existing handling and
ocean tests must continue passing.

Render review must use synchronized side, overhead and rear-facing captures.
Show contact markers, relative speed, trim, wetted area and propeller submergence.
Verify attached roots through pitch/roll, persistent old foam after lift-off,
age-dependent spreading/dilution, and current-driven movement independent of the
boat. Match camera scale and simulated time; neither a still nor an FPS change
proves speed fidelity.

Passing CPU tests demonstrates consistency, not photorealism. Windows D3D11
playback and usable reference clips remain necessary for visual acceptance.

## 6. Verification completed on 12 December 2026

All 14 core sources were rebuilt with C++20, `-O2 -Wall -Wextra -Wpedantic`,
with assertions enabled. Settled source/header hashes matched before and after
the run.

| Suite | Passing cases |
| --- | ---: |
| Visual hull contact | 7 |
| Water VFX | 15 |
| Custom ocean | 25 |
| Hydrodynamics | 117 |
| Handling benchmark | 26 scenarios |

An additional temporary harness compiled the exact contact construction, VFX
integration, wake deposition and spray-vertex methods extracted from the D3D11
sample. The preferred BTM loaded and built a valid contact profile. Checks passed
for compact source extent, dry-hull wake history, water-relative wake speed, and
visible age-zero contact spray. This does not compile Windows device/shader code.

On a Windows development machine, run assertions in the Debug test build and
use the optimized native target for visual and timing review:

```powershell
cmake -S . -B build
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
cmake --build build --config Release --target CustomOceanDrivingViewD3D11
.\build\Release\CustomOceanDrivingViewD3D11.exe
```

The existing frame loop caps elapsed simulation time at 50 ms per render frame.
Below 20 FPS that can slow simulated time (at 10 FPS, approximately half rate).
It was not changed in this patch. Record FPS and simulation time before attributing
a mismatch in apparent speed to propulsion or foam settings. The `Still` preset
also intentionally suppresses boat VFX; use a calm non-`Still` case for wake review.

## Primary sources

1. Daniel Savitsky, *Hydrodynamic Design of Planing Hulls* (1964), publisher
   abstract: https://doi.org/10.5957/mt1.1964.1.4.71 . The abstract was consulted;
   the full paid paper was not treated as retrieved evidence.
2. Markus Ihmsen et al., *Unified Spray, Foam and Bubbles for Particle-Based
   Fluids* (2012), author PDF:
   https://cg.informatik.uni-freiburg.de/publications/2012_CGI_sprayFoamBubbles.pdf
3. Joel Wretborn, Sean Flynn and Alexey Stomakhin, *Guided Bubbles and Wet Foam
   for Realistic Whitewater Simulation* (2022), author project and paper:
   https://alexey.stomakhin.com/research/whitewater.html
4. Jerry Tessendorf, *Simulating Ocean Water*, author notes:
   https://jtessen.people.clemson.edu/reports/papers_files/coursenotes2002.pdf
5. Marc Rabaud and Frederic Moisy, *Ship Wakes: Kelvin or Mach Angle?* (2013),
   author preprint: https://arxiv.org/abs/1304.2653 ; author PDF:
   https://www.fast.u-psud.fr/~moisy/papers/2013_rabaud_prl.pdf
6. US Naval Academy, *Planing and Resistance*, teaching notes on spray-root and
   undisturbed-water intersections:
   https://www.usna.edu/NAOE/_files/documents/Courses/EN486/03_-_Resistance.pdf
7. TU Delft, *Offshore Hydromechanics*, Part 1, Section 4.10, propeller loading
   coefficients: https://ocw.tudelft.nl/wp-content/uploads/Part_1.pdf
