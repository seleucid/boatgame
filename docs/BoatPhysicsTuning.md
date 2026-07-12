# Boat Physics Tuning Notes

This module is built around a practical real-time model: triangle-integrated buoyancy and
hydrodynamic resistance, with a Savitsky-style correction for planing lift. It is not CFD, and it
should not be tuned like a spring vehicle controller. Tune it from measurable boat behavior.

## Reference Targets

For each boat, record these targets before tuning:

- Mass with fuel/passengers.
- Center of mass relative to transom, keel, and centerline.
- Waterline length and chine beam.
- Deadrise angle near the transom.
- Idle draft at rest.
- Time to plane.
- Submerged-area drop from settled displacement running to on-plane running.
- Cruise speed and top speed.
- Running trim at cruise; a typical planing speedboat often runs in the low single-digit degrees.
- Trim tab/interceptor response: stern lift, bow-down trim change, drag, and roll effect if used asymmetrically.
- Savitsky planing center of pressure as a fraction of hull length from the transom.
- Turn behavior: speed loss, inward roll, slip angle, and recovery.

The repository includes three starter presets: a planing speedboat, a heavier displacement
motorboat, and an original 47 ft offshore deep-V class. Keep them healthy while tuning shared
hydrodynamic code. If a change improves one boat but makes the displacement boat plane, makes the
small speedboat unstable, or makes the offshore boat skip unrealistically through waves, the change
is probably too boat-specific for the core controller.

The playable prototype HUD includes a compact feel-target line for fast manual drives. It reports
whether the current on-plane trim is in a `3-6 deg` band, whether a hard on-plane turn is producing
roughly `12-26 deg` slip and `8-28 deg` inward bank, and whether hydrodynamic force caps are firing.
Use that line to notice tuning drift while driving, then confirm changes with the repeatable
benchmark scenarios.

## Boat Assets And CAD

Use a separate low-poly physics hull even when the render asset comes from CAD. The physics hull
should preserve length, beam, deadrise, chine position, transom position, bow fullness, and major
running surfaces, but it should not carry deck hardware, seats, windshield geometry, engines, or
high-density subdivision.

The `MakeOffshore47DeepVPreset` boat is a parametric offshore deep-V reference, not an Apache CAD
copy. That keeps the game prototype usable without bundling a proprietary hull. If a licensed or
clearly free CAD hull is added later, import it as a visual mesh first, then build a simplified
outward-wound collision/physics hull from it and retune mass, center of mass, planing beam, deadrise,
propeller position, trim tabs, and control surfaces against the benchmark.

For free CAD, only use assets whose license is explicit enough for the project. CC0 is easiest.
CC-BY can work if the attribution requirements are acceptable. Avoid models that only say "free
download" or depict a branded production boat without a clear redistribution/commercial license.

The offshore 47 deliberately uses a low-poly generated physics hull rather than a detailed render or
CAD hull. The benchmark's `rough_wave_offshore47` scenario gates water-sampling cost as well as
slamming, added mass, ride load, pitch rate, and roll rate. If a prettier model is added later, keep
the physics hull similarly coarse unless the sampling budget is raised intentionally.

`LoadHullMeshFromObj` can load a low-poly hydrodynamic OBJ that has already been authored in engine
coordinates (`+Z` forward, `+X` starboard/right, `+Y` up). Use `tools/create_physics_hull_from_obj.py`
for a first-pass section hull from dense visual OBJs, then clean the result in Blender when the
source includes rails, cabins, interiors, engines, or disconnected details. The staged Meshy asset
uses `assets/boats/meshy_model/boat_physics_hull.obj`; its dense OBJ and `.meshy` project should stay
visual/source data, not runtime hydro meshes.

## Parameter Order

Tune in this order so one mistake does not hide another:

1. Hull mesh: use a low-poly, outward-wound physics hull. Bottom normals must face downward.
2. Mass and center of mass: get static attitude and draft close before adding throttle.
3. Buoyancy, added mass, and slamming: drop from 1-2 m and remove spring-like bouncing.
4. Hydrodynamic angular damping: tune pitch, yaw, and roll damping before masking oscillations in the rigid-body wrapper.
5. Viscous, pressure, and lateral hull drag: tune coast-down, sideslip damping, and turning losses.
6. Keel/skeg lateral plane: tune centerline tracking and yaw damping before relying on rudder authority.
7. Chine/strake rail grip: tune the localized side bite and lift that arrives once the boat is on plane.
8. Wave-making resistance: tune the displacement hump near `Fn ~= 0.5-0.6` and make sure it relaxes once planing starts.
9. Aerated water: keep density, prop-bite, and appendage-authority loss subtle around steep crests before increasing slamming or bow impact.
10. Stern squat: tune the temporary stern-down/bow-up phase around the resistance hump.
11. Aerodynamic drag: tune apparent-wind drag and crosswind side force at planing speed.
12. Propeller point and prop parameters: set time-to-plane, top speed, ventilation, and torque roll.
13. Savitsky planing lift and drag: tune displacement-to-planing lift, running trim, and planing resistance together.
14. Prop wash over control surfaces: tune low-speed steering after static thrust and rudder geometry are believable.
15. Trim tabs/interceptors: tune launch assistance and bow-down trim control after planing lift is stable.
16. Rudder/skeg surfaces: tune yaw response, slip, and turn drag after straight-line acceleration is stable.
17. Steering angle: tune input authority only after the physical surfaces are close.

## Force Caps

`maxHydroForcePerStep` is a numerical safety valve, not a tuning target. The controller now reports
`cappedForceCount`, `cappedForceMagnitudeLost`, and `maxForceCapRatio` in `HydroDebugState`; the
playable prototype HUD shows the same values. A rare cap hit during an extreme slam can be acceptable
while building a prototype, but repeated cap hits during ordinary acceleration, cruise, turns, or
moderate waves mean the apparent feel is being shaped by clipping rather than hydrodynamics.

When caps fire in normal driving, inspect the contributing debug force terms first: slamming,
added mass, bow impact/flare, planing correction, pressure drag, and appendage loads. Raise the cap
only after the force source, hull mesh, fixed timestep, and mass/inertia values are plausible.
The handling benchmark gates cap hits in representative acceleration, turning, docking, wake, and
sea-state cases, so a tuning change that relies on clipped loads should fail before it reaches the
playable prototype.

## Ride Feel Metrics

The sea-state benchmark reports `max_vertical_load_delta_g`, `rms_vertical_load_delta_g`,
`max_pitch_rate`, and `max_roll_rate` for wake and wave runs. These are gameplay tuning signals for
ride harshness, not passenger comfort certification metrics.

`max_vertical_load_delta_g` is computed from the controller's summed non-gravity force telemetry:
the vertical force divided by boat weight, minus steady 1 g support. A settled or smoothly supported
boat stays near zero. A hull skip, slam, stuffing bow, or abrupt planing-lift recovery creates a
positive spike. `rms_vertical_load_delta_g` accumulates the same value over underway samples, so it
catches a ride that is constantly busy even when no single impact is extreme.

`max_pitch_rate` and `max_roll_rate` come from body-local angular velocity in degrees per second.
Use them with `max_pitch`, `max_roll`, `max_vertical_speed`, slamming, added-mass, bow-impact, and
planing-pressure-center telemetry. If load spikes are high but angular rates are modest, inspect
vertical force terms first. If angular rates are high with moderate vertical load, inspect mass
inertia, center of mass, Savitsky pressure-center migration, chine/strake rail force, directional
wave normals, and hydrodynamic pitch/roll damping.

Do not tune the camera to hide these numbers. The prototype camera can be smoothed later, but the
physics benchmark should first prove that the hull itself is not producing implausible kick,
porpoising, or roll snap in representative seas.

## Buoyancy And Pressure Centers

Hydrostatic buoyancy is integrated per clipped triangle with linearly varying pressure. The force is
applied at the triangle's pressure-weighted center, not just its geometric centroid, so partially
submerged panels pull the center of buoyancy toward their deeper edge. This improves static trim,
wave-contact torque, and the early displacement-to-planing transition without adding a spring.

If a boat rests with the wrong pitch before throttle, inspect hull winding, center of mass, and the
reported center of buoyancy before changing drag or planing lift. A coarse hull can still produce
steppy center-of-pressure movement; add a few stable bottom panels instead of using the render mesh.

## Added Mass

`addedMassScale` controls the water inertia that resists rapid heave, pitch, and roll acceleration.
This is separate from slamming: added mass is active for submerged triangles as their water-normal
velocity changes, while slamming is a one-way water-entry impact response.

Increase `addedMassScale` if the boat bobs or pitches like it is too light. Decrease it if the boat
feels overdamped or resists wave-following too much. `addedMassMaxToWeight` should stay conservative
because this force is acceleration based and can destabilize low fixed-rate simulations if uncapped.

`slammingEntryRateForFullForce` controls how fast a source triangle must become wet before the full
impact load is applied. `slammingSteadySubmergedScale` keeps a small residual load for plunging
already-wet panels, but most slam force should come from the wetness increase. Increase the entry
rate if wave hits feel too explosive; decrease it if bow flare and bottom panels enter waves without
enough impact.

`slammingDeadriseRelief` and `slammingDeadriseReferenceDegrees` make water-entry impact depend on
bottom shape. Flat bottom panels keep nearly full slam load. V-bottom panels use the local panel
angle, backed by `deadriseDegrees`, to reduce the impact force because a deep-V wedges through the
water instead of landing like a flat plate. The same orientation term suppresses false upward slam
from near-vertical topsides when a side panel becomes wet. Watch `slammingDeadriseFactor` in rough
wave telemetry: values close to `1` mean flat/hard impact; lower values mean the V-bottom relief is
active.

## Offshore Flight, Sectional Re-entry, And Touchdown

An offshore deep-V does not remain in one generic `planing` state in short chop. It repeatedly
unloads, loses most hull support, flies ballistically, first touches on an aft or middle V section,
progressively wets forward, and finally restores propeller and running-surface support. The
controller exposes that sequence as `HydroRidePhase` rather than inferring it later from vertical
speed:

```text
supported-planing -> unloading -> airborne -> touchdown
                  -> progressive-wetting -> propeller-rehook -> settled-planing
```

Transitions use Froude number, aft/mid/fore contact, contact duty cycle, propeller submersion, and
hysteresis. The telemetry records discrete touchdown count, flight duration, landing pitch/roll,
normal entry speed, first-contact position from the transom, speed loss, integrated impulse, and
propeller hookup delay. This is intentionally event-based: a 0.25 second airborne skip followed by
an aft-V landing is physically and visually different from several seconds of ordinary heave even
if both traces have the same RMS vertical velocity.

The offshore sectional re-entry term is an inexpensive strip-theory approximation to wedge-entry
added mass. The controller extracts keel and port/starboard chine coordinates from the same staged
OBJ used to align the rendered boat. Each longitudinal strip intersects its V section with the
undisturbed leading-edge water surface; this contact exists even when no coarse hull triangle has
enough deeply clipped area to drive the displacement solver.

```text
q                   = 0.5 * rho_effective * V_forward^2
A_required          = W / (q * C_L,reference)
dc/dt               = pi * max(V_panel_normal, 0) / (2 * tan(beta))
m_added,strip       = (pi/4) * rho_effective * (c_port^2 + c_starboard^2) * dz
F_reentry,strip     = d(m_added,strip * V_panel_normal)/dt
J_touchdown         = integral(F_reentry * dt)
```

Here `c` is the spray-root half-width on a panel, `beta` is local deadrise, and `dz` is strip length.
`V_panel_normal` is evaluated at the strip contact point, so it contains heave, forward velocity,
pitch/roll angular velocity, local running trim, and water orbital velocity. The force is applied at
each strip rather than at the center of mass; aft, middle, bow, and asymmetric landings therefore
produce their own pitch/roll moments. `sectionalReentryAddedMassScale` is the real-time strip-model
calibration and `sectionalReentryMaxToWeight` is a numerical/structural load ceiling, not the source
of support. `sectionalReentryForceResponse` gives each coarse strip a finite pressure bandwidth so
one 120 Hz wetting step cannot concentrate an otherwise correct impulse into a single frame. The
offshore preset's measured loads remain well below its emergency ceiling; the ceiling must not be
used to shape normal Apache-sea landings.

The high-speed running load is pressure support, not a stiff spring or collision plane. Because
`q` grows with speed squared, the pressure patch needed to carry the same weight contracts as speed
rises. The 40/50/55 m/s tow-tank benchmark explicitly checks this. No code directly changes pose or
velocity at the waterline; penetration is arrested only by integrated panel pressure, Savitsky
support, added-mass impulse, buoyancy, and damping. Wagner-style water-entry theory and modern
wedge-impact measurements identify the rapid growth of displaced-liquid added mass and liquid
pile-up at the spray root as the main entry-load mechanism. The real flow also contains jets,
compressibility, air cushioning, spray breakup, and three-dimensional separation that this
real-time model does not fully resolve.

The re-entry pressure center uses `planingCenterOfPressureReentryResponse`, which is deliberately
faster than the normal running response. This lets support migrate with the newly wetted V without
teleporting to a target or leaving a long rubber-band torque after touchdown.

`WaveAwareThrottleAssist` is optional and never replaces the user's command. It only reshapes
positive throttle: wave-climb slope gives a small feed-forward cue, unloading/airborne phases cut
power, and touchdown/propeller-rehook phases restore it progressively. Reverse and disabled/manual
operation pass through exactly. This approximates the throttleman's job visible in offshore race
footage—avoiding a fully loaded propeller re-entering at excessive shaft speed—without becoming an
attitude autopilot.

Primary references:

- Daniel Savitsky, *Hydrodynamic Design of Planing Hulls* (1964), for planing lift, wetted area,
  center of pressure, drag, and porpoising relationships:
  https://doi.org/10.5957/mt1.1964.1.4.71
- J. M. Oliver, *Second-order Wagner theory for two-dimensional water-entry problems at small
  deadrise angles* (2007), for wedge-entry wetted-region and upward-force development:
  https://doi.org/10.1017/S002211200600276X
- Jain et al., *On wedge-slamming pressures* (2022), for measured pressure fields and the dominant
  displaced-liquid added-mass contribution: https://doi.org/10.1017/jfm.2021.1129

## Hydrodynamic Angular Damping

`hydrodynamicPitchDampingCoefficient`, `hydrodynamicYawDampingCoefficient`, and
`hydrodynamicRollDampingCoefficient` apply waterborne damping torque from the controller itself.
The torque scales with horizontal speed through water, wetted area, and hull length/beam, so it still
damps porpoising, yaw ringing, and roll oscillation during sideslip, beam current, or quartering seas
without relying on the sample simulator's generic angular damping.

Increase pitch damping if the boat porpoises after climbing onto plane. The
`porpoising_stability` benchmark intentionally runs the speedboat at a high on-plane trim demand so
pitch range, RMS pitch, and pitch rate stay measurable while tuning. Increase roll damping if
rough-water roll keeps ringing after wave impacts. Increase yaw damping if turns overshoot or the
stern hunts after steering input. Keep `hydrodynamicAngularDampingMaxToWeightLever` bounded so the
torque cannot hide bad hull geometry or unstable force caps.

## Wave-Making Resistance

`waveResistanceCoefficient` adds the displacement and semi-displacement drag that is not captured by
skin friction. The model uses length Froude number:

```text
Fn = speed / sqrt(g * waterlineLength)
```

The coefficient peaks near `waveResistanceHumpFroude`, then fades by
`waveResistancePlaningRelief` between `planingStartFroude` and `planingFullFroude` using the
running-surface planing Froude number. The base wave drag still comes from whole-hull through-water
speed, but relief only arrives when the wetted bottom is actually seeing planing flow. Increase it if
the boat accelerates through displacement speeds too easily. Decrease it if the boat feels stuck in
mud before planing. The force opposes the current horizontal through-water path rather than only the
hull centerline, so oblique current and sideslip add a wave-making resistance component in the travel
direction.

`waveSlopeResistanceScale` adds bounded speed loss when the footprint probes show the boat is
driving up a local wave face. It is not a replacement for per-panel slamming or calm-water
wave-making drag; it is a cheap added-resistance-in-waves term for open-water feel. Raise it if the
boat holds too much speed while climbing head seas. Lower it if wave faces feel sticky or the boat
cannot carry speed across short chop. `waveSlopeResistanceMaxToWeight` should stay conservative so
large waves do not create a single-frame brake spike.

## Aerated Water

`WaterSample::aeration` is a scalar cue for steep crest/whitewater contact. Flat water and clear
ocean samples report `0`; `OpenWaterWaveSurface` reports nonzero values only near steep crests and
decays the value rapidly with depth. The controller uses `aeratedWaterDensityLoss` to reduce local
hydrodynamic density for panel buoyancy, pressure, added mass, slamming, damping, chines, trim tabs,
and Savitsky lift/drag. This should feel like softer, less solid water in a breaking or foamy crest,
not like the boat has lost all support.

`propellerAerationMaxThrustLoss` adds a separate prop-bite loss on top of the density reduction
because a propeller in aerated water can unload even while geometrically submerged. Raise it if the
drive never loses bite in steep whitewater. Lower it if rough crests make RPM/load and thrust feel
too inconsistent. Watch `submergedAeration`, `planingAeration`, and `propellerAeration` in telemetry
before changing slamming, bow impact, ventilation, or cavitation.

Trim tabs and control surfaces also use the sampled aeration. For tabs, `aerationMaxLiftLoss`
removes extra stern lift in foamy transom flow after the density reduction, and `aerationDragScale`
adds disturbed-flow drag. Control surfaces use the same field names for rudder/skeg lift loss and
drag. This is separate from stateful surface-piercing ventilation: aerated-flow loss follows the
local water sample immediately, while ventilation builds and recovers over time. Watch
`trimTabAeration` and `controlSurfaceAeration` beside `controlSurfaceVentilation` before weakening
hull lateral drag or chine/strake grip in rough water.

Touchdown adds a second, local source of aeration. The advancing spray root samples the undisturbed
water first; impact-generated air is never allowed to soften that first leading edge retroactively.
The controller then integrates landing dissipation and deposits the aerated patch aft and outward
from contact before it advects and decays over subsequent fixed ticks:

```text
P_impact = max(dot(F_water, -v_contact), 0)
E_impact(t + dt) = decay(E_impact(t)) + P_impact * dt
rho_effective = rho * (1 - aeration * aeratedWaterDensityLoss)
```

The resulting field is fed back through the same `IWaterSurface` samples used by hull panels,
Savitsky support, propellers, trim tabs, and control surfaces. Re-entry therefore leaves temporarily
softer, less dense water under and behind the hull instead of producing a purely cosmetic spray
burst. The visible coherent port/starboard spray sheets and the local wake displacement are driven
from the same touchdown event and energy; particles are reserved for mist and breakup.

Propeller ventilation is kept distinct from this aeration field. Experiments on propellers cycling
through the free surface show abrupt, regime-dependent thrust and torque losses as air is drawn onto
the blades; see Califano and Steen, *Identification of ventilation regimes of a marine propeller by
means of dynamic-loads analysis* (2011): https://doi.org/10.1016/j.oceaneng.2011.07.009. That is why
`propellerHookupDelay`, geometric submersion, stateful ventilation, and local aeration are reported
separately.

## Bow And Wave-Face Maneuvering

`bowImpactScale`, `bowImpactVerticalScale`, `bowImpactProbeHeight`,
`bowImpactStartDepth`, `bowImpactFullDepth`, `bowImpactStartSlope`, `bowImpactFullSlope`,
`bowImpactStartFroude`, `bowImpactFullFroude`, and `bowImpactMaxToWeight` add a localized forebody
reaction when the boat drives into a steep rising face before the bow is deeply buried. It uses a
lower forebody probe and the local bow water normal, blended with the broader footprint slope, then
applies aft impact plus a smaller upward load at the bow. The distinction matters for long hulls:
the whole-waterline footprint can average a crest/trough pair into a small slope while the stem is
still hitting a steep local face. Raise these terms if head seas feel too smooth and the bow does not
check against steep fronts. Lower them if every wave face feels like a hard wall. Watch
`bowImpactEngagement` and `bowImpactForce` beside wave-slope drag, bow flare, and slamming telemetry.
For very fast offshore hulls, avoid tiny constant caps here: dynamic pressure grows with speed
squared, so a small fraction-of-weight cap can make 100 mph water feel artificially soft even when
the impact model is computing a much larger pressure.

`followingSeaSurfScale` adds the opposite side of that encounter: when the footprint slopes downhill
along the boat's through-water path, the wave face can carry the hull forward. `followingSeaYawScale`
adds a lateral stern-quarter shove when that downhill face is also sloped across the beam, which
makes quartering/following seas build yaw and slip instead of behaving like flat water. This is a
bounded surf-riding tendency, not an autopilot or capsize model. Raise it if following seas feel too
dead and the boat never surges down a face; lower it if the hull gets accelerated or yawed harder
than the rudder/skeg system can plausibly manage. Keep `followingSeaMaxToWeight` small because this
force is intentionally destabilizing in rough following seas.

`bowFlareReserveScale`, `bowFlareDragScale`, `bowFlareStartDepth`, `bowFlareFullDepth`,
`bowFlareProbeHeight`, `bowFlareStartFroude`, `bowFlareFullFroude`, and
`bowFlareMaxToWeight` add a bounded forebody reserve force when the bow stuffs into steep water at
speed. The force uses a bow probe near the lower topsides, then applies lift and aft drag at the bow
instead of directly setting pitch. That creates a natural bow-up recovery moment and speed loss when
the boat buries the forebody into a wave face or over-trims down.

Raise `bowFlareReserveScale` or `bowFlareMaxToWeight` if rough-water runs spear through waves
without the bow recovering. Lower them if the hull skips unrealistically off every short wave face.
Raise `bowFlareStartDepth` if normal chop triggers the term too often, and watch
`bowFlareImmersion` plus `bowFlareForce` in wave telemetry before changing slamming or planing lift.

`bowSteeringScale`, `bowSteeringDragScale`, and `bowSteeringMaxToWeight` use the same buried-bow
probe to create lateral forebody bite when the bow is stuffed and sideslipping. This is separate
from broad hull lateral drag: the force is applied at the bow, so it can create yaw moments and
speed loss like the driver feels when the forefoot starts steering the boat in a stern-quartering
sea. Raise it if a buried bow still slides sideways without changing heading. Lower it if rough
water suddenly yaws the boat harder than the rudder/skeg and roll damping can plausibly recover.
Watch `bowSteeringEngagement` and `bowSteeringForce` in wave telemetry.

For deterministic open-water tuning, `OpenWaterWaveSurface::BuildWindSea` normalizes generated
wind-sea component amplitudes so their variance matches `(significantWaveHeight / 4)^2`. Increase
`peakWavelengthScale` or wind speed for longer-period rollers, increase `spectralPeakEnhancement`
for a more focused wind-sea peak, and increase `shortWaveFraction` for more chop without changing
the requested wind-sea energy. Increase `crestSharpness` when waves look too sinusoidal or the bow
does not see enough asymmetric crest shoulder; lower it if moderate seas feel like repeated short
walls. Use `MakeOpenWaterSeaPreset` for broad flat/calm/moderate/rough changes before making
scenario-local `WindSeaPreset` overrides. Add `swellHeight` with `swellWavelength` and
`swellDirection` for a separate long-period
swell system; this is useful when the boat needs slower heave, trim, roll, or surf timing without
making the short chop harsher. Keep `swellCrestSharpness` lower than wind-sea `crestSharpness` for
ordinary rounded swell, and raise it only for steeper rollers. Lower
`crestAerationSlopeStart`/`crestAerationHeightStart` if rough water looks sharp but never unloads
the hull or propeller. Raise them if ordinary moderate waves produce aerated-water physics too often.

`OpenWaterWaveSurface::AddBoatWake` emits a bounded transverse stern wake plus two divergent
Kelvin-style arms. This is meant for gameplay interaction and tuning, not CFD validation. Emit wake
pulses from the stern at a distance-based cadence, call `AdvanceWakes` once per fixed tick, and set
`SetWakeCapacity` high enough for the intended boat count while keeping sampling cost predictable.
`BoatWakeEmitter` wraps that cadence for gameplay integration and gates emission by speed, wetted
area, and horizontal stern travel distance. Its speed and wake direction come from horizontal
through-water velocity rather than bow-forward speed only, so reverse motion, sideslip, and current
set do not produce misleading wake directions. Wave heave alone does not spawn extra wake pulses. If
crossing a wake feels like a hard curb, reduce the emitted speed/submerged-area scale or shorten the
wake lifetime before weakening slamming or bow-impact terms.

## Stern Squat

`squatScale`, `squatHumpFroude`, `squatHumpWidth`, `squatMaxToWeight`, and
`squatCenterFromTransom` create a bounded stern sinkage force around the displacement resistance
hump. The force is applied near the aft wetted bottom, so it produces a natural stern-down/bow-up
trim moment before Savitsky planing lift takes over.

Increase `squatMaxToWeight` or `squatScale` if acceleration feels too flat and the bow does not rise
before planing. Decrease them if the boat digs in or struggles to climb over the hump. Move
`squatCenterFromTransom` forward if the moment is too abrupt; move it aft if the stern does not sit
down enough.

## Aerodynamics

The controller applies a compact apparent-wind model at `aerodynamicCenterLocalPosition`.
`WaterSample::windVelocity` supplies the local air velocity, so calm flat-water tests can leave it
zero while wind-sea presets can drive both waves and wind consistently.

Tune `aerodynamicDragCoefficient` and `aerodynamicFrontalArea` for high-speed coast-down and top
speed. Tune `aerodynamicSideCoefficient`, `aerodynamicSideArea`, and the center height for crosswind
side load and yaw/roll feel. Keep `aerodynamicMaxToWeight` conservative; air loads should shape
high-speed feel without replacing hydrodynamic stability.

## Savitsky Planing Lift And Drag

`planingLiftScale` sets the missing dynamic lift added after the triangle pressure model.
`planingLiftResponse` controls how quickly that added empirical pressure builds after the target
changes. A finite response keeps a newly wetted planing patch from producing full Savitsky support in
one fixed tick, which makes acceleration, wave re-entry, and porpoising checks less digital. Use
`planingAppliedLiftUp` and `planingLiftLagRatio` to see how much of the current missing-lift target
is actually being applied.

`planingCenterOfPressureResponse` controls how quickly the Savitsky pressure center can migrate as
the wetted patch changes. The raw empirical center can move abruptly on a coarse triangle hull when a
bow slap, chine edge, or wave re-entry changes the contact patch. The controller smooths the local
pressure-center state, then clamps it back onto the current wetted bottom before applying force, so
the pitch/yaw torque arm changes with finite bandwidth instead of teleporting. Watch
`planingCenterOfPressureLag` if pitch torque feels delayed or too twitchy.

`planingPitchDampingScale` adds pitch-rate damping at the running surface rather than as a direct
attitude override. The controller estimates the water-normal velocity of the Savitsky pressure
center caused by local pitch rate, then applies an opposing force at that same pressure center. This
adds support when the running patch is moving down into the water and unloads it when it is moving
up, producing a real torque arm. Use `planingPitchDampingMaxToWeight` as the safety cap and watch
`planingPitchDampingForce` plus `planingPitchDampingSpeed` during porpoising and wave re-entry.

`planingRollDampingScale` adds the same kind of rate-dependent pressure at the planing edges. The
controller estimates roll-induced chine normal speed, then applies an upward running-surface force on
the descending side so the torque opposes local roll rate. This gives beam-sea and carving-turn roll
motion a wetted-edge response before falling back to generic angular damping. Keep
`planingRollDampingMaxToWeight` bounded and watch `planingRollDampingForce` plus
`planingRollDampingSpeed` during turns, beam seas, and quartering following seas.

`planingVentilationAttackRate`, `planingVentilationRecoveryRate`,
`planingVentilationFullAreaRatio`, and `planingVentilationCleanAreaRatio` track when the running
surface has skipped clear of the water or is riding through aerated/whitewater contact. The state is
reported as `planingVentilation`. It reduces only the added Savitsky correction through
`planingVentilationMaxLiftLoss`, leaving triangle buoyancy and pressure to do whatever the current
submerged geometry supports. `planingVentilationDragScale` adds a small disturbed-flow drag term
while the contact is recovering. This makes re-entry and porpoising feel less binary without forcing
a flat-water retune.

`airedOutStartFroude`, `airedOutFullFroude`, `airedOutLiftToWeight`,
`airedOutCenterOfPressureFromTransom`, and `airedOutPlaningAreaCleanRatio` add the high-speed
offshore running state where only a small aft pad/strake contact is carrying the hull. This is not a
pitch controller. It raises the dynamic lift target and moves the pressure center aft as Froude
number climbs, so the stern unloads and the hull can run near level with a dry transom. Tune it
against high-speed wetted-area ratio, trim, planing ventilation, and propeller submersion together.

The controller estimates speed and trim from the averaged water velocity and water normal under the
wetted planing bottom, then pairs the applied added lift with trim-induced drag at the same pressure center.
That keeps wave faces from behaving like flat water: climbing a face reduces effective trim, running
down the back of a wave increases it, and spatially varying orbital velocity/current affects the
running surface instead of the whole-hull submerged centroid. Planing resistance opposes that same
local running-surface flow, so sideslip and oblique wave orbital velocity add the expected lateral
drag component instead of only braking along the centerline. Spray/chine drag is applied whenever a
planing bottom is wet and moving fast enough:

The Savitsky wetted length ratio is estimated from projected wetted planing area divided by beam,
not only the most-forward and most-aft wet contact points. This keeps a small bow slap or distant
spray patch from making the empirical running length and center of pressure jump unrealistically
forward. The same projected area and lateral wet span also estimate `effectivePlaningBeam`, so a
narrow keel strip or partial bow contact does not get full-chine-beam planing lift. Use
`minPlaningBeamFraction` to keep the empirical beam from collapsing to zero for coarse hull meshes.
Coarser V-bottom hulls often need a higher value than a dense collision hull because a rolled turn
may momentarily wet only a few long triangles even though the real chine/strake system is still
supporting load.

If the hull-bottom normal is a poor support direction for the local wave face, the added planing
lift falls back to the averaged water normal instead of world up. This keeps steep or oblique wave
faces from amplifying the missing-lift correction through an artificial projection clamp.

```text
planing_drag ~= added_lift * tan(trim) + spray_drag + ventilation_drag
```

`planingDragScale` controls the trim-induced part, while `planingSprayDragCoefficient` controls
extra chine/spray resistance even when triangle pressure already carries the empirical lift target.
Increase them if the boat planes unrealistically fast or holds too much speed at high trim. Decrease
them if it cannot climb over the hump even though thrust, wave-making resistance, lift response, and
lift scale are otherwise believable. `planingDragMaxToWeight` should stay bounded so rough-water impacts cannot
create large drag spikes from a single frame of lift.

During acceleration, watch the settled-to-planing submerged-area ratio and planing center of
pressure together. The reference benchmark expects the average wetted area to drop substantially
without disappearing for most of the run, and the pressure center to stay on the afterbody instead
of jumping to an endpoint. If the area stays high, the boat is still plowing. If the pressure center
is erratic, inspect bottom-face tagging, deadrise, beam, and the wetted-length estimate before
changing thrust.

## Transom Ventilation

A square or reverse transom should carry wet-transom suction at low displacement speeds, then lose
most of that aft suction once forward flow separates cleanly and the transom ventilates. The
controller tags local aft-facing panels with `transomNormalZThreshold` and fades only the suction
side of their normal pressure drag between `transomVentilationStartFroude` and
`transomVentilationFullFroude`. `transomVentilatedSuctionScale` is the residual drag left after the
transom is dry/ventilated.

Raise the residual scale if the stern feels too free or top speed jumps after planing. Lower it if
the boat keeps dragging a wet stern wake after it should be running clean. This relief is based on
through-water speed, so following current does not fake a dry transom.

## Trim Tabs And Interceptors

`HydroTrimTab` models a transom-mounted tab or small interceptor plate. `BoatInput::trimTabs`
deploys all tabs together, while `BoatInput::trimTabBalance` biases deployment to port or starboard
for roll trim. A deployed tab produces upward stern lift and aft drag from local through-water
speed:

```text
tab_lift ~= 0.5 * rho * speed^2 * tab_area * Cl(deflection)
tab_drag ~= 0.5 * rho * speed^2 * tab_area * (Cd + induced * Cl^2)
```

The force is applied at each tab's transom position, so it naturally pitches the bow down and can
roll the hull if one side is deployed more than the other. Use launch deployment to reduce excessive
bow rise or shorten time to plane, then retract most tab at cruise to avoid unnecessary drag.

Tune in this order:

- `area` and `maxDeflectionRadians`: set total stern lift authority.
- `liftSlope` and `maxLiftCoefficient`: set how quickly the tab loads as it is deployed.
- `dragCoefficient` and `inducedDragScale`: set the speed penalty when tabs are left down.
- `fullSubmersionDepth`: set how smoothly the tabs engage as the stern rides near the surface.
- `aerationMaxLiftLoss` and `aerationDragScale`: set how much stern lift is lost and how much drag
  is added when the tab is working in foamy transom flow.

If tabs fix a bow-rise problem but make the boat plow at cruise, reduce automatic deployment with
Froude number before lowering the lift coefficient. If asymmetric tabs roll too aggressively, reduce
deployment bias or move the tab local X positions inward before changing global roll damping.
If tabs work in flat water but feel too strong crossing aerated wakes or steep crests, raise
`aerationMaxLiftLoss` before changing the clean-water tab area.

## Chine And Strake Grip

`chineRailWidth`, `chineRailGripCoefficient`, `chineRailLiftScale`, and `chineRailDragScale` add a
localized rail force at the loaded outboard edge of the wetted planing bottom. This complements the
whole-hull `lateralDragCoefficient`: lateral drag damps sideslip broadly, while the rail term adds
the hard-chine/strake "bite" that a speedboat driver feels once the hull is planing and carving.

The model uses the current planing-bottom velocity and slip ratio:

```text
rail_area   ~= wetted_length * chineRailWidth
side_force  ~= 0.5 * rho * speed^2 * rail_area * grip * slip_ratio
lift_force  ~= side_force * chineRailLiftScale
drag_force  ~= side_force * chineRailDragScale
```

The force is applied at the loaded outboard chine/rail, aft on the wetted bottom, so it creates
natural yaw and roll moments instead of only adding center-of-mass drag. Increase grip if the boat
slides too freely on plane. Increase drag scale if the rail bites but turning speed loss is too low.
Increase lift scale if hard turns should feel more supported by the outside chine. Keep
`chineRailMaxToWeight` bounded so a single rough-water slip frame cannot spike the hull.

## Control Surfaces

Use `HydroControlSurface` for rudders, skegs, fins, and other submerged appendages:

- Rudder: aft, vertical span, `steeringInfluence = 1`, moderate area.
- Skeg: near keel/aft, vertical span, `steeringInfluence = 0`, smaller lift coefficient.
- Higher area/lift increases yaw authority and lateral stability.
- Higher drag coefficient increases speed loss in turns.
- Lower `fullSubmersionDepth` makes a surface engage quickly; higher values soften ventilation.
- `ventilationSpeed`, `ventilationAngleRadians`, `ventilationMaxLiftLoss`, and
  `ventilationDragScale` tune the lift loss and extra frothy drag when a rudder/skeg is partly
  surfaced and highly loaded. Use these to stop a near-surface appendage from feeling perfectly
  hooked up in hard turns, rough water, or stern-quartering wave hits.
- `ventilationAttackRate` and `ventilationRecoveryRate` make appendage ventilation stateful. Attack
  should usually be faster than recovery: air can be pulled down the low-pressure side quickly, while
  clean attached flow returns over several physics ticks after the surface re-buries or unloads.
- `aerationMaxLiftLoss` and `aerationDragScale` tune the immediate appendage authority loss and
  drag increase in sampled foamy/whitewater flow, even when the surface remains fully submerged.

Positive steering is defined as a right/starboard turn. The implementation deflects an aft rudder so
the stern is pushed left/port, creating positive yaw about world up.

`inducedDragScale` controls the extra drag paid when a surface produces lift. Increase it if the
boat yaws but does not lose enough speed in turns. Decrease it if steering feels like a brake before
the hull has developed meaningful sideslip.

Watch `controlSurfaceVentilation` and `controlSurfaceAeration` in turn and rough-water telemetry.
Ventilation values near zero mean the rudder/skeg is buried and attached; higher values mean the
surface is partially ventilating, so steering force should soften and drag should rise. Aeration
values mean the local water sample is foamy enough to soften appendage lift even without a surface
air path. If ventilation appears during ordinary low-speed docking, raise `ventilationSpeed` or
`ventilationAngleRadians`. If a hard on-plane turn never loses appendage authority despite the stern
riding high, increase `ventilationMaxLiftLoss` or `ventilationAttackRate`. If steering remains weak
too long after re-entry, increase `ventilationRecoveryRate`. If rough whitewater keeps the rudder or
skeg too hooked up while ventilation remains low, increase `aerationMaxLiftLoss` or
`aerationDragScale` gradually.

`lateralDragAreaScale` and `lateralDragCoefficient` tune hull crossflow resistance. Use these after
rudder/skeg authority is close; they are the main controls for slip damping and speed loss once the
boat is on plane.

`keelLateralArea`, `keelLateralLiftSlope`, `keelLateralMaxCoefficient`,
`keelLateralDragCoefficient`, and `keelLateralInducedDragScale` add a localized centerline lateral
plane at `keelLateralCenterLocalPosition`. This models the tracking feel of a keel, skeg, or
immersed centerline hull area without requiring every boat preset to define an explicit
`HydroControlSurface`. The force uses local sideslip at that hull point, applies side force plus
induced drag, and therefore creates yaw torque from the actual fore/aft lever arm.

Use `keelLateralFullSubmersionDepth` to soften engagement near the surface and
`keelLateralPlaningRelief` to fade some of the force as the running surface and chines take over.
Raise the area or lift slope if the boat skates sideways through the displacement hump or yaw keeps
ringing after a steering release. Lower them if the boat feels locked to a rail or refuses to drift
in a hard planing turn. Watch `keelLateralForce`, `keelLateralSubmersion`, and
`keelLateralAngleDegrees` beside broad `lateralDragForce` and rudder/skeg `controlSurfaceForce`.

`turnBankingMomentScale` and `turnBankingMomentMaxToWeightBeam` add a bounded inward roll moment
from the measured rudder/skeg, keel, broad lateral-drag, and chine/strake side loads once the wetted
bottom reaches the planing Froude range. Increase the scale if a step turn yaws but leans outward.
Decrease it if the boat snaps into the turn faster than the hull and roll damping can support. For
the reference speedboat, the automated step-turn target is a visible but controlled inward bank
rather than a flat yaw-only turn.

## Propulsion

The propeller model uses engine RPM, gear ratio, diameter, pitch, submersion, and advance ratio:

```text
shaft_rps = engine_rpm / 60 / gear_ratio
J         = advance_speed / (shaft_rps * prop_diameter)
thrust    = rho * shaft_rps^2 * prop_diameter^4 * Ct(J)
prop_Q    = rho * shaft_rps^2 * prop_diameter^5 * Kq(J)
load      = (prop_Q / gear_ratio) / engine_torque_available
```

Tune in this order:

- `propellerLocalPosition`: must be behind and below the center of mass so thrust creates believable pitch and yaw moments.
  For twin-drive boats, keep this as the centerline/aft reference and set `propellerTwinSeparation`
  to the port/starboard spacing; the controller splits the total installed thrust across both drive
  points so steering and overrun drag use real torque arms.
- `engineMaxRpm`, `engineResponse`, `enginePeakTorque`, `engineLoadCoupling`, and
  `engineLoadRpmDropAtPeakTorque`: set throttle response, launch bog, and time-to-plane feel. More
  load coupling makes a heavy/static prop pull RPM down until the hull unloads; less coupling gives a
  snappier arcade-like launch.
- `propellerDiameter`, `propellerPitch`, and `propellerGearRatio`: set the advance ratio where thrust falls off.
- `propellerThrustCoefficient`: set static pull and acceleration.
- `propellerTorqueCoefficient`: sets both prop reaction torque and the load torque used for RPM sag.
  Increase it if the engine free-revs through the hole shot; decrease it if the motor stays bogged
  after the boat is already moving.
- `maxThrust`: cap unrealistic spikes.
- `maxPropTrimRadians`: set how strongly drive trim changes the thrust line and running attitude.
  Positive `BoatInput::trim` is drive-up and should raise bow/running trim on a planing hull.
  The reference speedboat benchmark tucks trim during launch and trims out after planing; do the
  same when tuning a real control profile instead of expecting one fixed trim angle to handle both.
- `propellerFullSubmersionDepth` and `propellerVentilationExponent`: control geometric thrust loss when the prop rides near the surface.
- `propellerVentilationAttackRate`, `propellerVentilationRecoveryRate`, and
  `propellerVentilationMaxThrustLoss`: control transient blowout and recovery after the prop ingests
  air. Attack should usually be faster than recovery so rough-water ventilation feels sticky instead
  of flickering frame to frame.
- `propellerVentilationTrimScale` and `propellerVentilationSteeringScale`: add extra blowout risk
  from high drive-up trim and hard steering near the surface.
- `surfacePiercingPropStartFroude`, `surfacePiercingPropFullFroude`, and
  `surfacePiercingPropMaxSubmersion`: cap effective prop wetness for fast aired-out hulls. Use this
  only for surface-piercing drive setups; leave it disabled for ordinary submerged props.
- `propellerCavitationLoadThreshold`, `propellerCavitationThrottleThreshold`,
  `propellerCavitationAttackRate`, `propellerCavitationRecoveryRate`, and
  `propellerCavitationMaxThrustLoss`: model thrust breakaway from heavy prop loading at low advance
  ratio while still submerged. Increase the loss or lower the load threshold if full-throttle hole
  shots feel too hooked up. Decrease the loss if acceleration feels mushy even when the prop is
  buried and not ventilating.
- `propellerTorqueRollScale`: adds subtle prop roll torque without overpowering hull stability.
  Set `propellerCounterRotatingPair` on twin-drive offshore boats so opposite prop hands cancel most
  steady prop roll torque instead of making the boat list like a single-screw hull.
- `propellerWindmillingDragCoefficient`, `propellerWindmillingStartSpeed`, `propellerOverrunDragScale`,
  and `propellerDragMaxToWeight`: add axial drag when the boat overruns the propeller after a
  throttle chop or when high boat speed pushes the prop past its zero-thrust advance ratio. Increase
  these if coasting feels too free or throttle cuts do not settle the bow/speed. Decrease them if
  the boat brakes too hard when the driver lifts.
- `propellerWalkSideForceScale`, `propellerWalkReverseMultiplier`, `propellerWalkSpeedFade`, and
  `propellerWalkDirection`: add the low-speed transverse stern kick from a loaded single screw.
  Keep this small on plane; it should be most visible while backing, docking, or punching throttle
  from near rest. Flip `propellerWalkDirection` for the opposite prop hand. Counter-rotating twin
  drives apply opposite walk directions at the two drive points, so most walk cancels while the wake
  and thrust still originate at the correct port/starboard positions.
- `reverseThrustScale` and `reverseSteeringScale`: set backing power and reduced vectored-thrust
  steering in reverse. Keep reverse yaw controllable for docking instead of matching full-ahead
  steering authority.

### Prop Wash

`propellerWashControlSurfaceScale` adds prop-induced flow to rudders and skegs inside the propeller
slipstream. This is separate from vectored thrust: it lets a submerged rudder produce side force at
very low hull speed when the prop is moving water past it.

`ComputePropWashVisualCue` converts the same thrust, slipstream speed, submersion, ventilation, and
twin-drive separation telemetry into prototype surface foam and rooster-tail spray. Tune visible
stern wash after the physical propeller model is stable; otherwise the visual can hide a bad thrust,
ventilation, or drive-placement setup.

When `propellerTwinSeparation` is nonzero, the controller emits two wash jets. Keep the radius and
length wide enough to reach the corresponding drives, rudders, or skegs, but avoid making the jets so
large that both sides always receive full wash in a hard turn.

Use it for launch, docking, and tight maneuvering feel:

- Increase `propellerWashControlSurfaceScale` if the boat barely yaws at low speed with throttle on.
- Increase `propellerWashRadius` or `propellerWashLength` if the rudder is physically aft of the prop
  but receives too little induced flow.
- Decrease `propellerWashMaxSpeed` if low-speed steering snaps too aggressively.
- Keep the rudder/skeg `localPosition` behind the propeller for forward thrust; reverse prop wash is
  weaker unless a surface is actually in the reverse slipstream.

## Runtime Integration

The production engine should own the real rigid-body state. Each fixed tick:

1. Fill `RigidBodyState` with world position, orientation, center-of-mass velocity, angular velocity,
   center-of-mass offset, and mass.
2. Call `BoatHydroController::ComputeForces`.
3. Apply the returned force at the rigid body's center of mass.
4. Apply the returned world torque about the center of mass.

Use a fixed step. `120 Hz` gives the cleanest slamming and planing transition. `60 Hz` is workable
if force caps are conservative.

## Optimization Rules

- Do not use the render hull for physics. Keep the hydrodynamic mesh coarse and stable.
- Keep water sampling deterministic and independent from rendering.
- Reuse controller instances and hull meshes; avoid rebuilding `SetHullMesh` during play.
- Keep `IWaterSurface::Sample` cheap. A future FFT ocean should expose CPU height/normal/velocity
  samples or a no-graphics server path.
- Enable `OpenWaterWaveSurface` sample stats while tuning to measure per-tick sample calls, wave
  component evaluations, and wake envelope tests before increasing hull triangle count, wave
  component count, wake capacity, or boat count.
- Keep the automated handling benchmark's peak sampling metrics green. The current reference hull
  is intentionally high fidelity and now peaks around 650-750 CPU water samples per physics tick in
  rough open water after clipped-panel depth reuse; treat higher numbers as a reason to inspect
  sampling patterns before adding more runtime detail.
- Start with `OpenWaterWaveSurface` for gameplay tuning. Its height, normal, and orbital velocity
  are deterministic and cheap, which makes it suitable for tests and server-side simulation.
- Use OpenFOAM-style CFD offline only for calibration cases, then fit gameplay parameters.

## Useful Debug Telemetry

Expose these values while driving:

- Froude number based on forward speed through the local water reference.
- `speed` is forward speed through the local water reference; `speedThroughWater` and
  `horizontalThroughWaterVelocity` expose the full horizontal path through water for wake, spray,
  slip, and current/debug overlays. Compare those with `speedOverGround` when testing current.
- `airReferenceVelocity`, `horizontalAirRelativeVelocity`, and `airRelativeSpeed` expose the
  apparent-wind input that drives aerodynamic drag and crosswind side load. Compare air-relative
  speed with `speedOverGround` when checking headwind and tailwind modes.
- Trim angle. This is actual running trim; Savitsky lift internally clamps to its valid empirical range.
- Slip angle and turn bank. A planing turn should show measurable slip, speed loss, and inward bank
  rather than rotating like a car on rails.
- Wave encounter pitch and roll from bow/stern and port/starboard probes, especially in directional
  seas.
- Wave path slope and climb slope, which should line up with wave-slope resistance spikes in head
  seas but stay near zero on flat water.
- Submerged area.
- Buoyancy, pressure drag, lateral hull drag, keel/skeg lateral force, added mass, hydrodynamic damping torque, wave-making resistance, wave-slope resistance, following-sea surf force, bow-flare reserve force, bow-steering force, squat, aerodynamic force, slamming, planing lift/drag, and thrust.
- Savitsky planing speed/Froude, target lift, existing triangle dynamic lift, missing lift correction,
  applied lift after response lag, planing center-of-pressure lag, planing pitch-rate damping,
  planing-surface ventilation, and trim-induced versus spray/chine/ventilation planing drag.
- Effective planing beam, especially in rough-water runs where only part of the bottom is wet.
- Transom ventilation blend, which should climb as the speedboat crosses the displacement hump.
- Trim-tab force, deployment, and aeration; rudder/skeg control-surface force, ventilation, and aeration.
- Engine RPM, commanded RPM, load ratio, RPM drop, propeller advance ratio, propeller submersion, transient ventilation, cavitation, prop wash speed, prop walk force, propeller drag, and prop torque.
- Slamming wetness rate, so true water entry can be separated from steady submerged heave.
- Center of buoyancy and Savitsky planing center of pressure location.
- Aft/middle/forward keel depth, port/starboard chine clearance, maximum side immersion, spray-root
  beam/length/projected area, dynamic pressure and pressure coefficient.
- Sectional added mass and force, first-contact time and longitudinal position, penetration before
  peak load, touchdown impulse, incoming/outgoing normal momentum, momentum-closure audit,
  full-hull-contact duration, chine-submerged duration, and visual/physics waterline error.

The `SpeedboatTuningSandbox` and `WaveRideSandbox` executables print these as CSV for flat-water and
wave runs.
`BoatHandlingBenchmark` runs the same reference boat through repeatable maneuvers and should stay
green while tuning unless you intentionally change the target boat class.
