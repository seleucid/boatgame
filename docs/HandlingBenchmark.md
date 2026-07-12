# Boat Handling Benchmark

`BoatHandlingBenchmark` is a deterministic maneuver suite for the reference planing speedboat and a
heavier displacement motorboat. It is not a replacement for driving the prototype, but it catches
physics changes that make the boats less believable while still looking numerically stable.

Run it after every hydrodynamic or propulsion tuning pass:

```powershell
.\build\Debug\BoatHandlingBenchmark.exe
```

It is also registered with CTest:

```powershell
ctest --test-dir build -C Debug --output-on-failure
```

## Scenarios

- `static_float`: checks rest attitude, residual vertical speed, submerged area, and buoyancy/weight ratio.
- `displacement_motorboat`: checks that the heavier motorboat accelerates, turns, and stays below its planing regime.
- `drop_recovery`: drops the hull from 1.5 m and checks added mass, wetness-gated slamming response, deadrise relief telemetry, and damping.
- `acceleration_to_plane`: applies full throttle after settling, keeps drive trim tucked through the hump, trims out after the boat is on plane, and checks time to `Fn >= planingFullFroude`, final speed, lift-out through submerged-area reduction, average planing trim, Savitsky pressure-center location, squat, transom and planing ventilation telemetry, planing lift-response telemetry, planing pitch/roll damping telemetry, engine load/RPM-drop telemetry, planing lift/drag, and wave drag.
- `offshore47_acceleration`: applies a longer full-throttle launch to the 47 ft offshore deep-V preset and checks that the heavier hull climbs onto plane, lifts out, runs at plausible low-single-digit trim, keeps the pressure center in range, and avoids force-cap shaping.
- `offshore47_flat_water_stability`: uses the staged visual-matched physics hull at roughly 50 m/s
  and rejects submerged chines, side immersion, abrupt planing-load steps, excessive forebody
  contact, and unstable heave/pitch.
- `offshore47_pressure_patch_contraction_40_50_55`: runs deterministic tow-tank equilibria at
  40, 50, and 55 m/s and requires the sectional spray-root area to contract as dynamic pressure
  rises while both chines remain clear.
- `offshore47_controlled_reentry_2_4_6`: drops the visual-matched offshore hull into flat water at
  2, 4, and 6 m/s normal entry speed. It checks monotonic sectional response, added mass,
  penetration before peak load, normal-momentum closure, side immersion, and finite state.
- `porpoising_stability`: runs the speedboat at high on-plane trim and checks steady pitch mean, range, RMS, pitch rate, planing lift, planing pitch/roll damping telemetry, and finite-state stability.
- `coast_down`: chops throttle for five seconds from planing speed and checks that the hull slows
  without immediately feeling stuck in mud, that the bow drops measurably, that bow-down pitch rate
  remains bounded, and that Savitsky planing lift releases as the running surface settles; pressure,
  wave, viscous, aerodynamic, planing, and propeller overrun drag are printed as reference telemetry.
- `environment_wind_current_response`: runs the speedboat in flat water with deterministic head/following/beam current and beam/head/tail wind, then checks through-water speed versus speed over ground, beam-current lateral set, apparent-wind side load, headwind drag spread, bounded crosswind yaw, and finite-state stability.
- `trim_response`: compares drive-down, neutral, and drive-up runs to verify prop trim changes running trim without excessive speed loss or sustained ventilation.
- `trim_tab_response`: compares retracted and deployed tab runs to verify transom tabs create bow-down trim change with measurable stern lift and acceptable speed loss.
- `turn_response`: applies a step steering input on plane and compares against a straight-line baseline for yaw, a bounded visible inward bank, slip angle, side force, lateral drag, keel/skeg lateral load, chine/strake rail load, planing roll damping, control-surface ventilation, and speed loss.
- `turn_release_recovery`: applies an on-plane turn, straightens the wheel, and checks that yaw rate, slip angle, and bank decay while speed remains plausible.
- `forward_docking_response`: turns from idle with low ahead throttle and high steering to check marina-speed yaw authority, slip angle, prop-wash telemetry, rudder/skeg load, prop walk, limited prop ventilation, and finite-state stability.
- `reverse_docking_response`: backs the speedboat with steering applied and checks reverse speed, yaw rate, prop-wash presence, prop-walk telemetry, limited control-surface load, appendage ventilation, prop ventilation, and finite-state stability.
- `beam_current_docking_drift`: leaves the speedboat at neutral throttle in flat water with a steady beam current, then checks sideways set, ground-speed tracking toward the water mass, bounded through-water residual speed, sampled current consistency, and finite-state stability.
- `wake_crossing_response`: runs the planing speedboat through bounded sampleable wake pulses and compares against a flat-water baseline for wake height at the hull, extra vertical speed, roll response, slamming, added mass, vertical load harshness, angular-rate harshness, speed retention, and finite-state stability.
- `moderate_wave_ride`: runs the speedboat through deterministic moderate shaped-crest waves and checks stability, added mass, slamming, deadrise relief telemetry, aeration/planing ventilation, trim-tab and control-surface aeration, wave-slope resistance, bow-impact, bow-flare, and bow-steering telemetry, vertical speed, vertical load harshness, pitch/roll rate, roll, pitch, and peak water-sampling cost.
- `rough_wave_speedboat`: runs the planing speedboat through a deterministic rough shaped-crest sea matching the playable prototype's rough-water preset and checks speed, Froude number, slamming, deadrise relief telemetry, added mass, aeration/planing ventilation, trim-tab and control-surface aeration, wave-slope resistance, bow-impact, bow-flare, bow-steering telemetry, vertical speed, vertical load harshness, pitch/roll rate, roll, pitch, finite-state stability, and peak water-sampling cost.
- `rough_wave_offshore47`: runs the 47 ft offshore deep-V through the same rough-sea family and checks that the longer, heavier, deeper-V hull holds speed with lower angular rates, bounded slamming, bounded ride harshness, and sampling cost inside the runtime budget.
- `apache_reference_ride`: runs the offshore deep-V in the deterministic Apache short-period sea with the optional throttleman. It gates explicit airborne/touchdown counts and timing, first-contact position, re-entry impulse and speed loss, propeller hookup delay, contact duty cycle, sectional added-mass force, impact-aeration energy and downstream hull/planing/prop/tab/control aeration, keel/chine/side-immersion and sustained-contact telemetry, spray-root footprint, dynamic pressure/Cp, penetration and peak load, pressure-center lag, throttle intervention, and finite-state stability. Momentum closure is printed as moving-wave information here and is gated in the controlled flat-water re-entry scenario, where a fixed inertial audit is meaningful.
- `long_swell_response`: layers a separate long-period swell under a small wind sea and checks that the speedboat remains stable while showing measurable pitch, roll, vertical speed, vertical load harshness, angular rate, wave-slope, surf, planing roll-damping telemetry, and peak water-sampling cost.
- `directional_sea_response`: runs the planing speedboat in head, beam, and following seas to check that heading changes speed, roll, pitch, vertical load harshness, bow-impact/bow-flare/bow-steering response, slam response, and peak water-sampling cost without destabilizing the solver.
- `quartering_following_sea`: runs the planing speedboat with no steering input in a diagonal following sea and checks surf-riding shove, yaw rate, operational-speed slip angle, heading change, vertical load harshness, bow-impact/bow-flare/bow-steering response, roll, pitch, peak water-sampling cost, and finite-state stability so broach-adjacent behavior stays visible during tuning.
- `rough_wave_displacement`: runs the displacement motorboat through the same rough-sea family and checks that it remains below the planing regime while staying numerically stable and within the current ride-harshness and peak water-sampling budgets.

Selected maneuver and sea-state scenarios also gate `max_force_cap_hits == 0`. A cap hit means at
least one hydrodynamic force was clipped by `maxHydroForcePerStep`; treat that as a tuning problem
before trusting the apparent handling feel.

## How To Use It

The target bands are reference-preset targets, not universal truth. If you change mass, hull type,
propulsion class, or desired handling style, update the bands deliberately and record why. For this
project, a failing benchmark should usually trigger inspection of the force telemetry before adding a
new force term.

Useful interpretation:

- Fast acceleration but low wave drag usually means the displacement hump is under-tuned.
- High time-to-plane with normal thrust usually means too much wave, viscous, or pressure drag.
- High time-to-plane with high `max_engine_load_ratio` or `max_engine_rpm_drop` usually means the
  propeller is overloading the engine; inspect `enginePeakTorque`, `propellerTorqueCoefficient`,
  gear ratio, diameter, and pitch before reducing hull drag.
- A weak `min_planing_area_ratio` means the hull is not lifting out as it crosses onto plane.
- Very low `avg_planing_lift_lag` after the boat is already on plane usually means
  `planingLiftResponse` is too slow for the fixed step or the running surface keeps losing contact.
- Offshore 47 acceleration failures usually mean the scaled hull is not actually acting like a
  heavier offshore deep-V. Check mass, center of mass, effective planing beam, deadrise, propeller
  pitch/diameter, trim schedule, and tab deployment before increasing thrust.
- Rising `max_planing_ventilation` marks intermittent or aerated running-surface contact. In flat
  water it should be brief and paired with normal speed/trim metrics; in rough water it should climb
  during skips and re-entry.
- A very low or very high `avg_planing_cp` usually means the wetted bottom tagging, beam, trim, or
  Savitsky wetted-length/effective-beam estimate is wrong.
- High `max_planing_cp_lag` means the Savitsky pressure center is being damped heavily because the
  wetted patch is moving quickly. That is useful during wave re-entry, but persistent high values in
  flat water usually point to a coarse or unstable planing hull contact patch.
- Low `avg_planing_trim` in this scenario usually means the center of mass is too far forward,
  drive-trim authority is too weak, or planing lift is masking the real running attitude.
- Good top speed with poor coast-down usually means planing behavior is acceptable but low-speed drag
  is too strong. If `bow_drop`, `max_bow_down_pitch_rate`, or `planing_lift_release` fail, inspect
  propeller overrun drag, drive-trim schedule, planing pressure-center migration, and planing
  pitch-rate damping before adding a direct pitch correction.
- Weak `environment_wind_current_response` usually means the environment sampler is not feeding local
  current or wind into the boat consistently. Following current should raise speed over ground versus
  through-water speed, head current should do the opposite, and beam current should visibly set the
  ground track sideways without corrupting through-water speed logic. Headwind should add more
  aerodynamic drag than tailwind, and beam wind should create visible heading response without
  running away.
- No `trim_response` separation usually means prop trim torque is too weak, the thrust-line sign is
  wrong, or planing lift is masking actual running trim.
- Weak `trim_tab_response` usually means the tab positions are too shallow, too small, or too far
  inboard; excessive speed loss usually means tab drag/induced drag is too high or automatic launch
  deployment stays down too long.
- A failing `porpoising_stability` scenario usually points to pitch damping, center of mass,
  prop-trim authority, Savitsky pressure-center placement, or too much lift aft of the center of mass.
  Inspect `max_planing_pitch_damp_to_weight` alongside generic hydrodynamic damping before raising
  either value; excessive planing pitch damping can make re-entry feel glued down.
- Weak on-plane roll response in turns or beam seas usually points to chine rail grip, roll damping,
  or control-surface side load. Inspect `max_planing_roll_damp_to_weight` before raising direct
  `hydrodynamicRollDampingCoefficient`; the planing term should add wetted-edge roll resistance
  without making displacement-speed roll feel overdamped.
- Bouncy drop or wave behavior with little added mass usually means the hull is missing water inertia;
  excessive added mass makes the boat feel reluctant to follow waves.
- High `max_vertical_load_delta_g` means the hull is delivering a sharp vertical load spike relative
  to steady 1 g support. Inspect slamming, added mass, bow impact, bow flare, Savitsky lift recovery,
  and force caps before hiding the spike with generic damping.
- High `rms_vertical_load_delta_g` means the ride is persistently harsh even if individual peaks look
  plausible. This usually points to overactive short-wave sampling, too much panel pressure chatter,
  excessive slamming steady load, or planing-contact recovery that is too abrupt.
- High `max_pitch_rate` or `max_roll_rate` means the boat is rotating too violently through the sea
  state. Inspect center of mass/inertia, planing pressure-center migration, pitch/roll damping,
  chine/strake rail load, bow steering, and directional wave normals before adding artificial
  camera smoothing.
- Good straight-line metrics with poor turn response usually points to rudder/skeg placement, induced
  drag, appendage ventilation, hull lateral drag, keel/skeg lateral tracking, chine rail grip, slip angle, or side-force damping rather than Savitsky lift.
- A `turn_response` bank failure with normal yaw/slip usually points to chine/strake rail load,
  keel/skeg side load, `turnBankingMomentScale`, `turnBankingMomentMaxToWeightBeam`, planing roll
  damping, or center of mass height. The reference speedboat should visibly lean into a powered turn
  without rolling so far that speed loss and recovery become dominated by roll oscillation.
- A weak `turn_release_recovery` usually means the boat can enter a turn but does not naturally
  unwind after steering is centered. Inspect yaw damping, keel/skeg tracking, chine rail drag,
  planing roll damping, and rudder/skeg induced drag before adding artificial steering assist.
- Weak `forward_docking_response` usually means low-speed steering is relying too much on planing-speed
  hull side force. Inspect rudder position, vectored-thrust angle, prop wash, skeg area, and prop walk
  before increasing high-speed turn authority.
- Reverse docking failures usually point to `reverseThrustScale`, `reverseSteeringScale`, propeller
  placement, `propellerWalkSideForceScale`, or whether prop wash is reaching only the surfaces it
  should.
- Weak `beam_current_docking_drift` usually means low-speed hull drag is not coupling to the sampled
  water velocity. A free boat in uniform current should drift over ground toward the water mass while
  through-water residual speed decays instead of behaving like it is fixed to the world.
- Weak `wake_crossing_response` usually means wake pulse amplitude, width, lifetime, or orbital
  velocity is too subtle for a running hull to feel. Excessive roll, pitch, or speed loss usually
  means wake pulses are too tall or narrow, or that roll damping, slamming deadrise relief, added
  mass, and planing contact recovery are under-tuned.
- `max_water_samples_per_tick`, `max_wave_evals_per_tick`, and `max_wake_tests_per_tick` are
  reference runtime budgets for the current CPU water path, not hydrodynamic truth. The current
  high-fidelity reference hull peaks around 650-750 water samples per physics tick in open-water
  cases after clipped-panel depth reuse, so these metrics are deliberately bounded with headroom.
  If a physics change raises them, inspect hull triangle count, per-panel water queries, wave
  component count, wake capacity, and extra gameplay water probes before widening the budget.
- Rough-water failures are usually a force-cap, added-mass, slamming, aeration, bow-impact, bow-flare, bow-steering, deadrise-relief, or wave-sampling problem. If
  only the displacement boat fails, inspect low-speed lateral damping before changing planing lift.
- `rough_wave_offshore47` should show lower pitch/roll rates than the small rough-water speedboat
  while still producing measurable slamming and added mass. If it fails only on water-sampling cost,
  simplify the dedicated physics hull before widening budgets or reducing wave fidelity.
- Nonzero `max_force_cap_hits` means the benchmarked behavior is partly shaped by clipped loads.
  Inspect `max_force_cap_lost` and the related force telemetry, then fix the source force, hull
  geometry, mass/inertia, or timestep before raising `maxHydroForcePerStep`.
- Directional-sea failures usually mean wave orbital velocity, water normals, or the hull's lateral
  and roll damping are too insensitive to heading. A head sea should cost speed versus a beam sea,
  including through `max_wave_slope_drag_to_weight`, and a beam sea should show a meaningful roll
  response without numerical runaway.
- Long-swell failures usually mean the wave sampler is too short-period, the hull is not using
  orbital velocity deeply enough, or planing contact is over-damped. Long swell should change trim
  and roll timing without looking like short slamming chop.
- `quartering_following_sea` should yaw and build some slip without spinning out. Low yaw/slip usually
  means the hull is not feeling oblique wave orbital velocity, asymmetric contact, or the following
  sea surf force; high heading change, roll, or slip usually points to weak yaw/roll damping,
  excessive surf/yaw force, excessive lateral force, or too much prop/rudder authority in disturbed
  water.
