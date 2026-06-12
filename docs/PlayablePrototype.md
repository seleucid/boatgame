# Playable Win32 Prototype

`PlayableBoatPrototypeWin32` is a small dependency-free driving window for the current physics
stack. It is not the final engine renderer. Its purpose is to make boat feel testable with direct
controls before a graphics engine, asset pipeline, audio, UI, or networking exists.

For visual-only inspection of the staged Meshy livery, run a local HTTP server from the repository
root and open `http://127.0.0.1:8123/tools/boat_asset_viewer.html`. That viewer loads
`assets/boats/meshy_model/boat_visual.glb` with local Three.js files and is separate from the
physics driving prototype.

## Controls

- `W` / `Up`: increase throttle.
- `S` / `Down`: reduce throttle / reverse.
- `A` / `Left`: steer port/left.
- `D` / `Right`: steer starboard/right.
- `Q`: trim drive down and switch to manual trim.
- `E`: trim drive up and switch to manual trim.
- `Z`: deploy trim tabs and switch to manual tab/trim mode.
- `X`: retract trim tabs and switch to manual tab/trim mode.
- `F`: bias trim tabs toward more port tab.
- `G`: bias trim tabs toward more starboard tab.
- `H`: re-center trim-tab balance.
- `T`: toggle planing trim assist for the speedboat, offshore 47, and Meshy OBJ hull. The assist
  tucks drive trim, uses a little tab during launch, and trims out as the boat reaches the planing regime.
- `C`: toggle 3D chase camera / top-down tuning camera.
- Hold right mouse button and drag: orbit the 3D chase camera. In top-down tuning view, horizontal
  drag rotates the fixed world-heading view and vertical drag changes camera distance.
- `1`: calm sea.
- `2`: moderate sea.
- `3`: rough sea.
- `4`: flat water.
- `5`: cycle between the planing speedboat, displacement motorboat, offshore 47 deep-V, and the
  Meshy-derived OBJ physics hull.
- `6`: cycle current modes: none, beam set, following, head current.
- `7`: cycle wind modes: sea preset, calm override, beam, head, tail.
- `8`: cycle visual debug overlays: force vectors, water contacts/aeration, all, off.
- `9`: cycle wave direction: quartering following, head, beam, following, quartering head.
- `R`: reset boat.
- `Esc`: quit.

## What It Uses

- `MakeReferenceSpeedboatPreset`, `MakeReferenceDisplacementBoatPreset`, and
  `MakeOffshore47DeepVPreset` for hull, mass, thrust, trim tab, rudder/drive, and skeg setup.
- `assets/boats/meshy_model/boat_physics_hull.obj` as an optional low-poly OBJ hydrodynamic hull
  for the Meshy asset boat. If that file is missing, the prototype falls back to the generated
  offshore 47 hull.
- `assets/boats/meshy_model/boat_visual.glb` is staged as the corresponding textured visual model
  for a future renderer.
- `assets/boats/meshy_model/boat_visual_lod.bvm` is a clustered visual mesh extracted from
  `boat_visual.glb` for the Win32/GDI prototype. It draws the Meshy boat slot from actual GLB
  geometry in boat space, not the old procedural hull and not a screen-space billboard. The BVM
  bake preserves mirrored GLB winding so the prototype can backface-cull the mesh and show a cleaner
  3D hull volume. The prototype also checks the staged hull and visual mesh at load time and flips
  them if an imported asset has the wide transom on local `+Z`; the canonical runtime convention is
  still bow on `+Z`.
- `assets/boats/meshy_model/boat_livery_topdown.sprite` is a GLB-derived raw RGBA sprite used by
  the top-down tuning camera.
- `SimpleBoatSimulator` at a fixed `120 Hz`.
- `BoatHydroController` for all buoyancy, drag, planing, slamming, thrust, and steering forces.
- `OpenWaterWaveSurface` for deterministic moving water with wind sea, sharper crest shoulders, optional long swell, and bounded physics wake pulses from the driven boat.
- Shared `MakeOpenWaterSeaPreset` sea states for flat, calm, moderate, and rough water, so physics
  feel, water texture, and headless visual probes use the same open-water tuning ladder. The
  prototype can also rotate the wave train through head, beam, following, and quartering cases for
  direct rough-water feel checks.
- Toggleable current modes, so through-water speed, speed over ground, wake advection, docking, and
  following/head-current behavior can be tested without changing physics code.
- Toggleable wind modes, so apparent-wind drag and crosswind side load can be isolated from wave
  shape when tuning high-speed handling.
- A software-rendered 3D chase camera with a top-down tuning camera fallback using Win32/GDI. The
  chase camera follows an inertial/path-biased heading with strong yaw lag while steering, plus a
  turn-side presentation offset and HUD view-yaw readout, so the hull visibly points into left/right
  turns instead of staying locked straight ahead in the driving view.
- Toggleable visual debug overlays for hydrodynamic force vectors, water-contact probes, center of
  buoyancy, Savitsky pressure center, and local aeration/foam samples.
- Normal water rendering uses the same `WaterSample::normal`, height, and aeration values as the
  hydrodynamics. The chase view projects a tessellated water surface from sampled wave heights,
  then shades that displaced geometry with wave-normal lighting, Fresnel-style sky reflection,
  distance/horizon reflection, WaveWorks-style sun glitter, capillary ripple detail, wind-aligned
  streak rows, anisotropic glints, crest lift, trough shadowing, and whitecap/foam tinting, while
  keeping rendering separate from the physics water interface. `WaterVisualProbe` provides a headless BMP regression image and
  projected-height metric so the water material has repeatable coverage outside manual prototype
  screenshots and the waves do not silently fall back to a flat plane.
- Physics-driven spray/foam particles from slamming, bow impact, bow flare/stuffing, through-water
  speed, and rudder/skeg side force. The emitters use the controller's horizontal through-water
  velocity and bow-impact telemetry, so reverse, sideslip, following-current, and rough-water
  forebody hits throw spray from the actual water-relative contact path instead of arbitrary decals.
- Physics-driven prop wash from thrust, slipstream speed, prop submersion, ventilation, and twin-drive
  separation. The stern wash emits surface foam and rooster-tail spray from the propeller location,
  so acceleration, blowout, reverse thrust, and counter-rotating offshore drives have distinct
  visible water cues.
- Persistent surface contact foam is emitted from transom and chine contact using the same
  through-water speed, planing contact, slip, and slamming telemetry. These patches stay on the
  water, advect with current, stretch along the wake path, and fade over seconds so hard turns and
  planing runs leave visible disturbed water instead of only airborne spray.
- `BoatWakeEmitter` distance-cadenced wake pulses from the stern, so tight turns can cross disturbed
  water through the same hull-force path as normal waves. The lightweight visible wake trail also
  uses horizontal through-water travel and advects with current, so current-set tests look consistent
  with the sampled physics wake. The prototype also draws crest bands from the actual emitted
  Kelvin-style wake pulses through the shared `CollectWakeVisualCrestSegments` helper, so the visible
  wake corresponds to the water sampled by hull physics.
- Live propeller and trim-tab telemetry: commanded/loaded RPM, engine load, advance ratio,
  submersion, propeller aeration, ventilation, cavitation, trim-tab deployment, balance,
  trim-tab aeration, prop walk, and prop torque roll.
- Optional planing trim assist using the same tuck-then-trim-out behavior as the benchmarked
  acceleration run, plus automatic launch-tab deployment. The offshore 47 uses a smaller cruise
  trim and tab schedule than the small speedboat so it rides flatter through rough water.
- Live handling telemetry: slip angle, bank angle, center of buoyancy, and Savitsky planing center
  of pressure, plus chine/strake rail load during turns, following-sea surf, bow-impact,
  bow-flare, bow-steering, and keel/skeg lateral loads in waves, planing-surface ventilation,
  rudder/skeg aeration, and rudder/skeg ventilation. The HUD also shows air-relative speed beside selected wind mode so
  headwind/tailwind/crosswind tuning can be checked while driving.
- Live feel target bands for on-plane running trim, hard-turn slip angle, inward bank, and force-cap
  health. These are quick driving checks, not pass/fail certification; use the benchmark for
  repeatable regression gates.
- Per-physics-tick hydrodynamic water sampling telemetry captured immediately after the controller
  step, before visual spray/foam emitters add their own `IWaterSurface::Sample` calls. It reports
  total sample calls, wave component evaluations, and wake contribution counts for the boat-force
  path.
- Force-cap telemetry for clipped hydrodynamic loads, including cap-hit count, lost force magnitude,
  and worst cap ratio, so tuning does not confuse capped spikes with realistic damping.
- Live boat-class switching to compare small planing, displacement, 47 ft offshore deep-V, and a
  user-imported OBJ physics hull under the same water state.

## What It Does Not Try To Solve Yet

- Hardware-accelerated 3D rendering.
- Audio.
- Player menus or input rebinding.
- Native GLB material/texture loading in the prototype window. The current driving view uses a
  clustered GLB-derived software mesh instead.
- High-performance ocean rendering.

Those should sit on top of the same physics and water-query interfaces, not replace them.
