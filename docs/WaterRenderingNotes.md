# Water Rendering Notes

The runtime water interface stays deliberately small: physics asks `IWaterSurface` for height,
normal, velocity, and aeration, while rendering is free to add higher-frequency shading detail.
This keeps the boat forces coupled to real sampled water instead of a separate visual-only ocean.

## References Applied

- Game Developer/Avalanche boat model
  (`https://www.gamedeveloper.com/programming/water-interaction-model-for-boats-in-video-games-part-2`):
  keep water/hull coupling triangle and sample based, and
  expose the same water interaction data to debugging. The article's useful rendering implication is
  that breaking waves, spray, and resistance are connected; visible foam should come from steep
  sampled water and boat contact, not from arbitrary screen decals.
- NVIDIA WaveWorks (`https://developer.nvidia.com/waveworks`): use wind speed/direction,
  spectral-looking multi-scale waves, foam, and
  renderer/physics readback separation as the high-level target. The current CPU water is not FFT
  WaveWorks, but `WindSeaPreset` follows the same real-world control style.
- Local WaveWorks 2.0 sample
  (`C:\Users\telius\Downloads\WaveWorks_example-2.0.0-win64\WaveWorks_example-2.0.0-win64`):
  the useful lesson for this prototype is not to copy the renderer, but to copy the structure:
  explicit wind/swell/foam/readback controls, multi-cascade UV scale/warp to hide repetition, and
  foam density built from several frequencies plus bubble breakup instead of a uniform whitecap tint.
  Its `lateral_multiplier` parameter also maps directly to a bounded visual chop pass here: the
  prototype offsets rendered water vertices horizontally from sampled normals while physics still
  queries the canonical heightfield.
  See `docs/WaveWorksIntegration.md` for the optional SDK discovery/config bridge and the planned
  D3D12/Vulkan renderer split.
- OpenFOAM multiphase/free-surface tools (`https://openfoam.org/release/2-3-0/multiphase/`):
  keep CFD out of gameplay runtime. Use it later for offline reference clips or force
  calibration, especially around free-surface breaking, spray, and high-speed hull-water contact.
- Savitsky/Faltinsen direction
  (`https://doi.org/10.5957/mt1.1976.13.4.381`): at planing speeds the visible water should
  reinforce the physics:
  reduced wetted area, stern wake, chine/transom foam, bow impact spray in waves, and trim-dependent
  contact patches.

## Current Prototype Material

`PlayableBoatPrototypeWin32` now projects a tessellated chase-view water surface from
`WaterSample::height` instead of drawing the ocean as a flat `Y=0` screen texture. The displaced
surface is then given a bounded WaveWorks-style horizontal chop from `WaterSample::normal` so crests
lean and bunch instead of only moving vertically. Shading uses the same sample normal, height, and
aeration, then adds procedural capillary detail, wind-aligned streak rows from
`WaterSample::windVelocity`, Fresnel-style sky reflection, distance/horizon reflection,
wind-shaped anisotropic glints, crest lift, trough shadowing, crest foam, wind-stretched whitecap
breakup, bubble-scale foam density, and persistent surface contact foam from boat telemetry.
Bow-impact and bow-flare telemetry also feed a dedicated spray/foam cue, so rough-water forebody hits
produce visible plumes at the same location as the physics force. It is intentionally CPU-side and
cheap; a final renderer can replace the pixels with a proper PBR ocean while keeping the same
water-query and telemetry inputs.

## Repeatable Probe

`WaterVisualProbe` is a headless visual regression check. It renders a deterministic rough-water BMP
from `OpenWaterWaveSurface` using the shared `MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Rough)`
setup and fails if the image becomes flat or blank:

```powershell
.\build\Release\WaterVisualProbe.exe .\build\water_visual_probe.bmp
```

The probe gates:

- enough water pixels below the horizon,
- visible luminance range and standard deviation,
- whitecap/foam pixels from steep sampled water,
- broken whitecap texture pixels from the WaveWorks-style multi-frequency foam mask,
- bright glint pixels from the lighting model.
- wind-streak pixels from the shared rough-water wind field.
- crest-highlight, trough-shadow, anisotropic-glint, and horizon-reflection pixels from the shared
  water material.
- projected wave-height pixel span from sampled water geometry, so the chase view cannot regress to
  a flat visual plane while still showing wave texture.
- projected visual-chop pixel offset from sampled water normals, so the chase view cannot regress to
  vertical-only water displacement.

The probe calls the same shared `WaterVisualShading` functions used by the playable Win32 prototype.
It is not an art-quality approval test, but it is now a low-cost guardrail for the actual prototype
water material instead of a separate screenshot-only approximation.
