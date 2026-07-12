# Debug Controls

Runtime debug controls for the D3D11 custom ocean sample.

## Keys

| Key | Effect | Notes |
| --- | --- | --- |
| `1` | Calm preset | Applies calm ocean preset. |
| `2` | Miami moderate preset | Moderate coastal preset. |
| `3` | Rough preset | Higher wave energy. |
| `4` | Deep ocean preset | Open/deep water look. |
| `5` | Still preset | Useful for coastline material isolation. |
| `6` | Apache reference sea | Deterministic short-period offshore chop and crossing swell used by the ride benchmark. This is the startup preset. |
| `7` | Cycle wind mode | Updates wind and reapplies preset. |
| `8` | Toggle coastline debug view | Shows SDF-based coast masks. Window title includes `CDBG8`. |
| `9` | Toggle surf-domain energy debug view | Window title includes `SURF9`. On route water: red = stationary surf breaker, green = stationary surf aeration plus a faint surf-domain footprint, blue = stationary surf event plus a faint surf-domain footprint. Off route water: open-water squall/crest debug. |
| `C` | Cycle cameras | Side inspect, wake inspect, chase, then aerial coast look-dev. |
| `T` | Toggle wave-aware throttleman | Cuts positive throttle while unloading/airborne and progressively restores it after propeller rehook. Manual reverse is unchanged. |
| `F5` | Toggle static waterline calibration | Resets boat after toggling. |
| `F11` | Trigger water impact debug burst | Useful for checking spray/foam VFX. |
| `F12` | Capture the rendered back buffer | Writes `captures/HardWaterValidation.bmp`; unlike a desktop grab, this includes the D3D11 swap-chain image. |
| `Esc` | Exit | Closes the sample. |

## Coastline Debug View

Key `8` verifies route SDF alignment:

- Red: wet sand band near the waterline.
- Green: underwater shelf zone.
- Blue: dry beach band.

If the bands align in debug view but lit mode looks wrong, the issue is in
lighting/composition, not route data alignment.

## Surf-Domain Debug View

Key `9` verifies whether the shoreline surf is owned by the stationary
world-space surf domain instead of the boat-centered ocean grid:

- Red: stationary surf-domain breaker cue.
- Green: stationary surf-domain aeration cue, with a faint surf-domain
  footprint so a quiet surf domain is still visible.
- Blue: stationary surf event, with a faint surf-domain footprint.
- Black route water: the moving ocean grid is present, but it is not the surf
  owner for that pixel.

The surf-domain footprint and event bands must stay locked to the route
coastline while the boat accelerates or stops. If the key `9` bands change speed
with the boat, the surf implementation is still using a boat/camera-relative
coordinate. If the surf band is black everywhere on route water, the stationary
surf-domain draw path is not contributing.

## Useful Title Fields

The window title reports:

- Preset and appearance, ride phase/time, and `AUTO-T` when the throttleman is enabled.
- FPS and speed.
- Wave/wind/air state.
- Hull contact values plus `HULL-OK`/`HULL1-FAIL`. The failure label requires more than 0.18 s of high-speed full-zone or deeply side-immersed contact; ordinary displacement draft is not treated as a failure.
- Aft/middle/forward keel depth, port/starboard chine clearance, spray-root beam/length/area,
  dynamic pressure in kPa, pressure coefficient, sectional added mass/load, penetration before peak,
  and touchdown momentum closure.
- `wet` and `prop`.
- Wake foam stats.
- `surf V/I`, the stationary surf-domain vertex/index counts. `surf 0/0`
  means the shoreline surf mesh is missing, so breaking waves cannot appear.
- Palm count, coherent spray-sheet count, and VFX stats.
- `CDBG8` when coastline debug is active.
- `SURF9` when surf-domain energy debug is active.
