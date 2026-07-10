# Near-Shore Wave Physics and Real-Time Implementation

This document is the authoritative description of ColaCowboy2's coastal wave
model. The implementation lives in `NearShoreWaveModel` and is consumed by both
`CustomOceanSurface::Sample` and the fixed `VSSurfDomain` mesh. The renderer and
boat physics therefore see the same crest phase, height, direction, orbital
velocity, breaking state, and aeration.

The target is a GTA-style readable beach viewed from a boat or the air, but the
wave transformation is based on coastal-engineering relations rather than a
shore-distance animation. A full Navier-Stokes or Boussinesq solver is not run
in real time. Instead, the game solves a representative swell band once across
the bathymetry and cheaply samples that stationary solution each frame.

## What Real Waves Do Near a Beach

1. **Feel the bottom.** A swell keeps nearly the same period, but its wavelength
   and phase speed fall as depth decreases.
2. **Refract.** The shallow part of a crest slows first, turning the crest toward
   the local depth contours and its travel direction toward the shore normal.
3. **Shoal.** Energy is compressed as group speed falls, so wave height usually
   grows before breaking.
4. **Become nonlinear.** Crests get taller/narrower and troughs broader. Linear
   theory still provides the transformation backbone, while the rendered shape
   receives a bounded second harmonic.
5. **Break.** A wave cannot remain stable when its height is too large for the
   local depth or wavelength. The crest spills or plunges and converts organized
   wave energy into turbulence, bubbles, spray, currents, and heat.
6. **Dissipate through the surf zone.** Broken bores continue shoreward at a
   lower height. Whitewater persists behind the instantaneous breaking crest and
   decays over travel time.
7. **Set up and run up.** The loss of radiation stress raises mean water level in
   the surf zone. Individual uprush sheets then travel over the foreshore and
   return as backwash.

The USACE Coastal Engineering Manual is the main engineering overview. USACE's
reef attenuation note is especially useful because it states the steady energy
balance, includes refraction/shoaling/breaking, and warns that simply forcing
`H/h = 0.78` everywhere in the surf zone is wrong. The BOUSS-2D report describes
the higher-fidelity nonlinear/dispersive class of solver that this real-time
model deliberately approximates.

## Equations Used

### Finite-depth dispersion

For angular frequency `omega = 2*pi/T`, depth `h`, and wave number `k`:

```text
omega^2 = g k tanh(k h)
L       = 2*pi/k
c       = omega/k
Cg      = n c
n       = 0.5 * (1 + 2*k*h / sinh(2*k*h))
```

`SolveWaveNumber` solves the implicit dispersion relation with Newton iteration.
The integrated phase is

```text
phi(s) = phi(s0) + integral[k(s) ds]
theta  = phi - omega*t
```

Local depth is never multiplied directly into a periodic world-space phase in
the shader. Doing that produces a product-rule gradient term proportional to
world position and caused the old boat-speed-synchronized shore bumps. Phase is
integrated once on the stationary cross-shore domain.

### Refraction

With angle `alpha` measured from the shore normal, Snell's law for parallel
contours is

```text
sin(alpha) / c = constant
```

`Evaluate` applies this against the local SDF normal for propagation direction
and energy. In the inner surf zone, phase remains on the SDF-integrated travel
field so curved-coast normals cannot create ray-crossing chevrons. A
directional-spreading floor approximates diffraction around the procedural
island; a single ray model otherwise creates an unrealistically hard lee-side
shadow.

### Shoaling and wave energy

Linear wave energy per horizontal area is

```text
E = rho*g*H^2/8
```

Before breaking, the normal energy flux is conserved:

```text
E*Cg*cos(alpha) = constant
```

For normal incidence this gives `H = H0*sqrt(Cg0/Cg)`. The implementation
carries the reduced flux `H^2*Cg`; the common `rho*g/8` factor cancels.

### Breaking onset and surf-zone decay

Two limits are evaluated and the smaller one wins:

```text
Hmax_depth = gamma*h,             gamma = 0.78
Hmax_Miche = 0.142*L*tanh(k*h)
```

After incipient breaking, energy flux relaxes toward a stable bore height
`Hstable = Gamma*h`, with `Gamma = 0.40` and decay coefficient `kappa = 0.15`:

```text
Fstable = Hstable^2*Cg
F(x+dx) = Fstable + (F(x)-Fstable)*exp(-kappa*dx/h)
```

This is the game-friendly individual-wave form of the Dally/USACE attenuation
idea. `dissipation` comes from the flux actually lost per metre. `whitewater`
is that loss advected at phase speed and exponentially decayed, rather than a
static distance-to-shore stripe.

A slow four-wave group envelope modulates representative-wave amplitude and
aeration in both `SampleSurface` and `VSSurfDomain`. This keeps lulls and strong
sets synchronized between gameplay and rendering while the foam compositor adds
smaller-scale breakup along each crest.

### Wave setup

For normal waves, radiation stress divided by `rho*g` is approximated by

```text
Sxx/(rho*g) = H^2/8 * (2*n - 0.5)
d(eta_setup)/dx = -1/h * d[Sxx/(rho*g)]/dx
```

The cross-shore build integrates this with conservative per-step and total caps.
It raises the mean surface where breaking removes radiation stress.

### Finite-depth orbital velocity

At vertical coordinate `z` relative to still water (`-h <= z <= 0`):

```text
u = a*omega*cosh(k*(z+h))/sinh(k*h) * cos(theta)
w = a*omega*sinh(k*(z+h))/sinh(k*h) * sin(theta)
```

These velocities now reach hull panels, rudders, and props through the same
`WaterSample` as the rendered surf. This is the main gameplay difference from
the old visual-only shoreline shader.

### Run-up

The 2% exceedance run-up elevation uses Stockdon et al. (2006):

```text
L0 = g*T^2/(2*pi)
R2 = 1.1 * [
    0.35*beta*sqrt(H0*L0) +
    0.5*sqrt(H0*L0*(0.563*beta^2 + 0.004))
]
```

`R2/beta` provides a capped horizontal extreme reach. `EvaluateRouteSwash` uses
a fraction of that reach for ordinary uprush, plus slow group/noise modulation.
This gives wet sand, thin sheets, and backwash a sea-state and slope dependency.
Only the moving swash front may add shoreline foam; the old static
distance-to-shore foam ring remains disabled.

## Runtime Data Flow

```text
route height/SDF texture
        |
        v
average cross-shore depth profile (-1200 m .. +12 m)
        |
        v
NearShoreWaveModel::Build
  k, c, Cg, H, phase, breaking loss, setup, whitewater
        |
        +--> stationary surf vertices
        |      normal.xz = refracted direction
        |      normal.y  = local k
        |      color     = H / breaking / whitewater / setup
        |      uv.x      = integrated world-space phase
        |
        +--> CustomOceanSurface::Sample
               height / normal / orbital velocity / aeration
```

The boat-centered open-ocean grid is alpha-suppressed only where a valid
stationary surf domain owns the surface. Switching to still water therefore
cannot leave an invisible hole at the coast.

## Tuning

Start with physical inputs:

- `significantWaveHeight`: offshore sea/swell height;
- `peakPeriodSeconds`: controls deep wavelength and breaker spacing;
- `offshoreDirection`: global incoming propagation direction;
- `offshoreDepthMeters`: reference depth for the incident condition;
- `foreshoreSlope`: controls Stockdon run-up reach.

Then tune model uncertainty, in this order:

- `breakerIndex` (`0.70..0.85` on ordinary sandy beaches);
- `stableWaveHeightDepthRatio` (`0.35..0.50`);
- `breakingDecayCoefficient` (larger means a shorter, harder break);
- `whitewaterDecaySeconds` (visual/physics persistence after energy loss);
- lee-side directional-spreading floor in `NearShoreWaveModel::Evaluate`.

Do not tune a fixed wavelength, fake shoreward speed, or painted foam band. If
the breakpoint is wrong, inspect bathymetry, `H`, `T`, and the breaking limits.
If crest spacing is wrong, inspect the dispersion solve and integrated phase.

## Known Limits and Upgrade Path

- One representative swell band is transformed; short wind chop remains in the
  open-ocean spectrum and is blended out through the surf ownership band.
- The cross-shore energy solve uses SDF-binned average depth. Local depth still
  corrects `k`, shoaling, limits, and refraction at every vertex/sample.
- Diffraction, reflection, rip currents, wave-current interaction, sand
  transport, and true overturning/free-surface topology are not solved.
- A true plunging barrel needs adaptive surf tessellation plus particles/volume
  for the detached lip. The current mesh produces a bounded pitch and lift.
- The next physics upgrade should be a sparse Boussinesq/SWE surf ribbon, not a
  larger global FFT and not more shoreline-distance sine terms.

## Primary Sources

- [USACE Coastal Engineering Manual, Part II: Coastal Hydrodynamics](https://www.publications.usace.army.mil/Portals/76/Publications/EngineerManuals/EM_1110-2-1100_Part-02.pdf)
- [USACE CETN I-56, Wave Attenuation over Reefs](https://erdc-library.erdc.dren.mil/bitstreams/81b728f8-7010-4ef8-e053-411ac80adeb3/download)
- [Nwogu and Demirbilek, BOUSS-2D theoretical background](https://erdc-library.erdc.dren.mil/handle/11681/7555)
- [Battjes and Janssen (1978), Energy loss and set-up due to breaking random waves](https://repository.tudelft.nl/record/uuid:2fba43fe-f8bd-42ac-85ee-848312d2e27e)
- [Stockdon et al. (2006), Empirical parameterization of setup, swash, and runup](https://pubs.usgs.gov/publication/70030520)
