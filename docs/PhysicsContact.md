# Physics Contact

This note tracks the current and intended land-contact architecture.

## Goal

Move away from single-axis boat grounding hacks toward reusable contact data
that can also support future cars, humans, and props on land.

## Current Concepts

Defined in `samples/CustomOceanDrivingViewD3D11.cpp`:

- `RouteLandSurfaceSample`
- `RouteContactPoint`
- `ContactEffectiveMassDenominator`
- `ApplyImpulseAtPoint`

These are the beginnings of a general contact pipeline:

1. Query a world surface.
2. Generate contact points.
3. Solve linear and angular impulses.
4. Apply friction and damping based on material.

## Route Surface Query

Route map data gives:

- terrain height relative to sea level;
- signed shore distance;
- material blend;
- wetness/foam influence.

A land contact query should return:

- `groundY`;
- surface normal;
- material/friction;
- whether the sample is valid;
- dry-land or submerged classification.

## Why The Boat Can Look Wrong On Land

Common causes:

- only one or two hull points contact terrain;
- contact pushes center of mass without enough torque;
- hydrodynamics and ground impulses fight each other;
- terrain normal is too flat or noisy;
- friction is applied globally instead of per contact point.

## Future Direction

Create a shared `WorldSurface` API that boats, cars, and characters can query:

```cpp
struct WorldSurfaceSample {
    bool valid;
    float groundY;
    Vec3 normal;
    float friction;
    float restitution;
    SurfaceMaterial material;
};
```

Then vehicle/character systems can each solve contacts using the same terrain
truth instead of duplicating route-map logic.
