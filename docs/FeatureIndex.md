# Feature Index

This file is the fastest map for finding systems in the codebase. Search for the
feature name or one of the listed symbols with `rg`.

## Search Pattern

Code features should use comments like:

```cpp
// FEATURE: Coastline/Foam
// ENTRY: PSOcean
// DATA: route R=height, G=SDF, B=material, A=foamWetness
// DEBUG: key 8 coastline masks
```

Useful commands:

```powershell
rg "FEATURE: Coastline" samples src docs
rg "routeVisualFoamDensity|routeChurn|surfaceCoveragePre" samples/CustomOceanDrivingViewD3D11.cpp
rg "RouteTerrainHeightRelativeToSeaMeters|RouteSignedShoreDistanceMeters" samples src docs
```

## Features

| Feature | Purpose | Main Files | Key Symbols | Debug / Tests |
| --- | --- | --- | --- | --- |
| `RouteMap/DataContract` | Shared CPU/GPU route texture semantics for land, seabed, shore SDF, and material masks. | `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/LandAndIslandGeneration.md` | `RouteTerrainHeightRelativeToSeaMeters`, `RouteSignedShoreDistanceMeters`, `RouteMaterialBlend`, `RouteFoamWetnessMask`, `RouteSampleCpu` | `ctest --test-dir build -C Debug --output-on-failure` |
| `Ocean/SimulationReferences` | Theory-to-code guide for Tessendorf, GPU Gems, shallow water, foam, and what each approach should produce. | `docs/OceanSimulationReferences.md`, `docs/OceanRenderingPipeline.md` | `Tessendorf`, `GPU Gems`, `Project Guidelines`, `Required Surf Domain`, `Stable Phase Rules` | Acceptance gates in `docs/OceanSimulationReferences.md` |
| `Ocean/SurfGuidelines` | Practical rules for stationary surf-domain implementation, depth-aware propagation, aeration, and rejection tests. | `docs/OceanSurfImplementationGuidelines.md`, `docs/OceanRenderingPipeline.md` | `Stationary Surf Domain Backbone`, `Conservative Surf Wave Train`, `Aeration-Driven Optics`, `Rejection Tests` | Stop/accelerate boat checks; surf must stay world/shore locked |
| `Ocean/VisualGoal` | North-star visual target for the Miami/GTA-style active beach: pale sand, saturated turquoise/emerald water, moving surf ribbons, aerated shore breakers, and no static foam pollution. | `docs/OceanRenderingPipeline.md` | `Visual Goal: Miami-Style Active Beach`, `Reference acceptance gates`, `Whitewater density`, `cross-shore motion` | Compare manual screenshots against the latest supplied aerial beach reference |
| `Coastline/TerrainMaterial` | Dry sand, wet sand, inland material, generated sand detail, and terrain normals. | `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/LandAndIslandGeneration.md` | `PSTerrain`, `TerrainWetMask`, `RouteWetSandAlbedo`, `SampleSandDetail` | Key `8` coastline masks |
| `Coastline/Seabed` | Underwater shelf color and depth canvas below the water volume. | `samples/CustomOceanDrivingViewD3D11.cpp` | `PSSeabed`, `RouteSdfSeabedColor`, `RouteUnderwaterShelfMask`, `VSSeabed` | Key `8` coastline masks |
| `OceanRendering/PSOcean` | Main ocean color, refraction, Beer-Lambert volume, foam/churn stack, alpha composition, and stationary surf-domain optical handoff. | `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/OceanRenderingPipeline.md` | `PSOcean`, `BeerLambertCoastalWater`, `routeVertexAeration`, `routeVertexBreaker`, `surfDomainChurn`, `surfaceCoveragePre`, `bottomVisibilityScale`, `refractionVisibilityScale` | Visual checks plus `WaterVisualProbe`; `CustomOceanTests::TestCoastlineSurfDomainOwnsRouteBreakingWaves` |
| `Coastline/Foam` | Shore-break whitewater, residual lace, wake foam, and crest foam. Shoreline foam is owned by the stationary surf-domain breaker/aeration signals; old route-distance/dynamic shoreline foam paths are intentionally disabled. | `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/OceanRenderingPipeline.md` | `stationarySurfCrestGate`, `input.foam`, `routeVertexBreaker`, `routeAerationPlunge`, `stationarySurfLace`, `routePlungeFoamDensity`, `routeResidualFoamDensity`, `routeVisualFoamDensity`, `routeFoamCoverageForOcclusion`, `foamAlpha`, `routeShoreBreakActivity` | Key `9` stationary surf debug; check visible white streaks only where surf-domain breaker/aeration is active |
| `Coastline/BreakingWaveGeometry` | Geometry-first finite-depth shoaling, wavelength crowding, Snell refraction, Miche/depth-limited breaking, setup, and swash. The moving `kOceanGrid` surf diagnostic remains disabled; the stationary model owns route breakers. | `include/BoatPhysics/NearShoreWaveModel.h`, `src/NearShoreWaveModel.cpp`, `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/NearShoreWaves.md` | `NearShoreWaveModel::Build`, `SolveWaveNumber`, `VSSurfDomain`, `surfTrainRuntimeMask = 0.0`, `g_nearShoreParams` | Finite-depth/shoaling/refraction/breaking tests in `CustomOceanTests`; key `9` surf debug |
| `Coastline/StationarySurfDomain` | Fixed world-space surf mesh whose vertex channels contain the precomputed local wave number, direction, height, breaking loss, whitewater memory, setup, and integrated phase. It hands ownership off from the moving ocean only when the physical field is valid. | `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/NearShoreWaves.md` | `BuildSurfDomainMesh`, `NearShoreCrossShorePoint`, `ConfigureNearShoreWaves`, `NearShoreWaveState`, `surfDomainVertexBuffer_`, `VSSurfDomain`, `routeSurfOwnershipMask`, `movingGridSurfSuppression` | `TestStationarySurfDomainBuildsDepthIntegratedTravelCoordinate`; release title `surf V/I`; stationary stop/accelerate visual check |
| `Coastline/Aeration` | Air entrainment driven by modeled breaking-energy loss. A crest-local plunge and advected/decaying whitewater memory feed both optical churn and CPU `WaterSample::aeration`. | `src/NearShoreWaveModel.cpp`, `src/CustomOcean.cpp`, `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/NearShoreWaves.md` | `dissipation`, `whitewater`, `SampleSurface`, `routeVertexAeration`, `routeChurn`, `foamAlpha` | `TestNearShoreSurfaceSamplingMatchesBreakingState`; `TestCustomOceanUsesSameNearShoreSolutionForBoatSampling`; visual whitewater must move with crests |
| `Coastline/Churn` | Dense, turbid surf layer that occludes seabed/refraction without killing teal water volume. | `samples/CustomOceanDrivingViewD3D11.cpp` | `routeChurn`, `churnCoveragePre`, `churnColor`, `routeWaveEnergy` | Verify seabed does not show through churn |
| `Ocean/WakeVfx` | Boat wake, spray, foam splats, and water VFX geometry. | `samples/CustomOceanDrivingViewD3D11.cpp`, `src/BoatWaterVfx.cpp` | `BuildSprayVertices`, `gatedWakeFoam`, `wakeFoamMask`, `BoatWaterVfx` | `BoatWaterVfxTests`, F11 debug burst |
| `Physics/LandContact` | Boat-ground contact and future land object contact foundation. | `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/PhysicsContact.md` | `RouteLandSurfaceSample`, `RouteContactPoint`, `ApplyImpulseAtPoint`, `ContactEffectiveMassDenominator` | Shore grounding manual test |
| `Debug/Controls` | Runtime presets, masks, and visual debug controls. | `samples/CustomOceanDrivingViewD3D11.cpp`, `docs/DebugControls.md` | `coastlineDebugView_`, `squallDebugView_`, `UpdateWindowTitle`, `WndProc` | Keys `8`, `9`, `F11` |
