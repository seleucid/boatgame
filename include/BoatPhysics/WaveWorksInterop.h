#pragma once

#include "BoatPhysics/OpenWaterWaveSurface.h"

#include <cstdint>

#ifndef BOATPHYSICS_HAS_WAVEWORKS
#define BOATPHYSICS_HAS_WAVEWORKS 0
#endif

#if BOATPHYSICS_HAS_WAVEWORKS
#include <waveworks/GFSDK_WaveWorks.h>
#endif

namespace BoatPhysics {

struct WaveWorksWindWavesConfig {
    Vec3 baseWindDirection = Vec3::Forward();
    float baseWindSpeed = 4.7f;
    float baseFetchKm = 0.1f;
    float baseWindDependency = 1.0f;
    float baseSpectrumPeaking = 3.3f;
    float baseSmallWavesCutoffLength = 0.0f;
    float baseSmallWavesCutoffPower = 0.0f;
    float baseAmplitudeMultiplier = 1.0f;

    Vec3 swellWindDirection = Vec3::Right();
    float swellWindSpeed = 1.5f;
    float swellFetchKm = 520.0f;
    float swellWindDependency = 1.0f;
    float swellSpectrumPeaking = 10.0f;
    float swellSmallWavesCutoffLength = 60.0f;
    float swellSmallWavesCutoffPower = 1.0f;
    float swellAmplitudeMultiplier = 1.0f;

    float lateralMultiplier = 1.0f;
    float timeScale = 1.0f;
    float uvWarpingAmplitude = 0.03f;
    float uvWarpingFrequency = 2.0f;

    float foamWhitecapsThreshold = 0.5f;
    float foamGenerationThreshold = 0.37f;
    float foamGenerationAmount = 0.12f;
    float foamDissipationSpeed = 0.6f;
    float foamFalloffSpeed = 0.985f;
};

struct WaveWorksSimulationConfig {
    float simulationPeriod = 1000.0f;
    bool useBeaufortScale = true;
    bool enableCpuDisplacementReadback = true;
    bool enableGpuDisplacement = true;
    std::uint32_t readbackFifoEntries = 3;
    bool useComputeApi = true;
    bool useExtremeDetail = true;
    bool enableGpuTimers = true;
    bool enableCpuTimers = true;
    std::uint32_t gpuCount = 1;
};

struct WaveWorksLocalWavesConfig {
    float amplitudeMultiplier = 1.0f;
    float lateralMultiplier = 1.0f;
    float foamWhitecapsThreshold = 0.3f;
    float foamGenerationThreshold = 0.6f;
    float foamGenerationAmount = 0.2f;
    float foamDissipationSpeed = 0.3f;
    float foamFalloffSpeed = 0.6f;

    Vec3 domainCenter = Vec3::Zero();
    float domainSizeMeters = 200.0f;
    std::uint32_t gridSize = 512;
    bool enableCpuDisplacementReadback = true;
    bool enableGpuDisplacement = true;
};

struct WaveWorksQuadtreeConfig {
    std::uint32_t cellCount = 64;
    float minPatchLength = 5.0f;
    std::uint32_t maxLodNumber = 15;
    float maxEdgeLength = 10.0f;
    float meanSeaLevel = 0.0f;
    bool generateDiamondPattern = false;
    float geomorphingDegree = 1.0f;
};

struct WaveWorksInteropConfig {
    WaveWorksWindWavesConfig windWaves;
    WaveWorksSimulationConfig simulation;
    WaveWorksLocalWavesConfig localWaves;
    WaveWorksQuadtreeConfig quadtree;
};

WaveWorksInteropConfig MakeWaveWorksDemoLikeInteropConfig();
WaveWorksInteropConfig MakeWaveWorksInteropConfig(
    const WindSeaPreset& preset,
    float gravity = 9.80665f);

#if BOATPHYSICS_HAS_WAVEWORKS
GFSDK_WaveWorks_Wind_Waves_Simulation_Parameters MakeGFSDKWindWaveParameters(
    const WaveWorksWindWavesConfig& config);
GFSDK_WaveWorks_Wind_Waves_Simulation_Settings MakeGFSDKWindWaveSettings(
    const WaveWorksSimulationConfig& config);
GFSDK_WaveWorks_Local_Waves_Simulation_Parameters MakeGFSDKLocalWaveParameters(
    const WaveWorksLocalWavesConfig& config);
GFSDK_WaveWorks_Local_Waves_Simulation_Settings MakeGFSDKLocalWaveSettings(
    const WaveWorksSimulationConfig& simulationConfig,
    const WaveWorksLocalWavesConfig& localConfig);
GFSDK_WaveWorks_Quadtree_Params MakeGFSDKQuadtreeParams(
    const WaveWorksQuadtreeConfig& config);
#endif

} // namespace BoatPhysics
