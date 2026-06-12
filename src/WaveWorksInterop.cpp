#include "BoatPhysics/WaveWorksInterop.h"

#include <algorithm>
#include <cmath>

namespace BoatPhysics {
namespace {

Vec3 HorizontalDirectionOrForward(const Vec3& direction) {
    return NormalizeOr(ProjectOnPlane(direction, Vec3::Up()), Vec3::Forward());
}

float PositiveOr(float value, float fallback) {
    return std::isfinite(value) && value > 0.0f ? value : fallback;
}

float EstimateFetchKm(float wavelengthMeters) {
    return Clamp(PositiveOr(wavelengthMeters, 10.0f) / 1000.0f, 0.1f, 520.0f);
}

float EstimateSwellFetchKm(float wavelengthMeters) {
    // The WaveWorks sample uses a very long 520 km swell fetch; scaling long-swell wavelength
    // toward that value keeps the authored sea state in the same broad visual regime.
    return Clamp(PositiveOr(wavelengthMeters, 55.0f) * 9.45f, 0.1f, 520.0f);
}

float EstimateWindPeakWavelength(const WindSeaPreset& preset, float gravity) {
    const float windSpeed = PositiveOr(preset.windSpeed, 0.1f);
    const float g = PositiveOr(gravity, 9.80665f);
    return std::max(0.5f, preset.peakWavelengthScale * windSpeed * windSpeed / g);
}

float BeaufortLikeFromMetersPerSecond(float windSpeed) {
    const float speed = PositiveOr(windSpeed, 0.0f);
    return Clamp(std::cbrt(speed / 0.836f), 0.0f, 12.0f);
}

#if BOATPHYSICS_HAS_WAVEWORKS
gfsdk_float2 ToWaveWorksDirection(const Vec3& direction) {
    const Vec3 horizontal = HorizontalDirectionOrForward(direction);
    return gfsdk_make_float2(horizontal.x, horizontal.z);
}
#endif

} // namespace

WaveWorksInteropConfig MakeWaveWorksDemoLikeInteropConfig() {
    WaveWorksInteropConfig config;

    config.windWaves.baseWindDirection = Vec3::Right();
    config.windWaves.baseWindSpeed = 4.7f;
    config.windWaves.baseFetchKm = 0.1f;
    config.windWaves.baseWindDependency = 1.0f;
    config.windWaves.baseSpectrumPeaking = 3.3f;
    config.windWaves.baseSmallWavesCutoffLength = 0.0f;
    config.windWaves.baseSmallWavesCutoffPower = 0.0f;
    config.windWaves.baseAmplitudeMultiplier = 1.0f;

    config.windWaves.swellWindDirection = Vec3::Forward();
    config.windWaves.swellWindSpeed = 1.5f;
    config.windWaves.swellFetchKm = 520.0f;
    config.windWaves.swellWindDependency = 1.0f;
    config.windWaves.swellSpectrumPeaking = 10.0f;
    config.windWaves.swellSmallWavesCutoffLength = 60.0f;
    config.windWaves.swellSmallWavesCutoffPower = 1.0f;
    config.windWaves.swellAmplitudeMultiplier = 1.0f;

    config.windWaves.lateralMultiplier = 1.0f;
    config.windWaves.timeScale = 1.0f;
    config.windWaves.uvWarpingAmplitude = 0.03f;
    config.windWaves.uvWarpingFrequency = 2.0f;
    config.windWaves.foamWhitecapsThreshold = 0.5f;
    config.windWaves.foamGenerationThreshold = 0.37f;
    config.windWaves.foamGenerationAmount = 0.12f;
    config.windWaves.foamDissipationSpeed = 0.6f;
    config.windWaves.foamFalloffSpeed = 0.985f;

    config.simulation.simulationPeriod = 1000.0f;
    config.simulation.useBeaufortScale = true;
    config.simulation.enableCpuDisplacementReadback = true;
    config.simulation.enableGpuDisplacement = true;
    config.simulation.readbackFifoEntries = 3;
    config.simulation.useComputeApi = true;
    config.simulation.useExtremeDetail = true;
    config.simulation.enableGpuTimers = true;
    config.simulation.enableCpuTimers = true;
    config.simulation.gpuCount = 1;

    config.localWaves.amplitudeMultiplier = 1.0f;
    config.localWaves.lateralMultiplier = 1.0f;
    config.localWaves.foamWhitecapsThreshold = 0.3f;
    config.localWaves.foamGenerationThreshold = 0.6f;
    config.localWaves.foamGenerationAmount = 0.2f;
    config.localWaves.foamDissipationSpeed = 0.3f;
    config.localWaves.foamFalloffSpeed = 0.6f;
    config.localWaves.domainCenter = Vec3::Zero();
    config.localWaves.domainSizeMeters = 200.0f;
    config.localWaves.gridSize = 512;
    config.localWaves.enableCpuDisplacementReadback = true;
    config.localWaves.enableGpuDisplacement = true;

    config.quadtree.cellCount = 64;
    config.quadtree.minPatchLength = 5.0f;
    config.quadtree.maxLodNumber = 15;
    config.quadtree.maxEdgeLength = 10.0f;
    config.quadtree.meanSeaLevel = 0.0f;
    config.quadtree.generateDiamondPattern = false;
    config.quadtree.geomorphingDegree = 1.0f;

    return config;
}

WaveWorksInteropConfig MakeWaveWorksInteropConfig(const WindSeaPreset& preset, float gravity) {
    WaveWorksInteropConfig config = MakeWaveWorksDemoLikeInteropConfig();

    const float peakWavelength = EstimateWindPeakWavelength(preset, gravity);
    const float windSpeed = PositiveOr(preset.windSpeed, 0.1f);
    const float significantWaveHeight = std::max(0.0f, preset.significantWaveHeight);
    const float swellHeight = std::max(0.0f, preset.swellHeight);

    config.windWaves.baseWindDirection = HorizontalDirectionOrForward(preset.windDirection);
    config.windWaves.baseWindSpeed = windSpeed;
    config.windWaves.baseFetchKm = EstimateFetchKm(peakWavelength);
    config.windWaves.baseSpectrumPeaking =
        Clamp(PositiveOr(preset.spectralPeakEnhancement, 3.3f), 1.0f, 10.0f);
    config.windWaves.baseAmplitudeMultiplier = Clamp(significantWaveHeight / 0.8f, 0.05f, 4.0f);
    config.windWaves.baseSmallWavesCutoffLength = Clamp(peakWavelength * 0.02f, 0.0f, 2.0f);
    config.windWaves.baseSmallWavesCutoffPower = Clamp(preset.shortWaveFraction * 0.4f, 0.0f, 0.5f);

    config.windWaves.swellWindDirection = HorizontalDirectionOrForward(preset.swellDirection);
    config.windWaves.swellWindSpeed = std::max(0.25f, BeaufortLikeFromMetersPerSecond(windSpeed) * 0.32f);
    config.windWaves.swellFetchKm = EstimateSwellFetchKm(preset.swellWavelength);
    config.windWaves.swellSpectrumPeaking = Clamp(
        config.windWaves.baseSpectrumPeaking + 5.0f,
        3.3f,
        10.0f);
    config.windWaves.swellSmallWavesCutoffLength =
        Clamp(preset.swellWavelength * 0.9f, 8.0f, 80.0f);
    config.windWaves.swellSmallWavesCutoffPower = 1.0f;
    config.windWaves.swellAmplitudeMultiplier = Clamp(swellHeight / 0.45f, 0.0f, 4.0f);

    const float steepnessCue = Clamp(
        (preset.crestAerationSlopeFull + preset.crestAerationSlopeStart) * 0.5f,
        0.05f,
        0.8f);
    config.windWaves.lateralMultiplier = Clamp(0.65f + preset.crestSharpness, 0.4f, 1.0f);
    config.windWaves.foamWhitecapsThreshold = Clamp(0.62f - steepnessCue * 0.35f, 0.28f, 0.75f);
    config.windWaves.foamGenerationThreshold = Clamp(
        config.windWaves.foamWhitecapsThreshold - 0.13f,
        0.2f,
        0.55f);
    config.windWaves.foamGenerationAmount = Clamp(0.06f + significantWaveHeight * 0.06f, 0.03f, 0.2f);
    config.windWaves.foamDissipationSpeed = 0.6f;
    config.windWaves.foamFalloffSpeed = Clamp(0.99f - significantWaveHeight * 0.01f, 0.94f, 0.99f);

    config.simulation.useBeaufortScale = false;
    config.simulation.simulationPeriod = std::max(600.0f, peakWavelength * 70.0f);

    config.localWaves.amplitudeMultiplier = Clamp(0.7f + significantWaveHeight * 0.3f, 0.5f, 1.8f);
    config.localWaves.lateralMultiplier = config.windWaves.lateralMultiplier;
    config.localWaves.domainSizeMeters = Clamp(160.0f + peakWavelength * 4.0f, 160.0f, 320.0f);
    config.localWaves.foamGenerationAmount = Clamp(0.12f + significantWaveHeight * 0.04f, 0.08f, 0.25f);

    config.quadtree.minPatchLength = 5.0f;
    config.quadtree.maxEdgeLength = 10.0f;
    config.quadtree.meanSeaLevel = 0.0f;

    return config;
}

#if BOATPHYSICS_HAS_WAVEWORKS
GFSDK_WaveWorks_Wind_Waves_Simulation_Parameters MakeGFSDKWindWaveParameters(
    const WaveWorksWindWavesConfig& config) {
    GFSDK_WaveWorks_Wind_Waves_Simulation_Parameters params{};
    params.base_wind_direction = ToWaveWorksDirection(config.baseWindDirection);
    params.base_wind_speed = config.baseWindSpeed;
    params.base_wind_distance = config.baseFetchKm;
    params.base_wind_dependency = config.baseWindDependency;
    params.base_spectrum_peaking = config.baseSpectrumPeaking;
    params.base_small_waves_cutoff_length = config.baseSmallWavesCutoffLength;
    params.base_small_waves_cutoff_power = config.baseSmallWavesCutoffPower;
    params.base_amplitude_multiplier = config.baseAmplitudeMultiplier;

    params.swell_wind_direction = ToWaveWorksDirection(config.swellWindDirection);
    params.swell_wind_speed = config.swellWindSpeed;
    params.swell_wind_distance = config.swellFetchKm;
    params.swell_wind_dependency = config.swellWindDependency;
    params.swell_spectrum_peaking = config.swellSpectrumPeaking;
    params.swell_small_waves_cutoff_length = config.swellSmallWavesCutoffLength;
    params.swell_small_waves_cutoff_power = config.swellSmallWavesCutoffPower;
    params.swell_amplitude_multiplier = config.swellAmplitudeMultiplier;

    params.lateral_multiplier = config.lateralMultiplier;
    params.time_scale = config.timeScale;
    params.uv_warping_amplitude = config.uvWarpingAmplitude;
    params.uv_warping_frequency = config.uvWarpingFrequency;
    params.foam_whitecaps_threshold = config.foamWhitecapsThreshold;
    params.foam_generation_threshold = config.foamGenerationThreshold;
    params.foam_generation_amount = config.foamGenerationAmount;
    params.foam_dissipation_speed = config.foamDissipationSpeed;
    params.foam_falloff_speed = config.foamFalloffSpeed;
    return params;
}

GFSDK_WaveWorks_Wind_Waves_Simulation_Settings MakeGFSDKWindWaveSettings(
    const WaveWorksSimulationConfig& config) {
    GFSDK_WaveWorks_Wind_Waves_Simulation_Settings settings{};
    settings.detail_level = config.useExtremeDetail
        ? GFSDK_WaveWorks_Simulation_DetailLevel_Extreme
        : GFSDK_WaveWorks_Simulation_DetailLevel_High;
    settings.simulation_api = config.useComputeApi
        ? GFSDK_WaveWorks_Simulation_API_Compute
        : GFSDK_WaveWorks_Simulation_API_CPU;
    settings.simulation_period = config.simulationPeriod;
    settings.use_Beaufort_scale = config.useBeaufortScale;
    settings.enable_CPU_driven_displacement_calculation = config.enableCpuDisplacementReadback;
    settings.enable_GPU_driven_displacement_calculation = config.enableGpuDisplacement;
    settings.num_readback_FIFO_entries = config.readbackFifoEntries;
    settings.CPU_simulation_threading_model =
        GFSDK_WaveWorks_Simulation_CPU_Threading_Model_Automatic;
    settings.num_GPUs = config.gpuCount;
    settings.enable_GPU_timers = config.enableGpuTimers;
    settings.enable_CPU_timers = config.enableCpuTimers;
    return settings;
}

GFSDK_WaveWorks_Local_Waves_Simulation_Parameters MakeGFSDKLocalWaveParameters(
    const WaveWorksLocalWavesConfig& config) {
    GFSDK_WaveWorks_Local_Waves_Simulation_Parameters params{};
    params.amplitude_multiplier = config.amplitudeMultiplier;
    params.lateral_multiplier = config.lateralMultiplier;
    params.foam_whitecaps_threshold = config.foamWhitecapsThreshold;
    params.foam_generation_threshold = config.foamGenerationThreshold;
    params.foam_generation_amount = config.foamGenerationAmount;
    params.foam_dissipation_speed = config.foamDissipationSpeed;
    params.foam_falloff_speed = config.foamFalloffSpeed;
    return params;
}

GFSDK_WaveWorks_Local_Waves_Simulation_Settings MakeGFSDKLocalWaveSettings(
    const WaveWorksSimulationConfig& simulationConfig,
    const WaveWorksLocalWavesConfig& localConfig) {
    GFSDK_WaveWorks_Local_Waves_Simulation_Settings settings{};
    settings.simulation_domain_grid_size = localConfig.gridSize;
    settings.simulation_domain_center = gfsdk_make_float2(
        localConfig.domainCenter.x,
        localConfig.domainCenter.z);
    settings.simulation_domain_worldspace_size = localConfig.domainSizeMeters;
    settings.simulation_api = simulationConfig.useComputeApi
        ? GFSDK_WaveWorks_Simulation_API_Compute
        : GFSDK_WaveWorks_Simulation_API_CPU;
    settings.enable_CPU_driven_displacement_calculation =
        localConfig.enableCpuDisplacementReadback;
    settings.enable_GPU_driven_displacement_calculation = localConfig.enableGpuDisplacement;
    settings.CPU_simulation_threading_model =
        GFSDK_WaveWorks_Simulation_CPU_Threading_Model_Automatic;
    settings.num_GPUs = static_cast<int32_t>(simulationConfig.gpuCount);
    settings.enable_GPU_timers = simulationConfig.enableGpuTimers;
    settings.enable_CPU_timers = simulationConfig.enableCpuTimers;
    return settings;
}

GFSDK_WaveWorks_Quadtree_Params MakeGFSDKQuadtreeParams(
    const WaveWorksQuadtreeConfig& config) {
    GFSDK_WaveWorks_Quadtree_Params params{};
    params.cell_count = config.cellCount;
    params.min_patch_length = config.minPatchLength;
    params.max_LOD_number = config.maxLodNumber;
    params.max_edge_length = config.maxEdgeLength;
    params.mean_sea_level = config.meanSeaLevel;
    params.generate_diamond_pattern = config.generateDiamondPattern;
    params.geomorphing_degree = config.geomorphingDegree;
    return params;
}
#endif

} // namespace BoatPhysics
