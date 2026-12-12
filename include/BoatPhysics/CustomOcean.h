#pragma once

#include "BoatPhysics/BoatHydroController.h"
#include "BoatPhysics/BoatWaterVfx.h"
#include "BoatPhysics/NearShoreWaveModel.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace BoatPhysics {

enum class CustomOceanPreset {
    Still,
    Calm,
    MiamiModerate,
    Rough,
    DeepOcean,
};

enum class CustomOceanAppearance {
    OpenOcean,
    KeyWestSandFlats,
};

struct CustomOceanAppearanceProfile {
    CustomOceanAppearance appearance = CustomOceanAppearance::KeyWestSandFlats;
    Vec3 shallowSandColor = Vec3(0.86f, 0.80f, 0.56f);
    Vec3 shallowWaterColor = Vec3(0.14f, 0.84f, 0.80f);
    Vec3 deepWaterColor = Vec3(0.006f, 0.200f, 0.320f);
    Vec3 seagrassColor = Vec3(0.030f, 0.160f, 0.090f);
    float shallowDepthMeters = 1.2f;
    float deepDepthMeters = 5.5f;
    float clarityMeters = 8.0f;
    float seagrassCoverage = 0.22f;
    float sandbarScaleMeters = 115.0f;
    float seagrassPatchScaleMeters = 44.0f;
    float glintStrength = 1.35f;
};

struct CustomOceanProfile {
    int fftSize = 256;
    int physicsComponentCount = 28;
    std::uint32_t seed = 811u;

    float gravity = 9.80665f;
    float meanHeight = 0.0f;
    float windSpeed = 8.5f;
    Vec3 windDirection = Vec3(0.25f, 0.0f, 1.0f);
    Vec3 currentVelocity = Vec3::Zero();

    float significantWaveHeight = 0.90f;
    float amplitudeScale = 1.0f;
    float chopScale = 0.72f;
    float crestSharpness = 0.28f;
    float swellHeight = 0.0f;
    float swellWavelength = 55.0f;
    Vec3 swellDirection = Vec3::Forward();
    int swellComponentCount = 0;
    float swellDirectionalSpreadDegrees = 10.0f;
    float swellSteepness = 0.48f;
    float swellCrestSharpness = 0.10f;
    float whitecapSlopeStart = 0.34f;
    float whitecapSlopeFull = 0.82f;
    float whitecapHeightStart = 0.10f;
    float whitecapHeightFull = 0.48f;
    CustomOceanAppearanceProfile appearance;

    int wakeResolution = 512;
    float wakeDomainMeters = 180.0f;
    float wakeDisplacementDecaySeconds = 4.6f;
    float wakeFoamDecaySeconds = 5.8f;
    float wakeFlattenDecaySeconds = 3.2f;
    float wakeTurbulenceDecaySeconds = 1.8f;

    float nearLodDistance = 85.0f;
    float midLodDistance = 220.0f;
    float farLodDistance = 520.0f;
};

struct CustomOceanComponent {
    Vec3 direction = Vec3::Forward();
    float amplitude = 0.1f;
    float wavelength = 12.0f;
    float phase = 0.0f;
    float angularFrequency = 1.0f;
    float steepness = 0.5f;
    float crestSharpness = 0.1f;
};

struct CustomOceanWakeSample {
    float displacement = 0.0f;
    float foam = 0.0f;
    float flatten = 0.0f;
    float turbulence = 0.0f;
    float hullMask = 0.0f;
};

struct CustomOceanWakeSplat {
    Vec3 position = Vec3::Zero();
    Vec3 direction = Vec3::Forward();
    float radius = 1.0f;
    float stretch = 1.0f;
    float displacement = 0.0f;
    float foam = 0.0f;
    float flatten = 0.0f;
    float turbulence = 0.0f;
    float directionalTaper = 0.0f;
    float breakup = 0.0f;
    float foamEdgeBias = 0.0f;
    // direction points downstream; persistent wake deposits cannot extend
    // upstream of position. Contact spray can keep a symmetric footprint.
    bool trailingOnly = false;
};

struct CustomOceanStats {
    std::uint64_t sampleCount = 0;
    std::uint64_t ambientEvaluations = 0;
    std::uint64_t nearShoreSamples = 0;
    std::uint64_t wakeSamples = 0;
    std::uint32_t wakeSplatCount = 0;
    std::uint32_t droppedWakeSplatCount = 0;
    int wakeResolution = 0;
    float wakeDomainMeters = 0.0f;
    float maxWakeFoam = 0.0f;
    float maxWakeFlatten = 0.0f;
    float maxWakeDisplacement = 0.0f;
};

CustomOceanProfile MakeCustomOceanProfile(CustomOceanPreset preset);

class CustomOceanWakeBuffer {
public:
    void Configure(int resolution, float domainMeters);
    void Reset(const Vec3& center = Vec3::Zero());

    int GetResolution() const { return resolution_; }
    float GetDomainMeters() const { return domainMeters_; }
    float GetCellSizeMeters() const { return cellSizeMeters_; }
    const Vec3& GetCenter() const { return center_; }
    const std::vector<CustomOceanWakeSample>& GetCells() const { return cells_; }

    void Recenter(const Vec3& requestedCenter);
    void Advance(float fixedDt, const CustomOceanProfile& profile);
    void AddSplat(const CustomOceanWakeSplat& splat);
    void AddFoamSplat(const BoatWaterFoamSplat& splat);
    void AddDisturbance(const BoatWaterDisturbanceImpulse& impulse);
    void AddHullMask(const Vec3& center, const Vec3& direction, float length, float beam, float intensity = 1.0f);

    CustomOceanWakeSample Sample(const Vec3& worldPosition) const;
    void ResetFrameStats();
    void FillStats(CustomOceanStats& stats) const;

private:
    struct CellCoord {
        int x = 0;
        int z = 0;
    };

    std::size_t Index(int x, int z) const {
        return static_cast<std::size_t>(z * resolution_ + x);
    }

    bool WorldToGrid(const Vec3& worldPosition, float& gx, float& gz) const;
    CellCoord ClampCoord(int x, int z) const;

    int resolution_ = 0;
    float domainMeters_ = 0.0f;
    float cellSizeMeters_ = 1.0f;
    Vec3 center_ = Vec3::Zero();
    std::vector<CustomOceanWakeSample> cells_;
    std::vector<CustomOceanWakeSample> scratch_;
    std::uint32_t frameSplatCount_ = 0;
    std::uint32_t frameDroppedSplatCount_ = 0;
};

class CustomOceanSurface final : public IWaterSurface {
public:
    using NearShoreBathymetrySampler =
        std::function<NearShoreBathymetrySample(const Vec3&)>;

    CustomOceanSurface();
    explicit CustomOceanSurface(const CustomOceanProfile& profile);

    void SetProfile(const CustomOceanProfile& profile);
    const CustomOceanProfile& GetProfile() const { return profile_; }

    void SetTime(float timeSeconds) { timeSeconds_ = timeSeconds; }
    float GetTime() const { return timeSeconds_; }
    void AdvanceTime(float fixedDt) { timeSeconds_ += std::max(fixedDt, 0.0f); }

    CustomOceanWakeBuffer& WakeBuffer() { return wakeBuffer_; }
    const CustomOceanWakeBuffer& WakeBuffer() const { return wakeBuffer_; }
    const std::vector<CustomOceanComponent>& GetComponents() const { return components_; }

    void ConfigureNearShoreWaves(
        const NearShoreWaveProfile& profile,
        const std::vector<NearShoreCrossShorePoint>& crossShoreProfile,
        NearShoreBathymetrySampler bathymetrySampler);
    void ClearNearShoreWaves();
    const NearShoreWaveModel& GetNearShoreWaveModel() const { return nearShoreWaves_; }

    void ResetStats();
    CustomOceanStats GetStats() const;

    WaterSample Sample(const Vec3& worldPosition) const override;
    WaterSample SampleFiltered(const Vec3& worldPosition, float minWavelengthMeters) const override;

private:
    struct AmbientEval {
        float heightDelta = 0.0f;
        float dhdx = 0.0f;
        float dhdz = 0.0f;
        Vec3 velocity = Vec3::Zero();
        float whitecap = 0.0f;
    };

    void BuildSpectrum();
    AmbientEval EvaluateAmbient(const Vec3& worldPosition, float minWavelengthMeters = 0.0f) const;

    CustomOceanProfile profile_;
    float timeSeconds_ = 0.0f;
    std::vector<CustomOceanComponent> components_;
    CustomOceanWakeBuffer wakeBuffer_;
    NearShoreWaveModel nearShoreWaves_;
    NearShoreBathymetrySampler nearShoreBathymetrySampler_;
    mutable CustomOceanStats stats_;
};

} // namespace BoatPhysics
