#pragma once

#include "BoatPhysics/BoatHydroController.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace BoatPhysics {

struct WaveComponent {
    Vec3 direction = Vec3::Forward(); // horizontal direction; y is ignored
    float amplitude = 0.25f;          // m
    float wavelength = 12.0f;         // m
    float phase = 0.0f;               // rad
    float steepness = 1.0f;           // 0..1 multiplier for normal/velocity contribution
    float crestSharpness = 0.0f;      // 0 linear, 1 bounded second-order Stokes-like crest shaping
};

struct WakePulse {
    Vec3 origin = Vec3::Zero();
    Vec3 direction = Vec3::Forward(); // horizontal propagation direction
    float amplitude = 0.08f;          // m
    float wavelength = 3.0f;          // m
    float phase = 0.0f;               // rad
    float age = 0.0f;                 // s
    float lifetime = 10.0f;           // s
    float halfWidth = 1.5f;           // m, gaussian lateral falloff
    float length = 35.0f;             // m, longitudinal envelope
    float steepness = 0.65f;
    float crestSharpness = 0.10f;
};

struct OpenWaterSampleStats {
    std::uint64_t sampleCount = 0;
    std::uint64_t waveHeightEvaluations = 0;
    std::uint64_t waveVelocityEvaluations = 0;
    std::uint64_t wakeEnvelopeTests = 0;
    std::uint64_t wakeHeightContributions = 0;
    std::uint64_t wakeVelocityContributions = 0;
};

class OpenWaterWaveSurface;

struct BoatWakeEmitter {
    float emitDistance = 1.35f;       // m traveled by stern between emitted wake pulse groups
    float minSpeed = 2.0f;            // m/s; avoids churning wakes while nearly stationary
    float minSubmergedArea = 0.5f;    // m^2; avoids emitting wakes while aired out
    Vec3 lastSternPosition = Vec3::Zero();
    bool hasLastSternPosition = false;

    void Reset();
    bool MaybeEmit(
        OpenWaterWaveSurface& water,
        const RigidBodyState& body,
        const HydroDebugState& hydro,
        float hullLength);
};

struct WindSeaPreset {
    float windSpeed = 9.0f;            // m/s, used for dominant wavelength estimate
    Vec3 windDirection = Vec3::Forward();
    float significantWaveHeight = 0.8f; // m, approximate crest-to-trough sea state
    int componentCount = 16;
    std::uint32_t seed = 1;
    float shortWaveFraction = 0.35f;
    float peakWavelengthScale = 1.15f; // fetch-limited peak wavelength ~= scale * U^2 / g
    float directionalSpreadDegrees = 55.0f;
    float spectralPeakEnhancement = 3.3f; // JONSWAP-like gamma; 1 is broad Pierson-Moskowitz
    float crestSharpness = 0.28f;      // second-order crest lift / trough flattening for wind sea
    float swellHeight = 0.0f;          // separate long-swell significant height, m
    float swellWavelength = 55.0f;     // m, longer period wave system crossing the wind sea
    Vec3 swellDirection = Vec3::Forward();
    int swellComponentCount = 3;
    float swellDirectionalSpreadDegrees = 12.0f;
    float swellSteepness = 0.55f;
    float swellCrestSharpness = 0.12f; // long swell should usually stay rounder than short chop
    float crestAerationSlopeStart = 0.18f; // aggregate surface slope where whitewater cue begins
    float crestAerationSlopeFull = 0.45f;
    float crestAerationHeightStart = 0.08f; // m above mean water where crest aeration begins
    float crestAerationHeightFull = 0.30f;
    float crestAerationScale = 0.65f;
    float aerationDepthScale = 0.70f; // m, exponential depth decay of aeration cue
};

enum class OpenWaterSeaStatePreset {
    Flat = 0,
    Calm = 1,
    Moderate = 2,
    Rough = 3,
};

WindSeaPreset MakeOpenWaterSeaPreset(
    OpenWaterSeaStatePreset seaState,
    const Vec3& windDirection = Vec3(0.25f, 0.0f, 1.0f),
    std::uint32_t seed = 0);

// Deterministic short, steep, directionally spread sea used to calibrate the
// repeated unload/re-entry cadence of a long offshore deep-V hull.
WindSeaPreset MakeApacheReferenceSeaPreset(
    const Vec3& dominantDirection = Vec3(0.12f, 0.0f, 1.0f),
    std::uint32_t seed = 4141);

class OpenWaterWaveSurface final : public IWaterSurface {
public:
    OpenWaterWaveSurface();
    explicit OpenWaterWaveSurface(float gravity);

    void SetTime(float timeSeconds) { timeSeconds_ = timeSeconds; }
    float GetTime() const { return timeSeconds_; }

    void SetGravity(float gravity) { gravity_ = gravity; }
    float GetGravity() const { return gravity_; }

    void SetMeanHeight(float height) { meanHeight_ = height; }
    float GetMeanHeight() const { return meanHeight_; }

    void SetCurrentVelocity(const Vec3& velocity) { currentVelocity_ = velocity; }
    const Vec3& GetCurrentVelocity() const { return currentVelocity_; }

    void SetWindVelocity(const Vec3& velocity) { windVelocity_ = velocity; }
    const Vec3& GetWindVelocity() const { return windVelocity_; }

    void ClearWaves();
    void AddWave(const WaveComponent& wave);
    void BuildWindSea(const WindSeaPreset& preset);

    const std::vector<WaveComponent>& GetWaves() const { return waves_; }

    void SetWakeCapacity(std::size_t capacity);
    std::size_t GetWakeCapacity() const { return maxWakePulses_; }
    void ClearWakes();
    void AdvanceWakes(float fixedDt);
    void AddWakePulse(const WakePulse& wake);
    void AddBoatWake(
        const Vec3& sternWorldPosition,
        const Vec3& forwardDirection,
        float speed,
        float submergedArea);
    const std::vector<WakePulse>& GetWakePulses() const { return wakePulses_; }
    std::size_t GetWakePulseCount() const { return wakePulses_.size(); }

    void SetSampleStatsEnabled(bool enabled) { sampleStatsEnabled_ = enabled; }
    bool GetSampleStatsEnabled() const { return sampleStatsEnabled_; }
    void ResetSampleStats();
    OpenWaterSampleStats GetSampleStats() const { return sampleStats_; }

    WaterSample Sample(const Vec3& worldPosition) const override;
    WaterSample SampleFiltered(const Vec3& worldPosition, float minWavelengthMeters) const override;

private:
    float gravity_ = 9.80665f;
    float meanHeight_ = 0.0f;
    float timeSeconds_ = 0.0f;
    Vec3 currentVelocity_ = Vec3::Zero();
    Vec3 windVelocity_ = Vec3::Zero();
    float crestAerationSlopeStart_ = 0.18f;
    float crestAerationSlopeFull_ = 0.45f;
    float crestAerationHeightStart_ = 0.08f;
    float crestAerationHeightFull_ = 0.30f;
    float crestAerationScale_ = 0.65f;
    float aerationDepthScale_ = 0.70f;
    std::size_t maxWakePulses_ = 192;
    std::vector<WaveComponent> waves_;
    std::vector<WakePulse> wakePulses_;
    mutable bool sampleStatsEnabled_ = false;
    mutable OpenWaterSampleStats sampleStats_;
};

} // namespace BoatPhysics
