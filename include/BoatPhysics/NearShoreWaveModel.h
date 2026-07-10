#pragma once

#include "BoatPhysics/Math.h"

#include <vector>

namespace BoatPhysics {

// A real-time near-shore transformation model for one representative swell band.
// Expensive cross-shore work is performed by Build(); Evaluate() and SampleSurface()
// are intended to be cheap enough for render vertices and hull water probes.
struct NearShoreWaveProfile {
    float gravity = 9.80665f;
    float significantWaveHeight = 0.95f;
    float peakPeriodSeconds = 5.6f;
    float offshoreDepthMeters = 18.0f;
    Vec3 offshoreDirection = Vec3(0.22f, 0.0f, 1.0f);

    // Common coastal-engineering defaults. The 0.78 incipient breaker index
    // and 0.40 stable bore ratio bracket the wave before and after dissipation.
    float breakerIndex = 0.78f;
    float stableWaveHeightDepthRatio = 0.40f;
    float breakingDecayCoefficient = 0.15f;
    float whitewaterDecaySeconds = 14.0f;

    float minimumWetDepthMeters = 0.06f;
    float fullWetDepthMeters = 0.28f;
    float landFadeStartMeters = 1.5f;
    float landFadeEndMeters = 6.0f;
    float foreshoreSlope = 0.0125f;
    float maximumSetupMeters = 0.65f;
    float phaseOffsetRadians = 0.0f;
};

struct NearShoreCrossShorePoint {
    // Negative is offshore, positive is inland. Points need not be uniformly
    // spaced; Build() sorts and de-duplicates them.
    float signedShoreDistanceMeters = 0.0f;
    float stillWaterDepthMeters = 0.0f;
};

struct NearShoreWaveState {
    float signedShoreDistanceMeters = 0.0f;
    float stillWaterDepthMeters = 0.0f;
    float waveNumber = 0.0f;
    float phaseSpeed = 0.0f;
    float groupSpeed = 0.0f;
    float waveHeight = 0.0f;
    float maximumWaveHeight = 0.0f;
    float phaseRadians = 0.0f;
    float setupMeters = 0.0f;
    float breaking = 0.0f;
    float dissipation = 0.0f;
    float whitewater = 0.0f;
    Vec3 direction = Vec3::Forward();
};

struct NearShoreBathymetrySample {
    bool valid = false;
    float stillWaterDepthMeters = 0.0f;
    float signedShoreDistanceMeters = -10000.0f;
    // Horizontal normal pointing from water toward land.
    Vec3 shorewardNormal = Vec3::Forward();
};

struct NearShoreSurfaceSample {
    bool valid = false;
    float blend = 0.0f;
    float heightDelta = 0.0f;
    float dhdx = 0.0f;
    float dhdz = 0.0f;
    Vec3 orbitalVelocity = Vec3::Zero();
    float aeration = 0.0f;
    NearShoreWaveState wave;
};

class NearShoreWaveModel {
public:
    void Build(
        const NearShoreWaveProfile& profile,
        const std::vector<NearShoreCrossShorePoint>& crossShoreProfile);
    void Clear();

    bool IsValid() const { return states_.size() >= 2; }
    const NearShoreWaveProfile& GetProfile() const { return profile_; }
    const std::vector<NearShoreWaveState>& GetStates() const { return states_; }

    NearShoreWaveState Evaluate(
        const Vec3& worldPosition,
        const NearShoreBathymetrySample& bathymetry) const;
    NearShoreSurfaceSample SampleSurface(
        const Vec3& worldPosition,
        float meanWaterHeight,
        float timeSeconds,
        const NearShoreBathymetrySample& bathymetry) const;

    float GetAngularFrequency() const { return angularFrequency_; }
    float GetDeepWaterWavelengthMeters() const;
    float EstimateTwoPercentRunupMeters() const;
    float EstimateHorizontalRunupMeters() const;

    static float SolveWaveNumber(float angularFrequency, float depthMeters, float gravity);
    static float PhaseSpeed(float angularFrequency, float waveNumber);
    static float GroupSpeed(float angularFrequency, float waveNumber, float depthMeters);
    static float MicheMaximumWaveHeight(float waveNumber, float depthMeters);

private:
    NearShoreWaveState Interpolate(float signedShoreDistanceMeters) const;

    NearShoreWaveProfile profile_;
    float angularFrequency_ = 0.0f;
    float offshoreWaveNumber_ = 0.0f;
    float offshorePhaseSpeed_ = 0.0f;
    float minimumShoreDistance_ = 0.0f;
    float maximumShoreDistance_ = 0.0f;
    std::vector<NearShoreWaveState> states_;
};

} // namespace BoatPhysics
