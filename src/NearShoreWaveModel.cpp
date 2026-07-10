#include "BoatPhysics/NearShoreWaveModel.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace BoatPhysics {
namespace {

constexpr float kTwoPi = 2.0f * Pi;

float SafeSinh(float value) {
    return std::sinh(Clamp(value, -20.0f, 20.0f));
}

float SafeCosh(float value) {
    return std::cosh(Clamp(value, -20.0f, 20.0f));
}

NearShoreWaveProfile SanitizeProfile(const NearShoreWaveProfile& input) {
    NearShoreWaveProfile profile = input;
    profile.gravity = std::max(profile.gravity, 0.01f);
    profile.significantWaveHeight = std::max(profile.significantWaveHeight, 0.0f);
    profile.peakPeriodSeconds = std::max(profile.peakPeriodSeconds, 0.25f);
    profile.offshoreDepthMeters = std::max(profile.offshoreDepthMeters, 0.10f);
    profile.offshoreDirection = NormalizeOr(
        ProjectOnPlane(profile.offshoreDirection, Vec3::Up()),
        Vec3::Forward());
    profile.breakerIndex = Clamp(profile.breakerIndex, 0.40f, 1.20f);
    profile.stableWaveHeightDepthRatio = Clamp(
        profile.stableWaveHeightDepthRatio,
        0.10f,
        profile.breakerIndex);
    profile.breakingDecayCoefficient = std::max(profile.breakingDecayCoefficient, 0.0f);
    profile.whitewaterDecaySeconds = std::max(profile.whitewaterDecaySeconds, 0.10f);
    profile.minimumWetDepthMeters = std::max(profile.minimumWetDepthMeters, 0.005f);
    profile.fullWetDepthMeters = std::max(
        profile.fullWetDepthMeters,
        profile.minimumWetDepthMeters + 0.01f);
    profile.landFadeEndMeters = std::max(
        profile.landFadeEndMeters,
        profile.landFadeStartMeters + 0.01f);
    profile.foreshoreSlope = Clamp(profile.foreshoreSlope, 0.001f, 0.50f);
    profile.maximumSetupMeters = std::max(profile.maximumSetupMeters, 0.0f);
    return profile;
}

float RadiationStressOverRhoG(const NearShoreWaveState& state) {
    if (state.waveHeight <= 0.0f || state.phaseSpeed <= 0.0f) {
        return 0.0f;
    }
    const float n = Clamp(state.groupSpeed / state.phaseSpeed, 0.50f, 1.0f);
    return state.waveHeight * state.waveHeight * (2.0f * n - 0.5f) * 0.125f;
}

NearShoreWaveState MixState(
    const NearShoreWaveState& a,
    const NearShoreWaveState& b,
    float t) {
    NearShoreWaveState result;
    const auto mix = [t](float x, float y) { return x + (y - x) * t; };
    result.signedShoreDistanceMeters = mix(a.signedShoreDistanceMeters, b.signedShoreDistanceMeters);
    result.stillWaterDepthMeters = mix(a.stillWaterDepthMeters, b.stillWaterDepthMeters);
    result.waveNumber = mix(a.waveNumber, b.waveNumber);
    result.phaseSpeed = mix(a.phaseSpeed, b.phaseSpeed);
    result.groupSpeed = mix(a.groupSpeed, b.groupSpeed);
    result.waveHeight = mix(a.waveHeight, b.waveHeight);
    result.maximumWaveHeight = mix(a.maximumWaveHeight, b.maximumWaveHeight);
    result.phaseRadians = mix(a.phaseRadians, b.phaseRadians);
    result.setupMeters = mix(a.setupMeters, b.setupMeters);
    result.breaking = mix(a.breaking, b.breaking);
    result.dissipation = mix(a.dissipation, b.dissipation);
    result.whitewater = mix(a.whitewater, b.whitewater);
    result.direction = NormalizeOr(a.direction * (1.0f - t) + b.direction * t, a.direction);
    return result;
}

} // namespace

float NearShoreWaveModel::SolveWaveNumber(
    float angularFrequency,
    float depthMeters,
    float gravity) {
    const float omega = std::max(angularFrequency, 0.0f);
    const float depth = std::max(depthMeters, 0.001f);
    const float g = std::max(gravity, 0.01f);
    if (omega <= 0.0f) {
        return 0.0f;
    }

    // Newton solve of omega^2 = g k tanh(k h). The initial guess blends the
    // deep- and shallow-water limits and converges quickly over surf depths.
    const float deepGuess = omega * omega / g;
    const float shallowGuess = omega / std::sqrt(g * depth);
    float k = std::max(deepGuess, shallowGuess);
    for (int i = 0; i < 12; ++i) {
        const float kh = k * depth;
        const float tanhKh = std::tanh(kh);
        const float sechSquared = 1.0f - tanhKh * tanhKh;
        const float f = g * k * tanhKh - omega * omega;
        const float derivative = g * (tanhKh + kh * sechSquared);
        if (std::abs(derivative) <= 1.0e-8f) {
            break;
        }
        const float next = k - f / derivative;
        k = std::max(std::isfinite(next) ? next : k, 1.0e-6f);
    }
    return k;
}

float NearShoreWaveModel::PhaseSpeed(float angularFrequency, float waveNumber) {
    return waveNumber > 1.0e-6f ? angularFrequency / waveNumber : 0.0f;
}

float NearShoreWaveModel::GroupSpeed(
    float angularFrequency,
    float waveNumber,
    float depthMeters) {
    const float c = PhaseSpeed(angularFrequency, waveNumber);
    if (c <= 0.0f) {
        return 0.0f;
    }
    const float kh = waveNumber * std::max(depthMeters, 0.001f);
    const float sinh2Kh = SafeSinh(2.0f * kh);
    const float n = 0.5f * (1.0f + (std::abs(sinh2Kh) > 1.0e-6f ? 2.0f * kh / sinh2Kh : 1.0f));
    return c * Clamp(n, 0.5f, 1.0f);
}

float NearShoreWaveModel::MicheMaximumWaveHeight(float waveNumber, float depthMeters) {
    if (waveNumber <= 1.0e-6f || depthMeters <= 0.0f) {
        return 0.0f;
    }
    const float wavelength = kTwoPi / waveNumber;
    return 0.142f * wavelength * std::tanh(waveNumber * depthMeters);
}

void NearShoreWaveModel::Clear() {
    states_.clear();
    angularFrequency_ = 0.0f;
    offshoreWaveNumber_ = 0.0f;
    offshorePhaseSpeed_ = 0.0f;
    minimumShoreDistance_ = 0.0f;
    maximumShoreDistance_ = 0.0f;
}

void NearShoreWaveModel::Build(
    const NearShoreWaveProfile& inputProfile,
    const std::vector<NearShoreCrossShorePoint>& inputPoints) {
    Clear();
    profile_ = SanitizeProfile(inputProfile);
    angularFrequency_ = kTwoPi / profile_.peakPeriodSeconds;
    offshoreWaveNumber_ = SolveWaveNumber(
        angularFrequency_,
        profile_.offshoreDepthMeters,
        profile_.gravity);
    offshorePhaseSpeed_ = PhaseSpeed(angularFrequency_, offshoreWaveNumber_);
    const float offshoreGroupSpeed = GroupSpeed(
        angularFrequency_,
        offshoreWaveNumber_,
        profile_.offshoreDepthMeters);

    std::vector<NearShoreCrossShorePoint> points;
    points.reserve(inputPoints.size());
    for (NearShoreCrossShorePoint point : inputPoints) {
        if (!std::isfinite(point.signedShoreDistanceMeters) ||
            !std::isfinite(point.stillWaterDepthMeters)) {
            continue;
        }
        point.stillWaterDepthMeters = std::max(point.stillWaterDepthMeters, 0.001f);
        points.push_back(point);
    }
    std::sort(
        points.begin(),
        points.end(),
        [](const NearShoreCrossShorePoint& a, const NearShoreCrossShorePoint& b) {
            return a.signedShoreDistanceMeters < b.signedShoreDistanceMeters;
        });
    points.erase(
        std::unique(
            points.begin(),
            points.end(),
            [](const NearShoreCrossShorePoint& a, const NearShoreCrossShorePoint& b) {
                return std::abs(a.signedShoreDistanceMeters - b.signedShoreDistanceMeters) < 1.0e-4f;
            }),
        points.end());
    if (points.size() < 2 || profile_.significantWaveHeight <= 0.0f || offshoreGroupSpeed <= 0.0f) {
        return;
    }

    minimumShoreDistance_ = points.front().signedShoreDistanceMeters;
    maximumShoreDistance_ = points.back().signedShoreDistanceMeters;
    states_.reserve(points.size());

    // Density and g/8 cancel from every flux ratio, so reduced energy flux is
    // H^2 Cg. Before breaking it is conserved; after incipient breaking the
    // Dally-style bore term relaxes it toward the stable H = Gamma*h flux.
    const float offshoreFlux =
        profile_.significantWaveHeight * profile_.significantWaveHeight * offshoreGroupSpeed;
    float energyFlux = offshoreFlux;
    float phase = profile_.phaseOffsetRadians;
    float setup = 0.0f;
    float whitewater = 0.0f;
    bool hasBroken = false;
    NearShoreWaveState previous;

    for (std::size_t i = 0; i < points.size(); ++i) {
        const NearShoreCrossShorePoint& point = points[i];
        NearShoreWaveState state;
        state.signedShoreDistanceMeters = point.signedShoreDistanceMeters;
        state.stillWaterDepthMeters = point.stillWaterDepthMeters;
        state.waveNumber = SolveWaveNumber(
            angularFrequency_,
            state.stillWaterDepthMeters,
            profile_.gravity);
        state.phaseSpeed = PhaseSpeed(angularFrequency_, state.waveNumber);
        state.groupSpeed = GroupSpeed(
            angularFrequency_,
            state.waveNumber,
            state.stillWaterDepthMeters);
        state.direction = profile_.offshoreDirection;

        float stepMeters = 0.0f;
        if (i > 0) {
            stepMeters = std::max(
                state.signedShoreDistanceMeters - previous.signedShoreDistanceMeters,
                0.0f);
            phase += 0.5f * (previous.waveNumber + state.waveNumber) * stepMeters;
        }
        state.phaseRadians = phase;

        const float incomingFlux = energyFlux;
        const float preBreakingHeight = std::sqrt(
            std::max(incomingFlux / std::max(state.groupSpeed, 1.0e-5f), 0.0f));
        const float depthLimit = profile_.breakerIndex * state.stillWaterDepthMeters;
        const float steepnessLimit = MicheMaximumWaveHeight(
            state.waveNumber,
            state.stillWaterDepthMeters);
        state.maximumWaveHeight = std::max(
            std::min(depthLimit, steepnessLimit),
            0.0f);
        const float onset = SmoothStep(
            0.92f,
            1.04f,
            preBreakingHeight / std::max(state.maximumWaveHeight, 1.0e-4f));
        hasBroken = hasBroken || onset > 0.0f;

        if (hasBroken && i > 0) {
            const float stableHeight =
                profile_.stableWaveHeightDepthRatio * state.stillWaterDepthMeters;
            const float stableFlux = stableHeight * stableHeight * state.groupSpeed;
            if (energyFlux > stableFlux) {
                const float decay = std::exp(
                    -profile_.breakingDecayCoefficient * stepMeters /
                    std::max(state.stillWaterDepthMeters, 0.05f));
                energyFlux = stableFlux + (energyFlux - stableFlux) * decay;
            }
        }

        const float maximumFlux =
            state.maximumWaveHeight * state.maximumWaveHeight * state.groupSpeed;
        if (energyFlux > maximumFlux) {
            energyFlux = maximumFlux;
        }
        state.waveHeight = std::sqrt(
            std::max(energyFlux / std::max(state.groupSpeed, 1.0e-5f), 0.0f));

        const float lostFlux = std::max(incomingFlux - energyFlux, 0.0f);
        const float lossPerMeter = lostFlux /
            std::max(offshoreFlux * std::max(stepMeters, 0.25f), 1.0e-6f);
        state.dissipation = Saturate(1.0f - std::exp(-lossPerMeter * 22.0f));
        const float heightLimitActivity = SmoothStep(
            0.72f,
            1.0f,
            state.waveHeight / std::max(state.maximumWaveHeight, 1.0e-4f));
        state.breaking = Saturate(std::max(onset, state.dissipation) * heightLimitActivity);

        if (i > 0) {
            const float advectionTime = stepMeters / std::max(state.phaseSpeed, 0.20f);
            whitewater *= std::exp(-advectionTime / profile_.whitewaterDecaySeconds);
        }
        whitewater = std::max(whitewater, Saturate(state.breaking * 0.90f + state.dissipation * 0.75f));
        state.whitewater = whitewater;

        if (i > 0) {
            const float previousStress = RadiationStressOverRhoG(previous);
            const float currentStress = RadiationStressOverRhoG(state);
            const float meanDepth = std::max(
                0.5f * (previous.stillWaterDepthMeters + state.stillWaterDepthMeters),
                0.05f);
            // d(eta)/dx = -(rho*g*h)^-1 dSxx/dx, integrated over this step.
            setup += Clamp(-(currentStress - previousStress) / meanDepth, -0.05f, 0.08f);
            setup = Clamp(setup, -profile_.maximumSetupMeters * 0.35f, profile_.maximumSetupMeters);
        }
        state.setupMeters = setup;

        states_.push_back(state);
        previous = state;
    }
}

NearShoreWaveState NearShoreWaveModel::Interpolate(float signedShoreDistanceMeters) const {
    if (states_.empty()) {
        return NearShoreWaveState{};
    }
    if (signedShoreDistanceMeters <= states_.front().signedShoreDistanceMeters) {
        return states_.front();
    }
    if (signedShoreDistanceMeters >= states_.back().signedShoreDistanceMeters) {
        return states_.back();
    }

    const auto upper = std::lower_bound(
        states_.begin(),
        states_.end(),
        signedShoreDistanceMeters,
        [](const NearShoreWaveState& state, float distance) {
            return state.signedShoreDistanceMeters < distance;
        });
    const auto lower = upper - 1;
    const float span = std::max(
        upper->signedShoreDistanceMeters - lower->signedShoreDistanceMeters,
        1.0e-5f);
    const float t = Saturate(
        (signedShoreDistanceMeters - lower->signedShoreDistanceMeters) / span);
    return MixState(*lower, *upper, t);
}

NearShoreWaveState NearShoreWaveModel::Evaluate(
    const Vec3& worldPosition,
    const NearShoreBathymetrySample& bathymetry) const {
    if (!IsValid() || !bathymetry.valid) {
        return NearShoreWaveState{};
    }

    NearShoreWaveState state = Interpolate(bathymetry.signedShoreDistanceMeters);
    const float localDepth = std::max(bathymetry.stillWaterDepthMeters, 0.001f);
    const float tableGroupSpeed = std::max(state.groupSpeed, 1.0e-4f);
    state.stillWaterDepthMeters = localDepth;
    state.waveNumber = SolveWaveNumber(angularFrequency_, localDepth, profile_.gravity);
    state.phaseSpeed = PhaseSpeed(angularFrequency_, state.waveNumber);
    state.groupSpeed = GroupSpeed(angularFrequency_, state.waveNumber, localDepth);

    const Vec3 shoreward = NormalizeOr(
        ProjectOnPlane(bathymetry.shorewardNormal, Vec3::Up()),
        Vec3::Forward());
    const Vec3 tangent(-shoreward.z, 0.0f, shoreward.x);
    const float incidentCos = Dot(profile_.offshoreDirection, shoreward);
    const float incidentSin = Dot(profile_.offshoreDirection, tangent);
    const float exposure = SmoothStep(-0.12f, 0.36f, incidentCos);
    const float localSin = Clamp(
        incidentSin * state.phaseSpeed / std::max(offshorePhaseSpeed_, 1.0e-4f),
        -0.96f,
        0.96f);
    const float localCos = std::sqrt(std::max(1.0f - localSin * localSin, 0.0f));
    state.direction = NormalizeOr(
        shoreward * localCos + tangent * localSin,
        shoreward);

    // Snell refraction plus a small lee-side diffraction floor. This preserves
    // windward/lee contrast without making an island's sheltered side glass-flat.
    const float refractionScale = std::sqrt(
        Clamp(std::max(incidentCos, 0.08f) / std::max(localCos, 0.08f), 0.18f, 1.45f));
    // A single local ray cannot solve diffraction around an island. Retain a
    // broad directional-spreading floor so sheltered coasts receive refracted
    // swell instead of an unphysical hard shadow.
    const float exposureScale = 0.42f + 0.58f * exposure;
    const float localShoalingScale = std::sqrt(tableGroupSpeed / std::max(state.groupSpeed, 1.0e-4f));
    state.maximumWaveHeight = std::min(
        profile_.breakerIndex * localDepth,
        MicheMaximumWaveHeight(state.waveNumber, localDepth));
    state.waveHeight = std::min(
        state.waveHeight * localShoalingScale * refractionScale * exposureScale,
        state.maximumWaveHeight);
    state.breaking *= SmoothStep(0.45f, 1.0f, exposureScale);
    state.dissipation *= SmoothStep(0.32f, 1.0f, exposureScale);
    state.whitewater *= 0.50f + 0.50f * exposure;

    // In the inner surf zone refraction makes crests nearly parallel to local
    // depth contours. Keep phase on the smooth SDF-integrated travel field;
    // projecting every curved-coast vertex back along its own normal creates
    // ray-crossing chevrons. A very low-frequency stationary warp prevents
    // mechanically perfect rings without coupling phase to the boat/camera.
    const float phaseWarp =
        std::sin(worldPosition.x * 0.0065f + worldPosition.z * 0.0038f) * 0.16f +
        std::sin(worldPosition.x * -0.0120f + worldPosition.z * 0.0085f + 1.7f) * 0.07f;
    state.phaseRadians += phaseWarp;
    return state;
}

NearShoreSurfaceSample NearShoreWaveModel::SampleSurface(
    const Vec3& worldPosition,
    float meanWaterHeight,
    float timeSeconds,
    const NearShoreBathymetrySample& bathymetry) const {
    NearShoreSurfaceSample sample;
    if (!IsValid() || !bathymetry.valid) {
        return sample;
    }

    sample.wave = Evaluate(worldPosition, bathymetry);
    const float depth = bathymetry.stillWaterDepthMeters;
    const float offshoreFadeWidth = std::max(
        (maximumShoreDistance_ - minimumShoreDistance_) * 0.12f,
        3.0f);
    const float wetMask = SmoothStep(
        profile_.minimumWetDepthMeters,
        profile_.fullWetDepthMeters,
        depth);
    const float offshoreMask = SmoothStep(
        minimumShoreDistance_,
        minimumShoreDistance_ + offshoreFadeWidth,
        bathymetry.signedShoreDistanceMeters);
    const float landMask = 1.0f - SmoothStep(
        profile_.landFadeStartMeters,
        profile_.landFadeEndMeters,
        bathymetry.signedShoreDistanceMeters);
    sample.blend = Saturate(wetMask * offshoreMask * landMask);
    if (sample.blend <= 1.0e-5f || sample.wave.waveNumber <= 0.0f) {
        return sample;
    }

    const float theta = sample.wave.phaseRadians - angularFrequency_ * timeSeconds;
    const float s = std::sin(theta);
    const float c = std::cos(theta);
    const float groupTheta =
        theta * 0.27f +
        std::sin(worldPosition.x * 0.009f + worldPosition.z * 0.004f) * 0.85f;
    const float groupEnvelope =
        0.08f + 0.92f * SmoothStep(-0.10f, 0.62f, std::sin(groupTheta));
    const float amplitude = sample.wave.waveHeight * 0.5f * std::sqrt(groupEnvelope);
    const float shallowNonlinearity = 1.0f - SmoothStep(
        0.10f,
        1.10f,
        sample.wave.waveNumber * depth);
    const float secondHarmonic = std::min(
        amplitude * (0.06f + shallowNonlinearity * 0.20f),
        amplitude * 0.28f);
    const float sin2 = std::sin(2.0f * theta);
    const float cos2 = std::cos(2.0f * theta);
    sample.heightDelta =
        sample.wave.setupMeters +
        amplitude * s -
        secondHarmonic * cos2;
    const float phaseSlope =
        (amplitude * c + 2.0f * secondHarmonic * sin2) *
        sample.wave.waveNumber;
    sample.dhdx = phaseSlope * sample.wave.direction.x;
    sample.dhdz = phaseSlope * sample.wave.direction.z;

    const float relativeZ = Clamp(worldPosition.y - meanWaterHeight, -depth, 0.0f);
    const float kh = sample.wave.waveNumber * depth;
    const float denominator = std::max(SafeSinh(kh), 1.0e-4f);
    const float heightFromBed = sample.wave.waveNumber * (relativeZ + depth);
    const float horizontalShape = SafeCosh(heightFromBed) / denominator;
    const float verticalShape = SafeSinh(heightFromBed) / denominator;
    const float orbitalScale = amplitude * angularFrequency_;
    const float horizontalVelocity = Clamp(
        orbitalScale * horizontalShape * c,
        -sample.wave.phaseSpeed * 1.5f,
        sample.wave.phaseSpeed * 1.5f);
    sample.orbitalVelocity = sample.wave.direction * horizontalVelocity;
    sample.orbitalVelocity.y = Clamp(
        orbitalScale * verticalShape * s,
        -sample.wave.phaseSpeed,
        sample.wave.phaseSpeed);

    const float crestGate = SmoothStep(0.10f, 0.92f, s);
    const float surfaceAeration = Saturate(
        sample.wave.breaking * groupEnvelope * (0.35f + 0.65f * crestGate) +
        sample.wave.whitewater * (0.20f + 0.80f * groupEnvelope) *
            (0.12f + 0.38f * crestGate));
    const float depthBelowSurface = std::max(
        meanWaterHeight + sample.heightDelta - worldPosition.y,
        0.0f);
    sample.aeration = surfaceAeration * std::exp(-depthBelowSurface / 0.38f);
    sample.valid = true;
    return sample;
}

float NearShoreWaveModel::GetDeepWaterWavelengthMeters() const {
    return profile_.gravity * profile_.peakPeriodSeconds * profile_.peakPeriodSeconds / kTwoPi;
}

float NearShoreWaveModel::EstimateTwoPercentRunupMeters() const {
    // Stockdon et al. (2006), their all-beach R2 parameterization. This is used
    // as a bounded visual/coverage scale, not as a flooding prediction.
    const float h0 = std::max(profile_.significantWaveHeight, 0.0f);
    const float l0 = GetDeepWaterWavelengthMeters();
    const float beta = profile_.foreshoreSlope;
    const float rootH0L0 = std::sqrt(std::max(h0 * l0, 0.0f));
    const float setupTerm = 0.35f * beta * rootH0L0;
    const float swashTerm = 0.5f * std::sqrt(
        std::max(h0 * l0 * (0.563f * beta * beta + 0.004f), 0.0f));
    return 1.1f * (setupTerm + swashTerm);
}

float NearShoreWaveModel::EstimateHorizontalRunupMeters() const {
    return Clamp(
        EstimateTwoPercentRunupMeters() / std::max(profile_.foreshoreSlope, 0.001f),
        0.0f,
        55.0f);
}

} // namespace BoatPhysics
