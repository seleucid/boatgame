#include "BoatPhysics/WaveAwareThrottleAssist.h"

#include <algorithm>
#include <cmath>

namespace BoatPhysics {

WaveAwareThrottleAssist::WaveAwareThrottleAssist(
    const WaveAwareThrottleAssistParams& params)
    : params_(params) {}

void WaveAwareThrottleAssist::Reset(float throttle) {
    const float clean = Clamp(throttle, -1.0f, 1.0f);
    state_ = WaveAwareThrottleAssistState{};
    state_.commandedThrottle = clean;
    state_.targetThrottle = clean;
    state_.assistedThrottle = clean;
}

float WaveAwareThrottleAssist::Update(
    float commandedThrottle,
    const HydroDebugState& hydro,
    float fixedDt,
    bool enabled) {
    const float command = Clamp(commandedThrottle, -1.0f, 1.0f);
    state_.enabled = enabled;
    state_.commandedThrottle = command;

    if (!enabled || command <= 0.0f) {
        state_.targetThrottle = command;
        state_.assistedThrottle = command;
        state_.intervention = 0.0f;
        return command;
    }

    float phaseScale = 1.0f;
    switch (hydro.ridePhase) {
    case HydroRidePhase::Unloading:
        phaseScale = params_.unloadingScale;
        break;
    case HydroRidePhase::Airborne:
        phaseScale = params_.airborneScale;
        break;
    case HydroRidePhase::Touchdown:
        phaseScale = params_.touchdownScale;
        break;
    case HydroRidePhase::ProgressiveWetting:
        phaseScale = params_.progressiveWettingScale;
        break;
    case HydroRidePhase::PropellerRehook:
        phaseScale = params_.propellerRehookScale;
        break;
    default:
        phaseScale = 1.0f;
        break;
    }

    // A rising encounter face precedes unloading. This is feed-forward from the
    // sampled world-space wave footprint, not a pitch torque or boat-relative
    // wave animation.
    const float crestAnticipation =
        SmoothStep(0.04f, 0.20f, hydro.waveClimbSlope) *
        SmoothStep(0.65f, 1.25f, hydro.lengthFroude);
    phaseScale *=
        1.0f - crestAnticipation * Clamp(params_.crestAnticipationStrength, 0.0f, 0.65f);

    const float minimum = std::min(
        std::max(params_.minimumAheadThrottle, 0.0f),
        command);
    const float target = Clamp(command * phaseScale, minimum, command);
    const float response = target < state_.assistedThrottle
        ? std::max(params_.cutResponse, 0.0f)
        : std::max(params_.recoveryResponse, 0.0f);
    const float dt = std::max(fixedDt, 0.0f);
    const float blend = response > 0.0f
        ? 1.0f - std::exp(-response * dt)
        : 1.0f;
    state_.targetThrottle = target;
    state_.assistedThrottle +=
        (target - state_.assistedThrottle) * Saturate(blend);
    state_.assistedThrottle = Clamp(state_.assistedThrottle, minimum, command);
    state_.intervention = std::max(command - state_.assistedThrottle, 0.0f);
    return state_.assistedThrottle;
}

} // namespace BoatPhysics
