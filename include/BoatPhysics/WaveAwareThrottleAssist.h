#pragma once

#include "BoatPhysics/BoatHydroController.h"

namespace BoatPhysics {

struct WaveAwareThrottleAssistParams {
    float unloadingScale = 0.82f;
    float airborneScale = 0.58f;
    float touchdownScale = 0.76f;
    float progressiveWettingScale = 0.90f;
    float propellerRehookScale = 1.0f;
    float crestAnticipationStrength = 0.16f;
    float minimumAheadThrottle = 0.18f;
    float cutResponse = 10.0f;
    float recoveryResponse = 4.5f;
};

struct WaveAwareThrottleAssistState {
    bool enabled = false;
    float commandedThrottle = 0.0f;
    float targetThrottle = 0.0f;
    float assistedThrottle = 0.0f;
    float intervention = 0.0f;
};

// Optional throttleman layer. It only reshapes positive user throttle and is
// disabled by the caller for fully manual control; reverse is never modified.
class WaveAwareThrottleAssist {
public:
    explicit WaveAwareThrottleAssist(
        const WaveAwareThrottleAssistParams& params = WaveAwareThrottleAssistParams());

    void SetParams(const WaveAwareThrottleAssistParams& params) { params_ = params; }
    const WaveAwareThrottleAssistParams& GetParams() const { return params_; }
    void Reset(float throttle = 0.0f);

    float Update(
        float commandedThrottle,
        const HydroDebugState& hydro,
        float fixedDt,
        bool enabled);

    const WaveAwareThrottleAssistState& GetState() const { return state_; }

private:
    WaveAwareThrottleAssistParams params_;
    WaveAwareThrottleAssistState state_;
};

} // namespace BoatPhysics
