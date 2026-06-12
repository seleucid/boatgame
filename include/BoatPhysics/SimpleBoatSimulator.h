#pragma once

#include "BoatPhysics/BoatHydroController.h"

namespace BoatPhysics {

struct SimpleBoatSimulatorConfig {
    float mass = 950.0f;
    Vec3 inertiaLocal = Vec3(700.0f, 1200.0f, 900.0f); // kg*m^2 around local X/Y/Z
    Vec3 centerOfMassLocal = Vec3(0.0f, -0.05f, -0.35f);
    float linearDamping = 0.0f;  // 1/s, keep near zero; hydrodynamics should do the work
    float angularDamping = 0.15f; // 1/s, only numerical damping for the tuning harness
    float airborneAngularDampingScale = 0.0f; // fraction retained with no water contact
    float angularDampingStartWetAreaRatio = 0.003f; // submerged area / beam*Lwl
    float angularDampingFullWetAreaRatio = 0.035f;
    bool includeGravity = true;
};

// A small deterministic rigid-body wrapper for tuning and tests. Production
// engines should use their own rigid-body solver and apply BoatHydroController's
// returned force/torque directly.
class SimpleBoatSimulator {
public:
    explicit SimpleBoatSimulator(const SimpleBoatSimulatorConfig& config = SimpleBoatSimulatorConfig());

    void Reset(const RigidBodyState& state);
    const RigidBodyState& GetState() const { return state_; }
    RigidBodyState& GetMutableState() { return state_; }

    ForceTorque Step(
        BoatHydroController& controller,
        const BoatInput& input,
        float fixedDt,
        const IWaterSurface& water);

private:
    SimpleBoatSimulatorConfig config_;
    RigidBodyState state_;
};

} // namespace BoatPhysics
