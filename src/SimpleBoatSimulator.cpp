#include "BoatPhysics/SimpleBoatSimulator.h"

#include <cmath>

namespace BoatPhysics {
namespace {

Vec3 SafeInertiaDivide(const Vec3& torqueLocal, const Vec3& inertiaLocal) {
    return Vec3(
        inertiaLocal.x > 1.0e-4f ? torqueLocal.x / inertiaLocal.x : 0.0f,
        inertiaLocal.y > 1.0e-4f ? torqueLocal.y / inertiaLocal.y : 0.0f,
        inertiaLocal.z > 1.0e-4f ? torqueLocal.z / inertiaLocal.z : 0.0f);
}

Quat IntegrateOrientation(const Quat& orientation, const Vec3& angularVelocityWorld, float dt) {
    const Quat omega(0.0f, angularVelocityWorld.x, angularVelocityWorld.y, angularVelocityWorld.z);
    const Quat qDot = (omega * orientation) * 0.5f;
    return (orientation + qDot * dt).Normalized();
}

} // namespace

SimpleBoatSimulator::SimpleBoatSimulator(const SimpleBoatSimulatorConfig& config)
    : config_(config) {
    state_.mass = config.mass;
    state_.centerOfMassLocal = config.centerOfMassLocal;
}

void SimpleBoatSimulator::Reset(const RigidBodyState& state) {
    state_ = state;
    state_.mass = config_.mass;
    state_.centerOfMassLocal = config_.centerOfMassLocal;
}

ForceTorque SimpleBoatSimulator::Step(
    BoatHydroController& controller,
    const BoatInput& input,
    float fixedDt,
    const IWaterSurface& water) {
    const float dt = fixedDt > 1.0e-5f ? fixedDt : 1.0f / 60.0f;
    const float mass = std::max(config_.mass, 1.0f);

    ForceTorque hydro = controller.ComputeForces(state_, input, dt, water);
    Vec3 totalForce = hydro.force;
    if (config_.includeGravity) {
        totalForce += Vec3(0.0f, -controller.GetParams().gravity * mass, 0.0f);
    }

    if (config_.linearDamping > 0.0f) {
        totalForce += state_.linearVelocity * (-config_.linearDamping * mass);
    }

    const Vec3 oldComOffset = state_.orientation.Rotate(state_.centerOfMassLocal);
    Vec3 centerOfMassWorld = state_.position + oldComOffset;

    state_.linearVelocity += (totalForce / mass) * dt;
    centerOfMassWorld += state_.linearVelocity * dt;

    Vec3 torqueLocal = state_.orientation.Conjugate().Rotate(hydro.torque);
    Vec3 angularAccelerationWorld =
        state_.orientation.Rotate(SafeInertiaDivide(torqueLocal, config_.inertiaLocal));

    if (config_.angularDamping > 0.0f) {
        const HydroDebugState& debug = controller.GetLastDebugState();
        const BoatHydroParams& params = controller.GetParams();
        const float wetReferenceArea =
            std::max(params.beam * params.waterlineLength, 1.0f);
        const float wetAreaRatio = debug.submergedArea / wetReferenceArea;
        const float wetDampingScale = SmoothStep(
            std::max(config_.angularDampingStartWetAreaRatio, 0.0f),
            std::max(
                config_.angularDampingFullWetAreaRatio,
                config_.angularDampingStartWetAreaRatio + 1.0e-4f),
            wetAreaRatio);
        const float dampingScale =
            Clamp(config_.airborneAngularDampingScale, 0.0f, 1.0f) *
                (1.0f - wetDampingScale) +
            wetDampingScale;
        angularAccelerationWorld +=
            state_.angularVelocity * (-config_.angularDamping * dampingScale);
    }

    state_.angularVelocity += angularAccelerationWorld * dt;
    state_.orientation = IntegrateOrientation(state_.orientation, state_.angularVelocity, dt);

    const Vec3 newComOffset = state_.orientation.Rotate(state_.centerOfMassLocal);
    state_.position = centerOfMassWorld - newComOffset;

    return hydro;
}

} // namespace BoatPhysics
