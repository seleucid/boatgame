#include "BoatPhysics/PropWashVisual.h"

#include <algorithm>
#include <cmath>

namespace BoatPhysics {

PropWashVisualCue ComputePropWashVisualCue(
    const RigidBodyState& body,
    const HydroDebugState& hydro,
    const BoatHydroParams& params,
    float hullLength) {
    PropWashVisualCue cue;

    const Vec3 hullForward =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 hullRight =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Right()), Vec3::Up()), Vec3::Right());
    const Vec3 horizontalThrust = ProjectOnPlane(hydro.thrustForce, Vec3::Up());
    const float thrustMagnitude = Length(horizontalThrust);
    const float cleanHullLength = std::max(hullLength, 0.1f);

    cue.originWorld = IsFinite(hydro.propellerPositionWorld)
        ? hydro.propellerPositionWorld
        : body.position + body.orientation.Rotate(params.propellerLocalPosition);
    if (!IsFinite(cue.originWorld)) {
        cue.originWorld = body.position - hullForward * (cleanHullLength * 0.46f);
    }

    cue.directionWorld = thrustMagnitude > 1.0f
        ? -NormalizeOr(horizontalThrust, hullForward)
        : -hullForward;
    cue.directionWorld = NormalizeOr(ProjectOnPlane(cue.directionWorld, Vec3::Up()), -hullForward);
    cue.rightWorld = hullRight;
    cue.washSpeed = std::max(hydro.propellerWashSpeed, 0.0f);
    cue.driveCount = std::max<std::size_t>(hydro.propellerDriveCount, 1u);
    cue.driveCount = std::min<std::size_t>(cue.driveCount, 2u);
    cue.driveSeparation = cue.driveCount > 1
        ? std::max(hydro.propellerDriveSeparation, 0.0f)
        : 0.0f;
    cue.jetRadius = std::max(params.propellerWashRadius, params.propellerDiameter * 0.65f);

    const float weight = body.mass > 0.0f
        ? body.mass * std::max(params.gravity, 0.1f)
        : std::max(params.gravity, 0.1f);
    const float thrustToWeight = weight > 1.0e-3f ? thrustMagnitude / weight : 0.0f;
    const float washBlend = SmoothStep(1.5f, std::max(params.propellerWashMaxSpeed, 4.0f), cue.washSpeed);
    const float thrustBlend = SmoothStep(0.025f, 0.22f, thrustToWeight);
    const float submersionBlend = SmoothStep(0.05f, 0.92f, hydro.propellerSubmersion);
    const float ventilationBlend = SmoothStep(0.08f, 0.78f, hydro.propellerVentilation);
    const float cavitationRelief = 1.0f - Saturate(hydro.propellerCavitation) * 0.35f;

    cue.intensity = Saturate(
        washBlend *
            (0.28f + 0.72f * thrustBlend) *
            (0.38f + 0.62f * submersionBlend) *
            cavitationRelief +
        ventilationBlend * thrustBlend * 0.22f);
    cue.surfaceFoamIntensity =
        Saturate(cue.intensity * (0.60f + 0.40f * submersionBlend));
    cue.airborneSprayIntensity =
        Saturate(cue.intensity * (0.14f + 0.42f * ventilationBlend + 0.24f * SmoothStep(7.0f, 15.0f, cue.washSpeed)));
    cue.foamStretch =
        1.35f + cue.intensity * 2.60f + SmoothStep(4.0f, 16.0f, cue.washSpeed) * 1.40f;

    if (thrustMagnitude < 1.0f || cue.washSpeed <= 0.05f) {
        cue.intensity = 0.0f;
        cue.surfaceFoamIntensity = 0.0f;
        cue.airborneSprayIntensity = 0.0f;
    }

    return cue;
}

} // namespace BoatPhysics
