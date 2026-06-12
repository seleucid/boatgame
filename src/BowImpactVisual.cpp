#include "BoatPhysics/BowImpactVisual.h"

#include <algorithm>

namespace BoatPhysics {

BowImpactVisualCue ComputeBowImpactVisualCue(
    const RigidBodyState& body,
    const HydroDebugState& hydro,
    const BoatHydroParams& params,
    float hullLength) {
    BowImpactVisualCue cue;

    const Vec3 hullForward =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 hullRight =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Right()), Vec3::Up()), Vec3::Right());
    const Vec3 throughWater =
        NormalizeOr(ProjectOnPlane(hydro.horizontalThroughWaterVelocity, Vec3::Up()), hullForward);
    const float speed = std::max(hydro.speedThroughWater, hydro.speed);
    const float cleanHullLength = std::max(hullLength, 0.1f);

    cue.originWorld =
        body.position +
        body.orientation.Rotate(Vec3(0.0f, params.bowFlareProbeHeight, cleanHullLength * 0.48f));
    cue.directionWorld = NormalizeOr(throughWater * 0.72f + hullForward * 0.28f, hullForward);
    cue.rightWorld = hullRight;
    cue.plumeWidth = Clamp(params.beam * 0.48f, 0.55f, 2.2f);
    cue.foamRadius = 0.12f;
    cue.foamStretch = 1.0f;

    const float weight = body.mass > 0.0f
        ? body.mass * std::max(params.gravity, 0.1f)
        : std::max(params.gravity, 0.1f);
    const float bowImpactToWeight = Length(hydro.bowImpactForce) / std::max(weight, 1.0f);
    const float bowFlareToWeight = Length(hydro.bowFlareForce) / std::max(weight, 1.0f);
    const float bowSteeringToWeight = Length(hydro.bowSteeringForce) / std::max(weight, 1.0f);
    const float speedBlend = SmoothStep(4.0f, 16.0f, speed);
    const float impactBlend = Saturate(
        hydro.bowImpactEngagement * 0.95f +
        hydro.bowFlareImmersion * 0.45f +
        hydro.bowSteeringEngagement * 0.24f +
        bowImpactToWeight * 2.35f +
        bowFlareToWeight * 1.35f +
        bowSteeringToWeight * 0.65f);

    cue.intensity = Saturate(speedBlend * impactBlend);
    cue.surfaceFoamIntensity = Saturate(cue.intensity * (0.55f + hydro.bowFlareImmersion * 0.35f));
    cue.airborneSprayIntensity = Saturate(cue.intensity * (0.35f + hydro.bowImpactEngagement * 0.55f));
    cue.foamRadius = 0.12f + cue.surfaceFoamIntensity * 0.42f;
    cue.foamStretch = 1.15f + cue.intensity * 2.20f + speedBlend * 1.25f;

    if (cue.intensity <= 0.025f || !IsFinite(cue.originWorld)) {
        cue.intensity = 0.0f;
        cue.surfaceFoamIntensity = 0.0f;
        cue.airborneSprayIntensity = 0.0f;
    }

    return cue;
}

} // namespace BoatPhysics
