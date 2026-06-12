#pragma once

#include "BoatPhysics/BoatHydroController.h"

namespace BoatPhysics {

struct BowImpactVisualCue {
    Vec3 originWorld = Vec3::Zero();
    Vec3 directionWorld = Vec3::Forward();
    Vec3 rightWorld = Vec3::Right();
    float intensity = 0.0f;
    float surfaceFoamIntensity = 0.0f;
    float airborneSprayIntensity = 0.0f;
    float plumeWidth = 0.0f;
    float foamRadius = 0.0f;
    float foamStretch = 1.0f;
};

BowImpactVisualCue ComputeBowImpactVisualCue(
    const RigidBodyState& body,
    const HydroDebugState& hydro,
    const BoatHydroParams& params,
    float hullLength);

} // namespace BoatPhysics
