#pragma once

#include "BoatPhysics/BoatHydroController.h"

#include <cstddef>

namespace BoatPhysics {

struct PropWashVisualCue {
    Vec3 originWorld = Vec3::Zero();
    Vec3 directionWorld = Vec3::Forward();
    Vec3 rightWorld = Vec3::Right();
    float intensity = 0.0f;
    float surfaceFoamIntensity = 0.0f;
    float airborneSprayIntensity = 0.0f;
    float washSpeed = 0.0f;
    float jetRadius = 0.0f;
    float foamStretch = 1.0f;
    std::size_t driveCount = 0;
    float driveSeparation = 0.0f;
};

PropWashVisualCue ComputePropWashVisualCue(
    const RigidBodyState& body,
    const HydroDebugState& hydro,
    const BoatHydroParams& params,
    float hullLength);

} // namespace BoatPhysics
