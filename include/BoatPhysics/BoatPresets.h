#pragma once

#include "BoatPhysics/BoatHullFactory.h"
#include "BoatPhysics/SimpleBoatSimulator.h"

namespace BoatPhysics {

struct BoatPreset {
    const char* displayName = "Boat";
    PlaningHullDimensions hullDimensions;
    BoatHydroParams hydroParams;
    SimpleBoatSimulatorConfig simulatorConfig;
    RigidBodyState initialState;
    Vec3 visualMeshLocalOffset = Vec3::Zero();
    float visualMeshPitchOffsetRadians = 0.0f;
};

using ReferenceSpeedboatPreset = BoatPreset;

// A tuned starter monohull speedboat. This is not a universal boat setup; it is
// a stable baseline for gameplay iteration and regression tests.
ReferenceSpeedboatPreset MakeReferenceSpeedboatPreset();

// A heavier semi-displacement utility motorboat. It should feel slower, carry
// more water inertia, and remain below the planing regime under normal throttle.
BoatPreset MakeReferenceDisplacementBoatPreset();

// A 47 ft offshore deep-V reference boat. This is an original parametric
// preset in the same class as an offshore performance hull, not a CAD copy of
// any proprietary production boat.
BoatPreset MakeOffshore47DeepVPreset();

} // namespace BoatPhysics
