#pragma once

#include "BoatPhysics/OpenWaterWaveSurface.h"

#include <cstddef>
#include <vector>

namespace BoatPhysics {

struct WakeVisualCrestSegment {
    Vec3 start = Vec3::Zero();
    Vec3 end = Vec3::Zero();
    Vec3 center = Vec3::Zero();
    float strength = 0.0f;
};

std::size_t CollectWakeVisualCrestSegments(
    const OpenWaterWaveSurface& water,
    std::vector<WakeVisualCrestSegment>& outSegments,
    int maxCrestsPerWake = 22,
    bool append = false);

} // namespace BoatPhysics
