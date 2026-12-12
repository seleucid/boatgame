#pragma once

#include "BoatPhysics/BoatHydroController.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace BoatPhysics {

// Render-mesh contact is deliberately separate from hydrodynamic support. A
// simplified physics hull can be wet while the visible hull is clear of water.
struct BoatVisualHullContact {
    bool valid = false;
    float total = 0.0f;
    float aft = 0.0f;
    float mid = 0.0f;
    float fore = 0.0f;
    float port = 0.0f;
    float starboard = 0.0f;
    Vec3 sternPositionWorld = Vec3::Zero();
    Vec3 bowPositionWorld = Vec3::Zero();
    Vec3 portRootWorld = Vec3::Zero();
    Vec3 starboardRootWorld = Vec3::Zero();
    std::size_t waterSampleCount = 0;
};

// Cache lower-hull cross sections once when the visual asset is loaded. Runtime
// cost is bounded independently of render mesh size. This is a geometric
// contact approximation, not a pressure/spray-sheet solver.
class BoatVisualContactSampler {
public:
    static constexpr std::size_t SectionCount = 13;
    static constexpr std::size_t PointsPerSection = 7;
    static constexpr std::size_t MaxWaterSamples = SectionCount * PointsPerSection + 10;

    bool Build(
        const std::vector<Vec3>& localPositions,
        const std::vector<std::uint32_t>& triangleIndices);

    bool IsValid() const { return valid_; }

    BoatVisualHullContact Sample(
        const RigidBodyState& body,
        const IWaterSurface& water,
        const Vec3& visualLocalOffset = Vec3::Zero(),
        float visualPitchOffsetRadians = 0.0f) const;

private:
    struct Section {
        std::vector<Vec3> points;
        float fractionFromStern = 0.0f;
    };

    std::array<Section, SectionCount> sections_{};
    bool valid_ = false;
};

} // namespace BoatPhysics
