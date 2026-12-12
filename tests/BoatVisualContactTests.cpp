#include "BoatPhysics/BoatVisualContact.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <utility>

using namespace BoatPhysics;

namespace {

struct TestHull {
    std::vector<Vec3> positions;
    std::vector<std::uint32_t> indices;
};

TestHull MakeHull(const std::vector<std::pair<float, float>>& keelSections) {
    TestHull hull;
    for (const auto& [z, keelY] : keelSections) {
        hull.positions.push_back(Vec3(-1.0f, 0.65f, z));
        hull.positions.push_back(Vec3(-1.0f, keelY + 0.45f, z));
        hull.positions.push_back(Vec3(0.0f, keelY, z));
        hull.positions.push_back(Vec3(1.0f, keelY + 0.45f, z));
        hull.positions.push_back(Vec3(1.0f, 0.65f, z));
    }
    for (std::uint32_t row = 0; row + 1 < keelSections.size(); ++row) {
        for (std::uint32_t column = 0; column < 4; ++column) {
            const std::uint32_t a = row * 5 + column;
            const std::uint32_t b = a + 1;
            const std::uint32_t c = a + 5;
            const std::uint32_t d = c + 1;
            hull.indices.insert(hull.indices.end(), {a, b, d, a, d, c});
        }
    }
    return hull;
}

BoatVisualContactSampler MakeSampler(const TestHull& hull) {
    BoatVisualContactSampler sampler;
    assert(sampler.Build(hull.positions, hull.indices));
    return sampler;
}

struct CountingPlane final : IWaterSurface {
    mutable std::size_t samples = 0;
    float lateralSlope = 0.0f;

    WaterSample Sample(const Vec3& world) const override {
        ++samples;
        WaterSample result;
        result.height = world.x * lateralSlope;
        return result;
    }
};

void TestDryHullCannotEmitAtProjectedWaterPosition() {
    const auto sampler = MakeSampler(MakeHull({{-4.0f, -0.5f}, {4.0f, -0.5f}}));
    RigidBodyState body;
    body.position.y = 0.65f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 50.0f);
    CountingPlane water;
    const BoatVisualHullContact contact = sampler.Sample(body, water);
    assert(contact.valid);
    assert(contact.total == 0.0f);
    assert(contact.port == 0.0f && contact.starboard == 0.0f);
    assert(contact.aft == 0.0f && contact.fore == 0.0f);
    assert(contact.waterSampleCount == water.samples);
    assert(contact.waterSampleCount <= BoatVisualContactSampler::MaxWaterSamples);
}

void TestPlaningPostureMovesContactAft() {
    const auto sampler = MakeSampler(MakeHull({{-4.0f, -0.5f}, {4.0f, -0.5f}}));
    RigidBodyState body;
    body.position.y = 0.5f;
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), Radians(-4.0f));
    CountingPlane water;
    const BoatVisualHullContact contact = sampler.Sample(body, water);
    assert(contact.aft > 0.5f);
    assert(contact.fore == 0.0f);
    assert(contact.port > 0.0f && contact.starboard > 0.0f);
    assert(contact.portRootWorld.z < 0.0f && contact.starboardRootWorld.z < 0.0f);
    assert(contact.portRootWorld.z > -2.0f && contact.starboardRootWorld.z > -2.0f);
    assert(std::abs(contact.portRootWorld.y) < 1.0e-4f);
    assert(std::abs(contact.starboardRootWorld.y) < 1.0e-4f);
    assert(contact.sternPositionWorld.z < contact.portRootWorld.z);
    assert(contact.waterSampleCount <= BoatVisualContactSampler::MaxWaterSamples);
}

void TestRootsUseRenderedTransformAndActualLowerHull() {
    const auto sampler = MakeSampler(MakeHull({{-4.0f, -0.5f}, {4.0f, -0.5f}}));
    RigidBodyState body;
    body.position = Vec3(12.0f, 0.6f, -8.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Up(), Radians(37.0f));
    CountingPlane water;
    assert(sampler.Sample(body, water).total == 0.0f);
    const Vec3 offset(0.15f, -0.25f, 0.1f);
    const float visualPitch = Radians(-1.0f);
    const BoatVisualHullContact contact = sampler.Sample(body, water, offset, visualPitch);
    assert(contact.total > 0.0f);
    assert(contact.port > 0.0f && contact.starboard > 0.0f);
    for (const Vec3& root : {contact.portRootWorld, contact.starboardRootWorld}) {
        assert(std::abs(root.y) < 1.0e-4f);
        const Vec3 bodyLocal = body.orientation.Conjugate().Rotate(root - body.position);
        const Vec3 meshLocal = Quat::FromAxisAngle(Vec3::Right(), -visualPitch).Rotate(bodyLocal - offset);
        // Root remains on the mesh's V-bottom after undoing the exact render
        // transform; it was not projected onto water from a physics-hull probe.
        const float expectedY = -0.5f + 0.45f * std::abs(meshLocal.x);
        assert(std::abs(meshLocal.y - expectedY) < 0.002f);
    }
}

void TestAnIsolatedBowHitDoesNotMoveRunningSprayForward() {
    const auto sampler = MakeSampler(MakeHull({
        {-4.0f, -0.5f}, {-1.0f, -0.5f}, {0.0f, 0.5f},
        {1.0f, 0.5f}, {2.0f, -0.4f}, {4.0f, 0.3f},
    }));
    RigidBodyState body;
    CountingPlane water;
    const BoatVisualHullContact contact = sampler.Sample(body, water);
    assert(contact.fore > 0.0f);
    assert(contact.aft > 0.0f);
    assert(contact.port > 0.0f && contact.starboard > 0.0f);
    assert(contact.portRootWorld.z < 0.0f);
    assert(contact.starboardRootWorld.z < 0.0f);
    assert(contact.bowPositionWorld.z > 1.5f);
}

void TestOnlyTheWetSideGetsASurfaceRoot() {
    const auto sampler = MakeSampler(MakeHull({{-4.0f, -0.5f}, {4.0f, -0.5f}}));
    RigidBodyState body;
    body.position.y = 0.6f;
    CountingPlane water;
    water.lateralSlope = 0.8f;
    const BoatVisualHullContact contact = sampler.Sample(body, water);
    assert(contact.total > 0.0f);
    assert(contact.port == 0.0f);
    assert(contact.starboard > 0.0f);
    assert(contact.starboardRootWorld.x > 0.0f);
    assert(std::abs(contact.starboardRootWorld.y - 0.8f * contact.starboardRootWorld.x) < 1.0e-4f);
    assert(contact.waterSampleCount == water.samples);
    assert(contact.waterSampleCount <= BoatVisualContactSampler::MaxWaterSamples);
}

void TestLocalWavesReachBothStraightBottomPanels() {
    const auto sampler = MakeSampler(MakeHull({{-4.0f, -0.5f}, {4.0f, -0.5f}}));
    struct LocalWave final : IWaterSurface {
        float side = -1.0f;
        WaterSample Sample(const Vec3& world) const override {
            const float distance = world.x - side * 0.5f;
            WaterSample result;
            result.height = 0.45f * std::exp(-distance * distance / 0.03f);
            return result;
        }
    } water;
    RigidBodyState body;
    body.position.y = 0.6f;
    // Both keel and chine are clear. A local crest must still reach a broad,
    // straight panel between them, independent of which side is loaded.
    const BoatVisualHullContact port = sampler.Sample(body, water);
    water.side = 1.0f;
    const BoatVisualHullContact starboard = sampler.Sample(body, water);
    assert(port.port > 0.1f && port.starboard == 0.0f);
    assert(starboard.starboard > 0.1f && starboard.port == 0.0f);
    assert(std::abs(port.total - starboard.total) < 0.02f);
    assert(port.portRootWorld.x < 0.0f && starboard.starboardRootWorld.x > 0.0f);
    assert(port.waterSampleCount <= BoatVisualContactSampler::MaxWaterSamples);
    assert(starboard.waterSampleCount <= BoatVisualContactSampler::MaxWaterSamples);
}

void TestInvalidAndSubmergedGeometryCannotInventSurfaceRoots() {
    BoatVisualContactSampler sampler;
    assert(!sampler.Build({}, {}));
    TestHull hull = MakeHull({{-4.0f, -0.5f}, {4.0f, -0.5f}});
    hull.indices.push_back(999999);
    assert(!sampler.Build(hull.positions, hull.indices));
    hull.indices.pop_back();
    assert(sampler.Build(hull.positions, hull.indices));
    RigidBodyState body;
    body.position.y = -2.0f;
    CountingPlane water;
    const BoatVisualHullContact contact = sampler.Sample(body, water);
    assert(contact.total > 0.9f);
    assert(contact.port == 0.0f && contact.starboard == 0.0f);
}

} // namespace

int main() {
    TestDryHullCannotEmitAtProjectedWaterPosition();
    TestPlaningPostureMovesContactAft();
    TestRootsUseRenderedTransformAndActualLowerHull();
    TestAnIsolatedBowHitDoesNotMoveRunningSprayForward();
    TestOnlyTheWetSideGetsASurfaceRoot();
    TestLocalWavesReachBothStraightBottomPanels();
    TestInvalidAndSubmergedGeometryCannotInventSurfaceRoots();
    std::cout << "Boat visual contact tests passed\n";
}
