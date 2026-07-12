#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/BowImpactVisual.h"
#include "BoatPhysics/OpenWaterWaveSurface.h"
#include "BoatPhysics/PropWashVisual.h"
#include "BoatPhysics/SimpleBoatSimulator.h"
#include "BoatPhysics/BoatWaterVfx.h"
#include "BoatPhysics/WakeVisual.h"
#include "BoatPhysics/WaterVisualShading.h"
#include "BoatPhysics/WaveAwareThrottleAssist.h"
#include "BoatPhysics/WaveWorksInterop.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>

#if defined(_MSC_VER) && defined(_DEBUG)
#include <crtdbg.h>
#endif

using namespace BoatPhysics;

namespace {

bool Near(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

bool IsFiniteQuat(const Quat& q) {
    return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}

bool StateIsFinite(const RigidBodyState& state) {
    return IsFinite(state.position) &&
           IsFinite(state.linearVelocity) &&
           IsFinite(state.angularVelocity) &&
           IsFiniteQuat(state.orientation);
}

float HeadingDegrees(const RigidBodyState& state) {
    const Vec3 forward = NormalizeOr(
        ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()),
        Vec3::Forward());
    return Degrees(std::atan2(forward.x, forward.z));
}

float WrapSignedDegrees(float degrees) {
    while (degrees > 180.0f) {
        degrees -= 360.0f;
    }
    while (degrees < -180.0f) {
        degrees += 360.0f;
    }
    return degrees;
}

float QuarterBeamX(const std::vector<Vec3>& vertices, bool forwardQuarter) {
    if (vertices.size() < 4) {
        return 0.0f;
    }

    float minZ = vertices.front().z;
    float maxZ = vertices.front().z;
    for (const Vec3& vertex : vertices) {
        minZ = std::min(minZ, vertex.z);
        maxZ = std::max(maxZ, vertex.z);
    }

    const float length = maxZ - minZ;
    if (length <= 1.0e-4f) {
        return 0.0f;
    }

    const float cutoff = forwardQuarter
        ? maxZ - length * 0.25f
        : minZ + length * 0.25f;
    bool found = false;
    float minX = 0.0f;
    float maxX = 0.0f;
    for (const Vec3& vertex : vertices) {
        const bool inQuarter = forwardQuarter ? vertex.z >= cutoff : vertex.z <= cutoff;
        if (!inQuarter) {
            continue;
        }

        if (!found) {
            minX = vertex.x;
            maxX = vertex.x;
            found = true;
        } else {
            minX = std::min(minX, vertex.x);
            maxX = std::max(maxX, vertex.x);
        }
    }

    return found ? maxX - minX : 0.0f;
}

float EstimateSignificantWaveHeight(const OpenWaterWaveSurface& water) {
    float variance = 0.0f;
    for (const WaveComponent& wave : water.GetWaves()) {
        variance += 0.5f * wave.amplitude * wave.amplitude;
    }

    return 4.0f * std::sqrt(std::max(variance, 0.0f));
}

float EnergyWeightedWavelength(const OpenWaterWaveSurface& water) {
    float weightedLength = 0.0f;
    float weight = 0.0f;
    for (const WaveComponent& wave : water.GetWaves()) {
        const float energy = wave.amplitude * wave.amplitude;
        weightedLength += wave.wavelength * energy;
        weight += energy;
    }

    return weight > 0.0f ? weightedLength / weight : 0.0f;
}

Vec3 EnergyWeightedDirection(const OpenWaterWaveSurface& water, float minWavelength) {
    Vec3 weighted = Vec3::Zero();
    float weight = 0.0f;
    for (const WaveComponent& wave : water.GetWaves()) {
        if (wave.wavelength < minWavelength) {
            continue;
        }
        const float energy = wave.amplitude * wave.amplitude;
        weighted += NormalizeOr(Vec3(wave.direction.x, 0.0f, wave.direction.z), Vec3::Forward()) * energy;
        weight += energy;
    }

    return weight > 0.0f ? NormalizeOr(weighted / weight, Vec3::Forward()) : Vec3::Forward();
}

struct LinearWaterSurface final : IWaterSurface {
    float xSlope = 0.0f;
    float zSlope = 0.0f;

    WaterSample Sample(const Vec3& worldPosition) const override {
        WaterSample sample;
        sample.height = xSlope * worldPosition.x + zSlope * worldPosition.z;
        sample.normal = NormalizeOr(Vec3(-xSlope, 1.0f, -zSlope), Vec3::Up());
        return sample;
    }
};

struct SineWaveWaterSurface final : IWaterSurface {
    float amplitude = 0.75f;
    float wavelength = 18.0f;
    float phase = 0.65f;
    Vec3 direction = NormalizeOr(Vec3(0.65f, 0.0f, 1.0f), Vec3::Forward());

    WaterSample Sample(const Vec3& worldPosition) const override {
        const Vec3 horizontalDirection =
            NormalizeOr(ProjectOnPlane(direction, Vec3::Up()), Vec3::Forward());
        const float waveNumber = 2.0f * Pi / std::max(wavelength, 0.01f);
        const float argument =
            waveNumber * Dot(horizontalDirection, Vec3(worldPosition.x, 0.0f, worldPosition.z)) +
            phase;
        const float cosArgument = std::cos(argument);
        const float dhdx = amplitude * waveNumber * horizontalDirection.x * cosArgument;
        const float dhdz = amplitude * waveNumber * horizontalDirection.z * cosArgument;

        WaterSample sample;
        sample.height = amplitude * std::sin(argument);
        sample.normal = NormalizeOr(Vec3(-dhdx, 1.0f, -dhdz), Vec3::Up());
        return sample;
    }
};

struct AeratedFlatWaterSurface final : IWaterSurface {
    float aeration = 0.0f;

    WaterSample Sample(const Vec3& /*worldPosition*/) const override {
        WaterSample sample;
        sample.height = 0.0f;
        sample.normal = Vec3::Up();
        sample.aeration = aeration;
        return sample;
    }
};

struct HalfPlaneWaterSurface final : IWaterSurface {
    bool wetNegativeX = true;
    float wetHeight = 0.0f;
    float dryHeight = -10.0f;
    float aeration = 0.0f;

    WaterSample Sample(const Vec3& worldPosition) const override {
        const bool negative = worldPosition.x < 0.0f;
        WaterSample sample;
        sample.height = negative == wetNegativeX ? wetHeight : dryHeight;
        sample.normal = Vec3::Up();
        sample.aeration = negative == wetNegativeX ? aeration : 0.0f;
        return sample;
    }
};

struct PositionCurrentWaterSurface final : IWaterSurface {
    WaterSample Sample(const Vec3& worldPosition) const override {
        WaterSample sample;
        sample.height = 0.0f;
        sample.normal = Vec3::Up();
        sample.velocity = Vec3(worldPosition.x, 0.0f, worldPosition.z);
        return sample;
    }
};

struct SplitCurrentWaterSurface final : IWaterSurface {
    float splitX = 2.0f;
    Vec3 currentBeyondSplit = Vec3(0.0f, 0.0f, 16.0f);

    WaterSample Sample(const Vec3& worldPosition) const override {
        WaterSample sample;
        sample.height = 0.0f;
        sample.normal = Vec3::Up();
        sample.velocity = worldPosition.x > splitX ? currentBeyondSplit : Vec3::Zero();
        return sample;
    }
};

struct PlaningPatchCurrentWaterSurface final : IWaterSurface {
    Vec3 patchCurrent = Vec3(0.0f, 0.0f, 16.0f);
    float patchHalfWidth = 2.0f;

    WaterSample Sample(const Vec3& worldPosition) const override {
        WaterSample sample;
        sample.height = 0.0f;
        sample.normal = Vec3::Up();
        sample.velocity = std::abs(worldPosition.x) <= patchHalfWidth
            ? patchCurrent
            : Vec3::Zero();
        return sample;
    }
};

struct TiltedNormalWaterSurface final : IWaterSurface {
    Vec3 normal = Vec3::Up();

    WaterSample Sample(const Vec3& /*worldPosition*/) const override {
        WaterSample sample;
        sample.height = 0.0f;
        sample.normal = NormalizeOr(normal, Vec3::Up());
        return sample;
    }
};

struct ZRangeWaterSurface final : IWaterSurface {
    float minZ = -1.0f;
    float maxZ = 1.0f;
    float wetHeight = 0.0f;
    float dryHeight = -10.0f;

    WaterSample Sample(const Vec3& worldPosition) const override {
        WaterSample sample;
        sample.height = worldPosition.z >= minZ && worldPosition.z <= maxZ
            ? wetHeight
            : dryHeight;
        sample.normal = Vec3::Up();
        return sample;
    }
};

HullMesh MakeSingleBottomTriangle(float y) {
    HullMesh mesh;
    mesh.vertices = {
        Vec3(-1.0f, y, -1.0f),
        Vec3(1.0f, y, -1.0f),
        Vec3(0.0f, y, 1.0f),
    };
    // Winding gives an outward normal of (0, -1, 0), matching a hull bottom.
    mesh.indices = {0, 1, 2};
    return mesh;
}

HullMesh MakeDeadriseBottomTriangle(float y, float deadriseDegrees) {
    const float rise = std::tan(Radians(deadriseDegrees));
    HullMesh mesh;
    mesh.vertices = {
        Vec3(0.0f, y, -1.0f),
        Vec3(1.0f, y + rise, -1.0f),
        Vec3(0.0f, y, 1.0f),
    };
    // Outward normal is down/starboard: (sin(beta), -cos(beta), 0).
    mesh.indices = {0, 1, 2};
    return mesh;
}

HullMesh MakeVerticalSideTriangle(float y) {
    HullMesh mesh;
    mesh.vertices = {
        Vec3(1.0f, y - 1.0f, -1.0f),
        Vec3(1.0f, y - 1.0f, 1.0f),
        Vec3(1.0f, y + 1.0f, -1.0f),
    };
    // Outward normal is horizontal starboard.
    mesh.indices = {0, 1, 2};
    return mesh;
}

HullMesh MakePlaningPatchWithHalfWidth(float y, float halfWidth) {
    HullMesh mesh;
    mesh.vertices = {
        Vec3(-halfWidth, y, -2.0f),
        Vec3(halfWidth, y, -2.0f),
        Vec3(halfWidth, y, 2.0f),
        Vec3(-halfWidth, y, 2.0f),
    };
    mesh.indices = {
        0, 1, 2,
        0, 2, 3,
    };
    return mesh;
}

HullMesh MakePlaningPatch(float y) {
    return MakePlaningPatchWithHalfWidth(y, 1.0f);
}

HullMesh MakeLongPlaningPatch(float y, float halfWidth, float minZ, float maxZ) {
    HullMesh mesh;
    mesh.vertices = {
        Vec3(-halfWidth, y, minZ),
        Vec3(halfWidth, y, minZ),
        Vec3(halfWidth, y, maxZ),
        Vec3(-halfWidth, y, maxZ),
    };
    mesh.indices = {
        0, 1, 2,
        0, 2, 3,
    };
    return mesh;
}

HullMesh MakeTwoPlaningPatches(
    float y,
    float halfWidth,
    float aftMinZ,
    float aftMaxZ,
    float forwardMinZ,
    float forwardMaxZ) {
    HullMesh mesh;
    mesh.vertices = {
        Vec3(-halfWidth, y, aftMinZ),
        Vec3(halfWidth, y, aftMinZ),
        Vec3(halfWidth, y, aftMaxZ),
        Vec3(-halfWidth, y, aftMaxZ),
        Vec3(-halfWidth, y, forwardMinZ),
        Vec3(halfWidth, y, forwardMinZ),
        Vec3(halfWidth, y, forwardMaxZ),
        Vec3(-halfWidth, y, forwardMaxZ),
    };
    mesh.indices = {
        0, 1, 2,
        0, 2, 3,
        4, 5, 6,
        4, 6, 7,
    };
    return mesh;
}

HullMesh MakeAftTransomPanel(float bottomY, float topY) {
    HullMesh mesh;
    mesh.vertices = {
        Vec3(-1.0f, bottomY, 0.0f),
        Vec3(1.0f, bottomY, 0.0f),
        Vec3(1.0f, topY, 0.0f),
        Vec3(-1.0f, topY, 0.0f),
    };
    // Winding gives an outward normal of (0, 0, -1), matching an aft transom.
    mesh.indices = {
        0, 2, 1,
        0, 3, 2,
    };
    return mesh;
}

HullMesh MakeAftPlaningPatchWithTinyBowWetPatch(float y) {
    HullMesh mesh;
    mesh.vertices = {
        Vec3(-1.0f, y, -2.0f),
        Vec3(1.0f, y, -2.0f),
        Vec3(1.0f, y, 0.0f),
        Vec3(-1.0f, y, 0.0f),
        Vec3(-0.15f, y, 9.5f),
        Vec3(0.15f, y, 9.5f),
        Vec3(0.0f, y, 9.7f),
    };
    mesh.indices = {
        0, 1, 2,
        0, 2, 3,
        4, 5, 6,
    };
    return mesh;
}

HullMesh MakeOffsetBottomTriangle(float y) {
    HullMesh mesh;
    mesh.vertices = {
        Vec3(2.0f, y, 1.0f),
        Vec3(4.0f, y, 1.0f),
        Vec3(2.0f, y, 3.0f),
    };
    mesh.indices = {0, 1, 2};
    return mesh;
}

HullMesh MakePlaningPatchWithCurrentBiasSide(float y) {
    HullMesh mesh = MakePlaningPatch(y);
    mesh.vertices.push_back(Vec3(8.0f, -1.0f, -5.0f));
    mesh.vertices.push_back(Vec3(8.0f, -1.0f, 5.0f));
    mesh.vertices.push_back(Vec3(8.0f, -3.0f, 0.0f));
    mesh.indices.push_back(4);
    mesh.indices.push_back(5);
    mesh.indices.push_back(6);
    return mesh;
}

void TestObjHullLoaderParsesAndTransformsMesh() {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "boat_hull_loader_quad.obj";
    {
        std::ofstream file(path);
        file << "# quad should fan-triangulate\n";
        file << "v 0 0 0\n";
        file << "v 1 0 0\n";
        file << "v 1 1 0\n";
        file << "v 0 1 0\n";
        file << "f 1 2 3 4\n";
    }

    ObjHullLoadOptions options;
    options.uniformScale = 2.0f;
    options.centerToBounds = true;
    options.translation = Vec3(1.0f, -2.0f, 3.0f);
    const HullMesh mesh = LoadHullMeshFromObj(path, options);
    std::filesystem::remove(path);

    assert(mesh.vertices.size() == 4);
    assert(mesh.indices.size() == 6);

    Vec3 minBounds(
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max());
    Vec3 maxBounds(
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max());
    for (const Vec3& vertex : mesh.vertices) {
        minBounds.x = std::min(minBounds.x, vertex.x);
        minBounds.y = std::min(minBounds.y, vertex.y);
        minBounds.z = std::min(minBounds.z, vertex.z);
        maxBounds.x = std::max(maxBounds.x, vertex.x);
        maxBounds.y = std::max(maxBounds.y, vertex.y);
        maxBounds.z = std::max(maxBounds.z, vertex.z);
    }

    const Vec3 center = (minBounds + maxBounds) * 0.5f;
    assert(Near(center.x, options.translation.x, 0.001f));
    assert(Near(center.y, options.translation.y, 0.001f));
    assert(Near(center.z, options.translation.z, 0.001f));

    BoatHydroController controller;
    controller.SetHullMesh(mesh);
    assert(controller.GetHullTriangleCount() == 2);
}

void TestObjHullLoaderSupportsNegativeIndicesAndObjFaceSyntax() {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "boat_hull_loader_negative.obj";
    {
        std::ofstream file(path);
        file << "v -1 -1 -1\n";
        file << "v 1 -1 -1\n";
        file << "v 0 -1 1\n";
        file << "vt 0 0\n";
        file << "vt 1 0\n";
        file << "vt 0.5 1\n";
        file << "vn 0 -1 0\n";
        file << "f -3/1/1 -2/2/1 -1/3/1\n";
    }

    const HullMesh mesh = LoadHullMeshFromObj(path);
    std::filesystem::remove(path);

    assert(mesh.vertices.size() == 3);
    assert(mesh.indices.size() == 3);

    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;
    BoatHydroController controller(params);
    controller.SetHullMesh(mesh);

    RigidBodyState body;
    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);

    assert(controller.GetHullTriangleCount() == 1);
    assert(controller.GetLastDebugState().submergedTriangleCount == 1);
    assert(ft.force.y > 0.0f);
}

void TestStagedMeshyPhysicsHullLoadsAndFloats() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    const std::filesystem::path path =
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" /
        "meshy_model" /
        "boat_physics_hull.obj";
    const HullMesh mesh = LoadHullMeshFromObj(path);

    assert(mesh.vertices.size() >= 80);
    assert(mesh.indices.size() >= 150 * 3);
    assert(mesh.indices.size() <= 400 * 3);
    const float aftBeam = QuarterBeamX(mesh.vertices, false);
    const float forwardBeam = QuarterBeamX(mesh.vertices, true);
    assert(aftBeam > 2.0f);
    assert(forwardBeam > 0.5f);
    assert(aftBeam > forwardBeam * 1.10f);

    BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroParams params = preset.hydroParams;
    params.maxHydroForcePerStep = 1.0e9f;

    BoatHydroController controller(params);
    controller.SetHullMesh(mesh);
    assert(controller.GetHullTriangleCount() >= 150);
    assert(controller.GetHullTriangleCount() <= 400);

    RigidBodyState body = preset.initialState;
    body.position.y -= 0.20f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 10.0f);
    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(ft.force.y > 0.0f);
    assert(debug.submergedTriangleCount > 0);
    assert(debug.planingArea > 0.0f);
    assert(IsFinite(debug.centerOfBuoyancyWorld));
#endif
}

void TestStagedMeshyPhysicsHullPlanesAndTurns() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    const std::filesystem::path path =
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" /
        "meshy_model" /
        "boat_physics_hull.obj";
    const HullMesh mesh = LoadHullMeshFromObj(path);
    assert(mesh.vertices.size() >= 80);
    assert(mesh.indices.size() >= 150 * 3);

    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(mesh);

    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);

    FlatWaterSurface water;
    BoatInput input;
    const float dt = 1.0f / 120.0f;

    float settledSubmergedArea = 0.0f;
    int settledSamples = 0;
    float minPlaningSubmergedArea = std::numeric_limits<float>::max();
    float averagePlaningTrimDegrees = 0.0f;
    int planingSamples = 0;
    float timeToPlane = -1.0f;
    float maxFroude = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    float maxYawRate = 0.0f;
    float maxHeadingChange = 0.0f;
    float maxSlipAngle = 0.0f;
    float maxForceCapHits = 0.0f;
    float turnStartHeading = 0.0f;
    bool capturedTurnStartHeading = false;
    bool seenTwinDrives = false;
    bool finite = true;

    for (int i = 0; i < 26 * 120; ++i) {
        const float t = static_cast<float>(i) * dt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = t < 6.0f ? 0.03f : 0.30f;
        input.trimTabs = t < 3.0f
            ? 0.0f
            : 0.16f * (1.0f - SmoothStep(0.75f, 1.20f, controller.GetLastDebugState().lengthFroude));
        input.steering = (t >= 16.0f && t < 22.0f) ? 0.55f : 0.0f;

        simulator.Step(controller, input, dt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(state.mass * controller.GetParams().gravity, 1.0f);

        finite = finite && StateIsFinite(state);
        seenTwinDrives = seenTwinDrives || debug.propellerDriveCount == 2;
        maxForceCapHits = std::max(maxForceCapHits, static_cast<float>(debug.cappedForceCount));
        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxPlaningLiftToWeight =
            std::max(maxPlaningLiftToWeight, debug.planingCorrectionForce.y / weight);

        if (t >= 2.2f && t < 3.0f) {
            settledSubmergedArea += debug.submergedArea;
            ++settledSamples;
        }
        if (timeToPlane < 0.0f && debug.lengthFroude >= controller.GetParams().planingFullFroude) {
            timeToPlane = t;
        }
        if (t >= 8.0f && t < 16.0f && debug.lengthFroude >= controller.GetParams().planingFullFroude) {
            minPlaningSubmergedArea = std::min(minPlaningSubmergedArea, debug.submergedArea);
            averagePlaningTrimDegrees += debug.trimDegrees;
            ++planingSamples;
        }

        if (t >= 16.0f && !capturedTurnStartHeading) {
            turnStartHeading = HeadingDegrees(state);
            capturedTurnStartHeading = true;
        }
        if (t >= 16.0f) {
            maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
            maxHeadingChange = std::max(
                maxHeadingChange,
                std::abs(WrapSignedDegrees(HeadingDegrees(state) - turnStartHeading)));
            maxSlipAngle = std::max(maxSlipAngle, std::abs(debug.slipAngleDegrees));
        }
    }

    if (settledSamples > 0) {
        settledSubmergedArea /= static_cast<float>(settledSamples);
    }
    if (planingSamples > 0) {
        averagePlaningTrimDegrees /= static_cast<float>(planingSamples);
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(finite);
    assert(IsFinite(state.orientation.Rotate(Vec3::Forward())));
    assert(seenTwinDrives);
    assert(debug.speed > 12.0f);
    assert(debug.speed < 64.0f);
    assert(timeToPlane >= 3.0f);
    assert(timeToPlane <= 18.0f);
    assert(maxFroude > controller.GetParams().planingFullFroude);
    assert(settledSubmergedArea > 6.0f);
    assert(planingSamples > 120);
    assert(minPlaningSubmergedArea < settledSubmergedArea * 0.90f);
    assert(maxPlaningLiftToWeight > 0.06f);
    assert(averagePlaningTrimDegrees > 1.0f);
    assert(averagePlaningTrimDegrees < 7.0f);
    assert(maxYawRate > 0.05f);
    assert(maxHeadingChange > 8.0f);
    assert(maxHeadingChange < 140.0f);
    assert(maxSlipAngle > 0.8f);
    assert(maxSlipAngle < 45.0f);
    assert(maxForceCapHits < 0.5f);
#endif
}

void TestStagedMeshyPrototypeVisualMeshFacesForward() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    const std::filesystem::path path =
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" /
        "meshy_model" /
        "boat_visual_lod.bvm";
    std::ifstream file(path);
    assert(file.good());

    std::vector<Vec3> vertices;
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] != 'v' || (line.size() > 1 && line[1] != ' ')) {
            continue;
        }

        std::istringstream stream(line.substr(1));
        Vec3 vertex;
        int r = 0;
        int g = 0;
        int b = 0;
        if (stream >> vertex.x >> vertex.y >> vertex.z >> r >> g >> b) {
            vertices.push_back(vertex);
        }
    }

    assert(vertices.size() >= 500);
    const float aftBeam = QuarterBeamX(vertices, false);
    const float forwardBeam = QuarterBeamX(vertices, true);
    assert(aftBeam > 2.0f);
    assert(forwardBeam > 0.5f);
    assert(aftBeam > forwardBeam * 1.25f);
#endif
}

void TestStagedMeshyTopDownLiveryFacesForward() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    const std::filesystem::path path =
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" /
        "meshy_model" /
        "boat_livery_topdown.sprite";
    std::ifstream file(path, std::ios::binary);
    assert(file.good());

    std::uint8_t header[12] = {};
    file.read(reinterpret_cast<char*>(header), sizeof(header));
    assert(file.gcount() == static_cast<std::streamsize>(sizeof(header)));
    assert(header[0] == 'B' && header[1] == 'S' && header[2] == 'R' && header[3] == '1');

    const auto readU32 = [&](std::size_t offset) {
        return static_cast<std::uint32_t>(header[offset]) |
               (static_cast<std::uint32_t>(header[offset + 1]) << 8u) |
               (static_cast<std::uint32_t>(header[offset + 2]) << 16u) |
               (static_cast<std::uint32_t>(header[offset + 3]) << 24u);
    };
    const std::uint32_t width = readU32(4);
    const std::uint32_t height = readU32(8);
    assert(width >= 128u);
    assert(height >= 64u);

    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4u);
    file.read(reinterpret_cast<char*>(rgba.data()), static_cast<std::streamsize>(rgba.size()));
    assert(file.gcount() == static_cast<std::streamsize>(rgba.size()));

    auto alphaBandWidth = [&](std::uint32_t y0, std::uint32_t y1) {
        std::uint32_t minX = width;
        std::uint32_t maxX = 0u;
        bool found = false;
        for (std::uint32_t y = y0; y < y1; ++y) {
            for (std::uint32_t x = 0; x < width; ++x) {
                const std::size_t offset = (static_cast<std::size_t>(y) * width + x) * 4u + 3u;
                if (rgba[offset] <= 8u) {
                    continue;
                }
                minX = std::min(minX, x);
                maxX = std::max(maxX, x);
                found = true;
            }
        }
        return found ? static_cast<float>(maxX - minX + 1u) : 0.0f;
    };

    const float forwardQuarterWidth = alphaBandWidth(0u, height / 4u);
    const float aftQuarterWidth = alphaBandWidth((height * 3u) / 4u, height);
    assert(forwardQuarterWidth > 40.0f);
    assert(aftQuarterWidth > 40.0f);
#endif
}

void TestStagedMeshyVisualGlbIsPresent() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    const std::filesystem::path path =
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" /
        "meshy_model" /
        "boat_visual.glb";
    std::ifstream file(path, std::ios::binary);
    assert(file.good());

    std::uint8_t header[12] = {};
    file.read(reinterpret_cast<char*>(header), sizeof(header));
    assert(file.gcount() == static_cast<std::streamsize>(sizeof(header)));

    const std::uint32_t magic =
        static_cast<std::uint32_t>(header[0]) |
        (static_cast<std::uint32_t>(header[1]) << 8u) |
        (static_cast<std::uint32_t>(header[2]) << 16u) |
        (static_cast<std::uint32_t>(header[3]) << 24u);
    const std::uint32_t version =
        static_cast<std::uint32_t>(header[4]) |
        (static_cast<std::uint32_t>(header[5]) << 8u) |
        (static_cast<std::uint32_t>(header[6]) << 16u) |
        (static_cast<std::uint32_t>(header[7]) << 24u);
    const std::uint32_t declaredLength =
        static_cast<std::uint32_t>(header[8]) |
        (static_cast<std::uint32_t>(header[9]) << 8u) |
        (static_cast<std::uint32_t>(header[10]) << 16u) |
        (static_cast<std::uint32_t>(header[11]) << 24u);

    const std::uint32_t gltfMagic = 0x46546c67u;
    assert(magic == gltfMagic);
    assert(version == 2u);
    assert(declaredLength > 1'000'000u);
    assert(static_cast<std::uintmax_t>(declaredLength) == std::filesystem::file_size(path));
#endif
}

float SimulatedHeadingChangeDegrees(
    const BoatPreset& preset,
    const HullMesh& hull,
    float throttle,
    float trim,
    float turnSteering,
    float settleSeconds,
    float turnSeconds) {
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(hull);

    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);

    FlatWaterSurface water;
    BoatInput input;
    const float dt = 1.0f / 120.0f;
    const int totalSteps = static_cast<int>((settleSeconds + turnSeconds) / dt);
    float turnStartHeading = 0.0f;
    float maxHeadingChange = 0.0f;
    bool capturedTurnStart = false;

    for (int i = 0; i < totalSteps; ++i) {
        const float t = static_cast<float>(i) * dt;
        input.throttle = throttle;
        input.trim = trim;
        input.trimTabs = t < settleSeconds ? 0.10f : 0.0f;
        input.steering = t >= settleSeconds ? turnSteering : 0.0f;

        simulator.Step(controller, input, dt, water);
        const RigidBodyState& state = simulator.GetState();
        assert(StateIsFinite(state));

        if (t >= settleSeconds && !capturedTurnStart) {
            turnStartHeading = HeadingDegrees(state);
            capturedTurnStart = true;
        }
        if (capturedTurnStart) {
            maxHeadingChange = std::max(
                maxHeadingChange,
                std::abs(WrapSignedDegrees(HeadingDegrees(state) - turnStartHeading)));
        }
    }

    return maxHeadingChange;
}

float SimulatedSignedHeadingDeltaDegrees(
    const BoatPreset& preset,
    const HullMesh& hull,
    float throttle,
    float trim,
    float turnSteering,
    float settleSeconds,
    float turnSeconds) {
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(hull);

    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);

    FlatWaterSurface water;
    BoatInput input;
    const float dt = 1.0f / 120.0f;
    const int totalSteps = static_cast<int>((settleSeconds + turnSeconds) / dt);
    float turnStartHeading = 0.0f;
    float finalHeading = 0.0f;
    bool capturedTurnStart = false;

    for (int i = 0; i < totalSteps; ++i) {
        const float t = static_cast<float>(i) * dt;
        input.throttle = throttle;
        input.trim = trim;
        input.trimTabs = t < settleSeconds ? 0.10f : 0.0f;
        input.steering = t >= settleSeconds ? turnSteering : 0.0f;

        simulator.Step(controller, input, dt, water);
        const RigidBodyState& state = simulator.GetState();
        assert(StateIsFinite(state));

        if (t >= settleSeconds && !capturedTurnStart) {
            turnStartHeading = HeadingDegrees(state);
            capturedTurnStart = true;
        }
        finalHeading = HeadingDegrees(state);
    }

    assert(capturedTurnStart);
    return WrapSignedDegrees(finalHeading - turnStartHeading);
}

void TestBoatClassesTurnTheirHullHeading() {
    const BoatPreset speedboat = MakeReferenceSpeedboatPreset();
    assert(
        SimulatedHeadingChangeDegrees(
            speedboat,
            MakePlaningMonohullHull(speedboat.hullDimensions),
            0.92f,
            0.34f,
            0.70f,
            7.0f,
            7.0f) > 10.0f);

    const BoatPreset displacement = MakeReferenceDisplacementBoatPreset();
    assert(
        SimulatedHeadingChangeDegrees(
            displacement,
            MakePlaningMonohullHull(displacement.hullDimensions),
            0.90f,
            0.0f,
            0.75f,
            6.0f,
            8.0f) > 5.0f);

    const BoatPreset offshore = MakeOffshore47DeepVPreset();
    assert(
        SimulatedHeadingChangeDegrees(
            offshore,
            MakePlaningMonohullHull(offshore.hullDimensions),
            0.95f,
            0.26f,
            -0.65f,
            9.0f,
            8.0f) > 8.0f);

#if defined(BOATPHYSICS_ASSET_ROOT)
    const std::filesystem::path meshyPath =
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" /
        "meshy_model" /
        "boat_physics_hull.obj";
    const HullMesh meshyHull = LoadHullMeshFromObj(meshyPath);
    assert(!meshyHull.vertices.empty());
    assert(
        SimulatedHeadingChangeDegrees(
            offshore,
            meshyHull,
            0.95f,
            0.26f,
            -0.65f,
            9.0f,
            8.0f) > 8.0f);
#endif
}

void TestBoatClassesTurnWithSignedHeading() {
    const BoatPreset speedboat = MakeReferenceSpeedboatPreset();
    const HullMesh speedboatHull = MakePlaningMonohullHull(speedboat.hullDimensions);
    const float speedboatRight =
        SimulatedSignedHeadingDeltaDegrees(speedboat, speedboatHull, 0.92f, 0.34f, 0.70f, 7.0f, 7.0f);
    const float speedboatLeft =
        SimulatedSignedHeadingDeltaDegrees(speedboat, speedboatHull, 0.92f, 0.34f, -0.70f, 7.0f, 7.0f);
    assert(speedboatRight > 8.0f);
    assert(speedboatLeft < -8.0f);

    const BoatPreset displacement = MakeReferenceDisplacementBoatPreset();
    const HullMesh displacementHull = MakePlaningMonohullHull(displacement.hullDimensions);
    const float displacementRight =
        SimulatedSignedHeadingDeltaDegrees(displacement, displacementHull, 0.90f, 0.0f, 0.75f, 6.0f, 8.0f);
    const float displacementLeft =
        SimulatedSignedHeadingDeltaDegrees(displacement, displacementHull, 0.90f, 0.0f, -0.75f, 6.0f, 8.0f);
    assert(displacementRight > 4.0f);
    assert(displacementLeft < -4.0f);

    const BoatPreset offshore = MakeOffshore47DeepVPreset();
    const HullMesh offshoreHull = MakePlaningMonohullHull(offshore.hullDimensions);
    const float offshoreRight =
        SimulatedSignedHeadingDeltaDegrees(offshore, offshoreHull, 0.95f, 0.26f, 0.65f, 9.0f, 8.0f);
    const float offshoreLeft =
        SimulatedSignedHeadingDeltaDegrees(offshore, offshoreHull, 0.95f, 0.26f, -0.65f, 9.0f, 8.0f);
    assert(offshoreRight > 6.0f);
    assert(offshoreLeft < -6.0f);

#if defined(BOATPHYSICS_ASSET_ROOT)
    const std::filesystem::path meshyPath =
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" /
        "meshy_model" /
        "boat_physics_hull.obj";
    const HullMesh meshyHull = LoadHullMeshFromObj(meshyPath);
    assert(!meshyHull.vertices.empty());
    const float meshyRight =
        SimulatedSignedHeadingDeltaDegrees(offshore, meshyHull, 0.95f, 0.26f, 0.65f, 9.0f, 8.0f);
    const float meshyLeft =
        SimulatedSignedHeadingDeltaDegrees(offshore, meshyHull, 0.95f, 0.26f, -0.65f, 9.0f, 8.0f);
    assert(meshyRight > 6.0f);
    assert(meshyLeft < -6.0f);
#endif
}

void TestBuoyancyOnSubmergedTriangle() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakeSingleBottomTriangle(-1.0f));

    RigidBodyState body;
    FlatWaterSurface water;

    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 60.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();
    const float expectedArea = 2.0f;
    const float expectedBuoyancy = params.waterDensity * params.gravity * 1.0f * expectedArea;

    assert(ft.force.y > 0.0f);
    assert(Near(debug.buoyancyForce.y, expectedBuoyancy, expectedBuoyancy * 0.02f));
    assert(debug.submergedTriangleCount == 1);
    assert(IsFinite(debug.submergedCentroidWorld));
    assert(IsFinite(debug.centerOfBuoyancyWorld));
    assert(Near(debug.centerOfBuoyancyWorld.y, -1.0f, 0.01f));
}

void TestAeratedWaterReducesPanelLoads() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;
    params.aeratedWaterDensityLoss = 0.50f;

    RigidBodyState body;

    BoatHydroController clearController(params);
    clearController.SetHullMesh(MakeSingleBottomTriangle(-1.0f));
    FlatWaterSurface clearWater;
    clearController.ComputeForces(body, BoatInput{}, 1.0f / 60.0f, clearWater);
    const HydroDebugState clear = clearController.GetLastDebugState();

    BoatHydroController aeratedController(params);
    aeratedController.SetHullMesh(MakeSingleBottomTriangle(-1.0f));
    AeratedFlatWaterSurface aeratedWater;
    aeratedWater.aeration = 0.80f;
    aeratedController.ComputeForces(body, BoatInput{}, 1.0f / 60.0f, aeratedWater);
    const HydroDebugState aerated = aeratedController.GetLastDebugState();

    assert(Near(aerated.submergedAeration, 0.80f, 0.001f));
    assert(aerated.buoyancyForce.y < clear.buoyancyForce.y * 0.70f);
    assert(aerated.buoyancyForce.y > clear.buoyancyForce.y * 0.55f);
}

void TestForceCapTelemetryReportsClippedLoads() {
    BoatHydroParams uncappedParams;
    uncappedParams.maxHydroForcePerStep = 1.0e9f;

    BoatHydroController uncappedController(uncappedParams);
    uncappedController.SetHullMesh(MakeSingleBottomTriangle(-1.0f));

    RigidBodyState body;
    FlatWaterSurface water;
    uncappedController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState uncapped = uncappedController.GetLastDebugState();
    assert(uncapped.cappedForceCount == 0);
    assert(uncapped.cappedForceMagnitudeLost == 0.0f);

    BoatHydroParams cappedParams = uncappedParams;
    cappedParams.maxHydroForcePerStep = 250.0f;

    BoatHydroController cappedController(cappedParams);
    cappedController.SetHullMesh(MakeSingleBottomTriangle(-1.0f));
    cappedController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState capped = cappedController.GetLastDebugState();

    assert(capped.cappedForceCount > 0);
    assert(Near(capped.buoyancyForce.y, cappedParams.maxHydroForcePerStep, 0.01f));
    assert(capped.cappedForceMagnitudeLost > uncapped.buoyancyForce.y - cappedParams.maxHydroForcePerStep - 1.0f);
    assert(capped.maxForceCapRatio > 10.0f);
}

void TestTriangleClippingHalfSubmerged() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;

    HullMesh mesh;
    mesh.vertices = {
        Vec3(-1.0f, -1.0f, -1.0f),
        Vec3(1.0f, 1.0f, -1.0f),
        Vec3(0.0f, -1.0f, 1.0f),
    };
    mesh.indices = {0, 1, 2};

    BoatHydroController controller(params);
    controller.SetHullMesh(mesh);

    RigidBodyState body;
    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 60.0f, water);

    assert(ft.force.y > 0.0f);
    assert(controller.GetLastDebugState().submergedTriangleCount == 2);
    assert(controller.GetLastDebugState().submergedArea > 0.0f);
}

void TestBuoyancyUsesPressureWeightedCenter() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;

    HullMesh mesh;
    mesh.vertices = {
        Vec3(-1.0f, -1.0f, -1.0f),
        Vec3(1.0f, 0.0f, -1.0f),
        Vec3(0.0f, 0.0f, 1.0f),
    };
    // Outward normal points downward, so this acts like a sloped bottom panel.
    mesh.indices = {0, 1, 2};

    BoatHydroController controller(params);
    controller.SetHullMesh(mesh);

    RigidBodyState body;
    FlatWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    const Vec3 geometricCentroid = (mesh.vertices[0] + mesh.vertices[1] + mesh.vertices[2]) / 3.0f;
    assert(debug.centerOfBuoyancyWorld.x < geometricCentroid.x - 0.10f);
    assert(Near(debug.centerOfBuoyancyWorld.x, -0.25f, 0.04f));
    assert(Near(debug.centerOfBuoyancyWorld.y, -0.50f, 0.04f));
    assert(debug.buoyancyForce.y > 0.0f);
}

void TestPressureAndSlammingOpposeDownwardEntry() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;
    params.slammingStrength = 0.5f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakeSingleBottomTriangle(-0.5f));

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, -4.0f, 0.0f);

    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);

    assert(ft.force.y > 0.0f);
    assert(controller.GetLastDebugState().pressureDragForce.y > 0.0f);
    assert(controller.GetLastDebugState().slammingForce.y > 0.0f);
}

void TestSlammingIsTransientWaterEntry() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.slammingStrength = 0.5f;
    params.slammingSteadySubmergedScale = 0.05f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakeSingleBottomTriangle(-0.5f));

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, -4.0f, 0.0f);
    FlatWaterSurface water;

    body.position.y = 2.0f;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    assert(controller.GetLastDebugState().slammingForce.y == 0.0f);

    body.position.y = 0.0f;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState entryDebug = controller.GetLastDebugState();
    const float entrySlam = entryDebug.slammingForce.y;

    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState steadyDebug = controller.GetLastDebugState();
    const float steadySlam = steadyDebug.slammingForce.y;

    assert(entryDebug.slammingWetnessRate > 10.0f);
    assert(entrySlam > 0.0f);
    assert(steadySlam > 0.0f);
    assert(steadySlam < entrySlam * 0.20f);
    assert(steadyDebug.slammingWetnessRate == 0.0f);
}

struct EntrySlamMeasurement {
    float slamY = 0.0f;
    float deadriseFactor = 1.0f;
};

EntrySlamMeasurement MeasureEntrySlam(const BoatHydroParams& params, const HullMesh& mesh) {
    BoatHydroController controller(params);
    controller.SetHullMesh(mesh);

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, -4.0f, 0.0f);
    FlatWaterSurface water;

    body.position.y = 2.0f;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);

    body.position.y = 0.0f;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();
    return EntrySlamMeasurement{debug.slammingForce.y, debug.slammingDeadriseFactor};
}

void TestDeadriseSoftensSlammingImpact() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.5f;
    params.slammingSteadySubmergedScale = 0.0f;
    params.slammingDeadriseRelief = 0.55f;
    params.slammingDeadriseReferenceDegrees = 30.0f;

    BoatHydroParams flatParams = params;
    flatParams.deadriseDegrees = 0.0f;
    const EntrySlamMeasurement flat =
        MeasureEntrySlam(flatParams, MakeDeadriseBottomTriangle(-0.5f, 0.0f));

    BoatHydroParams deepVParams = params;
    deepVParams.deadriseDegrees = 30.0f;
    const EntrySlamMeasurement deepV =
        MeasureEntrySlam(deepVParams, MakeDeadriseBottomTriangle(-0.5f, 30.0f));

    assert(flat.slamY > 1000.0f);
    assert(Near(flat.deadriseFactor, 1.0f, 0.01f));
    assert(deepV.slamY > 0.0f);
    assert(deepV.slamY < flat.slamY * 0.70f);
    assert(deepV.deadriseFactor < flat.deadriseFactor * 0.60f);
}

void TestVerticalSidePanelsDoNotCreateUpwardSlamming() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.5f;
    params.slammingSteadySubmergedScale = 0.0f;
    params.deadriseDegrees = 0.0f;

    const EntrySlamMeasurement side = MeasureEntrySlam(params, MakeVerticalSideTriangle(-0.5f));
    assert(side.slamY == 0.0f);
    assert(Near(side.deadriseFactor, 1.0f, 0.01f));
}

void TestAddedMassOpposesHeaveAcceleration() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.slammingStrength = 0.0f;
    params.addedMassScale = 1.0f;
    params.addedMassMaxToWeight = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakeSingleBottomTriangle(-0.5f));

    RigidBodyState body;
    FlatWaterSurface water;

    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    assert(controller.GetLastDebugState().addedMassForce.y == 0.0f);

    body.linearVelocity = Vec3(0.0f, -1.0f, 0.0f);
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    assert(controller.GetLastDebugState().addedMassForce.y > 1000.0f);

    body.linearVelocity = Vec3(0.0f, 1.0f, 0.0f);
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    assert(controller.GetLastDebugState().addedMassForce.y < -1000.0f);
}

void TestThrustAppliedAtPropellerCreatesTorque() {
    BoatHydroParams params;
    params.maxThrust = 10000.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});

    RigidBodyState body;
    FlatWaterSurface water;
    BoatInput input;
    input.throttle = 1.0f;

    const ForceTorque ft = controller.ComputeForces(body, input, 1.0f / 60.0f, water);

    assert(ft.force.z > 0.0f);
    assert(std::abs(ft.torque.x) > 1.0f);
    assert(controller.GetLastDebugState().thrustForce.z > 0.0f);
    assert(controller.GetLastDebugState().engineRpm > params.engineIdleRpm);
    assert(controller.GetLastDebugState().propellerSubmersion > 0.9f);
    assert(controller.GetLastDebugState().propellerRps > 0.0f);
    assert(IsFinite(controller.GetLastDebugState().propellerPositionWorld));
    assert(Near(controller.GetLastDebugState().propellerPositionWorld.y, params.propellerLocalPosition.y, 0.01f));
}

void TestPropellerAdvanceRatioReducesThrustAtHighSpeed() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 5600.0f;
    params.engineMaxRpm = 5600.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.propellerDiameter = 0.36f;
    params.propellerPitch = 0.49f;
    params.propellerThrustCoefficient = 0.40f;

    FlatWaterSurface water;
    BoatInput input;
    input.throttle = 1.0f;

    RigidBodyState staticBody;
    BoatHydroController staticController(params);
    staticController.SetHullMesh(HullMesh{});
    staticController.ComputeForces(staticBody, input, 1.0f / 60.0f, water);
    const HydroDebugState staticDebug = staticController.GetLastDebugState();

    RigidBodyState fastBody;
    fastBody.linearVelocity = Vec3(0.0f, 0.0f, 30.0f);
    BoatHydroController fastController(params);
    fastController.SetHullMesh(HullMesh{});
    fastController.ComputeForces(fastBody, input, 1.0f / 60.0f, water);
    const HydroDebugState fastDebug = fastController.GetLastDebugState();

    assert(staticDebug.thrustForce.z > 1000.0f);
    assert(fastDebug.propellerAdvanceRatio > staticDebug.propellerAdvanceRatio);
    assert(fastDebug.thrustForce.z < staticDebug.thrustForce.z * 0.30f);
    assert(fastDebug.propellerDragForce.z < -100.0f);
    assert(Length(staticDebug.propellerDragForce) < 1.0f);
}

void TestAeratedWaterReducesPropellerBite() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 5600.0f;
    params.engineMaxRpm = 5600.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.propellerDiameter = 0.36f;
    params.propellerPitch = 0.49f;
    params.propellerThrustCoefficient = 0.40f;
    params.aeratedWaterDensityLoss = 0.25f;
    params.propellerAerationMaxThrustLoss = 0.45f;

    RigidBodyState body;
    BoatInput input;
    input.throttle = 1.0f;

    BoatHydroController clearController(params);
    clearController.SetHullMesh(HullMesh{});
    FlatWaterSurface clearWater;
    clearController.ComputeForces(body, input, 1.0f / 60.0f, clearWater);
    const HydroDebugState clear = clearController.GetLastDebugState();

    BoatHydroController aeratedController(params);
    aeratedController.SetHullMesh(HullMesh{});
    AeratedFlatWaterSurface aeratedWater;
    aeratedWater.aeration = 0.80f;
    aeratedController.ComputeForces(body, input, 1.0f / 60.0f, aeratedWater);
    const HydroDebugState aerated = aeratedController.GetLastDebugState();

    assert(Near(aerated.propellerAeration, 0.80f, 0.001f));
    assert(aerated.propellerSubmersion < clear.propellerSubmersion);
    assert(aerated.thrustForce.z < clear.thrustForce.z * 0.65f);
    assert(aerated.thrustForce.z > 0.0f);
}

void TestEngineLoadCouplingPullsRpmDownUnderStaticPropLoad() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 800.0f;
    params.engineMaxRpm = 5600.0f;
    params.engineResponse = 80.0f;
    params.enginePeakTorque = 170.0f;
    params.engineLoadCoupling = 1.0f;
    params.engineLoadRpmDropAtPeakTorque = 0.35f;
    params.engineMinLoadedRpmRatio = 0.45f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.propellerDiameter = 0.38f;
    params.propellerPitch = 0.50f;
    params.propellerThrustCoefficient = 0.42f;
    params.propellerTorqueCoefficient = 0.11f;
    params.propellerCavitationMaxThrustLoss = 0.0f;

    FlatWaterSurface water;
    RigidBodyState body;
    BoatInput input;
    input.throttle = 1.0f;

    BoatHydroController loadedController(params);
    loadedController.SetHullMesh(HullMesh{});
    for (int i = 0; i < 8; ++i) {
        loadedController.ComputeForces(body, input, 1.0f / 60.0f, water);
    }
    const HydroDebugState loaded = loadedController.GetLastDebugState();

    BoatHydroParams legacyParams = params;
    legacyParams.engineLoadCoupling = 0.0f;
    BoatHydroController legacyController(legacyParams);
    legacyController.SetHullMesh(HullMesh{});
    for (int i = 0; i < 8; ++i) {
        legacyController.ComputeForces(body, input, 1.0f / 60.0f, water);
    }
    const HydroDebugState legacy = legacyController.GetLastDebugState();

    assert(loaded.engineLoadRatio > 1.0f);
    assert(loaded.engineLoadRpmDrop > 500.0f);
    assert(loaded.engineRpm < legacy.engineRpm - 700.0f);
    assert(loaded.thrustForce.z < legacy.thrustForce.z * 0.75f);
    assert(loaded.propellerShaftTorque > 100.0f);
}

void TestNeutralPropellerWindmillingDragOpposesCoast() {
    BoatHydroParams params;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 800.0f;
    params.engineMaxRpm = 5600.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.propellerDiameter = 0.36f;
    params.propellerWindmillingDragCoefficient = 0.08f;
    params.propellerWindmillingStartSpeed = 0.5f;
    params.propellerDragMaxToWeight = 0.0f;

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);
    FlatWaterSurface water;
    BoatInput input;

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});
    const ForceTorque ft = controller.ComputeForces(body, input, 1.0f / 60.0f, water);
    const HydroDebugState debug = controller.GetLastDebugState();

    assert(debug.engineRpm == params.engineIdleRpm);
    assert(debug.propellerSubmersion > 0.9f);
    assert(debug.propellerAdvanceRatio > 1.0f);
    assert(Length(debug.thrustForce) < 1.0f);
    assert(debug.propellerDragForce.z < -300.0f);
    assert(ft.force.z < -300.0f);
}

void TestPropellerCavitationReducesHighLoadStaticThrust() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 5200.0f;
    params.engineMaxRpm = 5200.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.propellerDiameter = 0.36f;
    params.propellerPitch = 0.49f;
    params.propellerThrustCoefficient = 0.45f;
    params.propellerCavitationLoadThreshold = 0.20f;
    params.propellerCavitationThrottleThreshold = 0.20f;
    params.propellerCavitationAttackRate = 100.0f;
    params.propellerCavitationRecoveryRate = 100.0f;
    params.propellerCavitationMaxThrustLoss = 0.50f;

    FlatWaterSurface water;
    RigidBodyState body;
    BoatInput input;
    input.throttle = 1.0f;

    BoatHydroController cavitatingController(params);
    cavitatingController.SetHullMesh(HullMesh{});
    cavitatingController.ComputeForces(body, input, 1.0f / 60.0f, water);
    const HydroDebugState cavitating = cavitatingController.GetLastDebugState();

    BoatHydroParams noLossParams = params;
    noLossParams.propellerCavitationMaxThrustLoss = 0.0f;
    BoatHydroController noLossController(noLossParams);
    noLossController.SetHullMesh(HullMesh{});
    noLossController.ComputeForces(body, input, 1.0f / 60.0f, water);
    const HydroDebugState noLoss = noLossController.GetLastDebugState();

    assert(cavitating.propellerCavitation > 0.70f);
    assert(noLoss.thrustForce.z > 1000.0f);
    assert(cavitating.thrustForce.z < noLoss.thrustForce.z * 0.70f);
    assert(cavitating.propellerVentilation < 0.01f);
}

void TestPropellerWalkCreatesLowSpeedReverseYaw() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 4600.0f;
    params.engineMaxRpm = 4600.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.propellerDiameter = 0.36f;
    params.propellerThrustCoefficient = 0.40f;
    params.reverseThrustScale = 1.0f;
    params.propellerWalkSideForceScale = 0.20f;
    params.propellerWalkReverseMultiplier = 2.0f;
    params.propellerWalkSpeedFade = 2.0f;
    params.propellerWalkDirection = 1.0f;

    FlatWaterSurface water;
    BoatInput input;
    input.throttle = -1.0f;

    RigidBodyState slowBody;
    BoatHydroController slowController(params);
    slowController.SetHullMesh(HullMesh{});
    const ForceTorque slow = slowController.ComputeForces(slowBody, input, 1.0f / 60.0f, water);
    const HydroDebugState slowDebug = slowController.GetLastDebugState();

    RigidBodyState fastBody;
    fastBody.linearVelocity = Vec3(0.0f, 0.0f, -12.0f);
    BoatHydroController fastController(params);
    fastController.SetHullMesh(HullMesh{});
    fastController.ComputeForces(fastBody, input, 1.0f / 60.0f, water);
    const HydroDebugState fastDebug = fastController.GetLastDebugState();

    assert(slowDebug.thrustForce.z < -1000.0f);
    assert(slowDebug.propellerWalkForce.x < -100.0f);
    assert(slow.torque.y > 100.0f);
    assert(Length(fastDebug.propellerWalkForce) < Length(slowDebug.propellerWalkForce) * 0.10f);
}

void TestCounterRotatingTwinPropellersCancelWalkAndRollTorque() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 4800.0f;
    params.engineMaxRpm = 4800.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerTwinSeparation = 1.8f;
    params.propellerFullSubmersionDepth = 0.1f;
    params.propellerDiameter = 0.38f;
    params.propellerThrustCoefficient = 0.42f;
    params.propellerTorqueCoefficient = 0.10f;
    params.propellerTorqueRollScale = 1.0f;
    params.propellerWalkSideForceScale = 0.22f;
    params.propellerWalkSpeedFade = 8.0f;
    params.propellerCounterRotatingPair = false;

    FlatWaterSurface water;
    BoatInput input;
    input.throttle = 1.0f;
    RigidBodyState body;

    BoatHydroController sameHandController(params);
    sameHandController.SetHullMesh(HullMesh{});
    sameHandController.ComputeForces(body, input, 1.0f / 60.0f, water);
    const HydroDebugState sameHand = sameHandController.GetLastDebugState();

    BoatHydroParams counterParams = params;
    counterParams.propellerCounterRotatingPair = true;
    BoatHydroController counterController(counterParams);
    counterController.SetHullMesh(HullMesh{});
    counterController.ComputeForces(body, input, 1.0f / 60.0f, water);
    const HydroDebugState counter = counterController.GetLastDebugState();

    assert(sameHand.propellerDriveCount == 2);
    assert(counter.propellerDriveCount == 2);
    assert(Near(counter.propellerDriveSeparation, params.propellerTwinSeparation, 0.001f));
    assert(counter.thrustForce.z > sameHand.thrustForce.z * 0.98f);
    assert(counter.thrustForce.z < sameHand.thrustForce.z * 1.02f);
    assert(Length(sameHand.propellerWalkForce) > 100.0f);
    assert(Length(counter.propellerWalkForce) < Length(sameHand.propellerWalkForce) * 0.05f);
    assert(Length(sameHand.propellerTorque) > 1.0f);
    assert(Length(counter.propellerTorque) < Length(sameHand.propellerTorque) * 0.05f);
}

void TestPropellerVentilationBuildsAndRecoversOverTime() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 4800.0f;
    params.engineMaxRpm = 4800.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.30f;
    params.propellerDiameter = 0.36f;
    params.propellerThrustCoefficient = 0.42f;
    params.propellerVentilationAttackRate = 20.0f;
    params.propellerVentilationRecoveryRate = 0.8f;
    params.propellerVentilationMaxThrustLoss = 0.75f;

    RigidBodyState body;
    BoatInput input;
    input.throttle = 1.0f;
    input.trim = 0.7f;

    FlatWaterSurface shallowWater;
    shallowWater.height = -0.48f;
    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});
    for (int i = 0; i < 40; ++i) {
        controller.ComputeForces(body, input, 1.0f / 120.0f, shallowWater);
    }
    const HydroDebugState ventilated = controller.GetLastDebugState();

    FlatWaterSurface deepWater;
    deepWater.height = 0.0f;
    controller.ComputeForces(body, input, 1.0f / 120.0f, deepWater);
    const HydroDebugState firstDeep = controller.GetLastDebugState();

    BoatHydroController freshDeepController(params);
    freshDeepController.SetHullMesh(HullMesh{});
    freshDeepController.ComputeForces(body, input, 1.0f / 120.0f, deepWater);
    const HydroDebugState freshDeep = freshDeepController.GetLastDebugState();

    for (int i = 0; i < 360; ++i) {
        controller.ComputeForces(body, input, 1.0f / 120.0f, deepWater);
    }
    const HydroDebugState recovered = controller.GetLastDebugState();

    assert(ventilated.propellerVentilation > 0.60f);
    assert(firstDeep.propellerVentilation > 0.50f);
    assert(firstDeep.thrustForce.z < freshDeep.thrustForce.z * 0.70f);
    assert(recovered.propellerVentilation < firstDeep.propellerVentilation * 0.25f);
    assert(recovered.thrustForce.z > firstDeep.thrustForce.z);
}

void TestPropTrimChangesPitchTorqueDirection() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 5600.0f;
    params.engineMaxRpm = 5600.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.maxPropTrimRadians = Radians(18.0f);

    RigidBodyState body;
    FlatWaterSurface water;

    BoatInput downInput;
    downInput.throttle = 1.0f;
    downInput.trim = -1.0f;

    BoatInput upInput;
    upInput.throttle = 1.0f;
    upInput.trim = 1.0f;

    BoatHydroController downController(params);
    BoatHydroController upController(params);
    downController.SetHullMesh(HullMesh{});
    upController.SetHullMesh(HullMesh{});

    const ForceTorque down = downController.ComputeForces(body, downInput, 1.0f / 60.0f, water);
    const ForceTorque up = upController.ComputeForces(body, upInput, 1.0f / 60.0f, water);

    assert(downController.GetLastDebugState().thrustForce.z > 0.0f);
    assert(upController.GetLastDebugState().thrustForce.z > 0.0f);
    assert(up.torque.x < down.torque.x);
}

void TestReverseSteeringScaleReducesVectoredThrustYaw() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.engineIdleRpm = 4600.0f;
    params.engineMaxRpm = 4600.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.5f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.maxSteeringAngleRadians = Radians(28.0f);
    params.reverseThrustScale = 1.0f;
    params.propellerWalkSideForceScale = 0.0f;

    RigidBodyState body;
    FlatWaterSurface water;
    BoatInput input;
    input.throttle = -1.0f;
    input.steering = 1.0f;

    BoatHydroParams fullSteerParams = params;
    fullSteerParams.reverseSteeringScale = 1.0f;
    BoatHydroController fullSteer(fullSteerParams);
    fullSteer.SetHullMesh(HullMesh{});
    const ForceTorque full = fullSteer.ComputeForces(body, input, 1.0f / 120.0f, water);

    BoatHydroParams reducedSteerParams = params;
    reducedSteerParams.reverseSteeringScale = 0.35f;
    BoatHydroController reducedSteer(reducedSteerParams);
    reducedSteer.SetHullMesh(HullMesh{});
    const ForceTorque reduced = reducedSteer.ComputeForces(body, input, 1.0f / 120.0f, water);

    assert(fullSteer.GetLastDebugState().thrustForce.z < -1000.0f);
    assert(std::abs(reduced.torque.y) < std::abs(full.torque.y) * 0.55f);
    assert(std::abs(reduced.force.z) > std::abs(full.force.z) * 0.95f);
}

void TestControlSurfaceSteeringProducesYawTorque() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;

    HydroControlSurface rudder;
    rudder.localPosition = Vec3(0.0f, -0.6f, -2.0f);
    rudder.localChordDirection = Vec3::Forward();
    rudder.localSpanAxis = Vec3::Up();
    rudder.area = 0.25f;
    rudder.steeringInfluence = 1.0f;
    rudder.maxDeflectionRadians = Radians(25.0f);
    params.controlSurfaces.push_back(rudder);

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);

    FlatWaterSurface water;
    BoatInput input;
    input.steering = 1.0f;

    const ForceTorque ft = controller.ComputeForces(body, input, 1.0f / 120.0f, water);

    assert(controller.GetLastDebugState().controlSurfaceForce.x < -100.0f);
    assert(controller.GetLastDebugState().controlSurfaceForce.z < 0.0f);
    assert(ft.torque.y > 100.0f);
    assert(controller.GetLastDebugState().turnBankingTorque.z < -10.0f);
}

void TestPropWashGivesRudderAuthorityAtLowSpeed() {
    BoatHydroParams params;
    params.maxThrust = 1.0e9f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.engineIdleRpm = 4200.0f;
    params.engineMaxRpm = 4200.0f;
    params.engineResponse = 100.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.55f, -1.0f);
    params.propellerFullSubmersionDepth = 0.1f;
    params.propellerDiameter = 0.36f;
    params.propellerThrustCoefficient = 0.40f;
    params.propellerWashControlSurfaceScale = 0.80f;
    params.propellerWashRadius = 0.70f;
    params.propellerWashLength = 1.50f;

    HydroControlSurface rudder;
    rudder.localPosition = Vec3(0.0f, -0.55f, -1.45f);
    rudder.localChordDirection = Vec3::Forward();
    rudder.localSpanAxis = Vec3::Up();
    rudder.area = 0.20f;
    rudder.steeringInfluence = 1.0f;
    rudder.maxDeflectionRadians = Radians(25.0f);
    rudder.fullSubmersionDepth = 0.10f;
    params.controlSurfaces.push_back(rudder);

    RigidBodyState body;
    FlatWaterSurface water;
    BoatInput input;
    input.throttle = 1.0f;
    input.steering = 1.0f;

    BoatHydroParams noWashParams = params;
    noWashParams.propellerWashControlSurfaceScale = 0.0f;
    BoatHydroController noWashController(noWashParams);
    noWashController.SetHullMesh(HullMesh{});
    noWashController.ComputeForces(body, input, 1.0f / 120.0f, water);

    BoatHydroController washController(params);
    washController.SetHullMesh(HullMesh{});
    washController.ComputeForces(body, input, 1.0f / 120.0f, water);

    assert(Length(noWashController.GetLastDebugState().controlSurfaceForce) < 1.0f);
    assert(washController.GetLastDebugState().propellerWashSpeed > 1.0f);
    assert(washController.GetLastDebugState().controlSurfaceForce.x < -100.0f);
}

void TestPropWashVisualCueTracksPropTelemetry() {
    RigidBodyState body;
    body.mass = 1200.0f;

    BoatHydroParams params;
    params.gravity = 10.0f;
    params.propellerLocalPosition = Vec3(0.0f, -0.45f, -2.0f);
    params.propellerDiameter = 0.40f;
    params.propellerWashRadius = 0.65f;
    params.propellerWashMaxSpeed = 16.0f;

    HydroDebugState idle;
    idle.propellerPositionWorld = Vec3(0.0f, -0.45f, -2.0f);
    const PropWashVisualCue idleCue =
        ComputePropWashVisualCue(body, idle, params, 6.5f);
    assert(idleCue.intensity < 0.001f);

    HydroDebugState ahead;
    ahead.thrustForce = Vec3(0.0f, 0.0f, 4200.0f);
    ahead.propellerPositionWorld = Vec3(0.0f, -0.45f, -2.0f);
    ahead.propellerWashSpeed = 11.0f;
    ahead.propellerSubmersion = 0.92f;
    ahead.propellerDriveCount = 2;
    ahead.propellerDriveSeparation = 1.55f;
    const PropWashVisualCue aheadCue =
        ComputePropWashVisualCue(body, ahead, params, 6.5f);
    assert(aheadCue.intensity > 0.25f);
    assert(aheadCue.surfaceFoamIntensity > 0.20f);
    assert(aheadCue.driveCount == 2);
    assert(Near(aheadCue.driveSeparation, 1.55f, 0.001f));
    assert(Dot(aheadCue.directionWorld, Vec3::Forward()) < -0.95f);
    assert(aheadCue.foamStretch > 2.0f);

    HydroDebugState ventilated = ahead;
    ventilated.propellerVentilation = 0.85f;
    const PropWashVisualCue ventilatedCue =
        ComputePropWashVisualCue(body, ventilated, params, 6.5f);
    assert(ventilatedCue.airborneSprayIntensity > aheadCue.airborneSprayIntensity);

    HydroDebugState reverse = ahead;
    reverse.thrustForce = Vec3(0.0f, 0.0f, -4200.0f);
    const PropWashVisualCue reverseCue =
        ComputePropWashVisualCue(body, reverse, params, 6.5f);
    assert(Dot(reverseCue.directionWorld, Vec3::Forward()) > 0.95f);
}

void TestBowImpactVisualCueTracksBowTelemetry() {
    RigidBodyState body;
    body.mass = 1400.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 14.0f);

    BoatHydroParams params;
    params.gravity = 10.0f;
    params.beam = 2.4f;
    params.bowFlareProbeHeight = 0.28f;

    HydroDebugState idle;
    idle.speedThroughWater = 14.0f;
    idle.horizontalThroughWaterVelocity = Vec3(0.0f, 0.0f, 14.0f);
    const BowImpactVisualCue idleCue =
        ComputeBowImpactVisualCue(body, idle, params, 7.0f);
    assert(idleCue.intensity < 0.001f);

    HydroDebugState impact = idle;
    impact.bowImpactEngagement = 0.82f;
    impact.bowImpactForce = Vec3(0.0f, 2800.0f, -3200.0f);
    const BowImpactVisualCue impactCue =
        ComputeBowImpactVisualCue(body, impact, params, 7.0f);
    assert(impactCue.intensity > 0.45f);
    assert(impactCue.airborneSprayIntensity > 0.25f);
    assert(impactCue.surfaceFoamIntensity > 0.20f);
    assert(Dot(impactCue.directionWorld, Vec3::Forward()) > 0.95f);
    assert(Dot(impactCue.rightWorld, Vec3::Right()) > 0.95f);
    assert(impactCue.originWorld.z > 3.0f);
    assert(impactCue.plumeWidth > 0.8f);
    assert(impactCue.foamStretch > 2.0f);

    HydroDebugState flare = idle;
    flare.bowFlareImmersion = 0.65f;
    flare.bowFlareForce = Vec3(0.0f, 4200.0f, -1200.0f);
    const BowImpactVisualCue flareCue =
        ComputeBowImpactVisualCue(body, flare, params, 7.0f);
    assert(flareCue.intensity > 0.25f);
    assert(flareCue.surfaceFoamIntensity > idleCue.surfaceFoamIntensity + 0.20f);
}

HydroDebugState MakeActiveWaterVfxDebug() {
    HydroDebugState debug;
    debug.submergedArea = 3.2f;
    debug.planingAreaRatio = 0.12f;
    debug.planingVentilation = 0.30f;
    debug.speed = 14.0f;
    debug.speedThroughWater = 14.0f;
    debug.speedOverGround = 14.0f;
    debug.horizontalThroughWaterVelocity = Vec3(0.0f, 0.0f, 14.0f);
    debug.slipAngleDegrees = 9.0f;
    debug.chineRailEngagement = 0.45f;
    debug.slammingForce = Vec3(0.0f, 5200.0f, -1100.0f);
    debug.bowImpactEngagement = 0.74f;
    debug.bowImpactForce = Vec3(0.0f, 3200.0f, -4200.0f);
    debug.bowFlareImmersion = 0.35f;
    debug.thrustForce = Vec3(0.0f, 0.0f, 5200.0f);
    debug.propellerPositionWorld = Vec3(0.0f, -0.45f, -2.4f);
    debug.propellerDriveCount = 1;
    debug.propellerSubmersion = 0.90f;
    debug.propellerWashSpeed = 11.5f;
    debug.propellerCavitation = 0.12f;
    return debug;
}

BoatWaterVfxInput MakeWaterVfxInput(
    const RigidBodyState& body,
    const HydroDebugState& debug,
    const BoatHydroParams& params,
    const IWaterSurface& water,
    const Vec3& cameraPosition,
    const OpenWaterWaveSurface* wakeSurface = nullptr) {
    BoatWaterVfxInput input;
    input.body = &body;
    input.hydro = &debug;
    input.params = &params;
    input.water = &water;
    input.wakeSurface = wakeSurface;
    input.cameraPosition = cameraPosition;
    input.fixedDt = 1.0f / 60.0f;
    input.hullLength = 6.5f;
    input.beam = 2.3f;
    input.visible = true;
    return input;
}

bool HasWaterVfxEvent(const BoatWaterVfxSystem& vfx, BoatWaterEffectKind kind) {
    return std::any_of(
        vfx.GetEvents().begin(),
        vfx.GetEvents().end(),
        [&](const BoatWaterEffectEvent& event) {
            return event.kind == kind;
        });
}

void TestBoatWaterVfxSystemUsesBudgetsAndReportsDrops() {
    BoatWaterVfxProfile profile;
    profile.maxFoamPatches = 2;
    profile.maxSprayParticles = 2;
    profile.maxRipplePatches = 1;
    profile.maxFrameCommands = 3;

    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    params.beam = 2.3f;
    params.propellerWashRadius = 0.7f;
    FlatWaterSurface water;
    const HydroDebugState debug = MakeActiveWaterVfxDebug();

    OpenWaterWaveSurface wakeWater;
    WakePulse wake;
    wake.origin = Vec3(0.0f, 0.0f, -3.0f);
    wake.direction = Vec3(0.0f, 0.0f, -1.0f);
    wake.amplitude = 0.08f;
    wakeWater.AddWakePulse(wake);

    BoatWaterVfxSystem vfx(profile);
    vfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 8.0f, -18.0f), &wakeWater));

    assert(vfx.GetFoamPatches().size() <= profile.maxFoamPatches);
    assert(vfx.GetSprayParticles().size() <= profile.maxSprayParticles);
    assert(vfx.GetRipplePatches().size() <= profile.maxRipplePatches);
    assert(vfx.GetStats().commandCount <= profile.maxFrameCommands);
    assert(vfx.GetStats().budgetPressure <= 1.0f);
    assert(vfx.GetStats().droppedFrameCommands > 0 || vfx.GetStats().droppedFoamPatches > 0);
}

void TestBoatWaterVfxSystemLodGatesDetailedAndLowWake() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    FlatWaterSurface water;
    const HydroDebugState debug = MakeActiveWaterVfxDebug();

    BoatWaterVfxSystem nearVfx;
    nearVfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f)));
    assert(nearVfx.GetStats().lod == BoatWaterVfxLod::Near);
    assert(!nearVfx.GetFoamPatches().empty());
    assert(!nearVfx.GetSprayParticles().empty());

    BoatWaterVfxSystem midVfx;
    midVfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 0.0f, -150.0f)));
    assert(midVfx.GetStats().lod == BoatWaterVfxLod::Mid);
    assert(midVfx.GetLowLodWakeState().active == false);
    assert(midVfx.GetSprayParticles().empty());

    BoatWaterVfxSystem lowVfx;
    lowVfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 0.0f, -300.0f)));
    assert(lowVfx.GetStats().lod == BoatWaterVfxLod::Low);
    assert(lowVfx.GetLowLodWakeState().active);
    assert(HasWaterVfxEvent(lowVfx, BoatWaterEffectKind::LowLodWake));
    assert(lowVfx.GetFoamPatches().empty());
    assert(lowVfx.GetSprayParticles().empty());

    BoatWaterVfxSystem farVfx;
    farVfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 0.0f, -450.0f)));
    assert(farVfx.GetStats().lod == BoatWaterVfxLod::Far);
    assert(farVfx.GetEvents().empty());
}

void TestBoatWaterVfxSystemFeatureTogglesAreIsolated() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    params.propellerWashRadius = 0.7f;
    FlatWaterSurface water;
    const HydroDebugState debug = MakeActiveWaterVfxDebug();
    const Vec3 camera(0.0f, 7.0f, -18.0f);

    BoatWaterVfxSystem enabled;
    enabled.Update(MakeWaterVfxInput(body, debug, params, water, camera));
    assert(HasWaterVfxEvent(enabled, BoatWaterEffectKind::Bow));
    assert(HasWaterVfxEvent(enabled, BoatWaterEffectKind::Propeller));
    assert(!enabled.GetFoamSplats().empty());
    assert(!enabled.GetDisturbanceImpulses().empty());

    BoatWaterVfxProfile noBow;
    noBow.bow.enabled = false;
    BoatWaterVfxSystem bowDisabled(noBow);
    bowDisabled.Update(MakeWaterVfxInput(body, debug, params, water, camera));
    assert(!HasWaterVfxEvent(bowDisabled, BoatWaterEffectKind::Bow));
    assert(HasWaterVfxEvent(bowDisabled, BoatWaterEffectKind::Propeller));

    BoatWaterVfxProfile noProp;
    noProp.propeller.enabled = false;
    BoatWaterVfxSystem propDisabled(noProp);
    propDisabled.Update(MakeWaterVfxInput(body, debug, params, water, camera));
    assert(!HasWaterVfxEvent(propDisabled, BoatWaterEffectKind::Propeller));
    assert(HasWaterVfxEvent(propDisabled, BoatWaterEffectKind::Bow));

    BoatWaterVfxProfile noFoam;
    noFoam.dynamicFoam.enabled = false;
    BoatWaterVfxSystem foamDisabled(noFoam);
    foamDisabled.Update(MakeWaterVfxInput(body, debug, params, water, camera));
    assert(foamDisabled.GetFoamSplats().empty());

    BoatWaterVfxProfile noDisturbance;
    noDisturbance.dynamicDisturbance.enabled = false;
    BoatWaterVfxSystem disturbanceDisabled(noDisturbance);
    disturbanceDisabled.Update(MakeWaterVfxInput(body, debug, params, water, camera));
    assert(disturbanceDisabled.GetDisturbanceImpulses().empty());

    BoatWaterVfxProfile noRipple;
    noRipple.ripple.enabled = false;
    OpenWaterWaveSurface wakeWater;
    WakePulse wake;
    wake.origin = Vec3(0.0f, 0.0f, -3.0f);
    wake.direction = Vec3(0.0f, 0.0f, -1.0f);
    wake.amplitude = 0.08f;
    wakeWater.AddWakePulse(wake);
    BoatWaterVfxSystem rippleDisabled(noRipple);
    rippleDisabled.Update(MakeWaterVfxInput(body, debug, params, water, camera, &wakeWater));
    assert(rippleDisabled.GetRipplePatches().empty());
    assert(!HasWaterVfxEvent(rippleDisabled, BoatWaterEffectKind::WakeRipple));
}

void TestBoatWaterVfxSystemEntryExitEventsAreOneShot() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    HydroDebugState debug;
    debug.speedThroughWater = 4.0f;
    debug.horizontalThroughWaterVelocity = Vec3(0.0f, 0.0f, 4.0f);
    FlatWaterSurface water;

    BoatWaterVfxSystem vfx;
    water.height = -2.0f;
    vfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f)));
    assert(!HasWaterVfxEvent(vfx, BoatWaterEffectKind::Entry));

    water.height = 0.20f;
    vfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f)));
    assert(HasWaterVfxEvent(vfx, BoatWaterEffectKind::Entry));

    vfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f)));
    assert(!HasWaterVfxEvent(vfx, BoatWaterEffectKind::Entry));
    assert(!HasWaterVfxEvent(vfx, BoatWaterEffectKind::Exit));

    water.height = -2.0f;
    vfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f)));
    assert(HasWaterVfxEvent(vfx, BoatWaterEffectKind::Exit));
}

void TestBoatWaterVfxSystemPropWashUsesSubmersionAndVentilation() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    params.propellerWashRadius = 0.7f;
    FlatWaterSurface water;
    HydroDebugState clear = MakeActiveWaterVfxDebug();
    clear.bowImpactEngagement = 0.0f;
    clear.bowImpactForce = Vec3::Zero();

    BoatWaterVfxSystem clearVfx;
    clearVfx.Update(MakeWaterVfxInput(body, clear, params, water, Vec3(0.0f, 7.0f, -18.0f)));
    assert(HasWaterVfxEvent(clearVfx, BoatWaterEffectKind::Propeller));
    assert(!clearVfx.GetFoamPatches().empty());

    HydroDebugState ventilated = clear;
    ventilated.propellerVentilation = 0.88f;
    BoatWaterVfxSystem ventilatedVfx;
    ventilatedVfx.Update(MakeWaterVfxInput(body, ventilated, params, water, Vec3(0.0f, 7.0f, -18.0f)));
    assert(ventilatedVfx.GetSprayParticles().size() >= clearVfx.GetSprayParticles().size());

    HydroDebugState dry = clear;
    dry.propellerSubmersion = 0.0f;
    dry.propellerWashSpeed = 0.0f;
    BoatWaterVfxSystem dryVfx;
    dryVfx.Update(MakeWaterVfxInput(body, dry, params, water, Vec3(0.0f, 7.0f, -18.0f)));
    assert(!HasWaterVfxEvent(dryVfx, BoatWaterEffectKind::Propeller));
}

void TestBoatWaterVfxSystemWakePulsesEmitRippleCommands() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    OpenWaterWaveSurface water;
    HydroDebugState debug = MakeActiveWaterVfxDebug();

    WakePulse wake;
    wake.origin = Vec3(0.0f, 0.0f, -3.2f);
    wake.direction = Vec3(0.0f, 0.0f, -1.0f);
    wake.amplitude = 0.08f;
    wake.halfWidth = 1.5f;
    wake.lifetime = 8.0f;
    water.AddWakePulse(wake);

    BoatWaterVfxSystem vfx;
    vfx.Update(MakeWaterVfxInput(body, debug, params, water, Vec3(0.0f, 7.0f, -18.0f), &water));
    assert(!vfx.GetRipplePatches().empty());
    assert(HasWaterVfxEvent(vfx, BoatWaterEffectKind::WakeRipple));
    assert(!vfx.GetDisturbanceImpulses().empty());
}

void TestBoatWaterVfxSystemIsDeterministicForSameInputSequence() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    params.propellerWashRadius = 0.7f;
    FlatWaterSurface water;
    const HydroDebugState debug = MakeActiveWaterVfxDebug();
    const Vec3 camera(0.0f, 7.0f, -18.0f);

    BoatWaterVfxSystem a;
    BoatWaterVfxSystem b;
    for (int i = 0; i < 3; ++i) {
        BoatWaterVfxInput input = MakeWaterVfxInput(body, debug, params, water, camera);
        input.timeSeconds = static_cast<float>(i) / 60.0f;
        a.Update(input);
        b.Update(input);
    }

    assert(a.GetFoamPatches().size() == b.GetFoamPatches().size());
    assert(a.GetSprayParticles().size() == b.GetSprayParticles().size());
    assert(a.GetRipplePatches().size() == b.GetRipplePatches().size());
    assert(a.GetStats().commandCount == b.GetStats().commandCount);
    assert(!a.GetFoamPatches().empty());
    assert(Near(a.GetFoamPatches().front().position.x, b.GetFoamPatches().front().position.x, 1.0e-5f));
    assert(Near(a.GetFoamPatches().front().position.z, b.GetFoamPatches().front().position.z, 1.0e-5f));
}

void TestControlSurfaceVentilationReducesNearSurfaceLift() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;

    HydroControlSurface rudder;
    rudder.localPosition = Vec3(0.0f, -0.15f, -2.0f);
    rudder.localChordDirection = Vec3::Forward();
    rudder.localSpanAxis = Vec3::Up();
    rudder.area = 0.40f;
    rudder.liftSlope = 4.0f;
    rudder.maxLiftCoefficient = 1.2f;
    rudder.inducedDragScale = 0.15f;
    rudder.steeringInfluence = 1.0f;
    rudder.maxDeflectionRadians = Radians(26.0f);
    rudder.fullSubmersionDepth = 0.30f;
    rudder.ventilationSpeed = 4.0f;
    rudder.ventilationAngleRadians = Radians(4.0f);
    rudder.ventilationMaxLiftLoss = 0.70f;
    rudder.ventilationDragScale = 0.60f;
    rudder.ventilationAttackRate = 24.0f;
    rudder.ventilationRecoveryRate = 2.0f;
    params.controlSurfaces.push_back(rudder);

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 15.0f);

    FlatWaterSurface water;
    BoatInput input;
    input.steering = 1.0f;

    BoatHydroParams disabledParams = params;
    disabledParams.controlSurfaces[0].ventilationMaxLiftLoss = 0.0f;
    disabledParams.controlSurfaces[0].ventilationDragScale = 0.0f;
    BoatHydroController disabled(disabledParams);
    disabled.SetHullMesh(HullMesh{});
    for (int i = 0; i < 45; ++i) {
        disabled.ComputeForces(body, input, 1.0f / 120.0f, water);
    }
    const HydroDebugState disabledDebug = disabled.GetLastDebugState();

    BoatHydroController ventilated(params);
    ventilated.SetHullMesh(HullMesh{});
    for (int i = 0; i < 45; ++i) {
        ventilated.ComputeForces(body, input, 1.0f / 120.0f, water);
    }
    const HydroDebugState ventilatedDebug = ventilated.GetLastDebugState();

    assert(ventilatedDebug.controlSurfaceVentilation > 0.10f);
    assert(std::abs(ventilatedDebug.controlSurfaceForce.x) < std::abs(disabledDebug.controlSurfaceForce.x) * 0.80f);
    assert(std::abs(ventilatedDebug.controlSurfaceForce.z) > std::abs(disabledDebug.controlSurfaceForce.z) * 1.20f);
}

void TestAeratedWaterReducesControlSurfaceAuthority() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.aeratedWaterDensityLoss = 0.20f;

    HydroControlSurface rudder;
    rudder.localPosition = Vec3(0.0f, -0.60f, -2.0f);
    rudder.localChordDirection = Vec3::Forward();
    rudder.localSpanAxis = Vec3::Up();
    rudder.area = 0.35f;
    rudder.liftSlope = 4.0f;
    rudder.maxLiftCoefficient = 1.2f;
    rudder.dragCoefficient = 0.08f;
    rudder.inducedDragScale = 0.12f;
    rudder.steeringInfluence = 1.0f;
    rudder.maxDeflectionRadians = Radians(25.0f);
    rudder.fullSubmersionDepth = 0.20f;
    rudder.ventilationMaxLiftLoss = 0.0f;
    rudder.ventilationDragScale = 0.0f;
    rudder.aerationMaxLiftLoss = 0.50f;
    rudder.aerationDragScale = 0.80f;
    params.controlSurfaces.push_back(rudder);

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);

    BoatInput input;
    input.steering = 1.0f;

    BoatHydroController clearController(params);
    clearController.SetHullMesh(HullMesh{});
    FlatWaterSurface clearWater;
    clearController.ComputeForces(body, input, 1.0f / 120.0f, clearWater);
    const HydroDebugState clear = clearController.GetLastDebugState();

    BoatHydroController aeratedController(params);
    aeratedController.SetHullMesh(HullMesh{});
    AeratedFlatWaterSurface aeratedWater;
    aeratedWater.aeration = 0.80f;
    aeratedController.ComputeForces(body, input, 1.0f / 120.0f, aeratedWater);
    const HydroDebugState aerated = aeratedController.GetLastDebugState();

    assert(Near(aerated.controlSurfaceAeration, 0.80f, 0.001f));
    assert(aerated.controlSurfaceVentilation == 0.0f);
    assert(std::abs(aerated.controlSurfaceForce.x) < std::abs(clear.controlSurfaceForce.x) * 0.65f);
    assert(std::abs(aerated.controlSurfaceForce.z) > std::abs(clear.controlSurfaceForce.z) * 1.40f);
}

void TestControlSurfaceVentilationBuildsAndRecoversOverTime() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;

    HydroControlSurface rudder;
    rudder.localPosition = Vec3(0.0f, -0.14f, -2.0f);
    rudder.localChordDirection = Vec3::Forward();
    rudder.localSpanAxis = Vec3::Up();
    rudder.area = 0.35f;
    rudder.liftSlope = 4.0f;
    rudder.maxLiftCoefficient = 1.2f;
    rudder.steeringInfluence = 1.0f;
    rudder.maxDeflectionRadians = Radians(28.0f);
    rudder.fullSubmersionDepth = 0.30f;
    rudder.ventilationSpeed = 4.0f;
    rudder.ventilationAngleRadians = Radians(4.0f);
    rudder.ventilationMaxLiftLoss = 0.70f;
    rudder.ventilationAttackRate = 30.0f;
    rudder.ventilationRecoveryRate = 1.25f;
    params.controlSurfaces.push_back(rudder);

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 15.0f);

    FlatWaterSurface water;
    BoatInput input;
    input.steering = 1.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});
    for (int i = 0; i < 45; ++i) {
        controller.ComputeForces(body, input, 1.0f / 120.0f, water);
    }
    const float builtVentilation = controller.GetLastDebugState().controlSurfaceVentilation;
    assert(builtVentilation > 0.35f);

    body.linearVelocity = Vec3(0.0f, 0.0f, 1.0f);
    controller.ComputeForces(body, input, 1.0f / 120.0f, water);
    const float oneTickRecovered = controller.GetLastDebugState().controlSurfaceVentilation;
    assert(oneTickRecovered > builtVentilation * 0.90f);

    for (int i = 0; i < 360; ++i) {
        controller.ComputeForces(body, input, 1.0f / 120.0f, water);
    }
    assert(controller.GetLastDebugState().controlSurfaceVentilation < 0.02f);
}

void TestTrimTabsCreateSternLiftAndBowDownTorque() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;

    HydroTrimTab portTab;
    portTab.localPosition = Vec3(-0.6f, -0.25f, -2.0f);
    portTab.area = 0.20f;
    portTab.liftSlope = 4.0f;
    portTab.maxLiftCoefficient = 1.0f;
    portTab.maxDeflectionRadians = Radians(15.0f);
    portTab.fullSubmersionDepth = 0.05f;
    params.trimTabs.push_back(portTab);

    HydroTrimTab starboardTab = portTab;
    starboardTab.localPosition.x = 0.6f;
    params.trimTabs.push_back(starboardTab);

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 14.0f);

    FlatWaterSurface water;
    BoatInput input;
    input.trimTabs = 1.0f;

    const ForceTorque ft = controller.ComputeForces(body, input, 1.0f / 120.0f, water);
    const HydroDebugState debug = controller.GetLastDebugState();

    assert(debug.trimTabDeployment > 0.9f);
    assert(debug.trimTabForce.y > 10000.0f);
    assert(debug.trimTabForce.z < -1000.0f);
    assert(ft.torque.x > 10000.0f);
}

void TestAeratedWaterReducesTrimTabSternLift() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.aeratedWaterDensityLoss = 0.20f;

    HydroTrimTab tab;
    tab.localPosition = Vec3(0.0f, -0.25f, -2.0f);
    tab.area = 0.24f;
    tab.liftSlope = 4.0f;
    tab.maxLiftCoefficient = 1.0f;
    tab.dragCoefficient = 0.10f;
    tab.inducedDragScale = 0.45f;
    tab.maxDeflectionRadians = Radians(15.0f);
    tab.fullSubmersionDepth = 0.05f;
    tab.aerationMaxLiftLoss = 0.50f;
    tab.aerationDragScale = 0.70f;
    params.trimTabs.push_back(tab);

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);

    BoatInput input;
    input.trimTabs = 1.0f;

    BoatHydroController clearController(params);
    clearController.SetHullMesh(HullMesh{});
    FlatWaterSurface clearWater;
    clearController.ComputeForces(body, input, 1.0f / 120.0f, clearWater);
    const HydroDebugState clear = clearController.GetLastDebugState();

    BoatHydroController aeratedController(params);
    aeratedController.SetHullMesh(HullMesh{});
    AeratedFlatWaterSurface aeratedWater;
    aeratedWater.aeration = 0.80f;
    aeratedController.ComputeForces(body, input, 1.0f / 120.0f, aeratedWater);
    const HydroDebugState aerated = aeratedController.GetLastDebugState();

    assert(Near(aerated.trimTabAeration, 0.80f, 0.001f));
    assert(aerated.trimTabForce.y < clear.trimTabForce.y * 0.65f);
    assert(aerated.trimTabForce.y > 0.0f);
    assert(std::abs(aerated.trimTabForce.z) > std::abs(clear.trimTabForce.z) * 1.05f);
}

void TestTrimTabBalanceCreatesRollTorque() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;

    HydroTrimTab portTab;
    portTab.localPosition = Vec3(-0.8f, -0.25f, -2.0f);
    portTab.area = 0.18f;
    portTab.liftSlope = 4.0f;
    portTab.maxDeflectionRadians = Radians(15.0f);
    portTab.fullSubmersionDepth = 0.05f;
    params.trimTabs.push_back(portTab);

    HydroTrimTab starboardTab = portTab;
    starboardTab.localPosition.x = 0.8f;
    params.trimTabs.push_back(starboardTab);

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);
    FlatWaterSurface water;

    BoatInput symmetricInput;
    symmetricInput.trimTabs = 0.55f;
    BoatHydroController symmetricController(params);
    symmetricController.SetHullMesh(HullMesh{});
    const ForceTorque symmetric =
        symmetricController.ComputeForces(body, symmetricInput, 1.0f / 120.0f, water);

    BoatInput biasedInput = symmetricInput;
    biasedInput.trimTabBalance = 1.0f;
    BoatHydroController biasedController(params);
    biasedController.SetHullMesh(HullMesh{});
    const ForceTorque biased =
        biasedController.ComputeForces(body, biasedInput, 1.0f / 120.0f, water);

    assert(std::abs(symmetric.torque.z) < 10.0f);
    assert(biased.torque.z > 1000.0f);
    assert(biasedController.GetLastDebugState().trimTabForce.y > symmetricController.GetLastDebugState().trimTabForce.y * 0.45f);
}

void TestLateralDragOpposesSideSlip() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 1.0f;
    params.lateralDragAreaScale = 1.0f;
    params.lateralDragMaxToWeight = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.linearVelocity = Vec3(3.0f, 0.0f, 0.0f);

    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);

    assert(controller.GetLastDebugState().lateralDragForce.x < -1000.0f);
    assert(controller.GetLastDebugState().slipAngleDegrees > 80.0f);
    assert(ft.force.x < -1000.0f);
}

void TestKeelLateralPlaneOpposesSideslipAtLocalHullPoint() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.keelLateralArea = 0.40f;
    params.keelLateralLiftSlope = 3.0f;
    params.keelLateralMaxCoefficient = 1.1f;
    params.keelLateralDragCoefficient = 0.05f;
    params.keelLateralInducedDragScale = 0.15f;
    params.keelLateralFullSubmersionDepth = 0.10f;
    params.keelLateralPlaningRelief = 0.0f;
    params.keelLateralMaxToWeight = 0.0f;
    params.keelLateralCenterLocalPosition = Vec3(0.0f, -0.40f, -1.0f);

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(3.0f, 0.0f, 10.0f);

    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState debug = controller.GetLastDebugState();

    assert(debug.keelLateralSubmersion > 0.95f);
    assert(debug.keelLateralAngleDegrees > 5.0f);
    assert(debug.keelLateralForce.x < -1000.0f);
    assert(debug.keelLateralForce.z < -100.0f);
    assert(ft.force.x < -1000.0f);
    assert(std::abs(ft.torque.y) > 1000.0f);
}

void TestKeelLateralPlaneDampsYawRate() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.keelLateralArea = 0.60f;
    params.keelLateralLiftSlope = 3.0f;
    params.keelLateralMaxCoefficient = 1.1f;
    params.keelLateralDragCoefficient = 0.0f;
    params.keelLateralInducedDragScale = 0.0f;
    params.keelLateralFullSubmersionDepth = 0.10f;
    params.keelLateralPlaningRelief = 0.0f;
    params.keelLateralMaxToWeight = 0.0f;
    params.keelLateralCenterLocalPosition = Vec3(0.0f, -0.40f, -2.0f);

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 8.0f);
    body.angularVelocity = Vec3(0.0f, 0.60f, 0.0f);

    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState debug = controller.GetLastDebugState();

    assert(debug.keelLateralForce.x > 500.0f);
    assert(ft.torque.y < -500.0f);
    assert(Dot(ft.torque, body.angularVelocity) < 0.0f);
}

void TestChineRailGripOpposesPlaningSideslipAtLoadedEdge() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.chineRailWidth = 0.18f;
    params.chineRailGripCoefficient = 1.15f;
    params.chineRailLiftScale = 0.20f;
    params.chineRailDragScale = 0.12f;
    params.chineRailMaxToWeight = 0.0f;
    params.planingStartFroude = 0.4f;
    params.planingFullFroude = 0.7f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatchWithHalfWidth(-0.20f, 1.2f));

    RigidBodyState body;
    body.linearVelocity = Vec3(3.5f, 0.0f, 16.0f);

    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState debug = controller.GetLastDebugState();

    assert(debug.planingLengthFroude > params.planingFullFroude);
    assert(debug.chineRailEngagement > 0.20f);
    assert(debug.chineRailForce.x < -1000.0f);
    assert(debug.chineRailForce.y > 100.0f);
    assert(debug.chineRailForce.z < -100.0f);
    assert(ft.torque.y > 1000.0f);
}

void TestTurnBankingMomentUsesChineRailSideLoad() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.keelLateralArea = 0.0f;
    params.chineRailWidth = 0.18f;
    params.chineRailGripCoefficient = 1.15f;
    params.chineRailLiftScale = 0.0f;
    params.chineRailDragScale = 0.0f;
    params.chineRailMaxToWeight = 0.0f;
    params.turnBankingMomentScale = 0.80f;
    params.turnBankingMomentMaxToWeightBeam = 0.0f;
    params.planingStartFroude = 0.4f;
    params.planingFullFroude = 0.7f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatchWithHalfWidth(-0.20f, 1.2f));

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(3.5f, 0.0f, 16.0f);

    BoatInput input;
    input.steering = 0.70f;

    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, input, 1.0f / 120.0f, water);
    const HydroDebugState debug = controller.GetLastDebugState();

    assert(debug.planingLengthFroude > params.planingFullFroude);
    assert(debug.chineRailEngagement > 0.20f);
    assert(debug.chineRailForce.x < -1000.0f);
    assert(debug.turnBankingTorque.z < -1000.0f);
    assert(ft.torque.z < debug.turnBankingTorque.z * 0.5f);
}

void TestPlaningCorrectionActivatesAboveFroudeThreshold() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.pressureDragCoefficient = 0.2f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.15f));

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), -Radians(5.0f));

    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);

    assert(ft.force.y > 0.0f);
    assert(controller.GetLastDebugState().lengthFroude > params.planingFullFroude);
    assert(controller.GetLastDebugState().planingTargetLiftUp > controller.GetLastDebugState().planingExistingDynamicLiftUp);
    assert(controller.GetLastDebugState().planingMissingLiftUp > 0.0f);
    assert(controller.GetLastDebugState().planingCorrectionForce.y > 0.0f);
    assert(controller.GetLastDebugState().planingDragForce.z < 0.0f);
    assert(controller.GetLastDebugState().planingTrimDragMagnitude > 0.0f);
    assert(controller.GetLastDebugState().planingSprayDragMagnitude > 0.0f);
    assert(IsFinite(controller.GetLastDebugState().planingCenterOfPressureWorld));
    const Vec3 cpLocal =
        body.orientation.Conjugate().Rotate(controller.GetLastDebugState().planingCenterOfPressureWorld - body.position);
    assert(cpLocal.z > -2.0f && cpLocal.z < 2.0f);
}

void TestSavitskyEquilibriumSolverFeedsPlaningCorrection() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 6.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.planingStartFroude = 0.2f;
    params.planingFullFroude = 0.4f;
    params.planingLiftScale = 1.0f;
    params.planingLiftResponse = 0.0f;
    params.planingDragScale = 0.35f;
    params.maxPlaningLiftToWeight = 1.40f;
    params.savitskyEquilibriumBlend = 1.0f;
    params.savitskyEquilibriumLiftToWeight = 0.90f;
    params.savitskyEquilibriumWettedLengthBlend = 0.45f;
    params.savitskyEquilibriumIterations = 6;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.mass = 1000.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);

    FlatWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState debug = controller.GetLastDebugState();

    assert(debug.planingLengthFroude > params.planingFullFroude);
    assert(debug.savitskyEquilibriumLiftUp > body.mass * params.gravity * 0.60f);
    assert(Near(debug.planingTargetLiftUp, debug.savitskyEquilibriumLiftUp, debug.savitskyEquilibriumLiftUp * 0.02f));
    assert(debug.savitskyEquilibriumTrimDegrees >= params.minPlaningTrimDegrees);
    assert(debug.savitskyEquilibriumTrimDegrees <= params.maxPlaningTrimDegrees);
    assert(debug.savitskyEquilibriumLambda > 0.15f);
    assert(debug.savitskyEquilibriumCenterOfPressureFraction >= 0.25f);
    assert(debug.savitskyEquilibriumCenterOfPressureFraction <= 0.75f);
    assert(debug.planingCorrectionForce.y > 100.0f);
    assert(debug.planingDragForce.z < -10.0f);
}

void TestPlaningCorrectionFadesOnTinyCrestExitPatch() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 6.0f;
    params.deadriseDegrees = 18.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.planingStartFroude = 0.2f;
    params.planingFullFroude = 0.4f;
    params.planingLiftScale = 1.0f;
    params.planingLiftResponse = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;

    RigidBodyState body;
    body.mass = 1000.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 18.0f);

    FlatWaterSurface water;

    BoatHydroController fullController(params);
    fullController.SetHullMesh(MakeLongPlaningPatch(-0.20f, 1.0f, -2.0f, 2.0f));
    fullController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState full = fullController.GetLastDebugState();

    BoatHydroController tinyController(params);
    tinyController.SetHullMesh(MakeLongPlaningPatch(-0.20f, 0.10f, -0.15f, 0.15f));
    tinyController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState tiny = tinyController.GetLastDebugState();

    assert(full.planingAreaRatio > params.planingVentilationCleanAreaRatio);
    assert(tiny.planingAreaRatio < params.planingVentilationFullAreaRatio);
    assert(full.planingAppliedLiftUp > 1000.0f);
    assert(tiny.planingAppliedLiftUp < full.planingAppliedLiftUp * 0.05f);
}

void TestPlaningTrimUsesLocalWaterNormal() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);

    BoatHydroController flatController(params);
    flatController.SetHullMesh(MakePlaningPatch(-0.25f));
    FlatWaterSurface flatWater;
    flatController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, flatWater);
    const HydroDebugState flat = flatController.GetLastDebugState();

    BoatHydroController downhillController(params);
    downhillController.SetHullMesh(MakePlaningPatch(-0.25f));
    TiltedNormalWaterSurface downhillWater;
    downhillWater.normal = NormalizeOr(Vec3(0.0f, std::cos(Radians(6.0f)), std::sin(Radians(6.0f))), Vec3::Up());
    downhillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, downhillWater);
    const HydroDebugState downhill = downhillController.GetLastDebugState();

    assert(flat.lengthFroude > params.planingFullFroude);
    assert(downhill.lengthFroude > params.planingFullFroude);
    assert(flat.trimDegrees < 0.1f);
    assert(downhill.trimDegrees > 5.5f);
    assert(downhill.planingTargetLiftUp > flat.planingTargetLiftUp * 2.0f);
    assert(downhill.planingAppliedLiftUp > 0.0f);
    assert(Near(
        Dot(downhill.planingCorrectionForce, downhillWater.normal),
        downhill.planingAppliedLiftUp,
        downhill.planingAppliedLiftUp * 0.05f));
}

void TestPlaningCorrectionFallsBackToLocalWaterNormalWhenSupportIsPoor() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);

    TiltedNormalWaterSurface water;
    water.normal = NormalizeOr(Vec3(0.0f, 0.10f, 0.995f), Vec3::Up());
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(debug.lengthFroude > params.planingFullFroude);
    assert(debug.planingMissingLiftUp > 1000.0f);
    assert(debug.planingAppliedLiftUp > 0.0f);
    assert(Dot(NormalizeOr(debug.planingCorrectionForce, Vec3::Up()), water.normal) > 0.95f);
    assert(Near(
        Dot(debug.planingCorrectionForce, water.normal),
        debug.planingAppliedLiftUp,
        debug.planingAppliedLiftUp * 0.05f));
}

void TestPlaningLiftCorrectionBuildsWithFiniteResponse() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.planingLiftResponse = 4.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), -Radians(5.0f));

    FlatWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState first = controller.GetLastDebugState();

    for (int i = 0; i < 180; ++i) {
        controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    }
    const HydroDebugState settled = controller.GetLastDebugState();

    assert(first.planingMissingLiftUp > 1000.0f);
    assert(first.planingAppliedLiftUp > 0.0f);
    assert(first.planingAppliedLiftUp < first.planingMissingLiftUp * 0.10f);
    assert(first.planingLiftLagRatio < 0.10f);
    assert(settled.planingAppliedLiftUp > settled.planingMissingLiftUp * 0.95f);
    assert(settled.planingLiftLagRatio > 0.95f);
    assert(settled.planingCorrectionForce.y > first.planingCorrectionForce.y * 5.0f);
}

void TestPlaningVentilationReducesAeratedSavitskyLift() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.aeratedWaterDensityLoss = 0.0f;
    params.planingLiftResponse = 0.0f;
    params.planingVentilationAttackRate = 80.0f;
    params.planingVentilationRecoveryRate = 0.5f;
    params.planingVentilationMaxLiftLoss = 0.50f;
    params.planingVentilationDragScale = 0.20f;

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), -Radians(5.0f));

    BoatHydroController clearController(params);
    clearController.SetHullMesh(MakePlaningPatch(-0.25f));
    FlatWaterSurface clearWater;
    for (int i = 0; i < 8; ++i) {
        clearController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, clearWater);
    }
    const HydroDebugState clear = clearController.GetLastDebugState();

    BoatHydroController aeratedController(params);
    aeratedController.SetHullMesh(MakePlaningPatch(-0.25f));
    AeratedFlatWaterSurface aeratedWater;
    aeratedWater.aeration = 0.80f;
    for (int i = 0; i < 8; ++i) {
        aeratedController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, aeratedWater);
    }
    const HydroDebugState aerated = aeratedController.GetLastDebugState();

    assert(clear.planingVentilation < 0.01f);
    assert(aerated.planingAeration > 0.75f);
    assert(aerated.planingVentilation > 0.75f);
    assert(aerated.planingTargetLiftUp < clear.planingTargetLiftUp * 0.65f);
    assert(aerated.planingAppliedLiftUp < clear.planingAppliedLiftUp * 0.65f);
    assert(aerated.planingVentilationDragMagnitude > clear.planingVentilationDragMagnitude + 100.0f);
}

void TestPlaningVentilationPersistsAfterAiredOutRunningSurface() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.planingLiftResponse = 0.0f;
    params.planingVentilationAttackRate = 100.0f;
    params.planingVentilationRecoveryRate = 0.3f;
    params.planingVentilationMaxLiftLoss = 0.45f;

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), -Radians(5.0f));

    FlatWaterSurface water;
    BoatHydroController reentryController(params);
    reentryController.SetHullMesh(MakePlaningPatch(-0.25f));
    body.position.y = 1.0f;
    for (int i = 0; i < 8; ++i) {
        reentryController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    }
    const HydroDebugState dry = reentryController.GetLastDebugState();

    body.position.y = 0.0f;
    reentryController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState reentry = reentryController.GetLastDebugState();

    BoatHydroController cleanController(params);
    cleanController.SetHullMesh(MakePlaningPatch(-0.25f));
    cleanController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState clean = cleanController.GetLastDebugState();

    assert(dry.planingAreaRatio < 0.01f);
    assert(dry.planingVentilation > 0.90f);
    assert(reentry.planingAreaRatio > params.planingVentilationCleanAreaRatio);
    assert(reentry.planingVentilation > 0.85f);
    assert(clean.planingVentilation < 0.01f);
    assert(reentry.planingTargetLiftUp < clean.planingTargetLiftUp * 0.70f);
    assert(reentry.planingAppliedLiftUp < clean.planingAppliedLiftUp * 0.70f);
}

void TestPlaningCenterOfPressureMovesWithFiniteResponse() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 12.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.planingLiftResponse = 0.0f;
    params.planingCenterOfPressureResponse = 2.0f;

    const HullMesh mesh = MakeTwoPlaningPatches(-0.25f, 1.0f, -6.0f, -1.0f, 1.0f, 6.0f);

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 18.0f);

    ZRangeWaterSurface aftWater;
    aftWater.minZ = -7.0f;
    aftWater.maxZ = -0.5f;
    ZRangeWaterSurface forwardWater;
    forwardWater.minZ = 0.5f;
    forwardWater.maxZ = 7.0f;

    BoatHydroController smoothedController(params);
    smoothedController.SetHullMesh(mesh);
    for (int i = 0; i < 12; ++i) {
        smoothedController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, aftWater);
    }
    const HydroDebugState aft = smoothedController.GetLastDebugState();
    const Vec3 aftCpLocal =
        body.orientation.Conjugate().Rotate(aft.planingCenterOfPressureWorld - body.position);

    smoothedController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, forwardWater);
    const HydroDebugState shifted = smoothedController.GetLastDebugState();
    const Vec3 shiftedCpLocal =
        body.orientation.Conjugate().Rotate(shifted.planingCenterOfPressureWorld - body.position);

    BoatHydroController rawController(params);
    rawController.SetHullMesh(mesh);
    rawController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, forwardWater);
    const HydroDebugState raw = rawController.GetLastDebugState();
    const Vec3 rawCpLocal =
        body.orientation.Conjugate().Rotate(raw.planingCenterOfPressureWorld - body.position);

    assert(aftCpLocal.z < -1.0f);
    assert(rawCpLocal.z > 1.0f);
    assert(shiftedCpLocal.z >= -0.05f);
    assert(shiftedCpLocal.z < rawCpLocal.z - 0.50f);
    assert(shifted.planingCenterOfPressureLag > 0.50f);
}

void TestPlaningPitchDampingOpposesPitchRateAtRunningSurface() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingPitchDampingScale = 1.0f;
    params.planingPitchDampingMaxToWeight = 0.0f;

    RigidBodyState bowDownRateBody;
    bowDownRateBody.mass = 900.0f;
    bowDownRateBody.centerOfMassLocal = Vec3(0.0f, 0.0f, 1.5f);
    bowDownRateBody.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    bowDownRateBody.angularVelocity = Vec3(0.45f, 0.0f, 0.0f);

    FlatWaterSurface water;

    BoatHydroController bowDownRateController(params);
    bowDownRateController.SetHullMesh(MakePlaningPatch(-0.25f));
    const ForceTorque bowDownRateForces =
        bowDownRateController.ComputeForces(bowDownRateBody, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState bowDownRate = bowDownRateController.GetLastDebugState();

    RigidBodyState bowUpRateBody = bowDownRateBody;
    bowUpRateBody.angularVelocity = Vec3(-0.45f, 0.0f, 0.0f);

    BoatHydroController bowUpRateController(params);
    bowUpRateController.SetHullMesh(MakePlaningPatch(-0.25f));
    const ForceTorque bowUpRateForces =
        bowUpRateController.ComputeForces(bowUpRateBody, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState bowUpRate = bowUpRateController.GetLastDebugState();

    assert(bowDownRate.planingPitchDampingSpeed > 0.05f);
    assert(bowDownRate.planingPitchDampingForce.y < -100.0f);
    assert(Dot(bowDownRateForces.torque, bowDownRateBody.angularVelocity) < 0.0f);

    assert(bowUpRate.planingPitchDampingSpeed < -0.05f);
    assert(bowUpRate.planingPitchDampingForce.y > 100.0f);
    assert(Dot(bowUpRateForces.torque, bowUpRateBody.angularVelocity) < 0.0f);
}

void TestPlaningRollDampingOpposesRollRateAtRunningSurface() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingPitchDampingScale = 0.0f;
    params.planingRollDampingScale = 1.0f;
    params.planingRollDampingMaxToWeight = 0.0f;
    params.hydrodynamicPitchDampingCoefficient = 0.0f;
    params.hydrodynamicYawDampingCoefficient = 0.0f;
    params.hydrodynamicRollDampingCoefficient = 0.0f;

    RigidBodyState starboardRisingBody;
    starboardRisingBody.mass = 900.0f;
    starboardRisingBody.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    starboardRisingBody.angularVelocity = Vec3(0.0f, 0.0f, 0.55f);

    FlatWaterSurface water;

    BoatHydroController starboardRisingController(params);
    starboardRisingController.SetHullMesh(MakePlaningPatch(-0.25f));
    const ForceTorque starboardRisingForces =
        starboardRisingController.ComputeForces(starboardRisingBody, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState starboardRising = starboardRisingController.GetLastDebugState();

    RigidBodyState portRisingBody = starboardRisingBody;
    portRisingBody.angularVelocity = Vec3(0.0f, 0.0f, -0.55f);

    BoatHydroController portRisingController(params);
    portRisingController.SetHullMesh(MakePlaningPatch(-0.25f));
    const ForceTorque portRisingForces =
        portRisingController.ComputeForces(portRisingBody, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState portRising = portRisingController.GetLastDebugState();

    assert(starboardRising.planingRollDampingSpeed > 0.05f);
    assert(starboardRising.planingRollDampingForce.y > 100.0f);
    assert(starboardRisingForces.torque.z < -100.0f);
    assert(Dot(starboardRisingForces.torque, starboardRisingBody.angularVelocity) < 0.0f);

    assert(portRising.planingRollDampingSpeed < -0.05f);
    assert(portRising.planingRollDampingForce.y > 100.0f);
    assert(portRisingForces.torque.z > 100.0f);
    assert(Dot(portRisingForces.torque, portRisingBody.angularVelocity) < 0.0f);
}

void TestPlaningWettedLengthUsesProjectedAreaNotDistantSprayPatch() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 12.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakeAftPlaningPatchWithTinyBowWetPatch(-0.25f));

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 18.0f);

    FlatWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();
    const Vec3 cpLocal =
        body.orientation.Conjugate().Rotate(debug.planingCenterOfPressureWorld - body.position);

    assert(debug.lengthFroude > params.planingFullFroude);
    assert(debug.planingArea > 4.0f);
    assert(debug.wettedLengthBeamRatio > 0.95f);
    assert(debug.wettedLengthBeamRatio < 1.25f);
    assert(cpLocal.z > -2.0f);
    assert(cpLocal.z < 0.0f);
}

void TestPlaningLiftUsesEffectiveWettedBeam() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.maxPlaningLiftToWeight = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.minPlaningBeamFraction = 0.20f;

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);

    FlatWaterSurface water;

    BoatHydroController fullBeamController(params);
    fullBeamController.SetHullMesh(MakePlaningPatchWithHalfWidth(-0.25f, 1.0f));
    fullBeamController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState fullBeam = fullBeamController.GetLastDebugState();

    BoatHydroController narrowBeamController(params);
    narrowBeamController.SetHullMesh(MakePlaningPatchWithHalfWidth(-0.25f, 0.25f));
    narrowBeamController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState narrowBeam = narrowBeamController.GetLastDebugState();

    assert(fullBeam.lengthFroude > params.planingFullFroude);
    assert(Near(fullBeam.effectivePlaningBeam, params.beam, 0.02f));
    assert(narrowBeam.effectivePlaningBeam < fullBeam.effectivePlaningBeam * 0.35f);
    assert(narrowBeam.planingTargetLiftUp < fullBeam.planingTargetLiftUp * 0.30f);
}

void TestTransomVentilationRelievesAftSuctionDrag() {
    BoatHydroParams params;
    params.waterlineLength = 6.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.20f;
    params.transomVentilationStartFroude = 0.35f;
    params.transomVentilationFullFroude = 0.70f;
    params.transomVentilatedSuctionScale = 0.20f;

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);
    FlatWaterSurface water;

    BoatHydroController ventilatedController(params);
    ventilatedController.SetHullMesh(MakeAftTransomPanel(-1.0f, 0.0f));
    ventilatedController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState ventilated = ventilatedController.GetLastDebugState();

    BoatHydroParams wetTransomParams = params;
    wetTransomParams.transomVentilationStartFroude = 10.0f;
    wetTransomParams.transomVentilationFullFroude = 11.0f;
    BoatHydroController wetTransomController(wetTransomParams);
    wetTransomController.SetHullMesh(MakeAftTransomPanel(-1.0f, 0.0f));
    wetTransomController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState wetTransom = wetTransomController.GetLastDebugState();

    const float ventilatedDrag = std::max(-ventilated.pressureDragForce.z, 0.0f);
    const float wetTransomDrag = std::max(-wetTransom.pressureDragForce.z, 0.0f);

    assert(ventilated.transomVentilation > 0.95f);
    assert(wetTransom.transomVentilation < 0.01f);
    assert(wetTransomDrag > 1000.0f);
    assert(ventilatedDrag < wetTransomDrag * 0.35f);
    assert(ventilatedDrag > wetTransomDrag * 0.10f);
}

void TestPlaningSprayDragAppliesWithoutLiftCorrection() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 18.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingDragScale = 0.0f;
    params.planingSprayDragCoefficient = 0.0010f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);

    FlatWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(debug.lengthFroude > params.planingFullFroude);
    assert(debug.planingArea > 0.0f);
    assert(debug.planingTargetLiftUp == 0.0f);
    assert(debug.planingMissingLiftUp == 0.0f);
    assert(debug.planingCorrectionForce.y == 0.0f);
    assert(debug.planingDragForce.z < -100.0f);
    assert(debug.planingTrimDragMagnitude == 0.0f);
    assert(debug.planingSprayDragMagnitude > 100.0f);
    assert(IsFinite(debug.planingCenterOfPressureWorld));
}

void TestPlaningDragOpposesLocalRunningSurfaceFlow() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 18.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingDragScale = 0.0f;
    params.planingSprayDragCoefficient = 0.0010f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(4.0f, 0.0f, 16.0f);

    FlatWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(debug.planingSpeed > 15.0f);
    assert(debug.planingSprayDragMagnitude > 100.0f);
    assert(debug.planingDragForce.x < -20.0f);
    assert(debug.planingDragForce.z < -100.0f);
    assert(Dot(debug.planingDragForce, ProjectOnPlane(body.linearVelocity, Vec3::Up())) < 0.0f);
}

void TestCurrentChangesHydrodynamicSpeedAndPlaning() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), -Radians(5.0f));

    FlatWaterSurface stillWater;
    BoatHydroController stillController(params);
    stillController.SetHullMesh(MakePlaningPatch(-0.20f));
    stillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, stillWater);
    const HydroDebugState still = stillController.GetLastDebugState();

    FlatWaterSurface followingCurrent;
    followingCurrent.velocity = Vec3(0.0f, 0.0f, 16.0f);
    BoatHydroController currentController(params);
    currentController.SetHullMesh(MakePlaningPatch(-0.20f));
    currentController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, followingCurrent);
    const HydroDebugState current = currentController.GetLastDebugState();

    assert(still.speed > 15.0f);
    assert(still.speedOverGround > 15.0f);
    assert(still.lengthFroude > params.planingFullFroude);
    assert(still.planingTargetLiftUp > 1000.0f);
    assert(still.waveResistanceForce.z < -100.0f);

    assert(current.speed < 0.1f);
    assert(current.speedOverGround > 15.0f);
    assert(current.lengthFroude < 0.1f);
    assert(current.planingTargetLiftUp == 0.0f);
    assert(std::abs(current.waveResistanceForce.z) < 1.0f);
    assert(Near(current.waterReferenceVelocity.z, 16.0f, 0.001f));
}

void TestThroughWaterVelocityTelemetryUsesReferenceWater() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});

    RigidBodyState body;
    body.linearVelocity = Vec3(4.0f, -2.0f, 10.0f);

    FlatWaterSurface water;
    water.velocity = Vec3(1.0f, 0.5f, 3.0f);

    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(Near(debug.waterReferenceVelocity.x, 1.0f, 0.001f));
    assert(Near(debug.waterReferenceVelocity.y, 0.5f, 0.001f));
    assert(Near(debug.waterReferenceVelocity.z, 3.0f, 0.001f));
    assert(Near(debug.horizontalThroughWaterVelocity.x, 3.0f, 0.001f));
    assert(Near(debug.horizontalThroughWaterVelocity.y, 0.0f, 0.001f));
    assert(Near(debug.horizontalThroughWaterVelocity.z, 7.0f, 0.001f));
    assert(Near(debug.speedThroughWater, std::sqrt(58.0f), 0.001f));
    assert(Near(debug.speed, 7.0f, 0.001f));
    assert(Near(debug.speedOverGround, std::sqrt(116.0f), 0.001f));
}

void TestPlaningUsesPlaningSurfaceWaterVelocity() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), -Radians(5.0f));

    SplitCurrentWaterSurface water;
    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatchWithCurrentBiasSide(-0.20f));
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(debug.submergedCentroidWorld.x > water.splitX);
    assert(Near(debug.waterReferenceVelocity.z, water.currentBeyondSplit.z, 0.001f));
    assert(debug.speed < 0.01f);
    assert(debug.lengthFroude < 0.01f);
    assert(debug.planingSpeed > 15.0f);
    assert(debug.planingLengthFroude > params.planingFullFroude);
    assert(debug.planingTargetLiftUp > 1000.0f);
    assert(debug.planingCorrectionForce.y > 100.0f);
}

void TestWaveResistanceReliefUsesPlaningSurfaceFroude() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.deadriseDegrees = 15.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 16.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), -Radians(5.0f));

    BoatHydroController stillController(params);
    stillController.SetHullMesh(MakePlaningPatchWithCurrentBiasSide(-0.20f));
    FlatWaterSurface stillWater;
    stillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, stillWater);
    const HydroDebugState still = stillController.GetLastDebugState();

    BoatHydroController patchCurrentController(params);
    patchCurrentController.SetHullMesh(MakePlaningPatchWithCurrentBiasSide(-0.20f));
    PlaningPatchCurrentWaterSurface patchCurrentWater;
    patchCurrentController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, patchCurrentWater);
    const HydroDebugState patchCurrent = patchCurrentController.GetLastDebugState();

    assert(still.lengthFroude > params.planingFullFroude);
    assert(still.planingLengthFroude > params.planingFullFroude);
    assert(patchCurrent.lengthFroude > params.planingFullFroude);
    assert(patchCurrent.planingLengthFroude < 0.1f);
    assert(patchCurrent.planingTargetLiftUp == 0.0f);
    assert(patchCurrent.waveResistanceDragCoefficient > still.waveResistanceDragCoefficient * 3.0f);
}

void TestWaterReferenceVelocityUsesSubmergedCentroid() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakeOffsetBottomTriangle(-0.25f));

    RigidBodyState body;
    PositionCurrentWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(debug.submergedArea > 0.1f);
    assert(debug.submergedCentroidWorld.x > 2.5f);
    assert(debug.submergedCentroidWorld.z > 1.5f);
    assert(Near(debug.waterReferenceVelocity.x, debug.submergedCentroidWorld.x, 0.001f));
    assert(Near(debug.waterReferenceVelocity.z, debug.submergedCentroidWorld.z, 0.001f));
}

void TestWaveResistanceCreatesDisplacementHumpDrag() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 6.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;

    FlatWaterSurface water;

    auto computeAtFroude = [&](float fn) {
        BoatHydroController controller(params);
        controller.SetHullMesh(MakePlaningPatch(-0.25f));

        RigidBodyState body;
        body.linearVelocity = Vec3(0.0f, 0.0f, fn * std::sqrt(params.gravity * params.waterlineLength));
        controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
        return controller.GetLastDebugState();
    };

    const HydroDebugState low = computeAtFroude(0.15f);
    const HydroDebugState hump = computeAtFroude(params.waveResistanceHumpFroude);
    const HydroDebugState planing = computeAtFroude(1.40f);

    assert(low.waveResistanceForce.z < 0.0f);
    assert(hump.waveResistanceForce.z < 0.0f);
    assert(planing.waveResistanceForce.z < 0.0f);
    assert(std::abs(hump.waveResistanceForce.z) > std::abs(low.waveResistanceForce.z) * 20.0f);
    assert(std::abs(hump.waveResistanceForce.z) > std::abs(planing.waveResistanceForce.z));
    assert(hump.waveResistanceDragCoefficient > low.waveResistanceDragCoefficient);
    assert(hump.waveResistanceDragCoefficient > planing.waveResistanceDragCoefficient);
}

void TestWaveResistanceOpposesHorizontalThroughWaterPath() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 6.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    const float forwardSpeed = params.waveResistanceHumpFroude * std::sqrt(params.gravity * params.waterlineLength);
    body.linearVelocity = Vec3(3.0f, 0.0f, forwardSpeed);

    FlatWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(debug.waveResistanceForce.x < -10.0f);
    assert(debug.waveResistanceForce.z < -10.0f);
    assert(Dot(debug.waveResistanceForce, ProjectOnPlane(body.linearVelocity, Vec3::Up())) < 0.0f);
}

void TestWaveSlopeResistanceAppliesOnlyWhenClimbing() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.0f;
    params.waveResistanceScale = 0.0f;
    params.waveSlopeResistanceScale = 1.0f;
    params.waveSlopeResistanceMaxToWeight = 0.0f;
    params.followingSeaSurfScale = 0.0f;
    params.squatScale = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingDragScale = 0.0f;
    params.planingSprayDragCoefficient = 0.0f;
    params.aerodynamicMaxToWeight = 0.0f;
    params.hydrodynamicPitchDampingCoefficient = 0.0f;
    params.hydrodynamicYawDampingCoefficient = 0.0f;
    params.hydrodynamicRollDampingCoefficient = 0.0f;

    RigidBodyState body;
    body.mass = 1000.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);

    BoatHydroController uphillController(params);
    uphillController.SetHullMesh(MakePlaningPatch(-0.25f));
    LinearWaterSurface uphillWater;
    uphillWater.zSlope = 0.15f;
    uphillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, uphillWater);
    const HydroDebugState& uphill = uphillController.GetLastDebugState();

    BoatHydroController downhillController(params);
    downhillController.SetHullMesh(MakePlaningPatch(-0.25f));
    LinearWaterSurface downhillWater;
    downhillWater.zSlope = -0.15f;
    downhillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, downhillWater);
    const HydroDebugState& downhill = downhillController.GetLastDebugState();

    assert(uphill.waveSlopeResistanceForce.z < -1000.0f);
    assert(Dot(uphill.waveSlopeResistanceForce, body.linearVelocity) < 0.0f);
    assert(Near(uphill.waveEncounterPathSlope, 0.15f, 0.001f));
    assert(Near(uphill.waveClimbSlope, 0.15f, 0.001f));
    assert(Near(downhill.waveEncounterPathSlope, -0.15f, 0.001f));
    assert(downhill.waveClimbSlope == 0.0f);
    assert(Length(downhill.waveSlopeResistanceForce) < 1.0f);
}

void TestBowImpactOpposesSteepRisingWaveFace() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.0f;
    params.waveResistanceScale = 0.0f;
    params.waveSlopeResistanceScale = 0.0f;
    params.bowImpactScale = 0.75f;
    params.bowImpactVerticalScale = 0.40f;
    params.bowImpactStartSlope = 0.05f;
    params.bowImpactFullSlope = 0.20f;
    params.bowImpactStartFroude = 0.10f;
    params.bowImpactFullFroude = 0.20f;
    params.bowImpactMaxToWeight = 0.0f;
    params.bowFlareReserveScale = 0.0f;
    params.bowSteeringScale = 0.0f;
    params.bowFlareStartDepth = 0.05f;
    params.bowFlareFullDepth = 0.45f;
    params.followingSeaSurfScale = 0.0f;
    params.squatScale = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingDragScale = 0.0f;
    params.planingSprayDragCoefficient = 0.0f;
    params.aerodynamicMaxToWeight = 0.0f;
    params.hydrodynamicPitchDampingCoefficient = 0.0f;
    params.hydrodynamicYawDampingCoefficient = 0.0f;
    params.hydrodynamicRollDampingCoefficient = 0.0f;

    RigidBodyState body;
    body.mass = 1000.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);

    BoatHydroController flatController(params);
    flatController.SetHullMesh(HullMesh{});
    FlatWaterSurface flatWater;
    const ForceTorque flatForce = flatController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, flatWater);
    const HydroDebugState flat = flatController.GetLastDebugState();

    BoatHydroController downhillController(params);
    downhillController.SetHullMesh(HullMesh{});
    LinearWaterSurface downhillWater;
    downhillWater.zSlope = -0.25f;
    downhillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, downhillWater);
    const HydroDebugState downhill = downhillController.GetLastDebugState();

    BoatHydroController steepController(params);
    steepController.SetHullMesh(HullMesh{});
    LinearWaterSurface steepWater;
    steepWater.zSlope = 0.25f;
    const ForceTorque steepForce =
        steepController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, steepWater);
    const HydroDebugState steep = steepController.GetLastDebugState();

    assert(Length(flat.bowImpactForce) < 1.0f);
    assert(Length(flatForce.force) < 1.0f);
    assert(Length(downhill.bowImpactForce) < 1.0f);
    assert(steep.bowImpactEngagement > 0.50f);
    assert(steep.bowImpactForce.y > 100.0f);
    assert(steep.bowImpactForce.z < -1000.0f);
    assert(Dot(steep.bowImpactForce, body.linearVelocity) < 0.0f);
    assert(steepForce.torque.x < -1000.0f);
    assert(IsFinite(steep.bowImpactForce));
}

void TestFollowingSeaSurfForcePushesDownWaveFace() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.0f;
    params.waveResistanceScale = 0.0f;
    params.waveSlopeResistanceScale = 0.0f;
    params.followingSeaSurfScale = 1.2f;
    params.followingSeaYawScale = 0.0f;
    params.followingSeaMaxToWeight = 0.0f;
    params.followingSeaStartFroude = 0.1f;
    params.followingSeaFullFroude = 0.2f;
    params.squatScale = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingDragScale = 0.0f;
    params.planingSprayDragCoefficient = 0.0f;
    params.aerodynamicMaxToWeight = 0.0f;
    params.hydrodynamicPitchDampingCoefficient = 0.0f;
    params.hydrodynamicYawDampingCoefficient = 0.0f;
    params.hydrodynamicRollDampingCoefficient = 0.0f;

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 10.0f);

    BoatHydroController uphillController(params);
    uphillController.SetHullMesh(MakePlaningPatch(-0.25f));
    LinearWaterSurface uphillWater;
    uphillWater.zSlope = 0.12f;
    uphillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, uphillWater);

    BoatHydroController downhillController(params);
    downhillController.SetHullMesh(MakePlaningPatch(-0.25f));
    LinearWaterSurface downhillWater;
    downhillWater.zSlope = -0.12f;
    const ForceTorque downhillForces =
        downhillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, downhillWater);
    const HydroDebugState& downhill = downhillController.GetLastDebugState();

    assert(uphillController.GetLastDebugState().followingSeaSurfForce.z == 0.0f);
    assert(downhill.waveEncounterPathSlope < -0.10f);
    assert(downhill.followingSeaSurfForce.z > 1000.0f);
    assert(downhillForces.force.z > 1000.0f);
}

void TestBowFlareReserveOpposesBowStuffing() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.0f;
    params.waveResistanceScale = 0.0f;
    params.waveSlopeResistanceScale = 0.0f;
    params.followingSeaSurfScale = 0.0f;
    params.squatScale = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingDragScale = 0.0f;
    params.planingSprayDragCoefficient = 0.0f;
    params.aerodynamicMaxToWeight = 0.0f;
    params.hydrodynamicPitchDampingCoefficient = 0.0f;
    params.hydrodynamicYawDampingCoefficient = 0.0f;
    params.hydrodynamicRollDampingCoefficient = 0.0f;
    params.bowFlareReserveScale = 0.85f;
    params.bowFlareDragScale = 0.35f;
    params.bowFlareStartDepth = 0.05f;
    params.bowFlareFullDepth = 0.45f;
    params.bowFlareStartFroude = 0.10f;
    params.bowFlareFullFroude = 0.20f;
    params.bowFlareMaxToWeight = 0.35f;

    RigidBodyState body;
    body.mass = 1000.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 12.0f);

    BoatHydroController flatController(params);
    flatController.SetHullMesh(HullMesh{});
    FlatWaterSurface flatWater;
    const ForceTorque flatForce = flatController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, flatWater);
    const HydroDebugState flat = flatController.GetLastDebugState();

    BoatHydroController stuffedController(params);
    stuffedController.SetHullMesh(HullMesh{});
    LinearWaterSurface bowHighWater;
    bowHighWater.zSlope = 0.28f;
    const ForceTorque stuffedForce =
        stuffedController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, bowHighWater);
    const HydroDebugState stuffed = stuffedController.GetLastDebugState();

    assert(Length(flat.bowFlareForce) < 1.0f);
    assert(Length(flatForce.force) < 1.0f);
    assert(stuffed.bowFlareImmersion > 0.50f);
    assert(stuffed.bowFlareForce.y > 1000.0f);
    assert(stuffed.bowFlareForce.z < -250.0f);
    assert(stuffedForce.torque.x < -1000.0f);
    assert(IsFinite(stuffed.bowFlareForce));
}

void TestBowSteeringOpposesSideslipWhenForebodyIsBuried() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.0f;
    params.waveResistanceScale = 0.0f;
    params.waveSlopeResistanceScale = 0.0f;
    params.followingSeaSurfScale = 0.0f;
    params.bowFlareReserveScale = 0.0f;
    params.bowSteeringScale = 1.10f;
    params.bowSteeringDragScale = 0.25f;
    params.bowSteeringMaxToWeight = 0.40f;
    params.bowFlareStartDepth = 0.05f;
    params.bowFlareFullDepth = 0.45f;
    params.bowFlareStartFroude = 0.10f;
    params.bowFlareFullFroude = 0.20f;
    params.squatScale = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingDragScale = 0.0f;
    params.planingSprayDragCoefficient = 0.0f;
    params.aerodynamicMaxToWeight = 0.0f;
    params.hydrodynamicPitchDampingCoefficient = 0.0f;
    params.hydrodynamicYawDampingCoefficient = 0.0f;
    params.hydrodynamicRollDampingCoefficient = 0.0f;

    RigidBodyState body;
    body.mass = 1000.0f;
    body.linearVelocity = Vec3(3.0f, 0.0f, 12.0f);

    BoatHydroController flatController(params);
    flatController.SetHullMesh(HullMesh{});
    FlatWaterSurface flatWater;
    flatController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, flatWater);
    const HydroDebugState flat = flatController.GetLastDebugState();

    BoatHydroController buriedController(params);
    buriedController.SetHullMesh(HullMesh{});
    LinearWaterSurface bowHighWater;
    bowHighWater.zSlope = 0.28f;
    const ForceTorque buriedForce =
        buriedController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, bowHighWater);
    const HydroDebugState buried = buriedController.GetLastDebugState();

    assert(Length(flat.bowSteeringForce) < 1.0f);
    assert(buried.bowSteeringEngagement > 0.40f);
    assert(buried.bowSteeringForce.x < -1000.0f);
    assert(buried.bowSteeringForce.z < -100.0f);
    assert(Dot(buried.bowSteeringForce, ProjectOnPlane(body.linearVelocity, Vec3::Up())) < 0.0f);
    assert(buriedForce.torque.y < -1000.0f);
    assert(IsFinite(buried.bowSteeringForce));
}

void TestQuarteringFollowingSeaCreatesSternYawMoment() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 5.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.pressureDragCoefficient = 0.0f;
    params.suctionDragCoefficient = 0.0f;
    params.viscousDragScale = 0.0f;
    params.lateralDragCoefficient = 0.0f;
    params.addedMassScale = 0.0f;
    params.slammingStrength = 0.0f;
    params.waveResistanceScale = 0.0f;
    params.waveSlopeResistanceScale = 0.0f;
    params.followingSeaSurfScale = 1.0f;
    params.followingSeaYawScale = 1.0f;
    params.followingSeaMaxToWeight = 0.0f;
    params.followingSeaStartFroude = 0.1f;
    params.followingSeaFullFroude = 0.2f;
    params.squatScale = 0.0f;
    params.planingLiftScale = 0.0f;
    params.planingDragScale = 0.0f;
    params.planingSprayDragCoefficient = 0.0f;
    params.aerodynamicMaxToWeight = 0.0f;
    params.hydrodynamicPitchDampingCoefficient = 0.0f;
    params.hydrodynamicYawDampingCoefficient = 0.0f;
    params.hydrodynamicRollDampingCoefficient = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.mass = 900.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 10.0f);

    LinearWaterSurface quartering;
    quartering.xSlope = 0.10f;
    quartering.zSlope = -0.12f;

    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, quartering);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(debug.followingSeaSurfForce.z > 1000.0f);
    assert(debug.followingSeaSurfForce.x < -100.0f);
    assert(std::abs(ft.torque.y) > 100.0f);
}

void TestSquatPeaksNearHumpAndFadesOnPlane() {
    BoatHydroParams params;
    params.beam = 2.0f;
    params.waterlineLength = 6.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.maxThrust = 0.0f;
    params.squatScale = 1.0f;
    params.squatHumpFroude = 0.62f;
    params.squatMaxToWeight = 0.20f;

    FlatWaterSurface water;

    auto computeAtFroude = [&](float fn) {
        BoatHydroController controller(params);
        controller.SetHullMesh(MakePlaningPatch(-0.25f));

        RigidBodyState body;
        body.mass = 1000.0f;
        body.linearVelocity = Vec3(0.0f, 0.0f, fn * std::sqrt(params.gravity * params.waterlineLength));
        controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
        return controller.GetLastDebugState();
    };

    const HydroDebugState low = computeAtFroude(0.06f);
    const HydroDebugState hump = computeAtFroude(params.squatHumpFroude);
    const HydroDebugState planing = computeAtFroude(1.40f);

    assert(std::abs(low.squatForce.y) < 1.0f);
    assert(hump.squatForce.y < -1000.0f);
    assert(std::abs(planing.squatForce.y) < std::abs(hump.squatForce.y) * 0.05f);
}

void TestWaveEncounterTelemetryUsesHullFootprint() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.waterlineLength = 10.0f;
    params.beam = 4.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});

    RigidBodyState body;
    LinearWaterSurface water;
    water.xSlope = 0.25f;
    water.zSlope = 0.10f;

    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(Near(debug.centerWaterHeight, 0.0f, 0.001f));
    assert(Near(debug.bowWaterHeight, 0.5f, 0.001f));
    assert(Near(debug.sternWaterHeight, -0.5f, 0.001f));
    assert(Near(debug.starboardWaterHeight, 0.5f, 0.001f));
    assert(Near(debug.portWaterHeight, -0.5f, 0.001f));
    assert(Near(debug.waveForwardSlope, 0.10f, 0.001f));
    assert(Near(debug.waveLateralSlope, 0.25f, 0.001f));
    assert(Near(debug.waveEncounterPitchDegrees, Degrees(std::atan(0.10f)), 0.01f));
    assert(Near(debug.waveEncounterRollDegrees, Degrees(std::atan(0.25f)), 0.01f));
}

void TestWaveEncounterTelemetryFitsCurvedQuarteringFootprint() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.waterlineLength = 10.0f;
    params.beam = 4.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(HullMesh{});

    RigidBodyState body;
    SineWaveWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();

    const float halfLength = params.waterlineLength * 0.5f;
    const float halfBeam = params.beam * 0.5f;
    const float centerHeight = water.Sample(body.position).height;
    float expectedForwardNumerator = 0.0f;
    float expectedForwardDenominator = 0.0f;
    float expectedLateralNumerator = 0.0f;
    float expectedLateralDenominator = 0.0f;

    auto accumulate = [&](float lateralOffset, float forwardOffset) {
        const Vec3 point =
            body.position +
            Vec3::Right() * lateralOffset +
            Vec3::Forward() * forwardOffset;
        const float relativeHeight = water.Sample(point).height - centerHeight;
        expectedLateralNumerator += lateralOffset * relativeHeight;
        expectedLateralDenominator += lateralOffset * lateralOffset;
        expectedForwardNumerator += forwardOffset * relativeHeight;
        expectedForwardDenominator += forwardOffset * forwardOffset;
    };

    accumulate(0.0f, halfLength);
    accumulate(0.0f, -halfLength);
    accumulate(halfBeam, 0.0f);
    accumulate(-halfBeam, 0.0f);
    accumulate(halfBeam, halfLength);
    accumulate(-halfBeam, halfLength);
    accumulate(halfBeam, -halfLength);
    accumulate(-halfBeam, -halfLength);

    const float expectedForwardSlope = expectedForwardNumerator / expectedForwardDenominator;
    const float expectedLateralSlope = expectedLateralNumerator / expectedLateralDenominator;
    const float oldFourPointForwardSlope =
        (debug.bowWaterHeight - debug.sternWaterHeight) / params.waterlineLength;
    const float oldFourPointLateralSlope =
        (debug.starboardWaterHeight - debug.portWaterHeight) / params.beam;

    assert(Near(debug.waveForwardSlope, expectedForwardSlope, 0.0001f));
    assert(Near(debug.waveLateralSlope, expectedLateralSlope, 0.0001f));
    assert(std::abs(debug.waveForwardSlope - oldFourPointForwardSlope) > 0.0025f);
    assert(std::abs(debug.waveLateralSlope - oldFourPointLateralSlope) > 0.02f);
}

void TestAerodynamicDragUsesApparentWind() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.airDensity = 1.225f;
    params.aerodynamicDragCoefficient = 0.80f;
    params.aerodynamicSideCoefficient = 0.0f;
    params.aerodynamicFrontalArea = 2.0f;
    params.aerodynamicMaxToWeight = 10.0f;

    RigidBodyState body;
    body.mass = 1000.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 20.0f);

    BoatHydroController stillController(params);
    stillController.SetHullMesh(HullMesh{});
    FlatWaterSurface stillAir;
    stillController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, stillAir);
    const HydroDebugState still = stillController.GetLastDebugState();
    const float stillDrag = still.aerodynamicForce.z;

    BoatHydroController tailwindController(params);
    tailwindController.SetHullMesh(HullMesh{});
    FlatWaterSurface tailwind;
    tailwind.windVelocity = Vec3(0.0f, 0.0f, 10.0f);
    tailwindController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, tailwind);
    const HydroDebugState tail = tailwindController.GetLastDebugState();
    const float tailwindDrag = tail.aerodynamicForce.z;

    BoatHydroController headwindController(params);
    headwindController.SetHullMesh(HullMesh{});
    FlatWaterSurface headwind;
    headwind.windVelocity = Vec3(0.0f, 0.0f, -10.0f);
    headwindController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, headwind);
    const HydroDebugState head = headwindController.GetLastDebugState();
    const float headwindDrag = head.aerodynamicForce.z;

    assert(stillDrag < -300.0f);
    assert(std::abs(tailwindDrag) < std::abs(stillDrag));
    assert(std::abs(headwindDrag) > std::abs(stillDrag));
    assert(Near(still.airRelativeSpeed, 20.0f, 0.001f));
    assert(Near(tail.airRelativeSpeed, 10.0f, 0.001f));
    assert(Near(head.airRelativeSpeed, 30.0f, 0.001f));
    assert(Near(tail.airReferenceVelocity.z, 10.0f, 0.001f));
    assert(Near(head.airReferenceVelocity.z, -10.0f, 0.001f));
    assert(Near(head.horizontalAirRelativeVelocity.z, 30.0f, 0.001f));
}

void TestAerodynamicSideForceUsesCrosswind() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.airDensity = 1.225f;
    params.aerodynamicDragCoefficient = 0.0f;
    params.aerodynamicSideCoefficient = 1.0f;
    params.aerodynamicSideArea = 5.0f;
    params.aerodynamicMaxToWeight = 10.0f;
    params.aerodynamicCenterLocalPosition = Vec3(0.0f, 1.0f, 0.0f);

    RigidBodyState body;
    body.mass = 1000.0f;

    BoatHydroController starboardWindController(params);
    starboardWindController.SetHullMesh(HullMesh{});
    FlatWaterSurface starboardWind;
    starboardWind.windVelocity = Vec3(12.0f, 0.0f, 0.0f);
    const ForceTorque starboardWindForces =
        starboardWindController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, starboardWind);
    const HydroDebugState starboardDebug = starboardWindController.GetLastDebugState();

    BoatHydroController portWindController(params);
    portWindController.SetHullMesh(HullMesh{});
    FlatWaterSurface portWind;
    portWind.windVelocity = Vec3(-12.0f, 0.0f, 0.0f);
    const ForceTorque portWindForces =
        portWindController.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, portWind);
    const HydroDebugState portDebug = portWindController.GetLastDebugState();

    assert(starboardDebug.aerodynamicForce.x > 300.0f);
    assert(portDebug.aerodynamicForce.x < -300.0f);
    assert(std::abs(starboardDebug.aerodynamicForce.z) < 1.0f);
    assert(std::abs(portDebug.aerodynamicForce.z) < 1.0f);
    assert(Near(starboardDebug.airReferenceVelocity.x, 12.0f, 0.001f));
    assert(Near(portDebug.airReferenceVelocity.x, -12.0f, 0.001f));
    assert(Near(starboardDebug.horizontalAirRelativeVelocity.x, -12.0f, 0.001f));
    assert(Near(portDebug.horizontalAirRelativeVelocity.x, 12.0f, 0.001f));
    assert(Near(starboardDebug.airRelativeSpeed, 12.0f, 0.001f));
    assert(Near(portDebug.airRelativeSpeed, 12.0f, 0.001f));
    assert(starboardWindForces.torque.z < -300.0f);
    assert(portWindForces.torque.z > 300.0f);
}

void TestHydrodynamicAngularDampingOpposesAngularRates() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.hydrodynamicPitchDampingCoefficient = 0.05f;
    params.hydrodynamicYawDampingCoefficient = 0.05f;
    params.hydrodynamicRollDampingCoefficient = 0.05f;
    params.hydrodynamicAngularDampingMaxToWeightLever = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.linearVelocity = Vec3(0.0f, 0.0f, 8.0f);
    body.angularVelocity = Vec3(0.4f, -0.3f, 0.2f);

    FlatWaterSurface water;
    const ForceTorque ft = controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const Vec3 damping = controller.GetLastDebugState().hydrodynamicDampingTorque;

    assert(damping.x < 0.0f);
    assert(damping.y > 0.0f);
    assert(damping.z < 0.0f);
    assert(Dot(damping, body.angularVelocity) < 0.0f);
    assert(Dot(ft.torque, body.angularVelocity) < 0.0f);
}

void TestHydrodynamicAngularDampingUsesCrossflowSpeed() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.maxHydroForcePerStep = 1.0e9f;
    params.hydrodynamicPitchDampingCoefficient = 0.05f;
    params.hydrodynamicYawDampingCoefficient = 0.05f;
    params.hydrodynamicRollDampingCoefficient = 0.05f;
    params.hydrodynamicAngularDampingMaxToWeightLever = 0.0f;

    BoatHydroController controller(params);
    controller.SetHullMesh(MakePlaningPatch(-0.25f));

    RigidBodyState body;
    body.linearVelocity = Vec3(5.0f, 0.0f, 0.0f);
    body.angularVelocity = Vec3(0.25f, -0.35f, 0.20f);

    FlatWaterSurface water;
    controller.ComputeForces(body, BoatInput{}, 1.0f / 120.0f, water);
    const HydroDebugState& debug = controller.GetLastDebugState();
    const Vec3 damping = debug.hydrodynamicDampingTorque;

    assert(debug.speed < 0.01f);
    assert(debug.speedOverGround > 4.90f);
    assert(Length(damping) > 1.0f);
    assert(Dot(damping, body.angularVelocity) < 0.0f);
}

BoatHydroController MakeReferenceController() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));
    return controller;
}

SimpleBoatSimulator MakeReferenceSimulator() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);
    return simulator;
}

BoatHydroController MakeDisplacementController() {
    const BoatPreset preset = MakeReferenceDisplacementBoatPreset();
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));
    return controller;
}

SimpleBoatSimulator MakeDisplacementSimulator() {
    const BoatPreset preset = MakeReferenceDisplacementBoatPreset();
    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);
    return simulator;
}

BoatHydroController MakeOffshore47Controller() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));
    return controller;
}

SimpleBoatSimulator MakeOffshore47Simulator() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);
    return simulator;
}

void TestReferenceBoatSettlesWithoutThrottle() {
    BoatHydroController controller = MakeReferenceController();
    SimpleBoatSimulator simulator = MakeReferenceSimulator();
    FlatWaterSurface water;
    BoatInput input;

    const float dt = 1.0f / 120.0f;
    for (int i = 0; i < 720; ++i) {
        simulator.Step(controller, input, dt, water);
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(IsFinite(state.position));
    assert(IsFinite(state.linearVelocity));
    assert(std::abs(state.linearVelocity.y) < 0.35f);
    assert(debug.submergedArea > 1.0f);
    assert(debug.buoyancyForce.y > 0.25f * state.mass * controller.GetParams().gravity);
}

void TestDisplacementBoatStaysBelowPlaningRegime() {
    BoatHydroController controller = MakeDisplacementController();
    SimpleBoatSimulator simulator = MakeDisplacementSimulator();
    FlatWaterSurface water;
    BoatInput input;

    const float dt = 1.0f / 120.0f;
    float maxFroude = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    float maxYawRate = 0.0f;

    for (int i = 0; i < 2400; ++i) {
        const float t = static_cast<float>(i) * dt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.steering = t < 14.0f ? 0.0f : 0.45f;

        simulator.Step(controller, input, dt, water);
        const HydroDebugState& debug = controller.GetLastDebugState();
        const RigidBodyState& state = simulator.GetState();
        const float weight = std::max(state.mass * controller.GetParams().gravity, 1.0f);
        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxPlaningLiftToWeight = std::max(maxPlaningLiftToWeight, debug.planingCorrectionForce.y / weight);
        maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(IsFinite(state.position));
    assert(IsFinite(state.linearVelocity));
    assert(debug.speed > 3.0f);
    assert(debug.speed < 11.0f);
    assert(maxFroude < controller.GetParams().planingFullFroude);
    assert(maxPlaningLiftToWeight < 0.12f);
    assert(maxYawRate > 0.03f);
    assert(debug.submergedArea > 2.0f);
}

void TestReferenceBoatAcceleratesOntoPlane() {
    BoatHydroController controller = MakeReferenceController();
    SimpleBoatSimulator simulator = MakeReferenceSimulator();
    FlatWaterSurface water;
    BoatInput input;

    const float dt = 1.0f / 120.0f;
    float settledArea = 0.0f;
    float maxFroude = 0.0f;
    float maxPlaningLift = 0.0f;
    float maxTrimDegrees = 0.0f;
    float minFastSubmergedArea = 1.0e9f;

    for (int i = 0; i < 1800; ++i) {
        const float t = static_cast<float>(i) * dt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = 0.15f;

        simulator.Step(controller, input, dt, water);
        const HydroDebugState& debug = controller.GetLastDebugState();

        if (i == 320) {
            settledArea = debug.submergedArea;
        }

        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxPlaningLift = std::max(maxPlaningLift, debug.planingCorrectionForce.y);
        maxTrimDegrees = std::max(maxTrimDegrees, debug.trimDegrees);
        if (debug.lengthFroude > controller.GetParams().planingFullFroude) {
            minFastSubmergedArea = std::min(minFastSubmergedArea, debug.submergedArea);
        }
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(IsFinite(state.position));
    assert(IsFinite(state.linearVelocity));
    assert(debug.speed > 8.0f);
    assert(debug.speed < 30.0f);
    assert(maxFroude > controller.GetParams().planingFullFroude);
    assert(maxPlaningLift > 1000.0f);
    assert(maxTrimDegrees >= 3.0f);
    assert(settledArea > 1.0f);
    assert(minFastSubmergedArea < settledArea * 0.85f);
}

void TestOffshore47PresetAcceleratesOntoPlane() {
    BoatHydroController controller = MakeOffshore47Controller();
    SimpleBoatSimulator simulator = MakeOffshore47Simulator();
    FlatWaterSurface water;
    BoatInput input;

    const float dt = 1.0f / 120.0f;
    float settledArea = 0.0f;
    float maxFroude = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    float maxTrimDegrees = 0.0f;
    float minFastSubmergedArea = 1.0e9f;

    for (int i = 0; i < 3000; ++i) {
        const float t = static_cast<float>(i) * dt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = t < 6.0f ? 0.04f : 0.28f;
        input.trimTabs = t < 3.0f ? 0.0f : 0.14f * (1.0f - SmoothStep(0.75f, 1.20f, controller.GetLastDebugState().lengthFroude));

        simulator.Step(controller, input, dt, water);
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(simulator.GetState().mass * controller.GetParams().gravity, 1.0f);

        if (i == 360) {
            settledArea = debug.submergedArea;
        }
        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxPlaningLiftToWeight = std::max(maxPlaningLiftToWeight, debug.planingCorrectionForce.y / weight);
        maxTrimDegrees = std::max(maxTrimDegrees, debug.trimDegrees);
        if (debug.lengthFroude > controller.GetParams().planingFullFroude) {
            minFastSubmergedArea = std::min(minFastSubmergedArea, debug.submergedArea);
        }
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(IsFinite(state.position));
    assert(IsFinite(state.linearVelocity));
    assert(IsFinite(state.angularVelocity));
    assert(debug.speed > 12.0f);
    assert(debug.speed < 64.0f);
    assert(maxFroude > controller.GetParams().planingFullFroude);
    assert(maxPlaningLiftToWeight > 0.08f);
    assert(maxTrimDegrees >= 2.0f);
    assert(settledArea > 6.0f);
    assert(minFastSubmergedArea < settledArea * 0.85f);
}

void TestOffshore47PresetHasUsableReverseThrust() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(HullMesh{});
    FlatWaterSurface water;
    BoatInput input;
    input.throttle = -1.0f;

    RigidBodyState body = preset.initialState;
    const float dt = 1.0f / 120.0f;
    for (int i = 0; i < 240; ++i) {
        controller.ComputeForces(body, input, dt, water);
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    assert(preset.hydroParams.reverseThrustScale >= 0.55f);
    assert(preset.hydroParams.engineReverseMaxRpmScale >= 0.65f);
    assert(debug.engineCommandRpm > preset.hydroParams.engineIdleRpm);
    assert(debug.propellerSubmersion > 0.90f);
    assert(debug.thrustForce.z < -25000.0f);
}

void TestOffshore47CanCompletePoweredUTurn() {
    BoatHydroController controller = MakeOffshore47Controller();
    SimpleBoatSimulator simulator = MakeOffshore47Simulator();
    FlatWaterSurface water;
    BoatInput input;

    const float dt = 1.0f / 120.0f;
    float turnStartHeading = 0.0f;
    float maxHeadingChange = 0.0f;
    float maxYawRate = 0.0f;
    float minTurnSpeed = std::numeric_limits<float>::max();
    bool capturedTurnStart = false;

    for (int i = 0; i < 16 * 120; ++i) {
        const float t = static_cast<float>(i) * dt;
        input.throttle = t < 2.5f ? 0.0f : 0.88f;
        input.trim = Clamp(0.040f + 0.125f * SmoothStep(10.0f, 26.0f, controller.GetLastDebugState().speed), -0.22f, 0.36f);
        input.trimTabs = t < 6.0f
            ? 0.12f * (1.0f - SmoothStep(0.75f, 1.20f, controller.GetLastDebugState().lengthFroude))
            : 0.0f;
        input.steering = t >= 8.0f ? 1.0f : 0.0f;

        simulator.Step(controller, input, dt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        assert(StateIsFinite(state));

        if (t >= 8.0f && !capturedTurnStart) {
            turnStartHeading = HeadingDegrees(state);
            capturedTurnStart = true;
        }
        if (capturedTurnStart) {
            const float headingChange = std::abs(WrapSignedDegrees(HeadingDegrees(state) - turnStartHeading));
            maxHeadingChange = std::max(maxHeadingChange, headingChange);
            minTurnSpeed = std::min(minTurnSpeed, debug.speed);
        }
        maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
    }

    assert(capturedTurnStart);
    assert(maxHeadingChange > 150.0f);
    assert(maxYawRate > 0.18f);
    assert(minTurnSpeed > 3.0f);
}

void TestOffshoreVisualAndPhysicsHullWaterlinesAlign() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    const std::filesystem::path assetRoot =
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) / "boats" / "meshy_model";
    const HullMesh physicsHull = LoadHullMeshFromObj(assetRoot / "boat_physics_hull.obj");
    assert(!physicsHull.vertices.empty());

    Vec3 physicsMin(
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max());
    Vec3 physicsMax(
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max());
    for (const Vec3& vertex : physicsHull.vertices) {
        physicsMin.x = std::min(physicsMin.x, vertex.x);
        physicsMin.y = std::min(physicsMin.y, vertex.y);
        physicsMin.z = std::min(physicsMin.z, vertex.z);
        physicsMax.x = std::max(physicsMax.x, vertex.x);
        physicsMax.y = std::max(physicsMax.y, vertex.y);
        physicsMax.z = std::max(physicsMax.z, vertex.z);
    }

    std::ifstream visualFile(assetRoot / "boat_visual_80s_textured.btm");
    assert(visualFile.good());
    Vec3 visualMin = physicsMin;
    Vec3 visualMax = physicsMax;
    visualMin = Vec3(
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max());
    visualMax = Vec3(
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max());
    std::string tag;
    std::size_t visualVertexCount = 0;
    while (visualFile >> tag) {
        if (tag == "vt") {
            Vec3 position;
            Vec3 normal;
            float u = 0.0f;
            float v = 0.0f;
            visualFile >> position.x >> position.y >> position.z >>
                normal.x >> normal.y >> normal.z >> u >> v;
            visualMin.x = std::min(visualMin.x, position.x);
            visualMin.y = std::min(visualMin.y, position.y);
            visualMin.z = std::min(visualMin.z, position.z);
            visualMax.x = std::max(visualMax.x, position.x);
            visualMax.y = std::max(visualMax.y, position.y);
            visualMax.z = std::max(visualMax.z, position.z);
            ++visualVertexCount;
        } else {
            std::string ignored;
            std::getline(visualFile, ignored);
        }
    }
    assert(visualVertexCount > 100000);

    const BoatPreset preset = MakeOffshore47DeepVPreset();
    const float visualKeelWorld = visualMin.y + preset.visualMeshLocalOffset.y;
    const float waterlineError = std::abs(visualKeelWorld - physicsMin.y);
    assert(waterlineError <= 0.05f);
    assert(Near(waterlineError, preset.hydroParams.visualPhysicsWaterlineError, 0.005f));
    assert(Near(visualMax.z - visualMin.z, physicsMax.z - physicsMin.z, 0.01f));
    assert(std::abs((visualMax.x - visualMin.x) - preset.hullDimensions.beam) < 0.01f);

    const std::vector<PlaningHullSectionGeometry> sections =
        ExtractPlaningHullSections(physicsHull);
    assert(sections.size() >= 8 && sections.size() <= 13);
    for (const PlaningHullSectionGeometry& section : sections) {
        assert(section.portChineLocal.x < section.keelLocal.x);
        assert(section.starboardChineLocal.x > section.keelLocal.x);
        assert(section.portChineLocal.y >= section.keelLocal.y - 0.08f);
        assert(section.starboardChineLocal.y >= section.keelLocal.y - 0.08f);
    }

    assert(preset.simulatorConfig.centerOfMassLocal.z > physicsMin.z);
    assert(preset.simulatorConfig.centerOfMassLocal.z < physicsMax.z);
    assert(std::abs(preset.hydroParams.propellerLocalPosition.x) < preset.hullDimensions.beam * 0.5f);
    assert(preset.hydroParams.propellerLocalPosition.z >= physicsMin.z - 0.25f);
    for (const HydroTrimTab& tab : preset.hydroParams.trimTabs) {
        assert(std::abs(tab.localPosition.x) < preset.hullDimensions.beam * 0.5f);
        assert(tab.localPosition.z >= physicsMin.z - 0.25f);
    }
#endif
}

void TestReferenceBoatSteeringCreatesTurnResponse() {
    BoatHydroController controller = MakeReferenceController();
    SimpleBoatSimulator simulator = MakeReferenceSimulator();
    FlatWaterSurface water;
    BoatInput input;

    const float dt = 1.0f / 120.0f;
    float maxControlSurfaceSideForce = 0.0f;
    float maxYawRate = 0.0f;
    float straightSpeed = 0.0f;

    for (int i = 0; i < 1680; ++i) {
        const float t = static_cast<float>(i) * dt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = 0.12f;
        input.steering = t < 9.0f ? 0.0f : 0.65f;

        simulator.Step(controller, input, dt, water);
        const HydroDebugState& debug = controller.GetLastDebugState();
        const RigidBodyState& state = simulator.GetState();

        if (i == 960) {
            straightSpeed = debug.speed;
        }

        maxControlSurfaceSideForce = std::max(
            maxControlSurfaceSideForce,
            std::abs(debug.controlSurfaceForce.x));
        maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(IsFinite(state.position));
    assert(IsFinite(state.linearVelocity));
    assert(IsFinite(state.angularVelocity));
    assert(straightSpeed > 8.0f);
    assert(debug.speed > 5.0f);
    assert(debug.speed < straightSpeed * 1.15f);
    assert(maxControlSurfaceSideForce > 300.0f);
    assert(maxYawRate > 0.1f);
}

void TestOpenWaterWaveSurfaceAnalyticSample() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.SetTime(0.0f);
    water.AddWave(WaveComponent{
        Vec3::Forward(),
        1.0f,
        10.0f,
        0.0f,
        1.0f,
    });

    const WaterSample crest = water.Sample(Vec3(0.0f, 0.0f, 2.5f));
    assert(Near(crest.height, 1.0f, 0.01f));
    assert(Near(Length(crest.normal), 1.0f, 0.01f));
    assert(std::abs(crest.velocity.y) > 0.1f);

    const WaterSample zeroCrossing = water.Sample(Vec3(0.0f, 0.0f, 0.0f));
    assert(Near(zeroCrossing.height, 0.0f, 0.01f));
    assert(zeroCrossing.normal.z < -0.1f);
    assert(zeroCrossing.velocity.z > 0.1f);

    const WaterSample deep = water.Sample(Vec3(0.0f, -4.0f, 0.0f));
    assert(Near(deep.height, zeroCrossing.height, 0.01f));
    assert(Near(deep.normal.z, zeroCrossing.normal.z, 0.01f));
    assert(std::abs(deep.velocity.z) < std::abs(zeroCrossing.velocity.z) * 0.15f);
}

void TestOpenWaterWaveSurfaceFiltersShortWavelengths() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.SetTime(0.0f);

    WaveComponent longWave;
    longWave.direction = Vec3::Forward();
    longWave.amplitude = 0.60f;
    longWave.wavelength = 12.0f;
    longWave.phase = 0.0f;
    longWave.steepness = 1.0f;
    water.AddWave(longWave);

    WaveComponent shortWave;
    shortWave.direction = Vec3::Forward();
    shortWave.amplitude = 0.40f;
    shortWave.wavelength = 1.0f;
    shortWave.phase = Pi * 0.5f;
    shortWave.steepness = 1.0f;
    water.AddWave(shortWave);

    const Vec3 point = Vec3::Zero();
    const WaterSample unfiltered = water.Sample(point);
    const WaterSample filtered = water.SampleFiltered(point, 2.0f);

    assert(unfiltered.height > 0.35f);
    assert(std::abs(filtered.height) < 0.01f);
    assert(Near(Length(filtered.normal), 1.0f, 0.01f));
}

void TestOpenWaterWaveSurfaceStokesCrestShape() {
    WaveComponent wave;
    wave.direction = Vec3::Forward();
    wave.amplitude = 1.0f;
    wave.wavelength = 12.0f;
    wave.phase = 0.0f;
    wave.steepness = 1.0f;

    OpenWaterWaveSurface linear;
    linear.ClearWaves();
    linear.SetTime(0.0f);
    linear.AddWave(wave);

    wave.crestSharpness = 1.0f;
    OpenWaterWaveSurface shaped;
    shaped.ClearWaves();
    shaped.SetTime(0.0f);
    shaped.AddWave(wave);

    const float quarterWavelength = wave.wavelength * 0.25f;
    const WaterSample linearCrest = linear.Sample(Vec3(0.0f, 0.0f, quarterWavelength));
    const WaterSample shapedCrest = shaped.Sample(Vec3(0.0f, 0.0f, quarterWavelength));
    const WaterSample linearTrough = linear.Sample(Vec3(0.0f, 0.0f, quarterWavelength * 3.0f));
    const WaterSample shapedTrough = shaped.Sample(Vec3(0.0f, 0.0f, quarterWavelength * 3.0f));
    const WaterSample shapedZeroCrossing = shaped.Sample(Vec3(0.0f, 0.0f, 0.0f));

    assert(shapedCrest.height > linearCrest.height + 0.20f);
    assert(shapedTrough.height > linearTrough.height + 0.20f);
    assert(shapedZeroCrossing.height < -0.20f);
    assert(Near(Length(shapedCrest.normal), 1.0f, 0.01f));
    assert(IsFinite(shapedZeroCrossing.velocity));
}

void TestOpenWaterWaveSurfaceWakePulseIsSampleable() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.ClearWakes();
    water.SetTime(0.0f);

    WakePulse wake;
    wake.origin = Vec3::Zero();
    wake.direction = Vec3::Forward();
    wake.amplitude = 0.30f;
    wake.wavelength = 4.0f;
    wake.phase = 0.0f;
    wake.lifetime = 4.0f;
    wake.halfWidth = 0.80f;
    wake.length = 12.0f;
    wake.steepness = 0.90f;
    wake.crestSharpness = 0.20f;
    water.AddWakePulse(wake);

    const WaterSample crest = water.Sample(Vec3(0.0f, 0.0f, 1.0f));
    const WaterSample outsideFront = water.Sample(Vec3(0.0f, 0.0f, -1.0f));
    const WaterSample outsideSide = water.Sample(Vec3(4.0f, 0.0f, 1.0f));
    const WaterSample deep = water.Sample(Vec3(0.0f, -3.0f, 1.0f));

    assert(water.GetWakePulseCount() == 1);
    assert(crest.height > 0.08f);
    assert(Near(Length(crest.normal), 1.0f, 0.01f));
    assert(IsFinite(crest.velocity));
    assert(Length(crest.velocity) > 0.05f);
    assert(std::abs(outsideFront.height) < 0.001f);
    assert(std::abs(outsideSide.height) < crest.height * 0.02f);
    assert(Length(deep.velocity) < Length(crest.velocity) * 0.12f);

    water.AdvanceWakes(5.0f);
    assert(water.GetWakePulseCount() == 0);
}

void TestOpenWaterWaveSurfaceWakeAdvectsWithCurrent() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.ClearWakes();
    water.SetTime(0.0f);
    water.SetCurrentVelocity(Vec3(1.25f, 0.0f, -0.50f));

    WakePulse wake;
    wake.origin = Vec3::Zero();
    wake.direction = Vec3::Forward();
    wake.amplitude = 0.30f;
    wake.wavelength = 6.0f;
    wake.phase = 0.0f;
    wake.lifetime = 12.0f;
    wake.halfWidth = 1.0f;
    wake.length = 24.0f;
    wake.steepness = 0.80f;
    water.AddWakePulse(wake);

    constexpr float advanceSeconds = 2.0f;
    water.AdvanceWakes(advanceSeconds);
    assert(water.GetWakePulseCount() == 1);

    const WakePulse& advectedWake = water.GetWakePulses().front();
    const Vec3 expectedOrigin = water.GetCurrentVelocity() * advanceSeconds;
    assert(Near(advectedWake.origin.x, expectedOrigin.x, 0.001f));
    assert(Near(advectedWake.origin.z, expectedOrigin.z, 0.001f));
    assert(Near(advectedWake.age, advanceSeconds, 0.001f));

    const float waveNumber = 2.0f * Pi / wake.wavelength;
    const float omega = std::sqrt(9.80665f * waveNumber);
    const float crestAlong = (Pi * 0.5f + omega * advectedWake.age) / waveNumber;
    assert(crestAlong > 0.0f && crestAlong < advectedWake.length);

    const Vec3 movedCrestPoint =
        advectedWake.origin + NormalizeOr(advectedWake.direction, Vec3::Forward()) * crestAlong;
    const Vec3 staleCrestPoint =
        wake.origin + NormalizeOr(wake.direction, Vec3::Forward()) * crestAlong;
    const WaterSample moved = water.Sample(movedCrestPoint);
    const WaterSample stale = water.Sample(staleCrestPoint);

    assert(moved.height > 0.08f);
    assert(std::abs(stale.height) < std::abs(moved.height) * 0.35f);
    assert(IsFinite(moved.velocity));
}

void TestOpenWaterWaveSurfaceBoatWakeUsesCapacityAndKelvinArms() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.ClearWakes();
    water.SetWakeCapacity(4);

    water.AddBoatWake(Vec3::Zero(), Vec3::Forward(), 12.0f, 6.0f);
    assert(water.GetWakePulseCount() == 3);

    float maxWakeHeight = 0.0f;
    for (const WakePulse& wake : water.GetWakePulses()) {
        const Vec3 samplePoint =
            wake.origin +
            NormalizeOr(wake.direction, Vec3::Forward()) *
                std::max(wake.wavelength * 0.25f, 0.25f);
        const WaterSample sample = water.Sample(samplePoint);
        maxWakeHeight = std::max(maxWakeHeight, std::abs(sample.height));
        assert(IsFinite(sample.velocity));
    }

    water.AddBoatWake(Vec3(0.0f, 0.0f, 2.0f), Vec3::Forward(), 12.0f, 6.0f);
    assert(water.GetWakePulseCount() == 4);
    assert(maxWakeHeight > 0.01f);
}

void TestWakeVisualSegmentsFollowSampledWakePulses() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.ClearWakes();
    water.SetWakeCapacity(8);

    water.AddBoatWake(Vec3::Zero(), Vec3::Forward(), 15.0f, 7.0f);
    assert(water.GetWakePulseCount() == 3);

    std::vector<WakeVisualCrestSegment> segments;
    const std::size_t segmentCount = CollectWakeVisualCrestSegments(water, segments);
    assert(segmentCount == segments.size());
    assert(segmentCount >= 3);

    float maxStrength = 0.0f;
    float maxSampleAeration = 0.0f;
    for (const WakeVisualCrestSegment& segment : segments) {
        assert(IsFinite(segment.start));
        assert(IsFinite(segment.end));
        assert(IsFinite(segment.center));
        assert(segment.strength > 0.025f);
        assert(Length(segment.end - segment.start) > 0.2f);

        const WaterSample sample = water.Sample(segment.center);
        assert(std::abs(segment.center.y - (sample.height + 0.045f)) < 0.08f);
        maxStrength = std::max(maxStrength, segment.strength);
        maxSampleAeration = std::max(maxSampleAeration, sample.aeration);
    }

    assert(maxStrength > 0.15f);
    assert(maxSampleAeration > 0.01f);

    water.AdvanceWakes(30.0f);
    segments.clear();
    assert(CollectWakeVisualCrestSegments(water, segments) == 0);
    assert(segments.empty());
}

void TestBoatWakeEmitterUsesDistanceCadence() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.ClearWakes();
    water.SetWakeCapacity(12);

    BoatWakeEmitter emitter;
    emitter.emitDistance = 2.0f;
    emitter.minSpeed = 2.0f;
    emitter.minSubmergedArea = 0.5f;

    RigidBodyState body;
    HydroDebugState hydro;
    hydro.speed = 8.0f;
    hydro.submergedArea = 4.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 8.0f);

    assert(emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 3);
    assert(emitter.hasLastSternPosition);

    assert(!emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 3);

    body.position.y += 5.0f;
    assert(!emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 3);

    body.position.z += 1.5f;
    assert(!emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 3);

    body.position.z += 1.0f;
    assert(emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 6);

    hydro.speed = 1.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 1.0f);
    body.position.z += 3.0f;
    assert(!emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 6);

    emitter.Reset();
    assert(!emitter.hasLastSternPosition);
    hydro.speed = 8.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 8.0f);
    assert(emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 9);
}

void TestBoatWakeEmitterUsesThroughWaterTravelDirection() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.ClearWakes();
    water.SetWakeCapacity(12);

    BoatWakeEmitter emitter;
    emitter.emitDistance = 1.0f;
    emitter.minSpeed = 2.0f;
    emitter.minSubmergedArea = 0.5f;

    RigidBodyState body;
    HydroDebugState hydro;
    hydro.submergedArea = 4.0f;

    body.linearVelocity = Vec3(0.0f, 0.0f, -4.0f);
    hydro.speed = 0.0f;
    hydro.waterReferenceVelocity = Vec3::Zero();
    assert(emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 3);
    assert(water.GetWakePulses().front().direction.z > 0.90f);

    emitter.Reset();
    water.ClearWakes();
    body.position = Vec3::Zero();
    body.linearVelocity = Vec3(0.0f, 0.0f, 8.0f);
    hydro.speed = 8.0f;
    hydro.waterReferenceVelocity = Vec3(0.0f, 0.0f, 7.0f);
    assert(!emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 0);

    body.linearVelocity = Vec3(3.5f, 0.0f, 0.0f);
    hydro.speed = 0.0f;
    hydro.waterReferenceVelocity = Vec3::Zero();
    assert(emitter.MaybeEmit(water, body, hydro, 6.0f));
    assert(water.GetWakePulseCount() == 3);
    assert(water.GetWakePulses().front().direction.x < -0.90f);
}

void TestOpenWaterWaveSurfaceSampleStatsAreOptionalAndResettable() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.ClearWakes();
    water.SetTime(0.0f);
    water.AddWave(WaveComponent{
        Vec3::Forward(),
        0.4f,
        8.0f,
        0.0f,
        0.9f,
        0.1f,
    });

    WakePulse wake;
    wake.origin = Vec3::Zero();
    wake.direction = Vec3::Forward();
    wake.amplitude = 0.25f;
    wake.wavelength = 4.0f;
    wake.lifetime = 3.0f;
    wake.halfWidth = 1.0f;
    wake.length = 10.0f;
    water.AddWakePulse(wake);

    water.Sample(Vec3(0.0f, 0.0f, 1.0f));
    assert(water.GetSampleStats().sampleCount == 0);

    water.SetSampleStatsEnabled(true);
    water.ResetSampleStats();
    water.Sample(Vec3(0.0f, 0.0f, 1.0f));

    const OpenWaterSampleStats stats = water.GetSampleStats();
    assert(stats.sampleCount == 1);
    assert(stats.waveHeightEvaluations == 1);
    assert(stats.waveVelocityEvaluations == 1);
    assert(stats.wakeEnvelopeTests == 2);
    assert(stats.wakeHeightContributions == 1);
    assert(stats.wakeVelocityContributions == 1);

    water.ResetSampleStats();
    assert(water.GetSampleStats().sampleCount == 0);
    assert(water.GetSampleStats().wakeEnvelopeTests == 0);
}

void TestOpenWaterWaveSurfaceReportsAeratedSteepCrests() {
    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.SetTime(0.0f);
    water.AddWave(WaveComponent{
        Vec3::Forward(),
        0.8f,
        4.0f,
        Pi * 0.5f,
        1.0f,
    });

    const WaterSample crest = water.Sample(Vec3(0.0f, 0.0f, 0.0f));
    const WaterSample trough = water.Sample(Vec3(0.0f, 0.0f, -2.0f));
    const WaterSample deepCrest = water.Sample(Vec3(0.0f, -3.0f, 0.0f));

    assert(crest.height > 0.75f);
    assert(crest.aeration > 0.20f);
    assert(trough.aeration < 0.01f);
    assert(deepCrest.aeration < crest.aeration * 0.05f);
}

void TestWindSeaPresetIsFiniteAndDeterministic() {
    WindSeaPreset preset;
    preset.windSpeed = 11.0f;
    preset.windDirection = Vec3(0.25f, 0.0f, 1.0f);
    preset.significantWaveHeight = 0.9f;
    preset.componentCount = 12;
    preset.seed = 42;

    OpenWaterWaveSurface a;
    a.BuildWindSea(preset);
    a.SetTime(3.5f);

    OpenWaterWaveSurface b;
    b.BuildWindSea(preset);
    b.SetTime(3.5f);

    assert(a.GetWaves().size() == 12);
    assert(b.GetWaves().size() == 12);

    const Vec3 point(17.0f, 0.0f, -9.0f);
    const WaterSample sampleA = a.Sample(point);
    const WaterSample sampleB = b.Sample(point);
    const Vec3 expectedWind = NormalizeOr(Vec3(0.25f, 0.0f, 1.0f), Vec3::Forward()) * preset.windSpeed;

    assert(std::isfinite(sampleA.height));
    assert(IsFinite(sampleA.normal));
    assert(IsFinite(sampleA.velocity));
    assert(IsFinite(sampleA.windVelocity));
    assert(std::isfinite(sampleA.aeration));
    assert(sampleA.aeration >= 0.0f);
    assert(sampleA.aeration <= 1.0f);
    assert(Near(Length(sampleA.normal), 1.0f, 0.01f));
    assert(Near(sampleA.height, sampleB.height, 0.0001f));
    assert(Near(sampleA.normal.x, sampleB.normal.x, 0.0001f));
    assert(Near(sampleA.velocity.z, sampleB.velocity.z, 0.0001f));
    assert(Near(sampleA.windVelocity.x, expectedWind.x, 0.0001f));
    assert(Near(sampleA.windVelocity.z, expectedWind.z, 0.0001f));
}

void TestWindSeaPresetNormalizesSignificantWaveHeight() {
    WindSeaPreset preset;
    preset.windSpeed = 10.0f;
    preset.windDirection = Vec3::Forward();
    preset.significantWaveHeight = 1.2f;
    preset.componentCount = 24;
    preset.seed = 9;
    preset.shortWaveFraction = 0.30f;

    OpenWaterWaveSurface water;
    water.BuildWindSea(preset);

    assert(water.GetWaves().size() == 24);
    assert(Near(EstimateSignificantWaveHeight(water), preset.significantWaveHeight, 0.02f));

    for (const WaveComponent& wave : water.GetWaves()) {
        assert(wave.amplitude > 0.0f);
        assert(wave.wavelength >= 0.8f);
        assert(wave.steepness >= 0.08f);
        assert(wave.steepness <= 0.95f);
        assert(wave.crestSharpness > 0.0f);
        assert(wave.crestSharpness <= 1.0f);
        assert(Dot(NormalizeOr(wave.direction, Vec3::Forward()), Vec3::Forward()) > 0.05f);
    }
}

void TestWindSeaPresetAddsLongSwellSystem() {
    WindSeaPreset preset;
    preset.windSpeed = 7.5f;
    preset.windDirection = Vec3::Forward();
    preset.significantWaveHeight = 0.35f;
    preset.componentCount = 10;
    preset.seed = 99;
    preset.shortWaveFraction = 0.20f;
    preset.swellHeight = 0.70f;
    preset.swellWavelength = 64.0f;
    preset.swellDirection = Vec3::Right();
    preset.swellComponentCount = 4;
    preset.swellDirectionalSpreadDegrees = 4.0f;
    preset.swellSteepness = 0.50f;

    OpenWaterWaveSurface combined;
    combined.BuildWindSea(preset);

    const float expectedCombinedHeight =
        std::sqrt(
            preset.significantWaveHeight * preset.significantWaveHeight +
            preset.swellHeight * preset.swellHeight);
    assert(combined.GetWaves().size() == 14);
    assert(Near(EstimateSignificantWaveHeight(combined), expectedCombinedHeight, 0.03f));
    assert(EnergyWeightedWavelength(combined) > 45.0f);
    assert(Dot(EnergyWeightedDirection(combined, 40.0f), Vec3::Right()) > 0.85f);

    WindSeaPreset swellOnly = preset;
    swellOnly.significantWaveHeight = 0.0f;
    OpenWaterWaveSurface swellWater;
    swellWater.BuildWindSea(swellOnly);

    assert(swellWater.GetWaves().size() == 4);
    assert(Near(EstimateSignificantWaveHeight(swellWater), preset.swellHeight, 0.02f));
    assert(Dot(EnergyWeightedDirection(swellWater, 40.0f), Vec3::Right()) > 0.90f);
}

void TestOpenWaterSeaStatePresetsAreOrderedAndBuildable() {
    const WindSeaPreset flat =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Flat, Vec3(0.2f, 0.0f, 1.0f));
    const WindSeaPreset calm =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Calm, Vec3(0.2f, 0.0f, 1.0f));
    const WindSeaPreset moderate =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Moderate, Vec3(0.2f, 0.0f, 1.0f));
    const WindSeaPreset rough =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Rough, Vec3(0.2f, 0.0f, 1.0f));

    assert(flat.windSpeed == 0.0f);
    assert(flat.significantWaveHeight == 0.0f);
    assert(flat.componentCount == 0);
    assert(flat.swellHeight == 0.0f);
    assert(flat.swellComponentCount == 0);
    assert(calm.seed == 40u);
    assert(moderate.seed == 71u);
    assert(rough.seed == 102u);

    assert(calm.windSpeed < moderate.windSpeed);
    assert(moderate.windSpeed < rough.windSpeed);
    assert(calm.significantWaveHeight < moderate.significantWaveHeight);
    assert(moderate.significantWaveHeight < rough.significantWaveHeight);
    assert(calm.swellHeight < moderate.swellHeight);
    assert(moderate.swellHeight < rough.swellHeight);
    assert(moderate.swellHeight > 0.30f);
    assert(moderate.swellWavelength > 60.0f);
    assert(moderate.swellComponentCount >= 4);
    assert(rough.swellHeight > 0.60f);
    assert(rough.swellWavelength > 85.0f);
    assert(rough.swellComponentCount >= 5);
    assert(calm.shortWaveFraction < moderate.shortWaveFraction);
    assert(moderate.shortWaveFraction < rough.shortWaveFraction);

    auto assertBuilds = [](const WindSeaPreset& preset, std::size_t expectedWaveCount) {
        OpenWaterWaveSurface water;
        water.BuildWindSea(preset);

        const float expectedHeight =
            std::sqrt(
                preset.significantWaveHeight * preset.significantWaveHeight +
                preset.swellHeight * preset.swellHeight);
        assert(water.GetWaves().size() == expectedWaveCount);
        assert(Near(EstimateSignificantWaveHeight(water), expectedHeight, 0.03f));

        const Vec3 expectedWind =
            NormalizeOr(preset.windDirection, Vec3::Forward()) * std::max(preset.windSpeed, 0.5f);
        assert(Near(water.GetWindVelocity().x, expectedWind.x, 0.0001f));
        assert(Near(water.GetWindVelocity().z, expectedWind.z, 0.0001f));
    };

    assertBuilds(calm, 10);
    assertBuilds(moderate, 16);
    assertBuilds(rough, 23);

    const WindSeaPreset customSeed =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Moderate, Vec3::Forward(), 777u);
    assert(customSeed.seed == 777u);
}

void TestWaterVisualWindStreaksRespondToWind() {
    WaterSample calm;
    calm.normal = Vec3::Up();
    calm.height = 0.18f;
    calm.windVelocity = Vec3::Zero();

    WaterSample windy = calm;
    windy.windVelocity = Vec3(0.0f, 0.0f, 13.0f);

    double calmSum = 0.0;
    double windySum = 0.0;
    double calmGlintSum = 0.0;
    double windyGlintSum = 0.0;
    int windyPixels = 0;
    constexpr int sampleCount = 21 * 21;
    for (int ix = -10; ix <= 10; ++ix) {
        for (int iz = -10; iz <= 10; ++iz) {
            const Vec3 world(static_cast<float>(ix) * 1.7f, 0.0f, static_cast<float>(iz) * 1.7f);
            const float calmStreak = WindStreakBlendForWaterSample(calm, world, 4.25f);
            const float windyStreak = WindStreakBlendForWaterSample(windy, world, 4.25f);
            const Vec3 calmNormal = DetailWaterNormal(calm.normal, world, 4.25f, calm.windVelocity);
            const Vec3 windyNormal = DetailWaterNormal(windy.normal, world, 4.25f, windy.windVelocity);
            calmSum += calmStreak;
            windySum += windyStreak;
            calmGlintSum += AnisotropicGlintBlendForWaterSample(calm, calmNormal, Vec3::Up(), world, 4.25f);
            windyGlintSum += AnisotropicGlintBlendForWaterSample(windy, windyNormal, Vec3::Up(), world, 4.25f);
            if (windyStreak > 0.25f) {
                ++windyPixels;
            }
        }
    }

    const float calmAverage = static_cast<float>(calmSum / sampleCount);
    const float windyAverage = static_cast<float>(windySum / sampleCount);
    const float calmGlintAverage = static_cast<float>(calmGlintSum / sampleCount);
    const float windyGlintAverage = static_cast<float>(windyGlintSum / sampleCount);
    const Vec3 flatNormal = DetailWaterNormal(Vec3::Up(), Vec3(3.0f, 0.0f, 5.0f), 1.5f);
    const Vec3 windNormal = DetailWaterNormal(Vec3::Up(), Vec3(3.0f, 0.0f, 5.0f), 1.5f, windy.windVelocity);

    assert(calmAverage < 0.001f);
    assert(windyAverage > 0.04f);
    assert(calmGlintAverage < 0.001f);
    assert(windyGlintAverage > 0.002f);
    assert(windyPixels > sampleCount / 16);
    assert(Length(windNormal - flatNormal) > 0.005f);
}

void TestWaterVisualCrestTroughAndGlintShaping() {
    WaterSample crest;
    crest.height = 0.40f;
    crest.normal = NormalizeOr(Vec3(0.18f, 0.98f, 0.10f), Vec3::Up());
    crest.windVelocity = Vec3(0.0f, 0.0f, 13.5f);
    crest.aeration = 0.04f;

    WaterSample trough = crest;
    trough.height = -0.42f;
    trough.normal = NormalizeOr(Vec3(-0.12f, 0.99f, -0.10f), Vec3::Up());
    trough.aeration = 0.0f;

    const Vec3 crestWorld(3.5f, crest.height, 5.0f);
    const Vec3 troughWorld(3.5f, trough.height, 5.0f);
    const Vec3 crestNormal = DetailWaterNormal(crest.normal, crestWorld, 2.0f, crest.windVelocity);
    const Vec3 troughNormal = DetailWaterNormal(trough.normal, troughWorld, 2.0f, trough.windVelocity);

    const float crestHighlight = CrestHighlightBlendForWaterSample(crest, crestNormal, 60.0f);
    const float troughHighlight = CrestHighlightBlendForWaterSample(trough, troughNormal, 60.0f);
    const float crestShadow = TroughShadowBlendForWaterSample(crest, crestNormal);
    const float troughShadow = TroughShadowBlendForWaterSample(trough, troughNormal);
    const float glint = AnisotropicGlintBlendForWaterSample(crest, crestNormal, Vec3::Up(), crestWorld, 2.0f);
    const Vec3 grazingView = NormalizeOr(Vec3(0.0f, 0.18f, -0.98f), Vec3::Up());
    const Vec3 glitterView = NormalizeOr(Vec3(0.12f, 0.34f, 0.93f), Vec3::Up());
    const float sunGlitter =
        SunGlitterBlendForWaterSample(crest, crestNormal, glitterView, crestWorld, 180.0f, 2.0f);
    const float nearHorizonReflection =
        HorizonReflectionBlendForWaterSample(crest, crestNormal, grazingView, 40.0f);
    const float farHorizonReflection =
        HorizonReflectionBlendForWaterSample(crest, crestNormal, grazingView, 480.0f);
    const float crestFoamTexture = FoamTextureBlendForWaterSample(crest, crestNormal, crestWorld, 2.0f);
    const float troughFoamTexture = FoamTextureBlendForWaterSample(trough, troughNormal, troughWorld, 2.0f);

    WaterSample foamy = crest;
    foamy.height = 0.55f;
    foamy.aeration = 0.52f;
    const Vec3 choppyCrest = ChoppyWaterVisualPosition(foamy, Vec3(0.0f, foamy.height, 0.0f), 0.85f, 0.60f);
    const Vec3 choppyTrough = ChoppyWaterVisualPosition(trough, Vec3(0.0f, trough.height, 0.0f), 0.85f, 0.60f);
    float minFoamTexture = 1.0f;
    float maxFoamTexture = 0.0f;
    for (int i = 0; i < 18; ++i) {
        const Vec3 world(
            1.25f + static_cast<float>(i) * 0.77f,
            foamy.height,
            3.0f + static_cast<float>(i % 5) * 1.11f);
        const float foamTexture = FoamTextureBlendForWaterSample(foamy, crestNormal, world, 2.0f);
        minFoamTexture = std::min(minFoamTexture, foamTexture);
        maxFoamTexture = std::max(maxFoamTexture, foamTexture);
    }

    const WaterVisualRgb crestColor =
        ShadeOpenWaterSample(crest, crestWorld, Vec3::Up(), 60.0f, 2.0f);
    const WaterVisualRgb troughColor =
        ShadeOpenWaterSample(trough, troughWorld, Vec3::Up(), 60.0f, 2.0f);
    const WaterVisualRgb nearReflectionColor =
        ShadeOpenWaterSample(crest, crestWorld, grazingView, 40.0f, 2.0f);
    const WaterVisualRgb farReflectionColor =
        ShadeOpenWaterSample(crest, crestWorld, grazingView, 480.0f, 2.0f);

    assert(crestHighlight > 0.25f);
    assert(crestHighlight > troughHighlight + 0.12f);
    assert(troughShadow > 0.25f);
    assert(troughShadow > crestShadow + 0.12f);
    assert(glint > 0.001f);
    assert(sunGlitter > 0.001f);
    assert(farHorizonReflection > nearHorizonReflection + 0.08f);
    assert(crestFoamTexture > troughFoamTexture + 0.08f);
    assert(maxFoamTexture - minFoamTexture > 0.18f);
    assert(std::abs(choppyCrest.y - foamy.height) < 0.001f);
    assert(Length(ProjectOnPlane(choppyCrest, Vec3::Up())) > Length(ProjectOnPlane(choppyTrough, Vec3::Up())) + 0.06f);
    assert(Length(ProjectOnPlane(choppyCrest, Vec3::Up())) <= 0.60f + 0.001f);
    assert(WaterVisualLuminance(crestColor) > WaterVisualLuminance(troughColor) + 12.0f);
    assert(WaterVisualLuminance(farReflectionColor) > WaterVisualLuminance(nearReflectionColor) + 1.0f);
}

void TestWindSeaPresetProducesAerationAtSteepAggregateCrests() {
    WindSeaPreset rough;
    rough.windSpeed = 12.5f;
    rough.windDirection = Vec3(0.15f, 0.0f, 1.0f);
    rough.significantWaveHeight = 0.95f;
    rough.componentCount = 18;
    rough.seed = 31;
    rough.shortWaveFraction = 0.48f;

    OpenWaterWaveSurface water;
    water.BuildWindSea(rough);

    float maxSurfaceAeration = 0.0f;
    float maxDeepAeration = 0.0f;
    for (int t = 0; t < 16; ++t) {
        water.SetTime(static_cast<float>(t) * 0.45f);
        for (int ix = -8; ix <= 8; ++ix) {
            for (int iz = -8; iz <= 8; ++iz) {
                const Vec3 meanPoint(
                    static_cast<float>(ix) * 2.5f,
                    0.0f,
                    static_cast<float>(iz) * 2.5f);
                const WaterSample mean = water.Sample(meanPoint);
                const WaterSample surface = water.Sample(Vec3(meanPoint.x, mean.height, meanPoint.z));
                const WaterSample deep = water.Sample(Vec3(meanPoint.x, mean.height - 3.0f, meanPoint.z));
                maxSurfaceAeration = std::max(maxSurfaceAeration, surface.aeration);
                maxDeepAeration = std::max(maxDeepAeration, deep.aeration);
            }
        }
    }

    assert(maxSurfaceAeration > 0.02f);
    assert(maxDeepAeration < maxSurfaceAeration * 0.05f);
}

void TestWindSeaPeakWavelengthTracksWindSpeed() {
    WindSeaPreset lowWind;
    lowWind.windSpeed = 6.0f;
    lowWind.significantWaveHeight = 0.8f;
    lowWind.componentCount = 24;
    lowWind.seed = 17;
    lowWind.shortWaveFraction = 0.20f;

    WindSeaPreset highWind = lowWind;
    highWind.windSpeed = 12.0f;

    OpenWaterWaveSurface lowWater;
    lowWater.BuildWindSea(lowWind);

    OpenWaterWaveSurface highWater;
    highWater.BuildWindSea(highWind);

    assert(Near(EstimateSignificantWaveHeight(lowWater), lowWind.significantWaveHeight, 0.02f));
    assert(Near(EstimateSignificantWaveHeight(highWater), highWind.significantWaveHeight, 0.02f));
    assert(EnergyWeightedWavelength(highWater) > EnergyWeightedWavelength(lowWater) * 2.0f);
}

void TestWaveWorksDemoInteropMatchesSampleDefaults() {
    const WaveWorksInteropConfig config = MakeWaveWorksDemoLikeInteropConfig();

    assert(config.simulation.useBeaufortScale);
    assert(config.simulation.enableCpuDisplacementReadback);
    assert(config.simulation.enableGpuDisplacement);
    assert(config.simulation.useComputeApi);
    assert(config.simulation.useExtremeDetail);
    assert(config.simulation.readbackFifoEntries >= 3);

    assert(Near(config.windWaves.baseWindDirection.x, 1.0f, 1.0e-4f));
    assert(Near(config.windWaves.baseWindDirection.z, 0.0f, 1.0e-4f));
    assert(Near(config.windWaves.baseWindSpeed, 4.7f, 1.0e-4f));
    assert(Near(config.windWaves.baseFetchKm, 0.1f, 1.0e-4f));
    assert(Near(config.windWaves.swellWindSpeed, 1.5f, 1.0e-4f));
    assert(Near(config.windWaves.swellFetchKm, 520.0f, 1.0e-4f));
    assert(Near(config.windWaves.uvWarpingAmplitude, 0.03f, 1.0e-4f));
    assert(Near(config.windWaves.uvWarpingFrequency, 2.0f, 1.0e-4f));
    assert(Near(config.windWaves.foamGenerationThreshold, 0.37f, 1.0e-4f));
    assert(Near(config.windWaves.foamGenerationAmount, 0.12f, 1.0e-4f));

    assert(config.localWaves.gridSize == 512);
    assert(Near(config.localWaves.domainSizeMeters, 200.0f, 1.0e-4f));
    assert(config.quadtree.cellCount == 64);
    assert(config.quadtree.maxLodNumber == 15);
}

void TestWaveWorksInteropMapsWindSeaPreset() {
    WindSeaPreset preset =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Rough, Vec3(0.25f, 0.0f, 1.0f), 33);
    preset.windSpeed = 12.0f;
    preset.significantWaveHeight = 1.6f;
    preset.swellHeight = 0.7f;
    preset.swellWavelength = 55.0f;
    preset.swellDirection = Vec3(-0.45f, 0.0f, 1.0f);

    const WaveWorksInteropConfig config = MakeWaveWorksInteropConfig(preset);

    assert(!config.simulation.useBeaufortScale);
    assert(config.simulation.enableCpuDisplacementReadback);
    assert(config.windWaves.baseWindSpeed == preset.windSpeed);
    assert(Near(Length(config.windWaves.baseWindDirection), 1.0f, 1.0e-4f));
    assert(config.windWaves.baseFetchKm >= 0.1f);
    assert(config.windWaves.baseSpectrumPeaking >= 1.0f);
    assert(config.windWaves.baseAmplitudeMultiplier > 1.0f);
    assert(config.windWaves.swellAmplitudeMultiplier > 0.0f);
    assert(config.windWaves.swellFetchKm > config.windWaves.baseFetchKm);
    assert(config.windWaves.foamGenerationThreshold < config.windWaves.foamWhitecapsThreshold);
    assert(config.localWaves.domainSizeMeters >= 160.0f);
    assert(config.quadtree.maxLodNumber >= 15);

#if BOATPHYSICS_HAS_WAVEWORKS
    const GFSDK_WaveWorks_Wind_Waves_Simulation_Parameters params =
        MakeGFSDKWindWaveParameters(config.windWaves);
    const GFSDK_WaveWorks_Wind_Waves_Simulation_Settings settings =
        MakeGFSDKWindWaveSettings(config.simulation);
    const GFSDK_WaveWorks_Local_Waves_Simulation_Settings localSettings =
        MakeGFSDKLocalWaveSettings(config.simulation, config.localWaves);
    const GFSDK_WaveWorks_Quadtree_Params quadtreeParams =
        MakeGFSDKQuadtreeParams(config.quadtree);

    assert(Near(params.base_wind_speed, preset.windSpeed, 1.0e-4f));
    assert(settings.use_Beaufort_scale == false);
    assert(settings.enable_CPU_driven_displacement_calculation);
    assert(localSettings.simulation_domain_grid_size == config.localWaves.gridSize);
    assert(quadtreeParams.cell_count == config.quadtree.cellCount);
#endif
}

void TestReferenceBoatRunsOnModerateWindSea() {
    BoatHydroController controller = MakeReferenceController();
    SimpleBoatSimulator simulator = MakeReferenceSimulator();

    const WindSeaPreset preset =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Moderate, Vec3(0.2f, 0.0f, 1.0f), 7);

    OpenWaterWaveSurface water;
    water.BuildWindSea(preset);

    BoatInput input;
    input.trim = 0.10f;

    const float dt = 1.0f / 120.0f;
    float maxFroude = 0.0f;
    float maxSlamming = 0.0f;
    float maxSubmergedArea = 0.0f;

    for (int i = 0; i < 1800; ++i) {
        const float t = static_cast<float>(i) * dt;
        water.SetTime(t);
        input.throttle = t < 3.0f ? 0.0f : 0.9f;

        simulator.Step(controller, input, dt, water);
        const HydroDebugState& debug = controller.GetLastDebugState();
        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxSlamming = std::max(maxSlamming, debug.slammingForce.y);
        maxSubmergedArea = std::max(maxSubmergedArea, debug.submergedArea);
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();

    assert(IsFinite(state.position));
    assert(IsFinite(state.linearVelocity));
    assert(IsFinite(state.angularVelocity));
    assert(debug.speed > 6.0f);
    assert(debug.speed < 32.0f);
    assert(maxFroude > controller.GetParams().planingStartFroude);
    assert(maxSubmergedArea > 1.0f);
    assert(maxSlamming > 0.0f);
}

BoatHydroController MakeMatchedOffshore47Controller() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller(preset.hydroParams);
#if defined(BOATPHYSICS_ASSET_ROOT)
    const HullMesh matchedHull = LoadHullMeshFromObj(
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" / "meshy_model" / "boat_physics_hull.obj");
    if (!matchedHull.vertices.empty()) {
        controller.SetHullMesh(matchedHull);
        return controller;
    }
#endif
    controller.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));
    return controller;
}

RigidBodyState MakeSectionalReentryBody(float height = 0.0f, float downwardSpeed = 3.0f) {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    RigidBodyState body = preset.initialState;
    body.position = Vec3(0.0f, height, 0.0f);
    body.orientation = Quat::FromAxisAngle(Vec3::Right(), Radians(2.5f));
    body.linearVelocity = Vec3(0.0f, -downwardSpeed, 50.0f);
    return body;
}

void TestOffshoreSectionalContactMatrix() {
    const float dt = 1.0f / 120.0f;
    const BoatInput input{};

    ZRangeWaterSurface aftWater;
    aftWater.minZ = -8.0f;
    aftWater.maxZ = -3.5f;
    BoatHydroController aftController = MakeMatchedOffshore47Controller();
    const RigidBodyState body = MakeSectionalReentryBody();
    aftController.ComputeForces(body, input, dt, aftWater);
    const HydroDebugState aft = aftController.GetLastDebugState();
    assert(aft.aftKeelDepth > aft.foreKeelDepth + 1.0f);

    ZRangeWaterSurface midWater;
    midWater.minZ = -1.0f;
    midWater.maxZ = 1.0f;
    BoatHydroController midController = MakeMatchedOffshore47Controller();
    midController.ComputeForces(body, input, dt, midWater);
    const HydroDebugState mid = midController.GetLastDebugState();
    assert(mid.midKeelDepth > mid.aftKeelDepth + 1.0f);
    assert(mid.midKeelDepth > mid.foreKeelDepth + 1.0f);

    HalfPlaneWaterSurface asymmetricWater;
    BoatHydroController asymmetricController = MakeMatchedOffshore47Controller();
    const ForceTorque asymmetricForce =
        asymmetricController.ComputeForces(body, input, dt, asymmetricWater);
    const HydroDebugState asymmetric = asymmetricController.GetLastDebugState();
    assert(std::abs(asymmetric.portChineClearance - asymmetric.starboardChineClearance) > 1.0f);
    assert(std::abs(asymmetricForce.torque.z) > 1.0f);
}

void TestOffshoreCrestAndTroughContactRemainSectional() {
    const float dt = 1.0f / 120.0f;
    RigidBodyState body = MakeSectionalReentryBody(1.25f, 2.5f);

    SineWaveWaterSurface crest;
    crest.amplitude = 0.85f;
    crest.wavelength = 42.0f;
    crest.direction = Vec3::Forward();
    crest.phase = Pi * 0.5f;
    BoatHydroController crestController = MakeMatchedOffshore47Controller();
    crestController.ComputeForces(body, BoatInput{}, dt, crest);
    const HydroDebugState crestDebug = crestController.GetLastDebugState();

    SineWaveWaterSurface trough = crest;
    trough.phase = -Pi * 0.5f;
    BoatHydroController troughController = MakeMatchedOffshore47Controller();
    troughController.ComputeForces(body, BoatInput{}, dt, trough);
    const HydroDebugState troughDebug = troughController.GetLastDebugState();

    assert(crestDebug.sprayRootProjectedArea > troughDebug.sprayRootProjectedArea + 0.05f);
    assert(IsFinite(crestDebug.sectionalReentryForce));
    assert(IsFinite(troughDebug.sectionalReentryForce));
}

void TestAeratedWakeSoftensButDoesNotRemoveSectionalReentry() {
    const float dt = 1.0f / 120.0f;
    const RigidBodyState body = MakeSectionalReentryBody(0.35f, 4.0f);
    AeratedFlatWaterSurface clean;
    clean.aeration = 0.0f;
    AeratedFlatWaterSurface wake;
    wake.aeration = 0.78f;

    BoatHydroController cleanController = MakeMatchedOffshore47Controller();
    BoatHydroController wakeController = MakeMatchedOffshore47Controller();
    cleanController.ComputeForces(body, BoatInput{}, dt, clean);
    wakeController.ComputeForces(body, BoatInput{}, dt, wake);
    const float cleanForce = Length(cleanController.GetLastDebugState().sectionalReentryForce);
    const float wakeForce = Length(wakeController.GetLastDebugState().sectionalReentryForce);

    assert(cleanForce > 1.0f);
    assert(wakeForce > 1.0f);
    assert(wakeForce < cleanForce * 0.96f);
    assert(wakeController.GetLastDebugState().planingAeration > 0.5f);
}

void TestOffshoreRideStateCapturesAirborneTouchdownCycle() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));

    FlatWaterSurface water;
    BoatInput input;
    input.throttle = 0.75f;
    const float dt = 1.0f / 120.0f;

    RigidBodyState body = preset.initialState;
    body.position.y = 3.0f;
    body.linearVelocity = Vec3(0.0f, 0.8f, 35.0f);
    for (int i = 0; i < 10; ++i) {
        controller.ComputeForces(body, input, dt, water);
    }

    const HydroDebugState airborne = controller.GetLastDebugState();
    assert(airborne.ridePhase == HydroRidePhase::Airborne);
    assert(airborne.hullContact01 < 0.08f);
    assert(airborne.airborneDuration > 0.04f);
    assert(airborne.touchdownCount == 0);

    body.position.y = -0.42f;
    body.linearVelocity = Vec3(0.0f, -3.2f, 35.0f);
    const ForceTorque touchdownForces = controller.ComputeForces(body, input, dt, water);
    const HydroDebugState touchdown = controller.GetLastDebugState();

    assert(touchdown.ridePhase == HydroRidePhase::Touchdown);
    assert(touchdown.touchdownEvent);
    assert(touchdown.touchdownCount == 1);
    assert(touchdown.lastAirborneDuration >= airborne.airborneDuration);
    assert(touchdown.touchdownNormalSpeed > 1.0f);
    assert(touchdown.touchdownFirstContactFromTransom >= 0.0f);
    assert(touchdown.touchdownFirstContactFromTransom <= 1.0f);
    assert(touchdown.sectionalWettedAreaGrowthRate > 0.0f);
    assert(Length(touchdown.sectionalReentryForce) > 0.0f);
    assert(touchdown.impactDissipationPower > 0.0f);
    assert(touchdown.impactAerationEnergy > 0.0f);
    assert(touchdown.impactAerationFeedback > 0.0f);
    assert(touchdown.impactAerationRadius > preset.hullDimensions.beam * 0.5f);
    assert(IsFinite(touchdownForces.force));
    assert(IsFinite(touchdownForces.torque));

    controller.ComputeForces(body, input, dt, water);
    const HydroDebugState feedback = controller.GetLastDebugState();
    assert(!feedback.touchdownEvent);
    assert(feedback.touchdownCount == 1);
    assert(feedback.submergedAeration > 0.0f);
    assert(feedback.planingAeration > 0.0f);

    controller.ResetDynamicState();
    assert(controller.GetLastDebugState().touchdownCount == 1);
    controller.ComputeForces(body, input, dt, water);
    assert(controller.GetLastDebugState().touchdownCount == 0);
}

void TestWaveAwareThrottleAssistPreservesManualControlAndCutsInFlight() {
    WaveAwareThrottleAssist assist;
    HydroDebugState debug;
    const float dt = 1.0f / 120.0f;

    assist.Reset(1.0f);
    debug.ridePhase = HydroRidePhase::Airborne;
    float assisted = 1.0f;
    for (int i = 0; i < 30; ++i) {
        assisted = assist.Update(1.0f, debug, dt, true);
    }
    assert(assisted < 0.70f);
    assert(assisted >= assist.GetParams().minimumAheadThrottle);
    assert(assist.GetState().intervention > 0.25f);

    debug.ridePhase = HydroRidePhase::PropellerRehook;
    for (int i = 0; i < 60; ++i) {
        assisted = assist.Update(1.0f, debug, dt, true);
    }
    assert(assisted > 0.90f);

    assert(assist.Update(0.72f, debug, dt, false) == 0.72f);
    assert(assist.Update(-0.45f, debug, dt, true) == -0.45f);
}

} // namespace

int main() {
#if defined(_MSC_VER) && defined(_DEBUG)
    _CrtSetReportMode(_CRT_ERROR, _CRTDBG_MODE_FILE);
    _CrtSetReportFile(_CRT_ERROR, _CRTDBG_FILE_STDERR);
    _CrtSetReportMode(_CRT_ASSERT, _CRTDBG_MODE_FILE);
    _CrtSetReportFile(_CRT_ASSERT, _CRTDBG_FILE_STDERR);
#endif

    TestObjHullLoaderParsesAndTransformsMesh();
    TestObjHullLoaderSupportsNegativeIndicesAndObjFaceSyntax();
    TestStagedMeshyPhysicsHullLoadsAndFloats();
    TestOffshoreVisualAndPhysicsHullWaterlinesAlign();
    TestStagedMeshyPhysicsHullPlanesAndTurns();
    TestStagedMeshyPrototypeVisualMeshFacesForward();
    TestStagedMeshyTopDownLiveryFacesForward();
    TestStagedMeshyVisualGlbIsPresent();
    TestBoatClassesTurnTheirHullHeading();
    TestBoatClassesTurnWithSignedHeading();
    TestBuoyancyOnSubmergedTriangle();
    TestAeratedWaterReducesPanelLoads();
    TestForceCapTelemetryReportsClippedLoads();
    TestTriangleClippingHalfSubmerged();
    TestBuoyancyUsesPressureWeightedCenter();
    TestPressureAndSlammingOpposeDownwardEntry();
    TestSlammingIsTransientWaterEntry();
    TestDeadriseSoftensSlammingImpact();
    TestVerticalSidePanelsDoNotCreateUpwardSlamming();
    TestAddedMassOpposesHeaveAcceleration();
    TestThrustAppliedAtPropellerCreatesTorque();
    TestPropellerAdvanceRatioReducesThrustAtHighSpeed();
    TestAeratedWaterReducesPropellerBite();
    TestEngineLoadCouplingPullsRpmDownUnderStaticPropLoad();
    TestNeutralPropellerWindmillingDragOpposesCoast();
    TestPropellerCavitationReducesHighLoadStaticThrust();
    TestPropellerWalkCreatesLowSpeedReverseYaw();
    TestCounterRotatingTwinPropellersCancelWalkAndRollTorque();
    TestPropellerVentilationBuildsAndRecoversOverTime();
    TestPropTrimChangesPitchTorqueDirection();
    TestReverseSteeringScaleReducesVectoredThrustYaw();
    TestControlSurfaceSteeringProducesYawTorque();
    TestPropWashGivesRudderAuthorityAtLowSpeed();
    TestPropWashVisualCueTracksPropTelemetry();
    TestBowImpactVisualCueTracksBowTelemetry();
    TestBoatWaterVfxSystemUsesBudgetsAndReportsDrops();
    TestBoatWaterVfxSystemLodGatesDetailedAndLowWake();
    TestBoatWaterVfxSystemFeatureTogglesAreIsolated();
    TestBoatWaterVfxSystemEntryExitEventsAreOneShot();
    TestBoatWaterVfxSystemPropWashUsesSubmersionAndVentilation();
    TestBoatWaterVfxSystemWakePulsesEmitRippleCommands();
    TestBoatWaterVfxSystemIsDeterministicForSameInputSequence();
    TestControlSurfaceVentilationReducesNearSurfaceLift();
    TestAeratedWaterReducesControlSurfaceAuthority();
    TestControlSurfaceVentilationBuildsAndRecoversOverTime();
    TestTrimTabsCreateSternLiftAndBowDownTorque();
    TestAeratedWaterReducesTrimTabSternLift();
    TestTrimTabBalanceCreatesRollTorque();
    TestLateralDragOpposesSideSlip();
    TestKeelLateralPlaneOpposesSideslipAtLocalHullPoint();
    TestKeelLateralPlaneDampsYawRate();
    TestChineRailGripOpposesPlaningSideslipAtLoadedEdge();
    TestTurnBankingMomentUsesChineRailSideLoad();
    TestPlaningCorrectionActivatesAboveFroudeThreshold();
    TestSavitskyEquilibriumSolverFeedsPlaningCorrection();
    TestPlaningCorrectionFadesOnTinyCrestExitPatch();
    TestPlaningTrimUsesLocalWaterNormal();
    TestPlaningCorrectionFallsBackToLocalWaterNormalWhenSupportIsPoor();
    TestPlaningLiftCorrectionBuildsWithFiniteResponse();
    TestPlaningVentilationReducesAeratedSavitskyLift();
    TestPlaningVentilationPersistsAfterAiredOutRunningSurface();
    TestPlaningCenterOfPressureMovesWithFiniteResponse();
    TestPlaningPitchDampingOpposesPitchRateAtRunningSurface();
    TestPlaningRollDampingOpposesRollRateAtRunningSurface();
    TestPlaningWettedLengthUsesProjectedAreaNotDistantSprayPatch();
    TestPlaningLiftUsesEffectiveWettedBeam();
    TestTransomVentilationRelievesAftSuctionDrag();
    TestPlaningSprayDragAppliesWithoutLiftCorrection();
    TestPlaningDragOpposesLocalRunningSurfaceFlow();
    TestCurrentChangesHydrodynamicSpeedAndPlaning();
    TestThroughWaterVelocityTelemetryUsesReferenceWater();
    TestPlaningUsesPlaningSurfaceWaterVelocity();
    TestWaveResistanceReliefUsesPlaningSurfaceFroude();
    TestWaterReferenceVelocityUsesSubmergedCentroid();
    TestWaveResistanceCreatesDisplacementHumpDrag();
    TestWaveResistanceOpposesHorizontalThroughWaterPath();
    TestWaveSlopeResistanceAppliesOnlyWhenClimbing();
    TestBowImpactOpposesSteepRisingWaveFace();
    TestFollowingSeaSurfForcePushesDownWaveFace();
    TestBowFlareReserveOpposesBowStuffing();
    TestBowSteeringOpposesSideslipWhenForebodyIsBuried();
    TestQuarteringFollowingSeaCreatesSternYawMoment();
    TestSquatPeaksNearHumpAndFadesOnPlane();
    TestWaveEncounterTelemetryUsesHullFootprint();
    TestWaveEncounterTelemetryFitsCurvedQuarteringFootprint();
    TestAerodynamicDragUsesApparentWind();
    TestAerodynamicSideForceUsesCrosswind();
    TestHydrodynamicAngularDampingOpposesAngularRates();
    TestHydrodynamicAngularDampingUsesCrossflowSpeed();
    TestReferenceBoatSettlesWithoutThrottle();
    TestDisplacementBoatStaysBelowPlaningRegime();
    TestReferenceBoatAcceleratesOntoPlane();
    TestOffshore47PresetAcceleratesOntoPlane();
    TestOffshore47PresetHasUsableReverseThrust();
    TestOffshore47CanCompletePoweredUTurn();
    TestReferenceBoatSteeringCreatesTurnResponse();
    TestOpenWaterWaveSurfaceAnalyticSample();
    TestOpenWaterWaveSurfaceFiltersShortWavelengths();
    TestOpenWaterWaveSurfaceStokesCrestShape();
    TestOpenWaterWaveSurfaceWakePulseIsSampleable();
    TestOpenWaterWaveSurfaceWakeAdvectsWithCurrent();
    TestOpenWaterWaveSurfaceBoatWakeUsesCapacityAndKelvinArms();
    TestWakeVisualSegmentsFollowSampledWakePulses();
    TestBoatWakeEmitterUsesDistanceCadence();
    TestBoatWakeEmitterUsesThroughWaterTravelDirection();
    TestOpenWaterWaveSurfaceSampleStatsAreOptionalAndResettable();
    TestOpenWaterWaveSurfaceReportsAeratedSteepCrests();
    TestWindSeaPresetIsFiniteAndDeterministic();
    TestWindSeaPresetNormalizesSignificantWaveHeight();
    TestWindSeaPresetAddsLongSwellSystem();
    TestOpenWaterSeaStatePresetsAreOrderedAndBuildable();
    TestWaterVisualWindStreaksRespondToWind();
    TestWaterVisualCrestTroughAndGlintShaping();
    TestWindSeaPresetProducesAerationAtSteepAggregateCrests();
    TestWindSeaPeakWavelengthTracksWindSpeed();
    TestWaveWorksDemoInteropMatchesSampleDefaults();
    TestWaveWorksInteropMapsWindSeaPreset();
    TestReferenceBoatRunsOnModerateWindSea();
    TestOffshoreSectionalContactMatrix();
    TestOffshoreCrestAndTroughContactRemainSectional();
    TestAeratedWakeSoftensButDoesNotRemoveSectionalReentry();
    TestOffshoreRideStateCapturesAirborneTouchdownCycle();
    TestWaveAwareThrottleAssistPreservesManualControlAndCutsInFlight();

    std::cout << "BoatHydroController tests passed\n";
    return 0;
}
