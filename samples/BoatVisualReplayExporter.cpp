#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/OpenWaterWaveSurface.h"
#include "BoatPhysics/SimpleBoatSimulator.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace BoatPhysics;

namespace {

constexpr float kDt = 1.0f / 120.0f;
constexpr float kDurationSeconds = 32.0f;
constexpr float kOutputHz = 30.0f;

std::filesystem::path AssetRootPath() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    return std::filesystem::path(BOATPHYSICS_ASSET_ROOT);
#else
    return std::filesystem::current_path() / "assets";
#endif
}

float AutoTrimTarget(const HydroDebugState& debug, float throttle) {
    const float throttleBlend = SmoothStep(0.10f, 0.65f, throttle);
    if (throttleBlend <= 0.0f) {
        return 0.02f;
    }

    const float planeBlend = SmoothStep(0.95f, 1.45f, debug.lengthFroude);
    const float tuckedTrim = 0.03f;
    const float cruiseTrim = 0.30f;
    return (tuckedTrim + (cruiseTrim - tuckedTrim) * planeBlend) * throttleBlend;
}

float AutoTrimTabTarget(const HydroDebugState& debug, float throttle) {
    const float throttleBlend = SmoothStep(0.20f, 0.75f, throttle);
    const float launchRelief = 1.0f - SmoothStep(0.75f, 1.25f, debug.lengthFroude);
    return 0.14f * throttleBlend * launchRelief;
}

BoatInput InputAtTime(float t, const HydroDebugState& debug, BoatInput previous) {
    BoatInput input = previous;

    const float targetThrottle =
        t < 1.0f ? 0.0f :
        t < 4.0f ? (t - 1.0f) / 3.0f :
        t < 27.0f ? 0.92f :
        0.35f;
    input.throttle += (targetThrottle - input.throttle) * Saturate(kDt * 2.8f);

    float targetSteering = 0.0f;
    if (t > 12.0f && t < 20.0f) {
        targetSteering = 0.42f;
    } else if (t >= 22.0f && t < 27.0f) {
        targetSteering = -0.30f;
    }
    input.steering += (targetSteering - input.steering) * Saturate(kDt * 5.0f);

    const float trimTarget = AutoTrimTarget(debug, std::max(targetThrottle, input.throttle));
    const float tabTarget = AutoTrimTabTarget(debug, std::max(targetThrottle, input.throttle));
    input.trim += (trimTarget - input.trim) * Saturate(kDt * 1.7f);
    input.trimTabs += (tabTarget - input.trimTabs) * Saturate(kDt * 2.4f);
    input.trimTabBalance = 0.0f;
    return input;
}

void ConfigureWater(OpenWaterWaveSurface& water) {
    const WindSeaPreset sea =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Calm, Vec3(0.25f, 0.0f, 1.0f), 71);
    water.BuildWindSea(sea);
}

void WriteVec3(std::ostream& out, const Vec3& value) {
    out << '[' << value.x << ',' << value.y << ',' << value.z << ']';
}

void WriteQuat(std::ostream& out, const Quat& value) {
    out << '[' << value.w << ',' << value.x << ',' << value.y << ',' << value.z << ']';
}

} // namespace

int main(int argc, char** argv) {
    const std::filesystem::path outputPath = argc > 1
        ? std::filesystem::path(argv[1])
        : AssetRootPath() / "boats" / "meshy_model" / "drive_replay.json";
    const std::filesystem::path hullPath =
        AssetRootPath() / "boats" / "meshy_model" / "boat_physics_hull.obj";

    BoatPreset preset = MakeOffshore47DeepVPreset();
    preset.displayName = "Meshy 80s Offshore Speedboat";

    HullMesh hull = LoadHullMeshFromObj(hullPath);
    if (hull.vertices.empty() || hull.indices.empty()) {
        std::cerr << "Could not load physics hull: " << hullPath << '\n';
        return 1;
    }

    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(hull);

    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);

    OpenWaterWaveSurface water;
    ConfigureWater(water);

    std::filesystem::create_directories(outputPath.parent_path());
    std::ofstream out(outputPath);
    if (!out) {
        std::cerr << "Could not write replay: " << outputPath << '\n';
        return 1;
    }

    out << std::fixed << std::setprecision(5);
    out << "{\n";
    out << "  \"name\": \"Meshy physics replay\",\n";
    out << "  \"source\": \"BoatVisualReplayExporter\",\n";
    out << "  \"dt\": " << (1.0f / kOutputHz) << ",\n";
    out << "  \"duration\": " << kDurationSeconds << ",\n";
    out << "  \"visualModel\": \"boat_visual.glb\",\n";
    out << "  \"physicsHull\": \"boat_physics_hull.obj\",\n";
    out << "  \"units\": \"meters\",\n";
    out << "  \"samples\": [\n";

    BoatInput input;
    HydroDebugState debug;
    const int totalSteps = static_cast<int>(std::ceil(kDurationSeconds / kDt));
    const int outputStride = static_cast<int>(std::round((1.0f / kOutputHz) / kDt));
    bool first = true;

    for (int step = 0; step <= totalSteps; ++step) {
        const float t = static_cast<float>(step) * kDt;
        water.SetTime(t);
        input = InputAtTime(t, debug, input);
        simulator.Step(controller, input, kDt, water);
        debug = controller.GetLastDebugState();

        if (step % outputStride != 0 && step != totalSteps) {
            continue;
        }

        const RigidBodyState& state = simulator.GetState();
        if (!first) {
            out << ",\n";
        }
        first = false;

        out << "    {\"t\":" << t << ",\"position\":";
        WriteVec3(out, state.position);
        out << ",\"orientation\":";
        WriteQuat(out, state.orientation);
        out << ",\"speed\":" << debug.speed;
        out << ",\"speedOverGround\":" << debug.speedOverGround;
        out << ",\"froude\":" << debug.lengthFroude;
        out << ",\"trimDegrees\":" << debug.trimDegrees;
        out << ",\"submergedArea\":" << debug.submergedArea;
        out << ",\"planingArea\":" << debug.planingArea;
        out << ",\"planingLift\":" << debug.planingCorrectionForce.y;
        out << ",\"slamming\":" << debug.slammingForce.y;
        out << ",\"throttle\":" << input.throttle;
        out << ",\"steering\":" << input.steering;
        out << ",\"driveTrim\":" << input.trim;
        out << '}';
    }

    out << "\n  ]\n";
    out << "}\n";

    std::cout << "Wrote " << outputPath << '\n';
    return 0;
}
