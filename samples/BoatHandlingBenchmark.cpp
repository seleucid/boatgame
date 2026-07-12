#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/CustomOcean.h"
#include "BoatPhysics/OpenWaterWaveSurface.h"
#include "BoatPhysics/WaveAwareThrottleAssist.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace BoatPhysics;

namespace {

constexpr float kDt = 1.0f / 120.0f;
constexpr float kWaterSampleBudgetPerTick = 900.0f;
constexpr float kWaveEvaluationBudgetPerTick = 35000.0f;
constexpr float kWakeEnvelopeTestBudgetPerTick = 9000.0f;

struct Metric {
    std::string name;
    float value = 0.0f;
    std::string unit;
    std::string target;
    bool pass = true;
};

struct Scenario {
    std::string name;
    std::vector<Metric> metrics;
    bool pass = true;
};

struct BenchmarkHullContact {
    float aft = 0.0f;
    float mid = 0.0f;
    float fore = 0.0f;
    float total = 0.0f;
};

bool IsFiniteQuat(const Quat& q) {
    return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}

bool StateIsFinite(const RigidBodyState& state) {
    return IsFinite(state.position) &&
           IsFinite(state.linearVelocity) &&
           IsFinite(state.angularVelocity) &&
           IsFiniteQuat(state.orientation);
}

int Steps(float seconds) {
    return static_cast<int>(std::ceil(seconds / kDt));
}

float Weight(const SimpleBoatSimulator& simulator, const BoatHydroController& controller) {
    return simulator.GetState().mass * controller.GetParams().gravity;
}

float BankDegrees(const RigidBodyState& state) {
    const Vec3 right = NormalizeOr(state.orientation.Rotate(Vec3::Right()), Vec3::Right());
    return Degrees(std::asin(Clamp(Dot(right, Vec3::Up()), -1.0f, 1.0f)));
}

float PitchDegrees(const RigidBodyState& state) {
    const Vec3 forward = NormalizeOr(state.orientation.Rotate(Vec3::Forward()), Vec3::Forward());
    return Degrees(std::asin(Clamp(Dot(forward, Vec3::Up()), -1.0f, 1.0f)));
}

BenchmarkHullContact EstimateRenderedHullContact(
    const BoatPreset& preset,
    const BoatHydroController& controller,
    const RigidBodyState& body,
    const IWaterSurface& water) {
    const Vec3 basisRight = NormalizeOr(body.orientation.Rotate(Vec3::Right()), Vec3::Right());
    const Vec3 basisUp = NormalizeOr(body.orientation.Rotate(Vec3::Up()), Vec3::Up());
    const Vec3 basisForward = NormalizeOr(body.orientation.Rotate(Vec3::Forward()), Vec3::Forward());
    const Quat visualPitch =
        Quat::FromAxisAngle(Vec3::Right(), preset.visualMeshPitchOffsetRadians);
    const auto transformVisualPoint = [&](const Vec3& local) {
        const Vec3 visualLocal = visualPitch.Rotate(local) + preset.visualMeshLocalOffset;
        return body.position +
            basisRight * visualLocal.x +
            basisUp * visualLocal.y +
            basisForward * visualLocal.z;
    };

    const std::vector<PlaningHullSectionGeometry>& sections =
        controller.GetPlaningHullSections();
    if (sections.size() >= 4) {
        struct ZoneSum {
            float contact = 0.0f;
            int count = 0;
        };
        ZoneSum aft;
        ZoneSum mid;
        ZoneSum fore;
        const float minZ = sections.front().localZ;
        const float maxZ = sections.back().localZ;
        const float range = std::max(maxZ - minZ, 0.01f);
        const float visualKeelCorrection =
            -std::max(controller.GetParams().visualPhysicsWaterlineError, 0.0f);
        const auto pointContact = [&](Vec3 local) {
            local.y += visualKeelCorrection;
            const Vec3 world = body.position +
                basisRight * local.x + basisUp * local.y + basisForward * local.z;
            const WaterSample sample = water.Sample(world);
            return SmoothStep(-0.035f, 0.11f, sample.height - world.y);
        };
        for (const PlaningHullSectionGeometry& section : sections) {
            const float sectionContact =
                pointContact(section.keelLocal) * 0.35f +
                pointContact(section.portChineLocal) * 0.325f +
                pointContact(section.starboardChineLocal) * 0.325f;
            const float fraction = Saturate((section.localZ - minZ) / range);
            ZoneSum* zone = fraction < 0.34f ? &aft : (fraction < 0.67f ? &mid : &fore);
            zone->contact += sectionContact;
            ++zone->count;
        }
        const auto average = [](const ZoneSum& zone) {
            return zone.count > 0
                ? Saturate(zone.contact / static_cast<float>(zone.count))
                : 0.0f;
        };
        BenchmarkHullContact contact;
        contact.aft = average(aft);
        contact.mid = average(mid);
        contact.fore = average(fore);
        contact.total = std::max(contact.aft, std::max(contact.mid, contact.fore));
        return contact;
    }

    const float length = std::max(preset.hullDimensions.length, 1.0f);
    const float beam = std::max(preset.hullDimensions.beam, 0.5f);
    const float halfBeam = beam * 0.5f;
    const float keelY =
        preset.hullDimensions.transomChineY -
        std::tan(Radians(preset.hullDimensions.deadriseDegrees)) * halfBeam;

    const auto probeContact = [&](const Vec3& localProbe) {
        const Vec3 probe = transformVisualPoint(localProbe);
        const WaterSample sample = water.Sample(probe);
        const float visualDepth = sample.height - probe.y;
        return SmoothStep(-0.045f, 0.18f, visualDepth);
    };
    const auto zoneContact = [&](const auto& probes) {
        float contactSum = 0.0f;
        float contactMax = 0.0f;
        for (const Vec3& localProbe : probes) {
            const float contact = probeContact(localProbe);
            contactSum += contact;
            contactMax = std::max(contactMax, contact);
        }
        const float meanContact = contactSum / static_cast<float>(probes.size());
        return Saturate(contactMax * 0.72f + meanContact * 0.48f);
    };

    const std::array<Vec3, 4> aftProbes = {{
        Vec3(0.0f, keelY, -length * 0.48f),
        Vec3(-beam * 0.40f, preset.hullDimensions.transomChineY, -length * 0.40f),
        Vec3(beam * 0.40f, preset.hullDimensions.transomChineY, -length * 0.40f),
        Vec3(0.0f, keelY, -length * 0.32f),
    }};
    const std::array<Vec3, 4> midProbes = {{
        Vec3(0.0f, keelY, -length * 0.18f),
        Vec3(0.0f, keelY, length * 0.02f),
        Vec3(-beam * 0.43f, preset.hullDimensions.transomChineY + 0.02f, length * 0.05f),
        Vec3(beam * 0.43f, preset.hullDimensions.transomChineY + 0.02f, length * 0.05f),
    }};
    const std::array<Vec3, 4> foreProbes = {{
        Vec3(0.0f, keelY + preset.hullDimensions.bowKeelRise * 0.34f, length * 0.43f),
        Vec3(0.0f, keelY + preset.hullDimensions.bowKeelRise * 0.18f, length * 0.28f),
        Vec3(-beam * 0.30f, preset.hullDimensions.transomChineY + 0.06f, length * 0.28f),
        Vec3(beam * 0.30f, preset.hullDimensions.transomChineY + 0.06f, length * 0.28f),
    }};

    BenchmarkHullContact contact;
    contact.aft = zoneContact(aftProbes);
    contact.mid = zoneContact(midProbes);
    contact.fore = zoneContact(foreProbes);
    contact.total = std::max(contact.aft, std::max(contact.mid, contact.fore));
    return contact;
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

float ForwardDrag(const Vec3& force, const RigidBodyState& state) {
    const Vec3 forward = NormalizeOr(
        ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()),
        Vec3::Forward());
    return std::max(-Dot(force, forward), 0.0f);
}

float SignedForwardSpeed(const RigidBodyState& state) {
    const Vec3 forward = NormalizeOr(
        ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()),
        Vec3::Forward());
    return Dot(state.linearVelocity, forward);
}

float FractionFromTransom(const RigidBodyState& state, const Vec3& worldPoint, float hullLength) {
    const float safeLength = std::max(hullLength, 0.01f);
    const Vec3 local = state.orientation.Conjugate().Rotate(worldPoint - state.position);
    return (local.z + safeLength * 0.5f) / safeLength;
}

void AddMetric(
    Scenario& scenario,
    const std::string& name,
    float value,
    const std::string& unit,
    const std::string& target,
    bool pass) {
    scenario.metrics.push_back(Metric{name, value, unit, target, pass});
    scenario.pass = scenario.pass && pass;
}

struct ForceCapPeaks {
    float maxHitsPerTick = 0.0f;
    float maxLostMagnitude = 0.0f;
    float maxRatio = 0.0f;
};

void UpdateForceCapPeaks(const HydroDebugState& debug, ForceCapPeaks& peaks) {
    peaks.maxHitsPerTick =
        std::max(peaks.maxHitsPerTick, static_cast<float>(debug.cappedForceCount));
    peaks.maxLostMagnitude =
        std::max(peaks.maxLostMagnitude, debug.cappedForceMagnitudeLost);
    peaks.maxRatio =
        std::max(peaks.maxRatio, debug.maxForceCapRatio);
}

void AddForceCapMetrics(Scenario& scenario, const ForceCapPeaks& peaks) {
    AddMetric(
        scenario,
        "max_force_cap_hits",
        peaks.maxHitsPerTick,
        "count",
        "0",
        peaks.maxHitsPerTick < 0.5f);
    AddMetric(
        scenario,
        "max_force_cap_lost",
        peaks.maxLostMagnitude,
        "N",
        "info",
        true);
    AddMetric(
        scenario,
        "max_force_cap_ratio",
        peaks.maxRatio,
        "ratio",
        "info",
        true);
}

struct RideHarshnessPeaks {
    float maxVerticalLoadDeltaG = 0.0f;
    float rmsVerticalLoadDeltaG = 0.0f;
    float maxPitchRateDegreesPerSecond = 0.0f;
    float maxRollRateDegreesPerSecond = 0.0f;

    float verticalLoadDeltaSumSq = 0.0f;
    int sampleCount = 0;
};

Vec3 RideLoadForce(const HydroDebugState& debug) {
    return debug.buoyancyForce +
           debug.viscousDragForce +
           debug.pressureDragForce +
           debug.lateralDragForce +
           debug.keelLateralForce +
           debug.addedMassForce +
           debug.slammingForce +
           debug.sectionalReentryForce +
           debug.waveResistanceForce +
           debug.waveSlopeResistanceForce +
           debug.followingSeaSurfForce +
           debug.bowImpactForce +
           debug.bowFlareForce +
           debug.bowSteeringForce +
           debug.squatForce +
           debug.aerodynamicForce +
           debug.planingCorrectionForce +
           debug.planingDragForce +
           debug.planingPitchDampingForce +
           debug.planingRollDampingForce +
           debug.chineRailForce +
           debug.controlSurfaceForce +
           debug.trimTabForce +
           debug.thrustForce +
           debug.propellerDragForce +
           debug.propellerWalkForce;
}

void UpdateRideHarshnessPeaks(
    const RigidBodyState& state,
    const HydroDebugState& debug,
    float weight,
    RideHarshnessPeaks& peaks) {
    const float safeWeight = std::max(weight, 1.0f);
    const Vec3 loadForce = RideLoadForce(debug);
    const float verticalLoadG = loadForce.y / safeWeight;
    const float verticalLoadDeltaG = std::abs(verticalLoadG - 1.0f);
    if (std::isfinite(verticalLoadDeltaG)) {
        peaks.maxVerticalLoadDeltaG =
            std::max(peaks.maxVerticalLoadDeltaG, verticalLoadDeltaG);
        peaks.verticalLoadDeltaSumSq += verticalLoadDeltaG * verticalLoadDeltaG;
        ++peaks.sampleCount;
    }

    const Vec3 localAngularVelocity = state.orientation.Conjugate().Rotate(state.angularVelocity);
    peaks.maxPitchRateDegreesPerSecond = std::max(
        peaks.maxPitchRateDegreesPerSecond,
        std::abs(Degrees(localAngularVelocity.x)));
    peaks.maxRollRateDegreesPerSecond = std::max(
        peaks.maxRollRateDegreesPerSecond,
        std::abs(Degrees(localAngularVelocity.z)));
}

void FinalizeRideHarshnessPeaks(RideHarshnessPeaks& peaks) {
    if (peaks.sampleCount > 0) {
        peaks.rmsVerticalLoadDeltaG =
            std::sqrt(peaks.verticalLoadDeltaSumSq / static_cast<float>(peaks.sampleCount));
    }
}

void AddRideHarshnessMetrics(
    Scenario& scenario,
    const RideHarshnessPeaks& peaks,
    float maxVerticalLoadDeltaG,
    float maxRmsVerticalLoadDeltaG,
    float maxPitchRateDegreesPerSecond,
    float maxRollRateDegreesPerSecond,
    const std::string& maxVerticalLoadTarget,
    const std::string& rmsVerticalLoadTarget,
    const std::string& pitchRateTarget,
    const std::string& rollRateTarget) {
    AddMetric(
        scenario,
        "max_vertical_load_delta_g",
        peaks.maxVerticalLoadDeltaG,
        "g",
        maxVerticalLoadTarget,
        peaks.maxVerticalLoadDeltaG < maxVerticalLoadDeltaG);
    AddMetric(
        scenario,
        "rms_vertical_load_delta_g",
        peaks.rmsVerticalLoadDeltaG,
        "g",
        rmsVerticalLoadTarget,
        peaks.rmsVerticalLoadDeltaG < maxRmsVerticalLoadDeltaG);
    AddMetric(
        scenario,
        "max_pitch_rate",
        peaks.maxPitchRateDegreesPerSecond,
        "deg/s",
        pitchRateTarget,
        peaks.maxPitchRateDegreesPerSecond < maxPitchRateDegreesPerSecond);
    AddMetric(
        scenario,
        "max_roll_rate",
        peaks.maxRollRateDegreesPerSecond,
        "deg/s",
        rollRateTarget,
        peaks.maxRollRateDegreesPerSecond < maxRollRateDegreesPerSecond);
}

void UpdateWaterSamplePeaks(
    const OpenWaterSampleStats& stats,
    float& maxSamples,
    float& maxWaveEvaluations,
    float& maxWakeEnvelopeTests,
    float& maxWakeContributions) {
    maxSamples = std::max(maxSamples, static_cast<float>(stats.sampleCount));
    maxWaveEvaluations = std::max(
        maxWaveEvaluations,
        static_cast<float>(stats.waveHeightEvaluations + stats.waveVelocityEvaluations));
    maxWakeEnvelopeTests = std::max(
        maxWakeEnvelopeTests,
        static_cast<float>(stats.wakeEnvelopeTests));
    maxWakeContributions = std::max(
        maxWakeContributions,
        static_cast<float>(stats.wakeHeightContributions + stats.wakeVelocityContributions));
}

BoatHydroController MakeController(const ReferenceSpeedboatPreset& preset) {
    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));
    return controller;
}

SimpleBoatSimulator MakeSimulator(const ReferenceSpeedboatPreset& preset, const RigidBodyState& initialState) {
    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(initialState);
    return simulator;
}

WindSeaPreset MakeModerateSeaPreset() {
    WindSeaPreset sea;
    sea.windSpeed = 8.0f;
    sea.windDirection = Vec3(0.2f, 0.0f, 1.0f);
    sea.significantWaveHeight = 0.45f;
    sea.componentCount = 12;
    sea.seed = 7;
    sea.crestSharpness = 0.30f;
    return sea;
}

WindSeaPreset MakeRoughSeaPreset(std::uint32_t seed) {
    WindSeaPreset sea;
    sea.windSpeed = 12.5f;
    sea.windDirection = Vec3(0.15f, 0.0f, 1.0f);
    sea.significantWaveHeight = 0.95f;
    sea.componentCount = 18;
    sea.seed = seed;
    sea.shortWaveFraction = 0.48f;
    sea.crestSharpness = 0.42f;
    return sea;
}

WindSeaPreset MakeDirectionalSeaPreset(const Vec3& direction, std::uint32_t seed) {
    WindSeaPreset sea;
    sea.windSpeed = 10.5f;
    sea.windDirection = direction;
    sea.significantWaveHeight = 0.70f;
    sea.componentCount = 14;
    sea.seed = seed;
    sea.shortWaveFraction = 0.38f;
    sea.crestSharpness = 0.34f;
    return sea;
}

Scenario RunDisplacementMotorboat() {
    const BoatPreset preset = MakeReferenceDisplacementBoatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    float maxFroude = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    float maxWaveDragToWeight = 0.0f;
    float maxKeelLateralToWeight = 0.0f;
    float maxYawRate = 0.0f;
    float settledArea = 0.0f;

    for (int i = 0; i < Steps(20.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.steering = t < 14.0f ? 0.0f : 0.45f;

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);

        if (i == Steps(3.0f)) {
            settledArea = debug.submergedArea;
        }
        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxPlaningLiftToWeight = std::max(maxPlaningLiftToWeight, debug.planingCorrectionForce.y / weight);
        maxWaveDragToWeight = std::max(maxWaveDragToWeight, Length(debug.waveResistanceForce) / weight);
        maxKeelLateralToWeight = std::max(maxKeelLateralToWeight, Length(debug.keelLateralForce) / weight);
        maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();

    Scenario scenario{"displacement_motorboat"};
    AddMetric(scenario, "final_speed", debug.speed, "m/s", "3..11", debug.speed > 3.0f && debug.speed < 11.0f);
    AddMetric(scenario, "max_froude", maxFroude, "Fn", "<planingFull", maxFroude < controller.GetParams().planingFullFroude);
    AddMetric(scenario, "max_planing_lift_to_weight", maxPlaningLiftToWeight, "ratio", "<0.12", maxPlaningLiftToWeight < 0.12f);
    AddMetric(scenario, "max_wave_drag_to_weight", maxWaveDragToWeight, "ratio", ">0.04", maxWaveDragToWeight > 0.04f);
    AddMetric(scenario, "max_keel_lateral_to_weight", maxKeelLateralToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_yaw_rate", maxYawRate, "rad/s", ">0.03", maxYawRate > 0.03f);
    AddMetric(scenario, "settled_submerged_area", settledArea, "m^2", ">2", settledArea > 2.0f);
    AddMetric(scenario, "finite_state", StateIsFinite(state) ? 1.0f : 0.0f, "bool", "1", StateIsFinite(state));
    return scenario;
}

Scenario RunStaticFloat() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    for (int i = 0; i < Steps(8.0f); ++i) {
        simulator.Step(controller, input, kDt, water);
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();
    const float buoyancyWeightRatio = debug.buoyancyForce.y / std::max(Weight(simulator, controller), 1.0f);

    Scenario scenario{"static_float"};
    AddMetric(scenario, "final_y", state.position.y, "m", "-0.30..0.80", state.position.y > -0.30f && state.position.y < 0.80f);
    AddMetric(scenario, "vertical_speed", std::abs(state.linearVelocity.y), "m/s", "<0.35", std::abs(state.linearVelocity.y) < 0.35f);
    AddMetric(scenario, "submerged_area", debug.submergedArea, "m^2", ">1.0", debug.submergedArea > 1.0f);
    AddMetric(scenario, "buoyancy_to_weight", buoyancyWeightRatio, "ratio", "0.45..1.65", buoyancyWeightRatio > 0.45f && buoyancyWeightRatio < 1.65f);
    AddMetric(scenario, "finite_state", StateIsFinite(state) ? 1.0f : 0.0f, "bool", "1", StateIsFinite(state));
    return scenario;
}

Scenario RunDropRecovery() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    RigidBodyState start = preset.initialState;
    start.position.y += 1.5f;

    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, start);
    FlatWaterSurface water;
    BoatInput input;

    float maxSlammingToWeight = 0.0f;
    float minSlammingDeadriseFactor = 1.0f;
    float maxAddedMassToWeight = 0.0f;
    float maxAbsVerticalSpeed = 0.0f;
    for (int i = 0; i < Steps(10.0f); ++i) {
        simulator.Step(controller, input, kDt, water);
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        maxSlammingToWeight = std::max(maxSlammingToWeight, debug.slammingForce.y / weight);
        if (debug.slammingForce.y > weight * 0.001f) {
            minSlammingDeadriseFactor =
                std::min(minSlammingDeadriseFactor, debug.slammingDeadriseFactor);
        }
        maxAddedMassToWeight = std::max(maxAddedMassToWeight, Length(debug.addedMassForce) / weight);
        maxAbsVerticalSpeed = std::max(maxAbsVerticalSpeed, std::abs(simulator.GetState().linearVelocity.y));
    }

    const RigidBodyState& state = simulator.GetState();
    Scenario scenario{"drop_recovery"};
    AddMetric(scenario, "max_vertical_speed", maxAbsVerticalSpeed, "m/s", "<8.0", maxAbsVerticalSpeed < 8.0f);
    AddMetric(scenario, "max_slamming_to_weight", maxSlammingToWeight, "ratio", ">0.20", maxSlammingToWeight > 0.20f);
    AddMetric(scenario, "min_slamming_deadrise_factor", minSlammingDeadriseFactor, "ratio", "info", true);
    AddMetric(scenario, "max_added_mass_to_weight", maxAddedMassToWeight, "ratio", ">0.05", maxAddedMassToWeight > 0.05f);
    AddMetric(scenario, "final_vertical_speed", std::abs(state.linearVelocity.y), "m/s", "<0.80", std::abs(state.linearVelocity.y) < 0.80f);
    AddMetric(scenario, "finite_state", StateIsFinite(state) ? 1.0f : 0.0f, "bool", "1", StateIsFinite(state));
    return scenario;
}

Scenario RunAcceleration() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    float timeToPlane = -1.0f;
    float maxFroude = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    float maxPlaningDragToWeight = 0.0f;
    float maxPlaningPitchDampingToWeight = 0.0f;
    float maxPlaningRollDampingToWeight = 0.0f;
    float maxWaveDragToWeight = 0.0f;
    float maxSquatToWeight = 0.0f;
    float maxTransomVentilation = 0.0f;
    float maxPlaningVentilation = 0.0f;
    float maxPlaningCpLag = 0.0f;
    float minPlaningLiftLag = 1.0f;
    float averagePlaningLiftLag = 0.0f;
    float maxPropellerCavitation = 0.0f;
    float maxEngineLoadRatio = 0.0f;
    float maxEngineRpmDrop = 0.0f;
    float maxTrimDegrees = 0.0f;
    float settledSubmergedArea = 0.0f;
    float minPlaningSubmergedArea = 1.0e9f;
    float averagePlaningSubmergedArea = 0.0f;
    float averagePlaningTrimDegrees = 0.0f;
    float averagePlaningCpFromTransom = 0.0f;
    int settledSamples = 0;
    int planingSamples = 0;
    int planingCpSamples = 0;
    ForceCapPeaks forceCaps;

    for (int i = 0; i < Steps(18.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = t < 4.8f ? 0.05f : 0.52f;

        simulator.Step(controller, input, kDt, water);
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        UpdateForceCapPeaks(debug, forceCaps);

        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxPlaningLiftToWeight = std::max(maxPlaningLiftToWeight, debug.planingCorrectionForce.y / weight);
        maxPlaningDragToWeight = std::max(maxPlaningDragToWeight, ForwardDrag(debug.planingDragForce, simulator.GetState()) / weight);
        maxPlaningPitchDampingToWeight =
            std::max(maxPlaningPitchDampingToWeight, Length(debug.planingPitchDampingForce) / weight);
        maxPlaningRollDampingToWeight =
            std::max(maxPlaningRollDampingToWeight, Length(debug.planingRollDampingForce) / weight);
        maxWaveDragToWeight = std::max(maxWaveDragToWeight, Length(debug.waveResistanceForce) / weight);
        maxSquatToWeight = std::max(maxSquatToWeight, std::max(-debug.squatForce.y, 0.0f) / weight);
        maxTransomVentilation = std::max(maxTransomVentilation, debug.transomVentilation);
        maxPlaningVentilation = std::max(maxPlaningVentilation, debug.planingVentilation);
        maxPlaningCpLag = std::max(maxPlaningCpLag, debug.planingCenterOfPressureLag);
        maxPropellerCavitation = std::max(maxPropellerCavitation, debug.propellerCavitation);
        maxEngineLoadRatio = std::max(maxEngineLoadRatio, debug.engineLoadRatio);
        maxEngineRpmDrop = std::max(maxEngineRpmDrop, debug.engineLoadRpmDrop);
        maxTrimDegrees = std::max(maxTrimDegrees, debug.trimDegrees);
        if (t >= 2.2f && t < 3.0f) {
            settledSubmergedArea += debug.submergedArea;
            ++settledSamples;
        }
        if (timeToPlane < 0.0f && debug.lengthFroude >= controller.GetParams().planingFullFroude) {
            timeToPlane = t;
        }
        if (debug.lengthFroude >= controller.GetParams().planingFullFroude) {
            minPlaningSubmergedArea = std::min(minPlaningSubmergedArea, debug.submergedArea);
            averagePlaningSubmergedArea += debug.submergedArea;
            averagePlaningTrimDegrees += debug.trimDegrees;
            if (debug.planingMissingLiftUp > weight * 0.01f) {
                minPlaningLiftLag = std::min(minPlaningLiftLag, debug.planingLiftLagRatio);
                averagePlaningLiftLag += debug.planingLiftLagRatio;
            } else {
                averagePlaningLiftLag += 1.0f;
            }
            ++planingSamples;

            if (LengthSquared(debug.planingCorrectionForce) > weight * weight * 0.0001f &&
                IsFinite(debug.planingCenterOfPressureWorld)) {
                averagePlaningCpFromTransom += FractionFromTransom(
                    simulator.GetState(),
                    debug.planingCenterOfPressureWorld,
                    preset.hullDimensions.length);
                ++planingCpSamples;
            }
        }
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();
    if (settledSamples > 0) {
        settledSubmergedArea /= static_cast<float>(settledSamples);
    }
    if (planingSamples > 0) {
        const float inv = 1.0f / static_cast<float>(planingSamples);
        averagePlaningSubmergedArea *= inv;
        averagePlaningTrimDegrees *= inv;
        averagePlaningLiftLag *= inv;
    }
    if (planingCpSamples > 0) {
        averagePlaningCpFromTransom /= static_cast<float>(planingCpSamples);
    }

    const float minAreaRatio = settledSubmergedArea > 0.01f
        ? minPlaningSubmergedArea / settledSubmergedArea
        : 0.0f;
    const float averageAreaRatio = settledSubmergedArea > 0.01f
        ? averagePlaningSubmergedArea / settledSubmergedArea
        : 0.0f;

    Scenario scenario{"acceleration_to_plane"};
    AddMetric(scenario, "time_to_full_planing_fn", timeToPlane, "s", "3.0..8.0", timeToPlane >= 3.0f && timeToPlane <= 8.0f);
    AddMetric(scenario, "final_speed", debug.speed, "m/s", "14..28", debug.speed > 14.0f && debug.speed < 28.0f);
    AddMetric(scenario, "max_froude", maxFroude, "Fn", ">1.2", maxFroude > controller.GetParams().planingFullFroude);
    AddMetric(scenario, "settled_submerged_area", settledSubmergedArea, "m^2", ">1.0", settledSubmergedArea > 1.0f);
    AddMetric(scenario, "min_planing_area_ratio", minAreaRatio, "ratio", "<0.75", minAreaRatio < 0.75f);
    AddMetric(scenario, "avg_planing_area_ratio", averageAreaRatio, "ratio", "0.08..0.75", averageAreaRatio > 0.08f && averageAreaRatio < 0.75f);
    AddMetric(scenario, "avg_planing_trim", averagePlaningTrimDegrees, "deg", "2..6", averagePlaningTrimDegrees > 2.0f && averagePlaningTrimDegrees < 6.0f);
    AddMetric(scenario, "avg_planing_cp", averagePlaningCpFromTransom, "fraction", "0.10..0.75", averagePlaningCpFromTransom > 0.10f && averagePlaningCpFromTransom < 0.75f);
    AddMetric(scenario, "max_planing_lift_to_weight", maxPlaningLiftToWeight, "ratio", ">0.10", maxPlaningLiftToWeight > 0.10f);
    AddMetric(scenario, "max_planing_drag_to_weight", maxPlaningDragToWeight, "ratio", "0.02..0.20", maxPlaningDragToWeight > 0.02f && maxPlaningDragToWeight < 0.20f);
    AddMetric(scenario, "max_planing_pitch_damp_to_weight", maxPlaningPitchDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_wave_drag_to_weight", maxWaveDragToWeight, "ratio", ">0.03", maxWaveDragToWeight > 0.03f);
    AddMetric(scenario, "max_squat_to_weight", maxSquatToWeight, "ratio", "0.02..0.16", maxSquatToWeight > 0.02f && maxSquatToWeight < 0.16f);
    AddMetric(scenario, "max_transom_ventilation", maxTransomVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_ventilation", maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "min_planing_lift_lag", minPlaningLiftLag, "ratio", "info", true);
    AddMetric(scenario, "avg_planing_lift_lag", averagePlaningLiftLag, "ratio", "info", true);
    AddMetric(scenario, "max_propeller_cavitation", maxPropellerCavitation, "ratio", "info", true);
    AddMetric(scenario, "max_engine_load_ratio", maxEngineLoadRatio, "ratio", "info", true);
    AddMetric(scenario, "max_engine_rpm_drop", maxEngineRpmDrop, "rpm", "info", true);
    AddMetric(scenario, "max_trim", maxTrimDegrees, "deg", "2..8", maxTrimDegrees >= 2.0f && maxTrimDegrees <= 8.0f);
    AddForceCapMetrics(scenario, forceCaps);
    AddMetric(scenario, "finite_state", StateIsFinite(state) ? 1.0f : 0.0f, "bool", "1", StateIsFinite(state));
    return scenario;
}

Scenario RunOffshore47Acceleration() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller = MakeController(preset);
#if defined(BOATPHYSICS_ASSET_ROOT)
    const HullMesh matchedHull = LoadHullMeshFromObj(
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" / "meshy_model" / "boat_physics_hull.obj");
    if (!matchedHull.vertices.empty()) {
        controller.SetHullMesh(matchedHull);
    }
#endif
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    float timeToPlane = -1.0f;
    float maxFroude = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    float maxPlaningDragToWeight = 0.0f;
    float maxWaveDragToWeight = 0.0f;
    float maxSquatToWeight = 0.0f;
    float maxTransomVentilation = 0.0f;
    float maxPlaningVentilation = 0.0f;
    float maxPlaningCpLag = 0.0f;
    float maxEngineLoadRatio = 0.0f;
    float maxEngineRpmDrop = 0.0f;
    float settledSubmergedArea = 0.0f;
    float minPlaningSubmergedArea = 1.0e9f;
    float averagePlaningSubmergedArea = 0.0f;
    float averagePlaningTrimDegrees = 0.0f;
    float averagePlaningCpFromTransom = 0.0f;
    float highSpeedArea = 0.0f;
    float highSpeedTrimDegrees = 0.0f;
    float highSpeedPropSubmersion = 0.0f;
    int highSpeedSamples = 0;
    int settledSamples = 0;
    int planingSamples = 0;
    int planingCpSamples = 0;
    ForceCapPeaks forceCaps;
    bool finite = true;

    for (int i = 0; i < Steps(26.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        // The matched offshore mesh needs only modest drive trim at speed;
        // the old procedural hull used an exaggerated 0.38 command that held
        // the bow high and masked wetted-area contraction.
        input.trim = t < 6.0f ? 0.03f : 0.13f;
        input.trimTabs = t < 3.0f
            ? 0.0f
            : 0.16f * (1.0f - SmoothStep(0.75f, 1.20f, controller.GetLastDebugState().lengthFroude));

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        UpdateForceCapPeaks(debug, forceCaps);

        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxPlaningLiftToWeight = std::max(maxPlaningLiftToWeight, debug.planingCorrectionForce.y / weight);
        maxPlaningDragToWeight =
            std::max(maxPlaningDragToWeight, ForwardDrag(debug.planingDragForce, state) / weight);
        maxWaveDragToWeight = std::max(maxWaveDragToWeight, Length(debug.waveResistanceForce) / weight);
        maxSquatToWeight = std::max(maxSquatToWeight, std::max(-debug.squatForce.y, 0.0f) / weight);
        maxTransomVentilation = std::max(maxTransomVentilation, debug.transomVentilation);
        maxPlaningVentilation = std::max(maxPlaningVentilation, debug.planingVentilation);
        maxPlaningCpLag = std::max(maxPlaningCpLag, debug.planingCenterOfPressureLag);
        maxEngineLoadRatio = std::max(maxEngineLoadRatio, debug.engineLoadRatio);
        maxEngineRpmDrop = std::max(maxEngineRpmDrop, debug.engineLoadRpmDrop);

        if (t >= 2.2f && t < 3.0f) {
            settledSubmergedArea += debug.submergedArea;
            ++settledSamples;
        }
        if (timeToPlane < 0.0f && debug.lengthFroude >= controller.GetParams().planingFullFroude) {
            timeToPlane = t;
        }
        if (debug.lengthFroude >= controller.GetParams().planingFullFroude) {
            minPlaningSubmergedArea = std::min(minPlaningSubmergedArea, debug.submergedArea);
            averagePlaningSubmergedArea += debug.submergedArea;
            averagePlaningTrimDegrees += debug.trimDegrees;
            ++planingSamples;

            if (LengthSquared(debug.planingCorrectionForce) > weight * weight * 0.0001f &&
                IsFinite(debug.planingCenterOfPressureWorld)) {
                averagePlaningCpFromTransom += FractionFromTransom(
                    state,
                    debug.planingCenterOfPressureWorld,
                    preset.hullDimensions.length);
                ++planingCpSamples;
            }
        }
        if (debug.speed > 44.0f) {
            // At speed the relevant footprint is the sectional spray root,
            // not the deeply clipped triangle area used by the displacement
            // solver. This is the area that should contract as q rises.
            highSpeedArea += debug.sprayRootProjectedArea;
            highSpeedTrimDegrees += debug.trimDegrees;
            highSpeedPropSubmersion += debug.propellerSubmersion;
            ++highSpeedSamples;
        }
        finite = finite && StateIsFinite(state);
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    if (settledSamples > 0) {
        settledSubmergedArea /= static_cast<float>(settledSamples);
    }
    if (planingSamples > 0) {
        const float inv = 1.0f / static_cast<float>(planingSamples);
        averagePlaningSubmergedArea *= inv;
        averagePlaningTrimDegrees *= inv;
    }
    if (planingCpSamples > 0) {
        averagePlaningCpFromTransom /= static_cast<float>(planingCpSamples);
    }
    if (highSpeedSamples > 0) {
        const float inv = 1.0f / static_cast<float>(highSpeedSamples);
        highSpeedArea *= inv;
        highSpeedTrimDegrees *= inv;
        highSpeedPropSubmersion *= inv;
    }

    const float minAreaRatio = settledSubmergedArea > 0.01f
        ? minPlaningSubmergedArea / settledSubmergedArea
        : 0.0f;
    const float averageAreaRatio = settledSubmergedArea > 0.01f
        ? averagePlaningSubmergedArea / settledSubmergedArea
        : 0.0f;
    const float highSpeedAreaRatio = settledSubmergedArea > 0.01f
        ? highSpeedArea / settledSubmergedArea
        : 0.0f;

    Scenario scenario{"offshore47_acceleration"};
    AddMetric(scenario, "time_to_full_planing_fn", timeToPlane, "s", "3..18", timeToPlane >= 3.0f && timeToPlane <= 18.0f);
    AddMetric(scenario, "final_speed", debug.speed, "m/s", "49..64", debug.speed > 49.0f && debug.speed < 64.0f);
    AddMetric(scenario, "max_froude", maxFroude, "Fn", ">planingFull", maxFroude > controller.GetParams().planingFullFroude);
    AddMetric(scenario, "settled_submerged_area", settledSubmergedArea, "m^2", ">6", settledSubmergedArea > 6.0f);
    AddMetric(scenario, "min_planing_area_ratio", minAreaRatio, "ratio", "<0.85", minAreaRatio < 0.85f);
    AddMetric(scenario, "avg_planing_area_ratio", averageAreaRatio, "ratio", "0.05..0.85", averageAreaRatio > 0.05f && averageAreaRatio < 0.85f);
    AddMetric(scenario, "avg_planing_trim", averagePlaningTrimDegrees, "deg", "-0.25..4", averagePlaningTrimDegrees > -0.25f && averagePlaningTrimDegrees < 4.0f);
    AddMetric(scenario, "avg_planing_cp", averagePlaningCpFromTransom, "fraction", "0.00..0.45", averagePlaningCpFromTransom >= 0.0f && averagePlaningCpFromTransom < 0.45f);
    AddMetric(scenario, "high_speed_area_ratio", highSpeedAreaRatio, "ratio", "<0.25", highSpeedSamples > 0 && highSpeedAreaRatio < 0.25f);
    AddMetric(scenario, "high_speed_trim", highSpeedTrimDegrees, "deg", "-1..2.5", highSpeedSamples > 0 && highSpeedTrimDegrees > -1.0f && highSpeedTrimDegrees < 2.5f);
    AddMetric(scenario, "high_speed_prop_submersion", highSpeedPropSubmersion, "ratio", "0.35..0.70", highSpeedSamples > 0 && highSpeedPropSubmersion > 0.35f && highSpeedPropSubmersion < 0.70f);
    AddMetric(scenario, "max_planing_lift_to_weight", maxPlaningLiftToWeight, "ratio", ">0.08", maxPlaningLiftToWeight > 0.08f);
    AddMetric(scenario, "max_planing_drag_to_weight", maxPlaningDragToWeight, "ratio", "0.01..0.20", maxPlaningDragToWeight > 0.01f && maxPlaningDragToWeight < 0.20f);
    AddMetric(scenario, "max_wave_drag_to_weight", maxWaveDragToWeight, "ratio", ">0.02", maxWaveDragToWeight > 0.02f);
    AddMetric(scenario, "max_squat_to_weight", maxSquatToWeight, "ratio", "0.01..0.16", maxSquatToWeight > 0.01f && maxSquatToWeight < 0.16f);
    AddMetric(scenario, "max_transom_ventilation", maxTransomVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_ventilation", maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "max_engine_load_ratio", maxEngineLoadRatio, "ratio", "info", true);
    AddMetric(scenario, "max_engine_rpm_drop", maxEngineRpmDrop, "rpm", "info", true);
    AddForceCapMetrics(scenario, forceCaps);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

Scenario RunOffshore47FlatWaterStability() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller = MakeController(preset);
#if defined(BOATPHYSICS_ASSET_ROOT)
    const HullMesh matchedHull = LoadHullMeshFromObj(
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" / "meshy_model" / "boat_physics_hull.obj");
    if (!matchedHull.vertices.empty()) {
        controller.SetHullMesh(matchedHull);
    }
#endif
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    float maxFroude = 0.0f;
    float minPitch = 1000.0f;
    float maxPitch = -1000.0f;
    float maxAbsPitchRate = 0.0f;
    float minY = 1000.0f;
    float maxY = -1000.0f;
    float maxAbsVerticalSpeed = 0.0f;
    float minSubmergedArea = 1000.0f;
    float maxPlaningVentilation = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    float maxPlaningLiftDeltaToWeight = 0.0f;
    float averageRenderedHullContact = 0.0f;
    float averageRenderedAftContact = 0.0f;
    float averageRenderedMidContact = 0.0f;
    float averageRenderedForeContact = 0.0f;
    float maxRenderedHullContact = 0.0f;
    float minimumPortChineClearance = 1000.0f;
    float minimumStarboardChineClearance = 1000.0f;
    float maxHullSideImmersion = 0.0f;
    float averageSprayRootArea = 0.0f;
    float averageAftKeelDepth = 0.0f;
    float averageMidKeelDepth = 0.0f;
    float averageForeKeelDepth = 0.0f;
    float previousPlaningLift = 0.0f;
    bool hasPreviousPlaningLift = false;
    int nearDrySamples = 0;
    int steadySamples = 0;
    bool finite = true;

    for (int i = 0; i < Steps(28.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        const float speed = Length(ProjectOnPlane(simulator.GetState().linearVelocity, Vec3::Up()));
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim =
            Clamp(0.035f + 0.095f * SmoothStep(8.0f, 32.0f, speed), -0.22f, 0.42f);
        input.trimTabs = t < 3.0f
            ? 0.0f
            : 0.16f * (1.0f - SmoothStep(0.75f, 1.20f, controller.GetLastDebugState().lengthFroude));

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        finite = finite && StateIsFinite(state);
        maxFroude = std::max(maxFroude, debug.lengthFroude);

        if (t >= 10.0f && debug.lengthFroude >= controller.GetParams().planingFullFroude) {
            const float pitch = PitchDegrees(state);
            const Vec3 localOmega = state.orientation.Conjugate().Rotate(state.angularVelocity);
            const float pitchRate = Degrees(localOmega.x);
            const float planingLift = debug.planingCorrectionForce.y;
            const BenchmarkHullContact renderedContact =
                EstimateRenderedHullContact(preset, controller, state, water);

            minPitch = std::min(minPitch, pitch);
            maxPitch = std::max(maxPitch, pitch);
            maxAbsPitchRate = std::max(maxAbsPitchRate, std::abs(pitchRate));
            minY = std::min(minY, state.position.y);
            maxY = std::max(maxY, state.position.y);
            maxAbsVerticalSpeed = std::max(maxAbsVerticalSpeed, std::abs(state.linearVelocity.y));
            minSubmergedArea = std::min(minSubmergedArea, debug.submergedArea);
            maxPlaningVentilation = std::max(maxPlaningVentilation, debug.planingVentilation);
            maxPlaningLiftToWeight = std::max(maxPlaningLiftToWeight, planingLift / weight);
            averageRenderedHullContact += renderedContact.total;
            averageRenderedAftContact += renderedContact.aft;
            averageRenderedMidContact += renderedContact.mid;
            averageRenderedForeContact += renderedContact.fore;
            maxRenderedHullContact = std::max(maxRenderedHullContact, renderedContact.total);
            minimumPortChineClearance = std::min(
                minimumPortChineClearance,
                debug.portChineClearance);
            minimumStarboardChineClearance = std::min(
                minimumStarboardChineClearance,
                debug.starboardChineClearance);
            maxHullSideImmersion = std::max(
                maxHullSideImmersion,
                debug.maximumHullSideImmersion);
            averageSprayRootArea += debug.sprayRootProjectedArea;
            averageAftKeelDepth += debug.aftKeelDepth;
            averageMidKeelDepth += debug.midKeelDepth;
            averageForeKeelDepth += debug.foreKeelDepth;
            if (hasPreviousPlaningLift) {
                maxPlaningLiftDeltaToWeight =
                    std::max(maxPlaningLiftDeltaToWeight, std::abs(planingLift - previousPlaningLift) / weight);
            }
            previousPlaningLift = planingLift;
            hasPreviousPlaningLift = true;
            if (debug.submergedArea < 1.0f) {
                ++nearDrySamples;
            }
            ++steadySamples;
        }
    }

    if (steadySamples == 0) {
        minPitch = 0.0f;
        maxPitch = 0.0f;
        minY = 0.0f;
        maxY = 0.0f;
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    const float pitchRange = maxPitch - minPitch;
    const float heaveRange = maxY - minY;
    const float nearDryFraction = steadySamples > 0
        ? static_cast<float>(nearDrySamples) / static_cast<float>(steadySamples)
        : 1.0f;
    if (steadySamples > 0) {
        const float invSteadySamples = 1.0f / static_cast<float>(steadySamples);
        averageRenderedHullContact *= invSteadySamples;
        averageRenderedAftContact *= invSteadySamples;
        averageRenderedMidContact *= invSteadySamples;
        averageRenderedForeContact *= invSteadySamples;
        averageSprayRootArea *= invSteadySamples;
        averageAftKeelDepth *= invSteadySamples;
        averageMidKeelDepth *= invSteadySamples;
        averageForeKeelDepth *= invSteadySamples;
    }

    Scenario scenario{"offshore47_flat_water_stability"};
    AddMetric(scenario, "final_speed", debug.speed, "m/s", "45..64", debug.speed > 45.0f && debug.speed < 64.0f);
    AddMetric(scenario, "max_froude", maxFroude, "Fn", ">planingFull", maxFroude > controller.GetParams().planingFullFroude);
    AddMetric(scenario, "steady_samples", static_cast<float>(steadySamples), "count", ">200", steadySamples > 200);
    AddMetric(scenario, "pitch_range", pitchRange, "deg", "<7", pitchRange < 7.0f);
    AddMetric(scenario, "max_pitch_rate", maxAbsPitchRate, "deg/s", "<90", maxAbsPitchRate < 90.0f);
    AddMetric(scenario, "heave_range", heaveRange, "m", "<0.75", heaveRange < 0.75f);
    AddMetric(scenario, "max_vertical_speed", maxAbsVerticalSpeed, "m/s", "<1.8", maxAbsVerticalSpeed < 1.8f);
    AddMetric(scenario, "min_submerged_area", minSubmergedArea, "m^2", ">0.35", minSubmergedArea > 0.35f);
    AddMetric(scenario, "near_dry_fraction", nearDryFraction, "ratio", "<0.35", nearDryFraction < 0.35f);
    AddMetric(scenario, "avg_rendered_hull_contact", averageRenderedHullContact, "ratio", "<0.45", averageRenderedHullContact < 0.45f);
    AddMetric(scenario, "avg_rendered_aft_contact", averageRenderedAftContact, "ratio", "<0.45", averageRenderedAftContact < 0.45f);
    AddMetric(scenario, "avg_rendered_mid_contact", averageRenderedMidContact, "ratio", "<0.35", averageRenderedMidContact < 0.35f);
    AddMetric(scenario, "avg_rendered_fore_contact", averageRenderedForeContact, "ratio", "<0.20", averageRenderedForeContact < 0.20f);
    AddMetric(scenario, "max_rendered_hull_contact", maxRenderedHullContact, "ratio", "<0.85", maxRenderedHullContact < 0.85f);
    AddMetric(scenario, "max_planing_ventilation", maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_lift_to_weight", maxPlaningLiftToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_lift_delta_to_weight", maxPlaningLiftDeltaToWeight, "ratio", "<0.35", maxPlaningLiftDeltaToWeight < 0.35f);
    AddMetric(scenario, "min_port_chine_clearance", minimumPortChineClearance, "m", ">-0.05", minimumPortChineClearance > -0.05f);
    AddMetric(scenario, "min_starboard_chine_clearance", minimumStarboardChineClearance, "m", ">-0.05", minimumStarboardChineClearance > -0.05f);
    AddMetric(scenario, "max_hull_side_immersion", maxHullSideImmersion, "m", "<0.05", maxHullSideImmersion < 0.05f);
    AddMetric(scenario, "avg_spray_root_area", averageSprayRootArea, "m^2", "0.05..8", averageSprayRootArea > 0.05f && averageSprayRootArea < 8.0f);
    AddMetric(scenario, "avg_aft_keel_depth", averageAftKeelDepth, "m", "0..0.35", averageAftKeelDepth > 0.0f && averageAftKeelDepth < 0.35f);
    AddMetric(scenario, "avg_mid_keel_depth", averageMidKeelDepth, "m", "<0.15", averageMidKeelDepth < 0.15f);
    AddMetric(scenario, "avg_fore_keel_depth", averageForeKeelDepth, "m", "<0.05", averageForeKeelDepth < 0.05f);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

struct TowTankResult {
    float averageSprayRootArea = 0.0f;
    float averageKeelDepth = 0.0f;
    float minimumChineClearance = 1000.0f;
    bool finite = true;
};

TowTankResult RunOffshoreTowTankAtSpeed(float speed) {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller = MakeController(preset);
#if defined(BOATPHYSICS_ASSET_ROOT)
    const HullMesh matchedHull = LoadHullMeshFromObj(
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" / "meshy_model" / "boat_physics_hull.obj");
    if (!matchedHull.vertices.empty()) {
        controller.SetHullMesh(matchedHull);
    }
#endif
    RigidBodyState initial = preset.initialState;
    initial.position.y = 0.72f;
    initial.orientation = Quat::FromAxisAngle(Vec3::Right(), Radians(1.8f));
    initial.linearVelocity = Vec3(0.0f, 0.0f, speed);
    SimpleBoatSimulator simulator = MakeSimulator(preset, initial);
    FlatWaterSurface water;
    BoatInput input;
    input.trim = 0.10f;

    TowTankResult result;
    int samples = 0;
    for (int i = 0; i < Steps(7.0f); ++i) {
        RigidBodyState& stateBefore = simulator.GetMutableState();
        stateBefore.linearVelocity.z = speed;
        stateBefore.linearVelocity.x = 0.0f;
        simulator.Step(controller, input, kDt, water);
        RigidBodyState& stateAfter = simulator.GetMutableState();
        stateAfter.linearVelocity.z = speed;
        stateAfter.linearVelocity.x = 0.0f;
        result.finite = result.finite && StateIsFinite(stateAfter);
        if (i >= Steps(5.0f)) {
            const HydroDebugState& debug = controller.GetLastDebugState();
            result.averageSprayRootArea += debug.sprayRootProjectedArea;
            result.averageKeelDepth +=
                (debug.aftKeelDepth + debug.midKeelDepth + debug.foreKeelDepth) / 3.0f;
            result.minimumChineClearance = std::min(
                result.minimumChineClearance,
                std::min(debug.portChineClearance, debug.starboardChineClearance));
            ++samples;
        }
    }
    if (samples > 0) {
        result.averageSprayRootArea /= static_cast<float>(samples);
        result.averageKeelDepth /= static_cast<float>(samples);
    }
    return result;
}

Scenario RunOffshore47PressurePatchContraction() {
    const TowTankResult at40 = RunOffshoreTowTankAtSpeed(40.0f);
    const TowTankResult at50 = RunOffshoreTowTankAtSpeed(50.0f);
    const TowTankResult at55 = RunOffshoreTowTankAtSpeed(55.0f);

    Scenario scenario{"offshore47_pressure_patch_contraction_40_50_55"};
    AddMetric(scenario, "spray_root_area_40", at40.averageSprayRootArea, "m^2", ">area50", at40.averageSprayRootArea > at50.averageSprayRootArea * 1.02f);
    AddMetric(scenario, "spray_root_area_50", at50.averageSprayRootArea, "m^2", ">area55", at50.averageSprayRootArea > at55.averageSprayRootArea * 1.01f);
    AddMetric(scenario, "spray_root_area_55", at55.averageSprayRootArea, "m^2", ">0.05", at55.averageSprayRootArea > 0.05f);
    AddMetric(scenario, "chine_clearance_40", at40.minimumChineClearance, "m", ">-0.05", at40.minimumChineClearance > -0.05f);
    AddMetric(scenario, "chine_clearance_50", at50.minimumChineClearance, "m", ">-0.05", at50.minimumChineClearance > -0.05f);
    AddMetric(scenario, "chine_clearance_55", at55.minimumChineClearance, "m", ">-0.05", at55.minimumChineClearance > -0.05f);
    AddMetric(scenario, "finite_state", at40.finite && at50.finite && at55.finite ? 1.0f : 0.0f, "bool", "1", at40.finite && at50.finite && at55.finite);
    return scenario;
}

struct ControlledReentryResult {
    float peakSectionalToWeight = 0.0f;
    float peakAddedMass = 0.0f;
    float penetrationBeforePeak = 0.0f;
    float momentumClosure = 0.0f;
    float maximumSideImmersion = 0.0f;
    bool closureComplete = false;
    bool finite = true;
};

ControlledReentryResult RunControlledOffshoreReentry(float downwardSpeed) {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller = MakeController(preset);
#if defined(BOATPHYSICS_ASSET_ROOT)
    const HullMesh matchedHull = LoadHullMeshFromObj(
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" / "meshy_model" / "boat_physics_hull.obj");
    if (!matchedHull.vertices.empty()) {
        controller.SetHullMesh(matchedHull);
    }
#endif
    RigidBodyState initial = preset.initialState;
    initial.position.y = 1.45f;
    initial.orientation = Quat::FromAxisAngle(Vec3::Right(), Radians(3.0f));
    initial.linearVelocity = Vec3(0.0f, -downwardSpeed, 50.0f);
    SimpleBoatSimulator simulator = MakeSimulator(preset, initial);
    FlatWaterSurface water;
    BoatInput input;
    input.trim = 0.10f;
    const float weight = preset.simulatorConfig.mass * preset.hydroParams.gravity;

    ControlledReentryResult result;
    for (int i = 0; i < Steps(5.0f); ++i) {
        simulator.Step(controller, input, kDt, water);
        const HydroDebugState& debug = controller.GetLastDebugState();
        result.peakSectionalToWeight = std::max(
            result.peakSectionalToWeight,
            Length(debug.sectionalReentryForce) / std::max(weight, 1.0f));
        result.peakAddedMass = std::max(result.peakAddedMass, debug.sectionalAddedMass);
        result.penetrationBeforePeak = std::max(
            result.penetrationBeforePeak,
            debug.touchdownPenetrationBeforePeak);
        result.maximumSideImmersion = std::max(
            result.maximumSideImmersion,
            debug.maximumHullSideImmersion);
        if (debug.touchdownMomentumClosureComplete &&
            debug.touchdownIncomingNormalMomentum > 1.0f) {
            result.momentumClosure = debug.touchdownNormalMomentumClosure;
            result.closureComplete = true;
        }
        result.finite = result.finite && StateIsFinite(simulator.GetState());
    }
    return result;
}

Scenario RunOffshore47ControlledReentryMatrix() {
    const ControlledReentryResult entry2 = RunControlledOffshoreReentry(2.0f);
    const ControlledReentryResult entry4 = RunControlledOffshoreReentry(4.0f);
    const ControlledReentryResult entry6 = RunControlledOffshoreReentry(6.0f);
    Scenario scenario{"offshore47_controlled_reentry_2_4_6"};
    AddMetric(scenario, "sectional_force_vn2", entry2.peakSectionalToWeight, "W", ">0.1", entry2.peakSectionalToWeight > 0.1f);
    AddMetric(scenario, "sectional_force_vn4", entry4.peakSectionalToWeight, "W", ">=vn2", entry4.peakSectionalToWeight >= entry2.peakSectionalToWeight * 0.98f);
    AddMetric(scenario, "sectional_force_vn6", entry6.peakSectionalToWeight, "W", ">=vn4", entry6.peakSectionalToWeight >= entry4.peakSectionalToWeight * 0.98f);
    AddMetric(scenario, "added_mass_vn6", entry6.peakAddedMass, "kg", ">100", entry6.peakAddedMass > 100.0f);
    AddMetric(scenario, "penetration_vn6", entry6.penetrationBeforePeak, "m", "<0.45", entry6.penetrationBeforePeak < 0.45f);
    AddMetric(scenario, "momentum_closure_vn2", entry2.momentumClosure, "ratio", "0.45..1.65", entry2.closureComplete && entry2.momentumClosure > 0.45f && entry2.momentumClosure < 1.65f);
    AddMetric(scenario, "momentum_closure_vn4", entry4.momentumClosure, "ratio", "0.45..1.65", entry4.closureComplete && entry4.momentumClosure > 0.45f && entry4.momentumClosure < 1.65f);
    AddMetric(scenario, "momentum_closure_vn6", entry6.momentumClosure, "ratio", "0.45..1.65", entry6.closureComplete && entry6.momentumClosure > 0.45f && entry6.momentumClosure < 1.65f);
    AddMetric(scenario, "side_immersion_vn6", entry6.maximumSideImmersion, "m", "<0.50", entry6.maximumSideImmersion < 0.50f);
    AddMetric(scenario, "finite_state", entry2.finite && entry4.finite && entry6.finite ? 1.0f : 0.0f, "bool", "1", entry2.finite && entry4.finite && entry6.finite);
    return scenario;
}

Scenario RunOffshore47CustomOceanCalmSkating() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::Calm);
    profile.currentVelocity = Vec3::Zero();
    CustomOceanSurface water(profile);
    BoatInput input;

    float maxFroude = 0.0f;
    float highSpeedSubmergedArea = 0.0f;
    float highSpeedPitch = 0.0f;
    float highSpeedRenderedHullContact = 0.0f;
    float highSpeedRenderedAftContact = 0.0f;
    float highSpeedRenderedMidContact = 0.0f;
    float highSpeedExistingLiftToWeight = 0.0f;
    float highSpeedTargetLiftToWeight = 0.0f;
    float highSpeedAppliedLiftToWeight = 0.0f;
    float maxHighSpeedSubmergedArea = 0.0f;
    float maxRenderedHullContact = 0.0f;
    float maxRenderedMidContact = 0.0f;
    float maxAbsPitchRate = 0.0f;
    float maxAbsVerticalSpeed = 0.0f;
    int highSpeedSamples = 0;
    bool finite = true;

    for (int i = 0; i < Steps(28.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        const float speed = Length(ProjectOnPlane(simulator.GetState().linearVelocity, Vec3::Up()));
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim =
            Clamp(0.035f + 0.095f * SmoothStep(8.0f, 32.0f, speed), -0.22f, 0.42f);
        input.trimTabs = t < 3.0f
            ? 0.0f
            : 0.16f * (1.0f - SmoothStep(0.75f, 1.20f, controller.GetLastDebugState().lengthFroude));

        water.AdvanceTime(kDt);
        simulator.Step(controller, input, kDt, water);

        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const Vec3 localOmega = state.orientation.Conjugate().Rotate(state.angularVelocity);
        finite = finite && StateIsFinite(state);
        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxAbsPitchRate = std::max(maxAbsPitchRate, std::abs(Degrees(localOmega.x)));
        maxAbsVerticalSpeed = std::max(maxAbsVerticalSpeed, std::abs(state.linearVelocity.y));

        if (debug.speed > 44.0f) {
            const BenchmarkHullContact renderedContact =
                EstimateRenderedHullContact(preset, controller, state, water);
            const float weight = std::max(Weight(simulator, controller), 1.0f);
            highSpeedSubmergedArea += debug.submergedArea;
            highSpeedPitch += PitchDegrees(state);
            highSpeedRenderedHullContact += renderedContact.total;
            highSpeedRenderedAftContact += renderedContact.aft;
            highSpeedRenderedMidContact += renderedContact.mid;
            highSpeedExistingLiftToWeight += debug.planingExistingDynamicLiftUp / weight;
            highSpeedTargetLiftToWeight += debug.planingTargetLiftUp / weight;
            highSpeedAppliedLiftToWeight += debug.planingAppliedLiftUp / weight;
            maxHighSpeedSubmergedArea = std::max(maxHighSpeedSubmergedArea, debug.submergedArea);
            maxRenderedHullContact = std::max(maxRenderedHullContact, renderedContact.total);
            maxRenderedMidContact = std::max(maxRenderedMidContact, renderedContact.mid);
            ++highSpeedSamples;
        }
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    if (highSpeedSamples > 0) {
        const float inv = 1.0f / static_cast<float>(highSpeedSamples);
        highSpeedSubmergedArea *= inv;
        highSpeedPitch *= inv;
        highSpeedRenderedHullContact *= inv;
        highSpeedRenderedAftContact *= inv;
        highSpeedRenderedMidContact *= inv;
        highSpeedExistingLiftToWeight *= inv;
        highSpeedTargetLiftToWeight *= inv;
        highSpeedAppliedLiftToWeight *= inv;
    }

    Scenario scenario{"offshore47_custom_ocean_calm_skating"};
    AddMetric(scenario, "final_speed", debug.speed, "m/s", "45..64", debug.speed > 45.0f && debug.speed < 64.0f);
    AddMetric(scenario, "max_froude", maxFroude, "Fn", ">planingFull", maxFroude > controller.GetParams().planingFullFroude);
    AddMetric(scenario, "high_speed_samples", static_cast<float>(highSpeedSamples), "count", ">100", highSpeedSamples > 100);
    AddMetric(scenario, "avg_high_speed_submerged_area", highSpeedSubmergedArea, "m^2", "<9", highSpeedSamples > 0 && highSpeedSubmergedArea < 9.0f);
    AddMetric(scenario, "max_high_speed_submerged_area", maxHighSpeedSubmergedArea, "m^2", "<12", highSpeedSamples > 0 && maxHighSpeedSubmergedArea < 12.0f);
    AddMetric(scenario, "avg_high_speed_pitch", highSpeedPitch, "deg", "1..6", highSpeedSamples > 0 && highSpeedPitch > 1.0f && highSpeedPitch < 6.0f);
    AddMetric(scenario, "avg_existing_lift_to_weight", highSpeedExistingLiftToWeight, "ratio", "info", true);
    AddMetric(scenario, "avg_target_lift_to_weight", highSpeedTargetLiftToWeight, "ratio", "info", true);
    AddMetric(scenario, "avg_applied_lift_to_weight", highSpeedAppliedLiftToWeight, "ratio", "info", true);
    AddMetric(scenario, "avg_rendered_hull_contact", highSpeedRenderedHullContact, "ratio", "<0.55", highSpeedSamples > 0 && highSpeedRenderedHullContact < 0.55f);
    AddMetric(scenario, "avg_rendered_aft_contact", highSpeedRenderedAftContact, "ratio", "<0.65", highSpeedSamples > 0 && highSpeedRenderedAftContact < 0.65f);
    AddMetric(scenario, "avg_rendered_mid_contact", highSpeedRenderedMidContact, "ratio", "<0.35", highSpeedSamples > 0 && highSpeedRenderedMidContact < 0.35f);
    AddMetric(scenario, "max_rendered_hull_contact", maxRenderedHullContact, "ratio", "<0.98", maxRenderedHullContact < 0.98f);
    AddMetric(scenario, "max_rendered_mid_contact", maxRenderedMidContact, "ratio", "<0.90", maxRenderedMidContact < 0.90f);
    AddMetric(scenario, "max_pitch_rate", maxAbsPitchRate, "deg/s", "<90", maxAbsPitchRate < 90.0f);
    AddMetric(scenario, "max_vertical_speed", maxAbsVerticalSpeed, "m/s", "<4.5", maxAbsVerticalSpeed < 4.5f);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

Scenario RunPorpoisingStability() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    float maxFroude = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    float maxPlaningPitchDampingToWeight = 0.0f;
    float maxPlaningRollDampingToWeight = 0.0f;
    float maxPlaningVentilation = 0.0f;
    float maxPlaningCpLag = 0.0f;
    float maxAbsPitchRate = 0.0f;
    float minPitch = 1000.0f;
    float maxPitch = -1000.0f;
    float sumPitch = 0.0f;
    float sumPitchSquared = 0.0f;
    int steadySamples = 0;
    bool finite = true;

    for (int i = 0; i < Steps(24.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = t < 4.8f ? 0.05f : 0.58f;

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);

        maxFroude = std::max(maxFroude, debug.lengthFroude);
        maxPlaningLiftToWeight = std::max(maxPlaningLiftToWeight, debug.planingCorrectionForce.y / weight);
        maxPlaningPitchDampingToWeight =
            std::max(maxPlaningPitchDampingToWeight, Length(debug.planingPitchDampingForce) / weight);
        maxPlaningRollDampingToWeight =
            std::max(maxPlaningRollDampingToWeight, Length(debug.planingRollDampingForce) / weight);
        maxPlaningVentilation = std::max(maxPlaningVentilation, debug.planingVentilation);
        maxPlaningCpLag = std::max(maxPlaningCpLag, debug.planingCenterOfPressureLag);
        finite = finite && StateIsFinite(state);

        if (t >= 8.0f && debug.lengthFroude >= controller.GetParams().planingFullFroude) {
            const float pitch = PitchDegrees(state);
            const Vec3 localOmega = state.orientation.Conjugate().Rotate(state.angularVelocity);
            const float pitchRate = Degrees(localOmega.x);

            minPitch = std::min(minPitch, pitch);
            maxPitch = std::max(maxPitch, pitch);
            maxAbsPitchRate = std::max(maxAbsPitchRate, std::abs(pitchRate));
            sumPitch += pitch;
            sumPitchSquared += pitch * pitch;
            ++steadySamples;
        }
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    float meanPitch = 0.0f;
    float rmsPitch = 0.0f;
    if (steadySamples > 0) {
        const float inv = 1.0f / static_cast<float>(steadySamples);
        meanPitch = sumPitch * inv;
        const float variance = std::max(sumPitchSquared * inv - meanPitch * meanPitch, 0.0f);
        rmsPitch = std::sqrt(variance);
    } else {
        minPitch = 0.0f;
        maxPitch = 0.0f;
    }
    const float pitchRange = maxPitch - minPitch;

    Scenario scenario{"porpoising_stability"};
    AddMetric(scenario, "final_speed", debug.speed, "m/s", ">14", debug.speed > 14.0f);
    AddMetric(scenario, "max_froude", maxFroude, "Fn", ">1.2", maxFroude > controller.GetParams().planingFullFroude);
    AddMetric(scenario, "steady_samples", static_cast<float>(steadySamples), "count", ">200", steadySamples > 200);
    AddMetric(scenario, "mean_pitch", meanPitch, "deg", "1..8", meanPitch > 1.0f && meanPitch < 8.0f);
    AddMetric(scenario, "pitch_range", pitchRange, "deg", "<6", pitchRange < 6.0f);
    AddMetric(scenario, "pitch_rms", rmsPitch, "deg", "<1.8", rmsPitch < 1.8f);
    AddMetric(scenario, "max_pitch_rate", maxAbsPitchRate, "deg/s", "<80", maxAbsPitchRate < 80.0f);
    AddMetric(scenario, "max_planing_lift_to_weight", maxPlaningLiftToWeight, "ratio", ">0.10", maxPlaningLiftToWeight > 0.10f);
    AddMetric(scenario, "max_planing_pitch_damp_to_weight", maxPlaningPitchDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_ventilation", maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

Scenario RunOffshore47SternReentry() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
    BoatHydroController controller = MakeController(preset);
    RigidBodyState initial = preset.initialState;
    initial.position = Vec3(0.0f, 1.85f, 0.0f);
    initial.orientation = Quat::FromAxisAngle(Vec3::Right(), Radians(-8.0f));
    initial.linearVelocity = Vec3(0.0f, -6.0f, 45.0f);
    initial.angularVelocity = Vec3(Radians(10.0f), 0.0f, 0.0f);
    initial.mass = preset.simulatorConfig.mass;
    initial.centerOfMassLocal = preset.simulatorConfig.centerOfMassLocal;

    SimpleBoatSimulator simulator = MakeSimulator(preset, initial);
    FlatWaterSurface water;
    BoatInput input;
    input.throttle = 1.0f;
    input.trim = 0.10f;

    float minPitch = 1000.0f;
    float maxPitch = -1000.0f;
    float maxBowDownPitchRate = 0.0f;
    float maxBowDepth = 0.0f;
    float maxVerticalSpeedDown = 0.0f;
    float maxPropHookup = 0.0f;
    float maxPropSubmersion = 0.0f;
    float maxSternReentryDampingToWeight = 0.0f;
    float maxBowGroundEffectToWeight = 0.0f;
    float maxSlammingToWeight = 0.0f;
    float firstContactTime = -1.0f;
    bool finite = true;

    const Vec3 bowProbeLocal(
        0.0f,
        preset.hydroParams.bowGroundEffectProbeHeight,
        preset.hullDimensions.length * 0.43f);

    for (int i = 0; i < Steps(3.2f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        simulator.Step(controller, input, kDt, water);

        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        const float pitch = PitchDegrees(state);
        const Vec3 localOmega = state.orientation.Conjugate().Rotate(state.angularVelocity);
        const Vec3 bowProbeWorld = state.position + state.orientation.Rotate(bowProbeLocal);
        const float bowDepth = water.Sample(bowProbeWorld).height - bowProbeWorld.y;

        if (firstContactTime < 0.0f && debug.submergedArea > 0.05f) {
            firstContactTime = t;
        }
        minPitch = std::min(minPitch, pitch);
        maxPitch = std::max(maxPitch, pitch);
        maxBowDownPitchRate = std::max(maxBowDownPitchRate, Degrees(localOmega.x));
        maxBowDepth = std::max(maxBowDepth, bowDepth);
        maxVerticalSpeedDown = std::max(maxVerticalSpeedDown, std::max(-state.linearVelocity.y, 0.0f));
        maxPropHookup = std::max(maxPropHookup, debug.propellerReentryHookup);
        maxPropSubmersion = std::max(maxPropSubmersion, debug.propellerSubmersion);
        maxSternReentryDampingToWeight =
            std::max(maxSternReentryDampingToWeight, Length(debug.sternReentryPitchDampingForce) / weight);
        maxBowGroundEffectToWeight =
            std::max(maxBowGroundEffectToWeight, Length(debug.bowGroundEffectForce) / weight);
        maxSlammingToWeight = std::max(maxSlammingToWeight, debug.slammingForce.y / weight);
        finite = finite && StateIsFinite(state);
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    Scenario scenario{"offshore47_stern_reentry"};
    AddMetric(scenario, "first_contact_time", firstContactTime, "s", "0.02..1.2", firstContactTime > 0.02f && firstContactTime < 1.2f);
    AddMetric(scenario, "final_speed", debug.speed, "m/s", ">34", debug.speed > 34.0f);
    AddMetric(scenario, "min_pitch", minPitch, "deg", ">-3", minPitch > -3.0f);
    AddMetric(scenario, "max_pitch", maxPitch, "deg", "4..18", maxPitch > 4.0f && maxPitch < 18.0f);
    AddMetric(scenario, "max_bow_down_pitch_rate", maxBowDownPitchRate, "deg/s", "<55", maxBowDownPitchRate < 55.0f);
    AddMetric(scenario, "max_bow_depth", maxBowDepth, "m", "<0.35", maxBowDepth < 0.35f);
    AddMetric(scenario, "max_down_speed", maxVerticalSpeedDown, "m/s", "<7", maxVerticalSpeedDown < 7.0f);
    AddMetric(scenario, "max_prop_hookup", maxPropHookup, "ratio", ">0.10", maxPropHookup > 0.10f);
    AddMetric(scenario, "max_prop_submersion", maxPropSubmersion, "ratio", ">0.65", maxPropSubmersion > 0.65f);
    AddMetric(scenario, "max_stern_reentry_damp", maxSternReentryDampingToWeight, "ratio", ">0.05", maxSternReentryDampingToWeight > 0.05f);
    AddMetric(scenario, "max_bow_ground_effect", maxBowGroundEffectToWeight, "ratio", ">0.02", maxBowGroundEffectToWeight > 0.02f);
    AddMetric(scenario, "max_slamming_to_weight", maxSlammingToWeight, "ratio", "0.05..8", maxSlammingToWeight > 0.05f && maxSlammingToWeight < 8.0f);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

Scenario RunCoastDown() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    float coastStartSpeed = 0.0f;
    float coastStartPitch = 0.0f;
    float coastStartPlaningLiftToWeight = 0.0f;
    float minCoastPitch = 1000.0f;
    float minCoastPlaningLiftToWeight = 1000.0f;
    float maxDeceleration = 0.0f;
    float maxBowDownPitchRate = 0.0f;
    float maxPressureDragToWeight = 0.0f;
    float maxWaveDragToWeight = 0.0f;
    float maxViscousDragToWeight = 0.0f;
    float maxAeroDragToWeight = 0.0f;
    float maxPlaningDragToWeight = 0.0f;
    float maxPropellerDragToWeight = 0.0f;
    ForceCapPeaks forceCaps;
    constexpr float coastStartTime = 12.0f;
    constexpr float coastEndTime = 17.0f;
    float previousSpeed = 0.0f;

    for (int i = 0; i < Steps(coastEndTime); ++i) {
        const float t = static_cast<float>(i) * kDt;
        const bool coasting = t >= coastStartTime;
        input.throttle = coasting ? 0.0f : 1.0f;
        input.trim = coasting ? 0.05f : 0.15f;

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        UpdateForceCapPeaks(debug, forceCaps);

        if (i == Steps(coastStartTime) - 1) {
            coastStartSpeed = debug.speed;
            coastStartPitch = PitchDegrees(state);
            coastStartPlaningLiftToWeight = debug.planingCorrectionForce.y / weight;
        }
        if (coasting) {
            const float deceleration = (previousSpeed - debug.speed) / kDt;
            maxDeceleration = std::max(maxDeceleration, deceleration);
            minCoastPitch = std::min(minCoastPitch, PitchDegrees(state));
            minCoastPlaningLiftToWeight = std::min(
                minCoastPlaningLiftToWeight,
                debug.planingCorrectionForce.y / weight);
            const Vec3 localOmega = state.orientation.Conjugate().Rotate(state.angularVelocity);
            maxBowDownPitchRate = std::max(maxBowDownPitchRate, Degrees(localOmega.x));
            maxPressureDragToWeight = std::max(
                maxPressureDragToWeight,
                ForwardDrag(debug.pressureDragForce, state) / weight);
            maxWaveDragToWeight = std::max(
                maxWaveDragToWeight,
                ForwardDrag(debug.waveResistanceForce, state) / weight);
            maxViscousDragToWeight = std::max(
                maxViscousDragToWeight,
                ForwardDrag(debug.viscousDragForce, state) / weight);
            maxAeroDragToWeight = std::max(
                maxAeroDragToWeight,
                ForwardDrag(debug.aerodynamicForce, state) / weight);
            maxPlaningDragToWeight = std::max(
                maxPlaningDragToWeight,
                ForwardDrag(debug.planingDragForce, state) / weight);
            maxPropellerDragToWeight = std::max(
                maxPropellerDragToWeight,
                ForwardDrag(debug.propellerDragForce, state) / weight);
        }
        previousSpeed = debug.speed;
    }

    const RigidBodyState& state = simulator.GetState();
    const float coastEndSpeed = controller.GetLastDebugState().speed;
    const float retainedSpeed = coastStartSpeed > 0.1f ? coastEndSpeed / coastStartSpeed : 0.0f;
    const float bowDrop = coastStartPitch - minCoastPitch;
    const float planingLiftRelease =
        coastStartPlaningLiftToWeight - minCoastPlaningLiftToWeight;

    Scenario scenario{"coast_down"};
    AddMetric(scenario, "coast_start_speed", coastStartSpeed, "m/s", ">12", coastStartSpeed > 12.0f);
    AddMetric(scenario, "coast_end_speed", coastEndSpeed, "m/s", "4..start*0.96", coastEndSpeed > 4.0f && coastEndSpeed < coastStartSpeed * 0.96f);
    AddMetric(scenario, "retained_speed", retainedSpeed, "ratio", "0.25..0.96", retainedSpeed > 0.25f && retainedSpeed < 0.96f);
    AddMetric(scenario, "start_pitch", coastStartPitch, "deg", "info", true);
    AddMetric(scenario, "min_coast_pitch", minCoastPitch, "deg", "info", true);
    AddMetric(scenario, "bow_drop", bowDrop, "deg", "0.3..12", bowDrop > 0.3f && bowDrop < 12.0f);
    AddMetric(scenario, "max_deceleration", maxDeceleration, "m/s^2", "0.6..8", maxDeceleration > 0.6f && maxDeceleration < 8.0f);
    AddMetric(scenario, "max_bow_down_pitch_rate", maxBowDownPitchRate, "deg/s", "1..80", maxBowDownPitchRate > 1.0f && maxBowDownPitchRate < 80.0f);
    AddMetric(scenario, "planing_lift_release", planingLiftRelease, "ratio", ">0.02", planingLiftRelease > 0.02f);
    AddMetric(scenario, "max_pressure_drag_to_weight", maxPressureDragToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_wave_drag_to_weight", maxWaveDragToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_viscous_drag_to_weight", maxViscousDragToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_aero_drag_to_weight", maxAeroDragToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_drag_to_weight", maxPlaningDragToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_propeller_drag_to_weight", maxPropellerDragToWeight, "ratio", "info", true);
    AddForceCapMetrics(scenario, forceCaps);
    AddMetric(scenario, "finite_state", StateIsFinite(state) ? 1.0f : 0.0f, "bool", "1", StateIsFinite(state));
    return scenario;
}

struct EnvironmentRunResult {
    float finalSpeed = 0.0f;
    float finalSpeedOverGround = 0.0f;
    float finalLateralOffset = 0.0f;
    float finalLongitudinalOffset = 0.0f;
    float maxAeroSideToWeight = 0.0f;
    float maxAeroDragToWeight = 0.0f;
    float maxAbsHeadingChange = 0.0f;
    float maxAbsSlipAngle = 0.0f;
    bool finite = true;
};

EnvironmentRunResult RunEnvironmentStraightRun(const Vec3& currentVelocity, const Vec3& windVelocity) {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    water.velocity = currentVelocity;
    water.windVelocity = windVelocity;

    BoatInput input;
    EnvironmentRunResult result;
    const Vec3 startPosition = simulator.GetState().position;
    const float startHeading = HeadingDegrees(simulator.GetState());

    for (int i = 0; i < Steps(14.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 0.90f;
        input.trim = t < 8.0f ? 0.10f : 0.22f;
        input.trimTabs = t < 5.0f ? 0.10f : 0.0f;

        simulator.Step(controller, input, kDt, water);

        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        const Vec3 right = NormalizeOr(
            ProjectOnPlane(state.orientation.Rotate(Vec3::Right()), Vec3::Up()),
            Vec3::Right());

        result.maxAeroSideToWeight = std::max(
            result.maxAeroSideToWeight,
            std::abs(Dot(debug.aerodynamicForce, right)) / weight);
        result.maxAeroDragToWeight = std::max(
            result.maxAeroDragToWeight,
            ForwardDrag(debug.aerodynamicForce, state) / weight);
        result.maxAbsHeadingChange = std::max(
            result.maxAbsHeadingChange,
            std::abs(WrapSignedDegrees(HeadingDegrees(state) - startHeading)));
        result.maxAbsSlipAngle = std::max(result.maxAbsSlipAngle, std::abs(debug.slipAngleDegrees));
        result.finite = result.finite && StateIsFinite(state);
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();
    result.finalSpeed = debug.speed;
    result.finalSpeedOverGround = debug.speedOverGround;
    result.finalLateralOffset = state.position.x - startPosition.x;
    result.finalLongitudinalOffset = state.position.z - startPosition.z;
    return result;
}

Scenario RunEnvironmentWindCurrentResponse() {
    const EnvironmentRunResult baseline =
        RunEnvironmentStraightRun(Vec3::Zero(), Vec3::Zero());
    const EnvironmentRunResult followingCurrent =
        RunEnvironmentStraightRun(Vec3(0.0f, 0.0f, 1.6f), Vec3::Zero());
    const EnvironmentRunResult headCurrent =
        RunEnvironmentStraightRun(Vec3(0.0f, 0.0f, -1.3f), Vec3::Zero());
    const EnvironmentRunResult beamCurrent =
        RunEnvironmentStraightRun(Vec3(1.15f, 0.0f, 0.25f), Vec3::Zero());
    const EnvironmentRunResult beamWind =
        RunEnvironmentStraightRun(Vec3::Zero(), Vec3(10.0f, 0.0f, 0.0f));
    const EnvironmentRunResult headWind =
        RunEnvironmentStraightRun(Vec3::Zero(), Vec3(0.0f, 0.0f, -10.0f));
    const EnvironmentRunResult tailWind =
        RunEnvironmentStraightRun(Vec3::Zero(), Vec3(0.0f, 0.0f, 10.0f));

    const float followingCurrentSogDelta =
        followingCurrent.finalSpeedOverGround - followingCurrent.finalSpeed;
    const float headCurrentSogDelta =
        headCurrent.finalSpeed - headCurrent.finalSpeedOverGround;
    const float beamCurrentLateralDrift =
        std::abs(beamCurrent.finalLateralOffset - baseline.finalLateralOffset);
    const float beamCurrentSlipSpread =
        beamCurrent.maxAbsSlipAngle - baseline.maxAbsSlipAngle;
    const float windDragSpread =
        headWind.maxAeroDragToWeight - tailWind.maxAeroDragToWeight;

    Scenario scenario{"environment_wind_current_response"};
    AddMetric(scenario, "baseline_final_speed", baseline.finalSpeed, "m/s", ">10", baseline.finalSpeed > 10.0f);
    AddMetric(scenario, "following_current_sog_delta", followingCurrentSogDelta, "m/s", ">1.0", followingCurrentSogDelta > 1.0f);
    AddMetric(scenario, "head_current_sog_delta", headCurrentSogDelta, "m/s", ">0.8", headCurrentSogDelta > 0.8f);
    AddMetric(scenario, "beam_current_lateral_drift", beamCurrentLateralDrift, "m", ">2", beamCurrentLateralDrift > 2.0f);
    AddMetric(scenario, "beam_current_slip_spread", beamCurrentSlipSpread, "deg", "info", true);
    AddMetric(scenario, "beam_wind_side_to_weight", beamWind.maxAeroSideToWeight, "ratio", ">0.005", beamWind.maxAeroSideToWeight > 0.005f);
    AddMetric(scenario, "headwind_drag_to_weight", headWind.maxAeroDragToWeight, "ratio", "info", true);
    AddMetric(scenario, "tailwind_drag_to_weight", tailWind.maxAeroDragToWeight, "ratio", "info", true);
    AddMetric(scenario, "wind_drag_spread", windDragSpread, "ratio", ">0.01", windDragSpread > 0.01f);
    AddMetric(scenario, "beam_wind_heading_change", beamWind.maxAbsHeadingChange, "deg", "2..45", beamWind.maxAbsHeadingChange > 2.0f && beamWind.maxAbsHeadingChange < 45.0f);
    AddMetric(
        scenario,
        "finite_state",
        (baseline.finite &&
         followingCurrent.finite &&
         headCurrent.finite &&
         beamCurrent.finite &&
         beamWind.finite &&
         headWind.finite &&
         tailWind.finite) ? 1.0f : 0.0f,
        "bool",
        "1",
            baseline.finite &&
            followingCurrent.finite &&
            headCurrent.finite &&
            beamCurrent.finite &&
            beamWind.finite &&
            headWind.finite &&
            tailWind.finite);
    return scenario;
}

struct TrimRunResult {
    float finalSpeed = 0.0f;
    float averageTrimDegrees = 0.0f;
    float averagePropSubmersion = 0.0f;
    float averagePropVentilation = 0.0f;
    float maxPlaningLiftToWeight = 0.0f;
    bool finite = true;
};

TrimRunResult RunTrimCase(float trimInput) {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    TrimRunResult result;
    int cruiseSamples = 0;
    for (int i = 0; i < Steps(18.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = trimInput;

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);

        result.maxPlaningLiftToWeight = std::max(
            result.maxPlaningLiftToWeight,
            debug.planingCorrectionForce.y / weight);
        result.finite = result.finite && StateIsFinite(state);

        if (t >= 14.0f) {
            result.averageTrimDegrees += debug.trimDegrees;
            result.averagePropSubmersion += debug.propellerSubmersion;
            result.averagePropVentilation += debug.propellerVentilation;
            ++cruiseSamples;
        }
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    result.finalSpeed = debug.speed;
    if (cruiseSamples > 0) {
        const float invSamples = 1.0f / static_cast<float>(cruiseSamples);
        result.averageTrimDegrees *= invSamples;
        result.averagePropSubmersion *= invSamples;
        result.averagePropVentilation *= invSamples;
    }
    return result;
}

Scenario RunTrimResponse() {
    const TrimRunResult driveDown = RunTrimCase(-0.35f);
    const TrimRunResult neutral = RunTrimCase(0.0f);
    const TrimRunResult driveUp = RunTrimCase(0.45f);

    const float trimDelta = driveUp.averageTrimDegrees - driveDown.averageTrimDegrees;
    const float speedRetention = neutral.finalSpeed > 0.1f ? driveUp.finalSpeed / neutral.finalSpeed : 0.0f;

    Scenario scenario{"trim_response"};
    AddMetric(scenario, "drive_down_avg_trim", driveDown.averageTrimDegrees, "deg", "info", true);
    AddMetric(scenario, "drive_up_avg_trim", driveUp.averageTrimDegrees, "deg", ">down+0.3", trimDelta > 0.30f);
    AddMetric(scenario, "trim_delta", trimDelta, "deg", "0.3..6", trimDelta > 0.30f && trimDelta < 6.0f);
    AddMetric(scenario, "neutral_final_speed", neutral.finalSpeed, "m/s", ">14", neutral.finalSpeed > 14.0f);
    AddMetric(scenario, "drive_up_speed_retention", speedRetention, "ratio", "0.82..1.08", speedRetention > 0.82f && speedRetention < 1.08f);
    AddMetric(scenario, "drive_up_prop_wet", driveUp.averagePropSubmersion, "ratio", ">0.60", driveUp.averagePropSubmersion > 0.60f);
    AddMetric(scenario, "drive_up_prop_ventilation", driveUp.averagePropVentilation, "ratio", "<0.25", driveUp.averagePropVentilation < 0.25f);
    AddMetric(scenario, "drive_up_planing_lift_to_weight", driveUp.maxPlaningLiftToWeight, "ratio", ">0.10", driveUp.maxPlaningLiftToWeight > 0.10f);
    AddMetric(scenario, "finite_state", (driveDown.finite && neutral.finite && driveUp.finite) ? 1.0f : 0.0f, "bool", "1", driveDown.finite && neutral.finite && driveUp.finite);
    return scenario;
}

struct TrimTabRunResult {
    float finalSpeed = 0.0f;
    float averageTrimDegrees = 0.0f;
    float maxTrimTabToWeight = 0.0f;
    bool finite = true;
};

TrimTabRunResult RunTrimTabCase(float trimTabInput) {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    TrimTabRunResult result;
    int cruiseSamples = 0;
    for (int i = 0; i < Steps(16.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = 0.55f;
        input.trimTabs = t < 5.0f ? 0.0f : trimTabInput;

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);

        result.maxTrimTabToWeight = std::max(result.maxTrimTabToWeight, Length(debug.trimTabForce) / weight);
        result.finite = result.finite && StateIsFinite(state);
        if (t >= 12.0f) {
            result.averageTrimDegrees += debug.trimDegrees;
            ++cruiseSamples;
        }
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    result.finalSpeed = debug.speed;
    if (cruiseSamples > 0) {
        result.averageTrimDegrees /= static_cast<float>(cruiseSamples);
    }
    return result;
}

Scenario RunTrimTabResponse() {
    const TrimTabRunResult retracted = RunTrimTabCase(0.0f);
    const TrimTabRunResult deployed = RunTrimTabCase(0.35f);
    const float trimReduction = retracted.averageTrimDegrees - deployed.averageTrimDegrees;
    const float speedRetention = retracted.finalSpeed > 0.1f ? deployed.finalSpeed / retracted.finalSpeed : 0.0f;

    Scenario scenario{"trim_tab_response"};
    AddMetric(scenario, "retracted_avg_trim", retracted.averageTrimDegrees, "deg", "info", true);
    AddMetric(scenario, "deployed_avg_trim", deployed.averageTrimDegrees, "deg", "<retracted", deployed.averageTrimDegrees < retracted.averageTrimDegrees);
    AddMetric(scenario, "trim_reduction", trimReduction, "deg", ">0.20", trimReduction > 0.20f);
    AddMetric(scenario, "max_trim_tab_to_weight", deployed.maxTrimTabToWeight, "ratio", ">0.02", deployed.maxTrimTabToWeight > 0.02f);
    AddMetric(scenario, "tab_speed_retention", speedRetention, "ratio", "0.70..1.05", speedRetention > 0.70f && speedRetention < 1.05f);
    AddMetric(scenario, "finite_state", (retracted.finite && deployed.finite) ? 1.0f : 0.0f, "bool", "1", retracted.finite && deployed.finite);
    return scenario;
}

Scenario RunTurnResponse() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    BoatHydroController straightController = MakeController(preset);
    SimpleBoatSimulator straightSimulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;
    BoatInput straightInput;

    float straightSpeed = 0.0f;
    float baselineFinalSpeed = 0.0f;
    float maxYawRate = 0.0f;
    float maxBank = 0.0f;
    float averageTurningBank = 0.0f;
    float maxAbsSlipAngle = 0.0f;
    float maxSideForceToWeight = 0.0f;
    float maxLateralDragToWeight = 0.0f;
    float maxKeelLateralToWeight = 0.0f;
    float maxChineRailToWeight = 0.0f;
    float maxPlaningRollDampingToWeight = 0.0f;
    float maxControlSurfaceVentilation = 0.0f;
    float minTurningSpeed = 1000.0f;
    int turningSamples = 0;
    ForceCapPeaks forceCaps;

    for (int i = 0; i < Steps(16.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = 0.12f;
        input.steering = t < 9.0f ? 0.0f : 0.65f;
        straightInput.throttle = input.throttle;
        straightInput.trim = input.trim;
        straightInput.steering = 0.0f;

        simulator.Step(controller, input, kDt, water);
        straightSimulator.Step(straightController, straightInput, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        UpdateForceCapPeaks(debug, forceCaps);

        if (i == Steps(8.0f)) {
            straightSpeed = debug.speed;
        }
        if (t >= 9.0f) {
            maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
            maxBank = std::max(maxBank, std::abs(BankDegrees(state)));
            averageTurningBank += BankDegrees(state);
            maxAbsSlipAngle = std::max(maxAbsSlipAngle, std::abs(debug.slipAngleDegrees));
            maxSideForceToWeight = std::max(maxSideForceToWeight, std::abs(debug.controlSurfaceForce.x) / weight);
            maxLateralDragToWeight = std::max(maxLateralDragToWeight, Length(debug.lateralDragForce) / weight);
            maxKeelLateralToWeight = std::max(maxKeelLateralToWeight, Length(debug.keelLateralForce) / weight);
            maxChineRailToWeight = std::max(maxChineRailToWeight, Length(debug.chineRailForce) / weight);
            maxPlaningRollDampingToWeight =
                std::max(maxPlaningRollDampingToWeight, Length(debug.planingRollDampingForce) / weight);
            maxControlSurfaceVentilation = std::max(maxControlSurfaceVentilation, debug.controlSurfaceVentilation);
            minTurningSpeed = std::min(minTurningSpeed, debug.speed);
            ++turningSamples;
        }
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();
    baselineFinalSpeed = straightController.GetLastDebugState().speed;
    const float turnSpeedRetention = baselineFinalSpeed > 0.1f ? debug.speed / baselineFinalSpeed : 0.0f;
    if (turningSamples > 0) {
        averageTurningBank /= static_cast<float>(turningSamples);
    }

    Scenario scenario{"turn_response"};
    AddMetric(scenario, "straight_speed", straightSpeed, "m/s", ">8", straightSpeed > 8.0f);
    AddMetric(scenario, "baseline_final_speed", baselineFinalSpeed, "m/s", ">turn", baselineFinalSpeed > debug.speed);
    AddMetric(scenario, "turn_final_speed", debug.speed, "m/s", ">5", debug.speed > 5.0f);
    AddMetric(scenario, "max_yaw_rate", maxYawRate, "rad/s", "0.10..1.20", maxYawRate > 0.10f && maxYawRate < 1.20f);
    AddMetric(scenario, "max_bank", maxBank, "deg", "4..16", maxBank > 4.0f && maxBank < 16.0f);
    AddMetric(scenario, "avg_inward_bank", averageTurningBank, "deg", "-12..-2", averageTurningBank < -2.0f && averageTurningBank > -12.0f);
    AddMetric(scenario, "max_abs_slip_angle", maxAbsSlipAngle, "deg", "0.8..18", maxAbsSlipAngle > 0.8f && maxAbsSlipAngle < 18.0f);
    AddMetric(scenario, "max_side_force_to_weight", maxSideForceToWeight, "ratio", "0.03..1.40", maxSideForceToWeight > 0.03f && maxSideForceToWeight < 1.40f);
    AddMetric(scenario, "max_lateral_drag_to_weight", maxLateralDragToWeight, "ratio", ">0.02", maxLateralDragToWeight > 0.02f);
    AddMetric(scenario, "max_keel_lateral_to_weight", maxKeelLateralToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_chine_rail_to_weight", maxChineRailToWeight, "ratio", ">0.005", maxChineRailToWeight > 0.005f);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_control_surface_ventilation", maxControlSurfaceVentilation, "ratio", "info", true);
    AddMetric(scenario, "min_turning_speed", minTurningSpeed, "m/s", ">5", minTurningSpeed > 5.0f);
    AddMetric(scenario, "turn_speed_retention", turnSpeedRetention, "ratio", "0.70..0.98", turnSpeedRetention > 0.70f && turnSpeedRetention < 0.98f);
    AddForceCapMetrics(scenario, forceCaps);
    AddMetric(scenario, "finite_state", StateIsFinite(state) ? 1.0f : 0.0f, "bool", "1", StateIsFinite(state));
    return scenario;
}

Scenario RunTurnReleaseRecovery() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    float maxTurnYawRate = 0.0f;
    float maxTurnBank = 0.0f;
    float maxTurnSlip = 0.0f;
    float maxTurnSideForceToWeight = 0.0f;
    float maxRecoveredYawRate = 0.0f;
    float maxRecoveredSlip = 0.0f;
    float maxRecoveredBank = 0.0f;
    float releaseStartSpeed = 0.0f;
    bool finite = true;

    constexpr float turnStartTime = 9.0f;
    constexpr float releaseTime = 13.0f;
    constexpr float recoveryMeasureTime = 17.0f;
    constexpr float endTime = 20.0f;

    for (int i = 0; i < Steps(endTime); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = 0.12f;
        input.steering = (t >= turnStartTime && t < releaseTime) ? 0.65f : 0.0f;

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);

        if (t >= turnStartTime && t < releaseTime) {
            maxTurnYawRate = std::max(maxTurnYawRate, std::abs(state.angularVelocity.y));
            maxTurnBank = std::max(maxTurnBank, std::abs(BankDegrees(state)));
            maxTurnSlip = std::max(maxTurnSlip, std::abs(debug.slipAngleDegrees));
            maxTurnSideForceToWeight =
                std::max(maxTurnSideForceToWeight, std::abs(debug.controlSurfaceForce.x) / weight);
        }
        if (i == Steps(releaseTime)) {
            releaseStartSpeed = debug.speed;
        }
        if (t >= recoveryMeasureTime) {
            maxRecoveredYawRate =
                std::max(maxRecoveredYawRate, std::abs(state.angularVelocity.y));
            maxRecoveredSlip = std::max(maxRecoveredSlip, std::abs(debug.slipAngleDegrees));
            maxRecoveredBank = std::max(maxRecoveredBank, std::abs(BankDegrees(state)));
        }
        finite = finite && StateIsFinite(state);
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();
    const float yawRecoveryRatio =
        maxTurnYawRate > 0.01f ? maxRecoveredYawRate / maxTurnYawRate : 1.0f;
    const float slipRecoveryRatio =
        maxTurnSlip > 0.01f ? maxRecoveredSlip / maxTurnSlip : 1.0f;
    const float bankRecoveryRatio =
        maxTurnBank > 0.01f ? maxRecoveredBank / maxTurnBank : 1.0f;
    const float speedRetention =
        releaseStartSpeed > 0.1f ? debug.speed / releaseStartSpeed : 0.0f;

    Scenario scenario{"turn_release_recovery"};
    AddMetric(scenario, "turn_peak_yaw_rate", maxTurnYawRate, "rad/s", "0.10..1.20", maxTurnYawRate > 0.10f && maxTurnYawRate < 1.20f);
    AddMetric(scenario, "turn_peak_bank", maxTurnBank, "deg", "4..16", maxTurnBank > 4.0f && maxTurnBank < 16.0f);
    AddMetric(scenario, "turn_peak_slip", maxTurnSlip, "deg", "0.8..18", maxTurnSlip > 0.8f && maxTurnSlip < 18.0f);
    AddMetric(scenario, "turn_side_force_to_weight", maxTurnSideForceToWeight, "ratio", "0.03..1.40", maxTurnSideForceToWeight > 0.03f && maxTurnSideForceToWeight < 1.40f);
    AddMetric(scenario, "yaw_recovery_ratio", yawRecoveryRatio, "ratio", "<0.40", yawRecoveryRatio < 0.40f);
    AddMetric(scenario, "slip_recovery_ratio", slipRecoveryRatio, "ratio", "<0.45", slipRecoveryRatio < 0.45f);
    AddMetric(scenario, "bank_recovery_ratio", bankRecoveryRatio, "ratio", "<0.55", bankRecoveryRatio < 0.55f);
    AddMetric(scenario, "final_speed", debug.speed, "m/s", ">8", debug.speed > 8.0f);
    AddMetric(scenario, "speed_retention_after_release", speedRetention, "ratio", "0.95..1.60", speedRetention > 0.95f && speedRetention < 1.60f);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

Scenario RunForwardDockingResponse() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    const float startHeading = HeadingDegrees(simulator.GetState());
    float maxYawRate = 0.0f;
    float maxControlSurfaceToWeight = 0.0f;
    float maxPropWash = 0.0f;
    float maxPropWalkToWeight = 0.0f;
    float maxVentilation = 0.0f;
    float maxAbsSlipAngle = 0.0f;
    bool finite = true;
    ForceCapPeaks forceCaps;

    for (int i = 0; i < Steps(11.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 2.0f ? 0.0f : 0.34f;
        input.steering = t < 2.0f ? 0.0f : 0.85f;
        input.trim = -0.10f;
        input.trimTabs = 0.0f;

        simulator.Step(controller, input, kDt, water);

        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        UpdateForceCapPeaks(debug, forceCaps);
        if (t >= 2.0f) {
            maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
            maxControlSurfaceToWeight =
                std::max(maxControlSurfaceToWeight, Length(debug.controlSurfaceForce) / weight);
            maxPropWash = std::max(maxPropWash, debug.propellerWashSpeed);
            maxPropWalkToWeight =
                std::max(maxPropWalkToWeight, Length(debug.propellerWalkForce) / weight);
            maxVentilation = std::max(maxVentilation, debug.propellerVentilation);
            maxAbsSlipAngle = std::max(maxAbsSlipAngle, std::abs(debug.slipAngleDegrees));
        }
        finite = finite && StateIsFinite(state);
    }

    const RigidBodyState& state = simulator.GetState();
    const HydroDebugState& debug = controller.GetLastDebugState();
    const float headingChange = std::abs(WrapSignedDegrees(HeadingDegrees(state) - startHeading));

    Scenario scenario{"forward_docking_response"};
    AddMetric(scenario, "final_speed", debug.speed, "m/s", "0.8..6", debug.speed > 0.8f && debug.speed < 6.0f);
    AddMetric(scenario, "heading_change", headingChange, "deg", "8..140", headingChange > 8.0f && headingChange < 140.0f);
    AddMetric(scenario, "max_yaw_rate", maxYawRate, "rad/s", "0.04..0.90", maxYawRate > 0.04f && maxYawRate < 0.90f);
    AddMetric(scenario, "max_abs_slip_angle", maxAbsSlipAngle, "deg", "1..45", maxAbsSlipAngle > 1.0f && maxAbsSlipAngle < 45.0f);
    AddMetric(scenario, "max_prop_wash", maxPropWash, "m/s", ">0.5", maxPropWash > 0.5f);
    AddMetric(scenario, "control_surface_to_weight", maxControlSurfaceToWeight, "ratio", "0.005..0.35", maxControlSurfaceToWeight > 0.005f && maxControlSurfaceToWeight < 0.35f);
    AddMetric(scenario, "max_prop_walk_to_weight", maxPropWalkToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_prop_ventilation", maxVentilation, "ratio", "<0.35", maxVentilation < 0.35f);
    AddForceCapMetrics(scenario, forceCaps);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

Scenario RunReverseDockingResponse() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);
    FlatWaterSurface water;
    BoatInput input;

    float maxReverseSpeed = 0.0f;
    float maxYawRate = 0.0f;
    float maxPropWash = 0.0f;
    float maxPropWalkToWeight = 0.0f;
    float maxControlSurfaceToWeight = 0.0f;
    float maxControlSurfaceVentilation = 0.0f;
    float maxVentilation = 0.0f;
    ForceCapPeaks forceCaps;

    for (int i = 0; i < Steps(10.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        input.throttle = t < 2.0f ? 0.0f : -0.70f;
        input.steering = t < 2.0f ? 0.0f : 0.75f;
        input.trim = -0.10f;

        simulator.Step(controller, input, kDt, water);
        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        UpdateForceCapPeaks(debug, forceCaps);
        maxReverseSpeed = std::max(maxReverseSpeed, std::max(-SignedForwardSpeed(state), 0.0f));
        maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
        maxPropWash = std::max(maxPropWash, debug.propellerWashSpeed);
        maxPropWalkToWeight = std::max(maxPropWalkToWeight, Length(debug.propellerWalkForce) / weight);
            maxControlSurfaceToWeight =
                std::max(maxControlSurfaceToWeight, Length(debug.controlSurfaceForce) / weight);
            maxControlSurfaceVentilation =
                std::max(maxControlSurfaceVentilation, debug.controlSurfaceVentilation);
            maxVentilation = std::max(maxVentilation, debug.propellerVentilation);
    }

    const RigidBodyState& state = simulator.GetState();
    const float finalReverseSpeed = std::max(-SignedForwardSpeed(state), 0.0f);

    Scenario scenario{"reverse_docking_response"};
    AddMetric(scenario, "final_reverse_speed", finalReverseSpeed, "m/s", "0.5..5", finalReverseSpeed > 0.5f && finalReverseSpeed < 5.0f);
    AddMetric(scenario, "max_reverse_speed", maxReverseSpeed, "m/s", "0.5..5", maxReverseSpeed > 0.5f && maxReverseSpeed < 5.0f);
    AddMetric(scenario, "max_yaw_rate", maxYawRate, "rad/s", "0.03..0.80", maxYawRate > 0.03f && maxYawRate < 0.80f);
    AddMetric(scenario, "max_prop_wash", maxPropWash, "m/s", ">0.5", maxPropWash > 0.5f);
    AddMetric(scenario, "max_prop_walk_to_weight", maxPropWalkToWeight, "ratio", "info", true);
    AddMetric(scenario, "control_surface_to_weight", maxControlSurfaceToWeight, "ratio", "<0.35", maxControlSurfaceToWeight < 0.35f);
    AddMetric(scenario, "control_surface_ventilation", maxControlSurfaceVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_prop_ventilation", maxVentilation, "ratio", "<0.35", maxVentilation < 0.35f);
    AddForceCapMetrics(scenario, forceCaps);
    AddMetric(scenario, "finite_state", StateIsFinite(state) ? 1.0f : 0.0f, "bool", "1", StateIsFinite(state));
    return scenario;
}

Scenario RunBeamCurrentDockingDrift() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);

    const Vec3 beamCurrent(0.90f, 0.0f, 0.0f);
    const Vec3 currentHorizontal = ProjectOnPlane(beamCurrent, Vec3::Up());
    const Vec3 currentDirection = NormalizeOr(currentHorizontal, Vec3::Right());
    const float currentSpeed = Length(currentHorizontal);

    FlatWaterSurface water;
    water.velocity = beamCurrent;

    BoatInput input;
    const Vec3 startPosition = simulator.GetState().position;
    const float startHeading = HeadingDegrees(simulator.GetState());

    float maxHydroSideForceToWeight = 0.0f;
    float maxAbsHeadingChange = 0.0f;
    float maxYawRate = 0.0f;
    float maxWaterReferenceError = 0.0f;
    bool finite = true;

    for (int i = 0; i < Steps(18.0f); ++i) {
        simulator.Step(controller, input, kDt, water);

        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        const Vec3 sideHydroForce = ProjectOnPlane(
            debug.viscousDragForce + debug.pressureDragForce + debug.lateralDragForce,
            Vec3::Up());

        maxHydroSideForceToWeight =
            std::max(maxHydroSideForceToWeight, Length(sideHydroForce) / weight);
        maxAbsHeadingChange = std::max(
            maxAbsHeadingChange,
            std::abs(WrapSignedDegrees(HeadingDegrees(state) - startHeading)));
        maxYawRate = std::max(maxYawRate, std::abs(state.angularVelocity.y));
        maxWaterReferenceError = std::max(
            maxWaterReferenceError,
            Length(ProjectOnPlane(debug.waterReferenceVelocity - beamCurrent, Vec3::Up())));
        finite = finite && StateIsFinite(state);
    }

    const RigidBodyState& state = simulator.GetState();
    const Vec3 finalOffset = ProjectOnPlane(state.position - startPosition, Vec3::Up());
    const Vec3 finalGroundVelocity = ProjectOnPlane(state.linearVelocity, Vec3::Up());
    const Vec3 finalThroughWaterVelocity = finalGroundVelocity - currentHorizontal;
    const float driftAlongCurrent = Dot(finalOffset, currentDirection);
    const float groundSpeedAlongCurrent = Dot(finalGroundVelocity, currentDirection);
    const float currentTrackingRatio =
        currentSpeed > 0.01f ? groundSpeedAlongCurrent / currentSpeed : 0.0f;
    const float throughWaterResidualSpeed = Length(finalThroughWaterVelocity);

    Scenario scenario{"beam_current_docking_drift"};
    AddMetric(scenario, "drift_along_current", driftAlongCurrent, "m", ">4", driftAlongCurrent > 4.0f);
    AddMetric(scenario, "current_tracking_ratio", currentTrackingRatio, "ratio", "0.35..1.25", currentTrackingRatio > 0.35f && currentTrackingRatio < 1.25f);
    AddMetric(scenario, "through_water_residual", throughWaterResidualSpeed, "m/s", "<0.80", throughWaterResidualSpeed < 0.80f);
    AddMetric(scenario, "max_hydro_side_to_weight", maxHydroSideForceToWeight, "ratio", ">0.005", maxHydroSideForceToWeight > 0.005f);
    AddMetric(scenario, "max_heading_change", maxAbsHeadingChange, "deg", "<35", maxAbsHeadingChange < 35.0f);
    AddMetric(scenario, "max_yaw_rate", maxYawRate, "rad/s", "info", true);
    AddMetric(scenario, "water_reference_error", maxWaterReferenceError, "m/s", "<0.01", maxWaterReferenceError < 0.01f);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

struct WaveRideResult {
    float finalSpeed = 0.0f;
    float maxFroude = 0.0f;
    float maxSlammingToWeight = 0.0f;
    float minSlammingDeadriseFactor = 1.0f;
    float maxAddedMassToWeight = 0.0f;
    float maxWaveSlopeResistanceToWeight = 0.0f;
    float maxFollowingSeaSurfToWeight = 0.0f;
    float maxKeelLateralToWeight = 0.0f;
    float maxSubmergedAeration = 0.0f;
    float maxPlaningAeration = 0.0f;
    float maxPlaningVentilation = 0.0f;
    float maxPlaningCpLag = 0.0f;
    float maxLoadedPlaningCpLag = 0.0f;
    float maxSectionalReentryToWeight = 0.0f;
    float maxImpactAerationEnergyRatio = 0.0f;
    float minimumHighSpeedContactDutyCycle = 1.0f;
    float totalAirborneTime = 0.0f;
    float maxAirborneDuration = 0.0f;
    float averageAirborneDuration = 0.0f;
    float maxTouchdownNormalSpeed = 0.0f;
    float averageTouchdownNormalSpeed = 0.0f;
    float averageTouchdownContactFromTransom = 0.0f;
    float maxTouchdownImpulseToWeightSecond = 0.0f;
    float maxTouchdownSpeedLoss = 0.0f;
    float maxPropellerHookupDelay = 0.0f;
    float maxThrottlemanIntervention = 0.0f;
    float maxAftKeelDepth = -1000.0f;
    float maxMidKeelDepth = -1000.0f;
    float maxForeKeelDepth = -1000.0f;
    float minimumPortChineClearance = 1000.0f;
    float minimumStarboardChineClearance = 1000.0f;
    float maxHullSideImmersion = 0.0f;
    float maxSprayRootWettedBeam = 0.0f;
    float maxSprayRootWettedLength = 0.0f;
    float maxSprayRootProjectedArea = 0.0f;
    float maxPlaningDynamicPressure = 0.0f;
    float maxPlaningPressureCoefficient = 0.0f;
    float maxSectionalAddedMass = 0.0f;
    float maxTouchdownPenetrationBeforePeak = 0.0f;
    float maxTouchdownPeakForceToWeight = 0.0f;
    float minimumMomentumClosureRatio = 1.0f;
    float maxFullHullContactDuration = 0.0f;
    float maxChineSubmergedDuration = 0.0f;
    std::uint32_t touchdownCount = 0;
    float maxPlaningPitchDampingToWeight = 0.0f;
    float maxPlaningRollDampingToWeight = 0.0f;
    float maxPropellerAeration = 0.0f;
    float maxTrimTabAeration = 0.0f;
    float maxControlSurfaceAeration = 0.0f;
    float maxBowImpactToWeight = 0.0f;
    float maxBowImpactEngagement = 0.0f;
    float maxBowFlareToWeight = 0.0f;
    float maxBowFlareImmersion = 0.0f;
    float maxBowSteeringToWeight = 0.0f;
    float maxBowSteeringEngagement = 0.0f;
    float maxAbsVerticalSpeed = 0.0f;
    float maxRoll = 0.0f;
    float maxPitch = 0.0f;
    float maxYawRate = 0.0f;
    float maxAbsSlipAngle = 0.0f;
    float finalHeadingChange = 0.0f;
    float maxWaterSamplesPerTick = 0.0f;
    float maxWaveEvaluationsPerTick = 0.0f;
    float maxWakeEnvelopeTestsPerTick = 0.0f;
    float maxWakeContributionsPerTick = 0.0f;
    ForceCapPeaks forceCaps;
    RideHarshnessPeaks rideHarshness;
    bool finite = true;
};

WaveRideResult RunWaveRide(
    const BoatPreset& preset,
    const WindSeaPreset& sea,
    float throttle,
    float trim,
    float durationSeconds,
    bool useThrottlemanAssist = false,
    const HullMesh* hullOverride = nullptr) {
    BoatHydroController controller = MakeController(preset);
    if (hullOverride && !hullOverride->vertices.empty() && !hullOverride->indices.empty()) {
        controller.SetHullMesh(*hullOverride);
    }
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);

    OpenWaterWaveSurface water;
    water.BuildWindSea(sea);
    water.SetSampleStatsEnabled(true);

    BoatInput input;
    WaveAwareThrottleAssist throttleAssist;
    WaveRideResult result;
    const float startHeading = HeadingDegrees(simulator.GetState());

    for (int i = 0; i < Steps(durationSeconds); ++i) {
        const float t = static_cast<float>(i) * kDt;
        water.SetTime(t);
        water.ResetSampleStats();
        input.throttle = t < 3.0f ? 0.0f : throttle;
        input.trim = trim;
        input.trimTabs = useThrottlemanAssist && t >= 3.0f ? 0.055f : 0.0f;

        BoatInput physicsInput = input;
        physicsInput.throttle = throttleAssist.Update(
            input.throttle,
            controller.GetLastDebugState(),
            kDt,
            useThrottlemanAssist);
        simulator.Step(controller, physicsInput, kDt, water);
        UpdateWaterSamplePeaks(
            water.GetSampleStats(),
            result.maxWaterSamplesPerTick,
            result.maxWaveEvaluationsPerTick,
            result.maxWakeEnvelopeTestsPerTick,
            result.maxWakeContributionsPerTick);

        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        UpdateForceCapPeaks(debug, result.forceCaps);
        if (t >= 3.0f && debug.speed > 3.0f) {
            UpdateRideHarshnessPeaks(state, debug, weight, result.rideHarshness);
        }
        result.maxFroude = std::max(result.maxFroude, debug.lengthFroude);
        result.maxSlammingToWeight = std::max(result.maxSlammingToWeight, debug.slammingForce.y / weight);
        if (debug.slammingForce.y > weight * 0.001f) {
            result.minSlammingDeadriseFactor =
                std::min(result.minSlammingDeadriseFactor, debug.slammingDeadriseFactor);
        }
        result.maxAddedMassToWeight = std::max(result.maxAddedMassToWeight, Length(debug.addedMassForce) / weight);
        result.maxWaveSlopeResistanceToWeight =
            std::max(result.maxWaveSlopeResistanceToWeight, Length(debug.waveSlopeResistanceForce) / weight);
        result.maxFollowingSeaSurfToWeight =
            std::max(result.maxFollowingSeaSurfToWeight, Length(debug.followingSeaSurfForce) / weight);
        result.maxKeelLateralToWeight =
            std::max(result.maxKeelLateralToWeight, Length(debug.keelLateralForce) / weight);
        result.maxSubmergedAeration =
            std::max(result.maxSubmergedAeration, debug.submergedAeration);
        result.maxPlaningAeration =
            std::max(result.maxPlaningAeration, debug.planingAeration);
        result.maxPlaningVentilation =
            std::max(result.maxPlaningVentilation, debug.planingVentilation);
        result.maxPlaningCpLag =
            std::max(result.maxPlaningCpLag, debug.planingCenterOfPressureLag);
        if (debug.hullContact01 > 0.20f) {
            result.maxLoadedPlaningCpLag =
                std::max(result.maxLoadedPlaningCpLag, debug.planingCenterOfPressureLag);
        }
        result.maxSectionalReentryToWeight = std::max(
            result.maxSectionalReentryToWeight,
            Length(debug.sectionalReentryForce) / weight);
        result.maxImpactAerationEnergyRatio = std::max(
            result.maxImpactAerationEnergyRatio,
            debug.impactAerationEnergy /
                (weight * std::max(preset.hullDimensions.beam, 0.5f)));
        if (t >= 6.0f && debug.lengthFroude > controller.GetParams().planingFullFroude) {
            result.minimumHighSpeedContactDutyCycle = std::min(
                result.minimumHighSpeedContactDutyCycle,
                debug.contactDutyCycle);
            if (debug.ridePhase == HydroRidePhase::Airborne) {
                result.totalAirborneTime += kDt;
            }
        }
        if (debug.touchdownEvent) {
            ++result.touchdownCount;
            result.maxAirborneDuration = std::max(
                result.maxAirborneDuration,
                debug.lastAirborneDuration);
            result.averageAirborneDuration += debug.lastAirborneDuration;
            result.maxTouchdownNormalSpeed = std::max(
                result.maxTouchdownNormalSpeed,
                debug.touchdownNormalSpeed);
            result.averageTouchdownNormalSpeed += debug.touchdownNormalSpeed;
            result.averageTouchdownContactFromTransom +=
                debug.touchdownFirstContactFromTransom;
        }
        result.maxTouchdownImpulseToWeightSecond = std::max(
            result.maxTouchdownImpulseToWeightSecond,
            debug.touchdownIntegratedImpulse / weight);
        result.maxTouchdownSpeedLoss = std::max(
            result.maxTouchdownSpeedLoss,
            debug.touchdownSpeedLoss);
        result.maxPropellerHookupDelay = std::max(
            result.maxPropellerHookupDelay,
            debug.propellerHookupDelay);
        if (t >= 6.0f) {
            result.maxThrottlemanIntervention = std::max(
                result.maxThrottlemanIntervention,
                throttleAssist.GetState().intervention);
        }
        if (t >= 6.0f && debug.lengthFroude > controller.GetParams().planingFullFroude) {
            result.maxAftKeelDepth = std::max(result.maxAftKeelDepth, debug.aftKeelDepth);
            result.maxMidKeelDepth = std::max(result.maxMidKeelDepth, debug.midKeelDepth);
            result.maxForeKeelDepth = std::max(result.maxForeKeelDepth, debug.foreKeelDepth);
            result.minimumPortChineClearance = std::min(
                result.minimumPortChineClearance,
                debug.portChineClearance);
            result.minimumStarboardChineClearance = std::min(
                result.minimumStarboardChineClearance,
                debug.starboardChineClearance);
            result.maxHullSideImmersion = std::max(
                result.maxHullSideImmersion,
                debug.maximumHullSideImmersion);
            result.maxSprayRootWettedBeam = std::max(
                result.maxSprayRootWettedBeam,
                debug.sprayRootWettedBeam);
            result.maxSprayRootWettedLength = std::max(
                result.maxSprayRootWettedLength,
                debug.sprayRootWettedLength);
            result.maxSprayRootProjectedArea = std::max(
                result.maxSprayRootProjectedArea,
                debug.sprayRootProjectedArea);
            result.maxPlaningDynamicPressure = std::max(
                result.maxPlaningDynamicPressure,
                debug.planingDynamicPressure);
            result.maxPlaningPressureCoefficient = std::max(
                result.maxPlaningPressureCoefficient,
                debug.planingPressureCoefficient);
            result.maxSectionalAddedMass = std::max(
                result.maxSectionalAddedMass,
                debug.sectionalAddedMass);
            result.maxTouchdownPenetrationBeforePeak = std::max(
                result.maxTouchdownPenetrationBeforePeak,
                debug.touchdownPenetrationBeforePeak);
            result.maxTouchdownPeakForceToWeight = std::max(
                result.maxTouchdownPeakForceToWeight,
                debug.touchdownPeakForce / weight);
            if (debug.ridePhase == HydroRidePhase::SettledPlaning &&
                debug.ridePhaseTime <= kDt * 1.5f &&
                debug.touchdownIncomingNormalMomentum > 1.0f) {
                result.minimumMomentumClosureRatio = std::min(
                    result.minimumMomentumClosureRatio,
                    debug.touchdownNormalMomentumClosure);
            }
            result.maxFullHullContactDuration = std::max(
                result.maxFullHullContactDuration,
                debug.fullHullContactDuration);
            result.maxChineSubmergedDuration = std::max(
                result.maxChineSubmergedDuration,
                debug.chineSubmergedDuration);
        }
        result.maxPlaningPitchDampingToWeight =
            std::max(result.maxPlaningPitchDampingToWeight, Length(debug.planingPitchDampingForce) / weight);
        result.maxPlaningRollDampingToWeight =
            std::max(result.maxPlaningRollDampingToWeight, Length(debug.planingRollDampingForce) / weight);
        result.maxPropellerAeration =
            std::max(result.maxPropellerAeration, debug.propellerAeration);
        result.maxTrimTabAeration =
            std::max(result.maxTrimTabAeration, debug.trimTabAeration);
        result.maxControlSurfaceAeration =
            std::max(result.maxControlSurfaceAeration, debug.controlSurfaceAeration);
        result.maxBowImpactToWeight =
            std::max(result.maxBowImpactToWeight, Length(debug.bowImpactForce) / weight);
        result.maxBowImpactEngagement =
            std::max(result.maxBowImpactEngagement, debug.bowImpactEngagement);
        result.maxBowFlareToWeight =
            std::max(result.maxBowFlareToWeight, Length(debug.bowFlareForce) / weight);
        result.maxBowFlareImmersion =
            std::max(result.maxBowFlareImmersion, debug.bowFlareImmersion);
        result.maxBowSteeringToWeight =
            std::max(result.maxBowSteeringToWeight, Length(debug.bowSteeringForce) / weight);
        result.maxBowSteeringEngagement =
            std::max(result.maxBowSteeringEngagement, debug.bowSteeringEngagement);
        result.maxAbsVerticalSpeed = std::max(result.maxAbsVerticalSpeed, std::abs(state.linearVelocity.y));
        result.maxRoll = std::max(result.maxRoll, std::abs(BankDegrees(state)));
        result.maxPitch = std::max(result.maxPitch, std::abs(PitchDegrees(state)));
        result.maxYawRate = std::max(result.maxYawRate, std::abs(Dot(state.angularVelocity, Vec3::Up())));
        // Ignore launch-speed wave shove; this metric is meant to catch on-plane
        // broach-adjacent slip, not near-stationary drift before throttle-up.
        if (debug.speed > 4.0f) {
            result.maxAbsSlipAngle = std::max(result.maxAbsSlipAngle, std::abs(debug.slipAngleDegrees));
        }
        result.finite = result.finite && StateIsFinite(state);
    }

    const HydroDebugState& debug = controller.GetLastDebugState();
    result.finalSpeed = debug.speed;
    result.finalHeadingChange =
        std::abs(WrapSignedDegrees(HeadingDegrees(simulator.GetState()) - startHeading));
    FinalizeRideHarshnessPeaks(result.rideHarshness);
    if (result.touchdownCount > 0) {
        const float invTouchdowns = 1.0f / static_cast<float>(result.touchdownCount);
        result.averageAirborneDuration *= invTouchdowns;
        result.averageTouchdownNormalSpeed *= invTouchdowns;
        result.averageTouchdownContactFromTransom *= invTouchdowns;
    }
    return result;
}

void AddWaveSampleBudgetMetrics(Scenario& scenario, const WaveRideResult& result) {
    AddMetric(
        scenario,
        "max_water_samples_per_tick",
        result.maxWaterSamplesPerTick,
        "count",
        "<900",
        result.maxWaterSamplesPerTick < kWaterSampleBudgetPerTick);
    AddMetric(
        scenario,
        "max_wave_evals_per_tick",
        result.maxWaveEvaluationsPerTick,
        "count",
        "<35000",
        result.maxWaveEvaluationsPerTick < kWaveEvaluationBudgetPerTick);
}

struct WakeCrossingResult {
    float finalSpeed = 0.0f;
    float maxWakeHeightAtBoat = 0.0f;
    float maxAbsVerticalSpeed = 0.0f;
    float maxRoll = 0.0f;
    float maxPitch = 0.0f;
    float maxSlammingToWeight = 0.0f;
    float maxAddedMassToWeight = 0.0f;
    float maxWaterSamplesPerTick = 0.0f;
    float maxWakeEnvelopeTestsPerTick = 0.0f;
    float maxWakeContributionsPerTick = 0.0f;
    ForceCapPeaks forceCaps;
    RideHarshnessPeaks rideHarshness;
    bool finite = true;
};

WakeCrossingResult RunWakeCrossingSimulation(bool withWake) {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    BoatHydroController controller = MakeController(preset);
    SimpleBoatSimulator simulator = MakeSimulator(preset, preset.initialState);

    OpenWaterWaveSurface water;
    water.ClearWaves();
    water.SetSampleStatsEnabled(true);

    if (withWake) {
        water.SetWakeCapacity(32);
        const float wakeCenters[] = {34.0f, 47.0f, 61.0f, 76.0f, 93.0f};
        for (int i = 0; i < 5; ++i) {
            WakePulse wake;
            wake.origin = Vec3(-12.0f, 0.0f, wakeCenters[i]);
            wake.direction = Vec3::Right();
            wake.amplitude = 0.20f + static_cast<float>(i % 2) * 0.035f;
            wake.wavelength = 4.2f;
            wake.phase = Pi * (0.30f + 0.17f * static_cast<float>(i));
            wake.lifetime = 24.0f;
            wake.halfWidth = 2.35f;
            wake.length = 25.0f;
            wake.steepness = 0.78f;
            wake.crestSharpness = 0.18f;
            water.AddWakePulse(wake);
        }
    }

    BoatInput input;
    WakeCrossingResult result;

    for (int i = 0; i < Steps(13.5f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        water.SetTime(t);
        if (withWake) {
            water.AdvanceWakes(kDt);
        }
        water.ResetSampleStats();

        input.throttle = t < 3.0f ? 0.0f : 0.90f;
        input.trim = 0.10f;
        input.trimTabs = t < 3.0f ? 0.0f : 0.12f * (1.0f - SmoothStep(0.75f, 1.20f, controller.GetLastDebugState().lengthFroude));

        simulator.Step(controller, input, kDt, water);
        OpenWaterSampleStats sampleStats = water.GetSampleStats();
        float ignoredWaveEvaluations = 0.0f;
        UpdateWaterSamplePeaks(
            sampleStats,
            result.maxWaterSamplesPerTick,
            ignoredWaveEvaluations,
            result.maxWakeEnvelopeTestsPerTick,
            result.maxWakeContributionsPerTick);

        const RigidBodyState& state = simulator.GetState();
        const HydroDebugState& debug = controller.GetLastDebugState();
        const float weight = std::max(Weight(simulator, controller), 1.0f);
        UpdateForceCapPeaks(debug, result.forceCaps);

        if (t >= 4.5f) {
            result.maxWakeHeightAtBoat =
                std::max(result.maxWakeHeightAtBoat, std::abs(water.Sample(state.position).height));
            result.maxAbsVerticalSpeed =
                std::max(result.maxAbsVerticalSpeed, std::abs(state.linearVelocity.y));
            result.maxRoll = std::max(result.maxRoll, std::abs(BankDegrees(state)));
            result.maxPitch = std::max(result.maxPitch, std::abs(PitchDegrees(state)));
            result.maxSlammingToWeight =
                std::max(result.maxSlammingToWeight, debug.slammingForce.y / weight);
            result.maxAddedMassToWeight =
                std::max(result.maxAddedMassToWeight, Length(debug.addedMassForce) / weight);
            UpdateRideHarshnessPeaks(state, debug, weight, result.rideHarshness);
        }
        result.finite = result.finite && StateIsFinite(state);
    }

    result.finalSpeed = controller.GetLastDebugState().speed;
    FinalizeRideHarshnessPeaks(result.rideHarshness);
    return result;
}

Scenario RunWakeCrossingResponse() {
    const WakeCrossingResult flat = RunWakeCrossingSimulation(false);
    const WakeCrossingResult wake = RunWakeCrossingSimulation(true);
    const float verticalSpeedDelta = wake.maxAbsVerticalSpeed - flat.maxAbsVerticalSpeed;
    const float rollDelta = wake.maxRoll - flat.maxRoll;
    const float speedRetention = flat.finalSpeed > 0.1f ? wake.finalSpeed / flat.finalSpeed : 0.0f;

    Scenario scenario{"wake_crossing_response"};
    AddMetric(scenario, "max_wake_height_at_boat", wake.maxWakeHeightAtBoat, "m", ">0.04", wake.maxWakeHeightAtBoat > 0.04f);
    AddMetric(scenario, "vertical_speed_delta", verticalSpeedDelta, "m/s", ">0.15", verticalSpeedDelta > 0.15f);
    AddMetric(scenario, "roll_delta", rollDelta, "deg", ">0.20", rollDelta > 0.20f);
    AddMetric(scenario, "max_slamming_to_weight", wake.maxSlammingToWeight, "ratio", "0.01..6", wake.maxSlammingToWeight > 0.01f && wake.maxSlammingToWeight < 6.0f);
    AddMetric(scenario, "max_added_mass_to_weight", wake.maxAddedMassToWeight, "ratio", "0.01..2", wake.maxAddedMassToWeight > 0.01f && wake.maxAddedMassToWeight < 2.0f);
    AddMetric(scenario, "speed_retention_vs_flat", speedRetention, "ratio", "0.70..1.05", speedRetention > 0.70f && speedRetention < 1.05f);
    AddMetric(scenario, "max_roll", wake.maxRoll, "deg", "<35", wake.maxRoll < 35.0f);
    AddMetric(scenario, "max_pitch", wake.maxPitch, "deg", "<35", wake.maxPitch < 35.0f);
    AddRideHarshnessMetrics(
        scenario,
        wake.rideHarshness,
        3.0f,
        1.00f,
        120.0f,
        120.0f,
        "<3.0",
        "<1.00",
        "<120",
        "<120");
    AddMetric(scenario, "max_water_samples_per_tick", wake.maxWaterSamplesPerTick, "count", "<900", wake.maxWaterSamplesPerTick < kWaterSampleBudgetPerTick);
    AddMetric(scenario, "max_wake_tests_per_tick", wake.maxWakeEnvelopeTestsPerTick, "count", "<9000", wake.maxWakeEnvelopeTestsPerTick < kWakeEnvelopeTestBudgetPerTick);
    AddMetric(scenario, "max_wake_hits_per_tick", wake.maxWakeContributionsPerTick, "count", "info", true);
    AddForceCapMetrics(scenario, wake.forceCaps);
    AddMetric(scenario, "finite_state", wake.finite ? 1.0f : 0.0f, "bool", "1", wake.finite);
    return scenario;
}

Scenario RunModerateWaveRide() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    const WaveRideResult result = RunWaveRide(preset, MakeModerateSeaPreset(), 0.9f, 0.10f, 16.0f);

    Scenario scenario{"moderate_wave_ride"};
    AddMetric(scenario, "final_speed", result.finalSpeed, "m/s", "6..32", result.finalSpeed > 6.0f && result.finalSpeed < 32.0f);
    AddMetric(scenario, "max_slamming_to_weight", result.maxSlammingToWeight, "ratio", ">0.01", result.maxSlammingToWeight > 0.01f);
    AddMetric(scenario, "min_slamming_deadrise_factor", result.minSlammingDeadriseFactor, "ratio", "info", true);
    AddMetric(scenario, "max_added_mass_to_weight", result.maxAddedMassToWeight, "ratio", ">0.01", result.maxAddedMassToWeight > 0.01f);
    AddMetric(scenario, "max_wave_slope_drag_to_weight", result.maxWaveSlopeResistanceToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_following_surf_to_weight", result.maxFollowingSeaSurfToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_keel_lateral_to_weight", result.maxKeelLateralToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_submerged_aeration", result.maxSubmergedAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_aeration", result.maxPlaningAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_ventilation", result.maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", result.maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "max_planing_pitch_damp_to_weight", result.maxPlaningPitchDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", result.maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_propeller_aeration", result.maxPropellerAeration, "ratio", "info", true);
    AddMetric(scenario, "max_trim_tab_aeration", result.maxTrimTabAeration, "ratio", "info", true);
    AddMetric(scenario, "max_control_surface_aeration", result.maxControlSurfaceAeration, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_to_weight", result.maxBowImpactToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_engage", result.maxBowImpactEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_to_weight", result.maxBowFlareToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_immersion", result.maxBowFlareImmersion, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_to_weight", result.maxBowSteeringToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_engage", result.maxBowSteeringEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_vertical_speed", result.maxAbsVerticalSpeed, "m/s", "<9", result.maxAbsVerticalSpeed < 9.0f);
    AddMetric(scenario, "max_roll", result.maxRoll, "deg", "<35", result.maxRoll < 35.0f);
    AddMetric(scenario, "max_pitch", result.maxPitch, "deg", "<30", result.maxPitch < 30.0f);
    AddRideHarshnessMetrics(
        scenario,
        result.rideHarshness,
        4.0f,
        1.10f,
        150.0f,
        150.0f,
        "<4.0",
        "<1.10",
        "<150",
        "<150");
    AddWaveSampleBudgetMetrics(scenario, result);
    AddForceCapMetrics(scenario, result.forceCaps);
    AddMetric(scenario, "finite_state", result.finite ? 1.0f : 0.0f, "bool", "1", result.finite);
    return scenario;
}

Scenario RunRoughWaveSpeedboat() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    const WaveRideResult result = RunWaveRide(preset, MakeRoughSeaPreset(31), 0.78f, 0.07f, 18.0f);

    Scenario scenario{"rough_wave_speedboat"};
    AddMetric(scenario, "final_speed", result.finalSpeed, "m/s", "5..30", result.finalSpeed > 5.0f && result.finalSpeed < 30.0f);
    AddMetric(scenario, "max_froude", result.maxFroude, "Fn", ">0.80", result.maxFroude > 0.80f);
    AddMetric(scenario, "max_slamming_to_weight", result.maxSlammingToWeight, "ratio", "0.05..10", result.maxSlammingToWeight > 0.05f && result.maxSlammingToWeight < 10.0f);
    AddMetric(scenario, "min_slamming_deadrise_factor", result.minSlammingDeadriseFactor, "ratio", "info", true);
    AddMetric(scenario, "max_added_mass_to_weight", result.maxAddedMassToWeight, "ratio", "0.02..2.5", result.maxAddedMassToWeight > 0.02f && result.maxAddedMassToWeight < 2.5f);
    AddMetric(scenario, "max_wave_slope_drag_to_weight", result.maxWaveSlopeResistanceToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_following_surf_to_weight", result.maxFollowingSeaSurfToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_keel_lateral_to_weight", result.maxKeelLateralToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_submerged_aeration", result.maxSubmergedAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_aeration", result.maxPlaningAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_ventilation", result.maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", result.maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "max_planing_pitch_damp_to_weight", result.maxPlaningPitchDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", result.maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_propeller_aeration", result.maxPropellerAeration, "ratio", "info", true);
    AddMetric(scenario, "max_trim_tab_aeration", result.maxTrimTabAeration, "ratio", "info", true);
    AddMetric(scenario, "max_control_surface_aeration", result.maxControlSurfaceAeration, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_to_weight", result.maxBowImpactToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_engage", result.maxBowImpactEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_to_weight", result.maxBowFlareToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_immersion", result.maxBowFlareImmersion, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_to_weight", result.maxBowSteeringToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_engage", result.maxBowSteeringEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_vertical_speed", result.maxAbsVerticalSpeed, "m/s", "<12", result.maxAbsVerticalSpeed < 12.0f);
    AddMetric(scenario, "max_roll", result.maxRoll, "deg", "<55", result.maxRoll < 55.0f);
    AddMetric(scenario, "max_pitch", result.maxPitch, "deg", "<40", result.maxPitch < 40.0f);
    AddRideHarshnessMetrics(
        scenario,
        result.rideHarshness,
        6.0f,
        1.40f,
        160.0f,
        160.0f,
        "<6.0",
        "<1.40",
        "<160",
        "<160");
    AddWaveSampleBudgetMetrics(scenario, result);
    AddForceCapMetrics(scenario, result.forceCaps);
    AddMetric(scenario, "finite_state", result.finite ? 1.0f : 0.0f, "bool", "1", result.finite);
    return scenario;
}

Scenario RunRoughWaveOffshore47() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
#if defined(BOATPHYSICS_ASSET_ROOT)
    const HullMesh roughHull = LoadHullMeshFromObj(
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" / "meshy_model" / "boat_physics_hull.obj");
    const HullMesh* roughHullOverride = &roughHull;
#else
    const HullMesh* roughHullOverride = nullptr;
#endif
    const WaveRideResult result = RunWaveRide(
        preset,
        MakeRoughSeaPreset(47),
        0.82f,
        0.20f,
        22.0f,
        false,
        roughHullOverride);

    Scenario scenario{"rough_wave_offshore47"};
    AddMetric(scenario, "final_speed", result.finalSpeed, "m/s", "8..55", result.finalSpeed > 8.0f && result.finalSpeed < 55.0f);
    AddMetric(scenario, "max_froude", result.maxFroude, "Fn", ">0.85", result.maxFroude > 0.85f);
    AddMetric(scenario, "max_slamming_to_weight", result.maxSlammingToWeight, "ratio", "0.02..8", result.maxSlammingToWeight > 0.02f && result.maxSlammingToWeight < 8.0f);
    AddMetric(scenario, "min_slamming_deadrise_factor", result.minSlammingDeadriseFactor, "ratio", "info", true);
    AddMetric(scenario, "max_added_mass_to_weight", result.maxAddedMassToWeight, "ratio", "0.02..2.5", result.maxAddedMassToWeight > 0.02f && result.maxAddedMassToWeight < 2.5f);
    AddMetric(
        scenario,
        "max_sectional_reentry_to_weight",
        result.maxSectionalReentryToWeight,
        "ratio",
        "0.1..<95% ceiling",
        result.maxSectionalReentryToWeight > 0.1f &&
            result.maxSectionalReentryToWeight <
                preset.hydroParams.sectionalReentryMaxToWeight * 0.95f);
    AddMetric(scenario, "max_wave_slope_drag_to_weight", result.maxWaveSlopeResistanceToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_following_surf_to_weight", result.maxFollowingSeaSurfToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_keel_lateral_to_weight", result.maxKeelLateralToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_submerged_aeration", result.maxSubmergedAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_aeration", result.maxPlaningAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_ventilation", result.maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", result.maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "max_planing_pitch_damp_to_weight", result.maxPlaningPitchDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", result.maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_propeller_aeration", result.maxPropellerAeration, "ratio", "info", true);
    AddMetric(scenario, "max_trim_tab_aeration", result.maxTrimTabAeration, "ratio", "info", true);
    AddMetric(scenario, "max_control_surface_aeration", result.maxControlSurfaceAeration, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_to_weight", result.maxBowImpactToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_engage", result.maxBowImpactEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_to_weight", result.maxBowFlareToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_immersion", result.maxBowFlareImmersion, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_to_weight", result.maxBowSteeringToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_engage", result.maxBowSteeringEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_vertical_speed", result.maxAbsVerticalSpeed, "m/s", "<10", result.maxAbsVerticalSpeed < 10.0f);
    AddMetric(scenario, "max_roll", result.maxRoll, "deg", "<45", result.maxRoll < 45.0f);
    AddMetric(scenario, "max_pitch", result.maxPitch, "deg", "<35", result.maxPitch < 35.0f);
    // The visual-matched hull and unclipped finite-bandwidth Wagner impulse
    // replace the softer procedural-hull baseline. Keep a strict but slightly
    // wider rough-sea envelope; Apache-reference penetration/contact gates
    // remain the authoritative offshore ride-height check.
    AddRideHarshnessMetrics(
        scenario,
        result.rideHarshness,
        10.0f,
        1.30f,
        120.0f,
        120.0f,
        "<10.0",
        "<1.30",
        "<120",
        "<120");
    AddWaveSampleBudgetMetrics(scenario, result);
    AddForceCapMetrics(scenario, result.forceCaps);
    AddMetric(scenario, "finite_state", result.finite ? 1.0f : 0.0f, "bool", "1", result.finite);
    return scenario;
}

Scenario RunApacheReferenceRide() {
    const BoatPreset preset = MakeOffshore47DeepVPreset();
#if defined(BOATPHYSICS_ASSET_ROOT)
    const HullMesh apacheHull = LoadHullMeshFromObj(
        std::filesystem::path(BOATPHYSICS_ASSET_ROOT) /
        "boats" / "meshy_model" / "boat_physics_hull.obj");
    const HullMesh* apacheHullOverride = &apacheHull;
#else
    const HullMesh* apacheHullOverride = nullptr;
#endif
    const WaveRideResult result = RunWaveRide(
        preset,
        MakeApacheReferenceSeaPreset(Vec3(0.12f, 0.0f, 1.0f), 4141u),
        0.92f,
        0.24f,
        30.0f,
        true,
        apacheHullOverride);
    const float length = preset.hullDimensions.length;

    Scenario scenario{"apache_reference_ride"};
    AddMetric(scenario, "final_speed", result.finalSpeed, "m/s", "18..55", result.finalSpeed > 18.0f && result.finalSpeed < 55.0f);
    AddMetric(scenario, "touchdown_count", static_cast<float>(result.touchdownCount), "count", ">=2", result.touchdownCount >= 2);
    AddMetric(scenario, "total_airborne_time", result.totalAirborneTime, "s", ">0.08", result.totalAirborneTime > 0.08f);
    AddMetric(scenario, "max_airborne_duration", result.maxAirborneDuration, "s", "0.02..1.5", result.maxAirborneDuration > 0.02f && result.maxAirborneDuration < 1.5f);
    AddMetric(scenario, "avg_airborne_duration", result.averageAirborneDuration, "s", "0.01..0.9", result.averageAirborneDuration > 0.01f && result.averageAirborneDuration < 0.9f);
    AddMetric(scenario, "max_touchdown_normal_speed", result.maxTouchdownNormalSpeed, "m/s", "0.25..12", result.maxTouchdownNormalSpeed > 0.25f && result.maxTouchdownNormalSpeed < 12.0f);
    AddMetric(scenario, "avg_touchdown_normal_speed", result.averageTouchdownNormalSpeed, "m/s", "0.10..6", result.averageTouchdownNormalSpeed > 0.10f && result.averageTouchdownNormalSpeed < 6.0f);
    AddMetric(scenario, "avg_touchdown_from_transom", result.averageTouchdownContactFromTransom, "fraction", "0.05..0.72", result.averageTouchdownContactFromTransom > 0.05f && result.averageTouchdownContactFromTransom < 0.72f);
    AddMetric(scenario, "max_touchdown_impulse", result.maxTouchdownImpulseToWeightSecond, "W*s/W", "0.01..8", result.maxTouchdownImpulseToWeightSecond > 0.01f && result.maxTouchdownImpulseToWeightSecond < 8.0f);
    AddMetric(scenario, "max_touchdown_speed_loss", result.maxTouchdownSpeedLoss, "m/s", "0.01..12", result.maxTouchdownSpeedLoss > 0.01f && result.maxTouchdownSpeedLoss < 12.0f);
    AddMetric(scenario, "max_prop_hookup_delay", result.maxPropellerHookupDelay, "s", "0.02..1.2", result.maxPropellerHookupDelay > 0.02f && result.maxPropellerHookupDelay < 1.2f);
    AddMetric(scenario, "min_contact_duty", result.minimumHighSpeedContactDutyCycle, "ratio", "0.05..0.98", result.minimumHighSpeedContactDutyCycle > 0.05f && result.minimumHighSpeedContactDutyCycle < 0.98f);
    AddMetric(scenario, "max_sectional_reentry_to_weight", result.maxSectionalReentryToWeight, "ratio", "1.0..12", result.maxSectionalReentryToWeight > 1.0f && result.maxSectionalReentryToWeight < 12.0f);
    AddMetric(scenario, "max_impact_aeration_energy", result.maxImpactAerationEnergyRatio, "ratio", ">0.01", result.maxImpactAerationEnergyRatio > 0.01f);
    AddMetric(scenario, "max_loaded_cp_lag", result.maxLoadedPlaningCpLag, "m", "<0.45L", result.maxLoadedPlaningCpLag < length * 0.45f);
    AddMetric(scenario, "max_submerged_aeration", result.maxSubmergedAeration, "ratio", ">0.005", result.maxSubmergedAeration > 0.005f);
    AddMetric(scenario, "max_planing_aeration", result.maxPlaningAeration, "ratio", ">0.005", result.maxPlaningAeration > 0.005f);
    AddMetric(scenario, "max_propeller_aeration", result.maxPropellerAeration, "ratio", ">0.002", result.maxPropellerAeration > 0.002f);
    AddMetric(scenario, "max_trim_tab_aeration", result.maxTrimTabAeration, "ratio", ">0.001", result.maxTrimTabAeration > 0.001f);
    AddMetric(scenario, "max_control_surface_aeration", result.maxControlSurfaceAeration, "ratio", ">0.001", result.maxControlSurfaceAeration > 0.001f);
    AddMetric(scenario, "max_throttleman_intervention", result.maxThrottlemanIntervention, "throttle", "0.05..0.65", result.maxThrottlemanIntervention > 0.05f && result.maxThrottlemanIntervention < 0.65f);
    AddMetric(scenario, "max_aft_keel_depth", result.maxAftKeelDepth, "m", "<0.65", result.maxAftKeelDepth < 0.65f);
    AddMetric(scenario, "max_mid_keel_depth", result.maxMidKeelDepth, "m", "<0.55", result.maxMidKeelDepth < 0.55f);
    AddMetric(scenario, "max_fore_keel_depth", result.maxForeKeelDepth, "m", "<0.45", result.maxForeKeelDepth < 0.45f);
    // A steep moving crest may wash briefly above one chine. Reject a deeply
    // buried hull and, more importantly, sustained chine/full-hull contact;
    // do not misclassify a short splash sheet as soft-water penetration.
    AddMetric(scenario, "min_port_chine_clearance", result.minimumPortChineClearance, "m", ">-0.50 transient", result.minimumPortChineClearance > -0.50f);
    AddMetric(scenario, "min_starboard_chine_clearance", result.minimumStarboardChineClearance, "m", ">-0.50 transient", result.minimumStarboardChineClearance > -0.50f);
    AddMetric(scenario, "max_hull_side_immersion", result.maxHullSideImmersion, "m", "<0.50 transient", result.maxHullSideImmersion < 0.50f);
    AddMetric(scenario, "max_spray_root_beam", result.maxSprayRootWettedBeam, "m", "0.05..beam", result.maxSprayRootWettedBeam > 0.05f && result.maxSprayRootWettedBeam <= preset.hullDimensions.beam + 0.05f);
    AddMetric(scenario, "max_spray_root_length", result.maxSprayRootWettedLength, "m", "0.2..L", result.maxSprayRootWettedLength > 0.2f && result.maxSprayRootWettedLength <= length + 0.05f);
    AddMetric(scenario, "max_spray_root_area", result.maxSprayRootProjectedArea, "m^2", ">0.05", result.maxSprayRootProjectedArea > 0.05f);
    AddMetric(scenario, "max_dynamic_pressure", result.maxPlaningDynamicPressure, "Pa", ">4e5", result.maxPlaningDynamicPressure > 400000.0f);
    AddMetric(scenario, "max_pressure_coefficient", result.maxPlaningPressureCoefficient, "Cl", "0.005..1.5", result.maxPlaningPressureCoefficient > 0.005f && result.maxPlaningPressureCoefficient < 1.5f);
    AddMetric(scenario, "max_sectional_added_mass", result.maxSectionalAddedMass, "kg", ">20", result.maxSectionalAddedMass > 20.0f);
    AddMetric(scenario, "max_penetration_before_peak", result.maxTouchdownPenetrationBeforePeak, "m", "<0.45", result.maxTouchdownPenetrationBeforePeak < 0.45f);
    AddMetric(scenario, "max_touchdown_peak_force", result.maxTouchdownPeakForceToWeight, "ratio", "1..14", result.maxTouchdownPeakForceToWeight > 1.0f && result.maxTouchdownPeakForceToWeight < 14.0f);
    AddMetric(scenario, "moving_wave_momentum_closure", result.minimumMomentumClosureRatio, "ratio", "info; gated in controlled reentry", true);
    AddMetric(scenario, "max_full_hull_contact_time", result.maxFullHullContactDuration, "s", "<0.18", result.maxFullHullContactDuration < 0.18f);
    AddMetric(scenario, "max_chine_submerged_time", result.maxChineSubmergedDuration, "s", "<0.12", result.maxChineSubmergedDuration < 0.12f);
    AddMetric(scenario, "visual_physics_waterline_error", preset.hydroParams.visualPhysicsWaterlineError, "m", "<=0.05", preset.hydroParams.visualPhysicsWaterlineError <= 0.05f);
    AddMetric(scenario, "max_pitch", result.maxPitch, "deg", "4..35", result.maxPitch > 4.0f && result.maxPitch < 35.0f);
    AddMetric(scenario, "max_vertical_speed", result.maxAbsVerticalSpeed, "m/s", "0.5..10", result.maxAbsVerticalSpeed > 0.5f && result.maxAbsVerticalSpeed < 10.0f);
    AddForceCapMetrics(scenario, result.forceCaps);
    AddMetric(scenario, "finite_state", result.finite ? 1.0f : 0.0f, "bool", "1", result.finite);
    return scenario;
}

Scenario RunLongSwellResponse() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();

    WindSeaPreset sea;
    sea.windSpeed = 7.0f;
    sea.windDirection = Vec3(0.15f, 0.0f, 1.0f);
    sea.significantWaveHeight = 0.25f;
    sea.componentCount = 8;
    sea.shortWaveFraction = 0.15f;
    sea.seed = 91;
    sea.crestSharpness = 0.22f;
    sea.swellHeight = 0.70f;
    sea.swellWavelength = 72.0f;
    sea.swellDirection = Vec3(0.60f, 0.0f, 1.0f);
    sea.swellComponentCount = 4;
    sea.swellDirectionalSpreadDegrees = 6.0f;
    sea.swellSteepness = 0.48f;
    sea.swellCrestSharpness = 0.16f;

    const WaveRideResult result = RunWaveRide(preset, sea, 0.82f, 0.08f, 22.0f);

    Scenario scenario{"long_swell_response"};
    AddMetric(scenario, "final_speed", result.finalSpeed, "m/s", "6..32", result.finalSpeed > 6.0f && result.finalSpeed < 32.0f);
    AddMetric(scenario, "max_froude", result.maxFroude, "Fn", ">0.90", result.maxFroude > 0.90f);
    AddMetric(scenario, "max_pitch", result.maxPitch, "deg", "2..35", result.maxPitch > 2.0f && result.maxPitch < 35.0f);
    AddMetric(scenario, "max_roll", result.maxRoll, "deg", "0.5..35", result.maxRoll > 0.5f && result.maxRoll < 35.0f);
    AddMetric(scenario, "max_vertical_speed", result.maxAbsVerticalSpeed, "m/s", "0.5..10", result.maxAbsVerticalSpeed > 0.5f && result.maxAbsVerticalSpeed < 10.0f);
    AddMetric(scenario, "max_wave_slope_drag_to_weight", result.maxWaveSlopeResistanceToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_following_surf_to_weight", result.maxFollowingSeaSurfToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_keel_lateral_to_weight", result.maxKeelLateralToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", result.maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", result.maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddRideHarshnessMetrics(
        scenario,
        result.rideHarshness,
        4.0f,
        1.00f,
        110.0f,
        110.0f,
        "<4.0",
        "<1.00",
        "<110",
        "<110");
    AddWaveSampleBudgetMetrics(scenario, result);
    AddForceCapMetrics(scenario, result.forceCaps);
    AddMetric(scenario, "finite_state", result.finite ? 1.0f : 0.0f, "bool", "1", result.finite);
    return scenario;
}

Scenario RunDirectionalSeaResponse() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    const WaveRideResult head = RunWaveRide(
        preset,
        MakeDirectionalSeaPreset(Vec3(0.0f, 0.0f, -1.0f), 51),
        0.78f,
        0.08f,
        18.0f);
    const WaveRideResult beam = RunWaveRide(
        preset,
        MakeDirectionalSeaPreset(Vec3(1.0f, 0.0f, 0.0f), 61),
        0.78f,
        0.08f,
        18.0f);
    const WaveRideResult following = RunWaveRide(
        preset,
        MakeDirectionalSeaPreset(Vec3(0.0f, 0.0f, 1.0f), 71),
        0.78f,
        0.08f,
        18.0f);

    const float speedSpread =
        std::max({head.finalSpeed, beam.finalSpeed, following.finalSpeed}) -
        std::min({head.finalSpeed, beam.finalSpeed, following.finalSpeed});
    const float pitchSpread =
        std::max({head.maxPitch, beam.maxPitch, following.maxPitch}) -
        std::min({head.maxPitch, beam.maxPitch, following.maxPitch});
    const bool finite = head.finite && beam.finite && following.finite;

    Scenario scenario{"directional_sea_response"};
    AddMetric(scenario, "head_final_speed", head.finalSpeed, "m/s", "5..30", head.finalSpeed > 5.0f && head.finalSpeed < 30.0f);
    AddMetric(scenario, "beam_final_speed", beam.finalSpeed, "m/s", "5..30", beam.finalSpeed > 5.0f && beam.finalSpeed < 30.0f);
    AddMetric(scenario, "following_final_speed", following.finalSpeed, "m/s", "5..30", following.finalSpeed > 5.0f && following.finalSpeed < 30.0f);
    AddMetric(scenario, "head_vs_beam_speed", head.finalSpeed - beam.finalSpeed, "m/s", "<0", head.finalSpeed < beam.finalSpeed);
    AddMetric(scenario, "head_slam_to_weight", head.maxSlammingToWeight, "ratio", ">0.05", head.maxSlammingToWeight > 0.05f);
    AddMetric(
        scenario,
        "min_slamming_deadrise_factor",
        std::min({head.minSlammingDeadriseFactor, beam.minSlammingDeadriseFactor, following.minSlammingDeadriseFactor}),
        "ratio",
        "info",
        true);
    AddMetric(scenario, "beam_roll", beam.maxRoll, "deg", ">head*0.7", beam.maxRoll > head.maxRoll * 0.70f);
    AddMetric(scenario, "pitch_spread", pitchSpread, "deg", ">2", pitchSpread > 2.0f);
    AddMetric(scenario, "speed_spread", speedSpread, "m/s", ">0.4", speedSpread > 0.40f);
    AddMetric(
        scenario,
        "max_wave_slope_drag_to_weight",
        std::max({head.maxWaveSlopeResistanceToWeight, beam.maxWaveSlopeResistanceToWeight, following.maxWaveSlopeResistanceToWeight}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_following_surf_to_weight",
        std::max({head.maxFollowingSeaSurfToWeight, beam.maxFollowingSeaSurfToWeight, following.maxFollowingSeaSurfToWeight}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_keel_lateral_to_weight",
        std::max({head.maxKeelLateralToWeight, beam.maxKeelLateralToWeight, following.maxKeelLateralToWeight}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_submerged_aeration",
        std::max({head.maxSubmergedAeration, beam.maxSubmergedAeration, following.maxSubmergedAeration}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_planing_aeration",
        std::max({head.maxPlaningAeration, beam.maxPlaningAeration, following.maxPlaningAeration}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_planing_ventilation",
        std::max({head.maxPlaningVentilation, beam.maxPlaningVentilation, following.maxPlaningVentilation}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_planing_cp_lag",
        std::max({head.maxPlaningCpLag, beam.maxPlaningCpLag, following.maxPlaningCpLag}),
        "m",
        "info",
        true);
    AddMetric(
        scenario,
        "max_planing_pitch_damp_to_weight",
        std::max({
            head.maxPlaningPitchDampingToWeight,
            beam.maxPlaningPitchDampingToWeight,
            following.maxPlaningPitchDampingToWeight}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_planing_roll_damp_to_weight",
        std::max({
            head.maxPlaningRollDampingToWeight,
            beam.maxPlaningRollDampingToWeight,
            following.maxPlaningRollDampingToWeight}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_propeller_aeration",
        std::max({head.maxPropellerAeration, beam.maxPropellerAeration, following.maxPropellerAeration}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_trim_tab_aeration",
        std::max({head.maxTrimTabAeration, beam.maxTrimTabAeration, following.maxTrimTabAeration}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_control_surface_aeration",
        std::max({
            head.maxControlSurfaceAeration,
            beam.maxControlSurfaceAeration,
            following.maxControlSurfaceAeration}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_bow_impact_to_weight",
        std::max({head.maxBowImpactToWeight, beam.maxBowImpactToWeight, following.maxBowImpactToWeight}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_bow_impact_engage",
        std::max({head.maxBowImpactEngagement, beam.maxBowImpactEngagement, following.maxBowImpactEngagement}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_bow_flare_to_weight",
        std::max({head.maxBowFlareToWeight, beam.maxBowFlareToWeight, following.maxBowFlareToWeight}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_bow_flare_immersion",
        std::max({head.maxBowFlareImmersion, beam.maxBowFlareImmersion, following.maxBowFlareImmersion}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_bow_steering_to_weight",
        std::max({head.maxBowSteeringToWeight, beam.maxBowSteeringToWeight, following.maxBowSteeringToWeight}),
        "ratio",
        "info",
        true);
    AddMetric(
        scenario,
        "max_bow_steering_engage",
        std::max({head.maxBowSteeringEngagement, beam.maxBowSteeringEngagement, following.maxBowSteeringEngagement}),
        "ratio",
        "info",
        true);
    AddMetric(scenario, "max_vertical_speed", std::max({head.maxAbsVerticalSpeed, beam.maxAbsVerticalSpeed, following.maxAbsVerticalSpeed}), "m/s", "<12", std::max({head.maxAbsVerticalSpeed, beam.maxAbsVerticalSpeed, following.maxAbsVerticalSpeed}) < 12.0f);
    RideHarshnessPeaks rideHarshness;
    rideHarshness.maxVerticalLoadDeltaG =
        std::max({head.rideHarshness.maxVerticalLoadDeltaG, beam.rideHarshness.maxVerticalLoadDeltaG, following.rideHarshness.maxVerticalLoadDeltaG});
    rideHarshness.rmsVerticalLoadDeltaG =
        std::max({head.rideHarshness.rmsVerticalLoadDeltaG, beam.rideHarshness.rmsVerticalLoadDeltaG, following.rideHarshness.rmsVerticalLoadDeltaG});
    rideHarshness.maxPitchRateDegreesPerSecond = std::max({
        head.rideHarshness.maxPitchRateDegreesPerSecond,
        beam.rideHarshness.maxPitchRateDegreesPerSecond,
        following.rideHarshness.maxPitchRateDegreesPerSecond});
    rideHarshness.maxRollRateDegreesPerSecond = std::max({
        head.rideHarshness.maxRollRateDegreesPerSecond,
        beam.rideHarshness.maxRollRateDegreesPerSecond,
        following.rideHarshness.maxRollRateDegreesPerSecond});
    AddRideHarshnessMetrics(
        scenario,
        rideHarshness,
        6.0f,
        1.40f,
        160.0f,
        160.0f,
        "<6.0",
        "<1.40",
        "<160",
        "<160");
    const float maxWaterSamplesPerTick =
        std::max({head.maxWaterSamplesPerTick, beam.maxWaterSamplesPerTick, following.maxWaterSamplesPerTick});
    const float maxWaveEvaluationsPerTick =
        std::max({head.maxWaveEvaluationsPerTick, beam.maxWaveEvaluationsPerTick, following.maxWaveEvaluationsPerTick});
    AddMetric(scenario, "max_water_samples_per_tick", maxWaterSamplesPerTick, "count", "<900", maxWaterSamplesPerTick < kWaterSampleBudgetPerTick);
    AddMetric(scenario, "max_wave_evals_per_tick", maxWaveEvaluationsPerTick, "count", "<35000", maxWaveEvaluationsPerTick < kWaveEvaluationBudgetPerTick);
    ForceCapPeaks forceCaps;
    forceCaps.maxHitsPerTick =
        std::max({head.forceCaps.maxHitsPerTick, beam.forceCaps.maxHitsPerTick, following.forceCaps.maxHitsPerTick});
    forceCaps.maxLostMagnitude =
        std::max({head.forceCaps.maxLostMagnitude, beam.forceCaps.maxLostMagnitude, following.forceCaps.maxLostMagnitude});
    forceCaps.maxRatio =
        std::max({head.forceCaps.maxRatio, beam.forceCaps.maxRatio, following.forceCaps.maxRatio});
    AddForceCapMetrics(scenario, forceCaps);
    AddMetric(scenario, "finite_state", finite ? 1.0f : 0.0f, "bool", "1", finite);
    return scenario;
}

Scenario RunQuarteringFollowingSeaResponse() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();
    const WaveRideResult result = RunWaveRide(
        preset,
        MakeDirectionalSeaPreset(Vec3(0.60f, 0.0f, 1.0f), 81),
        0.78f,
        0.08f,
        20.0f);

    Scenario scenario{"quartering_following_sea"};
    AddMetric(scenario, "final_speed", result.finalSpeed, "m/s", "5..30", result.finalSpeed > 5.0f && result.finalSpeed < 30.0f);
    AddMetric(scenario, "max_yaw_rate", result.maxYawRate, "rad/s", "0.02..1.20", result.maxYawRate > 0.02f && result.maxYawRate < 1.20f);
    AddMetric(scenario, "max_abs_slip_angle", result.maxAbsSlipAngle, "deg", "0.5..28", result.maxAbsSlipAngle > 0.5f && result.maxAbsSlipAngle < 28.0f);
    AddMetric(scenario, "heading_change", result.finalHeadingChange, "deg", "0.5..45", result.finalHeadingChange > 0.5f && result.finalHeadingChange < 45.0f);
    AddMetric(scenario, "max_wave_slope_drag_to_weight", result.maxWaveSlopeResistanceToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_following_surf_to_weight", result.maxFollowingSeaSurfToWeight, "ratio", ">0.002", result.maxFollowingSeaSurfToWeight > 0.002f);
    AddMetric(scenario, "max_keel_lateral_to_weight", result.maxKeelLateralToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_submerged_aeration", result.maxSubmergedAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_aeration", result.maxPlaningAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_ventilation", result.maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", result.maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "max_planing_pitch_damp_to_weight", result.maxPlaningPitchDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", result.maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_propeller_aeration", result.maxPropellerAeration, "ratio", "info", true);
    AddMetric(scenario, "max_trim_tab_aeration", result.maxTrimTabAeration, "ratio", "info", true);
    AddMetric(scenario, "max_control_surface_aeration", result.maxControlSurfaceAeration, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_to_weight", result.maxBowImpactToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_engage", result.maxBowImpactEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_to_weight", result.maxBowFlareToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_immersion", result.maxBowFlareImmersion, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_to_weight", result.maxBowSteeringToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_engage", result.maxBowSteeringEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_roll", result.maxRoll, "deg", "<45", result.maxRoll < 45.0f);
    AddMetric(scenario, "max_pitch", result.maxPitch, "deg", "<40", result.maxPitch < 40.0f);
    AddRideHarshnessMetrics(
        scenario,
        result.rideHarshness,
        4.0f,
        1.20f,
        140.0f,
        140.0f,
        "<4.0",
        "<1.20",
        "<140",
        "<140");
    AddWaveSampleBudgetMetrics(scenario, result);
    AddForceCapMetrics(scenario, result.forceCaps);
    AddMetric(scenario, "finite_state", result.finite ? 1.0f : 0.0f, "bool", "1", result.finite);
    return scenario;
}

Scenario RunRoughWaveDisplacementBoat() {
    const BoatPreset preset = MakeReferenceDisplacementBoatPreset();
    const WaveRideResult result = RunWaveRide(preset, MakeRoughSeaPreset(41), 0.85f, 0.0f, 18.0f);

    Scenario scenario{"rough_wave_displacement"};
    AddMetric(scenario, "final_speed", result.finalSpeed, "m/s", "1.5..10", result.finalSpeed > 1.5f && result.finalSpeed < 10.0f);
    AddMetric(scenario, "max_froude", result.maxFroude, "Fn", "<planingFull", result.maxFroude < preset.hydroParams.planingFullFroude);
    AddMetric(scenario, "max_slamming_to_weight", result.maxSlammingToWeight, "ratio", "0.01..8", result.maxSlammingToWeight > 0.01f && result.maxSlammingToWeight < 8.0f);
    AddMetric(scenario, "min_slamming_deadrise_factor", result.minSlammingDeadriseFactor, "ratio", "info", true);
    AddMetric(scenario, "max_added_mass_to_weight", result.maxAddedMassToWeight, "ratio", "0.01..2.5", result.maxAddedMassToWeight > 0.01f && result.maxAddedMassToWeight < 2.5f);
    AddMetric(scenario, "max_wave_slope_drag_to_weight", result.maxWaveSlopeResistanceToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_following_surf_to_weight", result.maxFollowingSeaSurfToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_keel_lateral_to_weight", result.maxKeelLateralToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_submerged_aeration", result.maxSubmergedAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_aeration", result.maxPlaningAeration, "ratio", "info", true);
    AddMetric(scenario, "max_planing_ventilation", result.maxPlaningVentilation, "ratio", "info", true);
    AddMetric(scenario, "max_planing_cp_lag", result.maxPlaningCpLag, "m", "info", true);
    AddMetric(scenario, "max_planing_pitch_damp_to_weight", result.maxPlaningPitchDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_planing_roll_damp_to_weight", result.maxPlaningRollDampingToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_propeller_aeration", result.maxPropellerAeration, "ratio", "info", true);
    AddMetric(scenario, "max_trim_tab_aeration", result.maxTrimTabAeration, "ratio", "info", true);
    AddMetric(scenario, "max_control_surface_aeration", result.maxControlSurfaceAeration, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_to_weight", result.maxBowImpactToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_impact_engage", result.maxBowImpactEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_to_weight", result.maxBowFlareToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_flare_immersion", result.maxBowFlareImmersion, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_to_weight", result.maxBowSteeringToWeight, "ratio", "info", true);
    AddMetric(scenario, "max_bow_steering_engage", result.maxBowSteeringEngagement, "ratio", "info", true);
    AddMetric(scenario, "max_vertical_speed", result.maxAbsVerticalSpeed, "m/s", "<10", result.maxAbsVerticalSpeed < 10.0f);
    AddMetric(scenario, "max_roll", result.maxRoll, "deg", "<55", result.maxRoll < 55.0f);
    AddMetric(scenario, "max_pitch", result.maxPitch, "deg", "<40", result.maxPitch < 40.0f);
    AddRideHarshnessMetrics(
        scenario,
        result.rideHarshness,
        1.50f,
        0.50f,
        60.0f,
        60.0f,
        "<1.50",
        "<0.50",
        "<60",
        "<60");
    AddWaveSampleBudgetMetrics(scenario, result);
    AddForceCapMetrics(scenario, result.forceCaps);
    AddMetric(scenario, "finite_state", result.finite ? 1.0f : 0.0f, "bool", "1", result.finite);
    return scenario;
}

void PrintScenario(const Scenario& scenario) {
    std::cout << (scenario.pass ? "[PASS] " : "[FAIL] ") << scenario.name << '\n';
    for (const Metric& metric : scenario.metrics) {
        std::cout << "  " << std::left << std::setw(30) << metric.name
                  << std::right << std::setw(10) << std::fixed << std::setprecision(3) << metric.value
                  << ' ' << std::setw(7) << std::left << metric.unit
                  << " target " << std::setw(14) << metric.target
                  << (metric.pass ? " ok" : " FAIL") << '\n';
    }
}

} // namespace

int main() {
    const std::vector<Scenario> scenarios = {
        RunStaticFloat(),
        RunDisplacementMotorboat(),
        RunDropRecovery(),
        RunAcceleration(),
        RunOffshore47Acceleration(),
        RunOffshore47FlatWaterStability(),
        RunOffshore47PressurePatchContraction(),
        RunOffshore47ControlledReentryMatrix(),
        RunOffshore47CustomOceanCalmSkating(),
        RunOffshore47SternReentry(),
        RunPorpoisingStability(),
        RunCoastDown(),
        RunEnvironmentWindCurrentResponse(),
        RunTrimResponse(),
        RunTrimTabResponse(),
        RunTurnResponse(),
        RunTurnReleaseRecovery(),
        RunForwardDockingResponse(),
        RunReverseDockingResponse(),
        RunBeamCurrentDockingDrift(),
        RunWakeCrossingResponse(),
        RunModerateWaveRide(),
        RunRoughWaveSpeedboat(),
        RunRoughWaveOffshore47(),
        RunApacheReferenceRide(),
        RunLongSwellResponse(),
        RunDirectionalSeaResponse(),
        RunQuarteringFollowingSeaResponse(),
        RunRoughWaveDisplacementBoat(),
    };

    bool allPass = true;
    std::cout << "Boat handling benchmark\n";
    for (const Scenario& scenario : scenarios) {
        PrintScenario(scenario);
        allPass = allPass && scenario.pass;
    }

    std::cout << (allPass ? "overall=PASS\n" : "overall=FAIL\n");
    return allPass ? 0 : 1;
}
