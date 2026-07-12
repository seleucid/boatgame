#include "BoatPhysics/BoatHydroController.h"
#include "BoatPhysics/BoatHullFactory.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace BoatPhysics {
namespace {

constexpr float kTinyArea = 1.0e-6f;
constexpr float kTinySpeed = 1.0e-4f;

struct ClipVertex {
    Vec3 p = Vec3::Zero();
    float depth = 0.0f; // positive means under the water surface
};

struct SubmergedTriangle {
    Vec3 a = Vec3::Zero();
    Vec3 b = Vec3::Zero();
    Vec3 c = Vec3::Zero();
    float depthA = 0.0f;
    float depthB = 0.0f;
    float depthC = 0.0f;
};

struct PlaningAccumulator {
    float area = 0.0f;
    float projectedArea = 0.0f;
    float aftArea = 0.0f;
    float aftProjectedArea = 0.0f;
    float midProjectedArea = 0.0f;
    float foreProjectedArea = 0.0f;
    float minLocalX = std::numeric_limits<float>::max();
    float maxLocalX = -std::numeric_limits<float>::max();
    float minLocalZ = std::numeric_limits<float>::max();
    float maxLocalZ = -std::numeric_limits<float>::max();
    Vec3 weightedLocalCentroid = Vec3::Zero();
    Vec3 aftWeightedLocalCentroid = Vec3::Zero();
    Vec3 weightedWorldNormal = Vec3::Zero();
    Vec3 weightedWaterNormal = Vec3::Zero();
    Vec3 aftWeightedWaterNormal = Vec3::Zero();
    Vec3 weightedWaterVelocity = Vec3::Zero();
    float weightedAeration = 0.0f;
    float existingDynamicLiftUp = 0.0f;
};

struct AddedMassAccumulator {
    float area = 0.0f;
    float mass = 0.0f;
    float weightedNormalVelocity = 0.0f;
    Vec3 weightedCentroid = Vec3::Zero();
    Vec3 weightedWaterNormal = Vec3::Zero();
};

struct SlammingCandidate {
    Vec3 force = Vec3::Zero();
    Vec3 point = Vec3::Zero();
    float deadriseFactor = 1.0f;
};

struct PropWashJet {
    Vec3 propellerPositionWorld = Vec3::Zero();
    Vec3 jetDirectionWorld = Vec3::Forward();
    Vec3 relativeFlowVelocityWorld = Vec3::Zero();
    float radius = 0.0f;
    float length = 0.0f;
};

struct PropWashState {
    std::array<PropWashJet, 2> jets{};
    int count = 0;
};

struct WaveFootprintEstimate {
    WaterSample centerSample{};
    float bowHeight = 0.0f;
    float sternHeight = 0.0f;
    float starboardHeight = 0.0f;
    float portHeight = 0.0f;
    float forwardSlope = 0.0f;
    float lateralSlope = 0.0f;
};

struct SectionalEntryCandidate {
    Vec3 forceDirection = Vec3::Up();
    Vec3 applicationPoint = Vec3::Zero();
    float rawMagnitude = 0.0f;
    float addedMass = 0.0f;
};

struct SprayRootAccumulator {
    float surfaceArea = 0.0f;
    float projectedArea = 0.0f;
    float aftProjectedArea = 0.0f;
    float midProjectedArea = 0.0f;
    float foreProjectedArea = 0.0f;
    float minLocalX = std::numeric_limits<float>::max();
    float maxLocalX = -std::numeric_limits<float>::max();
    float minLocalZ = std::numeric_limits<float>::max();
    float maxLocalZ = -std::numeric_limits<float>::max();
    float maxWettedBeam = 0.0f;
    float wettedLength = 0.0f;
    Vec3 weightedLocalCentroid = Vec3::Zero();
    Vec3 weightedWorldNormal = Vec3::Zero();
    Vec3 weightedWaterNormal = Vec3::Zero();
    Vec3 weightedWaterVelocity = Vec3::Zero();
    Vec3 aftWeightedLocalCentroid = Vec3::Zero();
    Vec3 aftWeightedWaterNormal = Vec3::Zero();
    float weightedAeration = 0.0f;
};

class ImpactAeratedWaterSurface final : public IWaterSurface {
public:
    ImpactAeratedWaterSurface(
        const IWaterSurface& base,
        const Vec3& center,
        float radius,
        float intensity,
        float depthScale)
        : base_(base),
          center_(center),
          radius_(std::max(radius, 0.01f)),
          intensity_(Saturate(intensity)),
          depthScale_(std::max(depthScale, 0.01f)) {}

    WaterSample Sample(const Vec3& worldPosition) const override {
        return AddImpactAeration(base_.Sample(worldPosition), worldPosition);
    }

    WaterSample SampleFiltered(
        const Vec3& worldPosition,
        float minWavelengthMeters) const override {
        return AddImpactAeration(
            base_.SampleFiltered(worldPosition, minWavelengthMeters),
            worldPosition);
    }

private:
    WaterSample AddImpactAeration(WaterSample sample, const Vec3& worldPosition) const {
        if (intensity_ <= 0.0f) {
            return sample;
        }
        const Vec3 horizontalOffset =
            ProjectOnPlane(worldPosition - center_, Vec3::Up());
        const float radial01 = LengthSquared(horizontalOffset) / (radius_ * radius_);
        const float radialFalloff = std::exp(-1.8f * radial01);
        const float depthBelowSurface = std::max(sample.height - worldPosition.y, 0.0f);
        const float heightAboveSurface = std::max(worldPosition.y - sample.height, 0.0f);
        const float verticalFalloff =
            std::exp(-depthBelowSurface / (radius_ * depthScale_)) *
            std::exp(-heightAboveSurface / (radius_ * 0.22f));
        sample.aeration = std::max(
            Saturate(sample.aeration),
            Saturate(intensity_ * radialFalloff * verticalFalloff));
        return sample;
    }

    const IWaterSurface& base_;
    Vec3 center_ = Vec3::Zero();
    float radius_ = 0.01f;
    float intensity_ = 0.0f;
    float depthScale_ = 0.45f;
};

Vec3 ClampMagnitude(const Vec3& value, float maxMagnitude) {
    if (maxMagnitude <= 0.0f) {
        return value;
    }

    const float lenSq = LengthSquared(value);
    if (lenSq <= maxMagnitude * maxMagnitude) {
        return value;
    }

    return value * (maxMagnitude / std::sqrt(lenSq));
}

float ApproachExponential(float current, float target, float response, float dt);

float EffectiveWaterDensity(const BoatHydroParams& params, float aeration) {
    const float densityLoss = Clamp(params.aeratedWaterDensityLoss, 0.0f, 0.65f);
    return params.waterDensity * (1.0f - densityLoss * Saturate(aeration));
}

Vec3 TransformPoint(const RigidBodyState& body, const Vec3& localPoint) {
    return body.position + body.orientation.Rotate(localPoint);
}

Vec3 TransformDirection(const RigidBodyState& body, const Vec3& localDirection) {
    return body.orientation.Rotate(localDirection);
}

Vec3 InverseTransformPoint(const RigidBodyState& body, const Vec3& worldPoint) {
    return body.orientation.Conjugate().Rotate(worldPoint - body.position);
}

Vec3 PointVelocity(const RigidBodyState& body, const Vec3& pointWorld, const Vec3& centerOfMassWorld) {
    return body.linearVelocity + Cross(body.angularVelocity, pointWorld - centerOfMassWorld);
}

float SignedWaterDepthAt(const Vec3& pointWorld, const IWaterSurface& water) {
    // V1 assumes a heightfield-style ocean with Y as world up. Later FFT/Gerstner water
    // only needs to return height at this XZ point through IWaterSurface.
    const WaterSample sample = water.Sample(pointWorld);
    return sample.height - pointWorld.y;
}

WaveFootprintEstimate EstimateWaveFootprint(
    const IWaterSurface& water,
    const Vec3& origin,
    const Vec3& horizontalForward,
    const Vec3& horizontalRight,
    float length,
    float beam,
    float minWavelengthMeters) {
    WaveFootprintEstimate estimate;
    estimate.centerSample = water.SampleFiltered(origin, minWavelengthMeters);
    estimate.centerSample.height = std::isfinite(estimate.centerSample.height)
        ? estimate.centerSample.height
        : 0.0f;

    const float halfLength = std::max(length, 0.01f) * 0.5f;
    const float halfBeam = std::max(beam, 0.01f) * 0.5f;
    float sumForwardHeight = 0.0f;
    float sumForwardOffsetSq = 0.0f;
    float sumLateralHeight = 0.0f;
    float sumLateralOffsetSq = 0.0f;

    auto sampleAt = [&](float lateralOffset, float forwardOffset) {
        WaterSample sample = water.SampleFiltered(
            origin +
            horizontalRight * lateralOffset +
            horizontalForward * forwardOffset,
            minWavelengthMeters);
        if (!std::isfinite(sample.height)) {
            sample.height = estimate.centerSample.height;
        }
        return sample;
    };

    auto accumulate = [&](float lateralOffset, float forwardOffset, float height) {
        const float relativeHeight = height - estimate.centerSample.height;
        sumLateralHeight += lateralOffset * relativeHeight;
        sumLateralOffsetSq += lateralOffset * lateralOffset;
        sumForwardHeight += forwardOffset * relativeHeight;
        sumForwardOffsetSq += forwardOffset * forwardOffset;
    };

    const WaterSample bow = sampleAt(0.0f, halfLength);
    const WaterSample stern = sampleAt(0.0f, -halfLength);
    const WaterSample starboard = sampleAt(halfBeam, 0.0f);
    const WaterSample port = sampleAt(-halfBeam, 0.0f);
    estimate.bowHeight = bow.height;
    estimate.sternHeight = stern.height;
    estimate.starboardHeight = starboard.height;
    estimate.portHeight = port.height;

    accumulate(0.0f, halfLength, bow.height);
    accumulate(0.0f, -halfLength, stern.height);
    accumulate(halfBeam, 0.0f, starboard.height);
    accumulate(-halfBeam, 0.0f, port.height);

    const std::array<std::pair<float, float>, 4> diagonalOffsets{{
        {halfBeam, halfLength},
        {-halfBeam, halfLength},
        {halfBeam, -halfLength},
        {-halfBeam, -halfLength},
    }};
    for (const auto& [lateralOffset, forwardOffset] : diagonalOffsets) {
        const WaterSample diagonal = sampleAt(lateralOffset, forwardOffset);
        accumulate(lateralOffset, forwardOffset, diagonal.height);
    }

    if (sumForwardOffsetSq > 1.0e-6f) {
        estimate.forwardSlope = sumForwardHeight / sumForwardOffsetSq;
    }
    if (sumLateralOffsetSq > 1.0e-6f) {
        estimate.lateralSlope = sumLateralHeight / sumLateralOffsetSq;
    }
    return estimate;
}

std::size_t ClipTriangleAgainstWater(
    const ClipVertex& a,
    const ClipVertex& b,
    const ClipVertex& c,
    std::array<SubmergedTriangle, 2>& outTriangles) {
    // Sutherland-Hodgman clipping against the implicit water half-space:
    // keep all polygon vertices whose signed depth is >= 0.
    std::array<ClipVertex, 4> input{a, b, c, ClipVertex{}};
    std::array<ClipVertex, 4> output{};
    std::size_t inputCount = 3;
    std::size_t outputCount = 0;

    auto interpolate = [](const ClipVertex& from, const ClipVertex& to) {
        const float denominator = from.depth - to.depth;
        const float t = std::abs(denominator) > 1.0e-7f ? from.depth / denominator : 0.0f;
        return ClipVertex{from.p + (to.p - from.p) * Saturate(t), 0.0f};
    };

    for (std::size_t i = 0; i < inputCount; ++i) {
        const ClipVertex& current = input[i];
        const ClipVertex& previous = input[(i + inputCount - 1) % inputCount];
        const bool currentInside = current.depth >= 0.0f;
        const bool previousInside = previous.depth >= 0.0f;

        if (currentInside != previousInside && outputCount < output.size()) {
            output[outputCount++] = interpolate(previous, current);
        }

        if (currentInside && outputCount < output.size()) {
            output[outputCount++] = current;
        }
    }

    if (outputCount < 3) {
        return 0;
    }

    auto clampedDepth = [](const ClipVertex& v) {
        return std::max(v.depth, 0.0f);
    };

    outTriangles[0] = SubmergedTriangle{
        output[0].p,
        output[1].p,
        output[2].p,
        clampedDepth(output[0]),
        clampedDepth(output[1]),
        clampedDepth(output[2])};
    if (outputCount == 3) {
        return 1;
    }

    outTriangles[1] = SubmergedTriangle{
        output[0].p,
        output[2].p,
        output[3].p,
        clampedDepth(output[0]),
        clampedDepth(output[2]),
        clampedDepth(output[3])};
    return 2;
}

float TriangleAreaAndNormal(const Vec3& a, const Vec3& b, const Vec3& c, Vec3& outNormal) {
    const Vec3 normalTimesDoubleArea = Cross(b - a, c - a);
    const float doubleArea = Length(normalTimesDoubleArea);
    if (doubleArea <= kTinyArea) {
        outNormal = Vec3::Up();
        return 0.0f;
    }

    outNormal = normalTimesDoubleArea / doubleArea;
    return doubleArea * 0.5f;
}

Vec3 LinearPressureCenterOrCentroid(
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    float depthA,
    float depthB,
    float depthC,
    const Vec3& fallbackCentroid) {
    const float sumDepth = depthA + depthB + depthC;
    if (sumDepth <= 1.0e-5f || !std::isfinite(sumDepth)) {
        return fallbackCentroid;
    }

    // For linearly varying hydrostatic pressure over a triangle:
    // integral(h * p) / integral(h) gives barycentric weights
    // wi = (sum(h) + hi) / (4 * sum(h)).
    // Uniform depth falls back to the centroid; a piercing triangle moves the
    // force toward its deepest vertex, reducing false trim torque.
    const float invDenom = 1.0f / (4.0f * sumDepth);
    const float wa = (sumDepth + depthA) * invDenom;
    const float wb = (sumDepth + depthB) * invDenom;
    const float wc = (sumDepth + depthC) * invDenom;
    const Vec3 center = a * wa + b * wb + c * wc;
    return IsFinite(center) ? center : fallbackCentroid;
}

float Ittc1957FrictionCoefficient(float speed, float characteristicLength, float kinematicViscosity) {
    // ITTC 1957 model-ship correlation line:
    // Cf = 0.075 / (log10(Re) - 2)^2
    // It is empirical, but a good real-time approximation for tangential skin friction.
    if (speed <= kTinySpeed || characteristicLength <= 0.0f || kinematicViscosity <= 0.0f) {
        return 0.0f;
    }

    const float reynolds = std::max(speed * characteristicLength / kinematicViscosity, 1.0e5f);
    const float denominator = std::log10(reynolds) - 2.0f;
    if (std::abs(denominator) <= 1.0e-4f) {
        return 0.0f;
    }

    return 0.075f / (denominator * denominator);
}

float EstimateSavitskyLiftCoefficient(
    float speed,
    float beam,
    float gravity,
    float trimDegrees,
    float deadriseDegrees,
    float wettedLengthBeamRatio) {
    // Savitsky-style empirical planing lift.
    //
    // Cv = V / sqrt(g * b), where b is beam.
    // CL0 ~= tau^1.1 * (0.0120 * lambda^0.5 + 0.0055 * lambda^2.5 / Cv^2)
    // CL_beta ~= CL0 - 0.0065 * beta * CL0^0.6
    //
    // tau and beta are in degrees in the empirical fit. This is not CFD; it is a
    // compact design-regime approximation that gives the simulation the correct
    // transition: hydrodynamic pressure begins to carry the boat as speed rises.
    if (speed <= kTinySpeed || beam <= 0.0f || gravity <= 0.0f) {
        return 0.0f;
    }

    const float cv = speed / std::sqrt(gravity * beam);
    if (cv <= 0.05f) {
        return 0.0f;
    }

    const float lambda = Clamp(wettedLengthBeamRatio, 0.15f, 7.0f);
    const float tau = Clamp(trimDegrees, 0.1f, 20.0f);
    const float beta = Clamp(deadriseDegrees, 0.0f, 35.0f);

    const float cl0 =
        std::pow(tau, 1.1f) *
        (0.0120f * std::sqrt(lambda) + 0.0055f * std::pow(lambda, 2.5f) / (cv * cv));

    const float clBeta = cl0 - 0.0065f * beta * std::pow(std::max(cl0, 0.0f), 0.6f);
    return std::max(clBeta, 0.0f);
}

float EstimateSavitskyCenterOfPressureFraction(float speed, float beam, float gravity, float lambda) {
    // Common Savitsky-style approximation for center of pressure location measured
    // from the transom along wetted length. It moves with speed and wetted aspect ratio.
    if (speed <= kTinySpeed || beam <= 0.0f || gravity <= 0.0f || lambda <= 0.0f) {
        return 0.5f;
    }

    const float cv = speed / std::sqrt(gravity * beam);
    const float denominator = 5.21f * (cv * cv) / (lambda * lambda) + 2.39f;
    const float fraction = 0.75f - 1.0f / denominator;
    return Clamp(fraction, 0.25f, 0.75f);
}

struct SavitskyEquilibriumSolution {
    float trimDegrees = 0.0f;
    float lambda = 0.0f;
    float liftUp = 0.0f;
    float dragMagnitude = 0.0f;
    float centerOfPressureFraction = 0.5f;
};

float SolveSavitskyTrimForLiftCoefficient(
    const BoatHydroParams& params,
    float speed,
    float beam,
    float targetLiftCoefficient,
    float lambda) {
    const float minTrim = Clamp(params.minPlaningTrimDegrees, 0.1f, 20.0f);
    const float maxTrim = std::max(
        Clamp(params.maxPlaningTrimDegrees, minTrim, 20.0f),
        minTrim + 0.1f);
    if (targetLiftCoefficient <= 0.0f) {
        return minTrim;
    }

    float low = minTrim;
    float high = maxTrim;
    for (int i = 0; i < 16; ++i) {
        const float mid = 0.5f * (low + high);
        const float cl = EstimateSavitskyLiftCoefficient(
            speed,
            beam,
            params.gravity,
            mid,
            params.deadriseDegrees,
            lambda);
        if (cl < targetLiftCoefficient) {
            low = mid;
        } else {
            high = mid;
        }
    }

    return 0.5f * (low + high);
}

SavitskyEquilibriumSolution SolveSavitskyEquilibrium(
    const BoatHydroParams& params,
    float waterDensity,
    float speed,
    float beam,
    float bodyMass,
    float planingBlend,
    float attachedPlaningSupport,
    float ventilationLiftFactor,
    float lambdaSeed,
    float trimSeedDegrees) {
    SavitskyEquilibriumSolution solution;
    solution.lambda = Clamp(lambdaSeed, 0.15f, 7.0f);
    solution.trimDegrees = Clamp(
        trimSeedDegrees,
        params.minPlaningTrimDegrees,
        params.maxPlaningTrimDegrees);

    if (bodyMass <= 0.0f ||
        params.gravity <= 0.0f ||
        waterDensity <= 0.0f ||
        speed <= kTinySpeed ||
        beam <= 0.0f ||
        planingBlend <= 0.0f ||
        attachedPlaningSupport <= 0.0f ||
        params.savitskyEquilibriumLiftToWeight <= 0.0f) {
        solution.centerOfPressureFraction =
            EstimateSavitskyCenterOfPressureFraction(speed, beam, params.gravity, solution.lambda);
        return solution;
    }

    const float dynamicPressure = 0.5f * waterDensity * speed * speed;
    const float liftDenominator = dynamicPressure * beam * beam;
    if (liftDenominator <= kTinySpeed) {
        return solution;
    }

    float liftUp =
        bodyMass *
        params.gravity *
        Clamp(params.savitskyEquilibriumLiftToWeight, 0.0f, std::max(params.maxPlaningLiftToWeight, 1.0f)) *
        planingBlend *
        attachedPlaningSupport *
        Saturate(ventilationLiftFactor) *
        std::max(params.planingLiftScale, 0.0f);
    if (params.maxPlaningLiftToWeight > 0.0f) {
        liftUp = std::min(liftUp, bodyMass * params.gravity * params.maxPlaningLiftToWeight);
    }

    const float targetCl = liftUp / liftDenominator;
    const int iterations = std::max(params.savitskyEquilibriumIterations, 1);
    const float seedTrim = Clamp(
        trimSeedDegrees,
        params.minPlaningTrimDegrees,
        params.maxPlaningTrimDegrees);
    for (int i = 0; i < iterations; ++i) {
        solution.trimDegrees = SolveSavitskyTrimForLiftCoefficient(
            params,
            speed,
            beam,
            targetCl,
            solution.lambda);

        // Higher trim means a shorter wetted patch; lower trim means a longer
        // one. This relaxation closes the otherwise underdetermined trim/lambda
        // pair without replacing the mesh contact patch as the source of truth.
        const float trimRatio =
            std::sqrt(std::max(seedTrim, 0.1f) / std::max(solution.trimDegrees, 0.1f));
        const float lambdaFromTrim = Clamp(lambdaSeed * trimRatio, 0.15f, 7.0f);
        const float lambdaBlend = Clamp(params.savitskyEquilibriumWettedLengthBlend, 0.0f, 1.0f);
        solution.lambda += (lambdaFromTrim - solution.lambda) * lambdaBlend;
    }

    const float solvedCl = EstimateSavitskyLiftCoefficient(
        speed,
        beam,
        params.gravity,
        solution.trimDegrees,
        params.deadriseDegrees,
        solution.lambda);
    solution.liftUp = std::min(solvedCl * liftDenominator, liftUp);
    solution.dragMagnitude =
        solution.liftUp *
        std::tan(Radians(solution.trimDegrees)) *
        std::max(params.planingDragScale, 0.0f);
    solution.centerOfPressureFraction =
        EstimateSavitskyCenterOfPressureFraction(speed, beam, params.gravity, solution.lambda);
    return solution;
}

float EstimateSlammingDeadriseFactor(
    const BoatHydroParams& params,
    const Vec3& outwardNormal,
    const Vec3& waterNormal) {
    // Wedge water-entry loads fall as deadrise increases: a deep-V bottom
    // parts the water instead of hitting it like a flat plate. Also, vertical
    // topsides should not create a full upward slam just because their source
    // triangle became wet. Use the panel's upward-facing bottom component for
    // impact orientation, then apply a tunable relief based on local/deck
    // deadrise. Flat bottom: factor ~= 1. Deep-V: lower but still positive.
    const float bottomFacing = Clamp(Dot(-outwardNormal, waterNormal), 0.0f, 1.0f);
    if (bottomFacing <= 1.0e-4f) {
        return 0.0f;
    }

    const float localDeadriseDegrees =
        Degrees(std::acos(Clamp(bottomFacing, 0.0f, 1.0f)));
    const float designDeadriseDegrees = Clamp(params.deadriseDegrees, 0.0f, 45.0f);
    const float effectiveDeadriseDegrees =
        std::max(localDeadriseDegrees, designDeadriseDegrees);
    const float referenceDegrees =
        std::max(params.slammingDeadriseReferenceDegrees, 1.0f);
    const float reliefBlend =
        SmoothStep(0.0f, referenceDegrees, effectiveDeadriseDegrees);
    const float relief = Clamp(params.slammingDeadriseRelief, 0.0f, 0.85f);

    return bottomFacing * (1.0f - relief * reliefBlend);
}

float EstimateEngineTorqueAvailable(
    const BoatHydroParams& params,
    float engineRpm,
    float absThrottle,
    bool reverse) {
    if (params.enginePeakTorque <= 0.0f || absThrottle <= 0.0f) {
        return 0.0f;
    }

    const float idleRpm = std::max(params.engineIdleRpm, 0.0f);
    const float maxRpm = std::max(
        reverse ? params.engineMaxRpm * params.engineReverseMaxRpmScale : params.engineMaxRpm,
        idleRpm + 1.0f);
    const float rpm01 = Saturate((engineRpm - idleRpm) / (maxRpm - idleRpm));

    // Broad marine gasoline/diesel torque surrogate. Peak torque is near the
    // middle of the usable RPM band and tapers toward redline; this lets a
    // heavily loaded prop pull the engine down instead of every launch jumping
    // straight to commanded RPM.
    const float broadTorqueCurve = 0.74f + 0.26f * std::sin(Pi * rpm01);
    const float lowThrottleFloor =
        Clamp(params.engineIdleTorqueScale, 0.0f, 1.0f) * SmoothStep(0.0f, 0.25f, absThrottle);
    return params.enginePeakTorque * std::max(absThrottle * broadTorqueCurve, lowThrottleFloor);
}

float EstimatePropellerShaftTorque(
    const BoatHydroParams& params,
    float propellerRps,
    float advanceFade,
    float ventilatedSubmersion,
    float cavitationThrustFactor,
    float reverseScale) {
    if (params.waterDensity <= 0.0f ||
        params.propellerDiameter <= 0.0f ||
        params.propellerTorqueCoefficient <= 0.0f ||
        propellerRps <= 0.0f ||
        ventilatedSubmersion <= 0.0f) {
        return 0.0f;
    }

    // Open-water prop torque has the same rho*n^2*D^5 dimensional form as the
    // roll reaction torque below. Advance unloads the prop as inflow speed
    // rises, but keep a small residual load so over-pitched/high-speed cases
    // still affect engine RPM before the separate windmilling drag takes over.
    const float loadCoefficient =
        params.propellerTorqueCoefficient * (0.18f + 0.82f * Saturate(advanceFade));
    return
        params.waterDensity *
        propellerRps *
        propellerRps *
        std::pow(params.propellerDiameter, 5.0f) *
        loadCoefficient *
        ventilatedSubmersion *
        Saturate(cavitationThrustFactor) *
        std::max(reverseScale, 0.0f);
}

float EstimateWaveResistanceCoefficient(
    const BoatHydroParams& params,
    float lengthFroude,
    float planingReliefFroude) {
    if (params.waveResistanceScale <= 0.0f ||
        params.waveResistanceCoefficient <= 0.0f ||
        lengthFroude <= 0.0f) {
        return 0.0f;
    }

    // Displacement/pre-planing wave-making resistance has a pronounced hump as
    // the length Froude number approaches the practical hull-speed regime. This
    // is a gameplay-sized Michell/Froude surrogate: a smooth baseline grows with
    // Fn^4, a Gaussian hump peaks near Fn ~= 0.5-0.6, and planing relief removes
    // most of it as dynamic pressure starts supporting the boat.
    const float fn2 = lengthFroude * lengthFroude;
    const float fn4 = fn2 * fn2;
    const float baseline = fn4 / (1.0f + fn4);

    const float humpWidth = std::max(params.waveResistanceHumpWidth, 0.02f);
    const float humpX = (lengthFroude - params.waveResistanceHumpFroude) / humpWidth;
    const float hump = std::exp(-0.5f * humpX * humpX);

    const float planingBlend = SmoothStep(
        params.planingStartFroude,
        params.planingFullFroude,
        planingReliefFroude);
    const float planingRelief = planingBlend * Saturate(params.waveResistancePlaningRelief);

    return std::max(
        params.waveResistanceScale *
            params.waveResistanceCoefficient *
            (0.30f * baseline + hump) *
            (1.0f - planingRelief),
        0.0f);
}

float EstimateSquatBlend(const BoatHydroParams& params, float lengthFroude) {
    if (params.squatScale <= 0.0f ||
        params.squatMaxToWeight <= 0.0f ||
        lengthFroude <= 0.0f) {
        return 0.0f;
    }

    // Squat/sinkage is strongest in the displacement-to-semi-planing hump
    // before dynamic planing pressure carries the hull. This keeps it out of
    // static float, avoids adding more top-speed drag, and gives acceleration a
    // natural stern-down/bow-up phase.
    const float humpWidth = std::max(params.squatHumpWidth, 0.02f);
    const float humpX = (lengthFroude - params.squatHumpFroude) / humpWidth;
    const float hump = std::exp(-0.5f * humpX * humpX);
    const float speedRise = SmoothStep(0.12f, std::max(params.squatHumpFroude, 0.14f), lengthFroude);
    const float planingRelief = SmoothStep(
        params.planingStartFroude,
        params.planingFullFroude,
        lengthFroude);

    return Saturate(params.squatScale * hump * speedRise * (1.0f - planingRelief));
}

void AddCappedForceAtPoint(
    ForceTorque& total,
    HydroDebugState& debug,
    Vec3 HydroDebugState::*debugMember,
    const Vec3& forceWorld,
    const Vec3& pointWorld,
    const Vec3& centerOfMassWorld,
    float maxForce,
    bool recordCapTelemetry = true) {
    const Vec3 capped = ClampMagnitude(forceWorld, maxForce);
    if (!IsFinite(capped)) {
        return;
    }

    const float uncappedMagnitude = Length(forceWorld);
    const float cappedMagnitude = Length(capped);
    if (recordCapTelemetry && uncappedMagnitude > cappedMagnitude + 1.0e-3f) {
        ++debug.cappedForceCount;
        debug.cappedForceMagnitudeLost += uncappedMagnitude - cappedMagnitude;
        if (maxForce > 1.0e-4f) {
            debug.maxForceCapRatio =
                std::max(debug.maxForceCapRatio, uncappedMagnitude / maxForce);
        }
    }

    total.AddForceAtPoint(capped, pointWorld, centerOfMassWorld);
    debug.*debugMember += capped;
}

void AddHydroControlSurfaceForces(
    ForceTorque& total,
    HydroDebugState& debug,
    const BoatHydroParams& params,
    const RigidBodyState& body,
    const BoatInput& input,
    const IWaterSurface& water,
    float fixedDt,
    std::vector<float>& ventilationStates,
    const Vec3& centerOfMassWorld,
    const PropWashState& propWash) {
    if (ventilationStates.size() != params.controlSurfaces.size()) {
        ventilationStates.assign(params.controlSurfaces.size(), 0.0f);
    }

    const float safeDt = std::max(fixedDt, 0.0f);
    for (std::size_t surfaceIndex = 0; surfaceIndex < params.controlSurfaces.size(); ++surfaceIndex) {
        const HydroControlSurface& surface = params.controlSurfaces[surfaceIndex];
        float& ventilationState = ventilationStates[surfaceIndex];
        if (surface.area <= 0.0f || surface.fullSubmersionDepth <= 0.0f) {
            ventilationState = 0.0f;
            continue;
        }

        const Vec3 positionWorld = TransformPoint(body, surface.localPosition);
        const WaterSample waterSample = water.SampleFiltered(positionWorld, params.physicsMinWavelength);
        const float localAeration = Saturate(waterSample.aeration);
        const float localWaterDensity = EffectiveWaterDensity(params, localAeration);
        const float depth = waterSample.height - positionWorld.y;
        const float submersion = SmoothStep(0.0f, surface.fullSubmersionDepth, depth);
        if (submersion <= 0.0f) {
            ventilationState = ApproachExponential(
                ventilationState,
                0.0f,
                std::max(surface.ventilationRecoveryRate, 0.0f),
                safeDt);
            ventilationState = Saturate(ventilationState);
            continue;
        }

        const Vec3 spanLocal = NormalizeOr(surface.localSpanAxis, Vec3::Up());
        const float deflection =
            -Clamp(input.steering, -1.0f, 1.0f) *
            Clamp(surface.steeringInfluence, -1.0f, 1.0f) *
            surface.maxDeflectionRadians;
        const Vec3 chordLocal = NormalizeOr(
            Quat::FromAxisAngle(spanLocal, deflection).Rotate(surface.localChordDirection),
            Vec3::Forward());

        const Vec3 spanWorld = NormalizeOr(TransformDirection(body, spanLocal), Vec3::Up());
        const Vec3 chordWorld = NormalizeOr(
            ProjectOnPlane(TransformDirection(body, chordLocal), spanWorld),
            TransformDirection(body, Vec3::Forward()));

        Vec3 relativeVelocity =
            PointVelocity(body, positionWorld, centerOfMassWorld) - waterSample.velocity;
        const float baseSectionSpeed = Length(ProjectOnPlane(relativeVelocity, spanWorld));
        for (int jetIndex = 0; jetIndex < propWash.count; ++jetIndex) {
            const PropWashJet& jet = propWash.jets[static_cast<std::size_t>(jetIndex)];
            if (jet.radius > 0.01f &&
                jet.length > 0.01f &&
                LengthSquared(jet.relativeFlowVelocityWorld) > 0.01f) {
                const Vec3 offsetFromProp = positionWorld - jet.propellerPositionWorld;
                const Vec3 jetDirection = NormalizeOr(jet.jetDirectionWorld, -Vec3::Forward());
                const float axialDistance = Dot(offsetFromProp, jetDirection);
                if (axialDistance >= -0.05f && axialDistance <= jet.length) {
                    const Vec3 radialOffset = offsetFromProp - jetDirection * axialDistance;
                    const float radialDistance = Length(radialOffset);
                    const float radialBlend = SmoothStep(jet.radius, 0.0f, radialDistance);
                    const float axialBlend = SmoothStep(jet.length, 0.0f, std::max(axialDistance, 0.0f));
                    const float washSpeed = Length(jet.relativeFlowVelocityWorld);
                    const float lowSpeedBlend =
                        Saturate(1.0f - baseSectionSpeed / std::max(washSpeed * 1.5f, 0.5f));
                    const float washBlend = radialBlend * (0.35f + 0.65f * axialBlend) * lowSpeedBlend;
                    relativeVelocity += jet.relativeFlowVelocityWorld * washBlend;
                }
            }
        }

        const Vec3 sectionVelocity = ProjectOnPlane(relativeVelocity, spanWorld);
        const float speed = Length(sectionVelocity);
        if (speed <= 0.15f) {
            ventilationState = ApproachExponential(
                ventilationState,
                0.0f,
                std::max(surface.ventilationRecoveryRate, 0.0f),
                safeDt);
            ventilationState = Saturate(ventilationState);
            continue;
        }

        const Vec3 flowDirection = sectionVelocity / speed;
        const float sinAlpha = Dot(Cross(chordWorld, flowDirection), spanWorld);
        const float cosAlpha = Clamp(Dot(chordWorld, flowDirection), -1.0f, 1.0f);
        const float alpha = std::atan2(sinAlpha, cosAlpha);
        const float stallAngle = std::max(surface.stallAngleRadians, Radians(1.0f));
        const float alphaForLift = Clamp(alpha, -stallAngle, stallAngle);

        float liftCoefficient = surface.liftSlope * alphaForLift;
        liftCoefficient = Clamp(
            liftCoefficient,
            -std::abs(surface.maxLiftCoefficient),
            std::abs(surface.maxLiftCoefficient));

        // If the surface is far past stall, keep some directional stability but
        // avoid growing lift forever. The excess angle becomes drag instead.
        const float stallFade = 1.0f / (1.0f + std::max(std::abs(alpha) - stallAngle, 0.0f) * 2.0f);
        liftCoefficient *= stallFade;

        // Surface-piercing ventilation for rudders/skegs/fins. A real appendage
        // that is only partly submerged and heavily loaded can pull air down the
        // low-pressure side. The air path does not disappear instantly when the
        // surface re-buries, so track a small per-surface state with separate
        // attack/recovery rates instead of toggling lift loss frame-by-frame.
        const float surfaceExposure = Saturate(1.0f - submersion);
        const float ventilationSpeedBlend = SmoothStep(
            std::max(surface.ventilationSpeed, 0.0f),
            std::max(surface.ventilationSpeed * 1.8f, surface.ventilationSpeed + 0.5f),
            speed);
        const float ventilationAngleBlend = SmoothStep(
            std::max(surface.ventilationAngleRadians, Radians(0.5f)),
            std::max(stallAngle, surface.ventilationAngleRadians + Radians(1.0f)),
            std::abs(alpha));
        const float ventilationTarget =
            surfaceExposure * ventilationSpeedBlend * ventilationAngleBlend;
        const float response = ventilationTarget > ventilationState
            ? std::max(surface.ventilationAttackRate, 0.0f)
            : std::max(surface.ventilationRecoveryRate, 0.0f);
        ventilationState = ApproachExponential(
            ventilationState,
            ventilationTarget,
            response,
            safeDt);
        const float ventilation = Saturate(ventilationState);
        if (ventilation > 0.0f) {
            liftCoefficient *=
                1.0f -
                ventilation *
                    Clamp(surface.ventilationMaxLiftLoss, 0.0f, 0.95f);
            debug.controlSurfaceVentilation =
                std::max(debug.controlSurfaceVentilation, Saturate(ventilation));
        }
        if (localAeration > 0.0f) {
            // Aerated/foamy water softens foil authority beyond the density
            // reduction already applied to dynamic pressure. Unlike ventilation,
            // this comes from the water sample itself and clears immediately
            // when the appendage reaches clean water.
            liftCoefficient *=
                1.0f -
                localAeration *
                    Clamp(surface.aerationMaxLiftLoss, 0.0f, 0.95f);
            debug.controlSurfaceAeration =
                std::max(debug.controlSurfaceAeration, localAeration * submersion);
        }

        const Vec3 liftDirection = NormalizeOr(Cross(flowDirection, spanWorld), Vec3::Right());
        const float dynamicPressure = 0.5f * localWaterDensity * speed * speed;
        const Vec3 lift =
            liftDirection * (dynamicPressure * surface.area * liftCoefficient * submersion);

        const float inducedDragCoefficient =
            surface.dragCoefficient +
            std::max(surface.inducedDragScale, 0.0f) * liftCoefficient * liftCoefficient +
            std::max(surface.ventilationDragScale, 0.0f) * ventilation +
            std::max(surface.aerationDragScale, 0.0f) * localAeration;
        const Vec3 drag =
            flowDirection * (-dynamicPressure * surface.area * inducedDragCoefficient * submersion);

        AddCappedForceAtPoint(
            total,
            debug,
            &HydroDebugState::controlSurfaceForce,
            lift + drag,
            positionWorld,
            centerOfMassWorld,
            params.maxHydroForcePerStep);
    }
}

void AddTrimTabForces(
    ForceTorque& total,
    HydroDebugState& debug,
    const BoatHydroParams& params,
    const RigidBodyState& body,
    const BoatInput& input,
    const IWaterSurface& water,
    const Vec3& centerOfMassWorld,
    const Vec3& bodyForward) {
    if (params.trimTabs.empty() || params.waterDensity <= 0.0f) {
        return;
    }

    const float symmetricDeployment = Saturate(input.trimTabs);
    if (symmetricDeployment <= 0.0f && std::abs(input.trimTabBalance) <= 1.0e-4f) {
        return;
    }

    const float balance = Clamp(input.trimTabBalance, -1.0f, 1.0f);
    for (const HydroTrimTab& tab : params.trimTabs) {
        if (tab.area <= 0.0f ||
            tab.fullSubmersionDepth <= 0.0f ||
            tab.maxDeflectionRadians <= 0.0f) {
            continue;
        }

        const float sideSign = tab.localPosition.x >= 0.0f ? 1.0f : -1.0f;
        const float deployment = Saturate(symmetricDeployment * (1.0f + sideSign * balance));
        if (deployment <= 0.0f) {
            continue;
        }

        const Vec3 positionWorld = TransformPoint(body, tab.localPosition);
        const WaterSample waterSample = water.SampleFiltered(positionWorld, params.physicsMinWavelength);
        const float localAeration = Saturate(waterSample.aeration);
        const float localWaterDensity = EffectiveWaterDensity(params, localAeration);
        const Vec3 waterNormal = NormalizeOr(waterSample.normal, Vec3::Up());
        const float depth = waterSample.height - positionWorld.y;
        const float submersion = SmoothStep(0.0f, tab.fullSubmersionDepth, depth);
        if (submersion <= 0.0f) {
            continue;
        }

        const Vec3 relativeVelocity =
            PointVelocity(body, positionWorld, centerOfMassWorld) - waterSample.velocity;
        const Vec3 horizontalVelocity = ProjectOnPlane(relativeVelocity, waterNormal);
        const float forwardSpeed = Dot(horizontalVelocity, bodyForward);
        if (forwardSpeed <= 0.25f) {
            continue;
        }

        const float deflection = deployment * tab.maxDeflectionRadians;
        float liftCoefficient = Clamp(
            tab.liftSlope * deflection,
            0.0f,
            std::max(tab.maxLiftCoefficient, 0.0f));
        if (localAeration > 0.0f) {
            // Tabs work by turning clean transom flow. Foamy water still has
            // density, but its broken/air-mixed flow gives the tab less stern
            // lift and more disturbed drag than density scaling alone.
            liftCoefficient *=
                1.0f -
                localAeration *
                    Clamp(tab.aerationMaxLiftLoss, 0.0f, 0.95f);
            debug.trimTabAeration =
                std::max(debug.trimTabAeration, localAeration * deployment * submersion);
        }
        const float dragCoefficient =
            std::max(tab.dragCoefficient, 0.0f) +
            std::max(tab.inducedDragScale, 0.0f) * liftCoefficient * liftCoefficient +
            std::max(tab.aerationDragScale, 0.0f) * localAeration;
        const float dynamicPressure = 0.5f * localWaterDensity * forwardSpeed * forwardSpeed;
        const float wettedArea = tab.area * submersion;

        // A down tab or interceptor turns aft-flowing water downward at the
        // transom. The reaction force is mostly stern-up, with added drag. Since
        // the force is applied aft of the center of mass it naturally creates a
        // bow-down trim moment instead of directly setting pitch.
        const Vec3 lift = waterNormal * (dynamicPressure * wettedArea * liftCoefficient);
        const Vec3 dragDirection = -NormalizeOr(horizontalVelocity, bodyForward);
        const Vec3 drag = dragDirection * (dynamicPressure * wettedArea * dragCoefficient);
        const Vec3 force = lift + drag;

        AddCappedForceAtPoint(
            total,
            debug,
            &HydroDebugState::trimTabForce,
            force,
            positionWorld,
            centerOfMassWorld,
            params.maxHydroForcePerStep);
        debug.trimTabDeployment = std::max(debug.trimTabDeployment, deployment * submersion);
    }
}

float ApproachExponential(float current, float target, float response, float dt) {
    if (response <= 0.0f) {
        return target;
    }

    const float blend = 1.0f - std::exp(-response * std::max(dt, 0.0f));
    return current + (target - current) * Saturate(blend);
}

} // namespace

const char* HydroRidePhaseName(HydroRidePhase phase) {
    switch (phase) {
    case HydroRidePhase::Displacement: return "displacement";
    case HydroRidePhase::SupportedPlaning: return "supported";
    case HydroRidePhase::Unloading: return "unloading";
    case HydroRidePhase::Airborne: return "airborne";
    case HydroRidePhase::Touchdown: return "touchdown";
    case HydroRidePhase::ProgressiveWetting: return "wetting";
    case HydroRidePhase::PropellerRehook: return "rehook";
    case HydroRidePhase::SettledPlaning: return "settled";
    }
    return "unknown";
}

BoatHydroController::BoatHydroController(const BoatHydroParams& params)
    : params_(params),
      engineRpm_(params.engineIdleRpm) {}

void BoatHydroController::SetParams(const BoatHydroParams& params) {
    params_ = params;
    ResetDynamicState();
}

void BoatHydroController::ResetDynamicState() {
    engineRpm_ = std::max(params_.engineIdleRpm, 0.0f);
    propellerVentilation_ = 0.0f;
    propellerCavitation_ = 0.0f;
    planingLiftState_ = 0.0f;
    planingVentilation_ = 0.0f;
    planingCenterOfPressureLocalState_ = Vec3::Zero();
    planingCenterOfPressureStateValid_ = false;
    ridePhase_ = HydroRidePhase::Displacement;
    ridePhaseTime_ = 0.0f;
    airborneDuration_ = 0.0f;
    lastAirborneDuration_ = 0.0f;
    contactDutyCycle_ = 1.0f;
    touchdownCount_ = 0;
    touchdownPitchDegrees_ = 0.0f;
    touchdownRollDegrees_ = 0.0f;
    touchdownNormalSpeed_ = 0.0f;
    touchdownFirstContactFromTransom_ = 0.0f;
    touchdownIntegratedImpulse_ = 0.0f;
    lastTouchdownIntegratedImpulse_ = 0.0f;
    touchdownSpeedLoss_ = 0.0f;
    lastTouchdownSpeedLoss_ = 0.0f;
    takeoffForwardSpeed_ = 0.0f;
    timeSinceTouchdown_ = 0.0f;
    lastPropellerHookupDelay_ = 0.0f;
    impactAerationEnergy_ = 0.0f;
    impactAerationCenterWorld_ = Vec3::Zero();
    impactAerationAdvectionVelocity_ = Vec3::Zero();
    impactAerationFeedback_ = 0.0f;
    impactAerationRadius_ = 0.0f;
    previousPlaningProjectedArea_ = 0.0f;
    previousHullContact01_ = 1.0f;
    previousPlaningAreaValid_ = false;
    touchdownInitialKeelDepth_ = 0.0f;
    touchdownPeakForce_ = 0.0f;
    touchdownPenetrationBeforePeak_ = 0.0f;
    touchdownIncomingNormalMomentum_ = 0.0f;
    touchdownOutgoingNormalMomentum_ = 0.0f;
    touchdownNetNormalImpulse_ = 0.0f;
    touchdownMomentumClosureComplete_ = false;
    touchdownMomentumAuditActive_ = false;
    touchdownMomentumAuditTime_ = 0.0f;
    touchdownContactNormalWorld_ = Vec3::Up();
    touchdownContactLocal_ = Vec3::Zero();
    fullHullContactDuration_ = 0.0f;
    chineSubmergedDuration_ = 0.0f;
    std::fill(previousAddedMassNormalVelocity_.begin(), previousAddedMassNormalVelocity_.end(), 0.0f);
    std::fill(previousAddedMassValid_.begin(), previousAddedMassValid_.end(), std::uint8_t{0});
    std::fill(previousSlammingWetness_.begin(), previousSlammingWetness_.end(), 0.0f);
    std::fill(previousSlammingWetnessValid_.begin(), previousSlammingWetnessValid_.end(), std::uint8_t{0});
    std::fill(previousSectionEntryMomentum_.begin(), previousSectionEntryMomentum_.end(), 0.0f);
    std::fill(previousSectionContactValid_.begin(), previousSectionContactValid_.end(), std::uint8_t{0});
    std::fill(sectionEntryForceState_.begin(), sectionEntryForceState_.end(), 0.0f);
    std::fill(sectionPortSprayRootWidth_.begin(), sectionPortSprayRootWidth_.end(), 0.0f);
    std::fill(sectionStarboardSprayRootWidth_.begin(), sectionStarboardSprayRootWidth_.end(), 0.0f);
    controlSurfaceVentilationState_.assign(params_.controlSurfaces.size(), 0.0f);
}

void BoatHydroController::SetHullMesh(const HullMesh& simplifiedHullMesh) {
    triangles_.clear();
    triangles_.reserve(simplifiedHullMesh.indices.size() / 3);

    for (std::size_t i = 0; i + 2 < simplifiedHullMesh.indices.size(); i += 3) {
        const std::uint32_t ia = simplifiedHullMesh.indices[i + 0];
        const std::uint32_t ib = simplifiedHullMesh.indices[i + 1];
        const std::uint32_t ic = simplifiedHullMesh.indices[i + 2];
        if (ia >= simplifiedHullMesh.vertices.size() ||
            ib >= simplifiedHullMesh.vertices.size() ||
            ic >= simplifiedHullMesh.vertices.size()) {
            continue;
        }

        const Vec3& a = simplifiedHullMesh.vertices[ia];
        const Vec3& b = simplifiedHullMesh.vertices[ib];
        const Vec3& c = simplifiedHullMesh.vertices[ic];

        Vec3 normal;
        const float area = TriangleAreaAndNormal(a, b, c, normal);
        if (area <= kTinyArea) {
            continue;
        }

        PrecomputedTriangle tri;
        tri.localA = a;
        tri.localB = b;
        tri.localC = c;
        tri.localNormal = normal;
        tri.localCentroid = (a + b + c) / 3.0f;
        tri.area = area;
        tri.isPlaningSurface = normal.y <= params_.bottomNormalYThreshold;
        tri.isTransomSurface = normal.z <= params_.transomNormalZThreshold;
        triangles_.push_back(tri);
    }

    previousAddedMassNormalVelocity_.assign(triangles_.size(), 0.0f);
    previousAddedMassValid_.assign(triangles_.size(), std::uint8_t{0});
    previousSlammingWetness_.assign(triangles_.size(), 0.0f);
    previousSlammingWetnessValid_.assign(triangles_.size(), std::uint8_t{0});
    planingHullSections_ = ExtractPlaningHullSections(simplifiedHullMesh);
    previousSectionEntryMomentum_.assign(planingHullSections_.size(), 0.0f);
    previousSectionContactValid_.assign(planingHullSections_.size(), std::uint8_t{0});
    sectionEntryForceState_.assign(planingHullSections_.size(), 0.0f);
    sectionPortSprayRootWidth_.assign(planingHullSections_.size(), 0.0f);
    sectionStarboardSprayRootWidth_.assign(planingHullSections_.size(), 0.0f);
    planingCenterOfPressureLocalState_ = Vec3::Zero();
    planingCenterOfPressureStateValid_ = false;
    ridePhase_ = HydroRidePhase::Displacement;
    ridePhaseTime_ = 0.0f;
    airborneDuration_ = 0.0f;
    impactAerationCenterWorld_ = Vec3::Zero();
    impactAerationAdvectionVelocity_ = Vec3::Zero();
    impactAerationFeedback_ = 0.0f;
    impactAerationRadius_ = 0.0f;
    previousPlaningProjectedArea_ = 0.0f;
    previousHullContact01_ = 1.0f;
    previousPlaningAreaValid_ = false;
    touchdownInitialKeelDepth_ = 0.0f;
    touchdownPeakForce_ = 0.0f;
    touchdownPenetrationBeforePeak_ = 0.0f;
    touchdownIncomingNormalMomentum_ = 0.0f;
    touchdownOutgoingNormalMomentum_ = 0.0f;
    touchdownNetNormalImpulse_ = 0.0f;
    fullHullContactDuration_ = 0.0f;
    chineSubmergedDuration_ = 0.0f;
}

ForceTorque BoatHydroController::ComputeForces(
    const RigidBodyState& body,
    const BoatInput& input,
    float fixedDt,
    const IWaterSurface& water) {
    ForceTorque total;
    lastDebug_ = HydroDebugState{};
    lastDebug_.sourceTriangleCount = triangles_.size();

    const float safeDt = fixedDt > 1.0e-5f ? fixedDt : 1.0f / 60.0f;
    impactAerationCenterWorld_ += impactAerationAdvectionVelocity_ * safeDt;
    impactAerationFeedback_ *= std::exp(
        -safeDt / std::max(params_.impactAerationLifetimeSeconds, 0.05f));
    if (impactAerationFeedback_ < 1.0e-4f) {
        impactAerationFeedback_ = 0.0f;
    }
    const ImpactAeratedWaterSurface coupledWater(
        water,
        impactAerationCenterWorld_,
        std::max(impactAerationRadius_, 0.01f),
        impactAerationFeedback_,
        std::max(params_.impactAerationDepthScale, 0.01f));
    const auto sampleHydroWater = [&](const Vec3& point) {
        return coupledWater.SampleFiltered(point, params_.physicsMinWavelength);
    };
    // The advancing spray root meets undisturbed water. Impact-generated
    // aeration is deliberately excluded here and remains available to the
    // already-wet hull, appendages, and propeller through sampleHydroWater.
    const auto sampleLeadingEdgeWater = [&](const Vec3& point) {
        return water.SampleFiltered(point, params_.physicsMinWavelength);
    };
    const Vec3 centerOfMassWorld = body.CenterOfMassWorld();
    const Vec3 worldUp = Vec3::Up();
    const Vec3 bodyForward = NormalizeOr(TransformDirection(body, Vec3::Forward()), Vec3::Forward());
    const Vec3 bodyRight = NormalizeOr(TransformDirection(body, Vec3::Right()), Vec3::Right());
    const Vec3 horizontalForward = NormalizeOr(ProjectOnPlane(bodyForward, worldUp), Vec3::Forward());
    const Vec3 horizontalRight = NormalizeOr(ProjectOnPlane(bodyRight, worldUp), Vec3::Right());

    // Probe the water footprint independently of triangle contacts. This does
    // not apply forces; it gives tuning tools a compact encounter-frame view of
    // the sea state the hull is about to meet.
    const float probeLength = std::max(params_.waterlineLength, 0.01f);
    const float probeBeam = std::max(params_.beam, 0.01f);
    const WaveFootprintEstimate footprint = EstimateWaveFootprint(
        coupledWater,
        body.position,
        horizontalForward,
        horizontalRight,
        probeLength,
        probeBeam,
        params_.physicsMinWavelength);
    const WaterSample centerWaterSample = footprint.centerSample;
    lastDebug_.centerWaterHeight = centerWaterSample.height;
    lastDebug_.bowWaterHeight = footprint.bowHeight;
    lastDebug_.sternWaterHeight = footprint.sternHeight;
    lastDebug_.starboardWaterHeight = footprint.starboardHeight;
    lastDebug_.portWaterHeight = footprint.portHeight;
    lastDebug_.waveForwardSlope = footprint.forwardSlope;
    lastDebug_.waveLateralSlope = footprint.lateralSlope;
    lastDebug_.waveEncounterPitchDegrees =
        Degrees(std::atan(lastDebug_.waveForwardSlope));
    lastDebug_.waveEncounterRollDegrees =
        Degrees(std::atan(lastDebug_.waveLateralSlope));
    const Vec3 earlyRelativeHorizontalVelocity =
        ProjectOnPlane(body.linearVelocity - centerWaterSample.velocity, worldUp);
    const float earlyForwardSpeed = std::max(Dot(earlyRelativeHorizontalVelocity, horizontalForward), 0.0f);
    float transomVentilationBlend = 0.0f;
    if (params_.waterlineLength > 0.0f && params_.gravity > 0.0f) {
        const float earlyLengthFroude =
            earlyForwardSpeed / std::sqrt(params_.gravity * params_.waterlineLength);
        const float fullFroude = std::max(
            params_.transomVentilationFullFroude,
            params_.transomVentilationStartFroude + 0.01f);
        transomVentilationBlend = SmoothStep(
            params_.transomVentilationStartFroude,
            fullFroude,
            earlyLengthFroude);
    }
    lastDebug_.transomVentilation = transomVentilationBlend;

    PlaningAccumulator planing;
    Vec3 submergedWeightedCentroid = Vec3::Zero();
    Vec3 buoyancyWeightedPoint = Vec3::Zero();
    float buoyancyWeight = 0.0f;
    float slammingDeadriseWeightedSum = 0.0f;
    float slammingDeadriseWeight = 0.0f;

    for (std::size_t sourceIndex = 0; sourceIndex < triangles_.size(); ++sourceIndex) {
        const PrecomputedTriangle& source = triangles_[sourceIndex];
        const Vec3 wa = TransformPoint(body, source.localA);
        const Vec3 wb = TransformPoint(body, source.localB);
        const Vec3 wc = TransformPoint(body, source.localC);
        AddedMassAccumulator addedMass;
        std::array<SlammingCandidate, 2> slammingCandidates{};
        std::size_t slammingCandidateCount = 0;
        float sourceSubmergedArea = 0.0f;

        std::array<SubmergedTriangle, 2> submerged{};
        const std::size_t submergedCount = ClipTriangleAgainstWater(
            ClipVertex{wa, sampleHydroWater(wa).height - wa.y},
            ClipVertex{wb, sampleHydroWater(wb).height - wb.y},
            ClipVertex{wc, sampleHydroWater(wc).height - wc.y},
            submerged);

        for (std::size_t i = 0; i < submergedCount; ++i) {
            Vec3 outwardNormal;
            const float area = TriangleAreaAndNormal(
                submerged[i].a,
                submerged[i].b,
                submerged[i].c,
                outwardNormal);
            if (area <= kTinyArea) {
                continue;
            }

            const Vec3 expectedWorldNormal = NormalizeOr(TransformDirection(body, source.localNormal), outwardNormal);
            if (Dot(outwardNormal, expectedWorldNormal) < 0.0f) {
                outwardNormal = -outwardNormal;
            }

            const Vec3 centroid = (submerged[i].a + submerged[i].b + submerged[i].c) / 3.0f;
            const WaterSample waterSample = sampleHydroWater(centroid);
            const float localWaterDensity = EffectiveWaterDensity(params_, waterSample.aeration);
            const Vec3 waterNormal = NormalizeOr(waterSample.normal, worldUp);
            // Reuse the signed depths used for clipping. Intersections produced by the clipper
            // sit on its approximated waterline, so their depth is exactly zero by construction.
            const float depthA = submerged[i].depthA;
            const float depthB = submerged[i].depthB;
            const float depthC = submerged[i].depthC;
            const float averageDepth = (depthA + depthB + depthC) / 3.0f;
            if (averageDepth <= 0.0f) {
                continue;
            }
            const Vec3 pressureCenter = LinearPressureCenterOrCentroid(
                submerged[i].a,
                submerged[i].b,
                submerged[i].c,
                depthA,
                depthB,
                depthC,
                centroid);

            ++lastDebug_.submergedTriangleCount;
            lastDebug_.submergedArea += area;
            lastDebug_.submergedAeration += Saturate(waterSample.aeration) * area;
            sourceSubmergedArea += area;
            submergedWeightedCentroid += centroid * area;

            const Vec3 relativeVelocity =
                PointVelocity(body, centroid, centerOfMassWorld) - waterSample.velocity;

            if (params_.addedMassScale > 0.0f) {
                const float characteristicLength =
                    Clamp(std::sqrt(area), 0.05f, std::max(params_.beam, 0.1f));
                const float verticalNormalFraction = std::abs(Dot(waterNormal, worldUp));
                const float heaveAddedMassScale =
                    1.0f +
                    (std::max(params_.addedMassHeaveMultiplier, 1.0f) - 1.0f) *
                        verticalNormalFraction *
                        verticalNormalFraction;
                const float localAddedMass =
                    localWaterDensity *
                    area *
                    characteristicLength *
                    params_.addedMassScale *
                    heaveAddedMassScale;
                addedMass.area += area;
                addedMass.mass += localAddedMass;
                addedMass.weightedNormalVelocity += Dot(relativeVelocity, waterNormal) * area;
                addedMass.weightedCentroid += centroid * area;
                addedMass.weightedWaterNormal += waterNormal * area;
            }

            if (params_.heaveDampingCoefficient > 0.0f &&
                localWaterDensity > 0.0f &&
                area > kTinyArea) {
                const float heaveSpeed = Dot(relativeVelocity, waterNormal);
                const float bottomSupport = std::max(Dot(-outwardNormal, waterNormal), 0.0f);
                const float depthSupport = SmoothStep(0.015f, 0.55f, averageDepth);
                const float panelSupport = Saturate(bottomSupport * 0.86f + depthSupport * 0.14f);
                if (std::abs(heaveSpeed) > 0.025f && panelSupport > 0.0f) {
                    Vec3 heaveDamping =
                        waterNormal *
                        (-0.5f *
                         localWaterDensity *
                         std::max(params_.heaveDampingCoefficient, 0.0f) *
                         area *
                         panelSupport *
                         std::abs(heaveSpeed) *
                         heaveSpeed);
                    if (body.mass > 0.0f && params_.heaveDampingMaxToWeight > 0.0f) {
                        const float referenceArea = std::max(
                            params_.beam * params_.waterlineLength,
                            area);
                        const float sourceShare = Saturate(area / referenceArea);
                        heaveDamping = ClampMagnitude(
                            heaveDamping,
                            body.mass * params_.gravity * params_.heaveDampingMaxToWeight * sourceShare);
                    }
                    AddCappedForceAtPoint(
                        total,
                        lastDebug_,
                        &HydroDebugState::heaveDampingForce,
                        heaveDamping,
                        centroid,
                        centerOfMassWorld,
                        params_.maxHydroForcePerStep);
                }
            }

            // Hydrostatic buoyancy. Pressure grows linearly with depth:
            // p = rho * g * h. The true pressure force acts inward along the hull
            // normal; for real-time stability we keep only its vertical resultant.
            // Vertical side faces therefore add little/no buoyancy, while bottom
            // faces support the hull. A finer hull gives a better pressure-center
            // approximation.
            const float upwardPressureFraction =
                std::max(Dot(-outwardNormal, waterNormal), 0.0f);
            const Vec3 buoyancy =
                waterNormal *
                (localWaterDensity * params_.gravity * averageDepth * area * upwardPressureFraction);
            const float buoyancyMagnitude = Length(buoyancy);
            if (buoyancyMagnitude > kTinySpeed) {
                buoyancyWeightedPoint += pressureCenter * buoyancyMagnitude;
                buoyancyWeight += buoyancyMagnitude;
            }
            AddCappedForceAtPoint(
                total,
                lastDebug_,
                &HydroDebugState::buoyancyForce,
                buoyancy,
                pressureCenter,
                centerOfMassWorld,
                params_.maxHydroForcePerStep);

            // Tangential skin friction. This damps motion along the hull without
            // incorrectly treating it as frontal drag.
            const Vec3 normalVelocity = outwardNormal * Dot(relativeVelocity, outwardNormal);
            const Vec3 tangentialVelocity = relativeVelocity - normalVelocity;
            const float tangentialSpeed = Length(tangentialVelocity);
            if (tangentialSpeed > kTinySpeed) {
                const float cf = Ittc1957FrictionCoefficient(
                    tangentialSpeed,
                    std::max(params_.waterlineLength, 0.1f),
                    params_.kinematicViscosity);
                const Vec3 viscous =
                    tangentialVelocity *
                    (-0.5f * localWaterDensity * cf * params_.viscousDragScale * area * tangentialSpeed);
                AddCappedForceAtPoint(
                    total,
                    lastDebug_,
                    &HydroDebugState::viscousDragForce,
                    viscous,
                    centroid,
                    centerOfMassWorld,
                    params_.maxHydroForcePerStep);
            }

            // Pressure drag acts normal to the hull. If the hull surface is moving
            // outward into the water (vn > 0), water pushes back inward (-normal).
            // A tiny optional suction term can resist separation on the opposite side.
            const float vn = Dot(relativeVelocity, outwardNormal);
            if (std::abs(vn) > kTinySpeed) {
                const float coefficient =
                    vn > 0.0f ? params_.pressureDragCoefficient : params_.suctionDragCoefficient;
                float effectiveCoefficient = coefficient;
                if (source.isTransomSurface &&
                    vn < 0.0f &&
                    transomVentilationBlend > 0.0f &&
                    Dot(relativeVelocity, horizontalForward) > 0.0f) {
                    const float residualScale = Clamp(
                        params_.transomVentilatedSuctionScale,
                        0.0f,
                        1.0f);
                    effectiveCoefficient *=
                        1.0f - transomVentilationBlend * (1.0f - residualScale);
                }
                if (effectiveCoefficient > 0.0f) {
                    const Vec3 pressure =
                        outwardNormal *
                        (-std::copysign(1.0f, vn) *
                         0.5f * localWaterDensity * effectiveCoefficient * area * vn * vn);
                    AddCappedForceAtPoint(
                        total,
                        lastDebug_,
                        &HydroDebugState::pressureDragForce,
                        pressure,
                        centroid,
                        centerOfMassWorld,
                        params_.maxHydroForcePerStep);

                    if (source.isPlaningSurface) {
                        planing.existingDynamicLiftUp += std::max(Dot(pressure, waterNormal), 0.0f);
                    }
                }
            }

            // Slamming approximates water-entry impact. We estimate the mass of water
            // being accelerated by this triangle as rho * area * depth, then compute
            // the force needed to reduce downward relative speed over one physics tick.
            // The force is applied after the source triangle's wetness change is known
            // so steady underwater heave does not look like repeated surface impacts.
            const float entrySpeed = std::max(-Dot(relativeVelocity, waterNormal), 0.0f);
            if (entrySpeed > 0.05f && params_.slammingStrength > 0.0f) {
                const float slammingDeadriseFactor =
                    EstimateSlammingDeadriseFactor(params_, outwardNormal, waterNormal);
                const float affectedWaterMass =
                    localWaterDensity * area * std::max(averageDepth, 0.03f);
                float slammingMagnitude =
                    affectedWaterMass *
                    entrySpeed /
                    safeDt *
                    params_.slammingStrength *
                    slammingDeadriseFactor;

                const Vec3 slamming = waterNormal * slammingMagnitude;
                if (slammingDeadriseFactor > 0.0f &&
                    slammingCandidateCount < slammingCandidates.size()) {
                    slammingCandidates[slammingCandidateCount++] =
                        SlammingCandidate{slamming, centroid, slammingDeadriseFactor};
                }
            }

            if (source.isPlaningSurface) {
                const Vec3 localA = InverseTransformPoint(body, submerged[i].a);
                const Vec3 localB = InverseTransformPoint(body, submerged[i].b);
                const Vec3 localC = InverseTransformPoint(body, submerged[i].c);
                const Vec3 localCentroid = (localA + localB + localC) / 3.0f;
                const float bottomSupport = std::max(Dot(-outwardNormal, waterNormal), 0.0f);
                const float aftContactBlend =
                    1.0f -
                    SmoothStep(
                        -params_.waterlineLength * 0.44f,
                        -params_.waterlineLength * 0.22f,
                        localCentroid.z);
                const float aftAreaWeight = area * Saturate(aftContactBlend);
                const float aftProjectedAreaWeight = aftAreaWeight * bottomSupport;
                const float fromTransom = Saturate(
                    localCentroid.z / std::max(params_.waterlineLength, 0.01f) + 0.5f);
                const float projectedAreaWeight = area * bottomSupport;

                planing.area += area;
                planing.projectedArea += area * bottomSupport;
                planing.aftArea += aftAreaWeight;
                planing.aftProjectedArea += aftProjectedAreaWeight;
                if (fromTransom < 0.34f) {
                    planing.aftProjectedArea += projectedAreaWeight * (1.0f - Saturate(aftContactBlend));
                } else if (fromTransom < 0.68f) {
                    planing.midProjectedArea += projectedAreaWeight;
                } else {
                    planing.foreProjectedArea += projectedAreaWeight;
                }
                planing.minLocalX = std::min(planing.minLocalX, std::min(localA.x, std::min(localB.x, localC.x)));
                planing.maxLocalX = std::max(planing.maxLocalX, std::max(localA.x, std::max(localB.x, localC.x)));
                planing.minLocalZ = std::min(planing.minLocalZ, std::min(localA.z, std::min(localB.z, localC.z)));
                planing.maxLocalZ = std::max(planing.maxLocalZ, std::max(localA.z, std::max(localB.z, localC.z)));
                planing.weightedLocalCentroid += localCentroid * area;
                planing.aftWeightedLocalCentroid += localCentroid * aftProjectedAreaWeight;
                planing.weightedWorldNormal += outwardNormal * area;
                planing.weightedWaterNormal += waterNormal * area;
                planing.aftWeightedWaterNormal += waterNormal * aftProjectedAreaWeight;
                planing.weightedWaterVelocity += waterSample.velocity * area;
                planing.weightedAeration += Saturate(waterSample.aeration) * area;
            }
        }

        if (sourceIndex < previousSlammingWetness_.size() &&
            sourceIndex < previousSlammingWetnessValid_.size()) {
            const float sourceWetness = source.area > kTinyArea
                ? Saturate(sourceSubmergedArea / source.area)
                : 0.0f;
            const bool hadPreviousWetness = previousSlammingWetnessValid_[sourceIndex] != 0;
            const float previousWetness = hadPreviousWetness
                ? previousSlammingWetness_[sourceIndex]
                : sourceWetness;
            const float wetnessRate =
                std::max((sourceWetness - previousWetness) / safeDt, 0.0f);
            lastDebug_.slammingWetnessRate =
                std::max(lastDebug_.slammingWetnessRate, wetnessRate);

            if (slammingCandidateCount > 0) {
                const float fullForceRate =
                    std::max(params_.slammingEntryRateForFullForce, 1.0e-4f);
                const float transientBlend = Saturate(wetnessRate / fullForceRate);
                const float steadyScale = Clamp(params_.slammingSteadySubmergedScale, 0.0f, 1.0f);
                const float slamScale = steadyScale + (1.0f - steadyScale) * transientBlend;

                for (std::size_t i = 0; i < slammingCandidateCount; ++i) {
                    const Vec3 appliedSlamming = slammingCandidates[i].force * slamScale;
                    const float appliedMagnitude = Length(appliedSlamming);
                    if (appliedMagnitude > kTinySpeed) {
                        slammingDeadriseWeightedSum +=
                            slammingCandidates[i].deadriseFactor * appliedMagnitude;
                        slammingDeadriseWeight += appliedMagnitude;
                    }
                    AddCappedForceAtPoint(
                        total,
                        lastDebug_,
                        &HydroDebugState::slammingForce,
                        appliedSlamming,
                        slammingCandidates[i].point,
                        centerOfMassWorld,
                        params_.maxHydroForcePerStep);
                }
            }

            previousSlammingWetness_[sourceIndex] = sourceWetness;
            previousSlammingWetnessValid_[sourceIndex] = std::uint8_t{1};
        }

        if (sourceIndex < previousAddedMassNormalVelocity_.size() &&
            sourceIndex < previousAddedMassValid_.size()) {
            if (addedMass.area > kTinyArea && addedMass.mass > 0.0f) {
                const float normalVelocity = addedMass.weightedNormalVelocity / addedMass.area;
                if (previousAddedMassValid_[sourceIndex] != 0) {
                    const float previousNormalVelocity = previousAddedMassNormalVelocity_[sourceIndex];
                    const float normalAcceleration = (normalVelocity - previousNormalVelocity) / safeDt;
                    const Vec3 waterNormal = NormalizeOr(addedMass.weightedWaterNormal, worldUp);
                    Vec3 addedForce = waterNormal * (-addedMass.mass * normalAcceleration);
                    if (body.mass > 0.0f && params_.addedMassMaxToWeight > 0.0f) {
                        const float referenceArea = std::max(
                            params_.beam * params_.waterlineLength,
                            addedMass.area);
                        const float sourceShare = Saturate(addedMass.area / referenceArea);
                        addedForce = ClampMagnitude(
                            addedForce,
                            body.mass * params_.gravity * params_.addedMassMaxToWeight * sourceShare);
                    }

                    AddCappedForceAtPoint(
                        total,
                        lastDebug_,
                        &HydroDebugState::addedMassForce,
                        addedForce,
                        addedMass.weightedCentroid / addedMass.area,
                        centerOfMassWorld,
                        params_.maxHydroForcePerStep);
                }

                previousAddedMassNormalVelocity_[sourceIndex] = normalVelocity;
                previousAddedMassValid_[sourceIndex] = std::uint8_t{1};
            } else {
                previousAddedMassNormalVelocity_[sourceIndex] = 0.0f;
                previousAddedMassValid_[sourceIndex] = std::uint8_t{0};
            }
        }
    }

    SprayRootAccumulator sprayRoot;
    std::vector<SectionalEntryCandidate> sectionalCandidates;
    sectionalCandidates.reserve(planingHullSections_.size());
    float rawSectionalMagnitude = 0.0f;
    float totalSectionalAddedMass = 0.0f;
    float aftKeelDepth = -1000.0f;
    float midKeelDepth = -1000.0f;
    float foreKeelDepth = -1000.0f;
    float minimumPortChineClearance = 1000.0f;
    float minimumStarboardChineClearance = 1000.0f;

    const bool useSprayRootContact =
        params_.sprayRootPlaningEnabled &&
        planingHullSections_.size() >= 4 &&
        params_.waterlineLength > 0.0f &&
        params_.gravity > 0.0f;
    const float earlyLengthFroude =
        params_.waterlineLength > 0.0f && params_.gravity > 0.0f
            ? earlyForwardSpeed / std::sqrt(params_.gravity * params_.waterlineLength)
            : 0.0f;

    if (useSprayRootContact) {
        const float minSectionZ = planingHullSections_.front().localZ;
        const float maxSectionZ = planingHullSections_.back().localZ;
        const float sectionRange = std::max(maxSectionZ - minSectionZ, 0.01f);

        for (std::size_t i = 0; i < planingHullSections_.size(); ++i) {
            const PlaningHullSectionGeometry& section = planingHullSections_[i];
            const float previousZ = i > 0
                ? planingHullSections_[i - 1].localZ
                : section.localZ;
            const float nextZ = i + 1 < planingHullSections_.size()
                ? planingHullSections_[i + 1].localZ
                : section.localZ;
            const float stripStart = i > 0 ? 0.5f * (previousZ + section.localZ) : section.localZ;
            const float stripEnd = i + 1 < planingHullSections_.size()
                ? 0.5f * (section.localZ + nextZ)
                : section.localZ;
            const float stripLength = std::max(stripEnd - stripStart, 0.0f);
            if (stripLength <= 1.0e-4f) {
                continue;
            }

            const Vec3 keelWorld = TransformPoint(body, section.keelLocal);
            const Vec3 portChineWorld = TransformPoint(body, section.portChineLocal);
            const Vec3 starboardChineWorld = TransformPoint(body, section.starboardChineLocal);
            const WaterSample keelWater = sampleLeadingEdgeWater(keelWorld);
            const WaterSample portWater = sampleLeadingEdgeWater(portChineWorld);
            const WaterSample starboardWater = sampleLeadingEdgeWater(starboardChineWorld);
            const float keelDepth = keelWater.height - keelWorld.y;
            const float portDepth = portWater.height - portChineWorld.y;
            const float starboardDepth = starboardWater.height - starboardChineWorld.y;
            const float portClearance = -portDepth;
            const float starboardClearance = -starboardDepth;
            minimumPortChineClearance = std::min(minimumPortChineClearance, portClearance);
            minimumStarboardChineClearance =
                std::min(minimumStarboardChineClearance, starboardClearance);

            const float longitudinalFraction =
                Saturate((section.localZ - minSectionZ) / sectionRange);
            if (longitudinalFraction < 0.34f) {
                aftKeelDepth = std::max(aftKeelDepth, keelDepth);
            } else if (longitudinalFraction < 0.67f) {
                midKeelDepth = std::max(midKeelDepth, keelDepth);
            } else {
                foreKeelDepth = std::max(foreKeelDepth, keelDepth);
            }

            const float contactSkin = std::max(params_.sprayRootPreContactDepth, 0.0f);
            const auto wetFraction = [&](float chineDepth) {
                const float shiftedKeelDepth = keelDepth + contactSkin;
                const float shiftedChineDepth = chineDepth + contactSkin;
                if (shiftedKeelDepth <= 0.0f) {
                    return 0.0f;
                }
                const float depthDrop = shiftedKeelDepth - shiftedChineDepth;
                if (depthDrop <= 1.0e-5f) {
                    return shiftedChineDepth >= 0.0f ? 1.0f : 0.0f;
                }
                return Saturate(shiftedKeelDepth / depthDrop);
            };
            float portFraction = wetFraction(portDepth);
            float starboardFraction = wetFraction(starboardDepth);
            const float expansion = std::max(params_.wagnerSprayRootExpansion, 1.0f);
            if (portFraction <= 0.0f && starboardFraction <= 0.0f) {
                if (i < previousSectionEntryMomentum_.size()) {
                    previousSectionEntryMomentum_[i] = 0.0f;
                    previousSectionContactValid_[i] = std::uint8_t{0};
                    sectionEntryForceState_[i] = 0.0f;
                    sectionPortSprayRootWidth_[i] = 0.0f;
                    sectionStarboardSprayRootWidth_[i] = 0.0f;
                }
                continue;
            }

            const Vec3 previousKeel = i > 0
                ? planingHullSections_[i - 1].keelLocal
                : section.keelLocal;
            const Vec3 nextKeel = i + 1 < planingHullSections_.size()
                ? planingHullSections_[i + 1].keelLocal
                : section.keelLocal;
            const Vec3 longitudinalTangent =
                NormalizeOr(nextKeel - previousKeel, Vec3::Forward());
            const Vec3 portInwardLocal = NormalizeOr(
                Cross(longitudinalTangent, section.keelLocal - section.portChineLocal),
                Vec3::Up());
            const Vec3 starboardInwardLocal = NormalizeOr(
                Cross(longitudinalTangent, section.starboardChineLocal - section.keelLocal),
                Vec3::Up());
            const Vec3 preliminaryInwardLocal = NormalizeOr(
                portInwardLocal + starboardInwardLocal,
                Vec3::Up());
            const Vec3 preliminaryInwardWorld =
                NormalizeOr(TransformDirection(body, preliminaryInwardLocal), Vec3::Up());
            const Vec3 keelRelativeVelocity =
                PointVelocity(body, keelWorld, centerOfMassWorld) - keelWater.velocity;
            const float preliminaryEntrySpeed =
                std::max(-Dot(keelRelativeVelocity, preliminaryInwardWorld), 0.0f);

            const float fullPortWidth =
                std::abs(section.portChineLocal.x - section.keelLocal.x);
            const float fullStarboardWidth =
                std::abs(section.starboardChineLocal.x - section.keelLocal.x);
            const float targetPortWidth =
                fullPortWidth * Saturate(portFraction * expansion);
            const float targetStarboardWidth =
                fullStarboardWidth * Saturate(starboardFraction * expansion);
            const float portTanBeta =
                std::max(
                    (section.portChineLocal.y - section.keelLocal.y) /
                        std::max(fullPortWidth, 0.01f),
                    0.04f);
            const float starboardTanBeta =
                std::max(
                    (section.starboardChineLocal.y - section.keelLocal.y) /
                        std::max(fullStarboardWidth, 0.01f),
                    0.04f);
            const float portGrowth =
                Pi * preliminaryEntrySpeed / (2.0f * portTanBeta) * safeDt;
            const float starboardGrowth =
                Pi * preliminaryEntrySpeed / (2.0f * starboardTanBeta) * safeDt;
            if (i < sectionPortSprayRootWidth_.size()) {
                float& portWidthState = sectionPortSprayRootWidth_[i];
                float& starboardWidthState = sectionStarboardSprayRootWidth_[i];
                portWidthState = targetPortWidth > portWidthState
                    ? std::min(targetPortWidth, portWidthState + portGrowth)
                    : targetPortWidth;
                starboardWidthState = targetStarboardWidth > starboardWidthState
                    ? std::min(targetStarboardWidth, starboardWidthState + starboardGrowth)
                    : targetStarboardWidth;
                portFraction = fullPortWidth > 1.0e-5f
                    ? Saturate(portWidthState / fullPortWidth)
                    : 0.0f;
                starboardFraction = fullStarboardWidth > 1.0e-5f
                    ? Saturate(starboardWidthState / fullStarboardWidth)
                    : 0.0f;
            } else {
                portFraction = Saturate(portFraction * expansion);
                starboardFraction = Saturate(starboardFraction * expansion);
            }

            const Vec3 portRootLocal =
                section.keelLocal + (section.portChineLocal - section.keelLocal) * portFraction;
            const Vec3 starboardRootLocal =
                section.keelLocal +
                (section.starboardChineLocal - section.keelLocal) * starboardFraction;
            const float portProjectedWidth = std::abs(portRootLocal.x - section.keelLocal.x);
            const float starboardProjectedWidth =
                std::abs(starboardRootLocal.x - section.keelLocal.x);
            const float portSurfaceWidth = Length(portRootLocal - section.keelLocal);
            const float starboardSurfaceWidth = Length(starboardRootLocal - section.keelLocal);
            const float totalSurfaceWidth = portSurfaceWidth + starboardSurfaceWidth;
            const float totalProjectedWidth = portProjectedWidth + starboardProjectedWidth;
            if (totalSurfaceWidth <= 1.0e-5f || totalProjectedWidth <= 1.0e-5f) {
                continue;
            }

            const Vec3 portCenterLocal = (section.keelLocal + portRootLocal) * 0.5f;
            const Vec3 starboardCenterLocal = (section.keelLocal + starboardRootLocal) * 0.5f;
            const Vec3 contactLocal =
                (portCenterLocal * portSurfaceWidth +
                 starboardCenterLocal * starboardSurfaceWidth) /
                totalSurfaceWidth;
            const Vec3 contactWorld = TransformPoint(body, contactLocal);
            const WaterSample contactWater = sampleLeadingEdgeWater(contactWorld);

            const Vec3 inwardLocal = NormalizeOr(
                portInwardLocal * portSurfaceWidth +
                    starboardInwardLocal * starboardSurfaceWidth,
                Vec3::Up());
            const Vec3 inwardWorld = NormalizeOr(TransformDirection(body, inwardLocal), Vec3::Up());
            const Vec3 waterNormal = NormalizeOr(contactWater.normal, Vec3::Up());
            const Vec3 relativeVelocity =
                PointVelocity(body, contactWorld, centerOfMassWorld) - contactWater.velocity;
            const float normalEntrySpeed = std::max(-Dot(relativeVelocity, inwardWorld), 0.0f);
            const float surfaceArea = totalSurfaceWidth * stripLength;
            const float projectedArea = totalProjectedWidth * stripLength;

            sprayRoot.surfaceArea += surfaceArea;
            sprayRoot.projectedArea += projectedArea;
            sprayRoot.weightedLocalCentroid += contactLocal * surfaceArea;
            sprayRoot.weightedWorldNormal += -inwardWorld * surfaceArea;
            sprayRoot.weightedWaterNormal += waterNormal * surfaceArea;
            sprayRoot.weightedWaterVelocity += contactWater.velocity * surfaceArea;
            sprayRoot.weightedAeration += Saturate(contactWater.aeration) * surfaceArea;
            sprayRoot.minLocalX = std::min(
                sprayRoot.minLocalX,
                std::min(portRootLocal.x, starboardRootLocal.x));
            sprayRoot.maxLocalX = std::max(
                sprayRoot.maxLocalX,
                std::max(portRootLocal.x, starboardRootLocal.x));
            sprayRoot.minLocalZ = std::min(sprayRoot.minLocalZ, section.localZ);
            sprayRoot.maxLocalZ = std::max(sprayRoot.maxLocalZ, section.localZ);
            sprayRoot.maxWettedBeam = std::max(sprayRoot.maxWettedBeam, totalProjectedWidth);
            sprayRoot.wettedLength += stripLength;
            if (longitudinalFraction < 0.34f) {
                sprayRoot.aftProjectedArea += projectedArea;
                sprayRoot.aftWeightedLocalCentroid += contactLocal * projectedArea;
                sprayRoot.aftWeightedWaterNormal += waterNormal * projectedArea;
            } else if (longitudinalFraction < 0.67f) {
                sprayRoot.midProjectedArea += projectedArea;
            } else {
                sprayRoot.foreProjectedArea += projectedArea;
            }

            const float localDensity = EffectiveWaterDensity(params_, contactWater.aeration);
            const float addedMass =
                Pi * 0.25f * localDensity *
                (portProjectedWidth * portProjectedWidth +
                 starboardProjectedWidth * starboardProjectedWidth) *
                stripLength;
            const float entryMomentum = addedMass * normalEntrySpeed;
            totalSectionalAddedMass += addedMass;
            if (i < previousSectionEntryMomentum_.size()) {
                const float previousMomentum =
                    previousSectionContactValid_[i] != 0
                        ? previousSectionEntryMomentum_[i]
                        : 0.0f;
                const float momentumGrowth = std::max(entryMomentum - previousMomentum, 0.0f);
                float rawMagnitude = 0.0f;
                if (earlyLengthFroude >= std::max(params_.sprayRootMinimumFroude, 0.0f) &&
                    normalEntrySpeed > 0.02f &&
                    momentumGrowth > 0.0f &&
                    params_.sectionalReentryAddedMassScale > 0.0f) {
                    rawMagnitude =
                        momentumGrowth / safeDt * params_.sectionalReentryAddedMassScale;
                }
                float appliedMagnitude = rawMagnitude;
                if (i < sectionEntryForceState_.size()) {
                    float& forceState = sectionEntryForceState_[i];
                    if (params_.sectionalReentryForceResponse > 0.0f) {
                        forceState = ApproachExponential(
                            forceState,
                            rawMagnitude,
                            params_.sectionalReentryForceResponse,
                            safeDt);
                    } else {
                        forceState = rawMagnitude;
                    }
                    appliedMagnitude = std::max(forceState, 0.0f);
                }
                if (appliedMagnitude > 0.01f) {
                    sectionalCandidates.push_back(
                        SectionalEntryCandidate{
                            inwardWorld,
                            contactWorld,
                            appliedMagnitude,
                            addedMass});
                    rawSectionalMagnitude += appliedMagnitude;
                }
                previousSectionEntryMomentum_[i] = entryMomentum;
                previousSectionContactValid_[i] = std::uint8_t{1};
            }
        }

        if (rawSectionalMagnitude > 0.0f) {
            float sectionalScale = 1.0f;
            if (body.mass > 0.0f && params_.sectionalReentryMaxToWeight > 0.0f) {
                const float maximumMagnitude =
                    body.mass * params_.gravity * params_.sectionalReentryMaxToWeight;
                sectionalScale = std::min(maximumMagnitude / rawSectionalMagnitude, 1.0f);
            }
            for (const SectionalEntryCandidate& candidate : sectionalCandidates) {
                const Vec3 force =
                    candidate.forceDirection * (candidate.rawMagnitude * sectionalScale);
                AddCappedForceAtPoint(
                    total,
                    lastDebug_,
                    &HydroDebugState::sectionalReentryForce,
                    force,
                    candidate.applicationPoint,
                    centerOfMassWorld,
                    params_.maxHydroForcePerStep);
            }
        }

        const bool highSpeedFootprint =
            earlyLengthFroude >= std::max(params_.sprayRootMinimumFroude, 0.0f) &&
            sprayRoot.projectedArea > kTinyArea &&
            sprayRoot.surfaceArea > kTinyArea;
        if (highSpeedFootprint) {
            const float existingDynamicLiftUp = planing.existingDynamicLiftUp;
            const float existingPlaningAeration = planing.area > kTinyArea
                ? Saturate(planing.weightedAeration / planing.area)
                : 0.0f;
            const float leadingEdgeAeration =
                Saturate(sprayRoot.weightedAeration / sprayRoot.surfaceArea);
            planing.area = sprayRoot.surfaceArea;
            planing.projectedArea = sprayRoot.projectedArea;
            planing.aftArea = sprayRoot.aftProjectedArea;
            planing.aftProjectedArea = sprayRoot.aftProjectedArea;
            planing.midProjectedArea = sprayRoot.midProjectedArea;
            planing.foreProjectedArea = sprayRoot.foreProjectedArea;
            planing.minLocalX = sprayRoot.minLocalX;
            planing.maxLocalX = sprayRoot.maxLocalX;
            planing.minLocalZ = sprayRoot.minLocalZ;
            planing.maxLocalZ = sprayRoot.maxLocalZ;
            planing.weightedLocalCentroid = sprayRoot.weightedLocalCentroid;
            planing.aftWeightedLocalCentroid = sprayRoot.aftWeightedLocalCentroid;
            planing.weightedWorldNormal = sprayRoot.weightedWorldNormal;
            planing.weightedWaterNormal = sprayRoot.weightedWaterNormal;
            planing.aftWeightedWaterNormal = sprayRoot.aftWeightedWaterNormal;
            planing.weightedWaterVelocity = sprayRoot.weightedWaterVelocity;
            planing.weightedAeration =
                std::max(existingPlaningAeration, leadingEdgeAeration) * sprayRoot.surfaceArea;
            planing.existingDynamicLiftUp = existingDynamicLiftUp;
        }
    }

    lastDebug_.aftKeelDepth = aftKeelDepth;
    lastDebug_.midKeelDepth = midKeelDepth;
    lastDebug_.foreKeelDepth = foreKeelDepth;
    lastDebug_.portChineClearance = minimumPortChineClearance;
    lastDebug_.starboardChineClearance = minimumStarboardChineClearance;
    lastDebug_.maximumHullSideImmersion = std::max(
        std::max(-minimumPortChineClearance, -minimumStarboardChineClearance),
        0.0f);
    lastDebug_.sprayRootWettedBeam = sprayRoot.maxWettedBeam;
    lastDebug_.sprayRootWettedLength = sprayRoot.projectedArea > kTinyArea
        ? sprayRoot.wettedLength
        : 0.0f;
    lastDebug_.sprayRootProjectedArea = sprayRoot.projectedArea;
    lastDebug_.sectionalAddedMass = totalSectionalAddedMass;
    lastDebug_.visualPhysicsWaterlineError = params_.visualPhysicsWaterlineError;

    if (lastDebug_.submergedArea > kTinyArea) {
        lastDebug_.submergedCentroidWorld = submergedWeightedCentroid / lastDebug_.submergedArea;
        lastDebug_.submergedAeration = Saturate(lastDebug_.submergedAeration / lastDebug_.submergedArea);
    }
    if (buoyancyWeight > kTinySpeed) {
        lastDebug_.centerOfBuoyancyWorld = buoyancyWeightedPoint / buoyancyWeight;
    }
    if (slammingDeadriseWeight > kTinySpeed) {
        lastDebug_.slammingDeadriseFactor =
            slammingDeadriseWeightedSum / slammingDeadriseWeight;
    }

    const Vec3 groundHorizontalVelocity = ProjectOnPlane(body.linearVelocity, worldUp);
    Vec3 referenceWaterVelocity = centerWaterSample.velocity;
    if (lastDebug_.submergedArea > kTinyArea) {
        referenceWaterVelocity = sampleHydroWater(lastDebug_.submergedCentroidWorld).velocity;
    }
    lastDebug_.waterReferenceVelocity = referenceWaterVelocity;

    const Vec3 relativeHorizontalVelocity =
        ProjectOnPlane(body.linearVelocity - referenceWaterVelocity, worldUp);
    const float horizontalThroughWaterSpeed = Length(relativeHorizontalVelocity);
    lastDebug_.horizontalThroughWaterVelocity = relativeHorizontalVelocity;
    lastDebug_.speedThroughWater = horizontalThroughWaterSpeed;
    const float forwardSpeed = std::max(Dot(relativeHorizontalVelocity, horizontalForward), 0.0f);
    if (horizontalThroughWaterSpeed > kTinySpeed) {
        const Vec3 pathDirection = relativeHorizontalVelocity / horizontalThroughWaterSpeed;
        lastDebug_.waveEncounterPathSlope =
            lastDebug_.waveForwardSlope * Dot(pathDirection, horizontalForward) +
            lastDebug_.waveLateralSlope * Dot(pathDirection, horizontalRight);
        lastDebug_.waveClimbSlope = std::max(lastDebug_.waveEncounterPathSlope, 0.0f);
    }
    lastDebug_.speed = forwardSpeed;
    lastDebug_.speedOverGround = Length(groundHorizontalVelocity);
    const float signedForwardSpeed = Dot(relativeHorizontalVelocity, horizontalForward);
    const float signedLateralSpeed = Dot(relativeHorizontalVelocity, horizontalRight);
    if (LengthSquared(relativeHorizontalVelocity) > 0.0025f) {
        lastDebug_.slipAngleDegrees =
            Degrees(std::atan2(signedLateralSpeed, std::max(std::abs(signedForwardSpeed), 0.10f)));
    }
    if (params_.waterlineLength > 0.0f && params_.gravity > 0.0f) {
        lastDebug_.lengthFroude = forwardSpeed / std::sqrt(params_.gravity * params_.waterlineLength);
    }
    float planingForwardSpeed = forwardSpeed;
    Vec3 planingRelativeHorizontalVelocity = relativeHorizontalVelocity;
    if (planing.area > kTinyArea) {
        const Vec3 planingWaterVelocity = planing.weightedWaterVelocity / planing.area;
        planingRelativeHorizontalVelocity =
            ProjectOnPlane(body.linearVelocity - planingWaterVelocity, worldUp);
        planingForwardSpeed = std::max(Dot(planingRelativeHorizontalVelocity, horizontalForward), 0.0f);
    }
    lastDebug_.planingSpeed = planingForwardSpeed;
    if (params_.waterlineLength > 0.0f && params_.gravity > 0.0f) {
        lastDebug_.planingLengthFroude =
            planingForwardSpeed / std::sqrt(params_.gravity * params_.waterlineLength);
    }
    lastDebug_.planingExistingDynamicLiftUp = planing.existingDynamicLiftUp;
    if (planing.area > kTinyArea) {
        lastDebug_.planingAeration = Saturate(planing.weightedAeration / planing.area);
    }
    const float submergedWaterDensity =
        EffectiveWaterDensity(params_, lastDebug_.submergedAeration);
    const float planingWaterDensity =
        EffectiveWaterDensity(params_, lastDebug_.planingAeration);
    const float planingDynamicPressure =
        0.5f * planingWaterDensity * planingForwardSpeed * planingForwardSpeed;
    const float requiredPressurePatchArea =
        body.mass > 0.0f && params_.gravity > 0.0f && planingDynamicPressure > kTinySpeed
            ? body.mass * params_.gravity /
                (planingDynamicPressure *
                 std::max(params_.sprayRootReferenceLiftCoefficient, 0.01f))
            : std::max(params_.beam * params_.waterlineLength, 0.01f);
    lastDebug_.planingDynamicPressure = planingDynamicPressure;

    // A planing bottom that skips free of the surface or runs through aerated
    // whitewater does not instantly regain clean, attached pressure. Track that
    // disturbed-flow state separately from the instantaneous triangle contact
    // so wave re-entry and porpoising do not produce digital Savitsky lift.
    if (params_.beam > 0.0f && params_.waterlineLength > 0.0f) {
        const float planingBlend = SmoothStep(
            params_.planingStartFroude,
            params_.planingFullFroude,
            lastDebug_.planingLengthFroude);
        const float referencePlaningArea =
            std::max(params_.beam * params_.waterlineLength, 0.01f);
        lastDebug_.planingAreaRatio =
            Saturate(planing.projectedArea / referencePlaningArea);
        const float requiredAreaRatio =
            requiredPressurePatchArea / referencePlaningArea;
        const float ventilationFullAreaRatio = params_.sprayRootPlaningEnabled
            ? std::max(requiredAreaRatio * 0.12f, 1.0e-5f)
            : std::max(std::min(
                  params_.planingVentilationFullAreaRatio,
                  params_.planingVentilationCleanAreaRatio), 0.0f);
        const float ventilationCleanAreaRatio = params_.sprayRootPlaningEnabled
            ? std::max(
                  requiredAreaRatio * std::max(params_.sprayRootFullSupportFraction, 0.20f),
                  ventilationFullAreaRatio + 1.0e-4f)
            : std::max(std::max(
                  params_.planingVentilationFullAreaRatio,
                  params_.planingVentilationCleanAreaRatio), ventilationFullAreaRatio + 1.0e-4f);
        const float intermittentContactVentilation =
            (1.0f - SmoothStep(
                ventilationFullAreaRatio,
                ventilationCleanAreaRatio,
                lastDebug_.planingAreaRatio)) *
            planingBlend;
        const float aeratedContactVentilation =
            Saturate(lastDebug_.planingAeration) * planingBlend;
        const float targetPlaningVentilation =
            Saturate(std::max(intermittentContactVentilation, aeratedContactVentilation));
        const float response = targetPlaningVentilation > planingVentilation_
            ? params_.planingVentilationAttackRate
            : params_.planingVentilationRecoveryRate;
        planingVentilation_ = ApproachExponential(
            planingVentilation_,
            targetPlaningVentilation,
            response,
            safeDt);
        planingVentilation_ = Saturate(planingVentilation_);
    } else {
        planingVentilation_ = 0.0f;
    }
    lastDebug_.planingVentilation = planingVentilation_;
    bool planingLiftStateUpdated = false;
    bool planingCenterOfPressureStateUpdated = false;

    if (params_.sternReentryPitchDampingScale > 0.0f &&
        params_.sternReentryPitchDampingMaxToWeight > 0.0f &&
        planing.aftProjectedArea > kTinyArea &&
        planingForwardSpeed > 0.5f &&
        params_.beam > 0.0f &&
        params_.waterlineLength > 0.0f &&
        params_.waterDensity > 0.0f) {
        const Vec3 omegaLocal = body.orientation.Conjugate().Rotate(body.angularVelocity);
        const float bowDownPitchRate = std::max(omegaLocal.x, 0.0f);
        const float referencePlaningArea = std::max(params_.beam * params_.waterlineLength, 0.01f);
        const float aftAreaRatio = Saturate(planing.aftProjectedArea / referencePlaningArea);
        const float aftContactBlend = SmoothStep(
            params_.sternReentryAftAreaFullRatio * 0.15f,
            std::max(params_.sternReentryAftAreaFullRatio, 1.0e-4f),
            aftAreaRatio);
        const float speedBlend = SmoothStep(
            params_.planingFullFroude,
            std::max(params_.airedOutStartFroude, params_.planingFullFroude + 0.1f),
            lastDebug_.planingLengthFroude);
        const float pitchRateTipSpeed =
            bowDownPitchRate * std::max(params_.waterlineLength * 0.5f, 0.1f);
        const float pitchRateBlend = Saturate(
            pitchRateTipSpeed / std::max(planingForwardSpeed, 1.0f));
        const float reentryBlend = aftContactBlend * speedBlend * pitchRateBlend;
        if (reentryBlend > 0.0f) {
            const float dynamicPressure =
                0.5f * planingWaterDensity * planingForwardSpeed * planingForwardSpeed;
            float dampingMagnitude =
                dynamicPressure *
                planing.aftProjectedArea *
                std::max(params_.sternReentryPitchDampingScale, 0.0f) *
                reentryBlend;
            if (body.mass > 0.0f) {
                dampingMagnitude = std::min(
                    dampingMagnitude,
                    body.mass * params_.gravity * params_.sternReentryPitchDampingMaxToWeight);
            }
            const Vec3 aftLocal =
                planing.aftWeightedLocalCentroid / std::max(planing.aftProjectedArea, kTinyArea);
            const Vec3 aftWorld = TransformPoint(body, aftLocal);
            const Vec3 dampingNormal =
                NormalizeOr(planing.aftWeightedWaterNormal, Vec3::Up());
            const Vec3 aftDampingForce = dampingNormal * (-dampingMagnitude);
            AddCappedForceAtPoint(
                total,
                lastDebug_,
                &HydroDebugState::sternReentryPitchDampingForce,
                aftDampingForce,
                aftWorld,
                centerOfMassWorld,
                params_.maxHydroForcePerStep);
            total.AddForceAtPoint(-aftDampingForce, centerOfMassWorld, centerOfMassWorld);
        }
    }

    // Crossflow/lateral hull resistance. In a turn, a real hull does not slide
    // sideways freely: chines, keel, immersed sides, and bottom crossflow shed
    // energy and create speed loss. This term complements triangle pressure drag,
    // which can be too weak once a planing hull is mostly riding on bottom faces.
    if (lastDebug_.submergedArea > kTinyArea &&
        params_.lateralDragCoefficient > 0.0f &&
        params_.lateralDragAreaScale > 0.0f &&
        params_.waterDensity > 0.0f) {
        const float lateralSpeed = Dot(relativeHorizontalVelocity, horizontalRight);
        if (std::abs(lateralSpeed) > 0.05f) {
            const float referenceArea =
                lastDebug_.submergedArea *
                std::max(params_.lateralDragAreaScale, 0.0f);
            Vec3 lateralDrag =
                horizontalRight *
                (-0.5f *
                 submergedWaterDensity *
                 params_.lateralDragCoefficient *
                 referenceArea *
                 std::abs(lateralSpeed) *
                 lateralSpeed);
            if (body.mass > 0.0f && params_.lateralDragMaxToWeight > 0.0f) {
                lateralDrag = ClampMagnitude(
                    lateralDrag,
                    body.mass * params_.gravity * params_.lateralDragMaxToWeight);
            }

            AddCappedForceAtPoint(
                total,
                lastDebug_,
                &HydroDebugState::lateralDragForce,
                lateralDrag,
                submergedWeightedCentroid / lastDebug_.submergedArea,
                centerOfMassWorld,
                params_.maxHydroForcePerStep);
        }
    }

    // Keel/skeg-like lateral plane. Broad lateral drag damps sideslip at the
    // submerged centroid, and configured HydroControlSurface entries model
    // explicit rudders/fins. This optional hull term adds the missing directional
    // stability of a keel or immersed centerline/skeg surface, especially during
    // displacement and semi-planing speeds before hard chines fully load.
    if (params_.keelLateralArea > 0.0f &&
        params_.keelLateralLiftSlope > 0.0f &&
        params_.waterDensity > 0.0f) {
        const Vec3 keelWorld = TransformPoint(body, params_.keelLateralCenterLocalPosition);
        const WaterSample keelWater = sampleHydroWater(keelWorld);
        const Vec3 keelWaterNormal = NormalizeOr(keelWater.normal, worldUp);
        const float submersionDepth = std::max(keelWater.height - keelWorld.y, 0.0f);
        const float keelSubmersion = Saturate(
            submersionDepth / std::max(params_.keelLateralFullSubmersionDepth, 0.01f));
        lastDebug_.keelLateralSubmersion = keelSubmersion;

        const float planingBlend = SmoothStep(
            params_.planingStartFroude,
            params_.planingFullFroude,
            lastDebug_.planingLengthFroude);
        const float planingRelief =
            1.0f - planingBlend * Clamp(params_.keelLateralPlaningRelief, 0.0f, 1.0f);
        if (keelSubmersion > 0.0f && planingRelief > 0.0f) {
            const Vec3 keelRelativeVelocity =
                PointVelocity(body, keelWorld, centerOfMassWorld) - keelWater.velocity;
            const Vec3 keelHorizontalVelocity = ProjectOnPlane(keelRelativeVelocity, keelWaterNormal);
            const float keelSpeed = Length(keelHorizontalVelocity);
            if (keelSpeed > 0.10f) {
                const Vec3 keelForward =
                    NormalizeOr(ProjectOnPlane(bodyForward, keelWaterNormal), horizontalForward);
                const Vec3 keelRight =
                    NormalizeOr(ProjectOnPlane(bodyRight, keelWaterNormal), horizontalRight);
                const float lateralSpeed = Dot(keelHorizontalVelocity, keelRight);
                const float axialSpeed = Dot(keelHorizontalVelocity, keelForward);
                const float slipAngle =
                    std::atan2(lateralSpeed, std::max(std::abs(axialSpeed), 0.35f));
                lastDebug_.keelLateralAngleDegrees = Degrees(slipAngle);

                if (std::abs(lateralSpeed) > 0.03f) {
                    const float localWaterDensity =
                        EffectiveWaterDensity(params_, keelWater.aeration);
                    const float dynamicPressure = 0.5f * localWaterDensity * keelSpeed * keelSpeed;
                    const float liftCoefficient =
                        Clamp(
                            params_.keelLateralLiftSlope * slipAngle,
                            -std::max(params_.keelLateralMaxCoefficient, 0.0f),
                            std::max(params_.keelLateralMaxCoefficient, 0.0f));
                    const float liftMagnitude =
                        dynamicPressure *
                        params_.keelLateralArea *
                        std::abs(liftCoefficient) *
                        keelSubmersion *
                        planingRelief;
                    const float dragCoefficient =
                        std::max(params_.keelLateralDragCoefficient, 0.0f) +
                        std::max(params_.keelLateralInducedDragScale, 0.0f) *
                            liftCoefficient *
                            liftCoefficient;
                    const float dragMagnitude =
                        dynamicPressure *
                        params_.keelLateralArea *
                        dragCoefficient *
                        keelSubmersion *
                        planingRelief;

                    Vec3 keelForce =
                        keelRight * (-std::copysign(liftMagnitude, lateralSpeed)) -
                        NormalizeOr(keelHorizontalVelocity, keelForward) * dragMagnitude;
                    if (body.mass > 0.0f && params_.keelLateralMaxToWeight > 0.0f) {
                        keelForce = ClampMagnitude(
                            keelForce,
                            body.mass * params_.gravity * params_.keelLateralMaxToWeight);
                    }

                    AddCappedForceAtPoint(
                        total,
                        lastDebug_,
                        &HydroDebugState::keelLateralForce,
                        keelForce,
                        keelWorld,
                        centerOfMassWorld,
                        params_.maxHydroForcePerStep);
                }
            }
        }
    }

    // Hard chines and lifting strakes add localized side bite once a planing
    // hull starts to slide or carve. The broad lateral-drag term above damps
    // sideslip through the whole wetted area; this rail term applies a smaller,
    // more localized force at the loaded outboard planing edge, so it produces
    // realistic yaw/roll moments and a bit of extra stern/edge lift in turns.
    if (planing.area > kTinyArea &&
        params_.chineRailWidth > 0.0f &&
        params_.chineRailGripCoefficient > 0.0f &&
        params_.waterDensity > 0.0f &&
        planingForwardSpeed > 0.5f) {
        const float lateralSpeed = Dot(planingRelativeHorizontalVelocity, horizontalRight);
        const float planingHorizontalSpeed = Length(planingRelativeHorizontalVelocity);
        const float slipRatio =
            planingHorizontalSpeed > 0.1f ? std::abs(lateralSpeed) / planingHorizontalSpeed : 0.0f;
        const float planingBlend = SmoothStep(
            params_.planingStartFroude,
            params_.planingFullFroude,
            lastDebug_.planingLengthFroude);
        if (std::abs(lateralSpeed) > 0.05f && slipRatio > 0.01f && planingBlend > 0.0f) {
            const float wettedLength = std::max(planing.maxLocalZ - planing.minLocalZ, 0.0f);
            const float wettedHalfBeam = std::max(
                std::max(std::abs(planing.minLocalX), std::abs(planing.maxLocalX)),
                params_.beam * 0.35f);
            if (wettedLength > 0.05f && wettedHalfBeam > 0.05f) {
                const float railArea =
                    wettedLength * Clamp(params_.chineRailWidth, 0.0f, params_.beam * 0.35f);
                const float dynamicPressure =
                    0.5f * planingWaterDensity * planingHorizontalSpeed * planingHorizontalSpeed;
                const float sideMagnitude =
                    dynamicPressure *
                    railArea *
                    params_.chineRailGripCoefficient *
                    Saturate(slipRatio) *
                    planingBlend;
                const float liftMagnitude =
                    sideMagnitude * std::max(params_.chineRailLiftScale, 0.0f);
                const float dragMagnitude =
                    sideMagnitude * std::max(params_.chineRailDragScale, 0.0f);
                const Vec3 planingWaterNormal =
                    NormalizeOr(planing.weightedWaterNormal, NormalizeOr(centerWaterSample.normal, worldUp));
                const Vec3 planingFlowDirection =
                    NormalizeOr(planingRelativeHorizontalVelocity, horizontalForward);

                Vec3 railForce =
                    horizontalRight * (-std::copysign(sideMagnitude, lateralSpeed)) +
                    planingWaterNormal * liftMagnitude -
                    planingFlowDirection * dragMagnitude;
                if (body.mass > 0.0f && params_.chineRailMaxToWeight > 0.0f) {
                    railForce = ClampMagnitude(
                        railForce,
                        body.mass * params_.gravity * params_.chineRailMaxToWeight);
                }

                const float loadedSideSign = lateralSpeed >= 0.0f ? 1.0f : -1.0f;
                const Vec3 averageLocal = planing.weightedLocalCentroid / planing.area;
                const Vec3 railLocal(
                    loadedSideSign * wettedHalfBeam,
                    averageLocal.y,
                    planing.minLocalZ + wettedLength * 0.38f);
                const Vec3 railWorld = TransformPoint(body, railLocal);
                AddCappedForceAtPoint(
                    total,
                    lastDebug_,
                    &HydroDebugState::chineRailForce,
                    railForce,
                    railWorld,
                    centerOfMassWorld,
                    params_.maxHydroForcePerStep);
                lastDebug_.chineRailEngagement =
                    std::max(lastDebug_.chineRailEngagement, Saturate(slipRatio * planingBlend * 4.0f));
            }
        }
    }

    // Hydrodynamic angular damping. The sample simulator has a tiny numerical
    // angular damping term, but a real boat gets most attitude damping from
    // water loads on wetted surfaces. Through-water flow, including sideslip and
    // cross-current, changes the local angle of attack over a length-scale lever;
    // roll rates are damped mostly by beam and immersed chine/bottom area. This
    // keeps porpoising and roll/yaw ringing under hydrodynamic control in
    // production engines too.
    if (lastDebug_.submergedArea > kTinyArea &&
        horizontalThroughWaterSpeed > 0.10f &&
        params_.waterDensity > 0.0f &&
        (params_.hydrodynamicPitchDampingCoefficient > 0.0f ||
         params_.hydrodynamicYawDampingCoefficient > 0.0f ||
         params_.hydrodynamicRollDampingCoefficient > 0.0f)) {
        const float dampingArea = planing.area > kTinyArea
            ? planing.area
            : lastDebug_.submergedArea * 0.35f;
        const float speedForDamping = std::max(horizontalThroughWaterSpeed, 0.5f);
        const float lengthLever = std::max(params_.waterlineLength, 0.1f);
        const float beamLever = std::max(params_.beam, 0.1f);
        const Vec3 omegaLocal = body.orientation.Conjugate().Rotate(body.angularVelocity);

        Vec3 dampingLocal;
        dampingLocal.x =
            -omegaLocal.x *
            0.5f *
            submergedWaterDensity *
            speedForDamping *
            dampingArea *
            lengthLever *
            lengthLever *
            std::max(params_.hydrodynamicPitchDampingCoefficient, 0.0f);
        dampingLocal.y =
            -omegaLocal.y *
            0.5f *
            submergedWaterDensity *
            speedForDamping *
            dampingArea *
            lengthLever *
            lengthLever *
            std::max(params_.hydrodynamicYawDampingCoefficient, 0.0f);
        dampingLocal.z =
            -omegaLocal.z *
            0.5f *
            submergedWaterDensity *
            speedForDamping *
            dampingArea *
            beamLever *
            beamLever *
            std::max(params_.hydrodynamicRollDampingCoefficient, 0.0f);

        Vec3 dampingWorld = TransformDirection(body, dampingLocal);
        if (body.mass > 0.0f && params_.hydrodynamicAngularDampingMaxToWeightLever > 0.0f) {
            dampingWorld = ClampMagnitude(
                dampingWorld,
                body.mass *
                    params_.gravity *
                    std::max(lengthLever, beamLever) *
                    params_.hydrodynamicAngularDampingMaxToWeightLever);
        }

        if (IsFinite(dampingWorld)) {
            total.torque += dampingWorld;
            lastDebug_.hydrodynamicDampingTorque += dampingWorld;
        }
    }

    // Apparent-wind loads. At planing speeds, the hull/deck/crew package sees
    // meaningful aerodynamic drag, and crosswind can create a side load above
    // the waterline. This is intentionally compact: forward and side projected
    // areas are tunable, and wind comes from the same environment sampler as
    // water height/current so gameplay and tests stay deterministic.
    if (params_.airDensity > 0.0f &&
        params_.aerodynamicMaxToWeight > 0.0f &&
        (params_.aerodynamicDragCoefficient > 0.0f ||
         params_.aerodynamicSideCoefficient > 0.0f)) {
        const Vec3 aeroPoint = TransformPoint(body, params_.aerodynamicCenterLocalPosition);
        const WaterSample airSample = water.Sample(aeroPoint);
        lastDebug_.airReferenceVelocity = airSample.windVelocity;
        const Vec3 apparentWindVelocity =
            PointVelocity(body, aeroPoint, centerOfMassWorld) - airSample.windVelocity;
        lastDebug_.horizontalAirRelativeVelocity = ProjectOnPlane(apparentWindVelocity, worldUp);
        lastDebug_.airRelativeSpeed = Length(lastDebug_.horizontalAirRelativeVelocity);
        const float forwardAirSpeed = Dot(apparentWindVelocity, horizontalForward);
        const float sideAirSpeed = Dot(apparentWindVelocity, horizontalRight);

        Vec3 aerodynamic = Vec3::Zero();
        if (params_.aerodynamicDragCoefficient > 0.0f &&
            params_.aerodynamicFrontalArea > 0.0f &&
            std::abs(forwardAirSpeed) > 0.05f) {
            aerodynamic +=
                horizontalForward *
                (-0.5f *
                 params_.airDensity *
                 params_.aerodynamicDragCoefficient *
                 params_.aerodynamicFrontalArea *
                 std::abs(forwardAirSpeed) *
                 forwardAirSpeed);
        }

        if (params_.aerodynamicSideCoefficient > 0.0f &&
            params_.aerodynamicSideArea > 0.0f &&
            std::abs(sideAirSpeed) > 0.05f) {
            aerodynamic +=
                horizontalRight *
                (-0.5f *
                 params_.airDensity *
                 params_.aerodynamicSideCoefficient *
                 params_.aerodynamicSideArea *
                 std::abs(sideAirSpeed) *
                 sideAirSpeed);
        }

        if (body.mass > 0.0f) {
            aerodynamic = ClampMagnitude(
                aerodynamic,
                body.mass * params_.gravity * params_.aerodynamicMaxToWeight);
        }

        AddCappedForceAtPoint(
            total,
            lastDebug_,
            &HydroDebugState::aerodynamicForce,
            aerodynamic,
            aeroPoint,
            centerOfMassWorld,
            params_.maxHydroForcePerStep);
    }

    if (params_.bowGroundEffectScale > 0.0f &&
        params_.bowGroundEffectMaxToWeight > 0.0f &&
        params_.airDensity > 0.0f &&
        params_.beam > 0.0f &&
        params_.waterlineLength > 0.0f &&
        body.mass > 0.0f) {
        const Vec3 bowLocal(
            0.0f,
            params_.bowGroundEffectProbeHeight,
            params_.waterlineLength * 0.43f);
        const Vec3 bowWorld = TransformPoint(body, bowLocal);
        const WaterSample bowWater = sampleHydroWater(bowWorld);
        const Vec3 bowWaterNormal = NormalizeOr(bowWater.normal, worldUp);
        const float clearance = bowWorld.y - bowWater.height;
        const float startClearance =
            std::max(params_.bowGroundEffectStartClearance, params_.bowGroundEffectFullClearance + 0.01f);
        const float clearanceBlend =
            1.0f -
            SmoothStep(
                std::max(params_.bowGroundEffectFullClearance, 0.0f),
                startClearance,
                clearance);
        if (clearance > -0.20f && clearanceBlend > 0.0f) {
            const Vec3 bowRelativeToWater =
                PointVelocity(body, bowWorld, centerOfMassWorld) - bowWater.velocity;
            const float bowEntrySpeed = std::max(-Dot(bowRelativeToWater, bowWaterNormal), 0.0f);
            const float entryBlend = SmoothStep(0.20f, 2.8f, bowEntrySpeed);
            const float speedBlend = SmoothStep(
                params_.planingFullFroude,
                std::max(params_.airedOutStartFroude, params_.planingFullFroude + 0.1f),
                lastDebug_.planingLengthFroude);
            const Vec3 apparentBowAir =
                PointVelocity(body, bowWorld, centerOfMassWorld) - bowWater.windVelocity;
            const float bowAirSpeed =
                Length(ProjectOnPlane(apparentBowAir, bowWaterNormal));
            const float dynamicPressure =
                0.5f * params_.airDensity * bowAirSpeed * bowAirSpeed;
            const float cushionArea =
                params_.beam * params_.waterlineLength * 0.32f;
            float cushionMagnitude =
                dynamicPressure *
                cushionArea *
                std::max(params_.bowGroundEffectScale, 0.0f) *
                clearanceBlend *
                entryBlend *
                speedBlend;
            cushionMagnitude = std::min(
                cushionMagnitude,
                body.mass * params_.gravity * params_.bowGroundEffectMaxToWeight);
            const Vec3 cushion = bowWaterNormal * cushionMagnitude;
            AddCappedForceAtPoint(
                total,
                lastDebug_,
                &HydroDebugState::bowGroundEffectForce,
                cushion,
                bowWorld,
                centerOfMassWorld,
                params_.maxHydroForcePerStep);
        }
    }

    // Wave-making resistance is mostly a displacement and semi-displacement
    // effect: the hull spends energy building a bow/stern wave system. The
    // force is not a viscous boundary-layer term, so it is applied separately
    // from per-triangle skin friction and pressure drag. Once the boat planes,
    // the wetted length shrinks and this resistance drops sharply.
    if (forwardSpeed > kTinySpeed &&
        lastDebug_.submergedArea > kTinyArea &&
        params_.waterDensity > 0.0f) {
        const float waveDragCoefficient =
            EstimateWaveResistanceCoefficient(
                params_,
                lastDebug_.lengthFroude,
                lastDebug_.planingLengthFroude);
        lastDebug_.waveResistanceDragCoefficient = waveDragCoefficient;

        if (waveDragCoefficient > 0.0f) {
            const float dynamicPressure = 0.5f * submergedWaterDensity * forwardSpeed * forwardSpeed;
            const float referenceArea = std::max(
                lastDebug_.submergedArea,
                params_.beam * params_.waterlineLength * 0.03f);
            float dragMagnitude = dynamicPressure * referenceArea * waveDragCoefficient;
            if (body.mass > 0.0f && params_.waveResistanceMaxToWeight > 0.0f) {
                dragMagnitude = std::min(
                    dragMagnitude,
                    body.mass * params_.gravity * params_.waveResistanceMaxToWeight);
            }

            const Vec3 waveResistanceDirection =
                NormalizeOr(relativeHorizontalVelocity, horizontalForward);
            const Vec3 resistance = waveResistanceDirection * (-dragMagnitude);
            const Vec3 applicationPoint = submergedWeightedCentroid / lastDebug_.submergedArea;
            AddCappedForceAtPoint(
                total,
                lastDebug_,
                &HydroDebugState::waveResistanceForce,
                resistance,
                applicationPoint,
                centerOfMassWorld,
                params_.maxHydroForcePerStep);
        }
    }

    // Added resistance while climbing wave faces. The per-triangle model reacts
    // to water height and orbital velocity, but a speedboat in open water also
    // loses forward energy as the hull repeatedly drives uphill into finite
    // wave slopes. This bounded term uses the same footprint probes as the
    // encounter telemetry and applies only when the boat's through-water path
    // has a positive local height gradient.
    if (horizontalThroughWaterSpeed > kTinySpeed &&
        lastDebug_.submergedArea > kTinyArea &&
        params_.waterDensity > 0.0f &&
        params_.waveSlopeResistanceScale > 0.0f) {
        if (lastDebug_.waveClimbSlope > 1.0e-4f) {
            const Vec3 pathDirection = relativeHorizontalVelocity / horizontalThroughWaterSpeed;
            const float dynamicPressure =
                0.5f *
                submergedWaterDensity *
                horizontalThroughWaterSpeed *
                horizontalThroughWaterSpeed;
            const float referenceArea = std::max(
                lastDebug_.submergedArea,
                params_.beam * params_.waterlineLength * 0.04f);
            float dragMagnitude =
                dynamicPressure *
                referenceArea *
                params_.waveSlopeResistanceScale *
                lastDebug_.waveClimbSlope *
                lastDebug_.waveClimbSlope;

            if (body.mass > 0.0f && params_.waveSlopeResistanceMaxToWeight > 0.0f) {
                dragMagnitude = std::min(
                    dragMagnitude,
                    body.mass * params_.gravity * params_.waveSlopeResistanceMaxToWeight);
            }

            const Vec3 resistance = pathDirection * (-dragMagnitude);
            const Vec3 applicationPoint = submergedWeightedCentroid / lastDebug_.submergedArea;
            AddCappedForceAtPoint(
                total,
                lastDebug_,
                &HydroDebugState::waveSlopeResistanceForce,
                resistance,
                applicationPoint,
                centerOfMassWorld,
                params_.maxHydroForcePerStep);
        }
    }

    // Bow wave impact / green-water resistance. Wave-slope resistance above is
    // a smooth whole-hull energy loss. This term is localized at the forebody
    // and only appears when the boat is moving forward into a steep rising
    // local bow face and the bow probe is just starting to meet that water.
    // It adds aft impulse plus a smaller upward component at the bow, producing
    // speed loss and a natural bow-up moment without directly setting pitch.
    if (forwardSpeed > kTinySpeed &&
        horizontalThroughWaterSpeed > kTinySpeed &&
        body.mass > 0.0f &&
        params_.gravity > 0.0f &&
        params_.waterDensity > 0.0f &&
        params_.beam > 0.0f &&
        params_.waterlineLength > 0.0f &&
        params_.bowImpactScale > 0.0f) {
        const float fullFroude = std::max(
            params_.bowImpactFullFroude,
            params_.bowImpactStartFroude + 0.01f);
        const float speedBlend = SmoothStep(
            params_.bowImpactStartFroude,
            fullFroude,
            lastDebug_.lengthFroude);
        if (speedBlend > 0.0f) {
            const float halfLength = params_.waterlineLength * 0.5f;
            const Vec3 bowLocal(0.0f, params_.bowImpactProbeHeight, halfLength * 0.96f);
            const Vec3 bowWorld = TransformPoint(body, bowLocal);
            const WaterSample bowWater = sampleHydroWater(bowWorld);
            const float bowWaterDensity = EffectiveWaterDensity(params_, bowWater.aeration);
            const Vec3 waterNormal =
                NormalizeOr(bowWater.normal, NormalizeOr(centerWaterSample.normal, worldUp));
            const Vec3 pathDirection = relativeHorizontalVelocity / horizontalThroughWaterSpeed;
            const float localBowClimbSlope = std::max(
                -Dot(waterNormal, pathDirection) /
                    std::max(Dot(waterNormal, worldUp), 0.10f),
                0.0f);
            const float impactSlope = std::max(lastDebug_.waveClimbSlope, localBowClimbSlope);
            const float fullSlope = std::max(
                params_.bowImpactFullSlope,
                params_.bowImpactStartSlope + 0.01f);
            const float slopeBlend = SmoothStep(
                params_.bowImpactStartSlope,
                fullSlope,
                impactSlope);
            const float bowDepth = bowWater.height - bowWorld.y;
            const float startDepth = params_.bowImpactStartDepth;
            const float fullDepth = std::max(params_.bowImpactFullDepth, startDepth + 0.01f);
            const float faceBlend = SmoothStep(startDepth, fullDepth, bowDepth);
            const float responseBlend = Saturate(slopeBlend * speedBlend * faceBlend);

            if (responseBlend > 0.0f) {
                const float dynamicPressure =
                    0.5f * bowWaterDensity * forwardSpeed * forwardSpeed;
                const float faceDepth =
                    Clamp(
                        bowDepth - startDepth,
                        0.0f,
                        std::max(fullDepth - startDepth, 0.20f));
                const float referenceArea = std::max(
                    params_.beam * faceDepth,
                    params_.beam * params_.waterlineLength * 0.02f);
                float impactMagnitude =
                    dynamicPressure *
                    referenceArea *
                    params_.bowImpactScale *
                    responseBlend;

                if (params_.bowImpactMaxToWeight > 0.0f) {
                    impactMagnitude = std::min(
                        impactMagnitude,
                        body.mass * params_.gravity * params_.bowImpactMaxToWeight);
                }

                if (impactMagnitude > kTinySpeed) {
                    const Vec3 impactForce =
                        pathDirection * (-impactMagnitude) +
                        waterNormal *
                            (impactMagnitude * std::max(params_.bowImpactVerticalScale, 0.0f));

                    float forceCap = params_.maxHydroForcePerStep;
                    if (params_.bowImpactMaxToWeight > 0.0f) {
                        const float weightCap =
                            body.mass * params_.gravity * params_.bowImpactMaxToWeight;
                        forceCap = forceCap > 0.0f ? std::min(forceCap, weightCap) : weightCap;
                    }

                    AddCappedForceAtPoint(
                        total,
                        lastDebug_,
                        &HydroDebugState::bowImpactForce,
                        impactForce,
                        bowWorld,
                        centerOfMassWorld,
                        forceCap,
                        forceCap == params_.maxHydroForcePerStep);
                    lastDebug_.bowImpactEngagement =
                        std::max(lastDebug_.bowImpactEngagement, responseBlend);
                }
            }
        }
    }

    // Surf-riding/following-sea shove. When the footprint slope is downhill
    // along the boat's path, the boat can be carried by the wave face instead
    // of only losing speed. A quartering face also shoves one stern quarter
    // more than the other, creating yaw/sideslip risk that is characteristic of
    // following and stern-quartering seas. This is a bounded maneuvering term,
    // not a full broach solver.
    if (horizontalThroughWaterSpeed > kTinySpeed &&
        lastDebug_.submergedArea > kTinyArea &&
        params_.waterDensity > 0.0f &&
        params_.followingSeaSurfScale > 0.0f) {
        const float downhillSlope = std::max(-lastDebug_.waveEncounterPathSlope, 0.0f);
        const float fullFroude = std::max(
            params_.followingSeaFullFroude,
            params_.followingSeaStartFroude + 0.01f);
        const float surfBlend = SmoothStep(
            params_.followingSeaStartFroude,
            fullFroude,
            lastDebug_.lengthFroude);
        if (downhillSlope > 1.0e-4f && surfBlend > 0.0f) {
            const Vec3 pathDirection = relativeHorizontalVelocity / horizontalThroughWaterSpeed;
            const float dynamicPressure =
                0.5f *
                submergedWaterDensity *
                horizontalThroughWaterSpeed *
                horizontalThroughWaterSpeed;
            const float referenceArea = std::max(
                lastDebug_.submergedArea,
                params_.beam * params_.waterlineLength * 0.04f);
            float surfMagnitude =
                dynamicPressure *
                referenceArea *
                params_.followingSeaSurfScale *
                downhillSlope *
                downhillSlope *
                surfBlend;

            if (body.mass > 0.0f && params_.followingSeaMaxToWeight > 0.0f) {
                surfMagnitude = std::min(
                    surfMagnitude,
                    body.mass * params_.gravity * params_.followingSeaMaxToWeight);
            }

            Vec3 surfForce = pathDirection * surfMagnitude;
            const float lateralSlope = lastDebug_.waveLateralSlope;
            if (std::abs(lateralSlope) > 1.0e-4f &&
                params_.followingSeaYawScale > 0.0f) {
                const float quarteringBlend =
                    Saturate(std::abs(lateralSlope) / (downhillSlope + std::abs(lateralSlope) + 1.0e-4f));
                const Vec3 lateralDownhill =
                    horizontalRight * (-std::copysign(1.0f, lateralSlope));
                surfForce +=
                    lateralDownhill *
                    (surfMagnitude *
                     std::max(params_.followingSeaYawScale, 0.0f) *
                     quarteringBlend);
            }

            if (body.mass > 0.0f && params_.followingSeaMaxToWeight > 0.0f) {
                surfForce = ClampMagnitude(
                    surfForce,
                    body.mass * params_.gravity * params_.followingSeaMaxToWeight);
            }

            Vec3 applicationPoint = lastDebug_.submergedCentroidWorld;
            if (planing.area > kTinyArea) {
                const float wettedLength = std::max(planing.maxLocalZ - planing.minLocalZ, 0.0f);
                const Vec3 averageLocal = planing.weightedLocalCentroid / planing.area;
                const Vec3 surfLocal(
                    averageLocal.x,
                    averageLocal.y,
                    planing.minLocalZ + wettedLength * 0.20f);
                applicationPoint = TransformPoint(body, surfLocal);
            }

            AddCappedForceAtPoint(
                total,
                lastDebug_,
                &HydroDebugState::followingSeaSurfForce,
                surfForce,
                applicationPoint,
                centerOfMassWorld,
                params_.maxHydroForcePerStep);
        }
    }

    // Bow-flare reserve buoyancy / bow-stuffing recovery. The triangle model
    // handles ordinary buoyancy and slamming, but a low-poly gameplay hull does
    // not always carry enough flared topside volume near the bow. When the bow
    // probe is buried at speed, add a bounded lift-plus-drag reaction at the
    // forebody. Applied at the bow, not as a direct pitch correction, it creates
    // the natural bow-up trim moment and speed loss a driver feels after stuffing
    // into a steep wave or over-trimmed pitch-down state. The same immersed bow
    // probe can also create lateral "bow steering" when the forebody is buried
    // while the boat is sideslipping, a key broach-adjacent feel in quartering seas.
    if (forwardSpeed > kTinySpeed &&
        body.mass > 0.0f &&
        params_.gravity > 0.0f &&
        params_.waterDensity > 0.0f &&
        params_.beam > 0.0f &&
        params_.waterlineLength > 0.0f &&
        ((params_.bowFlareReserveScale > 0.0f && params_.bowFlareMaxToWeight > 0.0f) ||
         (params_.bowSteeringScale > 0.0f && params_.bowSteeringMaxToWeight > 0.0f))) {
        const float fullFroude = std::max(
            params_.bowFlareFullFroude,
            params_.bowFlareStartFroude + 0.01f);
        const float speedBlend = SmoothStep(
            params_.bowFlareStartFroude,
            fullFroude,
            lastDebug_.lengthFroude);
        if (speedBlend > 0.0f) {
            const float halfLength = params_.waterlineLength * 0.5f;
            const Vec3 bowLocal(0.0f, params_.bowFlareProbeHeight, halfLength * 0.96f);
            const Vec3 sternLocal(0.0f, params_.bowFlareProbeHeight, -halfLength * 0.82f);
            const Vec3 bowWorld = TransformPoint(body, bowLocal);
            const Vec3 sternWorld = TransformPoint(body, sternLocal);
            const WaterSample bowWater = sampleHydroWater(bowWorld);
            const WaterSample sternWater = sampleHydroWater(sternWorld);
            const float bowWaterDensity = EffectiveWaterDensity(params_, bowWater.aeration);
            const Vec3 waterNormal =
                NormalizeOr(bowWater.normal, NormalizeOr(centerWaterSample.normal, worldUp));
            const float bowDepth = std::max(bowWater.height - bowWorld.y, 0.0f);
            const float sternDepth = std::max(sternWater.height - sternWorld.y, 0.0f);
            const float startDepth = std::max(params_.bowFlareStartDepth, 0.0f);
            const float fullDepth = std::max(params_.bowFlareFullDepth, startDepth + 0.01f);
            const float depthSpan = fullDepth - startDepth;
            const float immersion = SmoothStep(startDepth, fullDepth, bowDepth);
            const float bowLeadDepth = bowDepth - sternDepth * 0.35f;
            const float bowLeadBlend = SmoothStep(0.0f, depthSpan, bowLeadDepth);
            const float responseBlend = Saturate(immersion * bowLeadBlend * speedBlend);

            if (responseBlend > 0.0f) {
                const Vec3 pathDirection =
                    NormalizeOr(relativeHorizontalVelocity, horizontalForward);
                const float effectiveDepth = Clamp(bowDepth - startDepth, 0.0f, depthSpan);
                const float reserveArea = params_.beam * effectiveDepth;
                if (reserveArea > kTinyArea) {
                    if (params_.bowFlareReserveScale > 0.0f &&
                        params_.bowFlareMaxToWeight > 0.0f) {
                        const float dynamicPressure =
                            0.5f * bowWaterDensity * forwardSpeed * forwardSpeed;
                        float liftMagnitude =
                            dynamicPressure *
                            reserveArea *
                            params_.bowFlareReserveScale *
                            responseBlend;
                        liftMagnitude = std::min(
                            liftMagnitude,
                            body.mass * params_.gravity * params_.bowFlareMaxToWeight);

                        if (liftMagnitude > kTinySpeed) {
                            const Vec3 lift = waterNormal * liftMagnitude;
                            const Vec3 drag =
                                pathDirection *
                                (-liftMagnitude * std::max(params_.bowFlareDragScale, 0.0f));
                            float forceCap = params_.maxHydroForcePerStep;
                            const float weightCap =
                                body.mass * params_.gravity * params_.bowFlareMaxToWeight;
                            forceCap = forceCap > 0.0f ? std::min(forceCap, weightCap) : weightCap;

                            AddCappedForceAtPoint(
                                total,
                                lastDebug_,
                                &HydroDebugState::bowFlareForce,
                                lift + drag,
                                bowWorld,
                                centerOfMassWorld,
                                forceCap,
                                forceCap == params_.maxHydroForcePerStep);
                            lastDebug_.bowFlareImmersion =
                                std::max(lastDebug_.bowFlareImmersion, responseBlend);
                        }
                    }

                    if (params_.bowSteeringScale > 0.0f &&
                        params_.bowSteeringMaxToWeight > 0.0f) {
                        const Vec3 bowRelativeVelocity =
                            ProjectOnPlane(
                                PointVelocity(body, bowWorld, centerOfMassWorld) - bowWater.velocity,
                                waterNormal);
                        const float bowPlanarSpeed = Length(bowRelativeVelocity);
                        const float bowLateralSpeed = Dot(bowRelativeVelocity, horizontalRight);
                        if (bowPlanarSpeed > 0.35f &&
                            std::abs(bowLateralSpeed) > 0.05f) {
                            const float sideSlipRatio =
                                Saturate(std::abs(bowLateralSpeed) / std::max(bowPlanarSpeed, 0.1f));
                            const float dynamicPressure =
                                0.5f * bowWaterDensity * bowPlanarSpeed * bowPlanarSpeed;
                            float sideMagnitude =
                                dynamicPressure *
                                reserveArea *
                                params_.bowSteeringScale *
                                sideSlipRatio *
                                responseBlend;
                            sideMagnitude = std::min(
                                sideMagnitude,
                                body.mass * params_.gravity * params_.bowSteeringMaxToWeight);

                            if (sideMagnitude > kTinySpeed) {
                                const Vec3 sideForce =
                                    horizontalRight * (-std::copysign(sideMagnitude, bowLateralSpeed));
                                const Vec3 dragDirection =
                                    NormalizeOr(bowRelativeVelocity, pathDirection);
                                const Vec3 dragForce =
                                    dragDirection *
                                    (-sideMagnitude * std::max(params_.bowSteeringDragScale, 0.0f));
                                float forceCap = params_.maxHydroForcePerStep;
                                const float weightCap =
                                    body.mass * params_.gravity * params_.bowSteeringMaxToWeight;
                                forceCap = forceCap > 0.0f ? std::min(forceCap, weightCap) : weightCap;

                                AddCappedForceAtPoint(
                                    total,
                                    lastDebug_,
                                    &HydroDebugState::bowSteeringForce,
                                    sideForce + dragForce,
                                    bowWorld,
                                    centerOfMassWorld,
                                    forceCap,
                                    forceCap == params_.maxHydroForcePerStep);
                                lastDebug_.bowSteeringEngagement =
                                    std::max(
                                        lastDebug_.bowSteeringEngagement,
                                        Saturate(responseBlend * sideSlipRatio * 3.0f));
                            }
                        }
                    }
                }
            }
        }
    }

    // Pre-planing squat. Around the displacement resistance hump, pressure
    // recovery near the stern can pull the aft body down and pitch the bow up.
    // This is a bounded gameplay surrogate for sinkage/trim changes; it fades
    // once the Savitsky planing correction starts carrying the boat.
    if (planing.area > kTinyArea &&
        body.mass > 0.0f &&
        params_.gravity > 0.0f &&
        params_.squatScale > 0.0f &&
        params_.squatMaxToWeight > 0.0f) {
        const float squatBlend = EstimateSquatBlend(params_, lastDebug_.planingLengthFroude);
        if (squatBlend > 0.0f) {
            const float wettedLength = std::max(planing.maxLocalZ - planing.minLocalZ, 0.0f);
            if (wettedLength > 0.05f) {
                const Vec3 averageLocal = planing.weightedLocalCentroid / planing.area;
                const Vec3 squatLocal(
                    averageLocal.x,
                    averageLocal.y,
                    planing.minLocalZ + wettedLength * Saturate(params_.squatCenterFromTransom));
                const Vec3 squatWorld = TransformPoint(body, squatLocal);
                const Vec3 squat =
                    -worldUp *
                    (body.mass * params_.gravity * params_.squatMaxToWeight * squatBlend);

                AddCappedForceAtPoint(
                    total,
                    lastDebug_,
                    &HydroDebugState::squatForce,
                    squat,
                    squatWorld,
                    centerOfMassWorld,
                    params_.maxHydroForcePerStep);
            }
        }
    }

    // Savitsky-style planing correction. The per-triangle pressure model already
    // creates some lift from the running attitude. This term adds only the missing
    // lift needed to approach empirical planing-hull behavior.
    if (planing.area > kTinyArea &&
        planingForwardSpeed > kTinySpeed &&
        params_.beam > 0.0f &&
        params_.waterlineLength > 0.0f) {
        const float planingBlend = SmoothStep(
            params_.planingStartFroude,
            params_.planingFullFroude,
            lastDebug_.planingLengthFroude);
        const float referencePlaningArea =
            std::max(params_.beam * params_.waterlineLength, 0.01f);
        const float requiredAreaRatio = requiredPressurePatchArea / referencePlaningArea;
        const float attachedSupportStart = params_.sprayRootPlaningEnabled
            ? std::max(requiredAreaRatio * 0.10f, 1.0e-5f)
            : std::max(
                  std::min(
                      params_.planingVentilationFullAreaRatio,
                      params_.planingVentilationCleanAreaRatio),
                  0.0f);
        const float attachedSupportFull = params_.sprayRootPlaningEnabled
            ? std::max(
                  requiredAreaRatio * std::max(params_.sprayRootFullSupportFraction, 0.20f),
                  attachedSupportStart + 1.0e-4f)
            : std::max(
                  std::max(
                      params_.planingVentilationFullAreaRatio,
                      params_.planingVentilationCleanAreaRatio),
                  attachedSupportStart + 1.0e-4f);
        float attachedPlaningSupport =
            SmoothStep(attachedSupportStart, attachedSupportFull, lastDebug_.planingAreaRatio);
        float airedOutBlend = 0.0f;
        float airedOutContactSupport = 0.0f;
        float airedOutSupportBlend = 0.0f;
        float airedOutCenterOfPressureZ = 0.0f;
        if (params_.airedOutLiftToWeight > 0.0f &&
            params_.airedOutFullFroude > params_.airedOutStartFroude) {
            airedOutBlend = SmoothStep(
                params_.airedOutStartFroude,
                params_.airedOutFullFroude,
                lastDebug_.planingLengthFroude);
            const float airedOutFullAreaRatio = params_.sprayRootPlaningEnabled
                ? std::max(requiredAreaRatio * 0.72f, 1.0e-5f)
                : std::max(params_.airedOutPlaningAreaCleanRatio, 1.0e-4f);
            const float aftContactFullRatio = params_.sprayRootPlaningEnabled
                ? std::max(requiredAreaRatio * 0.42f, 1.0e-5f)
                : std::max(params_.airedOutAftContactFullRatio, 1.0e-4f);
            const float totalContactSupport =
                Saturate(lastDebug_.planingAreaRatio / airedOutFullAreaRatio);
            const float aftContactRatio =
                Saturate(planing.aftProjectedArea / referencePlaningArea);
            const float aftContactSupport =
                Saturate(aftContactRatio / std::max(aftContactFullRatio, 1.0e-4f));
            airedOutContactSupport = std::min(totalContactSupport, aftContactSupport);
            airedOutSupportBlend = airedOutBlend * airedOutContactSupport;
            airedOutCenterOfPressureZ =
                -params_.waterlineLength * 0.5f +
                params_.waterlineLength * Saturate(params_.airedOutCenterOfPressureFromTransom);
            attachedPlaningSupport =
                std::max(attachedPlaningSupport, airedOutSupportBlend);
        }

        const Vec3 planingWaterNormal =
            NormalizeOr(planing.weightedWaterNormal, NormalizeOr(centerWaterSample.normal, worldUp));
        const float trimRadians =
            std::asin(Clamp(Dot(bodyForward, planingWaterNormal), -1.0f, 1.0f));
        const float runningTrimDegrees = Degrees(trimRadians);
        const float planingTrimDegrees = Clamp(
            runningTrimDegrees,
            params_.minPlaningTrimDegrees,
            params_.maxPlaningTrimDegrees);
        const float wettedLength = std::max(planing.maxLocalZ - planing.minLocalZ, 0.0f);
        const float projectedWettedLength =
            planing.projectedArea / std::max(params_.beam, 0.01f);
        // Use projected wetted area to reject tiny remote contacts, then blend
        // back toward geometric span once a substantial fraction of that span
        // is wet. A long narrow keel strip is still allowed to define running
        // length, but a small bow slap cannot dominate lambda or CP placement.
        const float projectedCoverage = wettedLength > 0.01f
            ? Saturate(projectedWettedLength / wettedLength)
            : 0.0f;
        const float lengthBlend = SmoothStep(0.15f, 0.40f, projectedCoverage);
        const float effectiveWettedLength =
            Clamp(
                projectedWettedLength + (wettedLength - projectedWettedLength) * lengthBlend,
                0.0f,
                wettedLength);
        const float rawWettedBeam = effectiveWettedLength > 0.01f
            ? planing.projectedArea / effectiveWettedLength
            : params_.beam;
        const float geometricWettedBeam =
            std::max(planing.maxLocalX - planing.minLocalX, 0.0f);
        const float minEffectiveBeam =
            params_.beam * Clamp(params_.minPlaningBeamFraction, 0.05f, 1.0f);
        const float effectiveBeam =
            Clamp(std::min(rawWettedBeam, geometricWettedBeam), minEffectiveBeam, params_.beam);
        const float lambda = effectiveWettedLength / effectiveBeam;

        lastDebug_.trimDegrees = runningTrimDegrees;
        lastDebug_.wettedLengthBeamRatio = lambda;
        lastDebug_.effectivePlaningBeam = effectiveBeam;
        lastDebug_.planingArea = planing.area;

        if (planingBlend > 0.0f && lambda > 0.05f) {
            const float cl = EstimateSavitskyLiftCoefficient(
                planingForwardSpeed,
                effectiveBeam,
                params_.gravity,
                planingTrimDegrees,
                params_.deadriseDegrees,
                lambda);

            float wetPatchTargetLiftUp =
                params_.planingLiftScale *
                planingBlend *
                cl *
                0.5f *
                planingWaterDensity *
                planingForwardSpeed *
                planingForwardSpeed *
                effectiveBeam *
                effectiveBeam *
                attachedPlaningSupport;
            const float ventilationLiftFactor =
                1.0f - Saturate(planingVentilation_) *
                    Saturate(params_.planingVentilationMaxLiftLoss);
            wetPatchTargetLiftUp *= ventilationLiftFactor;

            if (body.mass > 0.0f && params_.maxPlaningLiftToWeight > 0.0f) {
                wetPatchTargetLiftUp = std::min(
                    wetPatchTargetLiftUp,
                    body.mass * params_.gravity * params_.maxPlaningLiftToWeight);
            }
            float targetLiftUp = wetPatchTargetLiftUp;
            float solvedTrimDegrees = planingTrimDegrees;
            float solvedLambda = lambda;
            float solvedCpFraction = EstimateSavitskyCenterOfPressureFraction(
                planingForwardSpeed,
                effectiveBeam,
                params_.gravity,
                Clamp(lambda, 0.15f, 7.0f));
            float solvedDragMagnitude = 0.0f;
            const float equilibriumBlend = Clamp(params_.savitskyEquilibriumBlend, 0.0f, 1.0f);
            if (equilibriumBlend > 0.0f && body.mass > 0.0f) {
                const SavitskyEquilibriumSolution solution = SolveSavitskyEquilibrium(
                    params_,
                    planingWaterDensity,
                    planingForwardSpeed,
                    effectiveBeam,
                    body.mass,
                    planingBlend,
                    attachedPlaningSupport,
                    ventilationLiftFactor,
                    lambda,
                    planingTrimDegrees);
                lastDebug_.savitskyEquilibriumTrimDegrees = solution.trimDegrees;
                lastDebug_.savitskyEquilibriumLambda = solution.lambda;
                lastDebug_.savitskyEquilibriumLiftUp = solution.liftUp;
                lastDebug_.savitskyEquilibriumDragMagnitude = solution.dragMagnitude;
                lastDebug_.savitskyEquilibriumCenterOfPressureFraction =
                    solution.centerOfPressureFraction;

                targetLiftUp =
                    wetPatchTargetLiftUp +
                    (solution.liftUp - wetPatchTargetLiftUp) * equilibriumBlend;
                solvedTrimDegrees =
                    planingTrimDegrees +
                    (solution.trimDegrees - planingTrimDegrees) * equilibriumBlend;
                solvedLambda =
                    lambda +
                    (solution.lambda - lambda) * equilibriumBlend;
                solvedCpFraction =
                    solvedCpFraction +
                    (solution.centerOfPressureFraction - solvedCpFraction) * equilibriumBlend;
                solvedDragMagnitude = solution.dragMagnitude * equilibriumBlend;
            } else {
                lastDebug_.savitskyEquilibriumTrimDegrees = planingTrimDegrees;
                lastDebug_.savitskyEquilibriumLambda = lambda;
                lastDebug_.savitskyEquilibriumLiftUp = wetPatchTargetLiftUp;
                lastDebug_.savitskyEquilibriumDragMagnitude = 0.0f;
                lastDebug_.savitskyEquilibriumCenterOfPressureFraction = solvedCpFraction;
            }
            if (airedOutBlend > 0.0f &&
                airedOutContactSupport > 0.0f &&
                body.mass > 0.0f) {
                const float airedOutLiftUp =
                    body.mass *
                    params_.gravity *
                    std::max(params_.airedOutLiftToWeight, 0.0f) *
                    airedOutSupportBlend *
                    ventilationLiftFactor;
                targetLiftUp = std::max(targetLiftUp, airedOutLiftUp);
            }
            lastDebug_.planingTargetLiftUp = targetLiftUp;

            const float cpFraction = solvedCpFraction;
            const Vec3 averageLocal = planing.weightedLocalCentroid / planing.area;
            const float cpWettedLength =
                Clamp(
                    effectiveWettedLength +
                        (solvedLambda * effectiveBeam - effectiveWettedLength) * equilibriumBlend,
                    0.0f,
                    wettedLength);
            const Vec3 cpLocal(
                averageLocal.x,
                averageLocal.y,
                planing.minLocalZ + cpWettedLength * cpFraction);
            Vec3 appliedCpLocal = cpLocal;
            Vec3 targetCpLocal = cpLocal;
            if (airedOutSupportBlend > 0.0f) {
                targetCpLocal.z +=
                    (airedOutCenterOfPressureZ - targetCpLocal.z) *
                    airedOutSupportBlend;
            }
            planingCenterOfPressureStateUpdated = true;
            if (!planingCenterOfPressureStateValid_ ||
                params_.planingCenterOfPressureResponse <= 0.0f) {
                planingCenterOfPressureLocalState_ = targetCpLocal;
                planingCenterOfPressureStateValid_ = true;
            } else {
                const bool reentryCpResponse =
                    ridePhase_ == HydroRidePhase::Airborne ||
                    ridePhase_ == HydroRidePhase::Touchdown ||
                    ridePhase_ == HydroRidePhase::ProgressiveWetting;
                const float cpResponse = reentryCpResponse
                    ? std::max(
                        params_.planingCenterOfPressureResponse,
                        params_.planingCenterOfPressureReentryResponse)
                    : params_.planingCenterOfPressureResponse;
                const float cpBlend =
                    1.0f -
                    std::exp(-cpResponse * safeDt);
                planingCenterOfPressureLocalState_ +=
                    (targetCpLocal - planingCenterOfPressureLocalState_) * Saturate(cpBlend);
                planingCenterOfPressureLocalState_.x =
                    Clamp(planingCenterOfPressureLocalState_.x, planing.minLocalX, planing.maxLocalX);
                planingCenterOfPressureLocalState_.y = cpLocal.y;
                const float cpMinLocalZ =
                    airedOutSupportBlend > 0.0f
                        ? std::min(planing.minLocalZ, airedOutCenterOfPressureZ)
                        : planing.minLocalZ;
                const float cpMaxLocalZ =
                    airedOutSupportBlend > 0.0f
                        ? std::max(planing.maxLocalZ, airedOutCenterOfPressureZ)
                        : planing.maxLocalZ;
                planingCenterOfPressureLocalState_.z =
                    Clamp(planingCenterOfPressureLocalState_.z, cpMinLocalZ, cpMaxLocalZ);
            }
            appliedCpLocal = planingCenterOfPressureLocalState_;
            lastDebug_.planingCenterOfPressureLag = Length(targetCpLocal - appliedCpLocal);
            const Vec3 cpWorld = TransformPoint(body, appliedCpLocal);
            lastDebug_.planingCenterOfPressureWorld = cpWorld;

            const Vec3 omegaLocalForPlaning =
                body.orientation.Conjugate().Rotate(body.angularVelocity);
            if (params_.planingPitchDampingScale > 0.0f) {
                const Vec3 cpFromComLocal = appliedCpLocal - body.centerOfMassLocal;
                const float pitchNormalSpeed = -omegaLocalForPlaning.x * cpFromComLocal.z;
                lastDebug_.planingPitchDampingSpeed = pitchNormalSpeed;
                const float dampingMagnitude =
                    -pitchNormalSpeed *
                    planingWaterDensity *
                    planingForwardSpeed *
                    planing.area *
                    params_.planingPitchDampingScale *
                    planingBlend *
                    attachedPlaningSupport;
                Vec3 pitchDampingForce = planingWaterNormal * dampingMagnitude;
                if (body.mass > 0.0f && params_.planingPitchDampingMaxToWeight > 0.0f) {
                    pitchDampingForce = ClampMagnitude(
                        pitchDampingForce,
                        body.mass * params_.gravity * params_.planingPitchDampingMaxToWeight);
                }
                if (LengthSquared(pitchDampingForce) > kTinySpeed * kTinySpeed) {
                    AddCappedForceAtPoint(
                        total,
                        lastDebug_,
                        &HydroDebugState::planingPitchDampingForce,
                        pitchDampingForce,
                        cpWorld,
                        centerOfMassWorld,
                        params_.maxHydroForcePerStep);
                }
            }

            if (params_.planingRollDampingScale > 0.0f) {
                const float wetHalfBeam =
                    std::max(std::abs(planing.minLocalX), std::abs(planing.maxLocalX));
                const float rollLever =
                    Clamp(wetHalfBeam, 0.05f, std::max(params_.beam * 0.5f, 0.05f));
                const float rollEdgeNormalSpeed =
                    omegaLocalForPlaning.z * rollLever;
                lastDebug_.planingRollDampingSpeed = rollEdgeNormalSpeed;

                if (std::abs(rollEdgeNormalSpeed) > 0.01f &&
                    planingBlend > 0.0f &&
                    effectiveWettedLength > 0.05f) {
                    const float edgeWidth =
                        Clamp(
                            std::max(params_.chineRailWidth, effectiveBeam * 0.08f),
                            0.03f,
                            std::max(effectiveBeam * 0.35f, 0.03f));
                    const float rollDampingArea =
                        std::min(
                            planing.area,
                            std::max(planing.area * 0.30f, effectiveWettedLength * edgeWidth));

                    const float dampingMagnitude =
                        std::abs(rollEdgeNormalSpeed) *
                        planingWaterDensity *
                        planingForwardSpeed *
                        rollDampingArea *
                        params_.planingRollDampingScale *
                        planingBlend *
                        attachedPlaningSupport;
                    Vec3 rollDampingForce = planingWaterNormal * dampingMagnitude;
                    if (body.mass > 0.0f && params_.planingRollDampingMaxToWeight > 0.0f) {
                        rollDampingForce = ClampMagnitude(
                            rollDampingForce,
                            body.mass * params_.gravity * params_.planingRollDampingMaxToWeight);
                    }

                    if (LengthSquared(rollDampingForce) > kTinySpeed * kTinySpeed) {
                        // Positive local roll rate raises the starboard chine
                        // and drives the port side down. Add pressure on the
                        // descending edge; the torque opposes roll velocity
                        // without directly overwriting angular motion.
                        const float descendingSideSign =
                            rollEdgeNormalSpeed > 0.0f ? -1.0f : 1.0f;
                        const Vec3 rollDampingLocal(
                            descendingSideSign * rollLever,
                            averageLocal.y,
                            planing.minLocalZ + effectiveWettedLength * 0.45f);
                        AddCappedForceAtPoint(
                            total,
                            lastDebug_,
                            &HydroDebugState::planingRollDampingForce,
                            rollDampingForce,
                            TransformPoint(body, rollDampingLocal),
                            centerOfMassWorld,
                            params_.maxHydroForcePerStep);
                    }
                }
            }

            const float missingLiftUp =
                std::max(targetLiftUp - planing.existingDynamicLiftUp, 0.0f);
            lastDebug_.planingMissingLiftUp = missingLiftUp;

            // Dynamic planing pressure does not appear with infinite bandwidth.
            // Low-poly triangle pressure can change abruptly as wet patches
            // appear/disappear, so the empirical Savitsky correction builds with
            // a short first-order response. Release is immediate when the target
            // drops, because a dry or unloaded running surface cannot keep
            // carrying old lift.
            planingLiftStateUpdated = true;
            const float planingLiftResponse =
                missingLiftUp < planingLiftState_ && params_.planingLiftReleaseResponse > 0.0f
                    ? params_.planingLiftReleaseResponse
                    : params_.planingLiftResponse;
            if (planingLiftResponse > 0.0f) {
                planingLiftState_ = ApproachExponential(
                    planingLiftState_,
                    missingLiftUp,
                    planingLiftResponse,
                    safeDt);
            } else {
                planingLiftState_ = missingLiftUp;
            }
            planingLiftState_ = std::max(planingLiftState_, 0.0f);
            const float appliedMissingLiftUp = planingLiftState_;
            lastDebug_.planingAppliedLiftUp = appliedMissingLiftUp;
            const float pressureArea = std::max(planing.projectedArea, 1.0e-4f);
            lastDebug_.planingPressureCoefficient = planingDynamicPressure > kTinySpeed
                ? (planing.existingDynamicLiftUp + appliedMissingLiftUp) /
                    (planingDynamicPressure * pressureArea)
                : 0.0f;
            lastDebug_.planingLiftLagRatio = missingLiftUp > kTinySpeed
                ? Saturate(appliedMissingLiftUp / missingLiftUp)
                : 1.0f;

            if (appliedMissingLiftUp > 0.0f) {
                Vec3 forceDirection = -NormalizeOr(planing.weightedWorldNormal, -worldUp);
                if (Dot(forceDirection, worldUp) < 0.08f ||
                    Dot(forceDirection, planingWaterNormal) < 0.12f) {
                    forceDirection = planingWaterNormal;
                }
                forceDirection = NormalizeOr(forceDirection, planingWaterNormal);

                const float supportProjection =
                    std::max(Dot(forceDirection, planingWaterNormal), 0.12f);
                const Vec3 correction = forceDirection * (appliedMissingLiftUp / supportProjection);
                AddCappedForceAtPoint(
                    total,
                    lastDebug_,
                    &HydroDebugState::planingCorrectionForce,
                    correction,
                    cpWorld,
                    centerOfMassWorld,
                    params_.maxHydroForcePerStep);
            }

            // Savitsky resistance is not just displacement-wave drag fading away.
            // The explicit lift correction costs power through trim-induced
            // pressure drag, and any wet planing bottom also throws spray off the
            // chines. Apply that spray drag even when triangle pressure already
            // provides enough lift, otherwise hard-running bottoms can get drag
            // for free once the correction term goes to zero.
            const float trimDrag =
                appliedMissingLiftUp *
                std::tan(Radians(solvedTrimDegrees)) *
                std::max(params_.planingDragScale, 0.0f);
            const float dynamicPressure =
                0.5f * planingWaterDensity * planingForwardSpeed * planingForwardSpeed;
            const float deadriseFactor =
                1.0f + Clamp(params_.deadriseDegrees, 0.0f, 35.0f) / 70.0f;
            const float sprayDrag =
                dynamicPressure *
                effectiveBeam *
                effectiveBeam *
                std::max(params_.planingSprayDragCoefficient, 0.0f) *
                planingBlend *
                attachedPlaningSupport *
                deadriseFactor /
                std::sqrt(std::max(lambda, 0.25f));
            const float ventilationDrag =
                targetLiftUp *
                Saturate(planingVentilation_) *
                std::max(params_.planingVentilationDragScale, 0.0f);
            const float equilibriumTrimDrag =
                std::max(trimDrag, std::max(solvedDragMagnitude, 0.0f));
            const float rawPlaningDrag =
                equilibriumTrimDrag +
                sprayDrag +
                ventilationDrag;
            float dragMagnitude = rawPlaningDrag;
            if (dragMagnitude > 0.0f) {
                if (body.mass > 0.0f && params_.planingDragMaxToWeight > 0.0f) {
                    dragMagnitude = std::min(
                        dragMagnitude,
                        body.mass * params_.gravity * params_.planingDragMaxToWeight);
                }
                const float dragDebugScale = rawPlaningDrag > kTinySpeed
                    ? dragMagnitude / rawPlaningDrag
                    : 0.0f;
                lastDebug_.planingTrimDragMagnitude = equilibriumTrimDrag * dragDebugScale;
                lastDebug_.planingSprayDragMagnitude = sprayDrag * dragDebugScale;
                lastDebug_.planingVentilationDragMagnitude = ventilationDrag * dragDebugScale;

                const Vec3 planingFlowDirection =
                    NormalizeOr(planingRelativeHorizontalVelocity, horizontalForward);
                const Vec3 planingDrag = planingFlowDirection * (-dragMagnitude);
                AddCappedForceAtPoint(
                    total,
                    lastDebug_,
                    &HydroDebugState::planingDragForce,
                    planingDrag,
                    cpWorld,
                    centerOfMassWorld,
                    params_.maxHydroForcePerStep);
            }
        }
    }
    if (!planingLiftStateUpdated) {
        planingLiftState_ = 0.0f;
    }
    if (!planingCenterOfPressureStateUpdated) {
        planingCenterOfPressureLocalState_ = Vec3::Zero();
        planingCenterOfPressureStateValid_ = false;
    }

    // Propulsion is applied at the propeller location, not the center of mass.
    // The force is driven by a compact propeller model:
    //   shaft_rps = engine_rpm / 60 / gear_ratio
    //   J = advance_speed / (shaft_rps * diameter)
    //   T = rho * shaft_rps^2 * diameter^4 * Ct(J)
    // Ct falls toward zero as advance ratio approaches pitch/diameter, which
    // gives a natural propulsive speed limit instead of an arbitrary speed fade.
    // This still stays game-real-time; it is a tunable approximation rather than
    // a full propeller open-water curve.
    const float throttle = Clamp(input.throttle, -1.0f, 1.0f);
    const float absThrottle = std::abs(throttle);
    const float maxCommandedRpm = throttle < 0.0f
        ? params_.engineMaxRpm * params_.engineReverseMaxRpmScale
        : params_.engineMaxRpm;
    const float targetRpm =
        params_.engineIdleRpm +
        absThrottle * std::max(maxCommandedRpm - params_.engineIdleRpm, 0.0f);
    lastDebug_.engineCommandRpm = targetRpm;
    engineRpm_ = ApproachExponential(
        engineRpm_,
        targetRpm,
        params_.engineResponse,
        safeDt);
    lastDebug_.engineRpm = engineRpm_;
    PropWashState propWash;

    if (params_.maxThrust > 0.0f &&
        params_.propellerDiameter > 0.01f) {
        const int propellerDriveCount = params_.propellerTwinSeparation > 0.05f ? 2 : 1;
        const float driveSeparation = propellerDriveCount == 2
            ? std::max(params_.propellerTwinSeparation, 0.0f)
            : 0.0f;
        lastDebug_.propellerDriveCount = static_cast<std::size_t>(propellerDriveCount);
        lastDebug_.propellerDriveSeparation = driveSeparation;
        auto driveLocalPosition = [&](int driveIndex) {
            Vec3 local = params_.propellerLocalPosition;
            if (propellerDriveCount == 2) {
                local.x += (driveIndex == 0 ? -0.5f : 0.5f) * driveSeparation;
            }
            return local;
        };
        auto driveWorldPosition = [&](int driveIndex) {
            return TransformPoint(body, driveLocalPosition(driveIndex));
        };

        const Vec3 propWorld = TransformPoint(body, params_.propellerLocalPosition);
        lastDebug_.propellerPositionWorld = propWorld;
        const WaterSample propWater = sampleHydroWater(propWorld);
        lastDebug_.propellerAeration = Saturate(propWater.aeration);
        const float propellerWaterDensity =
            EffectiveWaterDensity(params_, lastDebug_.propellerAeration);
        const float propDepth = propWater.height - propWorld.y;
        const Vec3 propRelativeVelocity =
            PointVelocity(body, propWorld, centerOfMassWorld) - propWater.velocity;
        const Vec3 propWaterNormal = NormalizeOr(propWater.normal, worldUp);
        const float propEntrySpeed = std::max(-Dot(propRelativeVelocity, propWaterNormal), 0.0f);
        const float wetReferenceArea =
            std::max(params_.beam * params_.waterlineLength, 1.0f);
        const float hullWetRatioForProp =
            Saturate(lastDebug_.submergedArea / wetReferenceArea);
        const float hullContactForProp =
            SmoothStep(0.003f, 0.014f, hullWetRatioForProp);
        const float airbornePropDepthAuthority =
            SmoothStep(
                std::max(params_.propellerFullSubmersionDepth * 0.12f, 0.025f),
                std::max(params_.propellerFullSubmersionDepth * 0.85f, 0.085f),
                propDepth);
        const float submersion = SmoothStep(
            0.0f,
            std::max(params_.propellerFullSubmersionDepth, 0.01f),
            propDepth);
        const float geometricSubmersion =
            std::pow(Saturate(submersion), std::max(params_.propellerVentilationExponent, 0.1f));
        const float dryHullPropAuthority =
            Saturate(hullContactForProp + (1.0f - hullContactForProp) * airbornePropDepthAuthority);
        const float driveUpTrim = std::max(Clamp(input.trim, -1.0f, 1.0f), 0.0f);
        const float steeringLoad = std::abs(Clamp(input.steering, -1.0f, 1.0f));
        const bool isDriven = absThrottle > 1.0e-4f;
        const float geometricVentilationTarget = isDriven
            ? Saturate(
                (1.0f - geometricSubmersion) +
                driveUpTrim * params_.propellerVentilationTrimScale * (1.0f - 0.45f * geometricSubmersion) +
                steeringLoad * params_.propellerVentilationSteeringScale * (1.0f - geometricSubmersion))
            : 0.0f;
        const float dryHullVentilationTarget =
            isDriven ? (1.0f - hullContactForProp) * (1.0f - airbornePropDepthAuthority) : 0.0f;
        const float ventilationTarget =
            std::max(geometricVentilationTarget, dryHullVentilationTarget);
        const float ventilationRate = ventilationTarget > propellerVentilation_
            ? params_.propellerVentilationAttackRate
            : params_.propellerVentilationRecoveryRate;
        propellerVentilation_ = ApproachExponential(
            propellerVentilation_,
            ventilationTarget,
            std::max(ventilationRate, 0.0f),
            safeDt);
        propellerVentilation_ = Saturate(propellerVentilation_);

        const float ventilationThrustFactor =
            1.0f - propellerVentilation_ * Saturate(params_.propellerVentilationMaxThrustLoss);
        const float aerationThrustFactor =
            1.0f -
            lastDebug_.propellerAeration *
                Saturate(params_.propellerAerationMaxThrustLoss);
        const float ventilatedSubmersion =
            geometricSubmersion * Saturate(ventilationThrustFactor);
        float effectivePropellerSubmersion =
            ventilatedSubmersion * Saturate(aerationThrustFactor) * dryHullPropAuthority;
        if (params_.surfacePiercingPropMaxSubmersion < 1.0f &&
            params_.surfacePiercingPropFullFroude > params_.surfacePiercingPropStartFroude) {
            const float surfacePiercingSpeedBlend = SmoothStep(
                params_.surfacePiercingPropStartFroude,
                params_.surfacePiercingPropFullFroude,
                lastDebug_.planingLengthFroude);
            const float cappedSubmersion =
                std::min(effectivePropellerSubmersion, Saturate(params_.surfacePiercingPropMaxSubmersion));
            const float cappedEffectiveSubmersion =
                effectivePropellerSubmersion +
                (cappedSubmersion - effectivePropellerSubmersion) * surfacePiercingSpeedBlend;
            const float hookUpBlend =
                SmoothStep(
                    std::max(params_.propellerReentryHookupStartSpeed, 0.0f),
                    std::max(
                        params_.propellerReentryHookupFullSpeed,
                        params_.propellerReentryHookupStartSpeed + 0.01f),
                    propEntrySpeed) *
                SmoothStep(0.20f, 0.92f, geometricSubmersion) *
                surfacePiercingSpeedBlend *
                Saturate(params_.propellerReentryHookupMaxBlend);
            effectivePropellerSubmersion =
                cappedEffectiveSubmersion +
                (effectivePropellerSubmersion - cappedEffectiveSubmersion) * hookUpBlend;
            lastDebug_.propellerReentryHookup = hookUpBlend;
        }
        lastDebug_.propellerSubmersion = effectivePropellerSubmersion;
        lastDebug_.propellerVentilation = propellerVentilation_;

        if (effectivePropellerSubmersion > 0.0f) {
            const float propSign = throttle < 0.0f ? -1.0f : 1.0f;
            const float steeringScale = throttle < 0.0f
                ? Clamp(params_.reverseSteeringScale, 0.0f, 1.0f)
                : 1.0f;
            const Quat steeringYaw =
                Quat::FromAxisAngle(
                    Vec3::Up(),
                    Clamp(input.steering, -1.0f, 1.0f) * params_.maxSteeringAngleRadians * steeringScale);
            // Positive trim drives the thrust line downward in local space. With
            // the propeller below/aft of the center of mass, that creates the
            // familiar bow-up drive-trim moment for planing boats. Fade only
            // positive trim-out authority when the hull is dry so a half-wet
            // surface prop cannot lever the boat into a bow-up flight rotation.
            const float commandedTrim = Clamp(input.trim, -1.0f, 1.0f);
            const float effectiveTrim =
                commandedTrim > 0.0f
                    ? commandedTrim * hullContactForProp
                    : commandedTrim;
            const Quat trimPitch =
                Quat::FromAxisAngle(Vec3::Right(), effectiveTrim * params_.maxPropTrimRadians);

            const Vec3 localThrustDirection = NormalizeOr(
                (steeringYaw * trimPitch).Rotate(NormalizeOr(params_.propellerLocalDirection, Vec3::Forward())),
                Vec3::Forward());
            const Vec3 worldThrustDirection = NormalizeOr(
                TransformDirection(body, localThrustDirection),
                bodyForward);

            const float gearRatio = std::max(params_.propellerGearRatio, 0.1f);
            const Vec3 relativeVelocity = propRelativeVelocity;
            const float speedAlongThrust = Dot(relativeVelocity, worldThrustDirection);
            const float advanceSpeed = isDriven
                ? std::max(speedAlongThrust * propSign, 0.0f)
                : std::abs(speedAlongThrust);
            const float zeroThrustAdvanceRatio =
                Clamp(params_.propellerPitch / params_.propellerDiameter, 0.35f, 2.2f);
            const float reverseScale = throttle < 0.0f ? params_.reverseThrustScale : 1.0f;

            auto estimateAdvanceFade = [&](float engineRpm, float& outPropellerRps, float& outAdvanceRatio) {
                outPropellerRps = std::max(engineRpm / 60.0f / gearRatio, 0.0f);
                const float nD = outPropellerRps * params_.propellerDiameter;
                outAdvanceRatio = nD > 1.0e-4f ? advanceSpeed / nD : 0.0f;
                return Saturate(1.0f - outAdvanceRatio / zeroThrustAdvanceRatio);
            };

            float preliminaryPropellerRps = 0.0f;
            float preliminaryAdvanceRatio = 0.0f;
            const float preliminaryAdvanceFade =
                estimateAdvanceFade(engineRpm_, preliminaryPropellerRps, preliminaryAdvanceRatio);

            // Couple the target-RPM model to prop load. A real engine/prop solve
            // is a torque balance; this single-pass approximation estimates
            // shaft torque from rho*n^2*D^5*Kq, compares the reflected load at
            // the crankshaft to available engine torque, and pulls the RPM
            // target down before final thrust is calculated.
            if (isDriven && params_.engineLoadCoupling > 0.0f) {
                const float preliminaryCavitationThrustFactor =
                    1.0f - propellerCavitation_ * Saturate(params_.propellerCavitationMaxThrustLoss);
                const float preliminaryShaftTorque = EstimatePropellerShaftTorque(
                    params_,
                    preliminaryPropellerRps,
                    preliminaryAdvanceFade,
                    effectivePropellerSubmersion,
                    preliminaryCavitationThrustFactor,
                    reverseScale);
                const float engineTorqueAvailable = EstimateEngineTorqueAvailable(
                    params_,
                    engineRpm_,
                    absThrottle,
                    throttle < 0.0f);
                const float engineLoadTorque = preliminaryShaftTorque / gearRatio;
                const float engineLoadRatio = engineTorqueAvailable > 1.0e-3f
                    ? engineLoadTorque / engineTorqueAvailable
                    : 0.0f;
                const float loadBlend = SmoothStep(0.35f, 1.35f, engineLoadRatio);
                const float rpmDropFraction =
                    Clamp(params_.engineLoadCoupling, 0.0f, 1.0f) *
                    Clamp(params_.engineLoadRpmDropAtPeakTorque, 0.0f, 0.75f) *
                    loadBlend;
                const float minLoadedTarget =
                    std::max(
                        params_.engineIdleRpm,
                        targetRpm * Clamp(params_.engineMinLoadedRpmRatio, 0.05f, 1.0f));
                const float loadedTargetRpm =
                    std::max(minLoadedTarget, targetRpm * (1.0f - rpmDropFraction));
                engineRpm_ = ApproachExponential(
                    engineRpm_,
                    loadedTargetRpm,
                    params_.engineResponse,
                    safeDt);
                lastDebug_.engineLoadRpmDrop = std::max(targetRpm - loadedTargetRpm, 0.0f);
            }

            float propellerRps = 0.0f;
            float advanceRatio = 0.0f;
            const float advanceFade = estimateAdvanceFade(engineRpm_, propellerRps, advanceRatio);
            lastDebug_.engineRpm = engineRpm_;
            float cavitationTarget = 0.0f;
            if (isDriven) {
                const float submergedForCavitation = SmoothStep(0.45f, 0.92f, geometricSubmersion);
                const float throttleForCavitation = SmoothStep(
                    params_.propellerCavitationThrottleThreshold,
                    1.0f,
                    absThrottle);
                const float loadDemand = advanceFade * absThrottle * submergedForCavitation;
                cavitationTarget =
                    SmoothStep(
                        params_.propellerCavitationLoadThreshold,
                        1.0f,
                        loadDemand) *
                    throttleForCavitation;
            }
            const float cavitationRate = cavitationTarget > propellerCavitation_
                ? params_.propellerCavitationAttackRate
                : params_.propellerCavitationRecoveryRate;
            propellerCavitation_ = ApproachExponential(
                propellerCavitation_,
                cavitationTarget,
                std::max(cavitationRate, 0.0f),
                safeDt);
            propellerCavitation_ = Saturate(propellerCavitation_);

            const float cavitationThrustFactor =
                1.0f - propellerCavitation_ * Saturate(params_.propellerCavitationMaxThrustLoss);
            const float propellerShaftTorque = EstimatePropellerShaftTorque(
                params_,
                propellerRps,
                advanceFade,
                effectivePropellerSubmersion,
                cavitationThrustFactor,
                reverseScale);
            const float engineTorqueAvailable = EstimateEngineTorqueAvailable(
                params_,
                engineRpm_,
                absThrottle,
                throttle < 0.0f);
            const float engineLoadTorque = propellerShaftTorque / gearRatio;
            const float engineLoadRatio =
                isDriven && engineTorqueAvailable > 1.0e-3f
                    ? engineLoadTorque / engineTorqueAvailable
                    : 0.0f;
            const float thrustCoefficient =
                isDriven
                    ? params_.propellerThrustCoefficient *
                        advanceFade *
                        reverseScale
                    : 0.0f;
            const float rawThrust =
                propellerWaterDensity *
                propellerRps *
                propellerRps *
                std::pow(params_.propellerDiameter, 4.0f) *
                thrustCoefficient *
                effectivePropellerSubmersion *
                Saturate(cavitationThrustFactor);
            const float thrustMagnitude = std::min(rawThrust, params_.maxThrust);
            const Vec3 thrust =
                worldThrustDirection * (propSign * thrustMagnitude);

            lastDebug_.propellerRps = propellerRps;
            lastDebug_.propellerAdvanceRatio = advanceRatio;
            lastDebug_.propellerShaftTorque = propellerShaftTorque;
            lastDebug_.engineTorqueAvailable = engineTorqueAvailable;
            lastDebug_.engineLoadRatio = engineLoadRatio;
            lastDebug_.propellerThrustCoefficient = thrustCoefficient;
            lastDebug_.propellerCavitation = propellerCavitation_;
            if (params_.propellerWashControlSurfaceScale > 0.0f &&
                params_.propellerWashRadius > 0.0f &&
                params_.propellerWashLength > 0.0f &&
                params_.waterDensity > 0.0f) {
                const float diskArea =
                    Pi * params_.propellerDiameter * params_.propellerDiameter * 0.25f;
                const float inducedSpeed = diskArea > 1.0e-4f
                    ? std::sqrt(std::max(thrustMagnitude, 0.0f) / (propellerWaterDensity * diskArea))
                    : 0.0f;
                const float washSpeed = std::min(
                    inducedSpeed * params_.propellerWashControlSurfaceScale,
                    std::max(params_.propellerWashMaxSpeed, 0.0f));
                if (washSpeed > 0.05f) {
                    propWash.count = propellerDriveCount;
                    for (int driveIndex = 0; driveIndex < propellerDriveCount; ++driveIndex) {
                        PropWashJet& jet = propWash.jets[static_cast<std::size_t>(driveIndex)];
                        jet.propellerPositionWorld = driveWorldPosition(driveIndex);
                        jet.jetDirectionWorld = -worldThrustDirection * propSign;
                        jet.relativeFlowVelocityWorld = worldThrustDirection * (propSign * washSpeed);
                        jet.radius = params_.propellerWashRadius;
                        jet.length = params_.propellerWashLength;
                    }
                    lastDebug_.propellerWashSpeed = washSpeed;
                }
            }

            if (IsFinite(thrust)) {
                const Vec3 thrustPerDrive = thrust / static_cast<float>(propellerDriveCount);
                for (int driveIndex = 0; driveIndex < propellerDriveCount; ++driveIndex) {
                    total.AddForceAtPoint(thrustPerDrive, driveWorldPosition(driveIndex), centerOfMassWorld);
                }
                lastDebug_.thrustForce += thrust;
            }

            if (params_.propellerWindmillingDragCoefficient > 0.0f &&
                params_.propellerDragMaxToWeight >= 0.0f) {
                const float axialSpeed = speedAlongThrust;
                const float axialSpeedAbs = std::abs(axialSpeed);
                const float startSpeed = std::max(params_.propellerWindmillingStartSpeed, 0.05f);
                float windmillingBlend = isDriven
                    ? SmoothStep(
                        zeroThrustAdvanceRatio,
                        zeroThrustAdvanceRatio * 1.35f,
                        advanceRatio) *
                        std::max(params_.propellerOverrunDragScale, 0.0f)
                    : SmoothStep(startSpeed, startSpeed * 2.5f, axialSpeedAbs);

                if (windmillingBlend > 0.0f && axialSpeedAbs > 0.05f) {
                    const float diskArea =
                        Pi * params_.propellerDiameter * params_.propellerDiameter * 0.25f;
                    float dragMagnitude =
                        0.5f *
                        propellerWaterDensity *
                        diskArea *
                        params_.propellerWindmillingDragCoefficient *
                        axialSpeedAbs *
                        axialSpeedAbs *
                        effectivePropellerSubmersion *
                        windmillingBlend;
                    if (body.mass > 0.0f && params_.propellerDragMaxToWeight > 0.0f) {
                        dragMagnitude = std::min(
                            dragMagnitude,
                            body.mass * params_.gravity * params_.propellerDragMaxToWeight);
                    }

                    const Vec3 drag =
                        worldThrustDirection * (-std::copysign(dragMagnitude, axialSpeed));
                    const Vec3 dragPerDrive = drag / static_cast<float>(propellerDriveCount);
                    for (int driveIndex = 0; driveIndex < propellerDriveCount; ++driveIndex) {
                        AddCappedForceAtPoint(
                            total,
                            lastDebug_,
                            &HydroDebugState::propellerDragForce,
                            dragPerDrive,
                            driveWorldPosition(driveIndex),
                            centerOfMassWorld,
                            params_.maxHydroForcePerStep);
                    }
                }
            }

            if (isDriven && params_.propellerWalkSideForceScale > 0.0f) {
                const float horizontalPropSpeed =
                    Length(ProjectOnPlane(relativeVelocity, worldUp));
                const float fadeSpeed = std::max(params_.propellerWalkSpeedFade, 0.1f);
                const float speedRatio = horizontalPropSpeed / fadeSpeed;
                const float speedFade = 1.0f / (1.0f + speedRatio * speedRatio);
                const float walkDirectionSign =
                    params_.propellerWalkDirection >= 0.0f ? 1.0f : -1.0f;
                const float reverseMultiplier = throttle < 0.0f
                    ? std::max(params_.propellerWalkReverseMultiplier, 0.0f)
                    : 1.0f;
                const float walkMagnitude =
                    thrustMagnitude *
                    params_.propellerWalkSideForceScale *
                    reverseMultiplier *
                    speedFade;
                const float walkPerDrive = walkMagnitude / static_cast<float>(propellerDriveCount);
                for (int driveIndex = 0; driveIndex < propellerDriveCount; ++driveIndex) {
                    float driveWalkSign = walkDirectionSign;
                    if (propellerDriveCount == 2 && params_.propellerCounterRotatingPair) {
                        driveWalkSign *= driveIndex == 0 ? -1.0f : 1.0f;
                    }
                    const Vec3 walkDirection =
                        NormalizeOr(TransformDirection(body, Vec3::Right() * driveWalkSign), bodyRight);
                    const Vec3 walkForce = walkDirection * (propSign * walkPerDrive);
                    AddCappedForceAtPoint(
                        total,
                        lastDebug_,
                        &HydroDebugState::propellerWalkForce,
                        walkForce,
                        driveWorldPosition(driveIndex),
                        centerOfMassWorld,
                        params_.maxHydroForcePerStep);
                }
            }

            if (isDriven) {
                const float torqueMagnitude =
                    propellerWaterDensity *
                    propellerRps *
                    propellerRps *
                    std::pow(params_.propellerDiameter, 5.0f) *
                    params_.propellerTorqueCoefficient *
                    params_.propellerTorqueRollScale *
                    effectivePropellerSubmersion;
                const float torquePerDrive = torqueMagnitude / static_cast<float>(propellerDriveCount);
                for (int driveIndex = 0; driveIndex < propellerDriveCount; ++driveIndex) {
                    float driveTorqueSign = 1.0f;
                    if (propellerDriveCount == 2 && params_.propellerCounterRotatingPair) {
                        driveTorqueSign = driveIndex == 0 ? -1.0f : 1.0f;
                    }
                    const Vec3 propTorque =
                        worldThrustDirection * (-propSign * torquePerDrive * driveTorqueSign);
                    if (IsFinite(propTorque)) {
                        total.torque += propTorque;
                        lastDebug_.propellerTorque += propTorque;
                    }
                }
            }
        } else if (propellerCavitation_ > 0.0f) {
            propellerCavitation_ = ApproachExponential(
                propellerCavitation_,
                0.0f,
                std::max(params_.propellerCavitationRecoveryRate, 0.0f),
                safeDt);
            propellerCavitation_ = Saturate(propellerCavitation_);
            lastDebug_.propellerCavitation = propellerCavitation_;
        }
    } else if (propellerVentilation_ > 0.0f) {
        propellerVentilation_ = ApproachExponential(
            propellerVentilation_,
            0.0f,
            std::max(params_.propellerVentilationRecoveryRate, 0.0f),
            safeDt);
        propellerVentilation_ = Saturate(propellerVentilation_);
        lastDebug_.propellerVentilation = propellerVentilation_;
        if (propellerCavitation_ > 0.0f) {
            propellerCavitation_ = ApproachExponential(
                propellerCavitation_,
                0.0f,
                std::max(params_.propellerCavitationRecoveryRate, 0.0f),
                safeDt);
            propellerCavitation_ = Saturate(propellerCavitation_);
            lastDebug_.propellerCavitation = propellerCavitation_;
        }
    }

    AddHydroControlSurfaceForces(
        total,
        lastDebug_,
        params_,
        body,
        input,
        coupledWater,
        safeDt,
        controlSurfaceVentilationState_,
        centerOfMassWorld,
        propWash);

    AddTrimTabForces(
        total,
        lastDebug_,
        params_,
        body,
        input,
        coupledWater,
        centerOfMassWorld,
        horizontalForward);

    // Treat rough-water running as a persistent contact cycle rather than a
    // collection of unrelated instantaneous force cues. The same hysteretic
    // state is exposed to handling assists, VFX, telemetry, and benchmarks.
    const float rideReferenceArea =
        std::max(params_.beam * params_.waterlineLength, 0.01f);
    const float submergedAreaRatio =
        Saturate(lastDebug_.submergedArea / rideReferenceArea);
    const float planingProjectedAreaRatio =
        Saturate(planing.projectedArea / rideReferenceArea);
    const float displacementContact01 =
        SmoothStep(0.0015f, 0.020f, submergedAreaRatio);
    const float planingContact01 =
        SmoothStep(0.00035f, 0.010f, planingProjectedAreaRatio);
    const float hullContact01 = std::max(displacementContact01, planingContact01);
    const auto zoneContact01 = [&](float projectedArea) {
        return SmoothStep(
            0.00020f,
            0.0060f,
            Saturate(projectedArea / rideReferenceArea));
    };
    lastDebug_.hullContact01 = hullContact01;
    lastDebug_.aftPlaningContact01 = zoneContact01(planing.aftProjectedArea);
    lastDebug_.midPlaningContact01 = zoneContact01(planing.midProjectedArea);
    lastDebug_.forePlaningContact01 = zoneContact01(planing.foreProjectedArea);

    contactDutyCycle_ = ApproachExponential(
        contactDutyCycle_,
        hullContact01 > 0.10f ? 1.0f : 0.0f,
        std::max(params_.rideStateContactDutyResponse, 0.01f),
        safeDt);
    contactDutyCycle_ = Saturate(contactDutyCycle_);

    const float sectionalWettedAreaGrowthRate =
        previousPlaningAreaValid_
            ? std::max(
                (planing.projectedArea - previousPlaningProjectedArea_) / safeDt,
                0.0f)
            : 0.0f;
    lastDebug_.sectionalWettedAreaGrowthRate = sectionalWettedAreaGrowthRate;

    Vec3 firstContactLocal = Vec3(0.0f, 0.0f, -params_.waterlineLength * 0.5f);
    if (planing.area > kTinyArea) {
        firstContactLocal = planing.weightedLocalCentroid / planing.area;
    }
    const Vec3 firstContactWorld = TransformPoint(body, firstContactLocal);
    const WaterSample firstContactWater = sampleHydroWater(firstContactWorld);
    const Vec3 firstContactNormal = NormalizeOr(firstContactWater.normal, worldUp);
    const Vec3 firstContactRelativeVelocity =
        PointVelocity(body, firstContactWorld, centerOfMassWorld) - firstContactWater.velocity;
    const float firstContactNormalSpeed =
        std::max(-Dot(firstContactRelativeVelocity, firstContactNormal), 0.0f);
    const float firstContactFromTransom = Saturate(
        firstContactLocal.z / std::max(params_.waterlineLength, 0.01f) + 0.5f);
    const float bodyPitchDegrees = Degrees(std::asin(Clamp(bodyForward.y, -1.0f, 1.0f)));
    const Vec3 bodyUp = NormalizeOr(TransformDirection(body, Vec3::Up()), worldUp);
    const float bodyRollDegrees = Degrees(std::atan2(bodyRight.y, bodyUp.y));
    const float highSpeedRideThreshold =
        std::max(
            params_.planingStartFroude *
                std::max(params_.rideStatePlaningFroudeScale, 0.1f),
            0.35f);
    const bool highSpeedRide = lastDebug_.planingLengthFroude >= highSpeedRideThreshold;
    const float contactChange = hullContact01 - previousHullContact01_;
    ridePhaseTime_ += safeDt;
    bool touchdownEvent = false;

    const auto transitionRidePhase = [&](HydroRidePhase nextPhase) {
        if (ridePhase_ == nextPhase) {
            return;
        }

        ridePhase_ = nextPhase;
        ridePhaseTime_ = 0.0f;
        if (nextPhase == HydroRidePhase::Airborne) {
            takeoffForwardSpeed_ = forwardSpeed;
            airborneDuration_ = 0.0f;
            touchdownIntegratedImpulse_ = 0.0f;
            touchdownSpeedLoss_ = 0.0f;
            timeSinceTouchdown_ = 0.0f;
        } else if (nextPhase == HydroRidePhase::Touchdown) {
            touchdownEvent = true;
            ++touchdownCount_;
            lastAirborneDuration_ = airborneDuration_;
            touchdownPitchDegrees_ = bodyPitchDegrees;
            touchdownRollDegrees_ = bodyRollDegrees;
            touchdownNormalSpeed_ = firstContactNormalSpeed;
            touchdownFirstContactFromTransom_ = firstContactFromTransom;
            touchdownIntegratedImpulse_ = 0.0f;
            touchdownSpeedLoss_ = std::max(takeoffForwardSpeed_ - forwardSpeed, 0.0f);
            timeSinceTouchdown_ = 0.0f;
            touchdownInitialKeelDepth_ = std::max(
                lastDebug_.aftKeelDepth,
                std::max(lastDebug_.midKeelDepth, lastDebug_.foreKeelDepth));
            touchdownPeakForce_ = 0.0f;
            touchdownPenetrationBeforePeak_ = 0.0f;
            // Momentum closure is a linear-momentum audit for the rigid body.
            // Keep the local point/angular entry speed above for Wagner force
            // telemetry, but use COM velocity here so force impulse and momentum
            // change refer to the same physical quantity.
            const float incomingComNormalSpeed = std::max(
                -Dot(body.linearVelocity - firstContactWater.velocity, firstContactNormal),
                0.0f);
            if (!touchdownMomentumAuditActive_) {
                touchdownIncomingNormalMomentum_ = body.mass * incomingComNormalSpeed;
                touchdownOutgoingNormalMomentum_ = 0.0f;
                touchdownNetNormalImpulse_ = 0.0f;
                touchdownMomentumClosureComplete_ = false;
                touchdownMomentumAuditActive_ = true;
                touchdownMomentumAuditTime_ = 0.0f;
                touchdownContactNormalWorld_ = firstContactNormal;
                touchdownContactLocal_ = firstContactLocal;
            }
            fullHullContactDuration_ = 0.0f;
            chineSubmergedDuration_ = 0.0f;
        } else if (nextPhase == HydroRidePhase::SettledPlaning) {
            lastTouchdownIntegratedImpulse_ = touchdownIntegratedImpulse_;
            lastTouchdownSpeedLoss_ = touchdownSpeedLoss_;
            lastPropellerHookupDelay_ = timeSinceTouchdown_;
        }
    };

    if (!highSpeedRide) {
        transitionRidePhase(HydroRidePhase::Displacement);
        airborneDuration_ = 0.0f;
        timeSinceTouchdown_ = 0.0f;
    } else {
        switch (ridePhase_) {
        case HydroRidePhase::Displacement:
            transitionRidePhase(
                hullContact01 > 0.55f
                    ? HydroRidePhase::SupportedPlaning
                    : HydroRidePhase::Unloading);
            break;
        case HydroRidePhase::SupportedPlaning:
        case HydroRidePhase::SettledPlaning:
            if (hullContact01 < 0.34f &&
                (contactChange < -0.01f || Dot(body.linearVelocity, worldUp) > 0.05f)) {
                transitionRidePhase(HydroRidePhase::Unloading);
            }
            break;
        case HydroRidePhase::Unloading:
            if (hullContact01 < 0.075f) {
                transitionRidePhase(HydroRidePhase::Airborne);
            } else if (hullContact01 > 0.68f && contactChange >= 0.0f) {
                transitionRidePhase(HydroRidePhase::SupportedPlaning);
            }
            break;
        case HydroRidePhase::Airborne:
            airborneDuration_ += safeDt;
            if (hullContact01 > 0.14f) {
                transitionRidePhase(HydroRidePhase::Touchdown);
            }
            break;
        case HydroRidePhase::Touchdown:
            timeSinceTouchdown_ += safeDt;
            if (hullContact01 < 0.055f) {
                transitionRidePhase(HydroRidePhase::Airborne);
            } else if (ridePhaseTime_ >= 0.045f) {
                transitionRidePhase(HydroRidePhase::ProgressiveWetting);
            }
            break;
        case HydroRidePhase::ProgressiveWetting:
            timeSinceTouchdown_ += safeDt;
            if (hullContact01 < 0.055f) {
                transitionRidePhase(HydroRidePhase::Airborne);
            } else if (ridePhaseTime_ >= 0.10f || hullContact01 > 0.72f) {
                transitionRidePhase(HydroRidePhase::PropellerRehook);
            }
            break;
        case HydroRidePhase::PropellerRehook:
            timeSinceTouchdown_ += safeDt;
            if (hullContact01 < 0.055f) {
                transitionRidePhase(HydroRidePhase::Airborne);
            } else if ((lastDebug_.propellerSubmersion > 0.24f &&
                        lastDebug_.propellerVentilation < 0.82f &&
                        ridePhaseTime_ >= 0.04f) ||
                       ridePhaseTime_ >= 0.75f) {
                transitionRidePhase(HydroRidePhase::SettledPlaning);
            }
            break;
        }
    }

    // A sectional entry term converts progressive spray-root/wetted-area growth
    // into added-mass impulse. It is deliberately event-gated so it cannot act
    // as a permanent extra planing lift or a direct pitch controller.
    if (planingHullSections_.empty() &&
        (ridePhase_ == HydroRidePhase::Touchdown ||
         ridePhase_ == HydroRidePhase::ProgressiveWetting) &&
        params_.sectionalReentryAddedMassScale > 0.0f &&
        lastAirborneDuration_ >=
            std::max(params_.sectionalReentryMinimumAirborneSeconds, 0.0f) &&
        sectionalWettedAreaGrowthRate > 0.0f &&
        firstContactNormalSpeed > 0.02f &&
        planing.projectedArea > kTinyArea) {
        const float effectiveWettedBeam = Clamp(
            planing.maxLocalX - planing.minLocalX,
            params_.beam * 0.15f,
            std::max(params_.beam, 0.15f));
        const float deadriseRelief = Clamp(lastDebug_.slammingDeadriseFactor, 0.18f, 1.0f);
        const float addedMassRate =
            std::max(params_.waterDensity, 0.0f) *
            sectionalWettedAreaGrowthRate *
            effectiveWettedBeam *
            0.12f *
            deadriseRelief;
        float sectionalMagnitude =
            addedMassRate *
            firstContactNormalSpeed *
            params_.sectionalReentryAddedMassScale;
        if (body.mass > 0.0f && params_.sectionalReentryMaxToWeight > 0.0f) {
            sectionalMagnitude = std::min(
                sectionalMagnitude,
                body.mass * params_.gravity * params_.sectionalReentryMaxToWeight);
        }
        const Vec3 sectionalForce = firstContactNormal * sectionalMagnitude;
        AddCappedForceAtPoint(
            total,
            lastDebug_,
            &HydroDebugState::sectionalReentryForce,
            sectionalForce,
            firstContactWorld,
            centerOfMassWorld,
            params_.maxHydroForcePerStep);
    }

    const float impactForceMagnitude =
        Length(lastDebug_.slammingForce) + Length(lastDebug_.sectionalReentryForce);
    lastDebug_.impactDissipationPower = impactForceMagnitude * firstContactNormalSpeed;
    impactAerationEnergy_ =
        impactAerationEnergy_ * std::exp(-safeDt / 1.8f) +
        lastDebug_.impactDissipationPower * safeDt;
    const float impactEnergyReference =
        std::max(
            body.mass * params_.gravity * std::max(params_.beam, 0.5f),
            1.0f);
    const float generatedImpactAeration =
        SmoothStep(
            0.018f,
            0.55f,
            impactAerationEnergy_ / impactEnergyReference) *
        Clamp(params_.impactAerationFeedbackScale, 0.0f, 1.0f);
    if ((touchdownEvent || ridePhase_ == HydroRidePhase::ProgressiveWetting) &&
        generatedImpactAeration > 0.01f) {
        const float contactSide = std::abs(firstContactLocal.x) > 0.05f
            ? std::copysign(1.0f, firstContactLocal.x)
            : 0.0f;
        impactAerationCenterWorld_ =
            firstContactWorld - horizontalForward * (params_.beam * 0.42f) +
            horizontalRight * (contactSide * params_.beam * 0.18f);
        impactAerationAdvectionVelocity_ =
            firstContactWater.velocity -
            NormalizeOr(
                ProjectOnPlane(firstContactRelativeVelocity, worldUp),
                horizontalForward) *
                (0.04f * Length(ProjectOnPlane(firstContactRelativeVelocity, worldUp)));
        impactAerationRadius_ =
            std::max(params_.beam, 0.2f) *
            std::max(params_.impactAerationRadiusScale, 0.1f) *
            (0.62f + generatedImpactAeration * 0.58f);
        impactAerationFeedback_ = std::max(
            impactAerationFeedback_,
            generatedImpactAeration);
    }
    if (ridePhase_ == HydroRidePhase::Touchdown ||
        ridePhase_ == HydroRidePhase::ProgressiveWetting ||
        ridePhase_ == HydroRidePhase::PropellerRehook) {
        touchdownIntegratedImpulse_ += impactForceMagnitude * safeDt;
        touchdownSpeedLoss_ = std::max(
            touchdownSpeedLoss_,
            std::max(takeoffForwardSpeed_ - forwardSpeed, 0.0f));

        const float currentKeelDepth = std::max(
            lastDebug_.aftKeelDepth,
            std::max(lastDebug_.midKeelDepth, lastDebug_.foreKeelDepth));
        if (impactForceMagnitude > touchdownPeakForce_) {
            touchdownPeakForce_ = impactForceMagnitude;
            touchdownPenetrationBeforePeak_ = std::max(
                currentKeelDepth - touchdownInitialKeelDepth_,
                0.0f);
        }
        if (lastDebug_.aftPlaningContact01 > 0.72f &&
            lastDebug_.midPlaningContact01 > 0.72f &&
            lastDebug_.forePlaningContact01 > 0.72f) {
            fullHullContactDuration_ += safeDt;
        }
        if (lastDebug_.portChineClearance < 0.0f ||
            lastDebug_.starboardChineClearance < 0.0f) {
            chineSubmergedDuration_ += safeDt;
        }
    }

    // Keep the linear-momentum audit alive across momentary contact flicker.
    // A coarse mesh can briefly leave and re-enter the surface while the same
    // physical landing is still arresting downward COM momentum.
    if (touchdownMomentumAuditActive_ && !touchdownMomentumClosureComplete_) {
        const Vec3 touchdownContactWorld = TransformPoint(body, touchdownContactLocal_);
        const WaterSample touchdownContactWater = sampleHydroWater(touchdownContactWorld);
        const float signedTouchdownNormalSpeed = Dot(
            body.linearVelocity - touchdownContactWater.velocity,
            touchdownContactNormalWorld_);
        const float gravityNormalForce =
            body.mass * params_.gravity * Dot(worldUp, touchdownContactNormalWorld_);
        touchdownNetNormalImpulse_ +=
            (Dot(total.force, touchdownContactNormalWorld_) - gravityNormalForce) * safeDt;
        touchdownOutgoingNormalMomentum_ = std::max(
            touchdownOutgoingNormalMomentum_,
            body.mass * std::max(signedTouchdownNormalSpeed, 0.0f));
        touchdownMomentumAuditTime_ += safeDt;
        if (signedTouchdownNormalSpeed >= -0.02f) {
            touchdownMomentumClosureComplete_ = true;
            touchdownMomentumAuditActive_ = false;
        } else if (touchdownMomentumAuditTime_ > 2.0f) {
            touchdownMomentumAuditActive_ = false;
        }
    }

    lastDebug_.ridePhase = ridePhase_;
    lastDebug_.ridePhaseTime = ridePhaseTime_;
    lastDebug_.contactDutyCycle = contactDutyCycle_;
    lastDebug_.airborneDuration = airborneDuration_;
    lastDebug_.lastAirborneDuration = lastAirborneDuration_;
    lastDebug_.touchdownEvent = touchdownEvent;
    lastDebug_.touchdownCount = touchdownCount_;
    lastDebug_.touchdownPitchDegrees = touchdownPitchDegrees_;
    lastDebug_.touchdownRollDegrees = touchdownRollDegrees_;
    lastDebug_.touchdownNormalSpeed = touchdownNormalSpeed_;
    lastDebug_.touchdownFirstContactFromTransom = touchdownFirstContactFromTransom_;
    lastDebug_.touchdownFirstContactTime = lastAirborneDuration_;
    lastDebug_.touchdownIntegratedImpulse = touchdownIntegratedImpulse_;
    lastDebug_.lastTouchdownIntegratedImpulse = lastTouchdownIntegratedImpulse_;
    lastDebug_.touchdownSpeedLoss = touchdownSpeedLoss_;
    lastDebug_.lastTouchdownSpeedLoss = lastTouchdownSpeedLoss_;
    lastDebug_.propellerHookupDelay = timeSinceTouchdown_;
    lastDebug_.lastPropellerHookupDelay = lastPropellerHookupDelay_;
    lastDebug_.impactAerationEnergy = impactAerationEnergy_;
    lastDebug_.impactAerationCenterWorld = impactAerationCenterWorld_;
    lastDebug_.impactAerationFeedback = impactAerationFeedback_;
    lastDebug_.impactAerationRadius = impactAerationRadius_;
    lastDebug_.touchdownPenetrationBeforePeak = touchdownPenetrationBeforePeak_;
    lastDebug_.touchdownPeakForce = touchdownPeakForce_;
    lastDebug_.touchdownIncomingNormalMomentum = touchdownIncomingNormalMomentum_;
    lastDebug_.touchdownOutgoingNormalMomentum = touchdownOutgoingNormalMomentum_;
    const float momentumChange =
        touchdownIncomingNormalMomentum_ + touchdownOutgoingNormalMomentum_;
    lastDebug_.touchdownNormalMomentumClosure = momentumChange > 1.0f
        ? touchdownNetNormalImpulse_ / momentumChange
        : 0.0f;
    lastDebug_.touchdownMomentumClosureComplete = touchdownMomentumClosureComplete_;
    lastDebug_.fullHullContactDuration = fullHullContactDuration_;
    lastDebug_.chineSubmergedDuration = chineSubmergedDuration_;

    previousPlaningProjectedArea_ = planing.projectedArea;
    previousHullContact01_ = hullContact01;
    previousPlaningAreaValid_ = true;

    // Planing boats tend to bank into a powered turn once the chines and lower
    // hull develop meaningful side load. A purely point-force rudder model can
    // otherwise roll the hull outward because the appendage force is below the
    // center of mass. Add a bounded inward rolling moment from the measured
    // hydrodynamic side load instead of directly setting roll attitude.
    const float steering = Clamp(input.steering, -1.0f, 1.0f);
    const Vec3 sideForce =
        lastDebug_.controlSurfaceForce +
        lastDebug_.lateralDragForce +
        lastDebug_.keelLateralForce +
        lastDebug_.chineRailForce;
    const float sideLoad = std::abs(Dot(sideForce, horizontalRight));
    const float planingTurnBlend = SmoothStep(
        params_.planingStartFroude,
        params_.planingFullFroude,
        lastDebug_.planingLengthFroude);
    if (std::abs(steering) > 0.01f &&
        sideLoad > 1.0f &&
        planingTurnBlend > 0.0f &&
        params_.turnBankingMomentScale > 0.0f) {
        float torqueMagnitude =
            sideLoad *
            std::max(params_.beam, 0.1f) *
            params_.turnBankingMomentScale *
            planingTurnBlend *
            std::abs(steering);
        if (body.mass > 0.0f && params_.turnBankingMomentMaxToWeightBeam > 0.0f) {
            torqueMagnitude = std::min(
                torqueMagnitude,
                body.mass *
                    params_.gravity *
                    std::max(params_.beam, 0.1f) *
                    params_.turnBankingMomentMaxToWeightBeam);
        }

        const Vec3 bankingTorque = horizontalForward * (-std::copysign(torqueMagnitude, steering));
        if (IsFinite(bankingTorque)) {
            total.torque += bankingTorque;
            lastDebug_.turnBankingTorque += bankingTorque;
        }
    }

    return total;
}

} // namespace BoatPhysics
