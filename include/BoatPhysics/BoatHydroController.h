#pragma once

#include "BoatPhysics/Math.h"

#include <cstdint>
#include <cstddef>
#include <vector>

namespace BoatPhysics {

struct WaterSample {
    float height = 0.0f;
    Vec3 normal = Vec3::Up();
    Vec3 velocity = Vec3::Zero();     // water/current velocity
    Vec3 windVelocity = Vec3::Zero(); // air velocity for apparent-wind forces
    float aeration = 0.0f;            // 0 clear water, 1 aerated/whitewater mixture near surface
};

struct IWaterSurface {
    virtual ~IWaterSurface() = default;
    virtual WaterSample Sample(const Vec3& worldPosition) const = 0;
    virtual WaterSample SampleFiltered(const Vec3& worldPosition, float /*minWavelengthMeters*/) const {
        return Sample(worldPosition);
    }
};

struct FlatWaterSurface final : IWaterSurface {
    float height = 0.0f;
    Vec3 velocity = Vec3::Zero();
    Vec3 windVelocity = Vec3::Zero();

    WaterSample Sample(const Vec3& /*worldPosition*/) const override {
        return WaterSample{height, Vec3::Up(), velocity, windVelocity};
    }
};

struct BoatInput {
    float throttle = 0.0f; // -1 reverse, 0 idle, 1 full ahead
    float steering = 0.0f; // -1 port/left, 0 straight, 1 starboard/right
    float trim = 0.0f;     // -1 drive down, 0 neutral, 1 drive up
    float trimTabs = 0.0f; // 0 retracted, 1 fully deployed down at the transom
    float trimTabBalance = 0.0f; // -1 more port tab, +1 more starboard tab
};

enum class HydroRidePhase : std::uint8_t {
    Displacement,
    SupportedPlaning,
    Unloading,
    Airborne,
    Touchdown,
    ProgressiveWetting,
    PropellerRehook,
    SettledPlaning,
};

const char* HydroRidePhaseName(HydroRidePhase phase);

struct HydroControlSurface {
    Vec3 localPosition = Vec3(0.0f, -0.5f, -2.0f);
    Vec3 localChordDirection = Vec3::Forward(); // neutral low-drag direction through water
    Vec3 localSpanAxis = Vec3::Up();            // rudder/skeg span; lift is perpendicular to this

    float area = 0.15f;                         // m^2
    float liftSlope = 4.5f;                     // Cl per radian; finite foil/rudder approximation
    float maxLiftCoefficient = 1.2f;
    float dragCoefficient = 0.08f;
    float inducedDragScale = 0.08f;             // extra drag from producing lift/side force
    float stallAngleRadians = Radians(28.0f);
    float ventilationSpeed = 7.0f;              // m/s before partial-surface aeration can reduce lift
    float ventilationAngleRadians = Radians(10.0f);
    float ventilationMaxLiftLoss = 0.55f;       // fraction of lift lost when highly loaded near surface
    float ventilationDragScale = 0.35f;         // extra drag coefficient while the surface ventilates
    float ventilationAttackRate = 18.0f;        // 1/s, air ingestion builds faster than it clears
    float ventilationRecoveryRate = 3.0f;       // 1/s, reattached flow recovers over multiple ticks
    float aerationMaxLiftLoss = 0.18f;          // extra lift loss in foamy/aerated water at aeration = 1
    float aerationDragScale = 0.12f;            // extra drag coefficient in aerated water

    float steeringInfluence = 0.0f;             // 0 fixed skeg, 1 fully driven by BoatInput::steering
    float maxDeflectionRadians = Radians(30.0f);
    float fullSubmersionDepth = 0.20f;
};

struct HydroTrimTab {
    Vec3 localPosition = Vec3(0.0f, -0.35f, -2.9f);

    float area = 0.12f;                         // m^2, one tab/interceptor plate
    float liftSlope = 3.0f;                     // Cl per radian of down-tab deflection
    float maxLiftCoefficient = 0.85f;
    float dragCoefficient = 0.10f;
    float inducedDragScale = 0.45f;
    float maxDeflectionRadians = Radians(14.0f);
    float fullSubmersionDepth = 0.08f;
    float aerationMaxLiftLoss = 0.14f;          // stern lift loss in foamy/aerated water at aeration = 1
    float aerationDragScale = 0.10f;            // extra tab/interceptor drag coefficient in aerated water
};

struct BoatHydroParams {
    float waterDensity = 1025.0f;       // kg/m^3, seawater
    float gravity = 9.80665f;           // m/s^2
    float kinematicViscosity = 1.19e-6f; // m^2/s, seawater around 15 C

    float beam = 2.2f;                  // m, chine-to-chine beam used by Savitsky terms
    float waterlineLength = 6.0f;        // m
    float deadriseDegrees = 18.0f;       // deg, V-bottom angle at transom

    float pressureDragCoefficient = 1.25f;
    float suctionDragCoefficient = 0.04f;
    float viscousDragScale = 1.0f;
    float lateralDragCoefficient = 0.85f;
    float lateralDragAreaScale = 0.30f;
    float lateralDragMaxToWeight = 0.80f;
    float keelLateralArea = 0.0f;       // m^2, optional keel/skeg-like hull lateral plane
    float keelLateralLiftSlope = 1.8f;  // Cl per radian of local sideslip
    float keelLateralMaxCoefficient = 0.70f;
    float keelLateralDragCoefficient = 0.035f;
    float keelLateralInducedDragScale = 0.12f;
    float keelLateralFullSubmersionDepth = 0.25f;
    float keelLateralPlaningRelief = 0.45f; // fraction faded as chines/running surface take over
    float keelLateralMaxToWeight = 0.18f;
    Vec3 keelLateralCenterLocalPosition = Vec3(0.0f, -0.42f, -0.45f);
    float chineRailWidth = 0.0f;        // m of effective hard-chine/strake shelf; 0 disables
    float chineRailGripCoefficient = 0.65f; // side bite from planing chines during sideslip
    float chineRailLiftScale = 0.22f;   // vertical lift paired with chine side bite
    float chineRailDragScale = 0.18f;   // drag paid for rail/strake grip
    float chineRailMaxToWeight = 0.40f;
    float addedMassScale = 0.055f;      // water inertia resisting heave/pitch/roll acceleration
    float addedMassHeaveMultiplier = 1.0f; // extra virtual inertia for vertical motion through water
    float addedMassMaxToWeight = 0.45f; // approximate whole-hull cap, distributed by submerged area
    float heaveDampingCoefficient = 0.0f; // vertical panel drag, the low-speed shock absorber
    float heaveDampingMaxToWeight = 0.0f; // whole-hull cap, distributed by submerged area
    float physicsMinWavelength = 0.0f;  // ignore shorter wave components for hull-force sampling
    float slammingStrength = 0.35f;      // 0 disables, 1 approaches a very stiff water-entry response
    float slammingEntryRateForFullForce = 6.0f; // triangle wetness fraction/s that gives full slam load
    float slammingSteadySubmergedScale = 0.08f; // small residual impact force after a panel is already wet
    float slammingDeadriseRelief = 0.45f; // V-bottom relief: higher deadrise softens bottom impact loads
    float slammingDeadriseReferenceDegrees = 30.0f; // deadrise where full relief is reached
    float sectionalReentryAddedMassScale = 0.0f; // progressive deep-V wetting force; 0 disables
    float sectionalReentryMaxToWeight = 0.55f; // cap for the whole Wagner/sectional re-entry force
    float sectionalReentryForceResponse = 0.0f; // 1/s finite strip-pressure bandwidth; 0 is instantaneous
    float sectionalReentryMinimumAirborneSeconds = 0.015f; // rejects single-tick contact flicker
    bool sprayRootPlaningEnabled = false; // derive high-speed support from V-section/water intersections
    float sprayRootMinimumFroude = 0.70f;
    float sprayRootPreContactDepth = 0.015f; // m numerical contact skin, not a positional correction
    float sprayRootReferenceLiftCoefficient = 0.080f; // required pressure-patch area from W/(q*Cl)
    float sprayRootFullSupportFraction = 0.85f; // fraction of required area giving attached support
    float wagnerSprayRootExpansion = 1.12f; // liquid pile-up beyond geometric wedge intersection
    float visualPhysicsWaterlineError = 0.0f; // m, asset calibration telemetry
    float rideStatePlaningFroudeScale = 0.90f; // ride-cycle tracking begins below nominal planing onset
    float rideStateContactDutyResponse = 0.80f; // 1/s smoothing for recent wet/dry duty cycle
    float aeratedWaterDensityLoss = 0.18f; // density/load loss in steep aerated crests, 0 disables
    float impactAerationFeedbackScale = 0.0f; // dissipated landing energy returned as local aeration
    float impactAerationLifetimeSeconds = 1.8f;
    float impactAerationRadiusScale = 0.85f; // radius as a multiple of beam
    float impactAerationDepthScale = 0.45f; // exponential depth decay as a multiple of radius
    float maxHydroForcePerStep = 250000.0f;

    float maxThrust = 18000.0f;          // N
    Vec3 propellerLocalPosition = Vec3(0.0f, -0.45f, -2.7f);
    Vec3 propellerLocalDirection = Vec3::Forward();
    float propellerTwinSeparation = 0.0f; // m between port/starboard drives; 0 keeps one centerline propulsor
    bool propellerCounterRotatingPair = false; // twin drives with opposite hands cancel most prop walk/roll torque
    float maxSteeringAngleRadians = Radians(28.0f);
    float maxPropTrimRadians = Radians(14.0f);
    float reverseThrustScale = 0.35f;
    float reverseSteeringScale = 0.55f; // reverse vectored thrust is weaker for docking control
    float propellerFullSubmersionDepth = 0.25f;
    float engineIdleRpm = 800.0f;
    float engineMaxRpm = 5600.0f;
    float engineReverseMaxRpmScale = 0.55f;
    float engineResponse = 4.5f;         // 1/s first-order throttle response
    float enginePeakTorque = 320.0f;     // N*m at crankshaft, used for prop-load RPM sag
    float engineIdleTorqueScale = 0.18f; // fraction of peak torque available near idle/low throttle
    float engineLoadCoupling = 0.42f;    // 0 legacy target RPM, 1 strongest prop-load coupling
    float engineLoadRpmDropAtPeakTorque = 0.22f; // target-RPM drop when prop load ~= engine torque
    float engineMinLoadedRpmRatio = 0.48f;       // lower bound so heavy load cannot stall the sim engine
    float propellerGearRatio = 2.0f;     // engine rpm / shaft rpm
    float propellerDiameter = 0.36f;     // m
    float propellerPitch = 0.49f;        // m per revolution, used for zero-thrust advance estimate
    float propellerThrustCoefficient = 0.38f;
    float propellerTorqueCoefficient = 0.055f;
    float propellerTorqueRollScale = 0.18f;
    float propellerWalkSideForceScale = 0.035f; // transverse single-screw side force as a fraction of thrust
    float propellerWalkReverseMultiplier = 2.25f; // prop walk is most noticeable while backing/docking
    float propellerWalkSpeedFade = 4.0f;       // m/s through-water speed where prop walk fades out
    float propellerWalkDirection = 1.0f;       // +1 starboard force for ahead throttle, -1 for opposite prop hand
    float propellerVentilationExponent = 1.35f;
    float propellerVentilationAttackRate = 9.0f;   // 1/s, air ingestion builds quickly near surface
    float propellerVentilationRecoveryRate = 2.2f; // 1/s, recovery is slower once the prop is reburied
    float propellerVentilationTrimScale = 0.25f;
    float propellerVentilationSteeringScale = 0.12f;
    float propellerVentilationMaxThrustLoss = 0.70f;
    float surfacePiercingPropStartFroude = 0.0f; // high-speed prop wetness cap; 0 disables
    float surfacePiercingPropFullFroude = 0.0f;
    float surfacePiercingPropMaxSubmersion = 1.0f;
    float propellerReentryHookupStartSpeed = 0.45f; // m/s downward prop entry before surface cap relaxes
    float propellerReentryHookupFullSpeed = 3.0f;
    float propellerReentryHookupMaxBlend = 0.85f;
    float propellerCavitationLoadThreshold = 0.82f; // high load/low advance before thrust starts to break away
    float propellerCavitationThrottleThreshold = 0.70f;
    float propellerCavitationAttackRate = 7.0f;   // 1/s, cavitation forms quickly under high disk loading
    float propellerCavitationRecoveryRate = 5.0f; // 1/s, recovers faster than ventilation once load drops
    float propellerCavitationMaxThrustLoss = 0.16f;
    float propellerAerationMaxThrustLoss = 0.18f; // thrust/load loss in aerated whitewater
    float propellerWashControlSurfaceScale = 0.75f; // induced slipstream speed over rudders/skegs
    float propellerWashRadius = 0.70f;              // m, approximate slipstream radius aft of prop
    float propellerWashLength = 2.25f;              // m, how far the slipstream affects surfaces
    float propellerWashMaxSpeed = 16.0f;            // m/s numerical cap for low-speed authority
    float propellerWindmillingDragCoefficient = 0.035f; // disk/lower-unit drag when the prop is overrun
    float propellerWindmillingStartSpeed = 1.0f;        // m/s axial flow before neutral prop drag fades in
    float propellerOverrunDragScale = 0.60f;            // driven over-advance drag is weaker than neutral windmilling
    float propellerDragMaxToWeight = 0.10f;

    float planingStartFroude = 0.8f;
    float planingFullFroude = 1.2f;
    float minPlaningTrimDegrees = 2.0f;
    float maxPlaningTrimDegrees = 15.0f;
    float planingLiftScale = 1.0f;
    float planingLiftResponse = 18.0f;          // 1/s, finite pressure build-up for added Savitsky lift
    float planingLiftReleaseResponse = 0.0f;    // 1/s, finite pressure release while a wet patch remains; 0 is immediate
    float planingCenterOfPressureResponse = 16.0f; // 1/s, smooths torque arm migration on changing wet patches
    float planingCenterOfPressureReentryResponse = 72.0f; // faster spray-root relocation after flight
    float planingPitchDampingScale = 0.025f;    // running-surface lift change from pitch-rate normal velocity
    float planingPitchDampingMaxToWeight = 0.10f;
    float planingRollDampingScale = 0.035f;     // running-surface edge lift from roll-rate normal velocity
    float planingRollDampingMaxToWeight = 0.08f;
    float sternReentryPitchDampingScale = 0.0f; // bow-down pitch-rate damper when aft running surface re-enters
    float sternReentryPitchDampingMaxToWeight = 0.0f;
    float sternReentryAftAreaFullRatio = 0.030f;
    float planingVentilationAttackRate = 7.5f;  // 1/s, air/disturbed water reaches the running surface quickly
    float planingVentilationRecoveryRate = 2.0f; // 1/s, clean attached planing flow recovers more slowly
    float planingVentilationFullAreaRatio = 0.015f; // projected planing area / (beam * Lwl) for fully aired contact
    float planingVentilationCleanAreaRatio = 0.045f; // area ratio where clean attached planing support is restored
    float planingVentilationMaxLiftLoss = 0.28f; // fraction of Savitsky correction lost at full ventilation
    float planingVentilationDragScale = 0.08f;   // disturbed-flow drag as a fraction of target planing lift
    float planingDragScale = 0.55f;              // drag paired with added Savitsky lift, roughly lift * tan(trim)
    float planingSprayDragCoefficient = 0.00055f; // extra chine/spray drag while riding on planing surfaces
    float planingDragMaxToWeight = 0.20f;
    float maxPlaningLiftToWeight = 1.25f;
    float minPlaningBeamFraction = 0.35f; // keeps narrow wet patches from collapsing empirical beam to zero
    float savitskyEquilibriumBlend = 0.0f; // 0 old wet-patch target, 1 blends toward iterative Savitsky support
    float savitskyEquilibriumLiftToWeight = 0.72f; // full-planing dynamic support target as fraction of weight
    float savitskyEquilibriumWettedLengthBlend = 0.35f; // how strongly solved trim shortens/extends lambda
    int savitskyEquilibriumIterations = 5;
    float airedOutStartFroude = 0.0f; // high-speed running support from tiny pad/strake contact; 0 disables
    float airedOutFullFroude = 0.0f;
    float airedOutLiftToWeight = 0.0f;
    float airedOutCenterOfPressureFromTransom = 0.12f;
    float airedOutPlaningAreaCleanRatio = 0.012f;
    float airedOutAftContactFullRatio = 0.040f; // aft projected area / beam*Lwl for full aired-out support
    float bottomNormalYThreshold = -0.25f; // outward normal Y below this is considered bottom/planing surface
    float transomNormalZThreshold = -0.65f; // local aft-facing panels below this are treated as the transom
    float transomVentilationStartFroude = 0.45f; // wet-transom suction starts relieving as stern flow separates
    float transomVentilationFullFroude = 0.85f;
    float transomVentilatedSuctionScale = 0.18f; // residual suction drag after the transom is ventilated/dry

    float waveResistanceScale = 1.0f;
    float waveResistanceCoefficient = 0.018f;  // displacement/semi-planing wave-making drag scale
    float waveResistanceHumpFroude = 0.55f;    // typical resistance hump before planing support dominates
    float waveResistanceHumpWidth = 0.18f;
    float waveResistancePlaningRelief = 0.82f; // fraction removed by full planing blend
    float waveResistanceMaxToWeight = 0.45f;   // numerical cap as a multiple of boat weight
    float waveSlopeResistanceScale = 0.30f;    // extra resistance when driving up a local wave face
    float waveSlopeResistanceMaxToWeight = 0.14f;
    float bowImpactScale = 0.14f;              // forebody impact load when driving into a steep rising face
    float bowImpactVerticalScale = 0.30f;      // upward component paired with bow wave-impact drag
    float bowImpactProbeHeight = -0.12f;       // local Y for lower forebody wave-face contact
    float bowImpactStartDepth = -0.04f;        // m, impact can begin just before the lower bow is buried
    float bowImpactFullDepth = 0.34f;          // m of lower-bow immersion for full wave-face impact
    float bowImpactStartSlope = 0.06f;         // encounter slope where green-water/bow impact starts
    float bowImpactFullSlope = 0.22f;
    float bowImpactStartFroude = 0.35f;
    float bowImpactFullFroude = 1.05f;
    float bowImpactMaxToWeight = 0.14f;
    float followingSeaSurfScale = 0.16f;       // downhill push when running down a following/quartering wave face
    float followingSeaYawScale = 0.30f;        // lateral stern shove from quartering wave slope
    float followingSeaStartFroude = 0.35f;
    float followingSeaFullFroude = 0.90f;
    float followingSeaMaxToWeight = 0.08f;
    float bowFlareReserveScale = 0.35f;        // extra bow flare/reserve buoyancy when the forebody stuffs
    float bowFlareDragScale = 0.30f;           // aft impulse paired with bow flare lift
    float bowFlareStartDepth = 0.10f;          // m of bow probe immersion before reserve force starts
    float bowFlareFullDepth = 0.65f;           // m of bow probe immersion for full reserve response
    float bowFlareProbeHeight = 0.15f;         // local Y of the bow reserve probe, near lower topsides
    float bowFlareStartFroude = 0.45f;
    float bowFlareFullFroude = 0.95f;
    float bowFlareMaxToWeight = 0.25f;
    float bowSteeringScale = 0.22f;            // lateral bow bite when the forebody is buried and sideslipping
    float bowSteeringDragScale = 0.18f;        // speed loss paired with bow steering side load
    float bowSteeringMaxToWeight = 0.12f;
    float squatScale = 1.0f;                    // stern sinkage/bow-up tendency near the resistance hump
    float squatHumpFroude = 0.62f;
    float squatHumpWidth = 0.22f;
    float squatMaxToWeight = 0.10f;
    float squatCenterFromTransom = 0.22f;       // 0 transom, 1 forward end of wetted bottom
    float airDensity = 1.225f;                  // kg/m^3 near sea level
    float aerodynamicDragCoefficient = 0.72f;
    float aerodynamicSideCoefficient = 0.85f;
    float aerodynamicFrontalArea = 2.15f;       // m^2
    float aerodynamicSideArea = 4.80f;          // m^2
    float aerodynamicMaxToWeight = 0.25f;
    Vec3 aerodynamicCenterLocalPosition = Vec3(0.0f, 0.65f, -0.10f);
    float bowGroundEffectScale = 0.0f;           // pneumatic cushion before the forebody stuffs
    float bowGroundEffectStartClearance = 1.15f; // m above water where cushion starts
    float bowGroundEffectFullClearance = 0.12f;  // m above water for full cushion
    float bowGroundEffectProbeHeight = -0.34f;
    float bowGroundEffectMaxToWeight = 0.0f;
    float hydrodynamicPitchDampingCoefficient = 0.010f; // resists porpoising/pitch-rate growth
    float hydrodynamicYawDampingCoefficient = 0.006f;
    float hydrodynamicRollDampingCoefficient = 0.025f;
    float hydrodynamicAngularDampingMaxToWeightLever = 0.20f;
    float turnBankingMomentScale = 0.30f;       // inward roll moment from chine/rudder side load on plane
    float turnBankingMomentMaxToWeightBeam = 0.18f;

    std::vector<HydroControlSurface> controlSurfaces;
    std::vector<HydroTrimTab> trimTabs;
};

struct HullMesh {
    std::vector<Vec3> vertices;
    std::vector<std::uint32_t> indices; // triplets, outward winding
};

// Shared longitudinal V-bottom geometry extracted from the actual physics
// hull. Rendering probes, spray-root contact, and water-entry forces use these
// same points so a visual asset cannot silently have a different waterline.
struct PlaningHullSectionGeometry {
    float localZ = 0.0f;
    Vec3 keelLocal = Vec3::Zero();
    Vec3 portChineLocal = Vec3::Zero();
    Vec3 starboardChineLocal = Vec3::Zero();
};

struct RigidBodyState {
    Vec3 position = Vec3::Zero();
    Quat orientation = Quat::Identity();
    Vec3 centerOfMassLocal = Vec3::Zero();
    Vec3 linearVelocity = Vec3::Zero();  // world-space m/s
    Vec3 angularVelocity = Vec3::Zero(); // world-space rad/s
    float mass = 1000.0f;                // kg, used only for caps/reference targets

    Vec3 CenterOfMassWorld() const {
        return position + orientation.Rotate(centerOfMassLocal);
    }
};

struct ForceTorque {
    Vec3 force = Vec3::Zero();
    Vec3 torque = Vec3::Zero(); // world torque about center of mass

    void AddForceAtPoint(const Vec3& forceWorld, const Vec3& pointWorld, const Vec3& centerOfMassWorld) {
        force += forceWorld;
        torque += Cross(pointWorld - centerOfMassWorld, forceWorld);
    }
};

struct HydroDebugState {
    std::size_t sourceTriangleCount = 0;
    std::size_t submergedTriangleCount = 0;

    float submergedArea = 0.0f;
    float planingArea = 0.0f;
    float speed = 0.0f;             // forward speed through the local water reference, m/s
    float speedThroughWater = 0.0f; // horizontal speed relative to the local water reference, m/s
    float speedOverGround = 0.0f;   // horizontal world speed, m/s
    float lengthFroude = 0.0f;
    float planingSpeed = 0.0f;
    float planingLengthFroude = 0.0f;
    float slipAngleDegrees = 0.0f;
    float trimDegrees = 0.0f;
    float wettedLengthBeamRatio = 0.0f;
    float effectivePlaningBeam = 0.0f;
    float planingAreaRatio = 0.0f;
    float planingVentilation = 0.0f;
    float submergedAeration = 0.0f;
    float planingAeration = 0.0f;
    float centerWaterHeight = 0.0f;
    float bowWaterHeight = 0.0f;
    float sternWaterHeight = 0.0f;
    float portWaterHeight = 0.0f;
    float starboardWaterHeight = 0.0f;
    float waveForwardSlope = 0.0f;       // positive means water rises ahead of the bow
    float waveLateralSlope = 0.0f;       // positive means water rises to starboard
    float waveEncounterPathSlope = 0.0f; // signed slope along horizontal through-water travel
    float waveClimbSlope = 0.0f;         // positive part used by wave-slope resistance
    float waveEncounterPitchDegrees = 0.0f;
    float waveEncounterRollDegrees = 0.0f;

    HydroRidePhase ridePhase = HydroRidePhase::Displacement;
    float ridePhaseTime = 0.0f;
    float hullContact01 = 0.0f;
    float aftPlaningContact01 = 0.0f;
    float midPlaningContact01 = 0.0f;
    float forePlaningContact01 = 0.0f;
    float contactDutyCycle = 1.0f;
    float airborneDuration = 0.0f;
    float lastAirborneDuration = 0.0f;
    bool touchdownEvent = false;
    std::uint32_t touchdownCount = 0;
    float touchdownPitchDegrees = 0.0f;
    float touchdownRollDegrees = 0.0f;
    float touchdownNormalSpeed = 0.0f;
    float touchdownFirstContactFromTransom = 0.0f;
    float touchdownFirstContactTime = 0.0f; // seconds after takeoff
    float sectionalWettedAreaGrowthRate = 0.0f;
    float touchdownIntegratedImpulse = 0.0f;
    float lastTouchdownIntegratedImpulse = 0.0f;
    float touchdownSpeedLoss = 0.0f;
    float lastTouchdownSpeedLoss = 0.0f;
    float propellerHookupDelay = 0.0f;
    float lastPropellerHookupDelay = 0.0f;
    float impactDissipationPower = 0.0f;
    float impactAerationEnergy = 0.0f;
    Vec3 impactAerationCenterWorld = Vec3::Zero();
    float impactAerationFeedback = 0.0f;
    float impactAerationRadius = 0.0f;
    float aftKeelDepth = -1000.0f;       // m below local surface; negative means clear
    float midKeelDepth = -1000.0f;
    float foreKeelDepth = -1000.0f;
    float portChineClearance = 1000.0f;  // m above local surface; negative means immersed
    float starboardChineClearance = 1000.0f;
    float maximumHullSideImmersion = 0.0f;
    float sprayRootWettedBeam = 0.0f;
    float sprayRootWettedLength = 0.0f;
    float sprayRootProjectedArea = 0.0f;
    float planingDynamicPressure = 0.0f;
    float planingPressureCoefficient = 0.0f;
    float sectionalAddedMass = 0.0f;
    float touchdownPenetrationBeforePeak = 0.0f;
    float touchdownPeakForce = 0.0f;
    float touchdownIncomingNormalMomentum = 0.0f;
    float touchdownOutgoingNormalMomentum = 0.0f;
    float touchdownNormalMomentumClosure = 0.0f;
    bool touchdownMomentumClosureComplete = false;
    float fullHullContactDuration = 0.0f;
    float chineSubmergedDuration = 0.0f;
    float visualPhysicsWaterlineError = 0.0f;

    Vec3 submergedCentroidWorld = Vec3::Zero();
    Vec3 centerOfBuoyancyWorld = Vec3::Zero();
    Vec3 planingCenterOfPressureWorld = Vec3::Zero();
    Vec3 propellerPositionWorld = Vec3::Zero();
    std::size_t propellerDriveCount = 0;
    float propellerDriveSeparation = 0.0f;
    Vec3 waterReferenceVelocity = Vec3::Zero();
    Vec3 horizontalThroughWaterVelocity = Vec3::Zero();
    Vec3 airReferenceVelocity = Vec3::Zero();
    Vec3 horizontalAirRelativeVelocity = Vec3::Zero(); // hull velocity relative to local air, horizontal m/s
    float airRelativeSpeed = 0.0f;

    Vec3 buoyancyForce = Vec3::Zero();
    Vec3 viscousDragForce = Vec3::Zero();
    Vec3 pressureDragForce = Vec3::Zero();
    Vec3 lateralDragForce = Vec3::Zero();
    Vec3 keelLateralForce = Vec3::Zero();
    Vec3 addedMassForce = Vec3::Zero();
    Vec3 heaveDampingForce = Vec3::Zero();
    Vec3 slammingForce = Vec3::Zero();
    Vec3 sectionalReentryForce = Vec3::Zero();
    Vec3 waveResistanceForce = Vec3::Zero();
    Vec3 waveSlopeResistanceForce = Vec3::Zero();
    Vec3 followingSeaSurfForce = Vec3::Zero();
    Vec3 bowImpactForce = Vec3::Zero();
    Vec3 bowFlareForce = Vec3::Zero();
    Vec3 bowSteeringForce = Vec3::Zero();
    Vec3 squatForce = Vec3::Zero();
    Vec3 aerodynamicForce = Vec3::Zero();
    Vec3 bowGroundEffectForce = Vec3::Zero();
    Vec3 planingCorrectionForce = Vec3::Zero();
    Vec3 planingDragForce = Vec3::Zero();
    Vec3 planingPitchDampingForce = Vec3::Zero();
    Vec3 planingRollDampingForce = Vec3::Zero();
    Vec3 sternReentryPitchDampingForce = Vec3::Zero();
    Vec3 chineRailForce = Vec3::Zero();
    Vec3 controlSurfaceForce = Vec3::Zero();
    Vec3 trimTabForce = Vec3::Zero();
    Vec3 thrustForce = Vec3::Zero();
    Vec3 propellerDragForce = Vec3::Zero();
    Vec3 propellerWalkForce = Vec3::Zero();
    Vec3 propellerTorque = Vec3::Zero();
    Vec3 hydrodynamicDampingTorque = Vec3::Zero();
    Vec3 turnBankingTorque = Vec3::Zero();

    float waveResistanceDragCoefficient = 0.0f;
    float planingTargetLiftUp = 0.0f;
    float planingExistingDynamicLiftUp = 0.0f;
    float planingMissingLiftUp = 0.0f;
    float planingAppliedLiftUp = 0.0f;
    float planingLiftLagRatio = 1.0f;
    float planingCenterOfPressureLag = 0.0f;
    float savitskyEquilibriumTrimDegrees = 0.0f;
    float savitskyEquilibriumLambda = 0.0f;
    float savitskyEquilibriumLiftUp = 0.0f;
    float savitskyEquilibriumDragMagnitude = 0.0f;
    float savitskyEquilibriumCenterOfPressureFraction = 0.0f;
    float planingPitchDampingSpeed = 0.0f;
    float planingRollDampingSpeed = 0.0f;
    float planingTrimDragMagnitude = 0.0f;
    float planingSprayDragMagnitude = 0.0f;
    float planingVentilationDragMagnitude = 0.0f;
    float keelLateralSubmersion = 0.0f;
    float keelLateralAngleDegrees = 0.0f;
    float engineRpm = 0.0f;
    float engineCommandRpm = 0.0f;
    float engineTorqueAvailable = 0.0f;
    float engineLoadRatio = 0.0f;
    float engineLoadRpmDrop = 0.0f;
    float propellerRps = 0.0f;
    float propellerAdvanceRatio = 0.0f;
    float propellerShaftTorque = 0.0f;
    float propellerSubmersion = 0.0f;
    float propellerReentryHookup = 0.0f;
    float propellerThrustCoefficient = 0.0f;
    float propellerVentilation = 0.0f;
    float propellerCavitation = 0.0f;
    float propellerAeration = 0.0f;
    float propellerWashSpeed = 0.0f;
    float trimTabDeployment = 0.0f;
    float trimTabAeration = 0.0f;
    float chineRailEngagement = 0.0f;
    float controlSurfaceVentilation = 0.0f;
    float controlSurfaceAeration = 0.0f;
    float bowImpactEngagement = 0.0f;
    float bowFlareImmersion = 0.0f;
    float bowSteeringEngagement = 0.0f;
    float transomVentilation = 0.0f;
    float slammingWetnessRate = 0.0f;
    float slammingDeadriseFactor = 1.0f;
    std::uint32_t cappedForceCount = 0;
    float cappedForceMagnitudeLost = 0.0f;
    float maxForceCapRatio = 0.0f;
};

class BoatHydroController {
public:
    explicit BoatHydroController(const BoatHydroParams& params = BoatHydroParams());

    void SetParams(const BoatHydroParams& params);
    const BoatHydroParams& GetParams() const { return params_; }
    void ResetDynamicState();

    void SetHullMesh(const HullMesh& simplifiedHullMesh);
    std::size_t GetHullTriangleCount() const { return triangles_.size(); }
    const std::vector<PlaningHullSectionGeometry>& GetPlaningHullSections() const {
        return planingHullSections_;
    }

    ForceTorque ComputeForces(
        const RigidBodyState& body,
        const BoatInput& input,
        float fixedDt,
        const IWaterSurface& water);

    const HydroDebugState& GetLastDebugState() const { return lastDebug_; }

private:
    struct PrecomputedTriangle {
        Vec3 localA = Vec3::Zero();
        Vec3 localB = Vec3::Zero();
        Vec3 localC = Vec3::Zero();
        Vec3 localNormal = Vec3::Up();
        Vec3 localCentroid = Vec3::Zero();
        float area = 0.0f;
        bool isPlaningSurface = false;
        bool isTransomSurface = false;
    };

    BoatHydroParams params_;
    std::vector<PrecomputedTriangle> triangles_;
    std::vector<PlaningHullSectionGeometry> planingHullSections_;
    std::vector<float> previousAddedMassNormalVelocity_;
    std::vector<std::uint8_t> previousAddedMassValid_;
    std::vector<float> previousSlammingWetness_;
    std::vector<std::uint8_t> previousSlammingWetnessValid_;
    std::vector<float> previousSectionEntryMomentum_;
    std::vector<std::uint8_t> previousSectionContactValid_;
    std::vector<float> sectionEntryForceState_;
    std::vector<float> sectionPortSprayRootWidth_;
    std::vector<float> sectionStarboardSprayRootWidth_;
    std::vector<float> controlSurfaceVentilationState_;
    HydroDebugState lastDebug_;
    float engineRpm_ = 0.0f;
    float propellerVentilation_ = 0.0f;
    float propellerCavitation_ = 0.0f;
    float planingLiftState_ = 0.0f;
    float planingVentilation_ = 0.0f;
    Vec3 planingCenterOfPressureLocalState_ = Vec3::Zero();
    bool planingCenterOfPressureStateValid_ = false;
    HydroRidePhase ridePhase_ = HydroRidePhase::Displacement;
    float ridePhaseTime_ = 0.0f;
    float airborneDuration_ = 0.0f;
    float lastAirborneDuration_ = 0.0f;
    float contactDutyCycle_ = 1.0f;
    std::uint32_t touchdownCount_ = 0;
    float touchdownPitchDegrees_ = 0.0f;
    float touchdownRollDegrees_ = 0.0f;
    float touchdownNormalSpeed_ = 0.0f;
    float touchdownFirstContactFromTransom_ = 0.0f;
    float touchdownIntegratedImpulse_ = 0.0f;
    float lastTouchdownIntegratedImpulse_ = 0.0f;
    float touchdownSpeedLoss_ = 0.0f;
    float lastTouchdownSpeedLoss_ = 0.0f;
    float takeoffForwardSpeed_ = 0.0f;
    float timeSinceTouchdown_ = 0.0f;
    float lastPropellerHookupDelay_ = 0.0f;
    float impactAerationEnergy_ = 0.0f;
    Vec3 impactAerationCenterWorld_ = Vec3::Zero();
    Vec3 impactAerationAdvectionVelocity_ = Vec3::Zero();
    float impactAerationFeedback_ = 0.0f;
    float impactAerationRadius_ = 0.0f;
    float previousPlaningProjectedArea_ = 0.0f;
    float previousHullContact01_ = 1.0f;
    bool previousPlaningAreaValid_ = false;
    float touchdownInitialKeelDepth_ = 0.0f;
    float touchdownPeakForce_ = 0.0f;
    float touchdownPenetrationBeforePeak_ = 0.0f;
    float touchdownIncomingNormalMomentum_ = 0.0f;
    float touchdownOutgoingNormalMomentum_ = 0.0f;
    float touchdownNetNormalImpulse_ = 0.0f;
    bool touchdownMomentumClosureComplete_ = false;
    bool touchdownMomentumAuditActive_ = false;
    float touchdownMomentumAuditTime_ = 0.0f;
    Vec3 touchdownContactNormalWorld_ = Vec3::Up();
    Vec3 touchdownContactLocal_ = Vec3::Zero();
    float fullHullContactDuration_ = 0.0f;
    float chineSubmergedDuration_ = 0.0f;
};

} // namespace BoatPhysics
