#include "BoatPhysics/BoatPresets.h"

namespace BoatPhysics {

ReferenceSpeedboatPreset MakeReferenceSpeedboatPreset() {
    ReferenceSpeedboatPreset preset;
    preset.displayName = "Planing speedboat";

    preset.hullDimensions.length = 6.5f;
    preset.hullDimensions.beam = 2.35f;
    preset.hullDimensions.deadriseDegrees = 18.0f;
    preset.hullDimensions.longitudinalSegments = 16;

    preset.hydroParams.beam = preset.hullDimensions.beam;
    preset.hydroParams.waterlineLength = preset.hullDimensions.length;
    preset.hydroParams.deadriseDegrees = preset.hullDimensions.deadriseDegrees;
    preset.hydroParams.maxThrust = 17500.0f;
    preset.hydroParams.maxHydroForcePerStep = 180000.0f;
    preset.hydroParams.propellerLocalPosition = Vec3(0.0f, -0.85f, -2.8f);
    preset.hydroParams.propellerFullSubmersionDepth = 0.30f;
    preset.hydroParams.maxPropTrimRadians = Radians(28.0f);
    preset.hydroParams.engineIdleRpm = 800.0f;
    preset.hydroParams.engineMaxRpm = 5700.0f;
    preset.hydroParams.engineResponse = 4.2f;
    preset.hydroParams.enginePeakTorque = 315.0f;
    preset.hydroParams.engineLoadCoupling = 0.40f;
    preset.hydroParams.engineLoadRpmDropAtPeakTorque = 0.22f;
    preset.hydroParams.propellerGearRatio = 1.92f;
    preset.hydroParams.propellerDiameter = 0.36f;
    preset.hydroParams.propellerPitch = 0.50f;
    preset.hydroParams.propellerThrustCoefficient = 0.47f;
    preset.hydroParams.propellerTorqueCoefficient = 0.052f;
    preset.hydroParams.propellerTorqueRollScale = 0.16f;
    preset.hydroParams.propellerVentilationExponent = 1.45f;
    preset.hydroParams.viscousDragScale = 0.62f;
    preset.hydroParams.lateralDragAreaScale = 0.42f;
    preset.hydroParams.lateralDragMaxToWeight = 0.70f;
    preset.hydroParams.keelLateralArea = 0.045f;
    preset.hydroParams.keelLateralLiftSlope = 1.25f;
    preset.hydroParams.keelLateralMaxCoefficient = 0.42f;
    preset.hydroParams.keelLateralDragCoefficient = 0.025f;
    preset.hydroParams.keelLateralInducedDragScale = 0.08f;
    preset.hydroParams.keelLateralFullSubmersionDepth = 0.16f;
    preset.hydroParams.keelLateralPlaningRelief = 0.62f;
    preset.hydroParams.keelLateralMaxToWeight = 0.06f;
    preset.hydroParams.keelLateralCenterLocalPosition = Vec3(0.0f, -0.46f, -0.85f);
    preset.hydroParams.chineRailWidth = 0.045f;
    preset.hydroParams.chineRailGripCoefficient = 0.18f;
    preset.hydroParams.chineRailLiftScale = 0.05f;
    preset.hydroParams.chineRailDragScale = 0.02f;
    preset.hydroParams.chineRailMaxToWeight = 0.05f;
    preset.hydroParams.waveResistanceScale = 0.58f;
    preset.hydroParams.planingLiftScale = 0.70f;
    preset.hydroParams.maxPlaningLiftToWeight = 0.95f;
    preset.hydroParams.minPlaningBeamFraction = 0.85f;
    preset.hydroParams.transomVentilatedSuctionScale = 0.60f;
    preset.hydroParams.aerodynamicFrontalArea = 2.05f;
    preset.hydroParams.aerodynamicSideArea = 4.65f;
    preset.hydroParams.aerodynamicCenterLocalPosition = Vec3(0.0f, 0.72f, -0.10f);
    preset.hydroParams.turnBankingMomentScale = 0.55f;
    preset.hydroParams.turnBankingMomentMaxToWeightBeam = 0.24f;

    HydroControlSurface rudder;
    rudder.localPosition = Vec3(0.0f, -0.72f, -2.95f);
    rudder.localChordDirection = Vec3::Forward();
    rudder.localSpanAxis = Vec3::Up();
    rudder.area = 0.075f;
    rudder.liftSlope = 3.1f;
    rudder.maxLiftCoefficient = 0.66f;
    rudder.dragCoefficient = 0.08f;
    rudder.inducedDragScale = 2.45f;
    rudder.steeringInfluence = 1.0f;
    rudder.maxDeflectionRadians = Radians(24.0f);
    rudder.fullSubmersionDepth = 0.22f;
    preset.hydroParams.controlSurfaces.push_back(rudder);

    HydroControlSurface skeg;
    skeg.localPosition = Vec3(0.0f, -0.42f, -0.55f);
    skeg.localChordDirection = Vec3::Forward();
    skeg.localSpanAxis = Vec3::Up();
    skeg.area = 0.10f;
    skeg.liftSlope = 1.9f;
    skeg.maxLiftCoefficient = 0.50f;
    skeg.dragCoefficient = 0.07f;
    skeg.inducedDragScale = 1.10f;
    skeg.steeringInfluence = 0.0f;
    skeg.fullSubmersionDepth = 0.18f;
    preset.hydroParams.controlSurfaces.push_back(skeg);

    HydroTrimTab portTab;
    portTab.localPosition = Vec3(-0.72f, -0.27f, -3.05f);
    portTab.area = 0.105f;
    portTab.liftSlope = 3.2f;
    portTab.maxLiftCoefficient = 0.80f;
    portTab.dragCoefficient = 0.10f;
    portTab.inducedDragScale = 0.42f;
    portTab.maxDeflectionRadians = Radians(13.0f);
    portTab.fullSubmersionDepth = 0.10f;
    preset.hydroParams.trimTabs.push_back(portTab);

    HydroTrimTab starboardTab = portTab;
    starboardTab.localPosition.x = -portTab.localPosition.x;
    preset.hydroParams.trimTabs.push_back(starboardTab);

    preset.simulatorConfig.mass = 950.0f;
    preset.simulatorConfig.inertiaLocal = Vec3(850.0f, 1550.0f, 1050.0f);
    preset.simulatorConfig.centerOfMassLocal = Vec3(0.0f, 0.02f, -0.68f);
    preset.simulatorConfig.angularDamping = 0.35f;

    preset.initialState.position = Vec3(0.0f, -0.06f, 0.0f);
    preset.initialState.mass = preset.simulatorConfig.mass;
    preset.initialState.centerOfMassLocal = preset.simulatorConfig.centerOfMassLocal;

    return preset;
}

BoatPreset MakeReferenceDisplacementBoatPreset() {
    BoatPreset preset;
    preset.displayName = "Displacement motorboat";

    preset.hullDimensions.length = 7.8f;
    preset.hullDimensions.beam = 2.75f;
    preset.hullDimensions.freeboard = 1.10f;
    preset.hullDimensions.transomChineY = -0.18f;
    preset.hullDimensions.deadriseDegrees = 10.0f;
    preset.hullDimensions.bowNarrowing = 0.72f;
    preset.hullDimensions.bowKeelRise = 0.45f;
    preset.hullDimensions.longitudinalSegments = 18;

    preset.hydroParams.beam = preset.hullDimensions.beam;
    preset.hydroParams.waterlineLength = preset.hullDimensions.length;
    preset.hydroParams.deadriseDegrees = preset.hullDimensions.deadriseDegrees;
    preset.hydroParams.maxHydroForcePerStep = 240000.0f;
    preset.hydroParams.maxThrust = 6500.0f;
    preset.hydroParams.propellerLocalPosition = Vec3(0.0f, -0.72f, -3.35f);
    preset.hydroParams.propellerFullSubmersionDepth = 0.42f;
    preset.hydroParams.engineIdleRpm = 700.0f;
    preset.hydroParams.engineMaxRpm = 3800.0f;
    preset.hydroParams.engineResponse = 2.8f;
    preset.hydroParams.enginePeakTorque = 235.0f;
    preset.hydroParams.engineLoadCoupling = 0.34f;
    preset.hydroParams.engineLoadRpmDropAtPeakTorque = 0.18f;
    preset.hydroParams.propellerGearRatio = 2.35f;
    preset.hydroParams.propellerDiameter = 0.42f;
    preset.hydroParams.propellerPitch = 0.36f;
    preset.hydroParams.propellerThrustCoefficient = 0.34f;
    preset.hydroParams.propellerTorqueCoefficient = 0.045f;
    preset.hydroParams.propellerTorqueRollScale = 0.08f;
    preset.hydroParams.propellerVentilationExponent = 1.10f;
    preset.hydroParams.pressureDragCoefficient = 1.45f;
    preset.hydroParams.suctionDragCoefficient = 0.08f;
    preset.hydroParams.viscousDragScale = 1.05f;
    preset.hydroParams.lateralDragAreaScale = 0.38f;
    preset.hydroParams.lateralDragMaxToWeight = 0.65f;
    preset.hydroParams.keelLateralArea = 0.16f;
    preset.hydroParams.keelLateralLiftSlope = 1.65f;
    preset.hydroParams.keelLateralMaxCoefficient = 0.72f;
    preset.hydroParams.keelLateralDragCoefficient = 0.035f;
    preset.hydroParams.keelLateralInducedDragScale = 0.10f;
    preset.hydroParams.keelLateralFullSubmersionDepth = 0.30f;
    preset.hydroParams.keelLateralPlaningRelief = 0.15f;
    preset.hydroParams.keelLateralMaxToWeight = 0.12f;
    preset.hydroParams.keelLateralCenterLocalPosition = Vec3(0.0f, -0.52f, -0.60f);
    preset.hydroParams.addedMassScale = 0.085f;
    preset.hydroParams.addedMassMaxToWeight = 0.55f;
    preset.hydroParams.waveResistanceScale = 1.55f;
    preset.hydroParams.waveResistanceCoefficient = 0.026f;
    preset.hydroParams.waveResistanceHumpFroude = 0.50f;
    preset.hydroParams.waveResistanceHumpWidth = 0.16f;
    preset.hydroParams.waveResistancePlaningRelief = 0.25f;
    preset.hydroParams.planingLiftScale = 0.08f;
    preset.hydroParams.maxPlaningLiftToWeight = 0.18f;
    preset.hydroParams.planingStartFroude = 0.95f;
    preset.hydroParams.planingFullFroude = 1.35f;
    preset.hydroParams.minPlaningTrimDegrees = 1.0f;
    preset.hydroParams.maxPlaningTrimDegrees = 8.0f;
    preset.hydroParams.aerodynamicDragCoefficient = 0.82f;
    preset.hydroParams.aerodynamicSideCoefficient = 0.92f;
    preset.hydroParams.aerodynamicFrontalArea = 3.05f;
    preset.hydroParams.aerodynamicSideArea = 7.20f;
    preset.hydroParams.aerodynamicCenterLocalPosition = Vec3(0.0f, 0.82f, -0.20f);

    HydroControlSurface rudder;
    rudder.localPosition = Vec3(0.0f, -0.68f, -3.55f);
    rudder.localChordDirection = Vec3::Forward();
    rudder.localSpanAxis = Vec3::Up();
    rudder.area = 0.36f;
    rudder.liftSlope = 4.0f;
    rudder.maxLiftCoefficient = 1.1f;
    rudder.dragCoefficient = 0.10f;
    rudder.inducedDragScale = 0.14f;
    rudder.steeringInfluence = 1.0f;
    rudder.maxDeflectionRadians = Radians(32.0f);
    rudder.fullSubmersionDepth = 0.35f;
    preset.hydroParams.controlSurfaces.push_back(rudder);

    HydroControlSurface keel;
    keel.localPosition = Vec3(0.0f, -0.44f, -0.35f);
    keel.localChordDirection = Vec3::Forward();
    keel.localSpanAxis = Vec3::Up();
    keel.area = 0.42f;
    keel.liftSlope = 2.8f;
    keel.maxLiftCoefficient = 0.85f;
    keel.dragCoefficient = 0.09f;
    keel.inducedDragScale = 0.12f;
    keel.steeringInfluence = 0.0f;
    keel.fullSubmersionDepth = 0.30f;
    preset.hydroParams.controlSurfaces.push_back(keel);

    preset.simulatorConfig.mass = 1850.0f;
    preset.simulatorConfig.inertiaLocal = Vec3(2200.0f, 3900.0f, 2700.0f);
    preset.simulatorConfig.centerOfMassLocal = Vec3(0.0f, -0.03f, -0.62f);
    preset.simulatorConfig.angularDamping = 0.42f;

    preset.initialState.position = Vec3(0.0f, -0.12f, 0.0f);
    preset.initialState.mass = preset.simulatorConfig.mass;
    preset.initialState.centerOfMassLocal = preset.simulatorConfig.centerOfMassLocal;

    return preset;
}

BoatPreset MakeOffshore47DeepVPreset() {
    BoatPreset preset;
    preset.displayName = "Offshore 47 deep-V";

    preset.hullDimensions.length = 14.33f; // 47 ft class in SI units.
    preset.hullDimensions.beam = 2.85f;
    preset.hullDimensions.freeboard = 1.28f;
    preset.hullDimensions.transomChineY = -0.12f;
    preset.hullDimensions.deadriseDegrees = 24.0f;
    preset.hullDimensions.bowNarrowing = 0.78f;
    preset.hullDimensions.bowKeelRise = 0.52f;
    preset.hullDimensions.longitudinalSegments = 20;

    preset.hydroParams.beam = preset.hullDimensions.beam;
    preset.hydroParams.waterlineLength = preset.hullDimensions.length;
    preset.hydroParams.deadriseDegrees = preset.hullDimensions.deadriseDegrees;
    preset.hydroParams.maxHydroForcePerStep = 620000.0f;
    preset.hydroParams.maxThrust = 70000.0f;
    preset.hydroParams.propellerLocalPosition = Vec3(0.0f, -1.28f, -6.35f);
    preset.hydroParams.propellerTwinSeparation = 1.36f;
    preset.hydroParams.propellerCounterRotatingPair = true;
    preset.hydroParams.propellerFullSubmersionDepth = 0.30f;
    preset.hydroParams.maxSteeringAngleRadians = Radians(36.0f);
    preset.hydroParams.reverseThrustScale = 0.62f;
    preset.hydroParams.reverseSteeringScale = 0.68f;
    preset.hydroParams.maxPropTrimRadians = Radians(24.0f);
    preset.hydroParams.engineIdleRpm = 850.0f;
    preset.hydroParams.engineMaxRpm = 5400.0f;
    preset.hydroParams.engineReverseMaxRpmScale = 0.72f;
    preset.hydroParams.engineResponse = 3.2f;
    preset.hydroParams.enginePeakTorque = 980.0f; // Twin-engine equivalent torque.
    preset.hydroParams.engineLoadCoupling = 0.48f;
    preset.hydroParams.engineLoadRpmDropAtPeakTorque = 0.26f;
    preset.hydroParams.engineMinLoadedRpmRatio = 0.52f;
    preset.hydroParams.propellerGearRatio = 1.36f;
    preset.hydroParams.propellerDiameter = 0.47f;
    preset.hydroParams.propellerPitch = 0.86f;
    preset.hydroParams.propellerThrustCoefficient = 0.58f;
    preset.hydroParams.propellerTorqueCoefficient = 0.060f;
    preset.hydroParams.propellerTorqueRollScale = 0.10f;
    preset.hydroParams.propellerWalkSideForceScale = 0.018f;
    preset.hydroParams.propellerWalkReverseMultiplier = 1.65f;
    preset.hydroParams.propellerVentilationExponent = 1.30f;
    preset.hydroParams.propellerVentilationTrimScale = 0.18f;
    preset.hydroParams.propellerVentilationSteeringScale = 0.05f;
    preset.hydroParams.propellerVentilationMaxThrustLoss = 0.46f;
    preset.hydroParams.propellerCavitationLoadThreshold = 0.88f;
    preset.hydroParams.propellerCavitationMaxThrustLoss = 0.12f;
    preset.hydroParams.propellerWashControlSurfaceScale = 0.90f;
    preset.hydroParams.propellerWashRadius = 1.10f;
    preset.hydroParams.propellerWashLength = 4.40f;
    preset.hydroParams.propellerWashMaxSpeed = 23.0f;
    preset.hydroParams.propellerDragMaxToWeight = 0.07f;
    preset.hydroParams.pressureDragCoefficient = 1.10f;
    preset.hydroParams.suctionDragCoefficient = 0.035f;
    preset.hydroParams.viscousDragScale = 0.54f;
    preset.hydroParams.lateralDragAreaScale = 0.30f;
    preset.hydroParams.lateralDragMaxToWeight = 0.62f;
    preset.hydroParams.keelLateralArea = 0.08f;
    preset.hydroParams.keelLateralLiftSlope = 1.10f;
    preset.hydroParams.keelLateralMaxCoefficient = 0.36f;
    preset.hydroParams.keelLateralDragCoefficient = 0.026f;
    preset.hydroParams.keelLateralInducedDragScale = 0.08f;
    preset.hydroParams.keelLateralFullSubmersionDepth = 0.24f;
    preset.hydroParams.keelLateralPlaningRelief = 0.70f;
    preset.hydroParams.keelLateralMaxToWeight = 0.07f;
    preset.hydroParams.keelLateralCenterLocalPosition = Vec3(0.0f, -0.62f, -1.95f);
    preset.hydroParams.chineRailWidth = 0.070f;
    preset.hydroParams.chineRailGripCoefficient = 0.17f;
    preset.hydroParams.chineRailLiftScale = 0.055f;
    preset.hydroParams.chineRailDragScale = 0.025f;
    preset.hydroParams.chineRailMaxToWeight = 0.060f;
    preset.hydroParams.addedMassScale = 0.110f;
    preset.hydroParams.addedMassHeaveMultiplier = 3.20f;
    preset.hydroParams.addedMassMaxToWeight = 1.05f;
    preset.hydroParams.heaveDampingCoefficient = 4.60f;
    preset.hydroParams.heaveDampingMaxToWeight = 0.92f;
    preset.hydroParams.physicsMinWavelength = 3.40f;
    preset.hydroParams.slammingStrength = 0.28f;
    preset.hydroParams.slammingEntryRateForFullForce = 7.5f;
    preset.hydroParams.slammingSteadySubmergedScale = 0.055f;
    preset.hydroParams.slammingDeadriseRelief = 0.58f;
    preset.hydroParams.waveResistanceScale = 0.70f;
    preset.hydroParams.waveResistanceCoefficient = 0.015f;
    preset.hydroParams.waveResistanceHumpFroude = 0.52f;
    preset.hydroParams.waveResistanceHumpWidth = 0.17f;
    preset.hydroParams.waveResistancePlaningRelief = 0.86f;
    preset.hydroParams.waveSlopeResistanceScale = 0.24f;
    preset.hydroParams.bowImpactScale = 0.10f;
    preset.hydroParams.bowImpactVerticalScale = 0.24f;
    preset.hydroParams.bowFlareReserveScale = 0.28f;
    preset.hydroParams.bowSteeringScale = 0.14f;
    preset.hydroParams.followingSeaSurfScale = 0.12f;
    preset.hydroParams.followingSeaYawScale = 0.18f;
    preset.hydroParams.squatScale = 0.82f;
    preset.hydroParams.planingStartFroude = 0.78f;
    preset.hydroParams.planingFullFroude = 1.18f;
    preset.hydroParams.minPlaningTrimDegrees = 2.0f;
    preset.hydroParams.maxPlaningTrimDegrees = 12.0f;
    preset.hydroParams.planingLiftScale = 0.82f;
    preset.hydroParams.planingLiftResponse = 12.0f;
    preset.hydroParams.planingCenterOfPressureResponse = 11.0f;
    preset.hydroParams.planingPitchDampingScale = 0.052f;
    preset.hydroParams.planingPitchDampingMaxToWeight = 0.18f;
    preset.hydroParams.planingRollDampingScale = 0.045f;
    preset.hydroParams.planingRollDampingMaxToWeight = 0.10f;
    preset.hydroParams.planingVentilationMaxLiftLoss = 0.22f;
    preset.hydroParams.planingDragScale = 0.48f;
    preset.hydroParams.planingSprayDragCoefficient = 0.00042f;
    preset.hydroParams.planingDragMaxToWeight = 0.18f;
    preset.hydroParams.maxPlaningLiftToWeight = 1.05f;
    preset.hydroParams.minPlaningBeamFraction = 0.78f;
    preset.hydroParams.savitskyEquilibriumBlend = 0.45f;
    preset.hydroParams.savitskyEquilibriumLiftToWeight = 0.76f;
    preset.hydroParams.savitskyEquilibriumWettedLengthBlend = 0.42f;
    preset.hydroParams.savitskyEquilibriumIterations = 6;
    preset.hydroParams.transomVentilatedSuctionScale = 0.52f;
    preset.hydroParams.aerodynamicDragCoefficient = 0.82f;
    preset.hydroParams.aerodynamicSideCoefficient = 1.05f;
    preset.hydroParams.aerodynamicFrontalArea = 5.40f;
    preset.hydroParams.aerodynamicSideArea = 22.0f;
    preset.hydroParams.aerodynamicMaxToWeight = 0.30f;
    preset.hydroParams.aerodynamicCenterLocalPosition = Vec3(0.0f, 1.15f, -0.95f);
    preset.hydroParams.hydrodynamicPitchDampingCoefficient = 0.030f;
    preset.hydroParams.hydrodynamicYawDampingCoefficient = 0.0045f;
    preset.hydroParams.hydrodynamicRollDampingCoefficient = 0.042f;
    preset.hydroParams.turnBankingMomentScale = 0.42f;
    preset.hydroParams.turnBankingMomentMaxToWeightBeam = 0.18f;

    HydroControlSurface portDrive;
    portDrive.localPosition = Vec3(-0.68f, -1.12f, -6.70f);
    portDrive.localChordDirection = Vec3::Forward();
    portDrive.localSpanAxis = Vec3::Up();
    portDrive.area = 0.23f;
    portDrive.liftSlope = 3.8f;
    portDrive.maxLiftCoefficient = 0.92f;
    portDrive.dragCoefficient = 0.075f;
    portDrive.inducedDragScale = 1.05f;
    portDrive.steeringInfluence = 1.0f;
    portDrive.maxDeflectionRadians = Radians(34.0f);
    portDrive.fullSubmersionDepth = 0.24f;
    preset.hydroParams.controlSurfaces.push_back(portDrive);

    HydroControlSurface starboardDrive = portDrive;
    starboardDrive.localPosition.x = -portDrive.localPosition.x;
    preset.hydroParams.controlSurfaces.push_back(starboardDrive);

    HydroControlSurface centerSkeg;
    centerSkeg.localPosition = Vec3(0.0f, -0.66f, -2.35f);
    centerSkeg.localChordDirection = Vec3::Forward();
    centerSkeg.localSpanAxis = Vec3::Up();
    centerSkeg.area = 0.12f;
    centerSkeg.liftSlope = 1.7f;
    centerSkeg.maxLiftCoefficient = 0.42f;
    centerSkeg.dragCoefficient = 0.065f;
    centerSkeg.inducedDragScale = 0.70f;
    centerSkeg.steeringInfluence = 0.0f;
    centerSkeg.fullSubmersionDepth = 0.24f;
    preset.hydroParams.controlSurfaces.push_back(centerSkeg);

    HydroTrimTab portTab;
    portTab.localPosition = Vec3(-0.98f, -0.34f, -6.95f);
    portTab.area = 0.26f;
    portTab.liftSlope = 3.0f;
    portTab.maxLiftCoefficient = 0.78f;
    portTab.dragCoefficient = 0.095f;
    portTab.inducedDragScale = 0.36f;
    portTab.maxDeflectionRadians = Radians(12.0f);
    portTab.fullSubmersionDepth = 0.13f;
    preset.hydroParams.trimTabs.push_back(portTab);

    HydroTrimTab starboardTab = portTab;
    starboardTab.localPosition.x = -portTab.localPosition.x;
    preset.hydroParams.trimTabs.push_back(starboardTab);

    preset.simulatorConfig.mass = 6400.0f;
    preset.simulatorConfig.inertiaLocal = Vec3(62000.0f, 82000.0f, 16000.0f);
    preset.simulatorConfig.centerOfMassLocal = Vec3(0.0f, -0.26f, -2.65f);
    preset.simulatorConfig.angularDamping = 0.48f;

    preset.initialState.position = Vec3(0.0f, -0.40f, 0.0f);
    preset.initialState.mass = preset.simulatorConfig.mass;
    preset.initialState.centerOfMassLocal = preset.simulatorConfig.centerOfMassLocal;
    preset.visualMeshLocalOffset = Vec3(0.0f, 0.18f, 0.0f);
    preset.visualMeshPitchOffsetRadians = Radians(-1.25f);

    return preset;
}

} // namespace BoatPhysics
