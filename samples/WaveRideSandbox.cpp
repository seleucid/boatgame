#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/OpenWaterWaveSurface.h"

#include <algorithm>
#include <iomanip>
#include <iostream>

using namespace BoatPhysics;

int main() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();

    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));

    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);

    const WindSeaPreset sea =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Moderate, Vec3(0.2f, 0.0f, 1.0f), 7);

    OpenWaterWaveSurface water;
    water.BuildWindSea(sea);

    BoatInput input;
    input.trim = 0.10f;
    const float dt = 1.0f / 120.0f;
    const float hullLength = std::max(preset.hullDimensions.length, 0.01f);

    std::cout << "time,speed_mps,speed_over_ground_mps,froude,planing_speed_mps,planing_froude,slip_angle_deg,trim_deg,trim_tabs,wetted_beam_m,transom_ventilation,submerged_aeration,planing_aeration,planing_ventilation,prop_aeration,wave_pitch_deg,wave_roll_deg,wave_path_slope,wave_climb_slope,planing_cp_from_transom,planing_cp_lag_m,engine_rpm,engine_load_ratio,engine_rpm_drop,advance_ratio,prop_ventilation,prop_cavitation,prop_wash_mps,prop_walk_x,prop_drag_z,trim_tab_y,trim_tab_z,trim_tab_aeration,chine_rail_x,chine_rail_y,chine_rail_z,submerged_area,wave_drag_z,wave_slope_drag_z,following_surf_x,following_surf_y,following_surf_z,bow_impact_engagement,bow_impact_y,bow_impact_z,bow_flare_immersion,bow_flare_y,bow_flare_z,bow_steering_engagement,bow_steering_x,bow_steering_z,squat_y,aero_z,lateral_drag_x,keel_lateral_x,keel_lateral_z,keel_lateral_angle_deg,added_mass_y,slamming_y,slamming_deadrise_factor,hydro_damp_x,hydro_damp_y,hydro_damp_z,planing_target_lift_y,planing_existing_lift_y,planing_missing_lift_y,planing_applied_lift_y,planing_lift_lag,planing_lift_y,planing_pitch_damp_y,planing_pitch_damp_speed,planing_roll_damp_y,planing_roll_damp_speed,planing_trim_drag,planing_spray_drag,planing_vent_drag,planing_drag_z,control_surface_ventilation,control_surface_aeration,control_force_x,water_height,pos_y\n";
    for (int step = 0; step <= 2400; ++step) {
        const float t = static_cast<float>(step) * dt;
        water.SetTime(t);
        input.throttle = t < 3.0f ? 0.0f : 0.9f;
        input.trimTabs = t < 3.0f ? 0.0f : 0.18f * (1.0f - SmoothStep(0.75f, 1.20f, controller.GetLastDebugState().lengthFroude));

        simulator.Step(controller, input, dt, water);

        if (step % 60 == 0) {
            const HydroDebugState& debug = controller.GetLastDebugState();
            const RigidBodyState& state = simulator.GetState();
            const WaterSample waterAtBoat = water.Sample(state.position);
            float cpFromTransom = 0.0f;
            if (LengthSquared(debug.planingCenterOfPressureWorld) > 0.0001f &&
                LengthSquared(debug.planingCorrectionForce) > 1.0f) {
                const Vec3 cpLocal =
                    state.orientation.Conjugate().Rotate(debug.planingCenterOfPressureWorld - state.position);
                cpFromTransom = Saturate((cpLocal.z + hullLength * 0.5f) / hullLength);
            }
            std::cout << std::fixed << std::setprecision(3)
                      << t << ','
                      << debug.speed << ','
                      << debug.speedOverGround << ','
                      << debug.lengthFroude << ','
                      << debug.planingSpeed << ','
                      << debug.planingLengthFroude << ','
                      << debug.slipAngleDegrees << ','
                      << debug.trimDegrees << ','
                      << debug.trimTabDeployment << ','
                      << debug.effectivePlaningBeam << ','
                      << debug.transomVentilation << ','
                      << debug.submergedAeration << ','
                      << debug.planingAeration << ','
                      << debug.planingVentilation << ','
                      << debug.propellerAeration << ','
                      << debug.waveEncounterPitchDegrees << ','
                      << debug.waveEncounterRollDegrees << ','
                      << debug.waveEncounterPathSlope << ','
                      << debug.waveClimbSlope << ','
                      << cpFromTransom << ','
                      << debug.planingCenterOfPressureLag << ','
                      << debug.engineRpm << ','
                      << debug.engineLoadRatio << ','
                      << debug.engineLoadRpmDrop << ','
                      << debug.propellerAdvanceRatio << ','
                      << debug.propellerVentilation << ','
                      << debug.propellerCavitation << ','
                      << debug.propellerWashSpeed << ','
                      << debug.propellerWalkForce.x << ','
                      << debug.propellerDragForce.z << ','
                      << debug.trimTabForce.y << ','
                      << debug.trimTabForce.z << ','
                      << debug.trimTabAeration << ','
                      << debug.chineRailForce.x << ','
                      << debug.chineRailForce.y << ','
                      << debug.chineRailForce.z << ','
                      << debug.submergedArea << ','
                      << debug.waveResistanceForce.z << ','
                      << debug.waveSlopeResistanceForce.z << ','
                      << debug.followingSeaSurfForce.x << ','
                      << debug.followingSeaSurfForce.y << ','
                      << debug.followingSeaSurfForce.z << ','
                      << debug.bowImpactEngagement << ','
                      << debug.bowImpactForce.y << ','
                      << debug.bowImpactForce.z << ','
                      << debug.bowFlareImmersion << ','
                      << debug.bowFlareForce.y << ','
                      << debug.bowFlareForce.z << ','
                      << debug.bowSteeringEngagement << ','
                      << debug.bowSteeringForce.x << ','
                      << debug.bowSteeringForce.z << ','
                      << debug.squatForce.y << ','
                      << debug.aerodynamicForce.z << ','
                      << debug.lateralDragForce.x << ','
                      << debug.keelLateralForce.x << ','
                      << debug.keelLateralForce.z << ','
                      << debug.keelLateralAngleDegrees << ','
                      << debug.addedMassForce.y << ','
                      << debug.slammingForce.y << ','
                      << debug.slammingDeadriseFactor << ','
                      << debug.hydrodynamicDampingTorque.x << ','
                      << debug.hydrodynamicDampingTorque.y << ','
                      << debug.hydrodynamicDampingTorque.z << ','
                      << debug.planingTargetLiftUp << ','
                      << debug.planingExistingDynamicLiftUp << ','
                      << debug.planingMissingLiftUp << ','
                      << debug.planingAppliedLiftUp << ','
                      << debug.planingLiftLagRatio << ','
                      << debug.planingCorrectionForce.y << ','
                      << debug.planingPitchDampingForce.y << ','
                      << debug.planingPitchDampingSpeed << ','
                      << debug.planingRollDampingForce.y << ','
                      << debug.planingRollDampingSpeed << ','
                      << debug.planingTrimDragMagnitude << ','
                      << debug.planingSprayDragMagnitude << ','
                      << debug.planingVentilationDragMagnitude << ','
                      << debug.planingDragForce.z << ','
                      << debug.controlSurfaceVentilation << ','
                      << debug.controlSurfaceAeration << ','
                      << debug.controlSurfaceForce.x << ','
                      << waterAtBoat.height << ','
                      << state.position.y << '\n';
        }
    }

    return 0;
}
