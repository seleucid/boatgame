#include "BoatPhysics/BoatPresets.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

using namespace BoatPhysics;

namespace {

float BankDegrees(const RigidBodyState& state) {
    const Vec3 right = NormalizeOr(state.orientation.Rotate(Vec3::Right()), Vec3::Right());
    return Degrees(std::asin(Clamp(Dot(right, Vec3::Up()), -1.0f, 1.0f)));
}

} // namespace

int main() {
    const ReferenceSpeedboatPreset preset = MakeReferenceSpeedboatPreset();

    BoatHydroController controller(preset.hydroParams);
    controller.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));

    SimpleBoatSimulator simulator(preset.simulatorConfig);
    simulator.Reset(preset.initialState);

    FlatWaterSurface water;
    BoatInput input;
    const float dt = 1.0f / 120.0f;
    const float hullLength = std::max(preset.hullDimensions.length, 0.01f);

    std::cout << "time,speed_mps,froude,steering,slip_angle_deg,bank_deg,yaw_rate,trim_tabs,wetted_beam_m,transom_ventilation,wave_path_slope,wave_climb_slope,planing_cp_from_transom,engine_rpm,engine_load_ratio,engine_rpm_drop,advance_ratio,prop_ventilation,prop_cavitation,prop_wash_mps,prop_walk_x,prop_drag_z,trim_tab_y,trim_tab_z,trim_tab_aeration,chine_rail_x,chine_rail_y,chine_rail_z,wave_drag_z,wave_slope_drag_z,squat_y,aero_x,aero_z,planing_drag_z,lateral_drag_x,keel_lateral_x,keel_lateral_z,keel_lateral_angle_deg,added_mass_y,hydro_damp_y,bank_torque_z,planing_roll_damp_y,planing_roll_damp_speed,control_surface_ventilation,control_surface_aeration,control_force_x,control_force_z,thrust_z,pos_x,pos_z\n";
    for (int step = 0; step <= 1920; ++step) {
        const float t = static_cast<float>(step) * dt;
        input.throttle = t < 3.0f ? 0.0f : 1.0f;
        input.trim = 0.12f;
        input.steering = t < 9.0f ? 0.0f : 0.65f;

        simulator.Step(controller, input, dt, water);

        if (step % 60 == 0) {
            const HydroDebugState& debug = controller.GetLastDebugState();
            const RigidBodyState& state = simulator.GetState();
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
                      << debug.lengthFroude << ','
                      << input.steering << ','
                      << debug.slipAngleDegrees << ','
                      << BankDegrees(state) << ','
                      << state.angularVelocity.y << ','
                      << debug.trimTabDeployment << ','
                      << debug.effectivePlaningBeam << ','
                      << debug.transomVentilation << ','
                      << debug.waveEncounterPathSlope << ','
                      << debug.waveClimbSlope << ','
                      << cpFromTransom << ','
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
                      << debug.waveResistanceForce.z << ','
                      << debug.waveSlopeResistanceForce.z << ','
                      << debug.squatForce.y << ','
                      << debug.aerodynamicForce.x << ','
                      << debug.aerodynamicForce.z << ','
                      << debug.planingDragForce.z << ','
                      << debug.lateralDragForce.x << ','
                      << debug.keelLateralForce.x << ','
                      << debug.keelLateralForce.z << ','
                      << debug.keelLateralAngleDegrees << ','
                      << debug.addedMassForce.y << ','
                      << debug.hydrodynamicDampingTorque.y << ','
                      << debug.turnBankingTorque.z << ','
                      << debug.planingRollDampingForce.y << ','
                      << debug.planingRollDampingSpeed << ','
                      << debug.controlSurfaceVentilation << ','
                      << debug.controlSurfaceAeration << ','
                      << debug.controlSurfaceForce.x << ','
                      << debug.controlSurfaceForce.z << ','
                      << debug.thrustForce.z << ','
                      << state.position.x << ','
                      << state.position.z << '\n';
        }
    }

    return 0;
}
