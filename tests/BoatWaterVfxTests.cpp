#include "BoatPhysics/BoatWaterVfx.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>

#if defined(_MSC_VER) && defined(_DEBUG)
#include <crtdbg.h>
#endif

using namespace BoatPhysics;

namespace {

bool Near(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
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

BoatWaterVfxInput MakeInput(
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

bool HasEvent(const BoatWaterVfxSystem& vfx, BoatWaterEffectKind kind) {
    return std::any_of(
        vfx.GetEvents().begin(),
        vfx.GetEvents().end(),
        [&](const BoatWaterEffectEvent& event) {
            return event.kind == kind;
        });
}

std::size_t CountFoamKind(const BoatWaterVfxSystem& vfx, BoatWaterEffectKind kind) {
    return static_cast<std::size_t>(std::count_if(
        vfx.GetFoamPatches().begin(),
        vfx.GetFoamPatches().end(),
        [&](const BoatFoamPatch& patch) {
            return patch.kind == kind;
        }));
}

std::size_t CountSprayKind(const BoatWaterVfxSystem& vfx, BoatWaterEffectKind kind) {
    return static_cast<std::size_t>(std::count_if(
        vfx.GetSprayParticles().begin(),
        vfx.GetSprayParticles().end(),
        [&](const BoatSprayParticle& particle) {
            return particle.kind == kind;
        }));
}

void TestBudgetsAndDrops() {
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
    OpenWaterWaveSurface wakeWater;
    WakePulse wake;
    wake.origin = Vec3(0.0f, 0.0f, -3.0f);
    wake.direction = Vec3(0.0f, 0.0f, -1.0f);
    wake.amplitude = 0.08f;
    wakeWater.AddWakePulse(wake);

    BoatWaterVfxSystem vfx(profile);
    vfx.Update(MakeInput(body, MakeActiveWaterVfxDebug(), params, water, Vec3(0.0f, 8.0f, -18.0f), &wakeWater));

    assert(vfx.GetFoamPatches().size() <= profile.maxFoamPatches);
    assert(vfx.GetSprayParticles().size() <= profile.maxSprayParticles);
    assert(vfx.GetRipplePatches().size() <= profile.maxRipplePatches);
    assert(vfx.GetStats().commandCount <= profile.maxFrameCommands);
    assert(vfx.GetStats().budgetPressure <= 1.0f);
    assert(vfx.GetStats().droppedFrameCommands > 0 || vfx.GetStats().droppedFoamPatches > 0);
}

void TestLodGates() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    FlatWaterSurface water;
    const HydroDebugState debug = MakeActiveWaterVfxDebug();

    BoatWaterVfxSystem nearVfx;
    nearVfx.Update(MakeInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f)));
    assert(nearVfx.GetStats().lod == BoatWaterVfxLod::Near);
    assert(!nearVfx.GetFoamPatches().empty());
    assert(!nearVfx.GetSprayParticles().empty());

    BoatWaterVfxSystem midVfx;
    midVfx.Update(MakeInput(body, debug, params, water, Vec3(0.0f, 0.0f, -150.0f)));
    assert(midVfx.GetStats().lod == BoatWaterVfxLod::Mid);
    assert(!midVfx.GetLowLodWakeState().active);
    assert(midVfx.GetSprayParticles().empty());

    BoatWaterVfxSystem lowVfx;
    lowVfx.Update(MakeInput(body, debug, params, water, Vec3(0.0f, 0.0f, -300.0f)));
    assert(lowVfx.GetStats().lod == BoatWaterVfxLod::Low);
    assert(lowVfx.GetLowLodWakeState().active);
    assert(HasEvent(lowVfx, BoatWaterEffectKind::LowLodWake));
    assert(lowVfx.GetFoamPatches().empty());

    BoatWaterVfxSystem farVfx;
    farVfx.Update(MakeInput(body, debug, params, water, Vec3(0.0f, 0.0f, -450.0f)));
    assert(farVfx.GetStats().lod == BoatWaterVfxLod::Far);
    assert(farVfx.GetEvents().empty());
}

void TestFeatureToggles() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    params.propellerWashRadius = 0.7f;
    FlatWaterSurface water;
    const HydroDebugState debug = MakeActiveWaterVfxDebug();
    const Vec3 camera(0.0f, 7.0f, -18.0f);

    BoatWaterVfxSystem enabled;
    enabled.Update(MakeInput(body, debug, params, water, camera));
    assert(HasEvent(enabled, BoatWaterEffectKind::Bow));
    assert(HasEvent(enabled, BoatWaterEffectKind::Propeller));
    assert(!enabled.GetFoamSplats().empty());
    assert(!enabled.GetDisturbanceImpulses().empty());

    BoatWaterVfxProfile noBow;
    noBow.bow.enabled = false;
    BoatWaterVfxSystem bowDisabled(noBow);
    bowDisabled.Update(MakeInput(body, debug, params, water, camera));
    assert(!HasEvent(bowDisabled, BoatWaterEffectKind::Bow));
    assert(HasEvent(bowDisabled, BoatWaterEffectKind::Propeller));

    BoatWaterVfxProfile noProp;
    noProp.propeller.enabled = false;
    BoatWaterVfxSystem propDisabled(noProp);
    propDisabled.Update(MakeInput(body, debug, params, water, camera));
    assert(!HasEvent(propDisabled, BoatWaterEffectKind::Propeller));
    assert(HasEvent(propDisabled, BoatWaterEffectKind::Bow));

    BoatWaterVfxProfile noFoam;
    noFoam.dynamicFoam.enabled = false;
    BoatWaterVfxSystem foamDisabled(noFoam);
    foamDisabled.Update(MakeInput(body, debug, params, water, camera));
    assert(foamDisabled.GetFoamSplats().empty());

    BoatWaterVfxProfile noDisturbance;
    noDisturbance.dynamicDisturbance.enabled = false;
    BoatWaterVfxSystem disturbanceDisabled(noDisturbance);
    disturbanceDisabled.Update(MakeInput(body, debug, params, water, camera));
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
    rippleDisabled.Update(MakeInput(body, debug, params, water, camera, &wakeWater));
    assert(rippleDisabled.GetRipplePatches().empty());
    assert(!HasEvent(rippleDisabled, BoatWaterEffectKind::WakeRipple));
}

void TestEntryExitEventsAreOneShot() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    HydroDebugState debug;
    debug.speedThroughWater = 4.0f;
    debug.horizontalThroughWaterVelocity = Vec3(0.0f, 0.0f, 4.0f);
    FlatWaterSurface water;
    BoatWaterVfxSystem vfx;
    const Vec3 camera(0.0f, 6.0f, -16.0f);

    water.height = -2.0f;
    vfx.Update(MakeInput(body, debug, params, water, camera));
    assert(!HasEvent(vfx, BoatWaterEffectKind::Entry));

    water.height = 0.20f;
    vfx.Update(MakeInput(body, debug, params, water, camera));
    assert(HasEvent(vfx, BoatWaterEffectKind::Entry));

    vfx.Update(MakeInput(body, debug, params, water, camera));
    assert(!HasEvent(vfx, BoatWaterEffectKind::Entry));
    assert(!HasEvent(vfx, BoatWaterEffectKind::Exit));

    water.height = -2.0f;
    vfx.Update(MakeInput(body, debug, params, water, camera));
    assert(HasEvent(vfx, BoatWaterEffectKind::Exit));
}

void TestPropWashAndWakeRipple() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    params.propellerWashRadius = 0.7f;
    FlatWaterSurface flatWater;
    HydroDebugState clear = MakeActiveWaterVfxDebug();
    clear.bowImpactEngagement = 0.0f;
    clear.bowImpactForce = Vec3::Zero();

    BoatWaterVfxSystem clearVfx;
    clearVfx.Update(MakeInput(body, clear, params, flatWater, Vec3(0.0f, 7.0f, -18.0f)));
    assert(HasEvent(clearVfx, BoatWaterEffectKind::Propeller));
    assert(!clearVfx.GetFoamPatches().empty());

    HydroDebugState ventilated = clear;
    ventilated.propellerVentilation = 0.88f;
    BoatWaterVfxSystem ventilatedVfx;
    ventilatedVfx.Update(MakeInput(body, ventilated, params, flatWater, Vec3(0.0f, 7.0f, -18.0f)));
    assert(ventilatedVfx.GetSprayParticles().size() >= clearVfx.GetSprayParticles().size());

    OpenWaterWaveSurface water;
    WakePulse wake;
    wake.origin = Vec3(0.0f, 0.0f, -3.2f);
    wake.direction = Vec3(0.0f, 0.0f, -1.0f);
    wake.amplitude = 0.08f;
    wake.halfWidth = 1.5f;
    wake.lifetime = 8.0f;
    water.AddWakePulse(wake);

    BoatWaterVfxSystem rippleVfx;
    rippleVfx.Update(MakeInput(body, MakeActiveWaterVfxDebug(), params, water, Vec3(0.0f, 7.0f, -18.0f), &water));
    assert(!rippleVfx.GetRipplePatches().empty());
    assert(HasEvent(rippleVfx, BoatWaterEffectKind::WakeRipple));
    assert(!rippleVfx.GetDisturbanceImpulses().empty());
}

void TestExternalSprayBudgetAgingAndClassification() {
    BoatWaterVfxProfile profile;
    profile.maxSprayParticles = 1;
    BoatWaterVfxSystem vfx(profile);

    BoatSprayParticle crest;
    crest.position = Vec3(1.0f, 0.6f, 2.0f);
    crest.velocity = Vec3(0.4f, 1.2f, -0.2f);
    crest.lifetime = 0.05f;
    crest.radius = 0.24f;
    crest.intensity = 0.85f;
    crest.kind = BoatWaterEffectKind::WaveCrest;

    vfx.EmitExternalSpray(crest);
    vfx.EmitExternalSpray(crest);
    assert(vfx.GetSprayParticles().size() == 1);
    assert(vfx.GetSprayParticles().front().kind == BoatWaterEffectKind::WaveCrest);
    assert(vfx.GetStats().droppedSprayParticles == 1);
    assert(vfx.GetStats().activeSprayParticleCount == 1);

    RigidBodyState body;
    BoatHydroParams params;
    HydroDebugState debug;
    FlatWaterSurface water;
    BoatWaterVfxInput input = MakeInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f));
    input.fixedDt = 0.10f;
    input.visible = false;
    vfx.Update(input);
    assert(vfx.GetSprayParticles().empty());
}

void TestDebugImpactBurstEmitsChineAndEntrySpray() {
    BoatWaterVfxProfile profile;
    profile.maxSprayParticles = 256;
    profile.maxFrameCommands = 128;
    BoatWaterVfxSystem vfx(profile);

    RigidBodyState body;
    body.mass = 1200.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 28.0f);

    BoatHydroParams params;
    params.waterlineLength = 6.5f;
    params.beam = 2.3f;

    HydroDebugState debug;
    debug.speed = 28.0f;
    debug.speedThroughWater = 28.0f;
    debug.speedOverGround = 28.0f;
    debug.lengthFroude = 1.1f;
    debug.planingLengthFroude = 1.1f;
    debug.horizontalThroughWaterVelocity = Vec3(0.0f, 0.0f, 28.0f);
    debug.submergedArea = 0.2f;
    debug.submergedCentroidWorld = Vec3(0.0f, 0.0f, 0.0f);

    FlatWaterSurface water;
    vfx.TriggerDebugImpactBurst(0.95f, 0.35f);
    vfx.Update(MakeInput(body, debug, params, water, Vec3(0.0f, 7.0f, -18.0f)));

    assert(vfx.GetStats().forcedImpactBurstActive);
    assert(vfx.GetStats().portImpactBurstEnergy > 0.5f);
    assert(vfx.GetStats().starboardImpactBurstEnergy > 0.5f);
    assert(CountSprayKind(vfx, BoatWaterEffectKind::Chine) > 0);
    assert(CountSprayKind(vfx, BoatWaterEffectKind::Entry) > 0);
    assert(vfx.GetStats().activeChineSprayParticleCount == CountSprayKind(vfx, BoatWaterEffectKind::Chine));
    assert(vfx.GetStats().activeEntrySprayParticleCount == CountSprayKind(vfx, BoatWaterEffectKind::Entry));
}

void TestWakeMorphologyRespondsToHullFormAndPlaning() {
    RigidBodyState body;
    body.mass = 1200.0f;
    FlatWaterSurface water;
    const Vec3 camera(0.0f, 7.0f, -18.0f);

    BoatHydroParams speedboatParams;
    speedboatParams.beam = 2.2f;
    speedboatParams.waterlineLength = 6.0f;
    speedboatParams.deadriseDegrees = 22.0f;
    HydroDebugState speedboat = MakeActiveWaterVfxDebug();
    speedboat.planingLengthFroude = 1.4f;
    speedboat.lengthFroude = 1.4f;
    speedboat.planingAreaRatio = 0.22f;
    speedboat.chineRailEngagement = 0.78f;

    BoatWaterVfxInput speedboatInput =
        MakeInput(body, speedboat, speedboatParams, water, camera);
    speedboatInput.hullLength = 6.4f;
    speedboatInput.beam = 2.2f;
    BoatWaterVfxSystem speedboatVfx;
    speedboatVfx.Update(speedboatInput);

    assert(CountFoamKind(speedboatVfx, BoatWaterEffectKind::Chine) > 0);
    assert(CountFoamKind(speedboatVfx, BoatWaterEffectKind::WakeArm) > 0);
    assert(!speedboatVfx.GetSprayParticles().empty());

    BoatHydroParams cruiserParams;
    cruiserParams.beam = 4.2f;
    cruiserParams.waterlineLength = 11.0f;
    cruiserParams.deadriseDegrees = 10.0f;
    HydroDebugState cruiser = MakeActiveWaterVfxDebug();
    cruiser.speed = 9.5f;
    cruiser.speedThroughWater = 9.5f;
    cruiser.horizontalThroughWaterVelocity = Vec3(0.0f, 0.0f, 9.5f);
    cruiser.planingLengthFroude = 0.58f;
    cruiser.lengthFroude = 0.58f;
    cruiser.planingAreaRatio = 0.0f;
    cruiser.chineRailEngagement = 0.05f;
    cruiser.slipAngleDegrees = 1.0f;

    BoatWaterVfxInput cruiserInput =
        MakeInput(body, cruiser, cruiserParams, water, camera);
    cruiserInput.hullLength = 11.0f;
    cruiserInput.beam = 4.2f;
    BoatWaterVfxSystem cruiserVfx;
    cruiserVfx.Update(cruiserInput);

    assert(CountFoamKind(cruiserVfx, BoatWaterEffectKind::SternWave) > 0);
    assert(CountFoamKind(cruiserVfx, BoatWaterEffectKind::Chine) == 0);
    assert(cruiserVfx.GetSprayParticles().size() < speedboatVfx.GetSprayParticles().size());
}

BoatWaterVfxProfile RunningContactProfile() {
    BoatWaterVfxProfile profile;
    profile.bow.enabled = false;
    profile.propeller.enabled = false;
    profile.entry.enabled = false;
    profile.exit.enabled = false;
    profile.ripple.enabled = false;
    return profile;
}

void TestDryHighSpeedHullDoesNotCreateContactWhitewater() {
    RigidBodyState body;
    body.mass = 1200.0f;
    body.position.y = 5.0f;
    BoatHydroParams params;
    FlatWaterSurface water;
    HydroDebugState debug = MakeActiveWaterVfxDebug();
    debug.speed = debug.speedThroughWater = 32.0f;
    debug.propellerSubmersion = 0.0f;
    const Vec3 camera = body.position + Vec3(0.0f, 6.0f, -16.0f);

    // Explicit visual contact is authoritative even when the previous physics
    // tick still reports wetted area/impact forces.
    BoatWaterVfxInput input = MakeInput(body, debug, params, water, camera);
    input.hullContact.valid = true;
    BoatWaterVfxSystem vfx;
    vfx.Update(input);
    assert(vfx.GetFoamPatches().empty());
    assert(vfx.GetSprayParticles().empty());
    assert(vfx.GetFoamSplats().empty());
    assert(vfx.GetDisturbanceImpulses().empty());
    assert(vfx.GetRipplePatches().empty());

    input.cameraPosition = body.position + Vec3(0.0f, 0.0f, -300.0f);
    vfx.Update(input);
    assert(!vfx.GetLowLodWakeState().active);

    // Legacy callers also stop continuous running emission when completely dry.
    input.hullContact.valid = false;
    input.cameraPosition = camera;
    debug.submergedArea = 0.0f;
    BoatWaterVfxSystem legacy;
    legacy.Update(input);
    assert(legacy.GetFoamPatches().empty());
    assert(legacy.GetSprayParticles().empty());
}

void TestChineEmissionFollowsOnlyTheWetRoot() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    FlatWaterSurface water;
    HydroDebugState debug = MakeActiveWaterVfxDebug();
    debug.planingLengthFroude = 1.4f;
    BoatWaterVfxInput input = MakeInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f));
    input.hullContact.valid = true;
    input.hullContact.total = 1.0f;
    input.hullContact.port = 1.0f;
    input.hullContact.portRootWorld = Vec3(-0.75f, 0.0f, -2.0f);
    // Starboard, forebody, and stern are dry. Their unused roots must not emit.
    BoatWaterVfxSystem vfx(RunningContactProfile());
    vfx.Update(input);
    assert(!vfx.GetFoamPatches().empty());
    assert(!vfx.GetSprayParticles().empty());
    for (const BoatFoamPatch& patch : vfx.GetFoamPatches()) {
        assert(patch.kind == BoatWaterEffectKind::Chine);
        const Vec3 relative = patch.position - input.hullContact.portRootWorld;
        assert(relative.x <= 0.01f);
        // Even the longitudinal footprint begins behind the contact root.
        assert(relative.z + patch.radius * patch.stretch <= 0.01f);
    }
    for (const BoatSprayParticle& particle : vfx.GetSprayParticles()) {
        assert(Near(particle.position.x, input.hullContact.portRootWorld.x, 1.0e-5f));
        assert(Near(particle.position.z, input.hullContact.portRootWorld.z, 1.0e-5f));
    }

    // Moving the mesh contact independently of the body center must move every
    // source by the same amount, without consulting an old fixed hull offset.
    const Vec3 rootShift(11.0f, 0.0f, -7.0f);
    input.hullContact.portRootWorld += rootShift;
    BoatWaterVfxSystem shifted(RunningContactProfile());
    shifted.Update(input);
    assert(shifted.GetFoamPatches().size() == vfx.GetFoamPatches().size());
    assert(shifted.GetSprayParticles().size() == vfx.GetSprayParticles().size());
    for (std::size_t i = 0; i < vfx.GetFoamPatches().size(); ++i) {
        const Vec3 delta = shifted.GetFoamPatches()[i].position - vfx.GetFoamPatches()[i].position;
        assert(Length(delta - rootShift) < 1.0e-4f);
    }
}

void TestDepositedFoamPersistsAndFollowsWaterAfterJump() {
    RigidBodyState body;
    body.mass = 1200.0f;
    BoatHydroParams params;
    FlatWaterSurface water;
    HydroDebugState debug = MakeActiveWaterVfxDebug();
    debug.planingLengthFroude = 1.4f;
    BoatWaterVfxInput input = MakeInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f));
    input.hullContact.valid = true;
    input.hullContact.total = input.hullContact.aft = 1.0f;
    input.hullContact.port = input.hullContact.starboard = 1.0f;
    input.hullContact.sternPositionWorld = Vec3(0.0f, 0.0f, -3.1f);
    input.hullContact.portRootWorld = Vec3(-0.8f, 0.0f, -1.7f);
    input.hullContact.starboardRootWorld = Vec3(0.8f, 0.0f, -1.7f);
    BoatWaterVfxSystem vfx(RunningContactProfile());
    vfx.Update(input);
    assert(!vfx.GetFoamPatches().empty());
    const BoatFoamPatch deposited = vfx.GetFoamPatches().front();
    const std::size_t depositedCount = vfx.GetFoamPatches().size();

    body.position += Vec3(50.0f, 6.0f, 80.0f);
    input.hullContact = BoatWaterVfxHullContact{};
    input.hullContact.valid = true;
    input.fixedDt = 0.1f;
    input.cameraPosition = body.position + Vec3(0.0f, 6.0f, -16.0f);
    water.velocity = Vec3(1.7f, 0.0f, 0.4f);
    vfx.Update(input);
    assert(vfx.GetStats().emittedFoamPatches == 0);
    assert(vfx.GetFoamPatches().size() == depositedCount);
    const BoatFoamPatch& aged = vfx.GetFoamPatches().front();
    assert(Near(aged.age, deposited.age + input.fixedDt, 1.0e-5f));
    assert(Length(aged.position - deposited.position) < 0.3f);
    assert(Length(aged.velocity - water.velocity) < Length(deposited.velocity - water.velocity));
    assert(aged.radius > deposited.radius && aged.radius <= deposited.radius + 0.24f);
    assert(aged.intensity < deposited.intensity);
    assert(Near(aged.position.y, water.height + 0.025f, 1.0e-5f));

    for (int i = 0; i < 80; ++i) {
        vfx.Update(input);
    }
    assert(vfx.GetFoamPatches().empty());
}

void TestImpactSprayIsConsistentAcrossMovingReferenceFrames() {
    BoatWaterVfxProfile profile = RunningContactProfile();
    profile.dynamicFoam.enabled = false;
    profile.entry.enabled = true;
    RigidBodyState body;
    body.mass = 1200.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 28.0f);
    BoatHydroParams params;
    FlatWaterSurface water;
    water.velocity = Vec3(0.7f, 0.0f, -0.2f);
    HydroDebugState debug = MakeActiveWaterVfxDebug();
    debug.speed = debug.speedThroughWater = 28.0f;
    debug.horizontalThroughWaterVelocity = Vec3(0.0f, 0.0f, 28.0f);
    debug.airReferenceVelocity = Vec3(1.0f, 0.0f, 2.0f);
    BoatWaterVfxInput input = MakeInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f));
    input.hullContact.valid = true;
    input.hullContact.total = input.hullContact.aft = 1.0f;
    input.hullContact.port = input.hullContact.starboard = 1.0f;
    input.hullContact.portRootWorld = Vec3(-0.8f, 0.0f, -1.7f);
    input.hullContact.starboardRootWorld = Vec3(0.8f, 0.0f, -1.7f);

    const Vec3 frameVelocity(5.0f, 0.0f, -3.0f);
    RigidBodyState movingBody = body;
    movingBody.linearVelocity += frameVelocity;
    FlatWaterSurface movingWater = water;
    movingWater.velocity += frameVelocity;
    HydroDebugState movingDebug = debug;
    movingDebug.airReferenceVelocity += frameVelocity;
    movingDebug.waterReferenceVelocity += frameVelocity;
    movingDebug.speedOverGround = Length(movingBody.linearVelocity);
    BoatWaterVfxInput movingInput = input;
    movingInput.body = &movingBody;
    movingInput.water = &movingWater;
    movingInput.hydro = &movingDebug;

    BoatWaterVfxSystem base(profile);
    BoatWaterVfxSystem moving(profile);
    base.TriggerDebugImpactBurst(0.95f, 0.35f);
    moving.TriggerDebugImpactBurst(0.95f, 0.35f);
    base.Update(input);
    moving.Update(movingInput);
    assert(!base.GetSprayParticles().empty());
    assert(base.GetSprayParticles().size() == moving.GetSprayParticles().size());
    for (std::size_t i = 0; i < base.GetSprayParticles().size(); ++i) {
        const BoatSprayParticle& a = base.GetSprayParticles()[i];
        const BoatSprayParticle& b = moving.GetSprayParticles()[i];
        assert(a.kind == b.kind);
        assert(Length((b.velocity - a.velocity) - frameVelocity) < 1.0e-4f);
        assert(Length(b.position - a.position) < 1.0e-4f);
    }

    input.visible = movingInput.visible = false;
    input.fixedDt = movingInput.fixedDt = 0.05f;
    base.Update(input);
    moving.Update(movingInput);
    for (std::size_t i = 0; i < base.GetSprayParticles().size(); ++i) {
        const BoatSprayParticle& a = base.GetSprayParticles()[i];
        const BoatSprayParticle& b = moving.GetSprayParticles()[i];
        assert(Length((b.velocity - a.velocity) - frameVelocity) < 1.0e-4f);
        assert(Length((b.position - a.position) - frameVelocity * input.fixedDt) < 1.0e-4f);
    }
}

void TestGridOwnedFoamCadencePreservesFreshAndAgedContact() {
    BoatWaterVfxProfile profile = RunningContactProfile();
    profile.maxFoamPatches = 192;
    profile.gridOwnsWakeFoam = true;
    profile.runningFoamEmissionHz = 30.0f;
    profile.dynamicFoam.scale = 0.22f;
    RigidBodyState body;
    body.mass = 1200.0f;
    body.linearVelocity = Vec3(0.0f, 0.0f, 28.0f);
    BoatHydroParams params;
    FlatWaterSurface water;
    HydroDebugState debug = MakeActiveWaterVfxDebug();
    debug.speed = debug.speedThroughWater = 28.0f;
    debug.horizontalThroughWaterVelocity = body.linearVelocity;
    debug.planingLengthFroude = 1.4f;
    debug.slipAngleDegrees = 0.0f;
    debug.chineRailEngagement = 0.0f;
    debug.slammingForce = Vec3::Zero();
    BoatWaterVfxInput input = MakeInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f));
    input.hullContact.valid = true;
    input.hullContact.total = input.hullContact.aft = 1.0f;
    input.hullContact.port = input.hullContact.starboard = 1.0f;
    input.hullContact.sternPositionWorld = Vec3(0.0f, 0.0f, -3.1f);
    input.hullContact.portRootWorld = Vec3(-0.8f, 0.0f, -1.7f);
    input.hullContact.starboardRootWorld = Vec3(0.8f, 0.0f, -1.7f);

    std::size_t birthsAt120 = 0;
    std::size_t birthsAt60 = 0;
    BoatWaterVfxSystem fine(profile);
    input.fixedDt = 1.0f / 120.0f;
    for (int i = 0; i < 120; ++i) {
        fine.Update(input);
        birthsAt120 += fine.GetStats().emittedFoamPatches;
        assert(fine.GetStats().droppedFoamPatches == 0);
    }
    BoatWaterVfxSystem coarse(profile);
    input.fixedDt = 1.0f / 60.0f;
    for (int i = 0; i < 60; ++i) {
        coarse.Update(input);
        birthsAt60 += coarse.GetStats().emittedFoamPatches;
    }
    assert(birthsAt120 == birthsAt60);
    assert(birthsAt120 > 60 && birthsAt120 < profile.maxFoamPatches);
    assert(CountFoamKind(fine, BoatWaterEffectKind::RunningSurface) == 0);
    assert(CountFoamKind(fine, BoatWaterEffectKind::WakeArm) == 0);
    assert(CountFoamKind(fine, BoatWaterEffectKind::SternWave) == 0);
    assert(std::any_of(fine.GetFoamSplats().begin(), fine.GetFoamSplats().end(),
        [](const BoatWaterFoamSplat& splat) { return splat.kind == BoatWaterEffectKind::WakeArm; }));

    input.fixedDt = 1.0f / 120.0f;
    for (int i = 0; i < 240; ++i) {
        fine.Update(input);
        assert(fine.GetStats().droppedFoamPatches == 0);
    }
    float oldest = 0.0f;
    float youngest = 100.0f;
    for (const BoatFoamPatch& patch : fine.GetFoamPatches()) {
        oldest = std::max(oldest, patch.age);
        youngest = std::min(youngest, patch.age);
    }
    // The pool contains both developed foam and a current contact source;
    // it no longer fills in 0.1 s then drops every new source until expiry.
    assert(oldest > 1.0f);
    assert(youngest < 1.0f / profile.runningFoamEmissionHz);
}

void TestContactEventsDoNotWaitForRunningFoamCadence() {
    BoatWaterVfxProfile profile = RunningContactProfile();
    profile.gridOwnsWakeFoam = true;
    profile.runningFoamEmissionHz = 30.0f;
    profile.entry.enabled = true;
    RigidBodyState body;
    BoatHydroParams params;
    HydroDebugState debug;
    FlatWaterSurface water;
    BoatWaterVfxInput input = MakeInput(body, debug, params, water, Vec3(0.0f, 6.0f, -16.0f));
    input.fixedDt = 1.0f / 120.0f;
    input.hullContact.valid = true;
    BoatWaterVfxSystem vfx(profile);
    vfx.Update(input);
    input.hullContact.total = input.hullContact.port = 1.0f;
    input.hullContact.portRootWorld = Vec3(-0.8f, 0.0f, -1.7f);
    vfx.Update(input);
    assert(HasEvent(vfx, BoatWaterEffectKind::Entry));
    assert(CountFoamKind(vfx, BoatWaterEffectKind::Entry) > 0);
}

void TestDeterminism() {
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
        BoatWaterVfxInput input = MakeInput(body, debug, params, water, camera);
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

} // namespace

int main() {
#if defined(_MSC_VER) && defined(_DEBUG)
    _CrtSetReportMode(_CRT_ERROR, _CRTDBG_MODE_FILE);
    _CrtSetReportFile(_CRT_ERROR, _CRTDBG_FILE_STDERR);
    _CrtSetReportMode(_CRT_ASSERT, _CRTDBG_MODE_FILE);
    _CrtSetReportFile(_CRT_ASSERT, _CRTDBG_FILE_STDERR);
#endif

    TestBudgetsAndDrops();
    TestLodGates();
    TestFeatureToggles();
    TestEntryExitEventsAreOneShot();
    TestPropWashAndWakeRipple();
    TestExternalSprayBudgetAgingAndClassification();
    TestDebugImpactBurstEmitsChineAndEntrySpray();
    TestWakeMorphologyRespondsToHullFormAndPlaning();
    TestDryHighSpeedHullDoesNotCreateContactWhitewater();
    TestChineEmissionFollowsOnlyTheWetRoot();
    TestDepositedFoamPersistsAndFollowsWaterAfterJump();
    TestImpactSprayIsConsistentAcrossMovingReferenceFrames();
    TestGridOwnedFoamCadencePreservesFreshAndAgedContact();
    TestContactEventsDoNotWaitForRunningFoamCadence();
    TestDeterminism();

    std::cout << "BoatWaterVfx tests passed\n";
    return 0;
}
