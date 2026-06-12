#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/BoatHullFactory.h"
#include "BoatPhysics/BoatWaterVfx.h"
#include "BoatPhysics/CustomOcean.h"
#include "BoatPhysics/SimpleBoatSimulator.h"
#include "BoatPhysics/WaterVisualShading.h"

#include <cassert>
#include <cmath>
#include <iostream>

using namespace BoatPhysics;

namespace {

bool NearlyEqual(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

void TestPresetsAreFiniteAndDeterministic() {
    for (CustomOceanPreset preset : {
             CustomOceanPreset::Calm,
             CustomOceanPreset::MiamiModerate,
             CustomOceanPreset::Rough,
             CustomOceanPreset::DeepOcean}) {
        CustomOceanSurface a(MakeCustomOceanProfile(preset));
        CustomOceanSurface b(MakeCustomOceanProfile(preset));
        a.SetTime(12.5f);
        b.SetTime(12.5f);

        for (int i = 0; i < 32; ++i) {
            const Vec3 point(
                -40.0f + static_cast<float>(i) * 2.7f,
                0.0f,
                18.0f + static_cast<float>(i % 7) * 5.3f);
            const WaterSample sa = a.Sample(point);
            const WaterSample sb = b.Sample(point);

            assert(std::isfinite(sa.height));
            assert(IsFinite(sa.normal));
            assert(IsFinite(sa.velocity));
            assert(NearlyEqual(sa.height, sb.height, 1.0e-5f));
            assert(NearlyEqual(sa.normal.x, sb.normal.x, 1.0e-5f));
            assert(NearlyEqual(sa.normal.y, sb.normal.y, 1.0e-5f));
            assert(NearlyEqual(sa.normal.z, sb.normal.z, 1.0e-5f));
            assert(sa.aeration >= 0.0f && sa.aeration <= 1.0f);
        }
    }
}

void TestWakeBufferSplatDecayAndClamp() {
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate);
    profile.wakeResolution = 64;
    profile.wakeDomainMeters = 64.0f;

    CustomOceanWakeBuffer wake;
    wake.Configure(profile.wakeResolution, profile.wakeDomainMeters);
    wake.Reset();

    CustomOceanWakeSplat splat;
    splat.position = Vec3::Zero();
    splat.direction = Vec3::Forward();
    splat.radius = 3.0f;
    splat.stretch = 2.0f;
    splat.displacement = 0.25f;
    splat.foam = 0.75f;
    splat.flatten = 0.50f;
    splat.turbulence = 0.35f;
    wake.AddSplat(splat);

    const CustomOceanWakeSample center = wake.Sample(Vec3::Zero());
    assert(center.displacement > 0.02f);
    assert(center.foam > 0.10f);
    assert(center.flatten > 0.05f);
    assert(center.turbulence > 0.05f);

    wake.Advance(1.0f, profile);
    const CustomOceanWakeSample decayed = wake.Sample(Vec3::Zero());
    assert(std::abs(decayed.displacement) < std::abs(center.displacement));
    assert(decayed.foam < center.foam);
    assert(decayed.flatten < center.flatten);
    assert(decayed.turbulence < center.turbulence);
    assert(decayed.foam >= 0.0f && decayed.foam <= 1.0f);
    assert(decayed.flatten >= 0.0f && decayed.flatten <= 1.0f);
}

void TestWakeRecenterPreservesNearbyState() {
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate);
    profile.wakeResolution = 64;
    profile.wakeDomainMeters = 64.0f;

    CustomOceanWakeBuffer wake;
    wake.Configure(profile.wakeResolution, profile.wakeDomainMeters);
    wake.Reset();

    CustomOceanWakeSplat splat;
    splat.position = Vec3(2.0f, 0.0f, 0.0f);
    splat.radius = 3.0f;
    splat.foam = 0.80f;
    splat.flatten = 0.40f;
    wake.AddSplat(splat);
    const float before = wake.Sample(splat.position).foam;

    wake.Recenter(Vec3(2.0f, 0.0f, 0.0f));
    const float after = wake.Sample(splat.position).foam;
    assert(after > before * 0.60f);
}

void TestWakeHullMaskIsCurrentFrameFootprint() {
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate);
    profile.wakeResolution = 64;
    profile.wakeDomainMeters = 64.0f;

    CustomOceanWakeBuffer wake;
    wake.Configure(profile.wakeResolution, profile.wakeDomainMeters);
    wake.Reset();

    wake.AddHullMask(Vec3::Zero(), Vec3::Forward(), 8.0f, 2.4f);
    const CustomOceanWakeSample center = wake.Sample(Vec3::Zero());
    const CustomOceanWakeSample outside = wake.Sample(Vec3(3.0f, 0.0f, 0.0f));
    assert(center.hullMask > 0.50f);
    assert(outside.hullMask < 0.10f);

    CustomOceanWakeSplat turbulence;
    turbulence.position = Vec3::Zero();
    turbulence.radius = 2.5f;
    turbulence.turbulence = 1.0f;
    wake.AddSplat(turbulence);
    const CustomOceanWakeSample mixed = wake.Sample(Vec3::Zero());
    assert(mixed.turbulence > 0.30f);
    assert(mixed.hullMask > 0.50f);

    wake.Advance(1.0f / 60.0f, profile);
    assert(wake.Sample(Vec3::Zero()).hullMask < 0.01f);
}

void TestSurfaceUsesWakeFlattenAndFoam() {
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate);
    profile.wakeResolution = 64;
    profile.wakeDomainMeters = 64.0f;
    CustomOceanSurface ocean(profile);
    ocean.SetTime(8.0f);

    const Vec3 point(7.0f, 0.0f, 12.0f);
    const WaterSample before = ocean.Sample(point);

    CustomOceanWakeSplat splat;
    splat.position = point;
    splat.direction = Vec3::Forward();
    splat.radius = 5.0f;
    splat.stretch = 1.8f;
    splat.displacement = 0.18f;
    splat.foam = 0.85f;
    splat.flatten = 0.90f;
    splat.turbulence = 0.45f;
    ocean.WakeBuffer().AddSplat(splat);

    const WaterSample after = ocean.Sample(point);
    assert(after.height > before.height - 1.0f);
    assert(after.aeration > before.aeration);
    assert(after.aeration <= 1.0f);
}

void TestBoatPhysicsAcceptsCustomOceanSurface() {
    BoatPreset preset = MakeOffshore47DeepVPreset();
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::Calm);
    CustomOceanSurface ocean(profile);
    SimpleBoatSimulator simulator(preset.simulatorConfig);
    BoatHydroController hydro;
    hydro.SetParams(preset.hydroParams);
    hydro.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));

    RigidBodyState initial = preset.initialState;
    initial.position.y = ocean.Sample(initial.position).height + 0.75f;
    initial.linearVelocity = Vec3(0.0f, 0.0f, 6.0f);
    simulator.Reset(initial);

    BoatInput input;
    input.throttle = 0.35f;
    for (int i = 0; i < 30; ++i) {
        ocean.AdvanceTime(1.0f / 120.0f);
        simulator.Step(hydro, input, 1.0f / 120.0f, ocean);
    }

    const RigidBodyState state = simulator.GetState();
    assert(IsFinite(state.position));
    assert(IsFinite(state.linearVelocity));
}

void TestSimpleSimulatorPreservesAirbornePitchRate() {
    BoatHydroParams params;
    params.maxThrust = 0.0f;
    params.aerodynamicMaxToWeight = 0.0f;
    params.hydrodynamicPitchDampingCoefficient = 0.0f;
    params.hydrodynamicYawDampingCoefficient = 0.0f;
    params.hydrodynamicRollDampingCoefficient = 0.0f;

    BoatHydroController hydro(params);
    hydro.SetHullMesh(HullMesh{});

    SimpleBoatSimulatorConfig config;
    config.mass = 1000.0f;
    config.inertiaLocal = Vec3(1000.0f, 1000.0f, 1000.0f);
    config.centerOfMassLocal = Vec3::Zero();
    config.angularDamping = 1.25f;
    config.includeGravity = false;

    SimpleBoatSimulator simulator(config);
    RigidBodyState initial;
    initial.mass = config.mass;
    initial.centerOfMassLocal = config.centerOfMassLocal;
    initial.position = Vec3(0.0f, 8.0f, 0.0f);
    initial.angularVelocity = Vec3(0.52f, 0.0f, 0.0f);
    simulator.Reset(initial);

    FlatWaterSurface water;
    water.height = 0.0f;
    for (int i = 0; i < 60; ++i) {
        simulator.Step(hydro, BoatInput{}, 1.0f / 60.0f, water);
    }

    const RigidBodyState state = simulator.GetState();
    assert(NearlyEqual(state.angularVelocity.x, initial.angularVelocity.x, 1.0e-5f));
    assert(IsFinite(state.orientation.x));
}

void TestVfxCommandsFeedWakeBuffer() {
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate);
    profile.wakeResolution = 64;
    profile.wakeDomainMeters = 64.0f;
    CustomOceanWakeBuffer wake;
    wake.Configure(profile.wakeResolution, profile.wakeDomainMeters);
    wake.Reset();

    BoatWaterFoamSplat foam;
    foam.position = Vec3(1.0f, 0.0f, 1.0f);
    foam.direction = Vec3::Forward();
    foam.radius = 2.0f;
    foam.stretch = 2.5f;
    foam.intensity = 1.0f;
    foam.kind = BoatWaterEffectKind::Propeller;
    wake.AddFoamSplat(foam);

    BoatWaterDisturbanceImpulse disturbance;
    disturbance.position = Vec3(1.0f, 0.0f, 1.0f);
    disturbance.radius = 1.5f;
    disturbance.strength = 0.08f;
    wake.AddDisturbance(disturbance);

    const CustomOceanWakeSample sample = wake.Sample(Vec3(1.0f, 0.0f, 1.0f));
    assert(sample.foam > 0.05f);
    assert(sample.flatten > 0.04f);
    assert(std::abs(sample.displacement) > 0.001f);
}

void TestKeyWestAppearanceProfileDefaults() {
    const CustomOceanProfile miami = MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate);
    const CustomOceanProfile calm = MakeCustomOceanProfile(CustomOceanPreset::Calm);
    const CustomOceanProfile rough = MakeCustomOceanProfile(CustomOceanPreset::Rough);
    const CustomOceanProfile deep = MakeCustomOceanProfile(CustomOceanPreset::DeepOcean);

    assert(miami.appearance.appearance == CustomOceanAppearance::KeyWestSandFlats);
    assert(calm.appearance.appearance == CustomOceanAppearance::OpenOcean);
    assert(rough.appearance.appearance == CustomOceanAppearance::KeyWestSandFlats);
    assert(deep.appearance.appearance == CustomOceanAppearance::OpenOcean);
    assert(miami.appearance.shallowDepthMeters >= 1.0f);
    assert(miami.appearance.deepDepthMeters > miami.appearance.shallowDepthMeters + 3.0f);
    assert(miami.appearance.clarityMeters >= 7.0f);
    assert(miami.appearance.seagrassCoverage > 0.15f);
    assert(miami.appearance.seagrassCoverage < 0.35f);
    assert(miami.appearance.glintStrength > 1.0f);
    assert(deep.windSpeed > rough.windSpeed);
    assert(deep.significantWaveHeight > rough.significantWaveHeight);
    assert(deep.physicsComponentCount > rough.physicsComponentCount);
    assert(deep.chopScale < rough.chopScale);
    assert(deep.crestSharpness < rough.crestSharpness);
    assert(deep.whitecapHeightStart > rough.whitecapHeightStart);
    assert(deep.appearance.clarityMeters > miami.appearance.clarityMeters);
    assert(deep.appearance.glintStrength > rough.appearance.glintStrength);
    assert(deep.appearance.seagrassCoverage == 0.0f);

    CustomOceanProfile invalid = miami;
    invalid.appearance.shallowDepthMeters = -4.0f;
    invalid.appearance.deepDepthMeters = -2.0f;
    invalid.appearance.clarityMeters = 0.0f;
    invalid.appearance.seagrassCoverage = 2.0f;
    invalid.appearance.sandbarScaleMeters = 0.0f;
    invalid.appearance.seagrassPatchScaleMeters = 0.0f;
    invalid.appearance.glintStrength = -1.0f;
    invalid.swellHeight = -1.0f;
    invalid.swellWavelength = -12.0f;
    invalid.swellComponentCount = -4;
    invalid.swellDirectionalSpreadDegrees = 90.0f;
    invalid.swellSteepness = 2.0f;
    invalid.swellCrestSharpness = -0.5f;

    CustomOceanSurface ocean(invalid);
    const CustomOceanAppearanceProfile& clean = ocean.GetProfile().appearance;
    assert(clean.shallowDepthMeters > 0.0f);
    assert(clean.deepDepthMeters > clean.shallowDepthMeters);
    assert(clean.clarityMeters > 0.0f);
    assert(clean.seagrassCoverage == 1.0f);
    assert(clean.sandbarScaleMeters >= 1.0f);
    assert(clean.seagrassPatchScaleMeters >= 1.0f);
    assert(clean.glintStrength == 0.0f);
    assert(ocean.GetProfile().swellHeight == 0.0f);
    assert(ocean.GetProfile().swellWavelength >= 0.5f);
    assert(ocean.GetProfile().swellComponentCount == 0);
    assert(ocean.GetProfile().swellDirectionalSpreadDegrees == 45.0f);
    assert(ocean.GetProfile().swellSteepness == 0.95f);
    assert(ocean.GetProfile().swellCrestSharpness == 0.0f);
}

void TestDeepOceanBuildsHighOpenOceanWaves() {
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::DeepOcean);
    CustomOceanSurface ocean(profile);
    ocean.SetTime(18.0f);

    float minHeight = 1.0e9f;
    float maxHeight = -1.0e9f;
    for (int z = 0; z < 17; ++z) {
        for (int x = 0; x < 17; ++x) {
            const Vec3 point(
                -120.0f + static_cast<float>(x) * 15.0f,
                0.0f,
                -120.0f + static_cast<float>(z) * 15.0f);
            const WaterSample sample = ocean.Sample(point);
            minHeight = std::min(minHeight, sample.height);
            maxHeight = std::max(maxHeight, sample.height);
        }
    }

    float largestAmplitude = 0.0f;
    float largestWavelength = 0.0f;
    for (const CustomOceanComponent& component : ocean.GetComponents()) {
        largestAmplitude = std::max(largestAmplitude, component.amplitude);
        largestWavelength = std::max(largestWavelength, component.wavelength);
    }

    assert(maxHeight - minHeight > 8.0f);
    assert(largestAmplitude > 2.5f);
    assert(largestWavelength > 90.0f);
}

void TestCalmBuildsVisibleLongSwell() {
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::Calm);
    CustomOceanSurface ocean(profile);
    ocean.SetTime(9.5f);

    float minHeight = 1.0e9f;
    float maxHeight = -1.0e9f;
    for (int z = 0; z < 17; ++z) {
        for (int x = 0; x < 17; ++x) {
            const Vec3 point(
                -110.0f + static_cast<float>(x) * 13.75f,
                0.0f,
                -110.0f + static_cast<float>(z) * 13.75f);
            const WaterSample sample = ocean.Sample(point);
            minHeight = std::min(minHeight, sample.height);
            maxHeight = std::max(maxHeight, sample.height);
        }
    }

    float largestAmplitude = 0.0f;
    float largestWavelength = 0.0f;
    int longSwellCount = 0;
    for (const CustomOceanComponent& component : ocean.GetComponents()) {
        largestAmplitude = std::max(largestAmplitude, component.amplitude);
        largestWavelength = std::max(largestWavelength, component.wavelength);
        if (component.wavelength > 45.0f && component.crestSharpness <= 0.08f) {
            ++longSwellCount;
        }
    }

    assert(profile.appearance.appearance == CustomOceanAppearance::OpenOcean);
    assert(profile.swellHeight >= 1.0f);
    assert(maxHeight - minHeight > 1.20f);
    assert(largestAmplitude > 0.22f);
    assert(largestWavelength > 55.0f);
    assert(longSwellCount >= 3);
}

void TestKeyWestPaletteSeparatesSandChannelsAndSeagrass() {
    Vec3 shallowPoint = Vec3::Zero();
    Vec3 channelPoint = Vec3::Zero();
    Vec3 grassPoint = Vec3::Zero();
    float shallowDepth = 1.0e9f;
    float channelDepth = -1.0e9f;
    float grassBlend = -1.0f;

    for (int z = -18; z <= 18; ++z) {
        for (int x = -18; x <= 18; ++x) {
            const Vec3 point(static_cast<float>(x) * 14.0f, 0.0f, static_cast<float>(z) * 14.0f);
            const float depth = KeyWestSandFlatDepthMeters(point);
            const float grass = KeyWestSeagrassBlend(point);
            if (depth < shallowDepth) {
                shallowDepth = depth;
                shallowPoint = point;
            }
            if (depth > channelDepth) {
                channelDepth = depth;
                channelPoint = point;
            }
            if (grass > grassBlend) {
                grassBlend = grass;
                grassPoint = point;
            }
        }
    }

    assert(shallowDepth < 2.2f);
    assert(channelDepth > 4.4f);
    assert(grassBlend > 0.35f);

    WaterSample sample;
    sample.height = 0.05f;
    sample.normal = NormalizeOr(Vec3(0.08f, 0.99f, 0.06f), Vec3::Up());
    sample.windVelocity = Vec3(0.0f, 0.0f, 11.0f);
    sample.aeration = 0.0f;
    const Vec3 view = NormalizeOr(Vec3(0.0f, 0.32f, -0.95f), Vec3::Up());

    const WaterVisualRgb shallow =
        ShadeKeyWestSandFlatsSample(sample, shallowPoint, view, 80.0f, 4.0f);
    const WaterVisualRgb channel =
        ShadeKeyWestSandFlatsSample(sample, channelPoint, view, 80.0f, 4.0f);
    const WaterVisualRgb grass =
        ShadeKeyWestSandFlatsSample(sample, grassPoint, view, 80.0f, 4.0f);

    assert(WaterVisualLuminance(shallow) > WaterVisualLuminance(channel) + 18.0f);
    assert(WaterVisualLuminance(grass) < WaterVisualLuminance(shallow) - 12.0f);
    assert(grass.g > grass.r);
    assert(shallow.g > shallow.r);
    assert(shallow.b > shallow.r);

    WaterSample foamy = sample;
    foamy.aeration = 0.82f;
    foamy.height = 0.35f;
    const WaterVisualRgb shallowFoam =
        ShadeKeyWestSandFlatsSample(foamy, shallowPoint, view, 50.0f, 4.0f);
    const WaterVisualRgb grassFoam =
        ShadeKeyWestSandFlatsSample(foamy, grassPoint, view, 50.0f, 4.0f);
    assert(WaterVisualLuminance(shallowFoam) > WaterVisualLuminance(shallow) + 18.0f);
    assert(WaterVisualLuminance(grassFoam) > WaterVisualLuminance(grass) + 30.0f);
}

} // namespace

int main() {
    TestPresetsAreFiniteAndDeterministic();
    TestWakeBufferSplatDecayAndClamp();
    TestWakeRecenterPreservesNearbyState();
    TestWakeHullMaskIsCurrentFrameFootprint();
    TestSurfaceUsesWakeFlattenAndFoam();
    TestBoatPhysicsAcceptsCustomOceanSurface();
    TestSimpleSimulatorPreservesAirbornePitchRate();
    TestVfxCommandsFeedWakeBuffer();
    TestKeyWestAppearanceProfileDefaults();
    TestCalmBuildsVisibleLongSwell();
    TestDeepOceanBuildsHighOpenOceanWaves();
    TestKeyWestPaletteSeparatesSandChannelsAndSeagrass();
    std::cout << "CustomOcean tests passed\n";
    return 0;
}
