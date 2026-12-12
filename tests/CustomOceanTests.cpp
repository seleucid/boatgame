#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/BoatHullFactory.h"
#include "BoatPhysics/BoatWaterVfx.h"
#include "BoatPhysics/CustomOcean.h"
#include "BoatPhysics/SimpleBoatSimulator.h"
#include "BoatPhysics/WaterVisualShading.h"

#include <algorithm>
#include <cassert>
#include <cstdlib>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

using namespace BoatPhysics;

namespace {

bool NearlyEqual(float a, float b, float tolerance) {
    return std::abs(a - b) <= tolerance;
}

std::string ReadTextFile(const char* path) {
    std::ifstream file(path, std::ios::binary);
    assert(file.good());

    std::ostringstream contents;
    contents << file.rdbuf();
    return contents.str();
}

void RequireContains(const std::string& text, const char* needle) {
    assert(text.find(needle) != std::string::npos);
}

void RequireNotContains(const std::string& text, const char* needle) {
    assert(text.find(needle) == std::string::npos);
}

void TestCoastlineSurfDomainOwnsRouteBreakingWaves() {
    const std::string samplePath =
        std::string(BOATPHYSICS_SOURCE_ROOT) + "/samples/CustomOceanDrivingViewD3D11.cpp";
    const std::string source = ReadTextFile(samplePath.c_str());

    // The moving, boat-centered kOceanGrid may render deep/open water, but it
    // must not own route shoaling or surf phase. Re-enabling this was the source
    // of boat-speed-coupled bumps at the beach.
    RequireContains(source, "const float routeShoal = 0.0;");
    RequireContains(source, "const float surfTrainRuntimeMask = 0.0;");
    RequireContains(source, "const float surfTrainBreakCue = 0.0;");
    RequireContains(source, "const float surfTrainAerationCue = 0.0;");
    RequireNotContains(source, "const float surfTheta");

    // Route breaking waves belong to the stationary surf domain. Its vertex
    // data is now the baked finite-depth solution rather than a fixed sine.
    RequireContains(source, "// ENTRY: VSSurfDomain");
    RequireContains(source, "const float2 baseWorldXZ = input.position.xz;");
    RequireContains(source, "normal.xz=Snell-refracted direction, normal.y=k");
    RequireContains(source, "const float localK = max(input.normal.y, 0.001);");
    RequireContains(source, "const float waveHeight = max(input.color.r, 0.0);");
    RequireContains(source, "const float breakingEnergy = saturate(input.color.g);");
    RequireContains(source, "const float whitewaterEnergy = saturate(input.color.b);");
    RequireContains(source, "const float theta = input.uv.x - g_nearShoreParams.x * time;");
    RequireNotContains(source, "kSurfDomainWavelengthMeters");
    RequireNotContains(source, "kSurfDomainBaseSpeedMetersPerSecond");
    RequireContains(source, "smoothstep(kSurfDomainDepthEnter, kSurfDomainDepthFull, depth)");
    RequireContains(source, "smoothstep(kSurfDomainSdfOffshoreEnter, kSurfDomainSdfOffshoreFull, shoreDistance)");

    // The pixel shader consumes energy-loss/whitewater memory from the same
    // stationary wave and suppresses the moving grid only when that domain exists.
    RequireContains(source, "const float surfZoneAeration =");
    RequireContains(source, "step(0.001, g_nearShoreParams.w)");
    RequireContains(source, "const float routeVertexAeration =");
    RequireContains(source, "saturate(input.aeration);");
    RequireContains(source, "const float routeVertexBreaker =");
    RequireContains(source, "saturate(input.breakerCue);");
    RequireContains(source, "const float routeSurfZoneKineticEnergy =");
    RequireContains(source, "const float stationarySurfCrestGate");
    RequireContains(source, "saturate(input.foam * 0.78 + routeVertexBreaker * 1.22 + routeAerationPlunge * 0.36)");
    RequireContains(source, "input.uv.x * kSurfFoamPhaseToCycles");
    RequireContains(source, "g_nearShoreParams.x * kSurfFoamPhaseToCycles * kSurfFoamAdvectionPhaseRatio");
    RequireContains(source, "stationarySurfU * kSurfFoamShoreUvScale");
    RequireNotContains(source, "stationarySurfTheta");
    RequireNotContains(source, "stationarySurfCrestPhase");
    RequireContains(source, "const float routePlungeFoamDensity");
    RequireContains(source, "const float routeResidualFoamDensity");
    RequireContains(source, "const float routeVisualFoamDensity");
    RequireContains(source, "const float surfDomainChurn");
    RequireContains(source, "const float routeFoamCoverageForOcclusion = saturate(routeVisualFoamDensity * 0.65);");
    RequireContains(source, "const float surfaceCoveragePre =");
    RequireContains(source, "const float bottomVisibilityScale = 1.0 - surfaceCoveragePre;");
    RequireContains(source, "const float refractionVisibilityScale = 1.0 - surfaceCoveragePre;");
    RequireContains(source, "const float movingGridSurfSuppression");
}

void TestStationarySurfDomainBuildsDepthIntegratedTravelCoordinate() {
    const std::string samplePath =
        std::string(BOATPHYSICS_SOURCE_ROOT) + "/samples/CustomOceanDrivingViewD3D11.cpp";
    const std::string source = ReadTextFile(samplePath.c_str());

    // The fixed surf mesh must bake the tested coastal model, not reproduce a
    // second set of approximate wave equations inside the sample shader.
    RequireContains(source, "bool CustomOceanApp::BuildSurfDomainMesh()");
    RequireContains(source, "constexpr int kProfileBins = 1024;");
    RequireContains(source, "constexpr float kProfileMinS = -1200.0f;");
    RequireContains(source, "std::vector<NearShoreCrossShorePoint> crossShoreProfile;");
    RequireContains(source, "ocean_.ConfigureNearShoreWaves(");
    RequireContains(source, "const NearShoreWaveState wave = nearShoreWaves.Evaluate(");
    RequireContains(source, "surfDomainVertices_.push_back(Vertex{");
    RequireContains(source, "wave.waveNumber,");
    RequireContains(source, "wave.waveHeight,");
    RequireContains(source, "wave.breaking,");
    RequireContains(source, "wave.whitewater,");
    RequireContains(source, "wave.phaseRadians,");

    // The window title must expose the surf mesh size so manual screenshots can
    // distinguish a shader/lookdev issue from a missing stationary surf domain.
    RequireContains(source, "surf %zu/%zu");
    RequireContains(source, "surfDomainVertices_.size(),");
    RequireContains(source, "surfDomainIndices_.size(),");
}

std::vector<NearShoreCrossShorePoint> MakeTestBeachProfile() {
    std::vector<NearShoreCrossShorePoint> points;
    for (int i = 0; i <= 404; ++i) {
        const float shoreDistance = -1200.0f + static_cast<float>(i) * 3.0f;
        points.push_back(NearShoreCrossShorePoint{
            shoreDistance,
            Clamp(-shoreDistance * 0.0125f, 0.03f, 15.0f)});
    }
    return points;
}

void TestFiniteDepthDispersionSatisfiesGravityWaveRelation() {
    const float gravity = 9.80665f;
    const float period = 5.6f;
    const float omega = 2.0f * Pi / period;
    float previousWavelength = 1.0e9f;
    for (float depth : {15.0f, 5.0f, 2.0f, 0.50f, 0.08f}) {
        const float k = NearShoreWaveModel::SolveWaveNumber(omega, depth, gravity);
        const float residual = gravity * k * std::tanh(k * depth) - omega * omega;
        assert(k > 0.0f);
        assert(std::abs(residual) < 2.0e-4f);
        const float wavelength = 2.0f * Pi / k;
        assert(wavelength < previousWavelength);
        previousWavelength = wavelength;

        const float c = NearShoreWaveModel::PhaseSpeed(omega, k);
        const float cg = NearShoreWaveModel::GroupSpeed(omega, k, depth);
        assert(cg <= c + 1.0e-5f);
        assert(cg >= c * 0.49f);
    }
}

void TestNearShoreModelShoalsRefractsBreaksAndDissipates() {
    NearShoreWaveProfile profile;
    profile.significantWaveHeight = 0.95f;
    profile.peakPeriodSeconds = 5.6f;
    profile.offshoreDepthMeters = 15.0f;
    profile.offshoreDirection = NormalizeOr(Vec3(0.55f, 0.0f, 1.0f), Vec3::Forward());
    profile.foreshoreSlope = 0.0125f;

    NearShoreWaveModel model;
    model.Build(profile, MakeTestBeachProfile());
    assert(model.IsValid());
    assert(model.GetStates().size() > 300);

    const std::vector<NearShoreWaveState>& states = model.GetStates();
    float maximumBreaking = 0.0f;
    float maximumWhitewater = 0.0f;
    float maximumSetup = 0.0f;
    bool foundShoalingGrowth = false;
    for (const NearShoreWaveState& state : states) {
        assert(std::isfinite(state.waveHeight));
        assert(std::isfinite(state.phaseRadians));
        assert(state.waveHeight <= state.maximumWaveHeight + 1.0e-4f);
        maximumBreaking = std::max(maximumBreaking, state.breaking);
        maximumWhitewater = std::max(maximumWhitewater, state.whitewater);
        maximumSetup = std::max(maximumSetup, state.setupMeters);
        if (state.stillWaterDepthMeters > 2.0f &&
            state.stillWaterDepthMeters < 5.0f &&
            state.waveHeight > profile.significantWaveHeight * 1.01f) {
            foundShoalingGrowth = true;
        }
    }
    assert(foundShoalingGrowth);
    assert(maximumBreaking > 0.20f);
    assert(maximumWhitewater > 0.20f);
    assert(maximumSetup > 0.0f);

    const NearShoreWaveState& deep = states[40];
    const NearShoreWaveState& shallow = states[states.size() - 25];
    assert(shallow.waveNumber > deep.waveNumber);
    assert(shallow.phaseSpeed < deep.phaseSpeed);

    NearShoreBathymetrySample bathymetry;
    bathymetry.valid = true;
    bathymetry.stillWaterDepthMeters = 1.0f;
    bathymetry.signedShoreDistanceMeters = -80.0f;
    bathymetry.shorewardNormal = Vec3::Forward();
    const Vec3 point(0.0f, 0.0f, 0.0f);
    const NearShoreWaveState local = model.Evaluate(point, bathymetry);
    const float offshoreTangentComponent = std::abs(profile.offshoreDirection.x);
    const float localTangentComponent = std::abs(local.direction.x);
    assert(localTangentComponent < offshoreTangentComponent);
    assert(local.waveHeight <= local.maximumWaveHeight + 1.0e-4f);

    const float runup = model.EstimateTwoPercentRunupMeters();
    const float horizontalRunup = model.EstimateHorizontalRunupMeters();
    assert(runup > 0.10f && runup < 1.0f);
    assert(horizontalRunup > 5.0f && horizontalRunup < 40.0f);
}

void TestNearShoreSurfaceSamplingMatchesBreakingState() {
    NearShoreWaveProfile profile;
    profile.significantWaveHeight = 1.10f;
    profile.peakPeriodSeconds = 5.8f;
    profile.offshoreDepthMeters = 15.0f;
    profile.offshoreDirection = Vec3::Forward();

    NearShoreWaveModel model;
    model.Build(profile, MakeTestBeachProfile());
    assert(model.IsValid());

    NearShoreBathymetrySample bathymetry;
    bathymetry.valid = true;
    bathymetry.stillWaterDepthMeters = 0.72f;
    bathymetry.signedShoreDistanceMeters = -58.0f;
    bathymetry.shorewardNormal = Vec3::Forward();
    const Vec3 surfacePoint(0.0f, 0.0f, 0.0f);
    const NearShoreWaveState state = model.Evaluate(surfacePoint, bathymetry);
    const float crestTime = (state.phaseRadians - Pi * 0.5f) / model.GetAngularFrequency();
    const NearShoreSurfaceSample crest = model.SampleSurface(
        surfacePoint,
        0.0f,
        crestTime,
        bathymetry);
    const NearShoreSurfaceSample trough = model.SampleSurface(
        surfacePoint,
        0.0f,
        crestTime + profile.peakPeriodSeconds * 0.5f,
        bathymetry);
    assert(crest.valid);
    assert(crest.blend > 0.95f);
    assert(crest.heightDelta > trough.heightDelta);
    assert(IsFinite(crest.orbitalVelocity));
    assert(std::isfinite(crest.dhdx));
    assert(std::isfinite(crest.dhdz));
    assert(crest.aeration >= trough.aeration);
}

void TestCustomOceanUsesSameNearShoreSolutionForBoatSampling() {
    CustomOceanProfile oceanProfile = MakeCustomOceanProfile(CustomOceanPreset::Still);
    oceanProfile.meanHeight = 0.0f;
    CustomOceanSurface ocean(oceanProfile);

    NearShoreWaveProfile surfProfile;
    surfProfile.significantWaveHeight = 1.0f;
    surfProfile.peakPeriodSeconds = 5.6f;
    surfProfile.offshoreDepthMeters = 15.0f;
    surfProfile.offshoreDirection = Vec3::Forward();
    const std::vector<NearShoreCrossShorePoint> beach = MakeTestBeachProfile();
    ocean.ConfigureNearShoreWaves(
        surfProfile,
        beach,
        [](const Vec3& point) {
            NearShoreBathymetrySample bathymetry;
            bathymetry.valid = true;
            bathymetry.signedShoreDistanceMeters = point.z;
            bathymetry.stillWaterDepthMeters = Clamp(-point.z * 0.0125f, 0.03f, 15.0f);
            bathymetry.shorewardNormal = Vec3::Forward();
            return bathymetry;
        });

    const Vec3 probe(4.0f, 0.0f, -62.0f);
    NearShoreBathymetrySample bathymetry;
    bathymetry.valid = true;
    bathymetry.signedShoreDistanceMeters = probe.z;
    bathymetry.stillWaterDepthMeters = Clamp(-probe.z * 0.0125f, 0.03f, 15.0f);
    bathymetry.shorewardNormal = Vec3::Forward();
    const NearShoreWaveModel& model = ocean.GetNearShoreWaveModel();
    const NearShoreWaveState state = model.Evaluate(probe, bathymetry);
    const float crestTime = (state.phaseRadians - Pi * 0.5f) / model.GetAngularFrequency();
    ocean.SetTime(crestTime);

    const NearShoreSurfaceSample transformed = model.SampleSurface(
        probe,
        oceanProfile.meanHeight,
        crestTime,
        bathymetry);
    const WaterSample sampled = ocean.Sample(probe);
    assert(transformed.valid && transformed.blend > 0.95f);
    assert(NearlyEqual(sampled.height, transformed.heightDelta, 1.0e-4f));
    assert(NearlyEqual(sampled.normal.x, NormalizeOr(Vec3(-transformed.dhdx, 1.0f, -transformed.dhdz), Vec3::Up()).x, 1.0e-4f));
    assert(NearlyEqual(sampled.velocity.x, transformed.orbitalVelocity.x, 1.0e-4f));
    assert(NearlyEqual(sampled.velocity.y, transformed.orbitalVelocity.y, 1.0e-4f));
    assert(NearlyEqual(sampled.velocity.z, transformed.orbitalVelocity.z, 1.0e-4f));
    assert(NearlyEqual(sampled.aeration, transformed.aeration, 1.0e-4f));
    assert(ocean.GetStats().nearShoreSamples == 1u);
}

void TestPresetsAreFiniteAndDeterministic() {
    for (CustomOceanPreset preset : {
             CustomOceanPreset::Still,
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

void TestStillPresetIsFlatAmbientWater() {
    CustomOceanProfile profile = MakeCustomOceanProfile(CustomOceanPreset::Still);
    CustomOceanSurface ocean(profile);
    ocean.SetTime(17.0f);

    assert(profile.windSpeed == 0.0f);
    assert(profile.currentVelocity.x == 0.0f);
    assert(profile.currentVelocity.y == 0.0f);
    assert(profile.currentVelocity.z == 0.0f);
    assert(profile.significantWaveHeight == 0.0f);
    assert(profile.swellHeight == 0.0f);
    assert(profile.physicsComponentCount == 0);
    assert(ocean.GetComponents().empty());

    for (int i = 0; i < 16; ++i) {
        const Vec3 point(
            -80.0f + static_cast<float>(i) * 11.0f,
            0.0f,
            37.0f - static_cast<float>(i % 5) * 13.0f);
        const WaterSample sample = ocean.Sample(point);
        assert(NearlyEqual(sample.height, profile.meanHeight, 1.0e-5f));
        assert(NearlyEqual(sample.normal.x, 0.0f, 1.0e-5f));
        assert(NearlyEqual(sample.normal.y, 1.0f, 1.0e-5f));
        assert(NearlyEqual(sample.normal.z, 0.0f, 1.0e-5f));
        assert(NearlyEqual(sample.velocity.x, 0.0f, 1.0e-5f));
        assert(NearlyEqual(sample.velocity.y, 0.0f, 1.0e-5f));
        assert(NearlyEqual(sample.velocity.z, 0.0f, 1.0e-5f));
        assert(sample.aeration == 0.0f);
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

void TestTrailingWakeDepositsStayDownstreamOfSource() {
    CustomOceanWakeBuffer wake;
    wake.Configure(96, 48.0f);
    CustomOceanWakeSplat splat;
    splat.position = Vec3(1.25f, 0.0f, -2.25f);
    splat.direction = NormalizeOr(Vec3(-0.6f, 0.0f, -0.8f), Vec3::Forward());
    splat.radius = 3.0f;
    splat.stretch = 6.0f;
    splat.displacement = 0.20f;
    splat.foam = 0.70f;
    splat.flatten = 0.40f;
    splat.turbulence = 0.50f;
    splat.trailingOnly = true;
    wake.AddSplat(splat);

    for (int z = 0; z < wake.GetResolution(); ++z) {
        for (int x = 0; x < wake.GetResolution(); ++x) {
            const Vec3 position(
                (static_cast<float>(x) + 0.5f) * wake.GetCellSizeMeters() - 24.0f,
                0.0f,
                (static_cast<float>(z) + 0.5f) * wake.GetCellSizeMeters() - 24.0f);
            if (Dot(position - splat.position, splat.direction) < -1.0e-5f) {
                const CustomOceanWakeSample& cell =
                    wake.GetCells()[static_cast<std::size_t>(z * wake.GetResolution() + x)];
                assert(cell.displacement == 0.0f);
                assert(cell.foam == 0.0f);
                assert(cell.flatten == 0.0f);
                assert(cell.turbulence == 0.0f);
            }
        }
    }
    const Vec3 upstream = splat.position - splat.direction * 3.0f;
    const Vec3 downstream = splat.position + splat.direction * 3.0f;
    assert(wake.Sample(upstream).foam == 0.0f);
    assert(wake.Sample(downstream).foam > 0.10f);

    // The opt-in must not change radial contact and impact deposits.
    wake.Reset();
    splat.trailingOnly = false;
    wake.AddSplat(splat);
    assert(wake.Sample(upstream).foam > 0.10f);
}

void TestPersistentFoamKindsUseTrailingFootprints() {
    CustomOceanWakeBuffer wake;
    wake.Configure(64, 32.0f);
    BoatWaterFoamSplat splat;
    splat.direction = Vec3::Forward();
    splat.radius = 2.0f;
    splat.stretch = 3.0f;
    splat.intensity = 1.0f;
    const BoatWaterEffectKind persistentKinds[] = {
        BoatWaterEffectKind::RunningSurface,
        BoatWaterEffectKind::Propeller,
        BoatWaterEffectKind::Wash,
        BoatWaterEffectKind::WakeArm,
        BoatWaterEffectKind::SternWave,
        BoatWaterEffectKind::WakeRipple,
        BoatWaterEffectKind::LowLodWake};
    for (BoatWaterEffectKind kind : persistentKinds) {
        wake.Reset();
        splat.kind = kind;
        wake.AddFoamSplat(splat);
        const CustomOceanWakeSample upstream = wake.Sample(Vec3(0.25f, 0.0f, -0.75f));
        assert(upstream.foam == 0.0f);
        assert(upstream.displacement == 0.0f);
        assert(upstream.flatten == 0.0f);
        assert(upstream.turbulence == 0.0f);
        assert(wake.Sample(Vec3(0.25f, 0.0f, 0.75f)).foam > 0.005f);
    }
    for (BoatWaterEffectKind kind : {BoatWaterEffectKind::Bow, BoatWaterEffectKind::Chine}) {
        wake.Reset();
        splat.kind = kind;
        wake.AddFoamSplat(splat);
        assert(wake.Sample(Vec3(0.25f, 0.0f, -0.75f)).foam > 0.005f);
    }
}

struct WakeFoamMoments {
    double mass = 0.0;
    double x = 0.0;
    double z = 0.0;
    double variance = 0.0;
};

WakeFoamMoments MeasureWakeFoam(const CustomOceanWakeBuffer& wake) {
    WakeFoamMoments result;
    for (int z = 0; z < wake.GetResolution(); ++z) {
        for (int x = 0; x < wake.GetResolution(); ++x) {
            const double wx = wake.GetCenter().x - wake.GetDomainMeters() * 0.5 +
                (static_cast<double>(x) + 0.5) * wake.GetCellSizeMeters();
            const double wz = wake.GetCenter().z - wake.GetDomainMeters() * 0.5 +
                (static_cast<double>(z) + 0.5) * wake.GetCellSizeMeters();
            const double foam = wake.GetCells()[static_cast<std::size_t>(z * wake.GetResolution() + x)].foam;
            result.mass += foam;
            result.x += foam * wx;
            result.z += foam * wz;
            result.variance += foam * (wx * wx + wz * wz);
        }
    }
    assert(result.mass > 0.0);
    result.x /= result.mass;
    result.z /= result.mass;
    result.variance = result.variance / result.mass - result.x * result.x - result.z * result.z;
    return result;
}

void TestWakeAdvanceNoOpForZeroOrInvalidTime() {
    CustomOceanWakeBuffer wake;
    wake.Configure(32, 32.0f);
    CustomOceanWakeSplat splat;
    splat.radius = 2.5f;
    splat.foam = 0.80f;
    splat.displacement = -0.20f;
    splat.flatten = 0.40f;
    splat.turbulence = 0.60f;
    wake.AddSplat(splat);
    wake.AddHullMask(Vec3::Zero(), Vec3::Forward(), 8.0f, 2.4f);
    const auto before = wake.GetCells();
    CustomOceanProfile profile;
    profile.currentVelocity = Vec3(4.0f, 0.0f, -3.0f);
    for (float dt : {0.0f, -1.0f, std::numeric_limits<float>::infinity(),
             std::numeric_limits<float>::quiet_NaN()}) {
        wake.Advance(dt, profile);
        for (std::size_t i = 0; i < before.size(); ++i) {
            const auto& after = wake.GetCells()[i];
            assert(after.displacement == before[i].displacement);
            assert(after.foam == before[i].foam);
            assert(after.flatten == before[i].flatten);
            assert(after.turbulence == before[i].turbulence);
            assert(after.hullMask == before[i].hullMask);
        }
    }
}

void TestCurrentTransportsExistingWakeWithoutBoatMotion() {
    CustomOceanWakeBuffer wake;
    wake.Configure(96, 96.0f);
    CustomOceanWakeSplat splat;
    splat.position = Vec3(-10.5f, 0.0f, 0.5f);
    splat.radius = 3.0f;
    splat.foam = 0.70f;
    splat.displacement = -0.20f;
    splat.flatten = 0.40f;
    splat.turbulence = 0.60f;
    wake.AddSplat(splat);
    wake.AddHullMask(splat.position, Vec3::Forward(), 8.0f, 2.4f);
    const WakeFoamMoments before = MeasureWakeFoam(wake);

    CustomOceanProfile profile;
    profile.currentVelocity = Vec3(6.0f, 12.0f, -3.0f);
    wake.Advance(1.0f, profile);
    const WakeFoamMoments after = MeasureWakeFoam(wake);
    assert(std::abs(after.x - before.x - 6.0) < 0.01);
    assert(std::abs(after.z - before.z + 3.0) < 0.01);
    assert(std::abs(after.mass / before.mass - std::exp(-1.0 / profile.wakeFoamDecaySeconds)) < 0.0001);
    assert(wake.GetCenter().x == 0.0f && wake.GetCenter().z == 0.0f);
    for (const CustomOceanWakeSample& cell : wake.GetCells()) {
        assert(cell.hullMask == 0.0f);
        assert(std::isfinite(cell.displacement));
        assert(std::isfinite(cell.foam) && cell.foam >= 0.0f && cell.foam <= 1.0f);
        assert(std::isfinite(cell.flatten) && cell.flatten >= 0.0f && cell.flatten <= 1.0f);
        assert(std::isfinite(cell.turbulence) && cell.turbulence >= 0.0f && cell.turbulence <= 1.0f);
    }
    // Outflow must leave the buffer, with no wrapped or pinned border wake.
    profile.currentVelocity = Vec3(std::numeric_limits<float>::max(), 0.0f, 0.0f);
    wake.Advance(1.0f / 120.0f, profile);
    for (const CustomOceanWakeSample& cell : wake.GetCells()) {
        assert(cell.displacement == 0.0f && cell.foam == 0.0f);
        assert(cell.flatten == 0.0f && cell.turbulence == 0.0f);
    }
}

void TestWakeSpreadAndDecayAreConsistentAcrossStepSizes() {
    const auto evolve = [](int rate) {
        CustomOceanWakeBuffer wake;
        wake.Configure(64, 64.0f);
        CustomOceanWakeSplat splat;
        splat.radius = 3.0f;
        splat.foam = 0.70f;
        wake.AddSplat(splat);
        CustomOceanProfile profile;
        for (int i = 0; i < rate; ++i) {
            wake.Advance(1.0f / static_cast<float>(rate), profile);
        }
        return MeasureWakeFoam(wake);
    };
    const WakeFoamMoments reference = evolve(120);
    for (int rate : {30, 60, 240}) {
        const WakeFoamMoments result = evolve(rate);
        assert(std::abs(result.mass / reference.mass - 1.0) < 0.0001);
        assert(std::abs(result.x - reference.x) < 0.001);
        assert(std::abs(result.z - reference.z) < 0.001);
        assert(std::abs(result.variance / reference.variance - 1.0) < 0.01);
    }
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
    const float before = wake.Sample(splat.position).flatten;

    wake.Recenter(Vec3(2.0f, 0.0f, 0.0f));
    const float after = wake.Sample(splat.position).flatten;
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

void TestSurfaceUsesWakeFlattenWithoutWakeFoamAeration() {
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

    const CustomOceanWakeSample wake = ocean.WakeBuffer().Sample(point);
    assert(wake.foam > 0.10f);

    const WaterSample after = ocean.Sample(point);
    assert(after.height > before.height - 1.0f);
    assert(after.aeration <= before.aeration + 1.0e-4f);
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

struct CustomOceanRideMetrics {
    float finalSpeed = 0.0f;
    float maxBowImpactToWeight = 0.0f;
    float maxBowImpactEngagement = 0.0f;
    float maxWaveSlopeDragToWeight = 0.0f;
    float maxPitchDegrees = 0.0f;
};

CustomOceanRideMetrics RunOffshore47CustomOceanRide(
    CustomOceanPreset presetKind,
    const Vec3& windDirection) {
    BoatPreset preset = MakeOffshore47DeepVPreset();
    CustomOceanProfile profile = MakeCustomOceanProfile(presetKind);
    profile.currentVelocity = Vec3::Zero();
    profile.windDirection = NormalizeOr(ProjectOnPlane(windDirection, Vec3::Up()), Vec3::Forward());
    CustomOceanSurface ocean(profile);

    SimpleBoatSimulator simulator(preset.simulatorConfig);
    BoatHydroController hydro;
    hydro.SetParams(preset.hydroParams);
    hydro.SetHullMesh(MakePlaningMonohullHull(preset.hullDimensions));

    RigidBodyState initial = preset.initialState;
    initial.position = Vec3::Zero();
    initial.position.y = ocean.Sample(initial.position).height + 0.95f;
    initial.orientation = Quat::Identity();
    initial.linearVelocity = Vec3::Zero();
    initial.angularVelocity = Vec3::Zero();
    simulator.Reset(initial);

    CustomOceanRideMetrics metrics;
    const float dt = 1.0f / 120.0f;
    const float weight = preset.simulatorConfig.mass * 9.80665f;
    BoatInput input;
    input.throttle = 1.0f;
    for (int i = 0; i < static_cast<int>(22.0f / dt); ++i) {
        const RigidBodyState& state = simulator.GetState();
        const float speed = Length(ProjectOnPlane(state.linearVelocity, Vec3::Up()));
        input.trim = Clamp(0.035f + 0.095f * SmoothStep(8.0f, 32.0f, speed), -0.22f, 0.42f);

        ocean.AdvanceTime(dt);
        simulator.Step(hydro, input, dt, ocean);

        const HydroDebugState& debug = hydro.GetLastDebugState();
        metrics.finalSpeed = debug.speed;
        metrics.maxBowImpactToWeight = std::max(
            metrics.maxBowImpactToWeight,
            Length(debug.bowImpactForce) / std::max(weight, 1.0f));
        metrics.maxBowImpactEngagement =
            std::max(metrics.maxBowImpactEngagement, debug.bowImpactEngagement);
        metrics.maxWaveSlopeDragToWeight = std::max(
            metrics.maxWaveSlopeDragToWeight,
            Length(debug.waveSlopeResistanceForce) / std::max(weight, 1.0f));
        const Vec3 bodyForward = simulator.GetState().orientation.Rotate(Vec3::Forward());
        metrics.maxPitchDegrees = std::max(
            metrics.maxPitchDegrees,
            std::abs(Degrees(std::asin(Clamp(bodyForward.y, -1.0f, 1.0f)))));
    }

    return metrics;
}

void TestOffshore47CustomOceanHeadSeaProducesStableWaveLoads() {
    const CustomOceanRideMetrics rough =
        RunOffshore47CustomOceanRide(CustomOceanPreset::Rough, Vec3(0.0f, 0.0f, -1.0f));
    const CustomOceanRideMetrics deep =
        RunOffshore47CustomOceanRide(CustomOceanPreset::DeepOcean, Vec3(0.0f, 0.0f, -1.0f));

    std::cerr << "rough_custom_ocean_head final_speed=" << rough.finalSpeed
              << " bowImpactW=" << rough.maxBowImpactToWeight
              << " bowEngage=" << rough.maxBowImpactEngagement
              << " waveSlopeW=" << rough.maxWaveSlopeDragToWeight
              << " pitch=" << rough.maxPitchDegrees << "\n";
    std::cerr << "deep_custom_ocean_head final_speed=" << deep.finalSpeed
              << " bowImpactW=" << deep.maxBowImpactToWeight
              << " bowEngage=" << deep.maxBowImpactEngagement
              << " waveSlopeW=" << deep.maxWaveSlopeDragToWeight
              << " pitch=" << deep.maxPitchDegrees << "\n";

    if (rough.finalSpeed <= 30.0f ||
        deep.finalSpeed <= 30.0f ||
        rough.maxWaveSlopeDragToWeight <= 0.35f ||
        deep.maxWaveSlopeDragToWeight <= 0.35f ||
        rough.maxPitchDegrees >= 35.0f ||
        deep.maxPitchDegrees >= 35.0f) {
        std::cerr << "CustomOcean head-sea wave loads did not stay in the expected envelope\n";
        std::exit(1);
    }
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
    assert(std::isfinite(state.orientation.x));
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

    // Sample within the downstream propeller footprint, not across its
    // one-sided source boundary.
    const CustomOceanWakeSample sample = wake.Sample(foam.position + foam.direction);
    assert(sample.foam > 0.02f);
    assert(sample.flatten > 0.04f);
    assert(sample.turbulence > 0.02f);
    assert(std::abs(sample.displacement) > 0.001f);
}

void TestKeyWestAppearanceProfileDefaults() {
    const CustomOceanProfile still = MakeCustomOceanProfile(CustomOceanPreset::Still);
    const CustomOceanProfile miami = MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate);
    const CustomOceanProfile calm = MakeCustomOceanProfile(CustomOceanPreset::Calm);
    const CustomOceanProfile rough = MakeCustomOceanProfile(CustomOceanPreset::Rough);
    const CustomOceanProfile deep = MakeCustomOceanProfile(CustomOceanPreset::DeepOcean);

    assert(still.appearance.appearance == CustomOceanAppearance::KeyWestSandFlats);
    assert(still.significantWaveHeight == 0.0f);
    assert(still.swellHeight == 0.0f);
    assert(still.physicsComponentCount == 0);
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
    assert(deep.significantWaveHeight < 4.0f);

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

    assert(maxHeight - minHeight > 2.8f);
    assert(maxHeight - minHeight < 6.5f);
    assert(largestAmplitude > 0.30f);
    assert(largestAmplitude < 1.8f);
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
    assert(profile.swellHeight >= 0.25f);
    assert(maxHeight - minHeight > profile.swellHeight * 1.10f);
    assert(largestAmplitude > profile.swellHeight * 0.18f);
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
    const auto run = [](const char* name, void (*test)()) {
        std::cerr << name << "\n";
        test();
    };

    run("TestCoastlineSurfDomainOwnsRouteBreakingWaves", TestCoastlineSurfDomainOwnsRouteBreakingWaves);
    run("TestStationarySurfDomainBuildsDepthIntegratedTravelCoordinate", TestStationarySurfDomainBuildsDepthIntegratedTravelCoordinate);
    run("TestFiniteDepthDispersionSatisfiesGravityWaveRelation", TestFiniteDepthDispersionSatisfiesGravityWaveRelation);
    run("TestNearShoreModelShoalsRefractsBreaksAndDissipates", TestNearShoreModelShoalsRefractsBreaksAndDissipates);
    run("TestNearShoreSurfaceSamplingMatchesBreakingState", TestNearShoreSurfaceSamplingMatchesBreakingState);
    run("TestCustomOceanUsesSameNearShoreSolutionForBoatSampling", TestCustomOceanUsesSameNearShoreSolutionForBoatSampling);
    run("TestPresetsAreFiniteAndDeterministic", TestPresetsAreFiniteAndDeterministic);
    run("TestStillPresetIsFlatAmbientWater", TestStillPresetIsFlatAmbientWater);
    run("TestOffshore47CustomOceanHeadSeaProducesStableWaveLoads", TestOffshore47CustomOceanHeadSeaProducesStableWaveLoads);
    run("TestWakeBufferSplatDecayAndClamp", TestWakeBufferSplatDecayAndClamp);
    run("TestTrailingWakeDepositsStayDownstreamOfSource", TestTrailingWakeDepositsStayDownstreamOfSource);
    run("TestPersistentFoamKindsUseTrailingFootprints", TestPersistentFoamKindsUseTrailingFootprints);
    run("TestWakeAdvanceNoOpForZeroOrInvalidTime", TestWakeAdvanceNoOpForZeroOrInvalidTime);
    run("TestCurrentTransportsExistingWakeWithoutBoatMotion", TestCurrentTransportsExistingWakeWithoutBoatMotion);
    run("TestWakeSpreadAndDecayAreConsistentAcrossStepSizes", TestWakeSpreadAndDecayAreConsistentAcrossStepSizes);
    run("TestWakeRecenterPreservesNearbyState", TestWakeRecenterPreservesNearbyState);
    run("TestWakeHullMaskIsCurrentFrameFootprint", TestWakeHullMaskIsCurrentFrameFootprint);
    run("TestSurfaceUsesWakeFlattenWithoutWakeFoamAeration", TestSurfaceUsesWakeFlattenWithoutWakeFoamAeration);
    run("TestBoatPhysicsAcceptsCustomOceanSurface", TestBoatPhysicsAcceptsCustomOceanSurface);
    run("TestSimpleSimulatorPreservesAirbornePitchRate", TestSimpleSimulatorPreservesAirbornePitchRate);
    run("TestVfxCommandsFeedWakeBuffer", TestVfxCommandsFeedWakeBuffer);
    run("TestKeyWestAppearanceProfileDefaults", TestKeyWestAppearanceProfileDefaults);
    run("TestCalmBuildsVisibleLongSwell", TestCalmBuildsVisibleLongSwell);
    run("TestDeepOceanBuildsHighOpenOceanWaves", TestDeepOceanBuildsHighOpenOceanWaves);
    run("TestKeyWestPaletteSeparatesSandChannelsAndSeagrass", TestKeyWestPaletteSeparatesSandChannelsAndSeagrass);
    std::cout << "CustomOcean tests passed\n";
    return 0;
}
