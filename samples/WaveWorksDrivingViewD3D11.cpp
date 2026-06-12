#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <applib/DeviceManager.h>
#include <nvrhi/nvrhi.h>
#include <waveworks/GFSDK_WaveWorks.h>

#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/BoatHullFactory.h"
#include "BoatPhysics/BoatWaterVfx.h"
#include "BoatPhysics/OpenWaterWaveSurface.h"
#include "BoatPhysics/SimpleBoatSimulator.h"
#include "BoatPhysics/WaveWorksInterop.h"

#include "main_state.h"
#include "ocean_renderer.h"
#include "sky_renderer.h"

#include <WaveWorksBoatPS_dx.h>
#include <WaveWorksBoatVS_dx.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace BoatPhysics;

namespace {

constexpr float kPhysicsDt = 1.0f / 90.0f;
constexpr char kWindowTitle[] = "ColaCowboy2 WaveWorks Driving View (D3D11)";

struct BoatVertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b, a;
    float u, v;
};

struct BoatVsCBuffer {
    gfsdk_float4x4 worldToClip;
};

struct VisualVertex {
    Vec3 localPosition = Vec3::Zero();
    Vec3 localNormal = Vec3::Up();
    std::uint8_t r = 220;
    std::uint8_t g = 220;
    std::uint8_t b = 220;
};

struct VisualTriangle {
    int a = 0;
    int b = 0;
    int c = 0;
};

struct VisualMesh {
    std::vector<VisualVertex> vertices;
    std::vector<VisualTriangle> triangles;

    bool IsValid() const {
        return !vertices.empty() && !triangles.empty();
    }
};

enum class FoamPatchKind {
    TransomPlume,
    KelvinArm,
    Transverse,
    Splash
};

struct FoamPatch {
    Vec3 center = Vec3::Zero();
    Vec3 forward = Vec3::Forward();
    Vec3 right = Vec3::Right();
    float halfWidth = 0.4f;
    float halfLength = 1.0f;
    float age = 0.0f;
    float lifetime = 3.0f;
    float alpha = 0.5f;
    std::uint32_t seed = 0;
    FoamPatchKind kind = FoamPatchKind::TransomPlume;
};

struct SprayParticle {
    Vec3 position = Vec3::Zero();
    Vec3 velocity = Vec3::Zero();
    float age = 0.0f;
    float lifetime = 1.0f;
    float radius = 0.18f;
    float alpha = 0.5f;
};

struct WakeTrailSample {
    Vec3 stern = Vec3::Zero();
    Vec3 forward = Vec3::Forward();
    Vec3 right = Vec3::Right();
    float speed = 0.0f;
    float froude = 0.0f;
    float age = 0.0f;
};

#if defined(BOATPHYSICS_ASSET_ROOT)
std::filesystem::path AssetRootPath() {
    return std::filesystem::path(BOATPHYSICS_ASSET_ROOT);
}
#else
std::filesystem::path AssetRootPath() {
    return std::filesystem::current_path() / "assets";
}
#endif

gfsdk_float3 ToGF(const Vec3& value) {
    return gfsdk_make_float3(value.x, value.y, value.z);
}

Vec3 BoatToWaveWorksWorld(const Vec3& value) {
    // Boat/game-facing code is Y-up. WaveWorks' internal quadtree/shader space
    // stores the ocean plane in X/Y and height in Z, so only WaveWorks sampling
    // needs this bridge: app (x, y-up, z) -> WaveWorks internal (x, z, y).
    return Vec3(value.x, value.z, value.y);
}

float StableHash01(float value) {
    const float hashed = std::sin(value * 12.9898f + 78.233f) * 43758.5453f;
    return hashed - std::floor(hashed);
}

gfsdk_float4x4 CameraWorldToClipForSampleShaders(const FPSCamera& camera) {
    const gfsdk_float4x4 view = camera.GetWorldToView();
    const gfsdk_float4x4 projection = camera.GetProjection();

    // Match OceanRenderer: app-facing camera space is Y-up, but WaveWorks
    // quadtree/ocean shaders are Z-up internally, so rows 2 and 3 are swapped
    // before projection.
    const gfsdk_float4x4 waveWorksView = {
        view._11, view._12, view._13, view._14,
        view._31, view._32, view._33, view._34,
        view._21, view._22, view._23, view._24,
        view._41, view._42, view._43, view._44
    };
    return projection * waveWorksView;
}

float QuarterBeamX(const VisualMesh& mesh, bool forwardQuarter) {
    if (mesh.vertices.size() < 4) {
        return 0.0f;
    }

    float minZ = mesh.vertices.front().localPosition.z;
    float maxZ = mesh.vertices.front().localPosition.z;
    for (const VisualVertex& vertex : mesh.vertices) {
        minZ = std::min(minZ, vertex.localPosition.z);
        maxZ = std::max(maxZ, vertex.localPosition.z);
    }

    const float length = maxZ - minZ;
    if (length <= 1.0e-4f) {
        return 0.0f;
    }

    const float cutoff = forwardQuarter
        ? maxZ - length * 0.25f
        : minZ + length * 0.25f;
    bool found = false;
    float minX = 0.0f;
    float maxX = 0.0f;
    for (const VisualVertex& vertex : mesh.vertices) {
        const Vec3& p = vertex.localPosition;
        const bool inQuarter = forwardQuarter ? p.z >= cutoff : p.z <= cutoff;
        if (!inQuarter) {
            continue;
        }

        if (!found) {
            minX = p.x;
            maxX = p.x;
            found = true;
        } else {
            minX = std::min(minX, p.x);
            maxX = std::max(maxX, p.x);
        }
    }

    return found ? maxX - minX : 0.0f;
}

void EnsureVisualMeshBowFacesPositiveZ(VisualMesh& mesh) {
    const float aftBeam = QuarterBeamX(mesh, false);
    const float forwardBeam = QuarterBeamX(mesh, true);
    if (aftBeam <= 0.05f || forwardBeam <= aftBeam * 1.08f) {
        return;
    }

    for (VisualVertex& vertex : mesh.vertices) {
        vertex.localPosition.z = -vertex.localPosition.z;
    }
    for (VisualTriangle& triangle : mesh.triangles) {
        std::swap(triangle.b, triangle.c);
    }
}

void RecomputeVisualMeshNormals(VisualMesh& mesh) {
    for (VisualVertex& vertex : mesh.vertices) {
        vertex.localNormal = Vec3::Zero();
    }

    for (const VisualTriangle& triangle : mesh.triangles) {
        if (triangle.a < 0 || triangle.b < 0 || triangle.c < 0 ||
            triangle.a >= static_cast<int>(mesh.vertices.size()) ||
            triangle.b >= static_cast<int>(mesh.vertices.size()) ||
            triangle.c >= static_cast<int>(mesh.vertices.size())) {
            continue;
        }

        VisualVertex& a = mesh.vertices[static_cast<std::size_t>(triangle.a)];
        VisualVertex& b = mesh.vertices[static_cast<std::size_t>(triangle.b)];
        VisualVertex& c = mesh.vertices[static_cast<std::size_t>(triangle.c)];
        const Vec3 normal = NormalizeOr(
            Cross(b.localPosition - a.localPosition, c.localPosition - a.localPosition),
            Vec3::Up());
        a.localNormal += normal;
        b.localNormal += normal;
        c.localNormal += normal;
    }

    for (VisualVertex& vertex : mesh.vertices) {
        vertex.localNormal = NormalizeOr(vertex.localNormal, Vec3::Up());
    }
}

VisualMesh LoadVisualMesh(const std::filesystem::path& path) {
    VisualMesh mesh;
    std::ifstream file(path);
    if (!file) {
        return mesh;
    }

    std::string line;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }

        std::istringstream in(line);
        std::string tag;
        in >> tag;
        if (tag == "v") {
            float x = 0.0f;
            float y = 0.0f;
            float z = 0.0f;
            int r = 220;
            int g = 220;
            int b = 220;
            if (in >> x >> y >> z >> r >> g >> b) {
                VisualVertex vertex;
                vertex.localPosition = Vec3(x, y, z);
                vertex.r = static_cast<std::uint8_t>(std::clamp(r, 0, 255));
                vertex.g = static_cast<std::uint8_t>(std::clamp(g, 0, 255));
                vertex.b = static_cast<std::uint8_t>(std::clamp(b, 0, 255));
                mesh.vertices.push_back(vertex);
            }
        } else if (tag == "f") {
            int a = 0;
            int b = 0;
            int c = 0;
            if (in >> a >> b >> c && a >= 0 && b >= 0 && c >= 0) {
                mesh.triangles.push_back(VisualTriangle{a, b, c});
            }
        }
    }

    mesh.triangles.erase(
        std::remove_if(
            mesh.triangles.begin(),
            mesh.triangles.end(),
            [&](const VisualTriangle& tri) {
                return tri.a >= static_cast<int>(mesh.vertices.size()) ||
                       tri.b >= static_cast<int>(mesh.vertices.size()) ||
                       tri.c >= static_cast<int>(mesh.vertices.size()) ||
                       tri.a == tri.b ||
                       tri.b == tri.c ||
                       tri.a == tri.c;
            }),
        mesh.triangles.end());

    EnsureVisualMeshBowFacesPositiveZ(mesh);
    RecomputeVisualMeshNormals(mesh);
    return mesh;
}

WindSeaPreset MakeMinimalVisualInspectionSeaPreset(std::uint32_t seed) {
    WindSeaPreset sea = MakeOpenWaterSeaPreset(
        OpenWaterSeaStatePreset::Calm,
        Vec3(-0.28f, 0.0f, -1.0f),
        seed);

    sea.windSpeed = 2.2f;
    sea.significantWaveHeight = 0.10f;
    sea.componentCount = 4;
    sea.shortWaveFraction = 0.0f;
    sea.peakWavelengthScale = 1.15f;
    sea.directionalSpreadDegrees = 24.0f;
    sea.spectralPeakEnhancement = 2.0f;
    sea.crestSharpness = 0.0f;
    sea.swellHeight = 0.04f;
    sea.swellWavelength = 68.0f;
    sea.swellDirection = Vec3(-0.18f, 0.0f, -1.0f);
    sea.swellComponentCount = 1;
    sea.swellDirectionalSpreadDegrees = 6.0f;
    sea.swellSteepness = 0.12f;
    sea.swellCrestSharpness = 0.0f;
    sea.crestAerationSlopeStart = 0.90f;
    sea.crestAerationSlopeFull = 1.0f;
    sea.crestAerationHeightStart = 1.0f;
    sea.crestAerationHeightFull = 1.5f;
    sea.crestAerationScale = 0.0f;
    sea.aerationDepthScale = 0.25f;
    return sea;
}

WaveWorksInteropConfig MakeOffshorePerformanceWaveWorksConfig() {
    WindSeaPreset sea = MakeMinimalVisualInspectionSeaPreset(1337);

    WaveWorksInteropConfig config = MakeWaveWorksInteropConfig(sea);
    config.simulation.useBeaufortScale = false;
    config.windWaves.baseWindSpeed = 2.0f;
    config.windWaves.baseAmplitudeMultiplier = 0.08f;
    config.windWaves.baseSmallWavesCutoffLength = 8.0f;
    config.windWaves.baseSmallWavesCutoffPower = 1.0f;
    config.windWaves.swellWindSpeed = 0.7f;
    config.windWaves.swellFetchKm = 40.0f;
    config.windWaves.swellSmallWavesCutoffLength = 36.0f;
    config.windWaves.swellAmplitudeMultiplier = 0.08f;
    config.windWaves.lateralMultiplier = 0.08f;
    config.windWaves.uvWarpingAmplitude = 0.004f;
    config.windWaves.uvWarpingFrequency = 0.75f;
    config.windWaves.foamWhitecapsThreshold = 0.96f;
    config.windWaves.foamGenerationThreshold = 0.90f;
    config.windWaves.foamGenerationAmount = 0.0f;
    config.windWaves.foamDissipationSpeed = 0.85f;
    config.windWaves.foamFalloffSpeed = 0.900f;

    config.localWaves.amplitudeMultiplier = 0.24f;
    config.localWaves.lateralMultiplier = 0.18f;
    config.localWaves.foamWhitecapsThreshold = 0.90f;
    config.localWaves.foamGenerationThreshold = 0.86f;
    config.localWaves.foamGenerationAmount = 0.010f;
    config.localWaves.foamDissipationSpeed = 0.75f;
    config.localWaves.foamFalloffSpeed = 0.60f;
    config.localWaves.domainSizeMeters = 260.0f;
    config.localWaves.gridSize = 64;
    config.simulation.useExtremeDetail = false;
    config.simulation.enableCpuTimers = false;
    config.simulation.enableGpuTimers = false;
    config.quadtree.cellCount = 24;
    config.quadtree.minPatchLength = 12.0f;
    config.quadtree.maxEdgeLength = 36.0f;
    config.quadtree.maxLodNumber = 8;
    return config;
}

BoatWaterVfxProfile MakeWaveWorksBoatWaterVfxProfile() {
    BoatWaterVfxProfile profile;
    profile.nearDetailedRange = 70.0f;
    profile.midDetailedRange = 130.0f;
    profile.farRange = 240.0f;
    profile.lowLodWakeStartRange = 30.0f;
    profile.maxFoamPatches = 8;
    profile.maxSprayParticles = 4;
    profile.maxRipplePatches = 8;
    profile.maxFrameCommands = 18;
    profile.bow.scale = 0.10f;
    profile.wash.scale = 0.05f;
    profile.propeller.scale = 0.07f;
    profile.ripple.scale = 0.08f;
    profile.dynamicFoam.scale = 0.03f;
    profile.dynamicDisturbance.scale = 0.07f;
    return profile;
}

void FillMainStateFromInterop(MainState& state, const WaveWorksInteropConfig& config) {
    state.OceanWindSimulationParameters = MakeGFSDKWindWaveParameters(config.windWaves);
    state.OceanWindSimulationSettings = MakeGFSDKWindWaveSettings(config.simulation);
    state.OceanLocalSimulationParameters = MakeGFSDKLocalWaveParameters(config.localWaves);
    state.OceanLocalSimulationSettings =
        MakeGFSDKLocalWaveSettings(config.simulation, config.localWaves);
    state.OceanQuadtreeParameters = MakeGFSDKQuadtreeParams(config.quadtree);

    state.bBoat = false;
    state.bRain = false;
    state.bRenderWater = true;
    state.bRenderSky = true;
    state.bUseDynamicSky = true;
    state.bSimulateWater = true;
    state.bRenderMarkers = false;
    state.bShowWindWavesSimulationStatistics = false;
    state.bShowLocalWavesSimulationStatistics = false;
    state.bForceKick = true;
    // Keep the rendered WaveWorks staging cursor current before the boat pass samples readback.
    // This is the correct validation mode for making sure physics follows the visible ocean.
    state.SyncMode = SynchronizationMode_RenderOnly;
    state.iReadbackUsage = 0;
    state.fSunAngle = 20.0f;
    state.fSunIntensity = 1.1f;
    state.fBeckmannRoughness = 0.00001f;
    state.fTessellationAmount = 0.55f;
    state.fTessellationOffset = 0.0f;
}

class WaveWorksReadbackWaterSurface final : public IWaterSurface {
public:
    WaveWorksReadbackWaterSurface(MainState* state, const IWaterSurface* fallback)
        : state_(state)
        , fallback_(fallback) {}

    void BeginFrame() {
        windReadbackReady_ = AdvanceWindPipeline();
        localReadbackReady_ = AdvanceLocalPipeline();
        samplesThisFrame_ = 0;
        fallbackSamplesThisFrame_ = 0;
    }

    WaterSample Sample(const Vec3& worldPosition) const override {
        ++samplesThisFrame_;
        WaterSample sample = fallback_ ? fallback_->Sample(worldPosition) : WaterSample{};
        sample.windVelocity = fallback_ ? sample.windVelocity : Vec3::Zero();

        float height = 0.0f;
        if (!SampleWaveWorksHeight(worldPosition.x, worldPosition.z, height)) {
            ++fallbackSamplesThisFrame_;
            return sample;
        }

        const float spacing = 0.75f;
        float hx = height;
        float hz = height;
        (void)SampleWaveWorksHeight(worldPosition.x + spacing, worldPosition.z, hx);
        (void)SampleWaveWorksHeight(worldPosition.x, worldPosition.z + spacing, hz);

        sample.height = height;
        sample.normal = NormalizeOr(
            Vec3(-(hx - height) / spacing, 1.0f, -(hz - height) / spacing),
            Vec3::Up());
        sample.aeration = EstimateAeration(sample.normal);
        return sample;
    }

    bool HasReadback() const {
        return windReadbackReady_ || localReadbackReady_;
    }

    std::uint64_t GetSamplesThisFrame() const {
        return samplesThisFrame_;
    }

    std::uint64_t GetFallbackSamplesThisFrame() const {
        return fallbackSamplesThisFrame_;
    }

private:
    bool AdvanceWindPipeline() {
        if (!state_ || !state_->hOceanWindSimulation) {
            return false;
        }

        uint64_t stagingCursor = GFSDK_WaveWorks_InvalidKickID;
        for (int i = 0; i < 2; ++i) {
            const gfsdk_wwresult result =
                GFSDK_WaveWorks_Wind_Waves_Simulation_AdvanceStagingCursor(
                    state_->hOceanWindSimulation,
                    false);
            if (result != gfsdk_wwresult_OK) {
                break;
            }
        }
        if (GFSDK_WaveWorks_Wind_Waves_Simulation_GetStagingCursor(
                state_->hOceanWindSimulation,
                &stagingCursor) == gfsdk_wwresult_NONE) {
            return false;
        }

        uint64_t readbackCursor = GFSDK_WaveWorks_InvalidKickID;
        bool ready = GFSDK_WaveWorks_Wind_Waves_Simulation_GetReadbackCursor(
            state_->hOceanWindSimulation,
            &readbackCursor) == gfsdk_wwresult_OK;

        for (int i = 0; i < 1; ++i) {
            const gfsdk_wwresult result =
                GFSDK_WaveWorks_Wind_Waves_Simulation_AdvanceReadbackCursor(
                    state_->hOceanWindSimulation,
                    false);
            if (result != gfsdk_wwresult_OK) {
                break;
            }
            ready = true;
        }

        if (GFSDK_WaveWorks_Wind_Waves_Simulation_GetReadbackCursor(
                state_->hOceanWindSimulation,
                &readbackCursor) == gfsdk_wwresult_OK) {
            state_->iLastWindSimulationReadbackKickID = readbackCursor;
            state_->iWindSimulationReadbackLatency =
                static_cast<int32_t>(state_->iLastWindSimulationKickID - readbackCursor);
            ready = true;
        }
        return ready;
    }

    bool AdvanceLocalPipeline() {
        if (!state_ || !state_->hOceanLocalSimulation) {
            return false;
        }

        uint64_t stagingCursor = GFSDK_WaveWorks_InvalidKickID;
        for (int i = 0; i < 2; ++i) {
            const gfsdk_wwresult result =
                GFSDK_WaveWorks_Local_Waves_Simulation_AdvanceStagingCursor(
                    state_->hOceanLocalSimulation,
                    false);
            if (result != gfsdk_wwresult_OK) {
                break;
            }
        }
        if (GFSDK_WaveWorks_Local_Waves_Simulation_GetStagingCursor(
                state_->hOceanLocalSimulation,
                &stagingCursor) == gfsdk_wwresult_NONE) {
            return false;
        }

        uint64_t readbackCursor = GFSDK_WaveWorks_InvalidKickID;
        bool ready = GFSDK_WaveWorks_Local_Waves_Simulation_GetReadbackCursor(
            state_->hOceanLocalSimulation,
            &readbackCursor) == gfsdk_wwresult_OK;

        for (int i = 0; i < 1; ++i) {
            const gfsdk_wwresult result =
                GFSDK_WaveWorks_Local_Waves_Simulation_AdvanceReadbackCursor(
                    state_->hOceanLocalSimulation,
                    false);
            if (result != gfsdk_wwresult_OK) {
                break;
            }
            ready = true;
        }

        if (GFSDK_WaveWorks_Local_Waves_Simulation_GetReadbackCursor(
                state_->hOceanLocalSimulation,
                &readbackCursor) == gfsdk_wwresult_OK) {
            state_->iLastLocalSimulationReadbackKickID = readbackCursor;
            state_->iLocalSimulationReadbackLatency =
                static_cast<int32_t>(state_->iLastLocalSimulationKickID - readbackCursor);
            ready = true;
        }
        return ready;
    }

    bool QueryDisplacement(const gfsdk_float2& point, gfsdk_float4& displacement) const {
        displacement = gfsdk_make_float4(0.0f, 0.0f, 0.0f, 0.0f);
        bool ok = false;

        if (windReadbackReady_ && state_ && state_->hOceanWindSimulation) {
            gfsdk_float4 wind = gfsdk_make_float4(0.0f, 0.0f, 0.0f, 0.0f);
            if (GFSDK_WaveWorks_Wind_Waves_Simulation_GetDisplacements(
                    state_->hOceanWindSimulation,
                    &point,
                    &wind,
                    1,
                    false) == gfsdk_wwresult_OK) {
                displacement += wind;
                ok = true;
            }
        }

        if (localReadbackReady_ && state_ && state_->hOceanLocalSimulation) {
            gfsdk_float4 local = gfsdk_make_float4(0.0f, 0.0f, 0.0f, 0.0f);
            if (GFSDK_WaveWorks_Local_Waves_Simulation_GetDisplacements(
                    state_->hOceanLocalSimulation,
                    &point,
                    &local,
                    1,
                    false) == gfsdk_wwresult_OK) {
                displacement += local;
                ok = true;
            }
        }

        return ok && std::isfinite(displacement.z);
    }

    bool SampleWaveWorksHeight(float worldX, float worldZ, float& height) const {
        if (!state_ || (!windReadbackReady_ && !localReadbackReady_)) {
            return false;
        }

        gfsdk_float2 point = gfsdk_make_float2(worldX, worldZ);
        gfsdk_float4 displacement;
        if (!QueryDisplacement(point, displacement)) {
            return false;
        }

        // WaveWorks displacement is not purely vertical. Query once more at the approximate
        // undisplaced point so hull physics samples close to the same displaced surface the shader renders.
        point.x = worldX - displacement.x;
        point.y = worldZ - displacement.y;
        if (!QueryDisplacement(point, displacement)) {
            return false;
        }

        height = state_->OceanQuadtreeParameters.mean_sea_level + displacement.z;
        return std::isfinite(height);
    }

    static float EstimateAeration(const Vec3& normal) {
        const float slope = Length(Vec3(normal.x, 0.0f, normal.z)) / std::max(normal.y, 0.15f);
        return SmoothStep(0.25f, 0.80f, slope);
    }

    MainState* state_ = nullptr;
    const IWaterSurface* fallback_ = nullptr;
    bool windReadbackReady_ = false;
    bool localReadbackReady_ = false;
    mutable std::uint64_t samplesThisFrame_ = 0;
    mutable std::uint64_t fallbackSamplesThisFrame_ = 0;
};

void AddTriangle(
    std::vector<BoatVertex>& vertices,
    const RigidBodyState& body,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const Vec3& color,
    float alpha = 1.0f) {
    const Vec3 normal = NormalizeOr(Cross(b - a, c - a), Vec3::Up());
    const Vec3 worldNormal = body.orientation.Rotate(normal);
    const std::array<Vec3, 3> points = { a, b, c };
    for (const Vec3& point : points) {
        const Vec3 world = body.position + body.orientation.Rotate(point);
        const Vec3 renderWorld = BoatToWaveWorksWorld(world);
        const Vec3 renderNormal = NormalizeOr(BoatToWaveWorksWorld(worldNormal), Vec3(0.0f, 0.0f, 1.0f));
        vertices.push_back({
            renderWorld.x, renderWorld.y, renderWorld.z,
            renderNormal.x, renderNormal.y, renderNormal.z,
            color.x, color.y, color.z, alpha,
            0.0f, 0.0f
        });
    }
}

void AddVisualTriangle(
    std::vector<BoatVertex>& vertices,
    const RigidBodyState& body,
    const VisualVertex& a,
    const VisualVertex& b,
    const VisualVertex& c,
    const Vec3& colorA,
    const Vec3& colorB,
    const Vec3& colorC,
    float alpha = 1.0f) {
    const std::array<const VisualVertex*, 3> points = { &a, &b, &c };
    const std::array<Vec3, 3> colors = { colorA, colorB, colorC };
    for (std::size_t i = 0; i < points.size(); ++i) {
        const VisualVertex& vertex = *points[i];
        const Vec3 world = body.position + body.orientation.Rotate(vertex.localPosition);
        const Vec3 worldNormal =
            NormalizeOr(body.orientation.Rotate(vertex.localNormal), Vec3::Up());
        const Vec3 renderWorld = BoatToWaveWorksWorld(world);
        const Vec3 renderNormal =
            NormalizeOr(BoatToWaveWorksWorld(worldNormal), Vec3(0.0f, 0.0f, 1.0f));
        const Vec3& color = colors[i];
        vertices.push_back({
            renderWorld.x, renderWorld.y, renderWorld.z,
            renderNormal.x, renderNormal.y, renderNormal.z,
            color.x, color.y, color.z, alpha,
            0.0f, 0.0f
        });
    }
}

void AddWorldTriangle(
    std::vector<BoatVertex>& vertices,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const Vec3& color,
    float alpha) {
    const Vec3 normal = NormalizeOr(Cross(b - a, c - a), Vec3::Up());
    const Vec3 renderNormal = NormalizeOr(BoatToWaveWorksWorld(normal), Vec3(0.0f, 0.0f, 1.0f));
    const std::array<Vec3, 3> points = { a, b, c };
    for (const Vec3& point : points) {
        const Vec3 renderWorld = BoatToWaveWorksWorld(point);
        vertices.push_back({
            renderWorld.x, renderWorld.y, renderWorld.z,
            renderNormal.x, renderNormal.y, renderNormal.z,
            color.x, color.y, color.z, alpha
        });
    }
}

void AddWorldTriangleVariableAlpha(
    std::vector<BoatVertex>& vertices,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const Vec3& color,
    float alphaA,
    float alphaB,
    float alphaC) {
    const Vec3 normal = NormalizeOr(Cross(b - a, c - a), Vec3::Up());
    const Vec3 renderNormal = NormalizeOr(BoatToWaveWorksWorld(normal), Vec3(0.0f, 0.0f, 1.0f));
    const std::array<Vec3, 3> points = { a, b, c };
    const std::array<float, 3> alphas = { alphaA, alphaB, alphaC };
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Vec3 renderWorld = BoatToWaveWorksWorld(points[i]);
        vertices.push_back({
            renderWorld.x, renderWorld.y, renderWorld.z,
            renderNormal.x, renderNormal.y, renderNormal.z,
            color.x, color.y, color.z, alphas[i],
            0.0f, 0.0f
        });
    }
}

void AddWorldTriangleUvAlpha(
    std::vector<BoatVertex>& vertices,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const Vec3& color,
    float alphaA,
    float alphaB,
    float alphaC,
    const Vec3& uvA,
    const Vec3& uvB,
    const Vec3& uvC) {
    const Vec3 normal = NormalizeOr(Cross(b - a, c - a), Vec3::Up());
    const Vec3 renderNormal = NormalizeOr(BoatToWaveWorksWorld(normal), Vec3(0.0f, 0.0f, 1.0f));
    const std::array<Vec3, 3> points = { a, b, c };
    const std::array<float, 3> alphas = { alphaA, alphaB, alphaC };
    const std::array<Vec3, 3> uvs = { uvA, uvB, uvC };
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Vec3 renderWorld = BoatToWaveWorksWorld(points[i]);
        vertices.push_back({
            renderWorld.x, renderWorld.y, renderWorld.z,
            renderNormal.x, renderNormal.y, renderNormal.z,
            color.x, color.y, color.z, alphas[i],
            uvs[i].x, uvs[i].y
        });
    }
}

class BoatDriveRenderPass final : public IRenderPass {
public:
    BoatDriveRenderPass(DeviceManager* deviceManager, MainState* state)
        : IRenderPass(deviceManager)
        , state_(state)
        , preset_(MakeOffshore47DeepVPreset())
        , simulator_(preset_.simulatorConfig)
        , waveWorksWater_(state, &water_)
        , waterVfx_(MakeWaveWorksBoatWaterVfxProfile()) {
        hydro_.SetParams(preset_.hydroParams);
        hydro_.SetHullMesh(MakePlaningMonohullHull(preset_.hullDimensions));

        WindSeaPreset sea = MakeMinimalVisualInspectionSeaPreset(91);
        water_.BuildWindSea(sea);
        water_.SetWindVelocity(HorizontalWind(sea));

        RigidBodyState initial = preset_.initialState;
        initial.position = Vec3(0.0f, 0.0f, 0.0f);
        initial.position.y = water_.Sample(initial.position).height + 0.95f;
        initial.linearVelocity = Vec3::Zero();
        simulator_.Reset(initial);

        visualMesh_ = LoadVisualMesh(
            AssetRootPath() / "boats" / "meshy_model" / "boat_visual_lod.bvm");
        if (visualMesh_.IsValid()) {
            std::fprintf(
                stderr,
                "Loaded GLB-derived boat visual mesh: %zu vertices, %zu triangles\n",
                visualMesh_.vertices.size(),
                visualMesh_.triangles.size());
        } else {
            std::fprintf(stderr, "Using fallback wedge boat visual; GLB-derived BVM was not found\n");
        }
        foamPatches_.reserve(384);
        sprayParticles_.reserve(512);
        wakeTrail_.reserve(96);
    }

    bool Init() {
        device_ = GetDevice();
        nvrhi::CommandListParameters commandListParams;
        commandList_ = device_->createCommandList(commandListParams);
        commandList_->open();

        vertexShader_ = device_->createShader(
            nvrhi::ShaderDesc(nvrhi::ShaderType::SHADER_VERTEX),
            WaveWorksBoatVS_bytecode_dx,
            sizeof(WaveWorksBoatVS_bytecode_dx));
        pixelShader_ = device_->createShader(
            nvrhi::ShaderDesc(nvrhi::ShaderType::SHADER_PIXEL),
            WaveWorksBoatPS_bytecode_dx,
            sizeof(WaveWorksBoatPS_bytecode_dx));
        if (!vertexShader_ || !pixelShader_) {
            return false;
        }

        nvrhi::BufferDesc cbDesc;
        cbDesc.byteSize = sizeof(BoatVsCBuffer);
        cbDesc.isConstantBuffer = true;
        cbDesc.debugName = "Boat view-projection constant buffer";
        constantBuffer_ = device_->createBuffer(cbDesc);
        commandList_->beginTrackingBufferState(constantBuffer_, nvrhi::ResourceStates::COMMON);
        commandList_->endTrackingBufferState(constantBuffer_, nvrhi::ResourceStates::CONSTANT_BUFFER);

        nvrhi::BufferDesc vertexDesc;
        vertexDesc.byteSize = maxBoatVertices_ * sizeof(BoatVertex);
        vertexDesc.isVertexBuffer = true;
        vertexDesc.debugName = "Boat visual vertex buffer";
        vertexBuffer_ = device_->createBuffer(vertexDesc);
        commandList_->beginTrackingBufferState(vertexBuffer_, nvrhi::ResourceStates::COMMON);
        commandList_->endTrackingBufferState(vertexBuffer_, nvrhi::ResourceStates::VERTEX_BUFFER);

        vertexDesc.cpuAccess = nvrhi::CpuAccessMode::Write;
        vertexDesc.debugName = "Boat visual upload buffer";
        for (nvrhi::BufferHandle& uploadBuffer : uploadBuffers_) {
            uploadBuffer = device_->createBuffer(vertexDesc);
            if (!uploadBuffer) {
                return false;
            }
        }

        nvrhi::VertexAttributeDesc layout[] = {
            { "POSITION", nvrhi::Format::RGB32_FLOAT, 1, 0, 0, 48, false },
            { "NORMAL", nvrhi::Format::RGB32_FLOAT, 1, 0, 12, 48, false },
            { "COLOR", nvrhi::Format::RGBA32_FLOAT, 1, 0, 24, 48, false },
            { "TEXCOORD", nvrhi::Format::RG32_FLOAT, 1, 0, 40, 48, false },
        };
        inputLayout_ = device_->createInputLayout(layout, 4, vertexShader_);

        nvrhi::BindingLayoutDesc bindingLayoutDesc;
        bindingLayoutDesc.VS = { { 0, nvrhi::ResourceType::VolatileConstantBuffer, 0 } };
        bindingLayout_ = device_->createBindingLayout(bindingLayoutDesc);

        nvrhi::BindingSetDesc bindingSetDesc;
        bindingSetDesc.VS = { nvrhi::BindingSetItem::ConstantBuffer(0, constantBuffer_) };
        bindingSet_ = device_->createBindingSet(bindingSetDesc, bindingLayout_);

        nvrhi::TextureDesc proxyTargetDesc;
        proxyTargetDesc.width = backBufferWidth_;
        proxyTargetDesc.height = backBufferHeight_;
        proxyTargetDesc.sampleCount = sampleCount_;
        proxyTargetDesc.format = nvrhi::Format::RGBA8_UNORM;
        proxyTargetDesc.isRenderTarget = true;
        proxyTargetDesc.debugName = "Boat init-time proxy target";
        initRenderTarget_ = device_->createTexture(proxyTargetDesc);

        nvrhi::FramebufferDesc framebufferDesc;
        framebufferDesc.addColorAttachment(initRenderTarget_, 0, 0);
        if (state_->hDepthBufferTexture) {
            framebufferDesc.setDepthAttachment(state_->hDepthBufferTexture, 0, 0);
        }
        initFramebuffer_ = device_->createFramebuffer(framebufferDesc);

        nvrhi::BlendState opaqueBlendState;

        nvrhi::BlendState translucentBlendState;
        translucentBlendState.blendEnable[0] = true;
        translucentBlendState.srcBlend[0] = nvrhi::BlendState::BLEND_SRC_ALPHA;
        translucentBlendState.destBlend[0] = nvrhi::BlendState::BLEND_INV_SRC_ALPHA;
        translucentBlendState.blendOp[0] = nvrhi::BlendState::BLEND_OP_ADD;
        translucentBlendState.srcBlendAlpha[0] = nvrhi::BlendState::BLEND_ONE;
        translucentBlendState.destBlendAlpha[0] = nvrhi::BlendState::BLEND_INV_SRC_ALPHA;
        translucentBlendState.blendOpAlpha[0] = nvrhi::BlendState::BLEND_OP_ADD;

        nvrhi::DepthStencilState depthState;
        depthState.depthEnable = true;
        depthState.depthWriteMask = nvrhi::DepthStencilState::DEPTH_WRITE_MASK_ALL;
        depthState.depthFunc = nvrhi::DepthStencilState::COMPARISON_LESS_EQUAL;

        nvrhi::DepthStencilState translucentDepthState = depthState;
        translucentDepthState.depthWriteMask = nvrhi::DepthStencilState::DEPTH_WRITE_MASK_ZERO;

        nvrhi::RasterState rasterState;
        rasterState.fillMode = nvrhi::RasterState::FILL_SOLID;
        rasterState.cullMode = nvrhi::RasterState::CULL_NONE;
        rasterState.depthClipEnable = true;

        nvrhi::RenderState renderState;
        renderState.blendState = opaqueBlendState;
        renderState.depthStencilState = depthState;
        renderState.rasterState = rasterState;

        nvrhi::GraphicsPipelineDesc pipelineDesc;
        pipelineDesc.VS = vertexShader_;
        pipelineDesc.PS = pixelShader_;
        pipelineDesc.inputLayout = inputLayout_;
        pipelineDesc.bindingLayouts = { bindingLayout_ };
        pipelineDesc.primType = nvrhi::PrimitiveType::TRIANGLE_LIST;
        pipelineDesc.renderState = renderState;
        pipeline_ = device_->createGraphicsPipeline(pipelineDesc, initFramebuffer_);
        if (!pipeline_) {
            return false;
        }

        nvrhi::RenderState translucentRenderState = renderState;
        translucentRenderState.blendState = translucentBlendState;
        translucentRenderState.depthStencilState = translucentDepthState;
        pipelineDesc.renderState = translucentRenderState;
        waterEffectsPipeline_ = device_->createGraphicsPipeline(pipelineDesc, initFramebuffer_);
        if (!waterEffectsPipeline_) {
            return false;
        }

        commandList_->close();
        device_->executeCommandList(commandList_);
        return true;
    }

    void Shutdown() {
        framebuffers_.clear();
        initFramebuffer_ = nullptr;
        initRenderTarget_ = nullptr;
        waterEffectsPipeline_ = nullptr;
        pipeline_ = nullptr;
        bindingSet_ = nullptr;
        bindingLayout_ = nullptr;
        inputLayout_ = nullptr;
        vertexShader_ = nullptr;
        pixelShader_ = nullptr;
        constantBuffer_ = nullptr;
        vertexBuffer_ = nullptr;
        for (nvrhi::BufferHandle& uploadBuffer : uploadBuffers_) {
            uploadBuffer = nullptr;
        }
    }

    bool KeyboardUpdate(int key, int /*scancode*/, int action, int /*mods*/) override {
        const bool pressed = action != GLFW_RELEASE;
        switch (key) {
        case GLFW_KEY_W: keyForward_ = pressed; return true;
        case GLFW_KEY_S: keyReverse_ = pressed; return true;
        case GLFW_KEY_A: keyLeft_ = pressed; return true;
        case GLFW_KEY_D: keyRight_ = pressed; return true;
        case GLFW_KEY_Q: keyTrimDown_ = pressed; return true;
        case GLFW_KEY_E: keyTrimUp_ = pressed; return true;
        case GLFW_KEY_T:
            if (action == GLFW_PRESS) {
                testDriveEnabled_ = !testDriveEnabled_;
                return true;
            }
            break;
        case GLFW_KEY_R:
            if (action == GLFW_PRESS) {
                ResetBoat();
                return true;
            }
            break;
        default:
            break;
        }
        return false;
    }

    bool MouseButtonUpdate(int button, int action, int /*mods*/) override {
        if (button != GLFW_MOUSE_BUTTON_RIGHT) {
            return false;
        }
        rightMouseDown_ = action != GLFW_RELEASE;
        hasLastMouse_ = false;
        return true;
    }

    bool MousePosUpdate(double xpos, double ypos) override {
        if (!rightMouseDown_) {
            return false;
        }
        if (hasLastMouse_) {
            const float dx = static_cast<float>(xpos - lastMouseX_);
            const float dy = static_cast<float>(ypos - lastMouseY_);
            cameraYawOffset_ -= dx * 0.0045f;
            cameraPitch_ = Clamp(cameraPitch_ + dy * 0.0030f, Radians(6.0f), Radians(38.0f));
        }
        lastMouseX_ = xpos;
        lastMouseY_ = ypos;
        hasLastMouse_ = true;
        return true;
    }

    bool MouseScrollUpdate(double /*xoffset*/, double yoffset) override {
        cameraDistance_ = Clamp(cameraDistance_ - static_cast<float>(yoffset) * 1.5f, 10.0f, 42.0f);
        return true;
    }

    void Animate(float elapsedTimeSeconds) override {
        const float frameDt = std::min(elapsedTimeSeconds, 0.05f);
        physicsAccumulator_ += frameDt;
        UpdateLocalWaveDomain(simulator_.GetState().position);
        waveWorksWater_.BeginFrame();

        const float speed = Length(ProjectOnPlane(simulator_.GetState().linearVelocity, Vec3::Up()));
        const bool manualThrottle = keyForward_ || keyReverse_;
        if (testDriveEnabled_ && !manualThrottle) {
            constexpr float kInspectionTargetSpeed = 9.0f;
            input_.throttle = speed < kInspectionTargetSpeed ? 0.38f : 0.03f;
        } else {
            input_.throttle = (keyForward_ ? 1.0f : 0.0f) + (keyReverse_ ? -0.55f : 0.0f);
        }
        input_.steering = (keyRight_ ? 1.0f : 0.0f) + (keyLeft_ ? -1.0f : 0.0f);
        manualTrimOffset_ += (keyTrimUp_ ? 1.0f : 0.0f) * frameDt * 0.45f;
        manualTrimOffset_ -= (keyTrimDown_ ? 1.0f : 0.0f) * frameDt * 0.45f;
        manualTrimOffset_ = Clamp(manualTrimOffset_, -0.22f, 0.22f);

        const float planingTrim = 0.025f + 0.070f * SmoothStep(11.0f, 26.0f, speed);
        input_.trim = Clamp(planingTrim + manualTrimOffset_, -0.20f, 0.32f);

        int steps = 0;
        while (physicsAccumulator_ >= kPhysicsDt && steps < 6) {
            waterTime_ += kPhysicsDt;
            water_.SetTime(waterTime_);
            simulator_.Step(hydro_, input_, kPhysicsDt, waveWorksWater_);
            physicsAccumulator_ -= kPhysicsDt;
            ++steps;
        }

        UpdateVisualEffects(frameDt);
        UpdateCamera();
        UpdateTelemetry(frameDt);
    }

    void Render(nvrhi::ITexture* renderTarget, uint32_t swapChainIndex) override {
        std::vector<BoatVertex> vertices;
        vertices.reserve(maxBoatVertices_);
        BuildBoatVisual(vertices);
        const std::size_t hullVertexCount = vertices.size();
        if (vertices.empty() || hullVertexCount > maxBoatVertices_) {
            return;
        }

        AddWaterEffectVisual(vertices, maxBoatVertices_);
        const std::size_t totalVertexCount = vertices.size();
        const std::size_t effectVertexCount = totalVertexCount - hullVertexCount;

        commandList_->open();
        nvrhi::FramebufferHandle framebuffer = GetFramebuffer(renderTarget, swapChainIndex);

        commandList_->beginTrackingTextureState(
            renderTarget,
            nvrhi::AllSubresources,
            nvrhi::ResourceStates::RENDER_TARGET);
        if (state_->hDepthBufferTexture) {
            commandList_->beginTrackingTextureState(
                state_->hDepthBufferTexture,
                nvrhi::AllSubresources,
                nvrhi::ResourceStates::DEPTH_WRITE);
        }
        commandList_->beginTrackingBufferState(constantBuffer_, nvrhi::ResourceStates::CONSTANT_BUFFER);
        commandList_->beginTrackingBufferState(vertexBuffer_, nvrhi::ResourceStates::VERTEX_BUFFER);

        BoatVsCBuffer constants;
        constants.worldToClip = CameraWorldToClipForSampleShaders(state_->Camera);
        commandList_->writeBuffer(constantBuffer_, &constants, sizeof(constants));

        BoatVertex* uploadData = static_cast<BoatVertex*>(
            device_->mapBuffer(uploadBuffers_[uploadBufferIndex_], nvrhi::CpuAccessMode::Write));
        std::memcpy(uploadData, vertices.data(), vertices.size() * sizeof(BoatVertex));
        device_->unmapBuffer(uploadBuffers_[uploadBufferIndex_]);
        commandList_->copyBuffer(
            vertexBuffer_,
            0,
            uploadBuffers_[uploadBufferIndex_],
            0,
            vertices.size() * sizeof(BoatVertex));
        uploadBufferIndex_ = (uploadBufferIndex_ + 1) % uploadBuffers_.size();

        nvrhi::Viewport viewport;
        viewport.maxX = static_cast<float>(backBufferWidth_);
        viewport.maxY = static_cast<float>(backBufferHeight_);

        nvrhi::Rect scissor;
        scissor.maxX = backBufferWidth_;
        scissor.maxY = backBufferHeight_;

        nvrhi::GraphicsState graphicsState;
        graphicsState.pipeline = pipeline_;
        graphicsState.framebuffer = framebuffer;
        graphicsState.bindings = { bindingSet_ };
        graphicsState.viewport.viewports = { viewport };
        graphicsState.viewport.scissorRects = { scissor };
        graphicsState.vertexBuffers.resize(1);
        graphicsState.vertexBuffers[0].buffer = vertexBuffer_;
        graphicsState.vertexBuffers[0].slot = 0;
        graphicsState.vertexBuffers[0].offset = 0;

        commandList_->setGraphicsState(graphicsState);
        if (hullVertexCount > 0) {
            nvrhi::DrawArguments hullDrawArgs;
            hullDrawArgs.vertexCount = static_cast<uint32_t>(hullVertexCount);
            hullDrawArgs.instanceCount = 1;
            commandList_->draw(hullDrawArgs);
        }

        if (effectVertexCount > 0 && waterEffectsPipeline_) {
            graphicsState.pipeline = waterEffectsPipeline_;
            commandList_->setGraphicsState(graphicsState);
            nvrhi::DrawArguments effectDrawArgs;
            effectDrawArgs.vertexCount = static_cast<uint32_t>(effectVertexCount);
            effectDrawArgs.instanceCount = 1;
            effectDrawArgs.startVertexLocation = static_cast<uint32_t>(hullVertexCount);
            commandList_->draw(effectDrawArgs);
        }

        commandList_->endTrackingBufferState(vertexBuffer_, nvrhi::ResourceStates::VERTEX_BUFFER);
        commandList_->endTrackingBufferState(constantBuffer_, nvrhi::ResourceStates::CONSTANT_BUFFER);
        if (state_->hDepthBufferTexture) {
            commandList_->endTrackingTextureState(
                state_->hDepthBufferTexture,
                nvrhi::AllSubresources,
                nvrhi::ResourceStates::DEPTH_WRITE);
        }
        commandList_->endTrackingTextureState(
            renderTarget,
            nvrhi::AllSubresources,
            nvrhi::ResourceStates::RENDER_TARGET);
        commandList_->close();
        device_->executeCommandList(commandList_);
    }

    void BackBufferResizing() override {
        framebuffers_.clear();
    }

    void BackBufferResized(uint32_t width, uint32_t height, uint32_t sampleCount) override {
        backBufferWidth_ = width;
        backBufferHeight_ = height;
        sampleCount_ = sampleCount;
        framebuffers_.clear();
    }

private:
    static Vec3 HorizontalWind(const WindSeaPreset& sea) {
        const Vec3 direction = NormalizeOr(ProjectOnPlane(sea.windDirection, Vec3::Up()), Vec3::Forward());
        return direction * sea.windSpeed;
    }

    void ResetBoat() {
        RigidBodyState state = preset_.initialState;
        state.position = Vec3::Zero();
        water_.SetTime(0.0f);
        state.position.y = water_.Sample(state.position).height + 0.95f;
        state.linearVelocity = Vec3::Zero();
        state.angularVelocity = Vec3::Zero();
        state.orientation = Quat::Identity();
        simulator_.Reset(state);
        hydro_.ResetDynamicState();
        waterTime_ = 0.0f;
        physicsAccumulator_ = 0.0f;
        manualTrimOffset_ = 0.0f;
        foamPatches_.clear();
        sprayParticles_.clear();
        wakeTrail_.clear();
        waterVfx_.Reset();
        if (state_) {
            state_->OceanLocalSimulationSettings.simulation_domain_center = gfsdk_make_float2(0.0f, 0.0f);
            state_->bNeedToUpdateLocalWavesSimulationProperties = true;
            state_->bNeedToResetLocalWavesSimulation = true;
        }
        localWakeSamplesAttempted_ = 0;
        localWakeSamplesEmitted_ = 0;
        localWakeSamplesClipped_ = 0;
        localWakeStrength_ = 0.0f;
        localWaveDistanceFromCenter_ = 0.0f;
        foamSpawnAccumulator_ = 0.0f;
        spraySpawnAccumulator_ = 0.0f;
        splashCooldown_ = 0.0f;
        hasLastWakeStern_ = false;
    }

    float Random01() {
        visualRng_ = visualRng_ * 1664525u + 1013904223u;
        return static_cast<float>((visualRng_ >> 8) & 0x00FFFFFFu) / 16777215.0f;
    }

    float RandomSigned() {
        return Random01() * 2.0f - 1.0f;
    }

    void AddFoamPatch(
        const Vec3& center,
        const Vec3& forward,
        float halfWidth,
        float halfLength,
        float lifetime,
        float alpha,
        FoamPatchKind kind = FoamPatchKind::TransomPlume) {
        if (foamPatches_.size() >= 180) {
            foamPatches_.erase(foamPatches_.begin());
        }
        const Vec3 patchForward =
            NormalizeOr(ProjectOnPlane(forward, Vec3::Up()), Vec3::Forward());
        const Vec3 patchRight = NormalizeOr(Cross(Vec3::Up(), patchForward), Vec3::Right());
        FoamPatch patch;
        patch.center = center;
        patch.forward = patchForward;
        patch.right = patchRight;
        patch.halfWidth = halfWidth;
        patch.halfLength = halfLength;
        patch.lifetime = lifetime;
        patch.alpha = alpha;
        patch.seed = visualRng_;
        patch.kind = kind;
        foamPatches_.push_back(patch);
        (void)Random01();
    }

    void AddSprayParticle(
        const Vec3& position,
        const Vec3& velocity,
        float lifetime,
        float radius,
        float alpha) {
        if (sprayParticles_.size() >= 512) {
            sprayParticles_.erase(sprayParticles_.begin());
        }
        SprayParticle particle;
        particle.position = position;
        particle.velocity = velocity;
        particle.lifetime = lifetime;
        particle.radius = radius;
        particle.alpha = alpha;
        sprayParticles_.push_back(particle);
    }

    void AddWakeTrailSample(
        const Vec3& stern,
        const Vec3& forward,
        const Vec3& right,
        float speed) {
        const float minSpacing = Clamp(1.0f + speed * 0.015f, 1.0f, 1.8f);
        if (hasLastWakeStern_ && Length(stern - lastWakeStern_) < minSpacing) {
            return;
        }

        WakeTrailSample sample;
        sample.stern = stern;
        sample.forward = forward;
        sample.right = right;
        sample.speed = speed;
        sample.froude = speed /
            std::sqrt(std::max(preset_.hydroParams.gravity * preset_.hydroParams.waterlineLength, 0.001f));
        wakeTrail_.push_back(sample);
        lastWakeStern_ = stern;
        hasLastWakeStern_ = true;

        while (wakeTrail_.size() > 96) {
            wakeTrail_.erase(wakeTrail_.begin());
        }
    }

    void AddImpactDisturbance(const Vec3& worldCenter, float amplitude, float radiusMeters) {
        if (!state_->hOceanLocalSimulation || state_->bNeedToUpdateLocalWavesSimulationProperties) {
            return;
        }

        const float domainSize = state_->OceanLocalSimulationSettings.simulation_domain_worldspace_size;
        const float gridSize = static_cast<float>(state_->OceanLocalSimulationSettings.simulation_domain_grid_size);
        const gfsdk_float2 domainCenter = state_->OceanLocalSimulationSettings.simulation_domain_center;
        const float metersToGrid = gridSize / std::max(domainSize, 1.0f);
        const float radiusGrid = std::max(radiusMeters * metersToGrid, 2.0f);

        std::array<gfsdk_float4, 32> disturbances{};
        std::uint32_t count = 0;
        const float centerX = (worldCenter.x - domainCenter.x) / domainSize * gridSize + gridSize * 0.5f;
        const float centerY = (worldCenter.z - domainCenter.y) / domainSize * gridSize + gridSize * 0.5f;
        if (centerX < 3.0f || centerY < 3.0f || centerX > gridSize - 3.0f || centerY > gridSize - 3.0f) {
            return;
        }

        disturbances[count++] = { centerX, centerY, -amplitude * 0.55f, 0.0f };
        for (int i = 0; i < 12; ++i) {
            const float angle = (static_cast<float>(i) / 12.0f) * 6.2831853f;
            const float r = radiusGrid * (0.55f + 0.35f * Random01());
            const float x = centerX + std::cos(angle) * r;
            const float y = centerY + std::sin(angle) * r;
            if (x < 2.0f || y < 2.0f || x > gridSize - 2.0f || y > gridSize - 2.0f) {
                continue;
            }
            disturbances[count++] = { x, y, amplitude * (0.42f + 0.25f * Random01()), 0.0f };
        }

        if (count > 0) {
            GFSDK_WaveWorks_Local_Waves_Simulation_AddDisturbances(
                state_->hOceanLocalSimulation,
                disturbances.data(),
                count);
        }
    }

    void SpawnRunningWake(const RigidBodyState& body, const Vec3& forward, const Vec3& right, float speed) {
        const float length = preset_.hullDimensions.length;
        const float beam = preset_.hullDimensions.beam;
        const Vec3 stern = body.position - forward * (length * 0.43f);
        const float froude = speed /
            std::sqrt(std::max(preset_.hydroParams.gravity * preset_.hydroParams.waterlineLength, 0.001f));
        const float planing = SmoothStep(0.82f, 1.20f, froude);
        const float displacement = 1.0f - planing;
        const float kelvinAngle = std::asin(1.0f / 3.0f);
        const float wakeAlpha = Clamp(0.34f + speed * 0.030f + planing * 0.26f, 0.34f, 0.92f);
        const float plumeLength = Clamp(1.8f + speed * 0.18f + planing * 1.6f, 2.0f, 7.2f);
        const float plumeWidth = Clamp(beam * (0.23f + planing * 0.22f), 0.38f, 1.55f);

        AddFoamPatch(
            stern - forward * (0.55f + Random01() * 0.85f) + right * (RandomSigned() * beam * 0.07f),
            -forward,
            plumeWidth,
            plumeLength,
            Clamp(1.6f + speed * 0.10f, 1.8f, 4.6f),
            wakeAlpha,
            FoamPatchKind::TransomPlume);

        for (int side = -1; side <= 1; side += 2) {
            const Vec3 diverging = NormalizeOr(
                -forward * std::cos(kelvinAngle) +
                    right * (static_cast<float>(side) * std::sin(kelvinAngle)),
                -forward);
            const float armDistance = Clamp(2.6f + speed * 0.16f + Random01() * (1.2f + speed * 0.08f), 2.8f, 7.0f);
            AddFoamPatch(
                stern + diverging * armDistance + right * (static_cast<float>(side) * beam * 0.16f),
                diverging,
                Clamp(0.12f + speed * 0.010f + planing * 0.18f, 0.16f, 0.52f),
                Clamp(4.8f + speed * 0.28f, 5.0f, 12.0f),
                Clamp(3.8f + speed * 0.12f, 4.0f, 8.0f),
                wakeAlpha * (0.48f + 0.38f * planing),
                FoamPatchKind::KelvinArm);
        }

        if (displacement > 0.08f) {
            AddFoamPatch(
                stern - forward * (1.6f + Random01() * 1.4f),
                right,
                Clamp(0.08f + displacement * 0.16f, 0.08f, 0.24f),
                Clamp(beam * (0.45f + displacement * 0.35f), 0.8f, 2.2f),
                2.2f + displacement * 1.6f,
                wakeAlpha * displacement * 0.30f,
                FoamPatchKind::Transverse);
        }
    }

    void SpawnRunningSpray(const RigidBodyState& body, const Vec3& forward, const Vec3& right, float speed) {
        const float length = preset_.hullDimensions.length;
        const float beam = preset_.hullDimensions.beam;
        const Vec3 stern = body.position - forward * (length * 0.44f);
        const float planing = SmoothStep(12.0f, 25.0f, speed);
        for (int side = -1; side <= 1; side += 2) {
            for (int burst = 0; burst < 2; ++burst) {
                const Vec3 source =
                    stern + right * (static_cast<float>(side) * beam * (0.24f + 0.22f * Random01())) +
                    Vec3::Up() * (0.12f + 0.28f * Random01());
                const Vec3 sprayDir = NormalizeOr(
                    -forward * (0.78f + 0.36f * Random01()) +
                        right * (static_cast<float>(side) * (0.28f + 0.48f * Random01())) +
                        Vec3::Up() * (0.34f + 0.70f * Random01()),
                    Vec3::Up());
                AddSprayParticle(
                    source,
                    sprayDir * (2.4f + speed * (0.23f + 0.13f * planing)) +
                        body.linearVelocity * 0.08f,
                    0.85f + Random01() * 1.05f,
                    0.055f + Random01() * 0.095f + planing * 0.075f,
                    Clamp(0.22f + planing * 0.34f, 0.18f, 0.60f));
            }
        }
    }

    void SpawnLandingSplash(
        const RigidBodyState& body,
        const Vec3& forward,
        const Vec3& right,
        const HydroDebugState& debug,
        float slamRatio) {
        const float beam = preset_.hullDimensions.beam;
        Vec3 center = debug.submergedCentroidWorld;
        if (Length(center) < 1.0e-4f) {
            center = body.position;
        }
        const WaterSample waterSample = waveWorksWater_.Sample(center);
        center.y = waterSample.height + 0.08f;

        const float intensity = Clamp((slamRatio - 0.18f) / 1.35f, 0.0f, 1.0f);
        AddFoamPatch(
            center,
            -forward,
            beam * (0.42f + intensity * 0.35f),
            beam * (0.55f + intensity),
            5.0f,
            0.65f + intensity * 0.28f,
            FoamPatchKind::Splash);
        AddImpactDisturbance(center, 0.11f + intensity * 0.16f, beam * (0.9f + intensity * 0.7f));

        const int count = 18 + static_cast<int>(intensity * 34.0f);
        for (int i = 0; i < count; ++i) {
            const float side = RandomSigned();
            const float aft = RandomSigned() * 0.35f;
            const Vec3 source = center + right * (side * beam * 0.34f) - forward * (aft * beam);
            const Vec3 dir = NormalizeOr(
                right * (side * (0.35f + Random01() * 0.65f)) -
                    forward * (0.12f + Random01() * 0.55f) +
                    Vec3::Up() * (0.90f + Random01() * 1.25f),
                Vec3::Up());
            AddSprayParticle(
                source,
                dir * (3.8f + intensity * 7.5f + Random01() * 2.5f) +
                    ProjectOnPlane(body.linearVelocity, Vec3::Up()) * 0.10f,
                0.85f + Random01() * 0.75f,
                0.18f + Random01() * 0.42f + intensity * 0.28f,
                0.48f + intensity * 0.42f);
        }
    }

    void UpdateVisualEffects(float frameDt) {
        const RigidBodyState& body = simulator_.GetState();
        const HydroDebugState& debug = hydro_.GetLastDebugState();
        const gfsdk_float3 camera = state_->Camera.GetCameraPosition();

        BoatWaterVfxInput input;
        input.body = &body;
        input.hydro = &debug;
        input.params = &preset_.hydroParams;
        input.water = &waveWorksWater_;
        input.wakeSurface = &water_;
        input.cameraPosition = Vec3(camera.x, camera.y, camera.z);
        input.fixedDt = frameDt;
        input.timeSeconds = waterTime_;
        input.hullLength = preset_.hullDimensions.length;
        input.beam = preset_.hullDimensions.beam;
        input.visible = true;
        input.surfaceContext.kind = BoatWaterSurfaceKind::OpenOcean;
        input.surfaceContext.flowVelocity = water_.GetCurrentVelocity();
        waterVfx_.Update(input);

        for (const BoatWaterDisturbanceImpulse& impulse : waterVfx_.GetDisturbanceImpulses()) {
            if (impulse.kind == BoatWaterEffectKind::RunningSurface ||
                impulse.kind == BoatWaterEffectKind::Propeller ||
                impulse.kind == BoatWaterEffectKind::WakeRipple) {
                continue;
            }
            AddImpactDisturbance(impulse.position, impulse.strength, impulse.radius);
        }

        AddBoatDisturbance(frameDt);
    }

    void UpdateLocalWaveDomain(const Vec3& boatPosition) {
        if (!state_ || !state_->hOceanLocalSimulation) {
            return;
        }

        const float domainSize = state_->OceanLocalSimulationSettings.simulation_domain_worldspace_size;
        const float gridSize = static_cast<float>(state_->OceanLocalSimulationSettings.simulation_domain_grid_size);
        if (domainSize <= 1.0f || gridSize < 16.0f) {
            localWaveGridMeters_ = 0.0f;
            localWaveDistanceFromCenter_ = 0.0f;
            return;
        }

        localWaveGridMeters_ = domainSize / gridSize;
        const gfsdk_float2 center = state_->OceanLocalSimulationSettings.simulation_domain_center;
        const Vec3 horizontalDelta(boatPosition.x - center.x, 0.0f, boatPosition.z - center.y);
        localWaveDistanceFromCenter_ = Length(horizontalDelta);

        const float recenterRadius = domainSize * 0.24f;
        if (localWaveDistanceFromCenter_ < recenterRadius ||
            state_->bNeedToUpdateLocalWavesSimulationProperties) {
            return;
        }

        const float snapMeters = std::max(12.0f, domainSize * 0.05f);
        const float newCenterX = std::round(boatPosition.x / snapMeters) * snapMeters;
        const float newCenterZ = std::round(boatPosition.z / snapMeters) * snapMeters;
        state_->OceanLocalSimulationSettings.simulation_domain_center =
            gfsdk_make_float2(newCenterX, newCenterZ);
        state_->bNeedToUpdateLocalWavesSimulationProperties = true;
        ++localWaveDomainRecenters_;
    }

    void UpdateCamera() {
        const RigidBodyState& body = simulator_.GetState();
        const Vec3 forward = NormalizeOr(
            ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()),
            Vec3::Forward());
        const Vec3 chaseDirection =
            Quat::FromAxisAngle(Vec3::Up(), cameraYawOffset_).Rotate(-forward);
        const float horizontalDistance = std::cos(cameraPitch_) * cameraDistance_;
        const float verticalDistance = std::sin(cameraPitch_) * cameraDistance_;
        const Vec3 target = body.position + Vec3::Up() * 2.2f + forward * 5.0f;
        const Vec3 eye = body.position + chaseDirection * horizontalDistance +
            Vec3::Up() * (3.2f + verticalDistance);
        state_->Camera.LookAt(ToGF(eye), ToGF(target));
        state_->Camera.SetSpeeds(0.0f, 0.0f);
    }

    void UpdateTelemetry(float frameDt) {
        if (frameDt <= 0.0f) {
            return;
        }

        if (!windowHandle_) {
            windowHandle_ = FindWindowA(nullptr, kWindowTitle);
        }

        const float instantFps = 1.0f / frameDt;
        filteredFps_ = filteredFps_ <= 1.0f
            ? instantFps
            : filteredFps_ + (instantFps - filteredFps_) * 0.08f;
        telemetryTimer_ += frameDt;
        if (telemetryTimer_ < 0.20f || !windowHandle_) {
            return;
        }
        telemetryTimer_ = 0.0f;

        const RigidBodyState& body = simulator_.GetState();
        const float speedMps = Length(ProjectOnPlane(body.linearVelocity, Vec3::Up()));
        const float knots = speedMps * 1.943844f;
        const float mph = speedMps * 2.236936f;
        const float froude = speedMps /
            std::sqrt(std::max(preset_.hydroParams.gravity * preset_.hydroParams.waterlineLength, 0.001f));
        char title[384] = {};
        std::snprintf(
            title,
            sizeof(title),
            "ColaCowboy2 WaveWorks Calm Visual%s | %.0f FPS | %.1f kt / %.1f mph | %.1f m/s | Fn %.2f | trim %.1f deg | wake %zu foam %zu spray %zu | disp %u/%u clip %u %.2fm/cell d%.0fm r%u lat %d",
            testDriveEnabled_ ? " AUTO" : "",
            filteredFps_,
            knots,
            mph,
            speedMps,
            froude,
            Degrees(input_.trim * preset_.hydroParams.maxPropTrimRadians),
            waterVfx_.GetRipplePatches().size(),
            waterVfx_.GetFoamPatches().size(),
            waterVfx_.GetSprayParticles().size(),
            localWakeSamplesEmitted_,
            localWakeSamplesAttempted_,
            localWakeSamplesClipped_,
            localWaveGridMeters_,
            localWaveDistanceFromCenter_,
            localWaveDomainRecenters_,
            state_->iLocalSimulationReadbackLatency);
        SetWindowTextA(windowHandle_, title);
    }

    void AddBoatDisturbance(float fixedDt) {
        localWakeSamplesAttempted_ = 0;
        localWakeSamplesEmitted_ = 0;
        localWakeSamplesClipped_ = 0;
        localWakeStrength_ = 0.0f;

        if (!state_->hOceanLocalSimulation || state_->bNeedToUpdateLocalWavesSimulationProperties) {
            return;
        }

        const RigidBodyState& body = simulator_.GetState();
        const HydroDebugState& debug = hydro_.GetLastDebugState();
        const Vec3 forward = NormalizeOr(
            ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()),
            Vec3::Forward());
        const Vec3 right = NormalizeOr(
            ProjectOnPlane(body.orientation.Rotate(Vec3::Right()), Vec3::Up()),
            Vec3::Right());
        const float speed = Length(ProjectOnPlane(body.linearVelocity, Vec3::Up()));
        if (speed < 0.5f) {
            return;
        }

        const float length = preset_.hullDimensions.length;
        const float beam = preset_.hullDimensions.beam;
        const Vec3 stern = body.position - forward * (length * 0.43f);
        const Vec3 propeller = Length(debug.propellerPositionWorld - body.position) > 0.001f
            ? debug.propellerPositionWorld
            : stern;
        const float domainSize = state_->OceanLocalSimulationSettings.simulation_domain_worldspace_size;
        const float gridSize = static_cast<float>(state_->OceanLocalSimulationSettings.simulation_domain_grid_size);
        const gfsdk_float2 domainCenter = state_->OceanLocalSimulationSettings.simulation_domain_center;

        std::array<gfsdk_float4, 64> disturbances{};
        uint32_t count = 0;
        const float froude = speed /
            std::sqrt(std::max(preset_.hydroParams.gravity * preset_.hydroParams.waterlineLength, 0.001f));
        const float planingBlend = std::max(
            SmoothStep(0.82f, 1.20f, froude),
            Saturate(debug.planingAreaRatio * 14.0f));
        const float displacementBlend = 1.0f - planingBlend;
        const float propWashBlend =
            Saturate(debug.propellerSubmersion * SmoothStep(2.0f, 16.0f, debug.propellerWashSpeed));
        const float dt = Clamp(fixedDt, 0.0f, 0.05f);
        const float wakeStrength =
            Clamp((0.030f + planingBlend * 0.034f + propWashBlend * 0.014f) * speed * dt, 0.0020f, 0.060f);
        localWakeStrength_ = wakeStrength;
        const float kelvinAngle = std::asin(1.0f / 3.0f);
        localWaveGridMeters_ = domainSize / std::max(gridSize, 1.0f);

        auto addDisturbance = [&](const Vec3& world, float amplitude, float velocityPotential) {
            ++localWakeSamplesAttempted_;
            if (count >= disturbances.size()) {
                ++localWakeSamplesClipped_;
                return;
            }
            const float gx = (world.x - domainCenter.x) / domainSize * gridSize + gridSize * 0.5f;
            const float gy = (world.z - domainCenter.y) / domainSize * gridSize + gridSize * 0.5f;
            if (gx < 2.0f || gy < 2.0f || gx > gridSize - 2.0f || gy > gridSize - 2.0f) {
                ++localWakeSamplesClipped_;
                return;
            }
            disturbances[count++] = {
                gx,
                gy,
                Clamp(amplitude, -0.145f, 0.145f),
                Clamp(velocityPotential, -0.050f, 0.050f) };
        };

        for (int iz = 0; iz < 5; ++iz) {
            const float aftMeters = static_cast<float>(iz) * (0.78f + speed * 0.042f);
            const float aftFade = 1.0f - SmoothStep(0.6f, 10.5f + speed * 0.36f, aftMeters);
            for (int ix = -1; ix <= 1; ++ix) {
                const float lateralMeters = static_cast<float>(ix) * beam * (0.24f + displacementBlend * 0.030f);
                const float lateral = 1.0f - SmoothStep(0.0f, beam * (0.58f + displacementBlend * 0.18f), std::abs(lateralMeters));
                const float centerBias = 1.0f - SmoothStep(0.0f, beam * 0.34f, std::abs(lateralMeters));
                const float depression =
                    -wakeStrength *
                    (0.66f + 0.34f * planingBlend + 0.26f * displacementBlend + 0.28f * propWashBlend) *
                    (0.72f * lateral + 0.28f * centerBias) *
                    aftFade;
                addDisturbance(
                    stern + right * lateralMeters - forward * aftMeters,
                    depression,
                    depression * (0.20f + propWashBlend * 0.07f));
            }
        }

        if (propWashBlend > 0.03f) {
            for (int i = 0; i < 4; ++i) {
                const float aftMeters = 0.45f + static_cast<float>(i) * (0.78f + speed * 0.034f);
                const float fade = 1.0f - SmoothStep(0.5f, 7.5f + speed * 0.28f, aftMeters);
                const float pulse = -wakeStrength * (0.46f + propWashBlend * 0.74f) * fade;
                addDisturbance(
                    propeller - forward * aftMeters,
                    pulse,
                    pulse * (0.26f + propWashBlend * 0.14f));
            }
        }

        for (int side = -1; side <= 1; side += 2) {
            for (int iz = 0; iz < 5; ++iz) {
                const float aftMeters = static_cast<float>(iz) * (0.86f + speed * 0.038f);
                const float fade = 1.0f - SmoothStep(0.55f, 10.5f + speed * 0.32f, aftMeters);
                const float shoulder =
                    wakeStrength * (0.52f + 1.10f * planingBlend + 0.24f * propWashBlend) * fade;
                const Vec3 shoulderPos =
                    stern +
                    right * (static_cast<float>(side) * beam * (0.46f + planingBlend * 0.28f)) -
                    forward * aftMeters;
                addDisturbance(
                    shoulderPos,
                    shoulder,
                    shoulder * 0.24f);
                addDisturbance(
                    shoulderPos - right * (static_cast<float>(side) * beam * (0.26f + planingBlend * 0.10f)),
                    -shoulder * (0.22f + displacementBlend * 0.10f),
                    -shoulder * 0.070f);
            }
        }

        for (int side = -1; side <= 1; side += 2) {
            const Vec3 diverging = NormalizeOr(
                -forward * std::cos(kelvinAngle) +
                    right * (static_cast<float>(side) * std::sin(kelvinAngle)),
                -forward);
            for (int i = 0; i < 5; ++i) {
                const float along = 1.5f + static_cast<float>(i) * (2.20f + speed * 0.110f);
                const float fade = 1.0f - SmoothStep(3.0f, 32.0f + speed * 0.90f, along);
                const float crest = wakeStrength * (0.42f + 1.15f * planingBlend) * fade;
                const Vec3 crestPos = stern + diverging * along +
                    right * (static_cast<float>(side) * beam * (0.05f + 0.08f * planingBlend));
                addDisturbance(
                    crestPos,
                    crest,
                    crest * 0.22f);
                addDisturbance(
                    crestPos - right * (static_cast<float>(side) * beam * (0.26f + planingBlend * 0.10f)),
                    -crest * (0.38f + 0.18f * displacementBlend),
                    -crest * 0.10f);
            }
        }

        localWakeSamplesEmitted_ = count;
        if (count > 0) {
            GFSDK_WaveWorks_Local_Waves_Simulation_AddDisturbances(
                state_->hOceanLocalSimulation,
                disturbances.data(),
                count);
        }
    }

    void BuildBoatVisual(std::vector<BoatVertex>& vertices) const {
        vertices.clear();
        if (visualMesh_.IsValid()) {
            vertices.reserve(visualMesh_.triangles.size() * 3u);
            const RigidBodyState& body = simulator_.GetState();
            auto tintedRedOrange = [](const VisualVertex& vertex) {
                const float sourceLuma =
                    (0.2126f * static_cast<float>(vertex.r) +
                     0.7152f * static_cast<float>(vertex.g) +
                     0.0722f * static_cast<float>(vertex.b)) / 255.0f;
                const float detail = Clamp(0.82f + sourceLuma * 0.44f, 0.82f, 1.26f);
                const float deckBlend = SmoothStep(0.18f, 0.88f, vertex.localPosition.y);
                const float keelBlend = 1.0f - SmoothStep(-0.92f, -0.36f, vertex.localPosition.y);
                const float darkTrim = 1.0f - SmoothStep(0.025f, 0.075f, sourceLuma);

                const Vec3 hullOrange(1.00f, 0.34f, 0.055f);
                const Vec3 deckRedOrange(1.00f, 0.20f, 0.025f);
                const Vec3 lowerHull(0.26f, 0.12f, 0.070f);
                const Vec3 darkDetail(0.080f, 0.035f, 0.018f);

                Vec3 color = hullOrange * (1.0f - deckBlend) + deckRedOrange * deckBlend;
                color *= detail;
                color = color * (1.0f - keelBlend * 0.54f) + lowerHull * (keelBlend * 0.54f);
                color = color * (1.0f - darkTrim * 0.18f) + darkDetail * (darkTrim * 0.18f);
                return Vec3(
                    Saturate(color.x),
                    Saturate(color.y),
                    Saturate(color.z));
            };

            for (const VisualTriangle& tri : visualMesh_.triangles) {
                const VisualVertex& va = visualMesh_.vertices[static_cast<std::size_t>(tri.a)];
                const VisualVertex& vb = visualMesh_.vertices[static_cast<std::size_t>(tri.b)];
                const VisualVertex& vc = visualMesh_.vertices[static_cast<std::size_t>(tri.c)];

                AddVisualTriangle(
                    vertices,
                    body,
                    va,
                    vb,
                    vc,
                    tintedRedOrange(va),
                    tintedRedOrange(vb),
                    tintedRedOrange(vc));
            }
            return;
        }

        vertices.reserve(96);

        const RigidBodyState& body = simulator_.GetState();
        const float length = preset_.hullDimensions.length;
        const float beam = preset_.hullDimensions.beam;
        const float halfBeam = beam * 0.5f;
        const float aft = -length * 0.48f;
        const float bow = length * 0.52f;
        const Vec3 red(0.95f, 0.05f, 0.03f);
        const Vec3 white(0.92f, 0.94f, 0.90f);
        const Vec3 black(0.02f, 0.025f, 0.03f);

        const Vec3 aftTopPort(-halfBeam, 0.55f, aft);
        const Vec3 aftTopStar(halfBeam, 0.55f, aft);
        const Vec3 midPort(-halfBeam * 0.82f, 0.62f, length * 0.02f);
        const Vec3 midStar(halfBeam * 0.82f, 0.62f, length * 0.02f);
        const Vec3 bowTop(0.0f, 0.70f, bow);
        const Vec3 aftKeel(0.0f, -0.88f, aft + length * 0.05f);
        const Vec3 bowKeel(0.0f, -0.34f, bow - length * 0.12f);

        AddTriangle(vertices, body, aftTopPort, midPort, bowTop, red);
        AddTriangle(vertices, body, aftTopPort, bowTop, aftTopStar, red);
        AddTriangle(vertices, body, aftTopStar, bowTop, midStar, red);

        AddTriangle(vertices, body, aftTopPort, aftKeel, midPort, red);
        AddTriangle(vertices, body, midPort, aftKeel, bowKeel, red);
        AddTriangle(vertices, body, midPort, bowKeel, bowTop, red);
        AddTriangle(vertices, body, midStar, aftKeel, aftTopStar, red);
        AddTriangle(vertices, body, bowKeel, aftKeel, midStar, red);
        AddTriangle(vertices, body, bowTop, bowKeel, midStar, red);

        AddTriangle(vertices, body, aftKeel, aftTopPort, aftTopStar, white);
        AddTriangle(vertices, body, aftKeel, aftTopStar, midStar, white);
        AddTriangle(vertices, body, aftKeel, midStar, bowKeel, white);
        AddTriangle(vertices, body, aftKeel, bowKeel, midPort, white);
        AddTriangle(vertices, body, aftKeel, midPort, aftTopPort, white);

        const float cockpitA = -length * 0.12f;
        const float cockpitB = length * 0.18f;
        const float cockpitHalf = halfBeam * 0.45f;
        const float cockpitY = 0.76f;
        const Vec3 cp0(-cockpitHalf, cockpitY, cockpitA);
        const Vec3 cp1(cockpitHalf, cockpitY, cockpitA);
        const Vec3 cp2(cockpitHalf * 0.65f, cockpitY, cockpitB);
        const Vec3 cp3(-cockpitHalf * 0.65f, cockpitY, cockpitB);
        AddTriangle(vertices, body, cp0, cp1, cp2, black);
        AddTriangle(vertices, body, cp0, cp2, cp3, black);
    }

    Vec3 WaterSurfacePoint(const Vec3& world) const {
        Vec3 point = world;
        const WaterSample sample = waveWorksWater_.Sample(point);
        point.y = sample.height + 0.115f;
        return point;
    }

    void AddWaterRibbon(
        std::vector<BoatVertex>& vertices,
        const Vec3& a,
        const Vec3& b,
        float halfWidthA,
        float halfWidthB,
        const Vec3& color,
        float alpha) const {
        if (alpha <= 0.02f || Length(ProjectOnPlane(b - a, Vec3::Up())) < 0.05f) {
            return;
        }

        const Vec3 direction = NormalizeOr(ProjectOnPlane(b - a, Vec3::Up()), Vec3::Forward());
        const Vec3 side = NormalizeOr(Cross(Vec3::Up(), direction), Vec3::Right());
        const Vec3 p0 = WaterSurfacePoint(a - side * halfWidthA);
        const Vec3 p1 = WaterSurfacePoint(a + side * halfWidthA);
        const Vec3 p2 = WaterSurfacePoint(b + side * halfWidthB);
        const Vec3 p3 = WaterSurfacePoint(b - side * halfWidthB);
        AddWorldTriangle(vertices, p0, p1, p2, color, alpha);
        AddWorldTriangle(vertices, p0, p2, p3, color, alpha);
    }

    void AddFeatheredWaterRibbon(
        std::vector<BoatVertex>& vertices,
        const Vec3& a,
        const Vec3& b,
        float halfWidthA,
        float halfWidthB,
        const Vec3& color,
        float alphaA,
        float alphaB,
        float coreFraction = 0.48f) const {
        alphaA = Saturate(alphaA);
        alphaB = Saturate(alphaB);
        if (std::max(alphaA, alphaB) <= 0.015f ||
            Length(ProjectOnPlane(b - a, Vec3::Up())) < 0.05f) {
            return;
        }

        const Vec3 direction = NormalizeOr(ProjectOnPlane(b - a, Vec3::Up()), Vec3::Forward());
        const Vec3 side = NormalizeOr(Cross(Vec3::Up(), direction), Vec3::Right());
        const float core = Clamp(coreFraction, 0.10f, 0.92f);
        const float outerA = std::max(halfWidthA, 0.01f);
        const float outerB = std::max(halfWidthB, 0.01f);
        const float innerA = outerA * core;
        const float innerB = outerB * core;
        const float shoulderA = alphaA * 0.36f;
        const float shoulderB = alphaB * 0.36f;

        const Vec3 aOuterL = WaterSurfacePoint(a - side * outerA);
        const Vec3 aInnerL = WaterSurfacePoint(a - side * innerA);
        const Vec3 aInnerR = WaterSurfacePoint(a + side * innerA);
        const Vec3 aOuterR = WaterSurfacePoint(a + side * outerA);
        const Vec3 bOuterL = WaterSurfacePoint(b - side * outerB);
        const Vec3 bInnerL = WaterSurfacePoint(b - side * innerB);
        const Vec3 bInnerR = WaterSurfacePoint(b + side * innerB);
        const Vec3 bOuterR = WaterSurfacePoint(b + side * outerB);

        AddWorldTriangleVariableAlpha(vertices, aOuterL, aInnerL, bInnerL, color, 0.0f, shoulderA, shoulderB);
        AddWorldTriangleVariableAlpha(vertices, aOuterL, bInnerL, bOuterL, color, 0.0f, shoulderB, 0.0f);

        AddWorldTriangleVariableAlpha(vertices, aInnerL, aInnerR, bInnerR, color, alphaA, alphaA, alphaB);
        AddWorldTriangleVariableAlpha(vertices, aInnerL, bInnerR, bInnerL, color, alphaA, alphaB, alphaB);

        AddWorldTriangleVariableAlpha(vertices, aInnerR, aOuterR, bOuterR, color, shoulderA, 0.0f, 0.0f);
        AddWorldTriangleVariableAlpha(vertices, aInnerR, bOuterR, bInnerR, color, shoulderA, 0.0f, shoulderB);
    }

    void AddWaterFoamSplat(
        std::vector<BoatVertex>& vertices,
        const Vec3& center,
        const Vec3& forward,
        const Vec3& right,
        float halfLength,
        float halfWidth,
        const Vec3& color,
        float alpha,
        float seed) const {
        alpha = Saturate(alpha);
        if (alpha <= 0.018f || halfLength <= 0.02f || halfWidth <= 0.02f) {
            return;
        }

        const Vec3 f = NormalizeOr(ProjectOnPlane(forward, Vec3::Up()), Vec3::Forward());
        const Vec3 r = NormalizeOr(ProjectOnPlane(right, Vec3::Up()), Vec3::Right());
        const Vec3 c = WaterSurfacePoint(center);
        constexpr int kSegments = 10;
        std::array<Vec3, kSegments> ring{};
        std::array<Vec3, kSegments> uvRing{};
        for (int i = 0; i < kSegments; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(kSegments);
            const float angle = t * 2.0f * Pi;
            const float ca = std::cos(angle);
            const float sa = std::sin(angle);
            const float jitter =
                0.74f + 0.34f * StableHash01(seed + static_cast<float>(i) * 5.113f);
            const float frontScale =
                halfLength * (0.88f + 0.16f * StableHash01(seed + static_cast<float>(i) * 2.071f));
            const float sideScale =
                halfWidth * (0.82f + 0.22f * StableHash01(seed + static_cast<float>(i) * 3.719f));
            ring[static_cast<std::size_t>(i)] =
                WaterSurfacePoint(center + f * (ca * frontScale * jitter) +
                    r * (sa * sideScale * jitter));
            uvRing[static_cast<std::size_t>(i)] = Vec3(ca, sa, 0.0f);
        }

        for (int i = 0; i < kSegments; ++i) {
            const Vec3& p0 = ring[static_cast<std::size_t>(i)];
            const Vec3& p1 = ring[static_cast<std::size_t>((i + 1) % kSegments)];
            const Vec3& uv0 = uvRing[static_cast<std::size_t>(i)];
            const Vec3& uv1 = uvRing[static_cast<std::size_t>((i + 1) % kSegments)];
            const float edgeAlpha = alpha * 0.06f;
            AddWorldTriangleUvAlpha(
                vertices,
                c,
                p0,
                p1,
                color,
                alpha,
                edgeAlpha,
                edgeAlpha,
                Vec3::Zero(),
                uv0,
                uv1);
        }
    }

    void AddBillboardSplat(
        std::vector<BoatVertex>& vertices,
        const Vec3& center,
        const Vec3& billboardRight,
        const Vec3& billboardUp,
        float halfWidth,
        float halfHeight,
        const Vec3& color,
        float alpha,
        float seed) const {
        alpha = Saturate(alpha);
        if (alpha <= 0.018f || halfWidth <= 0.02f || halfHeight <= 0.02f) {
            return;
        }

        const Vec3 r = NormalizeOr(billboardRight, Vec3::Right());
        const Vec3 u = NormalizeOr(billboardUp, Vec3::Up());
        constexpr int kSegments = 10;
        std::array<Vec3, kSegments> ring{};
        std::array<Vec3, kSegments> uvRing{};
        for (int i = 0; i < kSegments; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(kSegments);
            const float angle = t * 2.0f * Pi;
            const float ca = std::cos(angle);
            const float sa = std::sin(angle);
            const float jitter =
                0.72f + 0.34f * StableHash01(seed + static_cast<float>(i) * 4.903f);
            ring[static_cast<std::size_t>(i)] =
                center +
                r * (ca * halfWidth * jitter) +
                u * (sa * halfHeight * jitter);
            uvRing[static_cast<std::size_t>(i)] = Vec3(ca, sa, 0.0f);
        }

        for (int i = 0; i < kSegments; ++i) {
            const Vec3& p0 = ring[static_cast<std::size_t>(i)];
            const Vec3& p1 = ring[static_cast<std::size_t>((i + 1) % kSegments)];
            const Vec3& uv0 = uvRing[static_cast<std::size_t>(i)];
            const Vec3& uv1 = uvRing[static_cast<std::size_t>((i + 1) % kSegments)];
            AddWorldTriangleUvAlpha(
                vertices,
                center,
                p0,
                p1,
                color,
                alpha,
                0.0f,
                0.0f,
                Vec3::Zero(),
                uv0,
                uv1);
        }
    }

    void AddWakeTrailVisual(std::vector<BoatVertex>& vertices) const {
        if (wakeTrail_.size() < 2) {
            return;
        }

        const RigidBodyState& body = simulator_.GetState();
        const Vec3 currentForward = NormalizeOr(
            ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()),
            Vec3::Forward());
        const Vec3 currentRight = NormalizeOr(
            ProjectOnPlane(body.orientation.Rotate(Vec3::Right()), Vec3::Up()),
            Vec3::Right());
        const Vec3 currentStern =
            body.position - currentForward * (preset_.hullDimensions.length * 0.43f);
        const float beam = preset_.hullDimensions.beam;
        const float kelvinTan = std::tan(std::asin(1.0f / 3.0f));
        const Vec3 foamWhite(0.98f, 1.0f, 1.0f);
        const Vec3 foamMist(0.78f, 0.93f, 0.96f);

        auto behindDistance = [&](const WakeTrailSample& sample) {
            return std::max(Dot(currentStern - sample.stern, currentForward), 0.0f);
        };

        for (std::size_t i = 1; i < wakeTrail_.size(); ++i) {
            const WakeTrailSample& a = wakeTrail_[i - 1];
            const WakeTrailSample& b = wakeTrail_[i];
            const float behindA = behindDistance(a);
            const float behindB = behindDistance(b);
            if (behindA < 0.2f && behindB < 0.2f) {
                continue;
            }

            const float speed = (a.speed + b.speed) * 0.5f;
            const float froude = (a.froude + b.froude) * 0.5f;
            const float planing = SmoothStep(0.82f, 1.20f, froude);
            auto sampleAlpha = [&](const WakeTrailSample& sample, float behind, float salt) {
                const float ageFade = 1.0f - SmoothStep(4.6f, 8.0f, sample.age);
                const float farFade = 1.0f - SmoothStep(56.0f, 118.0f, behind);
                const float nearFade = SmoothStep(0.45f, 2.8f, behind);
                const float grain = 0.72f + 0.28f *
                    StableHash01(sample.stern.x * 0.37f + sample.stern.z * 0.19f + salt);
                return Saturate(
                    ageFade *
                    farFade *
                    nearFade *
                    grain *
                    (0.18f + sample.speed * 0.0065f + planing * 0.19f));
            };

            const float alphaA = sampleAlpha(a, behindA, 11.0f);
            const float alphaB = sampleAlpha(b, behindB, 17.0f);
            if (std::max(alphaA, alphaB) <= 0.018f) {
                continue;
            }

            const Vec3 segmentCenter = (a.stern + b.stern) * 0.5f;
            const Vec3 segmentForward =
                NormalizeOr(ProjectOnPlane(b.stern - a.stern, Vec3::Up()), currentForward);
            const Vec3 segmentRight = NormalizeOr(Cross(Vec3::Up(), segmentForward), currentRight);
            const float segmentLength =
                Clamp(Length(ProjectOnPlane(b.stern - a.stern, Vec3::Up())), 0.75f, 2.4f);
            const float behindMid = (behindA + behindB) * 0.5f;
            const float alphaMid = (alphaA + alphaB) * 0.5f;
            const float centerWidthA = Clamp(beam * (0.42f + planing * 0.42f) + behindA * 0.018f, 0.70f, 3.4f);
            const float centerWidthB = Clamp(beam * (0.42f + planing * 0.42f) + behindB * 0.018f, 0.70f, 3.4f);
            const float centerWidth = (centerWidthA + centerWidthB) * 0.5f;

            if (behindMid < 82.0f) {
                const float plumeSeed =
                    static_cast<float>(i) * 13.37f + segmentCenter.x * 0.13f + segmentCenter.z * 0.27f;
                const float lateral =
                    (StableHash01(plumeSeed + 5.0f) * 2.0f - 1.0f) *
                    centerWidth * (0.10f + 0.18f * StableHash01(plumeSeed + 8.0f));
                const Vec3 plumeCenter = segmentCenter + currentRight * lateral;
                const float propCoreFade = 1.0f - SmoothStep(48.0f, 88.0f, behindMid);
                const float sternBoost = 0.60f + 0.40f * (1.0f - SmoothStep(0.0f, 18.0f, behindMid));
                AddWaterFoamSplat(
                    vertices,
                    plumeCenter,
                    segmentForward,
                    segmentRight,
                    segmentLength * (0.70f + planing * 0.22f),
                    centerWidth * (0.095f + planing * 0.040f),
                    foamWhite,
                    alphaMid * (0.62f + planing * 0.22f) * propCoreFade * sternBoost,
                    plumeSeed);

                if (behindMid < 34.0f) {
                    AddWaterFoamSplat(
                        vertices,
                        segmentCenter,
                        segmentForward,
                        segmentRight,
                        segmentLength * 0.90f,
                        centerWidth * (0.30f + planing * 0.10f),
                        foamMist,
                        alphaMid * 0.065f * (1.0f - SmoothStep(18.0f, 42.0f, behindMid)),
                        plumeSeed + 101.0f);
                    for (int sideSign = -1; sideSign <= 1; sideSign += 2) {
                        const Vec3 chineCenter =
                            segmentCenter + currentRight *
                                (static_cast<float>(sideSign) * centerWidth * (0.30f + planing * 0.10f));
                        AddWaterFoamSplat(
                            vertices,
                            chineCenter,
                            segmentForward,
                            segmentRight,
                            segmentLength * 0.62f,
                            centerWidth * 0.075f,
                            foamWhite,
                            alphaMid * (0.14f + planing * 0.11f) *
                                (1.0f - SmoothStep(20.0f, 44.0f, behindMid)),
                            plumeSeed + static_cast<float>(sideSign) * 41.0f);
                    }
                }
            }

            for (int sideSign = -1; sideSign <= 1; sideSign += 2) {
                const Vec3 armA =
                    a.stern + currentRight * (static_cast<float>(sideSign) * behindA * kelvinTan);
                const Vec3 armB =
                    b.stern + currentRight * (static_cast<float>(sideSign) * behindB * kelvinTan);
                const float armStart = SmoothStep(5.5f, 24.0f, (behindA + behindB) * 0.5f);
                const float armGrain = 0.60f + 0.40f * StableHash01(
                    static_cast<float>(sideSign) * 23.0f +
                    a.stern.x * 0.17f +
                    a.stern.z * 0.31f +
                    static_cast<float>(i) * 0.77f);
                const float armAlpha = alphaMid * (0.13f + 0.22f * planing) * armStart * armGrain;
                if (armAlpha <= 0.020f || armGrain < 0.58f) {
                    continue;
                }

                const Vec3 armCenter = (armA + armB) * 0.5f;
                const Vec3 armForward =
                    NormalizeOr(ProjectOnPlane(armB - armA, Vec3::Up()), -currentForward);
                const Vec3 armRight = NormalizeOr(Cross(Vec3::Up(), armForward), currentRight);
                const float armSegmentLength =
                    Clamp(Length(ProjectOnPlane(armB - armA, Vec3::Up())), 0.80f, 2.9f);
                const float armWidth = Clamp(0.18f + behindMid * 0.008f + planing * 0.16f, 0.18f, 0.82f);
                AddWaterFoamSplat(
                    vertices,
                    armCenter,
                    armForward,
                    armRight,
                    armSegmentLength * (0.65f + 0.20f * StableHash01(armGrain * 31.0f)),
                    armWidth,
                    foamWhite,
                    armAlpha,
                    armGrain * 257.0f + static_cast<float>(sideSign) * 19.0f);
            }
        }
    }

    void AddFoamPatchVisual(std::vector<BoatVertex>& vertices, const FoamPatch& patch) const {
        const float life = Saturate(1.0f - patch.age / std::max(patch.lifetime, 0.01f));
        const float fade = SmoothStep(0.0f, 0.18f, life) * SmoothStep(1.0f, 0.72f, life);
        const float alpha = patch.alpha * fade;
        if (alpha <= 0.025f) {
            return;
        }

        const Vec3 foamWhite(0.98f, 1.00f, 1.00f);
        const Vec3 foamMist(0.84f, 0.97f, 0.99f);
        const Vec3 front = patch.forward * patch.halfLength;
        const Vec3 side = patch.right * patch.halfWidth;

        auto addRibbon = [&](const Vec3& center, const Vec3& localFront, const Vec3& localSide, const Vec3& color, float ribbonAlpha) {
            AddWaterFoamSplat(
                vertices,
                center,
                NormalizeOr(localFront, patch.forward),
                NormalizeOr(localSide, patch.right),
                Length(localFront),
                Length(localSide),
                color,
                ribbonAlpha,
                static_cast<float>(patch.seed) * 0.013f + center.x * 0.17f + center.z * 0.29f);
        };

        switch (patch.kind) {
        case FoamPatchKind::KelvinArm: {
            addRibbon(patch.center, front, side * 0.88f, foamMist, std::min(alpha * 0.18f, 0.30f));
            addRibbon(patch.center, front * 0.98f, side * 0.34f, foamWhite, std::min(alpha * 0.62f, 0.82f));
            const float capAlpha = std::min(alpha * 0.36f, 0.58f);
            addRibbon(patch.center + side * 0.45f, front * 0.78f, side * 0.08f, foamWhite, capAlpha);
            break;
        }
        case FoamPatchKind::Transverse:
            addRibbon(patch.center, front, side, foamMist, std::min(alpha * 0.22f, 0.28f));
            addRibbon(patch.center, front * 0.86f, side * 0.34f, foamWhite, std::min(alpha * 0.28f, 0.36f));
            break;
        case FoamPatchKind::Splash:
            addRibbon(patch.center, front, side * 1.15f, foamMist, std::min(alpha * 0.34f, 0.58f));
            addRibbon(patch.center, front * 0.62f, side * 0.62f, foamWhite, std::min(alpha * 0.76f, 0.92f));
            break;
        case FoamPatchKind::TransomPlume:
        default: {
            addRibbon(patch.center, front * 0.95f, side * 1.08f, foamMist, std::min(alpha * 0.30f, 0.48f));
            addRibbon(patch.center + front * 0.04f, front * 0.74f, side * 0.58f, foamWhite, std::min(alpha * 0.78f, 0.94f));
            const float edgeAlpha = std::min(alpha * 0.40f, 0.62f);
            addRibbon(patch.center + side * 0.62f, front * 0.76f, side * 0.10f, foamWhite, edgeAlpha);
            addRibbon(patch.center - side * 0.62f, front * 0.76f, side * 0.10f, foamWhite, edgeAlpha);
            break;
        }
        }
    }

    void AddSprayParticleVisual(std::vector<BoatVertex>& vertices, const SprayParticle& particle) const {
        const float life = Saturate(1.0f - particle.age / std::max(particle.lifetime, 0.01f));
        const float alpha = particle.alpha * life * life;
        if (alpha <= 0.025f) {
            return;
        }

        const gfsdk_float3 camera = state_->Camera.GetCameraPosition();
        const Vec3 cameraPosition(camera.x, camera.y, camera.z);
        const Vec3 toCamera = NormalizeOr(cameraPosition - particle.position, Vec3::Forward());
        const Vec3 billboardRight = NormalizeOr(Cross(Vec3::Up(), toCamera), Vec3::Right());
        const Vec3 billboardUp = NormalizeOr(Cross(toCamera, billboardRight), Vec3::Up());
        const float radius = particle.radius * (0.45f + 0.50f * life);
        const Vec3 color(0.88f, 0.97f, 0.98f);
        AddBillboardSplat(
            vertices,
            particle.position,
            billboardRight,
            billboardUp,
            radius,
            radius * 1.28f,
            color,
            alpha,
            particle.position.x * 0.73f + particle.position.z * 0.41f + particle.age * 2.7f);
    }

    void AddFoamPatchVisual(std::vector<BoatVertex>& vertices, const BoatFoamPatch& patch) const {
        const float life = Saturate(1.0f - patch.age / std::max(patch.lifetime, 0.01f));
        const float alpha = Saturate(patch.intensity) * life * SmoothStep(0.0f, 0.12f, life);
        if (alpha <= 0.022f) {
            return;
        }

        const Vec3 foamWhite(0.98f, 1.00f, 1.00f);
        const Vec3 foamMist(0.84f, 0.97f, 0.99f);
        const Vec3 direction =
            NormalizeOr(ProjectOnPlane(patch.direction, Vec3::Up()), Vec3::Forward());
        const Vec3 right = NormalizeOr(Cross(Vec3::Up(), direction), Vec3::Right());
        const float beam = std::max(preset_.hullDimensions.beam, 0.1f);
        const bool runningSurface = patch.kind == BoatWaterEffectKind::RunningSurface;
        const bool chine = patch.kind == BoatWaterEffectKind::Chine;
        const bool wakeArm = patch.kind == BoatWaterEffectKind::WakeArm;
        const bool sternWave = patch.kind == BoatWaterEffectKind::SternWave;
        const bool propeller = patch.kind == BoatWaterEffectKind::Propeller;
        const bool hardWhitewater =
            patch.kind == BoatWaterEffectKind::Bow ||
            patch.kind == BoatWaterEffectKind::Entry ||
            chine;

        float halfLength = std::max(patch.radius * std::max(patch.stretch, 0.35f), 0.04f);
        float halfWidth = std::max(patch.radius * 0.72f, 0.035f);
        if (runningSurface) {
            halfLength *= 0.92f;
            halfWidth = Clamp(
                std::max(halfWidth * 2.15f, beam * (0.48f + alpha * 0.48f)),
                0.54f,
                beam * 1.45f);

            AddWaterFoamSplat(
                vertices,
                patch.position,
                direction,
                right,
                halfLength * 1.18f,
                halfWidth * 1.28f,
                foamMist,
                alpha * 0.055f,
                patch.position.x * 0.17f + patch.position.z * 0.29f + patch.age * 1.3f);
        } else if (chine) {
            halfLength *= 1.12f;
            halfWidth = Clamp(std::max(halfWidth * 0.72f, beam * 0.10f), 0.16f, beam * 0.38f);
        } else if (wakeArm) {
            halfLength *= 1.64f;
            halfWidth = Clamp(std::max(halfWidth * 1.05f, beam * 0.15f), 0.20f, beam * 0.48f);
        } else if (sternWave) {
            halfLength = Clamp(std::max(halfLength * 0.55f, beam * 0.46f), 0.55f, beam * 1.45f);
            halfWidth = Clamp(std::max(halfWidth * 0.42f, 0.08f), 0.08f, beam * 0.26f);
        } else if (propeller) {
            halfLength *= 1.18f;
            halfWidth = Clamp(std::max(halfWidth * 2.15f, beam * 0.24f), 0.30f, beam * 0.78f);
        }

        AddWaterFoamSplat(
            vertices,
            patch.position,
            direction,
            right,
            halfLength,
            halfWidth,
            hardWhitewater ? foamWhite : foamMist,
            alpha * (runningSurface ? 0.24f : wakeArm ? 0.42f : sternWave ? 0.20f : propeller ? 0.24f : 0.58f),
            patch.position.x * 0.37f + patch.position.z * 0.61f + patch.age * 2.1f);

        if (runningSurface && alpha > 0.12f) {
            AddWaterFoamSplat(
                vertices,
                patch.position,
                direction,
                right,
                halfLength * 0.82f,
                halfWidth * 0.58f,
                foamWhite,
                std::min(alpha * 0.12f, 0.22f),
                patch.position.x * 0.53f + patch.position.z * 0.21f + 17.0f);
        } else if (chine && alpha > 0.10f) {
            AddWaterFoamSplat(
                vertices,
                patch.position + right * (halfWidth * 0.24f),
                direction,
                right,
                halfLength * 0.72f,
                halfWidth * 0.42f,
                foamWhite,
                std::min(alpha * 0.34f, 0.46f),
                patch.position.x * 0.67f + patch.position.z * 0.18f + 73.0f);
        } else if (wakeArm && alpha > 0.08f) {
            AddWaterFoamSplat(
                vertices,
                patch.position,
                direction,
                right,
                halfLength * 0.92f,
                halfWidth * 1.55f,
                Vec3(0.74f, 0.91f, 0.95f),
                alpha * 0.14f,
                patch.position.x * 0.11f + patch.position.z * 0.71f + 47.0f);
        } else if (sternWave && alpha > 0.06f) {
            AddWaterFoamSplat(
                vertices,
                patch.position,
                direction,
                right,
                halfLength * 1.18f,
                halfWidth * 1.9f,
                Vec3(0.70f, 0.88f, 0.93f),
                alpha * 0.075f,
                patch.position.x * 0.09f + patch.position.z * 0.42f + 89.0f);
        }
    }

    void AddFoamSplatCommandVisual(std::vector<BoatVertex>& vertices, const BoatWaterFoamSplat& splat) const {
        const float alpha = Saturate(splat.intensity);
        if (alpha <= 0.025f) {
            return;
        }

        const Vec3 direction =
            NormalizeOr(ProjectOnPlane(splat.direction, Vec3::Up()), Vec3::Forward());
        const Vec3 right = NormalizeOr(Cross(Vec3::Up(), direction), Vec3::Right());
        const bool runningSurface = splat.kind == BoatWaterEffectKind::RunningSurface;
        const bool chine = splat.kind == BoatWaterEffectKind::Chine;
        const bool wakeArm = splat.kind == BoatWaterEffectKind::WakeArm;
        const bool sternWave = splat.kind == BoatWaterEffectKind::SternWave;
        const bool propeller = splat.kind == BoatWaterEffectKind::Propeller;
        const Vec3 color = runningSurface || propeller ? Vec3(0.86f, 0.97f, 0.99f) : Vec3(0.98f, 1.0f, 1.0f);
        const float halfWidth = runningSurface
            ? Clamp(splat.radius * 2.20f, 0.56f, std::max(preset_.hullDimensions.beam, 0.1f) * 1.36f)
            : chine
                ? Clamp(splat.radius * 0.72f, 0.14f, std::max(preset_.hullDimensions.beam, 0.1f) * 0.34f)
            : wakeArm
                ? Clamp(splat.radius * 1.10f, 0.18f, std::max(preset_.hullDimensions.beam, 0.1f) * 0.48f)
            : sternWave
                ? Clamp(splat.radius * 0.40f, 0.08f, std::max(preset_.hullDimensions.beam, 0.1f) * 0.28f)
            : propeller
                ? Clamp(splat.radius * 1.95f, 0.28f, std::max(preset_.hullDimensions.beam, 0.1f) * 0.76f)
            : std::max(splat.radius * 0.72f, 0.04f);
        const float halfLength = std::max(splat.radius * std::max(splat.stretch, 0.35f), 0.06f);

        AddWaterFoamSplat(
            vertices,
            splat.position,
            direction,
            right,
            halfLength,
            halfWidth,
            wakeArm || sternWave ? Vec3(0.76f, 0.92f, 0.96f) : color,
            runningSurface ? alpha * 0.068f : wakeArm ? alpha * 0.12f : sternWave ? alpha * 0.06f : propeller ? alpha * 0.11f : alpha * 0.26f,
            splat.position.x * 0.43f + splat.position.z * 0.39f + static_cast<float>(splat.kind) * 17.0f);
    }

    void AddRipplePatchVisual(std::vector<BoatVertex>& vertices, const BoatRipplePatch& ripple) const {
        const float life = Saturate(1.0f - ripple.age / std::max(ripple.lifetime, 0.01f));
        const float alpha = Saturate(ripple.intensity) * life * 0.085f;
        if (alpha <= 0.018f) {
            return;
        }

        const Vec3 color(0.64f, 0.84f, 0.90f);
        AddWaterFoamSplat(
            vertices,
            ripple.position,
            ripple.direction,
            NormalizeOr(Cross(Vec3::Up(), ripple.direction), Vec3::Right()),
            std::max(ripple.radius * 1.4f, 0.10f),
            std::max(ripple.radius * 0.18f, 0.035f),
            color,
            alpha,
            ripple.position.x * 0.23f + ripple.position.z * 0.47f + ripple.rotationRadians);
    }

    void AddSprayParticleVisual(std::vector<BoatVertex>& vertices, const BoatSprayParticle& particle) const {
        const float life = Saturate(1.0f - particle.age / std::max(particle.lifetime, 0.01f));
        const float alpha = Saturate(particle.intensity) * life * life * 0.62f;
        if (alpha <= 0.025f) {
            return;
        }

        const gfsdk_float3 camera = state_->Camera.GetCameraPosition();
        const Vec3 cameraPosition(camera.x, camera.y, camera.z);
        const Vec3 toCamera = NormalizeOr(cameraPosition - particle.position, Vec3::Forward());
        const Vec3 billboardRight = NormalizeOr(Cross(Vec3::Up(), toCamera), Vec3::Right());
        const Vec3 billboardUp = NormalizeOr(Cross(toCamera, billboardRight), Vec3::Up());
        const float radius = particle.radius * (0.42f + 0.42f * life);
        const Vec3 color(0.80f, 0.93f, 0.96f);
        AddBillboardSplat(
            vertices,
            particle.position,
            billboardRight,
            billboardUp,
            radius,
            radius * 1.28f,
            color,
            alpha,
            particle.position.x * 0.73f + particle.position.z * 0.41f + particle.age * 2.7f);
    }

    void AddLowLodWakeVisual(std::vector<BoatVertex>& vertices) const {
        const BoatLowLodWakeState& wake = waterVfx_.GetLowLodWakeState();
        if (!wake.active || wake.intensity <= 0.02f) {
            return;
        }

        const Vec3 color(0.84f, 0.97f, 0.99f);
        AddWaterFoamSplat(
            vertices,
            wake.origin,
            wake.direction,
            NormalizeOr(Cross(Vec3::Up(), wake.direction), Vec3::Right()),
            Clamp(1.8f + wake.speed * 0.12f, 2.0f, 6.0f),
            Clamp(preset_.hullDimensions.beam * 0.28f, 0.35f, 1.4f),
            color,
            Saturate(wake.intensity) * 0.28f,
            wake.origin.x * 0.19f + wake.origin.z * 0.31f);
    }

    void TrimEffectVerticesToBudget(
        std::vector<BoatVertex>& vertices,
        std::size_t hullVertexCount,
        std::size_t maxVertexCount) const {
        if (vertices.size() <= maxVertexCount) {
            return;
        }

        if (hullVertexCount >= maxVertexCount) {
            vertices.resize(maxVertexCount - (maxVertexCount % 3u));
            return;
        }

        const std::size_t allowedEffectVertices = maxVertexCount - hullVertexCount;
        const std::size_t alignedEffectVertices = allowedEffectVertices - (allowedEffectVertices % 3u);
        vertices.resize(hullVertexCount + alignedEffectVertices);
    }

    void AddWaterEffectVisual(std::vector<BoatVertex>& vertices, std::size_t maxVertexCount) const {
        const std::size_t hullVertexCount = vertices.size();
        auto trimAndCheckFull = [&]() {
            TrimEffectVerticesToBudget(vertices, hullVertexCount, maxVertexCount);
            return vertices.size() >= maxVertexCount;
        };

        for (const BoatWaterFoamSplat& splat : waterVfx_.GetFoamSplats()) {
            AddFoamSplatCommandVisual(vertices, splat);
            if (trimAndCheckFull()) {
                return;
            }
        }
        for (const BoatRipplePatch& patch : waterVfx_.GetRipplePatches()) {
            AddRipplePatchVisual(vertices, patch);
            if (trimAndCheckFull()) {
                return;
            }
        }
        for (const BoatFoamPatch& patch : waterVfx_.GetFoamPatches()) {
            AddFoamPatchVisual(vertices, patch);
            if (trimAndCheckFull()) {
                return;
            }
        }
        for (const BoatSprayParticle& particle : waterVfx_.GetSprayParticles()) {
            AddSprayParticleVisual(vertices, particle);
            if (trimAndCheckFull()) {
                return;
            }
        }
        AddLowLodWakeVisual(vertices);
        TrimEffectVerticesToBudget(vertices, hullVertexCount, maxVertexCount);
    }

    nvrhi::FramebufferHandle GetFramebuffer(nvrhi::TextureHandle renderTarget, uint32_t swapChainIndex) {
        if (framebuffers_.size() <= swapChainIndex) {
            framebuffers_.resize(swapChainIndex + 1);
        }
        if (!framebuffers_[swapChainIndex]) {
            nvrhi::FramebufferDesc desc;
            desc.addColorAttachment(renderTarget, 0, 0);
            if (state_->hDepthBufferTexture) {
                desc.setDepthAttachment(state_->hDepthBufferTexture, 0, 0);
            }
            framebuffers_[swapChainIndex] = device_->createFramebuffer(desc);
            if (pipeline_) {
                const nvrhi::GraphicsPipelineDesc pipelineDesc = pipeline_->GetDesc();
                pipeline_ = device_->createGraphicsPipeline(pipelineDesc, framebuffers_[swapChainIndex]);
            }
            if (waterEffectsPipeline_) {
                const nvrhi::GraphicsPipelineDesc pipelineDesc = waterEffectsPipeline_->GetDesc();
                waterEffectsPipeline_ =
                    device_->createGraphicsPipeline(pipelineDesc, framebuffers_[swapChainIndex]);
            }
        }
        return framebuffers_[swapChainIndex];
    }

    MainState* state_ = nullptr;
    nvrhi::IDevice* device_ = nullptr;
    nvrhi::CommandListHandle commandList_;
    nvrhi::ShaderHandle vertexShader_;
    nvrhi::ShaderHandle pixelShader_;
    nvrhi::InputLayoutHandle inputLayout_;
    nvrhi::BufferHandle constantBuffer_;
    nvrhi::BufferHandle vertexBuffer_;
    std::array<nvrhi::BufferHandle, 3> uploadBuffers_;
    uint32_t uploadBufferIndex_ = 0;
    nvrhi::BindingLayoutHandle bindingLayout_;
    nvrhi::BindingSetHandle bindingSet_;
    nvrhi::GraphicsPipelineHandle pipeline_;
    nvrhi::GraphicsPipelineHandle waterEffectsPipeline_;
    nvrhi::TextureHandle initRenderTarget_;
    nvrhi::FramebufferHandle initFramebuffer_;
    std::vector<nvrhi::FramebufferHandle> framebuffers_;

    BoatPreset preset_;
    SimpleBoatSimulator simulator_;
    BoatHydroController hydro_;
    OpenWaterWaveSurface water_;
    WaveWorksReadbackWaterSurface waveWorksWater_;
    BoatWaterVfxSystem waterVfx_;
    VisualMesh visualMesh_;
    BoatInput input_;
    std::vector<FoamPatch> foamPatches_;
    std::vector<SprayParticle> sprayParticles_;
    std::vector<WakeTrailSample> wakeTrail_;

    float physicsAccumulator_ = 0.0f;
    float waterTime_ = 0.0f;
    float manualTrimOffset_ = 0.0f;
    float telemetryTimer_ = 0.0f;
    float filteredFps_ = 0.0f;
    float foamSpawnAccumulator_ = 0.0f;
    float spraySpawnAccumulator_ = 0.0f;
    float splashCooldown_ = 0.0f;
    Vec3 lastWakeStern_ = Vec3::Zero();
    std::uint32_t localWakeSamplesAttempted_ = 0;
    std::uint32_t localWakeSamplesEmitted_ = 0;
    std::uint32_t localWakeSamplesClipped_ = 0;
    std::uint32_t localWaveDomainRecenters_ = 0;
    float localWakeStrength_ = 0.0f;
    float localWaveGridMeters_ = 0.0f;
    float localWaveDistanceFromCenter_ = 0.0f;
    float cameraDistance_ = 16.0f;
    float cameraPitch_ = Radians(10.0f);
    float cameraYawOffset_ = Radians(168.0f);
    bool keyForward_ = false;
    bool keyReverse_ = false;
    bool keyLeft_ = false;
    bool keyRight_ = false;
    bool keyTrimUp_ = false;
    bool keyTrimDown_ = false;
    bool testDriveEnabled_ = true;
    bool rightMouseDown_ = false;
    bool hasLastMouse_ = false;
    bool hasLastWakeStern_ = false;
    double lastMouseX_ = 0.0;
    double lastMouseY_ = 0.0;
    HWND windowHandle_ = nullptr;
    uint32_t backBufferWidth_ = 1280;
    uint32_t backBufferHeight_ = 800;
    uint32_t sampleCount_ = 1;
    std::uint32_t visualRng_ = 0x6C8E9CF5u;
    static constexpr uint32_t maxBoatVertices_ = 65536;
};

} // namespace

int main() {
    MainState mainState;
    const WaveWorksInteropConfig waveConfig = MakeOffshorePerformanceWaveWorksConfig();
    FillMainStateFromInterop(mainState, waveConfig);

    DeviceManager* deviceManager = DeviceManager::Create();
    if (!deviceManager) {
        std::fprintf(stderr, "Cannot create D3D11 device manager\n");
        return 1;
    }

    if (GFSDK_WaveWorks_Init(nullptr, GFSDK_WAVEWORKS_API_GUID) != gfsdk_wwresult_OK) {
        std::fprintf(stderr, "GFSDK_WaveWorks_Init failed\n");
        deviceManager->Shutdown();
        delete deviceManager;
        return 1;
    }

    DeviceCreationParameters deviceParams;
    deviceParams.backBufferWidth = 1280;
    deviceParams.backBufferHeight = 800;
    deviceParams.swapChainFormat = nvrhi::Format::RGBA8_UNORM;
    deviceParams.swapChainSampleCount = 1;
    deviceParams.swapChainSampleQuality = 0;
    deviceParams.swapChainBufferCount = 2;
    deviceParams.startFullscreen = false;
    deviceParams.enableDebugRuntime = false;
    deviceParams.enableNvrhiValidationLayer = false;

    if (!deviceManager->CreateWindowDeviceAndSwapChain(deviceParams, kWindowTitle)) {
        MessageBoxA(nullptr, "Cannot initialize the D3D11 device.", "WaveWorks Driving View", MB_OK | MB_ICONERROR);
        GFSDK_WaveWorks_Release();
        deviceManager->Shutdown();
        delete deviceManager;
        return 1;
    }

    GFSDK_WaveWorks_Wind_Waves_Simulation_CreateDirectX11(
        deviceManager->GetDevice()->getNativeObject(nvrhi::ObjectTypes::D3D11_DeviceContext),
        true,
        mainState.OceanWindSimulationSettings,
        mainState.OceanWindSimulationParameters,
        &mainState.hOceanWindSimulation);

    GFSDK_WaveWorks_Local_Waves_Simulation_CreateDirectX11(
        deviceManager->GetDevice()->getNativeObject(nvrhi::ObjectTypes::D3D11_DeviceContext),
        true,
        mainState.OceanLocalSimulationSettings,
        mainState.OceanLocalSimulationParameters,
        &mainState.hOceanLocalSimulation);

    GFSDK_WaveWorks_Quadtree_Create(mainState.OceanQuadtreeParameters, &mainState.hOceanQuadtree);

    auto skyRenderer = std::make_unique<SkyRenderer>(deviceManager, &mainState);
    auto oceanRenderer = std::make_unique<OceanRenderer>(deviceManager, &mainState);
    auto boatPass = std::make_unique<BoatDriveRenderPass>(deviceManager, &mainState);

    deviceManager->AddRenderPassToFront(oceanRenderer.get());
    deviceManager->AddRenderPassToBack(skyRenderer.get());
    deviceManager->AddRenderPassToBack(boatPass.get());

    oceanRenderer->ResetCameraView();
    if (!skyRenderer->Init() || !oceanRenderer->Init() || !boatPass->Init()) {
        MessageBoxA(nullptr, "Cannot initialize WaveWorks render passes.", "WaveWorks Driving View", MB_OK | MB_ICONERROR);
    } else {
        deviceManager->RunMessageLoop();
    }

    boatPass->Shutdown();
    oceanRenderer->Shutdown();
    skyRenderer->Shutdown();

    if (mainState.hOceanWindSimulation) {
        GFSDK_WaveWorks_Wind_Waves_Simulation_Destroy(mainState.hOceanWindSimulation);
    }
    if (mainState.hOceanLocalSimulation) {
        GFSDK_WaveWorks_Local_Waves_Simulation_Destroy(mainState.hOceanLocalSimulation);
    }
    if (mainState.hOceanQuadtree) {
        GFSDK_WaveWorks_Quadtree_Destroy(mainState.hOceanQuadtree);
    }

    GFSDK_WaveWorks_Release();
    deviceManager->Shutdown();
    delete deviceManager;
    return 0;
}
