#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include "BoatPhysics/BowImpactVisual.h"
#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/BoatWaterVfx.h"
#include "BoatPhysics/OpenWaterWaveSurface.h"
#include "BoatPhysics/PropWashVisual.h"
#include "BoatPhysics/WakeVisual.h"
#include "BoatPhysics/WaterVisualShading.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cwchar>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

using namespace BoatPhysics;

namespace {

constexpr int kInitialWidth = 1280;
constexpr int kInitialHeight = 720;
constexpr float kPhysicsDt = 1.0f / 120.0f;
constexpr float kForceVectorScale = 0.00024f;
constexpr float kMaxForceVectorMeters = 5.5f;

struct PixelBuffer {
    int width = kInitialWidth;
    int height = kInitialHeight;
    std::vector<std::uint32_t> pixels;
    BITMAPINFO bitmapInfo{};
};

struct WakePoint {
    Vec3 position;
    float age = 0.0f;
};

struct SprayParticle {
    Vec3 position;
    Vec3 velocity;
    float age = 0.0f;
    float lifetime = 1.0f;
    float radius = 1.0f;
};

struct SurfaceFoamPatch {
    Vec3 position;
    Vec3 velocity;
    Vec3 direction = Vec3::Forward();
    float age = 0.0f;
    float lifetime = 3.0f;
    float radius = 0.6f;
    float stretch = 1.0f;
    float intensity = 1.0f;
};

enum class BoatKind {
    Speedboat,
    Displacement,
    Offshore47,
    MeshyAsset,
};

BoatPreset MakePresetForKind(BoatKind kind) {
    switch (kind) {
    case BoatKind::Displacement:
        return MakeReferenceDisplacementBoatPreset();
    case BoatKind::Offshore47:
        return MakeOffshore47DeepVPreset();
    case BoatKind::MeshyAsset: {
        BoatPreset preset = MakeOffshore47DeepVPreset();
        preset.displayName = "Meshy OBJ hull";
        return preset;
    }
    default:
        return MakeReferenceSpeedboatPreset();
    }
}

BoatKind NextBoatKind(BoatKind kind) {
    switch (kind) {
    case BoatKind::Speedboat:
        return BoatKind::Displacement;
    case BoatKind::Displacement:
        return BoatKind::Offshore47;
    case BoatKind::Offshore47:
        return BoatKind::MeshyAsset;
    default:
        return BoatKind::Speedboat;
    }
}

bool HasPlaningTrimAssist(BoatKind kind) {
    return kind == BoatKind::Speedboat ||
        kind == BoatKind::Offshore47 ||
        kind == BoatKind::MeshyAsset;
}

bool UsesOffshoreTrimSchedule(BoatKind kind) {
    return kind == BoatKind::Offshore47 || kind == BoatKind::MeshyAsset;
}

const wchar_t* BoatKindName(BoatKind kind) {
    switch (kind) {
    case BoatKind::Displacement:
        return L"displacement motorboat";
    case BoatKind::Offshore47:
        return L"offshore 47 deep-V";
    case BoatKind::MeshyAsset:
        return L"Meshy OBJ hull";
    default:
        return L"planing speedboat";
    }
}

std::filesystem::path AssetRootPath() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    return std::filesystem::path(BOATPHYSICS_ASSET_ROOT);
#else
    std::error_code ec;
    const std::filesystem::path cwd = std::filesystem::current_path(ec);
    return ec ? std::filesystem::path("assets") : cwd / "assets";
#endif
}

float QuarterBeamX(const std::vector<Vec3>& vertices, bool forwardQuarter) {
    if (vertices.size() < 4) {
        return 0.0f;
    }

    float minZ = vertices.front().z;
    float maxZ = vertices.front().z;
    for (const Vec3& vertex : vertices) {
        minZ = std::min(minZ, vertex.z);
        maxZ = std::max(maxZ, vertex.z);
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
    for (const Vec3& vertex : vertices) {
        const bool inQuarter = forwardQuarter ? vertex.z >= cutoff : vertex.z <= cutoff;
        if (!inQuarter) {
            continue;
        }

        if (!found) {
            minX = vertex.x;
            maxX = vertex.x;
            found = true;
        } else {
            minX = std::min(minX, vertex.x);
            maxX = std::max(maxX, vertex.x);
        }
    }

    return found ? maxX - minX : 0.0f;
}

void EnsureHullBowFacesPositiveZ(HullMesh& mesh) {
    const float aftBeam = QuarterBeamX(mesh.vertices, false);
    const float forwardBeam = QuarterBeamX(mesh.vertices, true);
    if (aftBeam <= 0.05f || forwardBeam <= aftBeam * 1.08f) {
        return;
    }

    for (Vec3& vertex : mesh.vertices) {
        vertex.z = -vertex.z;
    }
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        std::swap(mesh.indices[i + 1], mesh.indices[i + 2]);
    }
}

HullMesh MakeHullForKind(BoatKind kind, const BoatPreset& preset, bool& loadedAssetHull) {
    loadedAssetHull = false;
    if (kind == BoatKind::MeshyAsset) {
        const std::filesystem::path assetPath =
            AssetRootPath() / "boats" / "meshy_model" / "boat_physics_hull.obj";
        HullMesh assetHull = LoadHullMeshFromObj(assetPath);
        if (!assetHull.vertices.empty() && !assetHull.indices.empty()) {
            EnsureHullBowFacesPositiveZ(assetHull);
            loadedAssetHull = true;
            return assetHull;
        }
    }

    return MakePlaningMonohullHull(preset.hullDimensions);
}

Vec3 CurrentVelocityForMode(int mode) {
    switch (mode) {
    case 1:
        return Vec3(1.15f, 0.0f, 0.25f); // beam set with a small following component
    case 2:
        return Vec3(0.0f, 0.0f, 1.55f);  // following current
    case 3:
        return Vec3(0.0f, 0.0f, -1.25f); // head current
    default:
        return Vec3::Zero();
    }
}

const wchar_t* CurrentModeName(int mode) {
    switch (mode) {
    case 1:
        return L"beam set";
    case 2:
        return L"following";
    case 3:
        return L"head";
    default:
        return L"none";
    }
}

Vec3 SeaDirectionForMode(int mode) {
    switch (mode) {
    case 1:
        return Vec3(0.0f, 0.0f, -1.0f);  // head sea against the initial +Z course
    case 2:
        return Vec3(1.0f, 0.0f, 0.0f);   // beam sea crossing port/starboard
    case 3:
        return Vec3(0.0f, 0.0f, 1.0f);   // following sea with the initial +Z course
    case 4:
        return Vec3(-0.55f, 0.0f, -1.0f); // quartering head sea
    default:
        return Vec3(0.25f, 0.0f, 1.0f);  // quartering following default
    }
}

const wchar_t* SeaDirectionName(int mode) {
    switch (mode) {
    case 1:
        return L"head";
    case 2:
        return L"beam";
    case 3:
        return L"following";
    case 4:
        return L"q-head";
    default:
        return L"q-follow";
    }
}

Vec3 WindVelocityForMode(int mode, const Vec3& seaWind) {
    switch (mode) {
    case 1:
        return Vec3::Zero();
    case 2:
        return Vec3(9.5f, 0.0f, 0.0f);   // beam wind across the initial course
    case 3:
        return Vec3(0.0f, 0.0f, -11.0f); // head wind for the initial course
    case 4:
        return Vec3(0.0f, 0.0f, 9.0f);   // tail wind for the initial course
    default:
        return seaWind;
    }
}

const wchar_t* WindModeName(int mode) {
    switch (mode) {
    case 1:
        return L"calm";
    case 2:
        return L"beam";
    case 3:
        return L"head";
    case 4:
        return L"tail";
    default:
        return L"sea";
    }
}

const wchar_t* VisualDebugModeName(int mode) {
    switch (mode) {
    case 1:
        return L"forces";
    case 2:
        return L"water";
    case 3:
        return L"all";
    default:
        return L"off";
    }
}

struct LiverySprite {
    int width = 0;
    int height = 0;
    int alphaMinX = 0;
    int alphaMinY = 0;
    int alphaMaxX = -1;
    int alphaMaxY = -1;
    std::vector<std::uint8_t> rgba;

    bool IsValid() const {
        return width > 0 &&
            height > 0 &&
            rgba.size() == static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u;
    }

    bool HasAlphaBounds() const {
        return IsValid() &&
            alphaMinX <= alphaMaxX &&
            alphaMinY <= alphaMaxY &&
            alphaMinX >= 0 &&
            alphaMinY >= 0 &&
            alphaMaxX < width &&
            alphaMaxY < height;
    }
};

struct VisualVertex {
    Vec3 localPosition = Vec3::Zero();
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

std::uint32_t ReadU32Le(const std::array<std::uint8_t, 12>& bytes, std::size_t offset) {
    return static_cast<std::uint32_t>(bytes[offset]) |
           (static_cast<std::uint32_t>(bytes[offset + 1]) << 8u) |
           (static_cast<std::uint32_t>(bytes[offset + 2]) << 16u) |
           (static_cast<std::uint32_t>(bytes[offset + 3]) << 24u);
}

LiverySprite LoadLiverySprite(const std::filesystem::path& path) {
    LiverySprite sprite;
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        return sprite;
    }

    std::array<std::uint8_t, 12> header{};
    file.read(reinterpret_cast<char*>(header.data()), static_cast<std::streamsize>(header.size()));
    if (file.gcount() != static_cast<std::streamsize>(header.size()) ||
        header[0] != 'B' ||
        header[1] != 'S' ||
        header[2] != 'R' ||
        header[3] != '1') {
        return LiverySprite{};
    }

    const std::uint32_t width = ReadU32Le(header, 4);
    const std::uint32_t height = ReadU32Le(header, 8);
    if (width == 0 || height == 0 || width > 4096 || height > 4096) {
        return LiverySprite{};
    }

    const std::size_t byteCount = static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u;
    sprite.width = static_cast<int>(width);
    sprite.height = static_cast<int>(height);
    sprite.rgba.resize(byteCount);
    file.read(reinterpret_cast<char*>(sprite.rgba.data()), static_cast<std::streamsize>(sprite.rgba.size()));
    if (file.gcount() != static_cast<std::streamsize>(sprite.rgba.size())) {
        return LiverySprite{};
    }

    sprite.alphaMinX = sprite.width;
    sprite.alphaMinY = sprite.height;
    sprite.alphaMaxX = -1;
    sprite.alphaMaxY = -1;
    for (int y = 0; y < sprite.height; ++y) {
        for (int x = 0; x < sprite.width; ++x) {
            const std::size_t offset = (static_cast<std::size_t>(y) * sprite.width + x) * 4u;
            if (sprite.rgba[offset + 3u] <= 8u) {
                continue;
            }
            sprite.alphaMinX = std::min(sprite.alphaMinX, x);
            sprite.alphaMinY = std::min(sprite.alphaMinY, y);
            sprite.alphaMaxX = std::max(sprite.alphaMaxX, x);
            sprite.alphaMaxY = std::max(sprite.alphaMaxY, y);
        }
    }

    return sprite;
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
            if (in >> a >> b >> c &&
                a >= 0 &&
                b >= 0 &&
                c >= 0) {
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
    return mesh;
}

struct GameState {
    BoatKind boatKind = BoatKind::Speedboat;
    BoatPreset preset;
    BoatHydroController controller;
    SimpleBoatSimulator simulator;
    OpenWaterWaveSurface water;
    BoatInput input;
    HydroDebugState debug;
    BoatWakeEmitter wakeEmitter;
    BoatWaterVfxSystem waterVfx;
    OpenWaterSampleStats lastPhysicsWaterSampleStats;
    std::vector<WakePoint> wake;
    std::vector<SprayParticle> spray;
    std::vector<SurfaceFoamPatch> surfaceFoam;
    LiverySprite meshyLiverySprite;
    VisualMesh meshyVisualMesh;
    float time = 0.0f;
    float throttleTarget = 0.0f;
    float trimTarget = 0.10f;
    float trimTabTarget = 0.0f;
    float trimTabBalanceTarget = 0.0f;
    float cameraDistance = 42.0f;
    float cameraOrbitYaw = 0.0f;
    float cameraOrbitPitch = 0.0f;
    Vec3 chaseCameraForward = Vec3::Forward();
    float metersPerPixel = 0.24f;
    int seaState = 2; // 0 flat, 1 calm, 2 moderate, 3 rough
    int seaDirectionMode = 0; // 0 quartering following, 1 head, 2 beam, 3 following, 4 quartering head
    int currentMode = 0; // 0 none, 1 beam set, 2 following, 3 head current
    int windMode = 0; // 0 sea preset, 1 calm override, 2 beam, 3 head, 4 tail
    int visualDebugMode = 1; // 0 off, 1 forces, 2 water contacts/aeration, 3 all
    bool autoTrim = true;
    bool trimTabManual = false;
    bool chaseCamera = true;
    bool cameraToggleWasDown = false;
    bool boatToggleWasDown = false;
    bool trimToggleWasDown = false;
    bool seaDirectionToggleWasDown = false;
    bool currentToggleWasDown = false;
    bool windToggleWasDown = false;
    bool visualToggleWasDown = false;
    bool loadedAssetHull = false;
    bool loadedLiverySprite = false;
    bool loadedVisualMesh = false;
    bool chaseCameraForwardValid = false;
    bool cameraLookActive = false;
    int lastMouseX = 0;
    int lastMouseY = 0;

    GameState() {
        meshyLiverySprite = LoadLiverySprite(
            AssetRootPath() / "boats" / "meshy_model" / "boat_livery_topdown.sprite");
        meshyVisualMesh = LoadVisualMesh(
            AssetRootPath() / "boats" / "meshy_model" / "boat_visual_lod.bvm");
        loadedLiverySprite = meshyLiverySprite.IsValid();
        loadedVisualMesh = meshyVisualMesh.IsValid();
        water.SetSampleStatsEnabled(true);
        LoadBoat(BoatKind::Speedboat);
        ConfigureWater();
    }

    void LoadBoat(BoatKind kind) {
        boatKind = kind;
        preset = MakePresetForKind(kind);
        controller = BoatHydroController(preset.hydroParams);
        controller.SetHullMesh(MakeHullForKind(kind, preset, loadedAssetHull));
        simulator = SimpleBoatSimulator(preset.simulatorConfig);
        simulator.Reset(preset.initialState);
        input = BoatInput{};
        throttleTarget = 0.0f;
        autoTrim = HasPlaningTrimAssist(kind);
        trimTabManual = false;
        trimTarget = autoTrim ? 0.05f : 0.0f;
        trimTabTarget = 0.0f;
        trimTabBalanceTarget = 0.0f;
        wake.clear();
        spray.clear();
        surfaceFoam.clear();
        waterVfx.Reset();
        water.ClearWakes();
        wakeEmitter.Reset();
        lastPhysicsWaterSampleStats = OpenWaterSampleStats{};
        debug = HydroDebugState{};
        chaseCameraForward = Vec3::Forward();
        chaseCameraForwardValid = false;
    }

    void ConfigureWater() {
        water.ClearWakes();
        water.SetCurrentVelocity(CurrentVelocityForMode(currentMode));
        wakeEmitter.Reset();
        waterVfx.Reset();
        lastPhysicsWaterSampleStats = OpenWaterSampleStats{};
        if (seaState <= 0) {
            water.ClearWaves();
            water.SetWindVelocity(WindVelocityForMode(windMode, Vec3::Zero()));
            return;
        }

        const OpenWaterSeaStatePreset preset =
            seaState == 1
                ? OpenWaterSeaStatePreset::Calm
                : seaState == 2
                    ? OpenWaterSeaStatePreset::Moderate
                    : OpenWaterSeaStatePreset::Rough;
        const WindSeaPreset sea = MakeOpenWaterSeaPreset(preset, SeaDirectionForMode(seaDirectionMode));

        water.BuildWindSea(sea);
        water.SetWindVelocity(WindVelocityForMode(windMode, water.GetWindVelocity()));
    }

    void ResetBoat() {
        simulator.Reset(preset.initialState);
        controller.ResetDynamicState();
        input = BoatInput{};
        throttleTarget = 0.0f;
        autoTrim = HasPlaningTrimAssist(boatKind);
        trimTabManual = false;
        trimTarget = autoTrim ? 0.05f : 0.0f;
        trimTabTarget = 0.0f;
        trimTabBalanceTarget = 0.0f;
        wake.clear();
        spray.clear();
        surfaceFoam.clear();
        waterVfx.Reset();
        water.ClearWakes();
        wakeEmitter.Reset();
        lastPhysicsWaterSampleStats = OpenWaterSampleStats{};
        chaseCameraForward = Vec3::Forward();
        chaseCameraForwardValid = false;
    }

    void ToggleBoat() {
        LoadBoat(NextBoatKind(boatKind));
    }
};

std::uint32_t Color(std::uint8_t r, std::uint8_t g, std::uint8_t b) {
    return (static_cast<std::uint32_t>(r) << 16u) |
           (static_cast<std::uint32_t>(g) << 8u) |
           static_cast<std::uint32_t>(b);
}

std::uint32_t LerpColor(std::uint32_t a, std::uint32_t b, float t) {
    t = Saturate(t);
    const int ar = static_cast<int>((a >> 16u) & 0xFFu);
    const int ag = static_cast<int>((a >> 8u) & 0xFFu);
    const int ab = static_cast<int>(a & 0xFFu);
    const int br = static_cast<int>((b >> 16u) & 0xFFu);
    const int bg = static_cast<int>((b >> 8u) & 0xFFu);
    const int bb = static_cast<int>(b & 0xFFu);
    return Color(
        static_cast<std::uint8_t>(ar + static_cast<int>((br - ar) * t)),
        static_cast<std::uint8_t>(ag + static_cast<int>((bg - ag) * t)),
        static_cast<std::uint8_t>(ab + static_cast<int>((bb - ab) * t)));
}

float FoamBlendFromAeration(float aeration) {
    return BoatPhysics::FoamBlendFromAeration(aeration);
}

WaterVisualRgb UnpackWaterColor(std::uint32_t color) {
    return WaterVisualRgb{
        static_cast<std::uint8_t>((color >> 16u) & 0xFFu),
        static_cast<std::uint8_t>((color >> 8u) & 0xFFu),
        static_cast<std::uint8_t>(color & 0xFFu)};
}

std::uint32_t PackWaterColor(const WaterVisualRgb& color) {
    return Color(color.r, color.g, color.b);
}

std::uint32_t ApplyFoamTint(std::uint32_t baseColor, float aeration, float visibility = 1.0f) {
    return PackWaterColor(ApplyWaterFoamTint(UnpackWaterColor(baseColor), aeration, visibility));
}

float Hash01(float value);

std::uint32_t ShadeOpenWater(
    const WaterSample& sample,
    const Vec3& world,
    const Vec3& viewToCamera,
    float distanceMeters,
    float time,
    float foamVisibility = 1.0f) {
    return PackWaterColor(ShadeOpenWaterSample(sample, world, viewToCamera, distanceMeters, time, foamVisibility));
}

void ResizeBuffer(PixelBuffer& buffer, int width, int height) {
    buffer.width = std::max(width, 1);
    buffer.height = std::max(height, 1);
    buffer.pixels.assign(static_cast<std::size_t>(buffer.width * buffer.height), Color(0, 30, 60));

    buffer.bitmapInfo = BITMAPINFO{};
    buffer.bitmapInfo.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    buffer.bitmapInfo.bmiHeader.biWidth = buffer.width;
    buffer.bitmapInfo.bmiHeader.biHeight = -buffer.height;
    buffer.bitmapInfo.bmiHeader.biPlanes = 1;
    buffer.bitmapInfo.bmiHeader.biBitCount = 32;
    buffer.bitmapInfo.bmiHeader.biCompression = BI_RGB;
}

bool IsDown(int virtualKey) {
    return (GetAsyncKeyState(virtualKey) & 0x8000) != 0;
}

float Hash01(float value) {
    const float s = std::sin(value * 12.9898f) * 43758.5453f;
    return s - std::floor(s);
}

Vec3 ClampVectorMagnitude(const Vec3& value, float maxMagnitude) {
    if (maxMagnitude <= 0.0f) {
        return value;
    }

    const float lenSq = LengthSquared(value);
    if (lenSq <= maxMagnitude * maxMagnitude) {
        return value;
    }

    return value * (maxMagnitude / std::sqrt(lenSq));
}

const wchar_t* SeaStateName(int seaState) {
    switch (seaState) {
    case 0:
        return L"flat";
    case 1:
        return L"calm";
    case 2:
        return L"moderate";
    default:
        return L"rough";
    }
}

float BankDegrees(const RigidBodyState& state) {
    const Vec3 right = NormalizeOr(state.orientation.Rotate(Vec3::Right()), Vec3::Right());
    return Degrees(std::asin(Clamp(Dot(right, Vec3::Up()), -1.0f, 1.0f)));
}

void PutPixel(PixelBuffer& buffer, int x, int y, std::uint32_t color) {
    if (x < 0 || y < 0 || x >= buffer.width || y >= buffer.height) {
        return;
    }
    buffer.pixels[static_cast<std::size_t>(y * buffer.width + x)] = color;
}

void BlendPixel(
    PixelBuffer& buffer,
    int x,
    int y,
    std::uint8_t r,
    std::uint8_t g,
    std::uint8_t b,
    std::uint8_t a) {
    if (a == 0 || x < 0 || y < 0 || x >= buffer.width || y >= buffer.height) {
        return;
    }

    std::uint32_t& dst = buffer.pixels[static_cast<std::size_t>(y * buffer.width + x)];
    if (a == 255) {
        dst = Color(r, g, b);
        return;
    }

    const int inv = 255 - static_cast<int>(a);
    const int dr = static_cast<int>((dst >> 16u) & 0xFFu);
    const int dg = static_cast<int>((dst >> 8u) & 0xFFu);
    const int db = static_cast<int>(dst & 0xFFu);
    dst = Color(
        static_cast<std::uint8_t>((static_cast<int>(r) * a + dr * inv) / 255),
        static_cast<std::uint8_t>((static_cast<int>(g) * a + dg * inv) / 255),
        static_cast<std::uint8_t>((static_cast<int>(b) * a + db * inv) / 255));
}

bool SampleSpritePixel(
    const LiverySprite& sprite,
    float u,
    float v,
    std::uint8_t& r,
    std::uint8_t& g,
    std::uint8_t& b,
    std::uint8_t& a) {
    if (!sprite.IsValid() || u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f) {
        return false;
    }

    const int sx = std::clamp(
        static_cast<int>(u * static_cast<float>(sprite.width - 1) + 0.5f),
        0,
        sprite.width - 1);
    const int sy = std::clamp(
        static_cast<int>(v * static_cast<float>(sprite.height - 1) + 0.5f),
        0,
        sprite.height - 1);
    const std::size_t offset = (static_cast<std::size_t>(sy) * sprite.width + sx) * 4u;
    r = sprite.rgba[offset + 0u];
    g = sprite.rgba[offset + 1u];
    b = sprite.rgba[offset + 2u];
    a = sprite.rgba[offset + 3u];
    return a > 0;
}

void FillRect(PixelBuffer& buffer, int x0, int y0, int x1, int y1, std::uint32_t color) {
    x0 = std::max(x0, 0);
    y0 = std::max(y0, 0);
    x1 = std::min(x1, buffer.width);
    y1 = std::min(y1, buffer.height);
    for (int y = y0; y < y1; ++y) {
        std::uint32_t* row = buffer.pixels.data() + static_cast<std::size_t>(y * buffer.width);
        for (int x = x0; x < x1; ++x) {
            row[x] = color;
        }
    }
}

void DrawLine(PixelBuffer& buffer, int x0, int y0, int x1, int y1, std::uint32_t color) {
    const int dx = std::abs(x1 - x0);
    const int sx = x0 < x1 ? 1 : -1;
    const int dy = -std::abs(y1 - y0);
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        PutPixel(buffer, x0, y0, color);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

struct ScreenPoint {
    int x = 0;
    int y = 0;
};

struct ProjectedPoint {
    ScreenPoint screen;
    float depth = 0.0f;
    bool visible = false;
};

struct Camera3D {
    Vec3 position = Vec3::Zero();
    Vec3 forward = Vec3::Forward();
    Vec3 right = Vec3::Right();
    Vec3 up = Vec3::Up();
    float focalLength = 1.0f;
};

ScreenPoint WorldToScreen(const PixelBuffer& buffer, const Vec3& world, const Vec3& camera, float metersPerPixel) {
    return ScreenPoint{
        static_cast<int>(buffer.width * 0.5f + (world.x - camera.x) / metersPerPixel),
        static_cast<int>(buffer.height * 0.5f - (world.z - camera.z) / metersPerPixel),
    };
}

Vec3 RotateHorizontalAroundUp(const Vec3& forward, float yawRadians) {
    const Vec3 flatForward = NormalizeOr(ProjectOnPlane(forward, Vec3::Up()), Vec3::Forward());
    const Vec3 flatRight = NormalizeOr(Cross(Vec3::Up(), flatForward), Vec3::Right());
    return NormalizeOr(
        flatForward * std::cos(yawRadians) - flatRight * std::sin(yawRadians),
        flatForward);
}

float SignedHorizontalAngleDegrees(const Vec3& from, const Vec3& to) {
    const Vec3 a = NormalizeOr(ProjectOnPlane(from, Vec3::Up()), Vec3::Forward());
    const Vec3 b = NormalizeOr(ProjectOnPlane(to, Vec3::Up()), a);
    return Degrees(std::atan2(Dot(Cross(a, b), Vec3::Up()), Dot(a, b)));
}

void UpdateChaseCameraFollow(GameState& game, float dt) {
    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 boatForward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 pathForward = NormalizeOr(game.debug.horizontalThroughWaterVelocity, boatForward);
    const float speedBlend = SmoothStep(0.8f, 7.0f, game.debug.speedThroughWater);
    const float steeringBlend = SmoothStep(0.08f, 0.55f, std::abs(game.input.steering));
    const float slipBlend = SmoothStep(2.0f, 14.0f, std::abs(game.debug.slipAngleDegrees));
    const float pathBlend = Clamp(speedBlend * (0.72f + steeringBlend * 0.22f) + slipBlend * 0.20f, 0.0f, 0.96f);
    const Vec3 targetForward =
        NormalizeOr(boatForward * (1.0f - pathBlend) + pathForward * pathBlend, boatForward);

    if (!game.chaseCameraForwardValid || !IsFinite(game.chaseCameraForward)) {
        game.chaseCameraForward = targetForward;
        game.chaseCameraForwardValid = true;
        return;
    }

    const float followRate = 0.020f + (1.0f - steeringBlend) * 0.14f;
    const float followBlend = Saturate(dt * followRate);
    game.chaseCameraForward =
        NormalizeOr(game.chaseCameraForward * (1.0f - followBlend) + targetForward * followBlend, targetForward);
}

Camera3D MakeChaseCamera(const PixelBuffer& buffer, const GameState& game) {
    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 boatForward = NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 cameraFollowForward =
        game.chaseCameraForwardValid ? game.chaseCameraForward : boatForward;
    const float steeringViewBlend =
        SmoothStep(0.12f, 0.90f, std::abs(game.input.steering)) *
        SmoothStep(2.5f, 10.0f, game.debug.speedThroughWater);
    const Vec3 viewForward = RotateHorizontalAroundUp(cameraFollowForward, game.cameraOrbitYaw);
    const Vec3 viewRight = NormalizeOr(Cross(Vec3::Up(), viewForward), Vec3::Right());
    const float distance = 21.0f;
    const float pitch = Clamp(Radians(20.0f) + game.cameraOrbitPitch, Radians(8.0f), Radians(58.0f));
    const float horizontalDistance = std::cos(pitch) * distance;
    const float height = std::sin(pitch) * distance;
    const float targetLead = Clamp(game.preset.hullDimensions.length * 0.32f, 2.2f, 6.0f);
    const Vec3 lookLeadDirection = viewForward;
    const float sidePresentation =
        -game.input.steering *
        steeringViewBlend *
        Clamp(game.preset.hullDimensions.beam * 1.45f, 2.2f, 6.0f);
    const Vec3 sideOffset = viewRight * sidePresentation;
    const Vec3 target = state.position + lookLeadDirection * targetLead + sideOffset * 0.30f + Vec3(0.0f, 2.2f, 0.0f);
    const Vec3 position = state.position - viewForward * horizontalDistance + sideOffset + Vec3(0.0f, height, 0.0f);

    Camera3D camera;
    camera.position = position;
    camera.forward = NormalizeOr(target - position, Vec3::Forward());
    camera.right = NormalizeOr(Cross(Vec3::Up(), camera.forward), Vec3::Right());
    camera.up = NormalizeOr(Cross(camera.forward, camera.right), Vec3::Up());
    camera.focalLength = static_cast<float>(buffer.height) * 0.88f;
    return camera;
}

Vec3 EstimateWaterVfxCameraPosition(const GameState& game) {
    const RigidBodyState& state = game.simulator.GetState();
    if (game.chaseCamera) {
        const Vec3 boatForward =
            NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
        const Vec3 followForward =
            game.chaseCameraForwardValid ? game.chaseCameraForward : boatForward;
        const Vec3 viewForward = RotateHorizontalAroundUp(followForward, game.cameraOrbitYaw);
        const float pitch = Clamp(Radians(20.0f) + game.cameraOrbitPitch, Radians(8.0f), Radians(58.0f));
        return state.position -
            viewForward * (std::cos(pitch) * 21.0f) +
            Vec3::Up() * (std::sin(pitch) * 21.0f);
    }

    const Vec3 forward = RotateHorizontalAroundUp(Vec3::Forward(), game.cameraOrbitYaw);
    Vec3 camera = state.position - forward * game.cameraDistance;
    camera.y = 0.0f;
    return camera;
}

ProjectedPoint ProjectPoint(const PixelBuffer& buffer, const Camera3D& camera, const Vec3& world) {
    const Vec3 rel = world - camera.position;
    const float depth = Dot(rel, camera.forward);
    if (depth <= 0.25f) {
        return ProjectedPoint{};
    }

    const float x = Dot(rel, camera.right);
    const float y = Dot(rel, camera.up);

    ProjectedPoint projected;
    projected.depth = depth;
    projected.visible = true;
    projected.screen.x = static_cast<int>(buffer.width * 0.5f + x / depth * camera.focalLength);
    projected.screen.y = static_cast<int>(buffer.height * 0.52f - y / depth * camera.focalLength);
    return projected;
}

Vec3 ScreenToWorld(const PixelBuffer& buffer, int x, int y, const Vec3& camera, float metersPerPixel) {
    return Vec3(
        camera.x + (static_cast<float>(x) - buffer.width * 0.5f) * metersPerPixel,
        0.0f,
        camera.z - (static_cast<float>(y) - buffer.height * 0.5f) * metersPerPixel);
}

void DrawTriangle(PixelBuffer& buffer, ScreenPoint p0, ScreenPoint p1, ScreenPoint p2, std::uint32_t color) {
    const int minX = std::max(std::min({p0.x, p1.x, p2.x}), 0);
    const int maxX = std::min(std::max({p0.x, p1.x, p2.x}), buffer.width - 1);
    const int minY = std::max(std::min({p0.y, p1.y, p2.y}), 0);
    const int maxY = std::min(std::max({p0.y, p1.y, p2.y}), buffer.height - 1);

    auto edge = [](const ScreenPoint& a, const ScreenPoint& b, int x, int y) {
        return (x - a.x) * (b.y - a.y) - (y - a.y) * (b.x - a.x);
    };

    const int area = edge(p0, p1, p2.x, p2.y);
    if (area == 0) {
        return;
    }

    for (int y = minY; y <= maxY; ++y) {
        for (int x = minX; x <= maxX; ++x) {
            const int w0 = edge(p1, p2, x, y);
            const int w1 = edge(p2, p0, x, y);
            const int w2 = edge(p0, p1, x, y);
            if ((w0 >= 0 && w1 >= 0 && w2 >= 0) || (w0 <= 0 && w1 <= 0 && w2 <= 0)) {
                PutPixel(buffer, x, y, color);
            }
        }
    }
}

struct TexturedScreenPoint {
    float x = 0.0f;
    float y = 0.0f;
    float u = 0.0f;
    float v = 0.0f;
};

float Edge2D(const TexturedScreenPoint& a, const TexturedScreenPoint& b, float x, float y) {
    return (x - a.x) * (b.y - a.y) - (y - a.y) * (b.x - a.x);
}

void DrawTexturedScreenTriangle(
    PixelBuffer& buffer,
    const LiverySprite& sprite,
    const TexturedScreenPoint& p0,
    const TexturedScreenPoint& p1,
    const TexturedScreenPoint& p2) {
    const int minX = std::max(static_cast<int>(std::floor(std::min({p0.x, p1.x, p2.x}))), 0);
    const int maxX = std::min(static_cast<int>(std::ceil(std::max({p0.x, p1.x, p2.x}))), buffer.width - 1);
    const int minY = std::max(static_cast<int>(std::floor(std::min({p0.y, p1.y, p2.y}))), 0);
    const int maxY = std::min(static_cast<int>(std::ceil(std::max({p0.y, p1.y, p2.y}))), buffer.height - 1);
    const float area = Edge2D(p0, p1, p2.x, p2.y);
    if (std::abs(area) < 1.0e-4f) {
        return;
    }

    for (int y = minY; y <= maxY; ++y) {
        for (int x = minX; x <= maxX; ++x) {
            const float px = static_cast<float>(x) + 0.5f;
            const float py = static_cast<float>(y) + 0.5f;
            const float w0 = Edge2D(p1, p2, px, py) / area;
            const float w1 = Edge2D(p2, p0, px, py) / area;
            const float w2 = Edge2D(p0, p1, px, py) / area;
            if (w0 < -0.001f || w1 < -0.001f || w2 < -0.001f) {
                continue;
            }

            const float u = p0.u * w0 + p1.u * w1 + p2.u * w2;
            const float v = p0.v * w0 + p1.v * w1 + p2.v * w2;
            std::uint8_t r = 0;
            std::uint8_t g = 0;
            std::uint8_t b = 0;
            std::uint8_t a = 0;
            if (SampleSpritePixel(sprite, u, v, r, g, b, a)) {
                BlendPixel(buffer, x, y, r, g, b, a);
            }
        }
    }
}

void DrawCircle(PixelBuffer& buffer, int centerX, int centerY, int radius, std::uint32_t color) {
    radius = std::max(radius, 1);
    for (int y = -radius; y <= radius; ++y) {
        for (int x = -radius; x <= radius; ++x) {
            if (x * x + y * y <= radius * radius) {
                PutPixel(buffer, centerX + x, centerY + y, color);
            }
        }
    }
}

void DrawBlendedCircle(
    PixelBuffer& buffer,
    int centerX,
    int centerY,
    int radius,
    std::uint32_t color,
    float alpha) {
    radius = std::max(radius, 1);
    const std::uint8_t a = static_cast<std::uint8_t>(Clamp(alpha, 0.0f, 1.0f) * 255.0f);
    const std::uint8_t r = static_cast<std::uint8_t>((color >> 16u) & 0xFFu);
    const std::uint8_t g = static_cast<std::uint8_t>((color >> 8u) & 0xFFu);
    const std::uint8_t b = static_cast<std::uint8_t>(color & 0xFFu);
    for (int y = -radius; y <= radius; ++y) {
        for (int x = -radius; x <= radius; ++x) {
            const int distSq = x * x + y * y;
            if (distSq > radius * radius) {
                continue;
            }
            const float edgeFade = 1.0f - SmoothStep(
                static_cast<float>(radius * radius) * 0.42f,
                static_cast<float>(radius * radius),
                static_cast<float>(distSq));
            BlendPixel(buffer, centerX + x, centerY + y, r, g, b, static_cast<std::uint8_t>(a * edgeFade));
        }
    }
}

void DrawScreenArrow(PixelBuffer& buffer, ScreenPoint start, ScreenPoint end, std::uint32_t color) {
    DrawLine(buffer, start.x, start.y, end.x, end.y, color);

    const float dx = static_cast<float>(end.x - start.x);
    const float dy = static_cast<float>(end.y - start.y);
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 4.0f) {
        DrawCircle(buffer, end.x, end.y, 2, color);
        return;
    }

    const float ux = dx / len;
    const float uy = dy / len;
    const float px = -uy;
    const float py = ux;
    const float head = std::min(11.0f, std::max(5.0f, len * 0.22f));

    const ScreenPoint a{
        static_cast<int>(end.x - ux * head + px * head * 0.45f),
        static_cast<int>(end.y - uy * head + py * head * 0.45f)};
    const ScreenPoint b{
        static_cast<int>(end.x - ux * head - px * head * 0.45f),
        static_cast<int>(end.y - uy * head - py * head * 0.45f)};
    DrawLine(buffer, end.x, end.y, a.x, a.y, color);
    DrawLine(buffer, end.x, end.y, b.x, b.y, color);
}

void DrawMarker(PixelBuffer& buffer, ScreenPoint center, int radius, std::uint32_t color) {
    DrawCircle(buffer, center.x, center.y, radius, color);
    DrawLine(buffer, center.x - radius - 2, center.y, center.x + radius + 2, center.y, color);
    DrawLine(buffer, center.x, center.y - radius - 2, center.x, center.y + radius + 2, color);
}

void DrawWater(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    const int block = 4;
    for (int y = 0; y < buffer.height; y += block) {
        for (int x = 0; x < buffer.width; x += block) {
            const Vec3 world = ScreenToWorld(buffer, x + block / 2, y + block / 2, camera, game.metersPerPixel);
            const WaterSample sample = game.water.Sample(world);
            const std::uint32_t waterColor =
                ShadeOpenWater(sample, world, Vec3::Up(), 0.0f, game.time, 0.82f);
            FillRect(buffer, x, y, x + block, y + block, waterColor);
        }
    }

    const int gridMeters = 20;
    const int gridStepPixels = static_cast<int>(gridMeters / game.metersPerPixel);
    if (gridStepPixels > 12) {
        const std::uint32_t gridColor = Color(20, 85, 110);
        const int originX = static_cast<int>(buffer.width * 0.5f - camera.x / game.metersPerPixel);
        const int originY = static_cast<int>(buffer.height * 0.5f + camera.z / game.metersPerPixel);
        for (int x = originX % gridStepPixels; x < buffer.width; x += gridStepPixels) {
            DrawLine(buffer, x, 0, x, buffer.height - 1, gridColor);
        }
        for (int y = originY % gridStepPixels; y < buffer.height; y += gridStepPixels) {
            DrawLine(buffer, 0, y, buffer.width - 1, y, gridColor);
        }
    }
}

void DrawWake(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    for (const BoatRipplePatch& ripple : game.waterVfx.GetRipplePatches()) {
        const float alpha =
            Saturate(1.0f - ripple.age / std::max(ripple.lifetime, 0.01f)) *
            Saturate(ripple.intensity);
        const ScreenPoint s = WorldToScreen(buffer, ripple.position, camera, game.metersPerPixel);
        const int radius = std::max(1, static_cast<int>((ripple.radius + ripple.age * 0.45f) / game.metersPerPixel));
        const std::uint32_t color = LerpColor(Color(30, 80, 100), Color(190, 225, 230), alpha);
        for (int y = -radius; y <= radius; ++y) {
            for (int x = -radius; x <= radius; ++x) {
                if (x * x + y * y <= radius * radius) {
                    PutPixel(buffer, s.x + x, s.y + y, color);
                }
            }
        }
    }
}

void DrawWakeCrests(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    std::vector<WakeVisualCrestSegment> segments;
    CollectWakeVisualCrestSegments(game.water, segments);
    for (const WakeVisualCrestSegment& segment : segments) {
        const ScreenPoint pa = WorldToScreen(buffer, segment.start, camera, game.metersPerPixel);
        const ScreenPoint pb = WorldToScreen(buffer, segment.end, camera, game.metersPerPixel);
        const std::uint32_t color =
            LerpColor(Color(38, 92, 110), Color(224, 245, 246), Saturate(segment.strength * 1.25f));
        DrawLine(buffer, pa.x, pa.y, pb.x, pb.y, color);
    }
}

void DrawSurfaceFoam(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    for (const BoatFoamPatch& patch : game.waterVfx.GetFoamPatches()) {
        const float life = 1.0f - Saturate(patch.age / std::max(patch.lifetime, 0.01f));
        const float alpha = Saturate(life * patch.intensity);
        if (alpha <= 0.02f) {
            continue;
        }

        const ScreenPoint center = WorldToScreen(buffer, patch.position, camera, game.metersPerPixel);
        const Vec3 dir = NormalizeOr(ProjectOnPlane(patch.direction, Vec3::Up()), Vec3::Forward());
        const ScreenPoint front = WorldToScreen(buffer, patch.position + dir * patch.radius, camera, game.metersPerPixel);
        const int dx = front.x - center.x;
        const int dy = front.y - center.y;
        const int radius = std::max(1, static_cast<int>(patch.radius / game.metersPerPixel));
        const int count = std::max(1, std::min(5, 1 + static_cast<int>(patch.stretch * 2.0f)));
        const std::uint32_t color = LerpColor(Color(176, 218, 218), Color(239, 252, 250), alpha);
        for (int i = 0; i < count; ++i) {
            const float offset =
                (static_cast<float>(i) - static_cast<float>(count - 1) * 0.5f) * patch.stretch;
            DrawBlendedCircle(
                buffer,
                center.x + static_cast<int>(dx * offset),
                center.y + static_cast<int>(dy * offset),
                std::max(1, static_cast<int>(radius * (1.0f - 0.10f * std::abs(offset)))),
                color,
                alpha * (0.30f + 0.28f * life));
        }
    }
}

void DrawSpray(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    for (const BoatSprayParticle& particle : game.waterVfx.GetSprayParticles()) {
        const float alpha =
            Saturate(1.0f - particle.age / std::max(particle.lifetime, 0.01f)) *
            Saturate(particle.intensity);
        const ScreenPoint s = WorldToScreen(buffer, particle.position, camera, game.metersPerPixel);
        const int radius = std::max(1, static_cast<int>((particle.radius + particle.age * 0.7f) / game.metersPerPixel));
        const std::uint32_t color = LerpColor(Color(55, 105, 122), Color(232, 246, 246), alpha);
        DrawCircle(buffer, s.x, s.y, radius, color);
    }
}

bool CanDrawMeshyLivery(const GameState& game) {
    return game.boatKind == BoatKind::MeshyAsset &&
        game.loadedLiverySprite &&
        game.meshyLiverySprite.IsValid();
}

bool CanDrawMeshyTopDownLivery(const GameState& game) {
    return game.boatKind == BoatKind::MeshyAsset &&
        game.loadedLiverySprite &&
        game.meshyLiverySprite.HasAlphaBounds();
}

float MeshyVisualLength(const GameState& game) {
    return std::max(game.preset.hullDimensions.length * 1.02f, 0.1f);
}

float MeshyVisualBeam(const GameState& game) {
    return std::max(game.preset.hullDimensions.beam * 1.18f, 0.1f);
}

bool DrawTopDownLiverySprite(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    if (!CanDrawMeshyTopDownLivery(game)) {
        return false;
    }

    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Right()), Vec3::Up()), Cross(Vec3::Up(), forward));
    const float halfLength = MeshyVisualLength(game) * 0.5f;
    const float halfBeam = MeshyVisualBeam(game) * 0.5f;

    const std::array<Vec3, 4> corners = {
        state.position + forward * halfLength - right * halfBeam,
        state.position + forward * halfLength + right * halfBeam,
        state.position - forward * halfLength - right * halfBeam,
        state.position - forward * halfLength + right * halfBeam,
    };
    std::array<ScreenPoint, 4> screenCorners{};
    for (std::size_t i = 0; i < corners.size(); ++i) {
        screenCorners[i] = WorldToScreen(buffer, corners[i], camera, game.metersPerPixel);
    }

    const int minX = std::max(
        std::min({screenCorners[0].x, screenCorners[1].x, screenCorners[2].x, screenCorners[3].x}) - 2,
        0);
    const int maxX = std::min(
        std::max({screenCorners[0].x, screenCorners[1].x, screenCorners[2].x, screenCorners[3].x}) + 2,
        buffer.width - 1);
    const int minY = std::max(
        std::min({screenCorners[0].y, screenCorners[1].y, screenCorners[2].y, screenCorners[3].y}) - 2,
        0);
    const int maxY = std::min(
        std::max({screenCorners[0].y, screenCorners[1].y, screenCorners[2].y, screenCorners[3].y}) + 2,
        buffer.height - 1);

    for (int y = minY; y <= maxY; ++y) {
        for (int x = minX; x <= maxX; ++x) {
            const Vec3 world = ScreenToWorld(buffer, x, y, camera, game.metersPerPixel);
            const Vec3 delta = world - state.position;
            const float localRight = Dot(delta, right);
            const float localForward = Dot(delta, forward);
            if (std::abs(localRight) > halfBeam || std::abs(localForward) > halfLength) {
                continue;
            }

            const float u = 0.5f + localRight / (halfBeam * 2.0f);
            const float v = 0.5f - localForward / (halfLength * 2.0f);
            std::uint8_t r = 0;
            std::uint8_t g = 0;
            std::uint8_t b = 0;
            std::uint8_t a = 0;
            if (SampleSpritePixel(game.meshyLiverySprite, u, v, r, g, b, a)) {
                BlendPixel(buffer, x, y, r, g, b, a);
            }
        }
    }

    const Vec3 bow = state.position + forward * (game.preset.hullDimensions.length * 0.5f);
    const Vec3 stern = state.position - forward * (game.preset.hullDimensions.length * 0.5f);
    const Vec3 portStern = stern - right * (game.preset.hullDimensions.beam * 0.5f);
    const Vec3 starStern = stern + right * (game.preset.hullDimensions.beam * 0.5f);
    const ScreenPoint bowS = WorldToScreen(buffer, bow, camera, game.metersPerPixel);
    const ScreenPoint portSternS = WorldToScreen(buffer, portStern, camera, game.metersPerPixel);
    const ScreenPoint starSternS = WorldToScreen(buffer, starStern, camera, game.metersPerPixel);
    const std::uint32_t outline = Color(18, 28, 34);
    DrawLine(buffer, bowS.x, bowS.y, portSternS.x, portSternS.y, outline);
    DrawLine(buffer, bowS.x, bowS.y, starSternS.x, starSternS.y, outline);
    DrawLine(buffer, portSternS.x, portSternS.y, starSternS.x, starSternS.y, outline);
    return true;
}

void DrawBoat(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    if (DrawTopDownLiverySprite(buffer, game, camera)) {
        return;
    }

    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward = NormalizeOr(state.orientation.Rotate(Vec3::Forward()), Vec3::Forward());
    const Vec3 right = NormalizeOr(state.orientation.Rotate(Vec3::Right()), Vec3::Right());
    const float halfLength = game.preset.hullDimensions.length * 0.5f;
    const float halfBeam = game.preset.hullDimensions.beam * 0.5f;

    const Vec3 bow = state.position + forward * halfLength;
    const Vec3 stern = state.position - forward * halfLength;
    const Vec3 portStern = stern - right * halfBeam;
    const Vec3 starStern = stern + right * halfBeam;
    const Vec3 portMid = state.position - right * (halfBeam * 0.8f);
    const Vec3 starMid = state.position + right * (halfBeam * 0.8f);

    const ScreenPoint bowS = WorldToScreen(buffer, bow, camera, game.metersPerPixel);
    const ScreenPoint portSternS = WorldToScreen(buffer, portStern, camera, game.metersPerPixel);
    const ScreenPoint starSternS = WorldToScreen(buffer, starStern, camera, game.metersPerPixel);
    const ScreenPoint portMidS = WorldToScreen(buffer, portMid, camera, game.metersPerPixel);
    const ScreenPoint starMidS = WorldToScreen(buffer, starMid, camera, game.metersPerPixel);

    DrawTriangle(buffer, bowS, portMidS, starMidS, Color(230, 238, 235));
    DrawTriangle(buffer, portMidS, portSternS, starSternS, Color(205, 214, 216));
    DrawTriangle(buffer, portMidS, starSternS, starMidS, Color(218, 228, 228));

    DrawLine(buffer, bowS.x, bowS.y, portSternS.x, portSternS.y, Color(24, 34, 42));
    DrawLine(buffer, bowS.x, bowS.y, starSternS.x, starSternS.y, Color(24, 34, 42));
    DrawLine(buffer, portSternS.x, portSternS.y, starSternS.x, starSternS.y, Color(24, 34, 42));

    const Vec3 cockpit = state.position + forward * 0.3f;
    const ScreenPoint c = WorldToScreen(buffer, cockpit, camera, game.metersPerPixel);
    FillRect(buffer, c.x - 7, c.y - 5, c.x + 7, c.y + 6, Color(35, 70, 82));
}

void DrawPerspectiveBackground(PixelBuffer& buffer) {
    const int horizon = static_cast<int>(buffer.height * 0.48f);
    for (int y = 0; y < buffer.height; ++y) {
        const bool sky = y < horizon;
        const float t = sky
            ? static_cast<float>(y) / std::max(horizon, 1)
            : static_cast<float>(y - horizon) / std::max(buffer.height - horizon, 1);
        const std::uint32_t color = sky
            ? LerpColor(Color(118, 170, 200), Color(193, 218, 226), t)
            : LerpColor(Color(20, 76, 100), Color(6, 38, 62), t);
        FillRect(buffer, 0, y, buffer.width, y + 1, color);
    }
}

void DrawProjectedWaterLine(
    PixelBuffer& buffer,
    const Camera3D& camera,
    const OpenWaterWaveSurface& water,
    const Vec3& start,
    const Vec3& end,
    int segments,
    std::uint32_t color,
    float foamVisibility) {
    ProjectedPoint previous;
    std::uint32_t previousColor = color;
    for (int i = 0; i <= segments; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(segments);
        Vec3 point = start + (end - start) * t;
        const WaterSample sample = water.Sample(point);
        point.y = sample.height;
        const ProjectedPoint projected = ProjectPoint(buffer, camera, point);
        const std::uint32_t sampleColor = ApplyFoamTint(color, sample.aeration, foamVisibility);
        if (projected.visible && previous.visible) {
            DrawLine(
                buffer,
                previous.screen.x,
                previous.screen.y,
                projected.screen.x,
                projected.screen.y,
                LerpColor(previousColor, sampleColor, 0.5f));
        }
        previous = projected;
        previousColor = sampleColor;
    }
}

struct RenderWaterVertex {
    Vec3 world = Vec3::Zero();
    ProjectedPoint projected;
    std::uint32_t color = 0;
};

struct ColoredScreenPoint {
    float x = 0.0f;
    float y = 0.0f;
    float r = 0.0f;
    float g = 0.0f;
    float b = 0.0f;
};

struct RenderWaterTriangle {
    ColoredScreenPoint a;
    ColoredScreenPoint b;
    ColoredScreenPoint c;
    float depth = 0.0f;
};

void DrawGouraudWaterTriangle(
    PixelBuffer& buffer,
    const ColoredScreenPoint& p0,
    const ColoredScreenPoint& p1,
    const ColoredScreenPoint& p2) {
    const int minX = std::max(static_cast<int>(std::floor(std::min({p0.x, p1.x, p2.x}))), 0);
    const int maxX = std::min(static_cast<int>(std::ceil(std::max({p0.x, p1.x, p2.x}))), buffer.width - 1);
    const int minY = std::max(static_cast<int>(std::floor(std::min({p0.y, p1.y, p2.y}))), 0);
    const int maxY = std::min(static_cast<int>(std::ceil(std::max({p0.y, p1.y, p2.y}))), buffer.height - 1);
    auto edge = [](const ColoredScreenPoint& a, const ColoredScreenPoint& b, float x, float y) {
        return (x - a.x) * (b.y - a.y) - (y - a.y) * (b.x - a.x);
    };

    const float area = edge(p0, p1, p2.x, p2.y);
    if (std::abs(area) < 1.0e-4f) {
        return;
    }

    for (int y = minY; y <= maxY; ++y) {
        for (int x = minX; x <= maxX; ++x) {
            const float px = static_cast<float>(x) + 0.5f;
            const float py = static_cast<float>(y) + 0.5f;
            const float w0 = edge(p1, p2, px, py) / area;
            const float w1 = edge(p2, p0, px, py) / area;
            const float w2 = edge(p0, p1, px, py) / area;
            if (w0 < -0.001f || w1 < -0.001f || w2 < -0.001f) {
                continue;
            }

            PutPixel(
                buffer,
                x,
                y,
                Color(
                    static_cast<std::uint8_t>(Clamp(p0.r * w0 + p1.r * w1 + p2.r * w2, 0.0f, 255.0f)),
                    static_cast<std::uint8_t>(Clamp(p0.g * w0 + p1.g * w1 + p2.g * w2, 0.0f, 255.0f)),
                    static_cast<std::uint8_t>(Clamp(p0.b * w0 + p1.b * w1 + p2.b * w2, 0.0f, 255.0f))));
        }
    }
}

float WaterGridDistance(float t) {
    return 3.0f + (620.0f - 3.0f) * std::pow(Saturate(t), 1.72f);
}

float WaterGridHalfWidth(const PixelBuffer& buffer, const Camera3D& camera, float distance) {
    const float screenHalfRatio =
        static_cast<float>(buffer.width) * 0.58f / std::max(camera.focalLength, 1.0f);
    return std::max(18.0f, distance * screenHalfRatio + 16.0f);
}

void PushWaterTriangle(
    std::vector<RenderWaterTriangle>& triangles,
    const PixelBuffer& buffer,
    const GameState& game,
    const Camera3D& camera,
    const RenderWaterVertex& a,
    const RenderWaterVertex& b,
    const RenderWaterVertex& c) {
    if (!a.projected.visible || !b.projected.visible || !c.projected.visible) {
        return;
    }
    if ((a.projected.screen.x < 0 && b.projected.screen.x < 0 && c.projected.screen.x < 0) ||
        (a.projected.screen.x >= buffer.width && b.projected.screen.x >= buffer.width && c.projected.screen.x >= buffer.width) ||
        (a.projected.screen.y < 0 && b.projected.screen.y < 0 && c.projected.screen.y < 0) ||
        (a.projected.screen.y >= buffer.height && b.projected.screen.y >= buffer.height && c.projected.screen.y >= buffer.height)) {
        return;
    }

    RenderWaterTriangle triangle;
    triangle.a = ColoredScreenPoint{
        static_cast<float>(a.projected.screen.x),
        static_cast<float>(a.projected.screen.y),
        static_cast<float>((a.color >> 16u) & 0xFFu),
        static_cast<float>((a.color >> 8u) & 0xFFu),
        static_cast<float>(a.color & 0xFFu)};
    triangle.b = ColoredScreenPoint{
        static_cast<float>(b.projected.screen.x),
        static_cast<float>(b.projected.screen.y),
        static_cast<float>((b.color >> 16u) & 0xFFu),
        static_cast<float>((b.color >> 8u) & 0xFFu),
        static_cast<float>(b.color & 0xFFu)};
    triangle.c = ColoredScreenPoint{
        static_cast<float>(c.projected.screen.x),
        static_cast<float>(c.projected.screen.y),
        static_cast<float>((c.color >> 16u) & 0xFFu),
        static_cast<float>((c.color >> 8u) & 0xFFu),
        static_cast<float>(c.color & 0xFFu)};
    triangle.depth = (a.projected.depth + b.projected.depth + c.projected.depth) / 3.0f;
    triangles.push_back(triangle);
}

void DrawPerspectiveDisplacedWaterSurface(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    constexpr int kRows = 66;
    constexpr int kCols = 106;
    const Vec3 viewForward =
        NormalizeOr(ProjectOnPlane(camera.forward, Vec3::Up()), Vec3::Forward());
    const Vec3 viewRight =
        NormalizeOr(ProjectOnPlane(camera.right, Vec3::Up()), Cross(Vec3::Up(), viewForward));
    const Vec3 origin(camera.position.x, 0.0f, camera.position.z);

    std::vector<RenderWaterVertex> vertices(
        static_cast<std::size_t>((kRows + 1) * (kCols + 1)));
    auto vertexAt = [&](int row, int col) -> RenderWaterVertex& {
        return vertices[static_cast<std::size_t>(row * (kCols + 1) + col)];
    };

    for (int row = 0; row <= kRows; ++row) {
        const float rowT = static_cast<float>(row) / static_cast<float>(kRows);
        const float distance = WaterGridDistance(rowT);
        const float halfWidth = WaterGridHalfWidth(buffer, camera, distance);
        for (int col = 0; col <= kCols; ++col) {
            const float u = static_cast<float>(col) / static_cast<float>(kCols);
            Vec3 point =
                origin +
                viewForward * distance +
                viewRight * ((u * 2.0f - 1.0f) * halfWidth);
            const WaterSample sample = game.water.Sample(point);
            point.y = sample.height;
            point = ChoppyWaterVisualPosition(sample, point, 0.72f, 0.58f);
            const float cameraDistance = Length(point - camera.position);
            const Vec3 viewToCamera = NormalizeOr(camera.position - point, Vec3::Up());
            RenderWaterVertex& vertex = vertexAt(row, col);
            vertex.world = point;
            vertex.projected = ProjectPoint(buffer, camera, point);
            vertex.color = ShadeOpenWater(sample, point, viewToCamera, cameraDistance, game.time, 0.92f);
        }
    }

    std::vector<RenderWaterTriangle> triangles;
    triangles.reserve(static_cast<std::size_t>(kRows * kCols * 2));
    for (int row = 0; row < kRows; ++row) {
        for (int col = 0; col < kCols; ++col) {
            const RenderWaterVertex& a = vertexAt(row, col);
            const RenderWaterVertex& b = vertexAt(row, col + 1);
            const RenderWaterVertex& c = vertexAt(row + 1, col);
            const RenderWaterVertex& d = vertexAt(row + 1, col + 1);
            PushWaterTriangle(triangles, buffer, game, camera, a, c, b);
            PushWaterTriangle(triangles, buffer, game, camera, b, c, d);
        }
    }

    std::sort(
        triangles.begin(),
        triangles.end(),
        [](const RenderWaterTriangle& a, const RenderWaterTriangle& b) {
            return a.depth > b.depth;
        });

    for (const RenderWaterTriangle& triangle : triangles) {
        DrawGouraudWaterTriangle(buffer, triangle.a, triangle.b, triangle.c);
    }
}

void DrawPerspectiveWaterMesh(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    DrawPerspectiveDisplacedWaterSurface(buffer, game, camera);
    if (game.visualDebugMode < 3) {
        return;
    }

    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 boatForward = NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 boatRight = NormalizeOr(Cross(Vec3::Up(), boatForward), Vec3::Right());
    const Vec3 origin = state.position + boatForward * 12.0f;

    for (float z = 10.0f; z <= 230.0f; z += 18.0f) {
        const float fade = Saturate(1.0f - z / 240.0f);
        const std::uint32_t color = LerpColor(Color(18, 72, 82), Color(86, 152, 160), fade);
        DrawProjectedWaterLine(
            buffer,
            camera,
            game.water,
            origin + boatForward * z - boatRight * 85.0f,
            origin + boatForward * z + boatRight * 85.0f,
            34,
            color,
            0.85f);
    }

    for (float x = -90.0f; x <= 90.0f; x += 18.0f) {
        const float sideFade = Saturate(1.0f - std::abs(x) / 105.0f);
        DrawProjectedWaterLine(
            buffer,
            camera,
            game.water,
            origin + boatRight * x + boatForward * 6.0f,
            origin + boatRight * x + boatForward * 220.0f,
            42,
            Color(17, 76, 88),
            0.38f + 0.22f * sideFade);
    }
}

void DrawPerspectiveFoamFlecks(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    if (game.seaState <= 0) {
        return;
    }

    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());

    for (int iz = -1; iz <= 13; ++iz) {
        for (int ix = -6; ix <= 6; ++ix) {
            Vec3 p = state.position + forward * (static_cast<float>(iz) * 4.0f) +
                     right * (static_cast<float>(ix) * 4.0f);
            const WaterSample sample = game.water.Sample(p);
            const float foamBlend = FoamBlendFromAeration(sample.aeration);
            if (foamBlend <= 0.04f) {
                continue;
            }

            const float sparse = Hash01(p.x * 0.31f + p.z * 0.17f + game.time * 0.63f);
            if (sparse > 0.68f + foamBlend * 0.22f) {
                continue;
            }

            p.y = sample.height + 0.035f;
            const ProjectedPoint projected = ProjectPoint(buffer, camera, p);
            if (!projected.visible) {
                continue;
            }

            const int radius = 1 + static_cast<int>(foamBlend * 3.0f);
            const std::uint32_t color = LerpColor(Color(128, 188, 194), Color(235, 250, 250), foamBlend);
            DrawCircle(buffer, projected.screen.x, projected.screen.y, radius, color);
        }
    }
}

void DrawPerspectiveWake(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    for (const BoatRipplePatch& ripple : game.waterVfx.GetRipplePatches()) {
        Vec3 wakeWorld = ripple.position;
        wakeWorld.y = game.water.Sample(wakeWorld).height + 0.03f;
        const ProjectedPoint projected = ProjectPoint(buffer, camera, wakeWorld);
        if (!projected.visible) {
            continue;
        }

        const float alpha =
            Saturate(1.0f - ripple.age / std::max(ripple.lifetime, 0.01f)) *
            Saturate(ripple.intensity);
        const int radius = std::max(
            1,
            static_cast<int>((18.0f / projected.depth) * (0.45f + ripple.radius * 0.12f + ripple.age * 0.08f)));
        const std::uint32_t color = LerpColor(Color(34, 98, 114), Color(218, 244, 242), alpha);
        DrawBlendedCircle(buffer, projected.screen.x, projected.screen.y, radius, color, alpha * 0.22f);
    }
}

void DrawPerspectiveWakeCrests(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    std::vector<WakeVisualCrestSegment> segments;
    CollectWakeVisualCrestSegments(game.water, segments);
    for (const WakeVisualCrestSegment& segment : segments) {
        const ProjectedPoint pa = ProjectPoint(buffer, camera, segment.start);
        const ProjectedPoint pb = ProjectPoint(buffer, camera, segment.end);
        if (!pa.visible || !pb.visible) {
            continue;
        }

        const float depthFade = Saturate(1.0f - (std::min(pa.depth, pb.depth) - 16.0f) / 145.0f);
        const std::uint32_t color = LerpColor(
            Color(38, 96, 116),
            Color(226, 247, 247),
            Saturate(segment.strength * 1.35f * depthFade));
        DrawLine(buffer, pa.screen.x, pa.screen.y, pb.screen.x, pb.screen.y, color);
    }
}

void DrawPerspectiveSurfaceFoam(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    for (const BoatFoamPatch& patch : game.waterVfx.GetFoamPatches()) {
        const float life = 1.0f - Saturate(patch.age / std::max(patch.lifetime, 0.01f));
        const float alpha = Saturate(life * patch.intensity);
        if (alpha <= 0.02f) {
            continue;
        }

        Vec3 centerWorld = patch.position;
        centerWorld.y = game.water.Sample(centerWorld).height + 0.035f;
        const ProjectedPoint center = ProjectPoint(buffer, camera, centerWorld);
        if (!center.visible) {
            continue;
        }

        const Vec3 dir = NormalizeOr(ProjectOnPlane(patch.direction, Vec3::Up()), Vec3::Forward());
        const ProjectedPoint front = ProjectPoint(buffer, camera, centerWorld + dir * patch.radius);
        const int dx = front.visible ? front.screen.x - center.screen.x : 0;
        const int dy = front.visible ? front.screen.y - center.screen.y : 0;
        const int radius = std::max(
            1,
            static_cast<int>(patch.radius / std::max(center.depth, 0.2f) * camera.focalLength * 0.28f));
        const int count = std::max(1, std::min(5, 1 + static_cast<int>(patch.stretch * 2.0f)));
        const std::uint32_t color = LerpColor(Color(168, 216, 218), Color(242, 252, 250), alpha);
        for (int i = 0; i < count; ++i) {
            const float offset =
                (static_cast<float>(i) - static_cast<float>(count - 1) * 0.5f) * patch.stretch;
            DrawBlendedCircle(
                buffer,
                center.screen.x + static_cast<int>(dx * offset),
                center.screen.y + static_cast<int>(dy * offset),
                std::max(1, static_cast<int>(radius * (1.0f - 0.12f * std::abs(offset)))),
                color,
                alpha * (0.20f + 0.24f * life));
        }
    }
}

void DrawPerspectiveSpray(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    for (const BoatSprayParticle& particle : game.waterVfx.GetSprayParticles()) {
        const ProjectedPoint projected = ProjectPoint(buffer, camera, particle.position);
        if (!projected.visible) {
            continue;
        }

        const float alpha =
            Saturate(1.0f - particle.age / std::max(particle.lifetime, 0.01f)) *
            Saturate(particle.intensity);
        const int radius = std::max(1, static_cast<int>((55.0f / projected.depth) * particle.radius));
        const std::uint32_t color = LerpColor(Color(58, 112, 130), Color(238, 250, 250), alpha);
        DrawCircle(buffer, projected.screen.x, projected.screen.y, radius, color);
    }
}

Vec3 BoatLocalToWorld(const RigidBodyState& state, const Vec3& local) {
    return state.position + state.orientation.Rotate(local);
}

void DrawPerspectiveTriangle(
    PixelBuffer& buffer,
    const Camera3D& camera,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    std::uint32_t color) {
    const ProjectedPoint pa = ProjectPoint(buffer, camera, a);
    const ProjectedPoint pb = ProjectPoint(buffer, camera, b);
    const ProjectedPoint pc = ProjectPoint(buffer, camera, c);
    if (!pa.visible || !pb.visible || !pc.visible) {
        return;
    }
    DrawTriangle(buffer, pa.screen, pb.screen, pc.screen, color);
}

struct TexturedWorldPoint {
    Vec3 world;
    float u = 0.0f;
    float v = 0.0f;
};

void DrawPerspectiveTexturedTriangle(
    PixelBuffer& buffer,
    const Camera3D& camera,
    const LiverySprite& sprite,
    const TexturedWorldPoint& a,
    const TexturedWorldPoint& b,
    const TexturedWorldPoint& c) {
    const ProjectedPoint pa = ProjectPoint(buffer, camera, a.world);
    const ProjectedPoint pb = ProjectPoint(buffer, camera, b.world);
    const ProjectedPoint pc = ProjectPoint(buffer, camera, c.world);
    if (!pa.visible || !pb.visible || !pc.visible) {
        return;
    }

    DrawTexturedScreenTriangle(
        buffer,
        sprite,
        TexturedScreenPoint{static_cast<float>(pa.screen.x), static_cast<float>(pa.screen.y), a.u, a.v},
        TexturedScreenPoint{static_cast<float>(pb.screen.x), static_cast<float>(pb.screen.y), b.u, b.v},
        TexturedScreenPoint{static_cast<float>(pc.screen.x), static_cast<float>(pc.screen.y), c.u, c.v});
}

void DrawPerspectiveLine(PixelBuffer& buffer, const Camera3D& camera, const Vec3& a, const Vec3& b, std::uint32_t color) {
    const ProjectedPoint pa = ProjectPoint(buffer, camera, a);
    const ProjectedPoint pb = ProjectPoint(buffer, camera, b);
    if (!pa.visible || !pb.visible) {
        return;
    }
    DrawLine(buffer, pa.screen.x, pa.screen.y, pb.screen.x, pb.screen.y, color);
}

struct RenderVisualTriangle {
    ScreenPoint a;
    ScreenPoint b;
    ScreenPoint c;
    float depth = 0.0f;
    std::uint32_t color = 0;
};

std::uint32_t ShadedVertexColor(
    const VisualVertex& a,
    const VisualVertex& b,
    const VisualVertex& c,
    const Vec3& normalWorld) {
    const Vec3 light = NormalizeOr(Vec3(-0.32f, 0.82f, -0.28f), Vec3::Up());
    const float diffuse = std::max(Dot(normalWorld, light), 0.0f);
    const float sky = Saturate(normalWorld.y * 0.5f + 0.5f);
    const float shade = Clamp(0.36f + diffuse * 0.52f + sky * 0.18f, 0.30f, 1.16f);
    const int r = static_cast<int>((static_cast<int>(a.r) + b.r + c.r) / 3 * shade);
    const int g = static_cast<int>((static_cast<int>(a.g) + b.g + c.g) / 3 * shade);
    const int blue = static_cast<int>((static_cast<int>(a.b) + b.b + c.b) / 3 * shade);
    return Color(
        static_cast<std::uint8_t>(std::clamp(r, 0, 255)),
        static_cast<std::uint8_t>(std::clamp(g, 0, 255)),
        static_cast<std::uint8_t>(std::clamp(blue, 0, 255)));
}

bool DrawPerspectiveVisualMesh(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    if (game.boatKind != BoatKind::MeshyAsset || !game.loadedVisualMesh || !game.meshyVisualMesh.IsValid()) {
        return false;
    }

    const RigidBodyState& state = game.simulator.GetState();
    std::vector<RenderVisualTriangle> projectedTriangles;
    projectedTriangles.reserve(game.meshyVisualMesh.triangles.size());

    for (const VisualTriangle& tri : game.meshyVisualMesh.triangles) {
        const VisualVertex& va = game.meshyVisualMesh.vertices[static_cast<std::size_t>(tri.a)];
        const VisualVertex& vb = game.meshyVisualMesh.vertices[static_cast<std::size_t>(tri.b)];
        const VisualVertex& vc = game.meshyVisualMesh.vertices[static_cast<std::size_t>(tri.c)];
        const Vec3 a = BoatLocalToWorld(state, va.localPosition);
        const Vec3 b = BoatLocalToWorld(state, vb.localPosition);
        const Vec3 c = BoatLocalToWorld(state, vc.localPosition);
        const ProjectedPoint pa = ProjectPoint(buffer, camera, a);
        const ProjectedPoint pb = ProjectPoint(buffer, camera, b);
        const ProjectedPoint pc = ProjectPoint(buffer, camera, c);
        if (!pa.visible || !pb.visible || !pc.visible) {
            continue;
        }
        if ((pa.screen.x < 0 && pb.screen.x < 0 && pc.screen.x < 0) ||
            (pa.screen.x >= buffer.width && pb.screen.x >= buffer.width && pc.screen.x >= buffer.width) ||
            (pa.screen.y < 0 && pb.screen.y < 0 && pc.screen.y < 0) ||
            (pa.screen.y >= buffer.height && pb.screen.y >= buffer.height && pc.screen.y >= buffer.height)) {
            continue;
        }

        const Vec3 normal = NormalizeOr(Cross(b - a, c - a), Vec3::Up());
        const Vec3 center = (a + b + c) / 3.0f;
        if (Dot(normal, camera.position - center) <= -0.02f) {
            continue;
        }

        RenderVisualTriangle renderTri;
        renderTri.a = pa.screen;
        renderTri.b = pb.screen;
        renderTri.c = pc.screen;
        renderTri.depth = (pa.depth + pb.depth + pc.depth) / 3.0f;
        renderTri.color = ShadedVertexColor(va, vb, vc, normal);
        projectedTriangles.push_back(renderTri);
    }

    std::sort(
        projectedTriangles.begin(),
        projectedTriangles.end(),
        [](const RenderVisualTriangle& a, const RenderVisualTriangle& b) {
            return a.depth > b.depth;
        });

    for (const RenderVisualTriangle& tri : projectedTriangles) {
        DrawTriangle(buffer, tri.a, tri.b, tri.c, tri.color);
    }
    return true;
}

bool DrawPerspectiveLiverySprite(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    if (!CanDrawMeshyTopDownLivery(game)) {
        return false;
    }

    const RigidBodyState& state = game.simulator.GetState();
    const float halfLength = MeshyVisualLength(game) * 0.5f;
    const float halfBeam = MeshyVisualBeam(game) * 0.5f;
    const float topHeight = std::max(game.preset.hullDimensions.freeboard * 0.64f, 0.24f);

    const TexturedWorldPoint portStern{
        BoatLocalToWorld(state, Vec3(-halfBeam, topHeight, -halfLength)),
        0.0f,
        1.0f};
    const TexturedWorldPoint starStern{
        BoatLocalToWorld(state, Vec3(halfBeam, topHeight, -halfLength)),
        1.0f,
        1.0f};
    const TexturedWorldPoint starBow{
        BoatLocalToWorld(state, Vec3(halfBeam, topHeight, halfLength)),
        1.0f,
        0.0f};
    const TexturedWorldPoint portBow{
        BoatLocalToWorld(state, Vec3(-halfBeam, topHeight, halfLength)),
        0.0f,
        0.0f};

    DrawPerspectiveTexturedTriangle(buffer, camera, game.meshyLiverySprite, portStern, starStern, starBow);
    DrawPerspectiveTexturedTriangle(buffer, camera, game.meshyLiverySprite, portStern, starBow, portBow);
    return true;
}

void DrawPerspectiveBoat(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    if (DrawPerspectiveVisualMesh(buffer, game, camera)) {
        return;
    }

    const RigidBodyState& state = game.simulator.GetState();
    const float halfLength = game.preset.hullDimensions.length * 0.5f;
    const float halfBeam = game.preset.hullDimensions.beam * 0.5f;
    const float deckHeight = game.preset.hullDimensions.freeboard * 0.55f;
    const float bowHeight = game.preset.hullDimensions.freeboard * 0.28f;
    const bool meshy = game.boatKind == BoatKind::MeshyAsset;

    const Vec3 bow = BoatLocalToWorld(state, Vec3(0.0f, bowHeight, halfLength));
    const Vec3 keelBow = BoatLocalToWorld(state, Vec3(0.0f, -0.45f, halfLength * 0.75f));
    const Vec3 portStern = BoatLocalToWorld(state, Vec3(-halfBeam, 0.05f, -halfLength));
    const Vec3 starStern = BoatLocalToWorld(state, Vec3(halfBeam, 0.05f, -halfLength));
    const Vec3 portMid = BoatLocalToWorld(state, Vec3(-halfBeam * 0.9f, 0.12f, 0.2f));
    const Vec3 starMid = BoatLocalToWorld(state, Vec3(halfBeam * 0.9f, 0.12f, 0.2f));
    const Vec3 deckA = BoatLocalToWorld(state, Vec3(-halfBeam * 0.55f, deckHeight, -halfLength * 0.22f));
    const Vec3 deckB = BoatLocalToWorld(state, Vec3(halfBeam * 0.55f, deckHeight, -halfLength * 0.22f));
    const Vec3 deckC = BoatLocalToWorld(state, Vec3(halfBeam * 0.40f, deckHeight * 0.96f, halfLength * 0.28f));
    const Vec3 deckD = BoatLocalToWorld(state, Vec3(-halfBeam * 0.40f, deckHeight * 0.96f, halfLength * 0.28f));

    const std::uint32_t foreDeck = meshy ? Color(218, 38, 36) : Color(235, 242, 238);
    const std::uint32_t aftDeck = meshy ? Color(172, 26, 26) : Color(200, 214, 216);
    const std::uint32_t sideDeck = meshy ? Color(196, 32, 30) : Color(214, 228, 228);
    const std::uint32_t portBottom = meshy ? Color(214, 222, 218) : Color(170, 190, 196);
    const std::uint32_t starBottom = meshy ? Color(232, 238, 234) : Color(185, 205, 210);
    const std::uint32_t cockpitA = meshy ? Color(28, 36, 40) : Color(42, 83, 96);
    const std::uint32_t cockpitB = meshy ? Color(38, 46, 50) : Color(52, 98, 110);

    DrawPerspectiveTriangle(buffer, camera, bow, portMid, starMid, foreDeck);
    DrawPerspectiveTriangle(buffer, camera, portMid, portStern, starStern, aftDeck);
    DrawPerspectiveTriangle(buffer, camera, portMid, starStern, starMid, sideDeck);
    DrawPerspectiveTriangle(buffer, camera, keelBow, portStern, bow, portBottom);
    DrawPerspectiveTriangle(buffer, camera, keelBow, bow, starStern, starBottom);
    DrawPerspectiveTriangle(buffer, camera, deckA, deckB, deckC, cockpitA);
    DrawPerspectiveTriangle(buffer, camera, deckA, deckC, deckD, cockpitB);

    DrawPerspectiveLiverySprite(buffer, game, camera);

    if (meshy) {
        const Vec3 portStripeA = BoatLocalToWorld(state, Vec3(-halfBeam * 0.94f, 0.13f, -halfLength * 0.82f));
        const Vec3 portStripeB = BoatLocalToWorld(state, Vec3(-halfBeam * 0.86f, 0.22f, halfLength * 0.56f));
        const Vec3 starStripeA = BoatLocalToWorld(state, Vec3(halfBeam * 0.94f, 0.13f, -halfLength * 0.82f));
        const Vec3 starStripeB = BoatLocalToWorld(state, Vec3(halfBeam * 0.86f, 0.22f, halfLength * 0.56f));
        const std::uint32_t stripe = Color(246, 248, 242);
        DrawPerspectiveLine(buffer, camera, portStripeA, portStripeB, stripe);
        DrawPerspectiveLine(buffer, camera, starStripeA, starStripeB, stripe);
    }

    const std::uint32_t outline = Color(20, 32, 38);
    DrawPerspectiveLine(buffer, camera, bow, portStern, outline);
    DrawPerspectiveLine(buffer, camera, bow, starStern, outline);
    DrawPerspectiveLine(buffer, camera, portStern, starStern, outline);
    DrawPerspectiveLine(buffer, camera, deckA, deckB, outline);
    DrawPerspectiveLine(buffer, camera, deckB, deckC, outline);
    DrawPerspectiveLine(buffer, camera, deckC, deckD, outline);
    DrawPerspectiveLine(buffer, camera, deckD, deckA, outline);
}

Vec3 AverageControlSurfacePositionWorld(const RigidBodyState& state, const BoatHydroParams& params) {
    if (params.controlSurfaces.empty()) {
        return state.position;
    }

    Vec3 local = Vec3::Zero();
    for (const HydroControlSurface& surface : params.controlSurfaces) {
        local += surface.localPosition;
    }
    local = local / static_cast<float>(params.controlSurfaces.size());
    return BoatLocalToWorld(state, local);
}

Vec3 AverageTrimTabPositionWorld(const RigidBodyState& state, const BoatHydroParams& params) {
    if (params.trimTabs.empty()) {
        return state.position;
    }

    Vec3 local = Vec3::Zero();
    for (const HydroTrimTab& tab : params.trimTabs) {
        local += tab.localPosition;
    }
    local = local / static_cast<float>(params.trimTabs.size());
    return BoatLocalToWorld(state, local);
}

void DrawTopDownMarker(
    PixelBuffer& buffer,
    const Vec3& camera,
    float metersPerPixel,
    const Vec3& world,
    std::uint32_t color,
    int radius = 4) {
    const ScreenPoint p = WorldToScreen(buffer, world, camera, metersPerPixel);
    DrawMarker(buffer, p, radius, color);
}

void DrawTopDownForce(
    PixelBuffer& buffer,
    const Vec3& camera,
    float metersPerPixel,
    const Vec3& point,
    const Vec3& force,
    std::uint32_t color) {
    if (!IsFinite(point) || !IsFinite(force) || LengthSquared(force) < 1.0f) {
        return;
    }

    const Vec3 horizontalForce = ProjectOnPlane(force, Vec3::Up());
    const float horizontalMagnitude = Length(horizontalForce);
    if (horizontalMagnitude > 25.0f) {
        const Vec3 end =
            point +
            ClampVectorMagnitude(horizontalForce * kForceVectorScale, kMaxForceVectorMeters);
        DrawScreenArrow(
            buffer,
            WorldToScreen(buffer, point, camera, metersPerPixel),
            WorldToScreen(buffer, end, camera, metersPerPixel),
            color);
    }

    const float verticalMagnitude = std::abs(force.y);
    if (verticalMagnitude > 200.0f) {
        const ScreenPoint p = WorldToScreen(buffer, point, camera, metersPerPixel);
        const int radius = 2 + static_cast<int>(Saturate(verticalMagnitude / 35000.0f) * 8.0f);
        DrawCircle(buffer, p.x, p.y, radius, color);
    }
}

void DrawPerspectiveMarker(
    PixelBuffer& buffer,
    const Camera3D& camera,
    const Vec3& world,
    std::uint32_t color,
    int radius = 4) {
    const ProjectedPoint p = ProjectPoint(buffer, camera, world);
    if (!p.visible) {
        return;
    }
    DrawMarker(buffer, p.screen, radius, color);
}

void DrawPerspectiveForce(
    PixelBuffer& buffer,
    const Camera3D& camera,
    const Vec3& point,
    const Vec3& force,
    std::uint32_t color) {
    if (!IsFinite(point) || !IsFinite(force) || LengthSquared(force) < 1.0f) {
        return;
    }

    const Vec3 end = point + ClampVectorMagnitude(force * kForceVectorScale, kMaxForceVectorMeters);
    const ProjectedPoint a = ProjectPoint(buffer, camera, point);
    const ProjectedPoint b = ProjectPoint(buffer, camera, end);
    if (!a.visible || !b.visible) {
        return;
    }
    DrawScreenArrow(buffer, a.screen, b.screen, color);
}

struct DebugPoints {
    Vec3 center = Vec3::Zero();
    Vec3 bow = Vec3::Zero();
    Vec3 stern = Vec3::Zero();
    Vec3 port = Vec3::Zero();
    Vec3 starboard = Vec3::Zero();
};

DebugPoints MakeDebugFootprint(const GameState& game) {
    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Right()), Vec3::Up()), Vec3::Right());
    const float length = std::max(game.preset.hullDimensions.length, 1.0f);
    const float beam = std::max(game.preset.hullDimensions.beam, 1.0f);

    DebugPoints points;
    points.center = state.position;
    points.bow = state.position + forward * (length * 0.5f);
    points.stern = state.position - forward * (length * 0.5f);
    points.port = state.position - right * (beam * 0.5f);
    points.starboard = state.position + right * (beam * 0.5f);
    return points;
}

void DrawTopDownAerationSamples(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    if (game.seaState <= 0) {
        return;
    }

    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());
    for (int iz = -4; iz <= 8; ++iz) {
        for (int ix = -5; ix <= 5; ++ix) {
            Vec3 p = state.position + forward * (static_cast<float>(iz) * 3.0f) +
                     right * (static_cast<float>(ix) * 3.0f);
            const WaterSample sample = game.water.Sample(p);
            if (sample.aeration <= 0.025f) {
                continue;
            }
            p.y = sample.height;
            const ScreenPoint s = WorldToScreen(buffer, p, camera, game.metersPerPixel);
            const int radius = 1 + static_cast<int>(sample.aeration * 6.0f);
            DrawCircle(buffer, s.x, s.y, radius, Color(214, 246, 246));
        }
    }
}

void DrawPerspectiveAerationSamples(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    if (game.seaState <= 0) {
        return;
    }

    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());
    for (int iz = -2; iz <= 12; ++iz) {
        for (int ix = -5; ix <= 5; ++ix) {
            Vec3 p = state.position + forward * (static_cast<float>(iz) * 3.5f) +
                     right * (static_cast<float>(ix) * 3.5f);
            const WaterSample sample = game.water.Sample(p);
            if (sample.aeration <= 0.025f) {
                continue;
            }
            p.y = sample.height + 0.03f;
            const ProjectedPoint projected = ProjectPoint(buffer, camera, p);
            if (!projected.visible) {
                continue;
            }
            const int radius = 1 + static_cast<int>(sample.aeration * 5.0f);
            DrawCircle(buffer, projected.screen.x, projected.screen.y, radius, Color(214, 246, 246));
        }
    }
}

void DrawTopDownWaterDebug(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    const DebugPoints points = MakeDebugFootprint(game);
    DrawLine(
        buffer,
        WorldToScreen(buffer, points.bow, camera, game.metersPerPixel).x,
        WorldToScreen(buffer, points.bow, camera, game.metersPerPixel).y,
        WorldToScreen(buffer, points.stern, camera, game.metersPerPixel).x,
        WorldToScreen(buffer, points.stern, camera, game.metersPerPixel).y,
        Color(180, 230, 235));
    DrawLine(
        buffer,
        WorldToScreen(buffer, points.port, camera, game.metersPerPixel).x,
        WorldToScreen(buffer, points.port, camera, game.metersPerPixel).y,
        WorldToScreen(buffer, points.starboard, camera, game.metersPerPixel).x,
        WorldToScreen(buffer, points.starboard, camera, game.metersPerPixel).y,
        Color(180, 230, 235));
    DrawTopDownMarker(buffer, camera, game.metersPerPixel, points.center, Color(235, 245, 245), 3);
    DrawTopDownMarker(buffer, camera, game.metersPerPixel, points.bow, Color(250, 245, 170), 3);
    DrawTopDownMarker(buffer, camera, game.metersPerPixel, points.stern, Color(140, 210, 250), 3);
    DrawTopDownMarker(buffer, camera, game.metersPerPixel, points.port, Color(210, 235, 255), 3);
    DrawTopDownMarker(buffer, camera, game.metersPerPixel, points.starboard, Color(210, 235, 255), 3);

    if (game.debug.submergedArea > 0.01f) {
        DrawTopDownMarker(buffer, camera, game.metersPerPixel, game.debug.centerOfBuoyancyWorld, Color(80, 250, 140), 5);
    }
    if (LengthSquared(game.debug.planingCorrectionForce) > 1.0f &&
        IsFinite(game.debug.planingCenterOfPressureWorld)) {
        DrawTopDownMarker(buffer, camera, game.metersPerPixel, game.debug.planingCenterOfPressureWorld, Color(255, 238, 90), 5);
    }

    DrawTopDownAerationSamples(buffer, game, camera);
}

void DrawPerspectiveWaterDebug(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    DebugPoints points = MakeDebugFootprint(game);
    const Vec3* pointArray[] = {&points.center, &points.bow, &points.stern, &points.port, &points.starboard};
    for (const Vec3* source : pointArray) {
        Vec3 p = *source;
        p.y = game.water.Sample(p).height + 0.05f;
        DrawPerspectiveMarker(buffer, camera, p, Color(220, 245, 245), 3);
    }

    Vec3 bowWater = points.bow;
    Vec3 sternWater = points.stern;
    Vec3 portWater = points.port;
    Vec3 starboardWater = points.starboard;
    bowWater.y = game.water.Sample(bowWater).height + 0.04f;
    sternWater.y = game.water.Sample(sternWater).height + 0.04f;
    portWater.y = game.water.Sample(portWater).height + 0.04f;
    starboardWater.y = game.water.Sample(starboardWater).height + 0.04f;
    DrawPerspectiveLine(buffer, camera, bowWater, sternWater, Color(180, 230, 235));
    DrawPerspectiveLine(buffer, camera, portWater, starboardWater, Color(180, 230, 235));

    if (game.debug.submergedArea > 0.01f) {
        DrawPerspectiveMarker(buffer, camera, game.debug.centerOfBuoyancyWorld, Color(80, 250, 140), 5);
    }
    if (LengthSquared(game.debug.planingCorrectionForce) > 1.0f &&
        IsFinite(game.debug.planingCenterOfPressureWorld)) {
        DrawPerspectiveMarker(buffer, camera, game.debug.planingCenterOfPressureWorld, Color(255, 238, 90), 5);
    }

    DrawPerspectiveAerationSamples(buffer, game, camera);
}

void DrawTopDownForceDebug(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Right()), Vec3::Up()), Vec3::Right());
    const float halfLength = std::max(game.preset.hullDimensions.length, 0.1f) * 0.5f;
    const float halfBeam = std::max(game.preset.hullDimensions.beam, 0.1f) * 0.5f;
    const Vec3 center = state.CenterOfMassWorld();
    const Vec3 prop = IsFinite(game.debug.propellerPositionWorld)
        ? game.debug.propellerPositionWorld
        : BoatLocalToWorld(state, game.preset.hydroParams.propellerLocalPosition);
    const Vec3 controls = AverageControlSurfacePositionWorld(state, game.preset.hydroParams);
    const Vec3 tabs = AverageTrimTabPositionWorld(state, game.preset.hydroParams);
    const Vec3 bow = state.position + forward * halfLength;
    const float railSide = Dot(game.debug.chineRailForce, right) >= 0.0f ? 1.0f : -1.0f;
    const Vec3 rail = state.position - forward * (halfLength * 0.15f) + right * (railSide * halfBeam);

    DrawTopDownForce(buffer, camera, game.metersPerPixel, prop, game.debug.thrustForce, Color(245, 210, 70));
    DrawTopDownForce(buffer, camera, game.metersPerPixel, prop, game.debug.propellerDragForce, Color(240, 92, 64));
    DrawTopDownForce(buffer, camera, game.metersPerPixel, controls, game.debug.controlSurfaceForce, Color(70, 220, 255));
    DrawTopDownForce(buffer, camera, game.metersPerPixel, tabs, game.debug.trimTabForce, Color(105, 170, 255));
    DrawTopDownForce(buffer, camera, game.metersPerPixel, rail, game.debug.chineRailForce, Color(255, 120, 230));
    DrawTopDownForce(buffer, camera, game.metersPerPixel, bow, game.debug.bowImpactForce + game.debug.bowFlareForce + game.debug.bowSteeringForce, Color(255, 190, 95));
    DrawTopDownForce(buffer, camera, game.metersPerPixel, center, game.debug.waveResistanceForce + game.debug.waveSlopeResistanceForce + game.debug.aerodynamicForce, Color(250, 100, 85));
    if (LengthSquared(game.debug.planingCenterOfPressureWorld) > 0.0001f) {
        DrawTopDownForce(buffer, camera, game.metersPerPixel, game.debug.planingCenterOfPressureWorld, game.debug.planingCorrectionForce, Color(80, 250, 130));
        DrawTopDownForce(buffer, camera, game.metersPerPixel, game.debug.planingCenterOfPressureWorld, game.debug.planingDragForce, Color(250, 150, 70));
    }
    if (game.debug.submergedArea > 0.01f) {
        DrawTopDownForce(buffer, camera, game.metersPerPixel, game.debug.centerOfBuoyancyWorld, game.debug.buoyancyForce, Color(70, 230, 120));
        DrawTopDownForce(buffer, camera, game.metersPerPixel, game.debug.centerOfBuoyancyWorld, game.debug.slammingForce + game.debug.addedMassForce, Color(210, 180, 255));
    }
}

void DrawPerspectiveForceDebug(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Right()), Vec3::Up()), Vec3::Right());
    const float halfLength = std::max(game.preset.hullDimensions.length, 0.1f) * 0.5f;
    const float halfBeam = std::max(game.preset.hullDimensions.beam, 0.1f) * 0.5f;
    const Vec3 center = state.CenterOfMassWorld();
    const Vec3 prop = IsFinite(game.debug.propellerPositionWorld)
        ? game.debug.propellerPositionWorld
        : BoatLocalToWorld(state, game.preset.hydroParams.propellerLocalPosition);
    const Vec3 controls = AverageControlSurfacePositionWorld(state, game.preset.hydroParams);
    const Vec3 tabs = AverageTrimTabPositionWorld(state, game.preset.hydroParams);
    const Vec3 bow = state.position + forward * halfLength;
    const float railSide = Dot(game.debug.chineRailForce, right) >= 0.0f ? 1.0f : -1.0f;
    const Vec3 rail = state.position - forward * (halfLength * 0.15f) + right * (railSide * halfBeam);

    DrawPerspectiveForce(buffer, camera, prop, game.debug.thrustForce, Color(245, 210, 70));
    DrawPerspectiveForce(buffer, camera, prop, game.debug.propellerDragForce, Color(240, 92, 64));
    DrawPerspectiveForce(buffer, camera, controls, game.debug.controlSurfaceForce, Color(70, 220, 255));
    DrawPerspectiveForce(buffer, camera, tabs, game.debug.trimTabForce, Color(105, 170, 255));
    DrawPerspectiveForce(buffer, camera, rail, game.debug.chineRailForce, Color(255, 120, 230));
    DrawPerspectiveForce(buffer, camera, bow, game.debug.bowImpactForce + game.debug.bowFlareForce + game.debug.bowSteeringForce, Color(255, 190, 95));
    DrawPerspectiveForce(buffer, camera, center, game.debug.waveResistanceForce + game.debug.waveSlopeResistanceForce + game.debug.aerodynamicForce, Color(250, 100, 85));
    if (LengthSquared(game.debug.planingCenterOfPressureWorld) > 0.0001f) {
        DrawPerspectiveForce(buffer, camera, game.debug.planingCenterOfPressureWorld, game.debug.planingCorrectionForce, Color(80, 250, 130));
        DrawPerspectiveForce(buffer, camera, game.debug.planingCenterOfPressureWorld, game.debug.planingDragForce, Color(250, 150, 70));
    }
    if (game.debug.submergedArea > 0.01f) {
        DrawPerspectiveForce(buffer, camera, game.debug.centerOfBuoyancyWorld, game.debug.buoyancyForce, Color(70, 230, 120));
        DrawPerspectiveForce(buffer, camera, game.debug.centerOfBuoyancyWorld, game.debug.slammingForce + game.debug.addedMassForce, Color(210, 180, 255));
    }
}

void DrawTopDownVisualDebug(PixelBuffer& buffer, const GameState& game, const Vec3& camera) {
    if (game.visualDebugMode == 1 || game.visualDebugMode == 3) {
        DrawTopDownForceDebug(buffer, game, camera);
    }
    if (game.visualDebugMode == 2 || game.visualDebugMode == 3) {
        DrawTopDownWaterDebug(buffer, game, camera);
    }
}

void DrawPerspectiveVisualDebug(PixelBuffer& buffer, const GameState& game, const Camera3D& camera) {
    if (game.visualDebugMode == 1 || game.visualDebugMode == 3) {
        DrawPerspectiveForceDebug(buffer, game, camera);
    }
    if (game.visualDebugMode == 2 || game.visualDebugMode == 3) {
        DrawPerspectiveWaterDebug(buffer, game, camera);
    }
}

const wchar_t* FeelBandStatus(bool active, float value, float low, float high) {
    if (!active) {
        return L"n/a";
    }
    if (value < low) {
        return L"LOW";
    }
    if (value > high) {
        return L"HIGH";
    }
    return L"OK";
}

void DrawHud(HDC dc, const GameState& game) {
    const HydroDebugState& debug = game.debug;
    const RigidBodyState& state = game.simulator.GetState();
    const OpenWaterSampleStats& waterStats = game.lastPhysicsWaterSampleStats;
    const float speedKnots = debug.speed * 1.943844f;
    const float hullLength = std::max(game.preset.hullDimensions.length, 0.01f);
    const float halfLength = hullLength * 0.5f;
    float planingCpFromTransom = 0.0f;
    if (LengthSquared(debug.planingCenterOfPressureWorld) > 0.0001f &&
        LengthSquared(debug.planingCorrectionForce) > 1.0f) {
        const Vec3 cpLocal =
            state.orientation.Conjugate().Rotate(debug.planingCenterOfPressureWorld - state.position);
        planingCpFromTransom = Saturate((cpLocal.z + halfLength) / hullLength);
    }
    const bool planingFeelActive = HasPlaningTrimAssist(game.boatKind) &&
        debug.lengthFroude >= game.preset.hydroParams.planingFullFroude &&
        debug.speed > 5.0f;
    const bool hardTurnFeelActive = planingFeelActive && std::abs(game.input.steering) > 0.45f;
    const float turnDirection = game.input.steering >= 0.0f ? 1.0f : -1.0f;
    const float inwardBankDegrees = -turnDirection * BankDegrees(state);
    const float absSlipDegrees = std::abs(debug.slipAngleDegrees);
    const bool capsHealthy = debug.cappedForceCount == 0;
    wchar_t line[256];

    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, RGB(236, 246, 248));

    std::swprintf(
        line,
        256,
        L"W/S throttle  A/D steer  Q/E trim  Z/X tabs  F/G tab bias  H center  T assist  C camera  RMB drag view  1-4 sea  5 boat  6 current  7 wind  8 visuals  9 wave dir  R reset  Esc quit");
    TextOutW(dc, 18, 16, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"%s%s%s%s   Speed %.1f m/s (%.1f kt)   SOG %.1f   Fn %.2f   throttle %.2f   steer %.2f   trim %.2f (%s)",
        BoatKindName(game.boatKind),
        game.loadedAssetHull ? L" [OBJ physics]" : L"",
        game.boatKind == BoatKind::MeshyAsset && game.loadedVisualMesh ? L" [GLB mesh]" : L"",
        CanDrawMeshyLivery(game) ? L" [GLB livery]" : L"",
        debug.speed,
        speedKnots,
        debug.speedOverGround,
        debug.lengthFroude,
        game.input.throttle,
        game.input.steering,
        game.input.trim,
        game.autoTrim ? L"assist" : L"manual");
    TextOutW(dc, 18, 40, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"Trim %.1f deg   wave %.0f+%.0f N   surf %.0f N   squat %.0f N   aero %.0f N   lateral %.0f+%.0f N   added %.0f N   lift %.0f N   pdrag %.0f N   slam %.0f N",
        debug.trimDegrees,
        Length(debug.waveResistanceForce),
        Length(debug.waveSlopeResistanceForce),
        Length(debug.followingSeaSurfForce),
        -debug.squatForce.y,
        Length(debug.aerodynamicForce),
        Length(debug.lateralDragForce),
        Length(debug.keelLateralForce),
        debug.addedMassForce.y,
        debug.planingCorrectionForce.y,
        Length(debug.planingDragForce),
        debug.slammingForce.y);
    TextOutW(dc, 18, 64, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"RPM %.0f/%.0f   load %.2f   drop %.0f   J %.2f   wet %.2f   prop air %.2f   vent %.2f   cav %.2f   tabs %.0f%% bal %.0f%% tab air %.2f",
        debug.engineRpm,
        debug.engineCommandRpm,
        debug.engineLoadRatio,
        debug.engineLoadRpmDrop,
        debug.propellerAdvanceRatio,
        debug.propellerSubmersion,
        debug.propellerAeration,
        debug.propellerVentilation,
        debug.propellerCavitation,
        debug.trimTabDeployment * 100.0f,
        game.input.trimTabBalance * 100.0f,
        debug.trimTabAeration);
    TextOutW(dc, 18, 88, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"Position X %.1f Z %.1f   Y %.2f   yaw %.2f rad/s   wave slope %.3f climb %.3f   bow %.0f+%.0f+%.0f N   ctrl air %.2f vent %.2f   sea %s/%s   wakes %zu   spray %zu",
        state.position.x,
        state.position.z,
        state.position.y,
        state.angularVelocity.y,
        game.debug.waveEncounterPathSlope,
        game.debug.waveClimbSlope,
        Length(game.debug.bowImpactForce),
        Length(game.debug.bowFlareForce),
        Length(game.debug.bowSteeringForce),
        game.debug.controlSurfaceAeration,
        game.debug.controlSurfaceVentilation,
        SeaStateName(game.seaState),
        SeaDirectionName(game.seaDirectionMode),
        game.water.GetWakePulseCount(),
        game.spray.size());
    TextOutW(dc, 18, 112, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"Slip %.1f deg   bank %.1f deg   rail %.0f N   wet beam %.2f m   plane air %.2f   pdamp %.0f N   rdamp %.0f N   transom dry %.0f%%   CP %.0f%%",
        debug.slipAngleDegrees,
        BankDegrees(state),
        Length(debug.chineRailForce),
        debug.effectivePlaningBeam,
        debug.planingVentilation,
        Length(debug.planingPitchDampingForce),
        Length(debug.planingRollDampingForce),
        debug.transomVentilation * 100.0f,
        planingCpFromTransom * 100.0f);
    TextOutW(dc, 18, 136, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"Hydro samples %llu   waves %llu+%llu   wake tests %llu   wake hits %llu+%llu   caps %u lost %.0f N max %.1fx",
        static_cast<unsigned long long>(waterStats.sampleCount),
        static_cast<unsigned long long>(waterStats.waveHeightEvaluations),
        static_cast<unsigned long long>(waterStats.waveVelocityEvaluations),
        static_cast<unsigned long long>(waterStats.wakeEnvelopeTests),
        static_cast<unsigned long long>(waterStats.wakeHeightContributions),
        static_cast<unsigned long long>(waterStats.wakeVelocityContributions),
        static_cast<unsigned>(debug.cappedForceCount),
        debug.cappedForceMagnitudeLost,
        debug.maxForceCapRatio);
    TextOutW(dc, 18, 160, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"Camera %s   view yaw %.1f deg   current %s %.1f m/s   wind %s %.1f m/s   air-rel %.1f m/s",
        game.chaseCamera ? L"3D chase" : L"top-down tuning",
        game.chaseCameraForwardValid
            ? SignedHorizontalAngleDegrees(game.chaseCameraForward, state.orientation.Rotate(Vec3::Forward()))
            : 0.0f,
        CurrentModeName(game.currentMode),
        Length(game.water.GetCurrentVelocity()),
        WindModeName(game.windMode),
        Length(game.water.GetWindVelocity()),
        game.debug.airRelativeSpeed);
    TextOutW(dc, 18, 184, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"Visual debug %s   yellow thrust   green lift/buoyancy   cyan rudder/skeg   blue tabs   white foam/contact",
        VisualDebugModeName(game.visualDebugMode));
    TextOutW(dc, 18, 208, line, static_cast<int>(std::wcslen(line)));

    std::swprintf(
        line,
        256,
        L"Feel targets   plane trim %s %.1f deg (3-6)   hard-turn slip %s %.1f deg (12-26)   inward bank %s %.1f deg (8-28)   caps %s",
        FeelBandStatus(planingFeelActive, debug.trimDegrees, 3.0f, 6.0f),
        debug.trimDegrees,
        FeelBandStatus(hardTurnFeelActive, absSlipDegrees, 12.0f, 26.0f),
        absSlipDegrees,
        FeelBandStatus(hardTurnFeelActive, inwardBankDegrees, 8.0f, 28.0f),
        inwardBankDegrees,
        capsHealthy ? L"OK" : L"HIT");
    TextOutW(dc, 18, 232, line, static_cast<int>(std::wcslen(line)));
}

float ComputeAutoTrimTarget(const GameState& game) {
    if (!HasPlaningTrimAssist(game.boatKind)) {
        return 0.0f;
    }

    const float throttle = std::max(game.throttleTarget, game.input.throttle);
    const float throttleBlend = SmoothStep(0.10f, 0.65f, throttle);
    if (throttleBlend <= 0.0f) {
        return 0.02f;
    }

    // Match the benchmarked operator behavior: keep the drive tucked while
    // climbing over the hump, then trim out once dynamic planing support is
    // carrying the hull. Rough water uses a smaller trim-out target to avoid
    // holding the bow too high into repeated wave impacts.
    const float planeBlend = SmoothStep(0.95f, 1.45f, game.debug.lengthFroude);
    const float tuckedTrim = UsesOffshoreTrimSchedule(game.boatKind) ? 0.03f : 0.05f;
    const float cruiseTrim = UsesOffshoreTrimSchedule(game.boatKind)
        ? (game.seaState >= 3 ? 0.24f : 0.34f)
        : (game.seaState >= 3 ? 0.36f : 0.52f);
    const float target = tuckedTrim + (cruiseTrim - tuckedTrim) * planeBlend;
    return target * throttleBlend;
}

float ComputeAutoTrimTabTarget(const GameState& game) {
    if (!HasPlaningTrimAssist(game.boatKind)) {
        return 0.0f;
    }

    const float throttle = std::max(game.throttleTarget, game.input.throttle);
    const float throttleBlend = SmoothStep(0.20f, 0.75f, throttle);
    const float launchRelief = 1.0f - SmoothStep(0.75f, 1.25f, game.debug.lengthFroude);
    const float roughWaterScale = UsesOffshoreTrimSchedule(game.boatKind)
        ? (game.seaState >= 3 ? 0.10f : 0.16f)
        : (game.seaState >= 3 ? 0.18f : 0.28f);
    return roughWaterScale * throttleBlend * launchRelief;
}

void UpdateInput(GameState& game, float dt) {
    if (IsDown('W') || IsDown(VK_UP)) {
        game.throttleTarget += dt * 0.75f;
    }
    if (IsDown('S') || IsDown(VK_DOWN)) {
        game.throttleTarget -= dt * 0.95f;
    }
    if (!IsDown('W') && !IsDown(VK_UP) && !IsDown('S') && !IsDown(VK_DOWN)) {
        game.throttleTarget *= std::pow(0.25f, dt);
    }
    game.throttleTarget = Clamp(game.throttleTarget, -0.45f, 1.0f);

    const float steerTarget = (IsDown('D') || IsDown(VK_RIGHT) ? 1.0f : 0.0f) -
                              (IsDown('A') || IsDown(VK_LEFT) ? 1.0f : 0.0f);
    game.input.steering += (steerTarget - game.input.steering) * Saturate(dt * 7.0f);

    const bool trimDown = IsDown('Q');
    const bool trimUp = IsDown('E');
    if (trimDown || trimUp) {
        game.autoTrim = false;
    }
    if (trimDown) {
        game.trimTarget -= dt * 0.45f;
    }
    if (trimUp) {
        game.trimTarget += dt * 0.45f;
    } else if (game.autoTrim) {
        const float target = ComputeAutoTrimTarget(game);
        game.trimTarget += (target - game.trimTarget) * Saturate(dt * 1.25f);
    }
    game.trimTarget = Clamp(game.trimTarget, -0.5f, 0.7f);

    const bool tabsDown = IsDown('Z');
    const bool tabsUp = IsDown('X');
    if (tabsDown || tabsUp) {
        game.autoTrim = false;
        game.trimTabManual = true;
    }
    if (tabsDown) {
        game.trimTabTarget += dt * 0.60f;
    }
    if (tabsUp) {
        game.trimTabTarget -= dt * 0.75f;
    } else if (game.autoTrim && !game.trimTabManual) {
        const float target = ComputeAutoTrimTabTarget(game);
        game.trimTabTarget += (target - game.trimTabTarget) * Saturate(dt * 1.8f);
    }
    game.trimTabTarget = Clamp(game.trimTabTarget, 0.0f, 1.0f);

    const bool portTabBias = IsDown('F');
    const bool starboardTabBias = IsDown('G');
    const bool centerTabBias = IsDown('H');
    if (portTabBias || starboardTabBias || centerTabBias) {
        game.autoTrim = false;
        game.trimTabManual = true;
    }
    if (portTabBias) {
        game.trimTabBalanceTarget -= dt * 1.20f;
    }
    if (starboardTabBias) {
        game.trimTabBalanceTarget += dt * 1.20f;
    }
    if (centerTabBias) {
        game.trimTabBalanceTarget += (0.0f - game.trimTabBalanceTarget) * Saturate(dt * 5.0f);
    } else if (game.autoTrim && !game.trimTabManual) {
        game.trimTabBalanceTarget += (0.0f - game.trimTabBalanceTarget) * Saturate(dt * 2.0f);
    }
    game.trimTabBalanceTarget = Clamp(game.trimTabBalanceTarget, -1.0f, 1.0f);

    game.input.throttle += (game.throttleTarget - game.input.throttle) * Saturate(dt * 2.5f);
    game.input.trim += (game.trimTarget - game.input.trim) * Saturate(dt * 3.0f);
    game.input.trimTabs += (game.trimTabTarget - game.input.trimTabs) * Saturate(dt * 5.0f);
    game.input.trimTabBalance +=
        (game.trimTabBalanceTarget - game.input.trimTabBalance) * Saturate(dt * 5.0f);
}

void SpawnSprayParticle(GameState& game, const Vec3& position, const Vec3& baseVelocity, float intensity, float seed) {
    if (game.spray.size() > 520) {
        return;
    }

    const float r0 = Hash01(seed + game.time * 3.17f);
    const float r1 = Hash01(seed * 1.37f + game.time * 5.11f);
    const float r2 = Hash01(seed * 2.41f + game.time * 7.07f);
    const float angle = (r0 * 2.0f - 1.0f) * Pi;
    const Vec3 lateral(std::cos(angle), 0.0f, std::sin(angle));

    SprayParticle particle;
    particle.position = position;
    particle.velocity =
        baseVelocity +
        lateral * ((0.8f + 2.8f * r1) * intensity) +
        Vec3(0.0f, 1.1f + 2.4f * r2 * intensity, 0.0f);
    particle.lifetime = 0.45f + 0.65f * r1;
    particle.radius = 0.18f + 0.34f * intensity;
    game.spray.push_back(particle);
}

void SpawnSurfaceFoamPatch(
    GameState& game,
    const Vec3& position,
    const Vec3& velocity,
    const Vec3& direction,
    float intensity,
    float radius,
    float stretch,
    float seed) {
    if (game.surfaceFoam.size() > 900) {
        return;
    }

    const float r0 = Hash01(seed + game.time * 0.73f);
    const float r1 = Hash01(seed * 1.91f + game.time * 0.37f);
    SurfaceFoamPatch patch;
    patch.position = position;
    patch.velocity = velocity;
    patch.direction = NormalizeOr(ProjectOnPlane(direction, Vec3::Up()), Vec3::Forward());
    patch.intensity = Saturate(intensity * (0.75f + 0.35f * r0));
    patch.radius = radius * (0.75f + 0.55f * r1);
    patch.stretch = stretch * (0.70f + 0.60f * r0);
    patch.lifetime = 1.9f + 2.4f * patch.intensity + 0.8f * r1;
    game.surfaceFoam.push_back(patch);
}

void SpawnContactFoam(GameState& game) {
    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 hullForward =
        NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 pathDirection = NormalizeOr(game.debug.horizontalThroughWaterVelocity, hullForward);
    const Vec3 pathRight = NormalizeOr(Cross(Vec3::Up(), pathDirection), Vec3::Right());
    const Vec3 hullRight = NormalizeOr(Cross(Vec3::Up(), hullForward), Vec3::Right());

    const float speedFoam = SmoothStep(3.2f, 18.0f, game.debug.speedThroughWater);
    const float planingFoam = Saturate(game.debug.planingAreaRatio * 1.4f + game.debug.planingVentilation * 0.45f);
    const float turnFoam = SmoothStep(5.0f, 22.0f, std::abs(game.debug.slipAngleDegrees));
    const float slamFoam = Saturate(game.debug.slammingForce.y / 24000.0f);
    const float foamIntensity = Saturate(speedFoam * 0.45f + planingFoam * 0.36f + turnFoam * 0.22f + slamFoam * 0.35f);
    if (foamIntensity <= 0.035f) {
        return;
    }
    if (Hash01(game.time * 120.0f + 17.0f) > 0.07f + foamIntensity * 0.20f) {
        return;
    }

    const float hullLength = std::max(game.preset.hullDimensions.length, 0.1f);
    const float halfBeam = std::max(game.preset.hullDimensions.beam * 0.5f, 0.1f);
    const Vec3 waterVelocity = game.water.Sample(state.position).velocity;
    const Vec3 foamVelocity = ProjectOnPlane(waterVelocity, Vec3::Up()) - pathDirection * (0.08f + 0.22f * speedFoam);
    const Vec3 transom =
        state.position - hullForward * (hullLength * 0.48f) + Vec3(0.0f, 0.03f, 0.0f);

    const int transomCount = 1 + static_cast<int>(foamIntensity * 0.9f);
    for (int i = 0; i < transomCount; ++i) {
        const float seed = game.time * 31.7f + static_cast<float>(i) * 13.19f;
        const float side = Hash01(seed) * 2.0f - 1.0f;
        Vec3 p =
            transom +
            pathRight * (side * halfBeam * (0.10f + 0.34f * Hash01(seed + 1.0f))) -
            pathDirection * (0.15f + Hash01(seed + 2.0f) * 0.95f);
        p.y = game.water.Sample(p).height + 0.025f;
        SpawnSurfaceFoamPatch(
            game,
            p,
            foamVelocity + pathRight * side * 0.10f,
            pathDirection,
            foamIntensity,
            0.12f + foamIntensity * 0.30f,
            1.15f + speedFoam * 2.20f,
            seed);
    }

    if (speedFoam > 0.25f || turnFoam > 0.10f) {
        for (int sideIndex = 0; sideIndex < 2; ++sideIndex) {
            const float side = sideIndex == 0 ? -1.0f : 1.0f;
            const float seed = game.time * 47.3f + static_cast<float>(sideIndex) * 29.0f;
            Vec3 p =
                state.position -
                hullForward * (hullLength * (0.08f + 0.18f * Hash01(seed + 3.0f))) +
                hullRight * side * (halfBeam * (0.72f + 0.12f * Hash01(seed + 4.0f)));
            p.y = game.water.Sample(p).height + 0.025f;
            SpawnSurfaceFoamPatch(
                game,
                p,
                foamVelocity + hullRight * side * (0.16f + turnFoam * 0.35f),
                pathDirection + hullRight * side * 0.22f,
                Saturate(foamIntensity * (0.55f + turnFoam * 0.75f)),
                0.08f + foamIntensity * 0.22f,
                0.80f + speedFoam * 1.65f,
                seed);
        }
    }
}

void SpawnPhysicsSpray(GameState& game) {
    const RigidBodyState& state = game.simulator.GetState();
    const Vec3 forward = NormalizeOr(ProjectOnPlane(state.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 pathDirection =
        NormalizeOr(game.debug.horizontalThroughWaterVelocity, forward);
    const Vec3 sprayRight = NormalizeOr(Cross(Vec3::Up(), pathDirection), Vec3::Right());
    const float speedIntensity = Saturate((game.debug.speedThroughWater - 5.0f) / 15.0f);
    const float slammingIntensity = Saturate(game.debug.slammingForce.y / 22000.0f);
    const float turnIntensity = Saturate(std::abs(game.debug.controlSurfaceForce.x) / 9000.0f);
    const float totalIntensity = Saturate(speedIntensity * 0.55f + slammingIntensity * 0.75f + turnIntensity * 0.45f);
    if (totalIntensity <= 0.02f) {
        return;
    }

    const int count = std::min(6, 1 + static_cast<int>(totalIntensity * 7.0f));
    const Vec3 waterVelocity = game.water.Sample(state.position).velocity;
    const Vec3 baseVelocity = waterVelocity - pathDirection * (1.5f + game.debug.speedThroughWater * 0.10f);

    for (int i = 0; i < count; ++i) {
        const float side = (i % 2 == 0 ? -1.0f : 1.0f);
        const float seed = static_cast<float>(i + 1) * 19.31f + game.time * 23.0f;
        const float bowBias = Hash01(seed) * 0.9f;
        Vec3 sprayPosition =
            state.position +
            pathDirection * (2.1f + bowBias) +
            sprayRight * side * (0.75f + Hash01(seed + 4.0f) * 0.45f);
        sprayPosition.y = game.water.Sample(sprayPosition).height + 0.04f;
        const Vec3 sideVelocity = sprayRight * side * (1.4f + turnIntensity * 3.0f);
        SpawnSprayParticle(game, sprayPosition, baseVelocity + sideVelocity, totalIntensity, seed);
    }

    if (slammingIntensity > 0.12f) {
        Vec3 impactPoint = state.position + pathDirection * 3.0f;
        impactPoint.y = game.water.Sample(impactPoint).height + 0.06f;
        SpawnSprayParticle(
            game,
            impactPoint,
            baseVelocity + pathDirection * 0.5f,
            slammingIntensity,
            game.time * 47.0f);
    }
}

void SpawnBowImpactVisuals(GameState& game) {
    const RigidBodyState& state = game.simulator.GetState();
    const BowImpactVisualCue cue =
        ComputeBowImpactVisualCue(state, game.debug, game.preset.hydroParams, game.preset.hullDimensions.length);
    if (cue.intensity <= 0.025f) {
        return;
    }

    Vec3 origin = cue.originWorld;
    const WaterSample waterSample = game.water.Sample(origin);
    origin.y = waterSample.height + 0.055f;
    const Vec3 waterVelocity = ProjectOnPlane(waterSample.velocity, Vec3::Up());
    const Vec3 baseVelocity =
        waterVelocity -
        cue.directionWorld * (1.0f + game.debug.speedThroughWater * 0.14f) +
        Vec3(0.0f, 0.35f + cue.airborneSprayIntensity * 0.85f, 0.0f);

    const int sprayCount = std::min(9, 1 + static_cast<int>(cue.airborneSprayIntensity * 8.0f));
    for (int i = 0; i < sprayCount; ++i) {
        const float seed = game.time * 59.0f + static_cast<float>(i + 1) * 17.0f;
        const float side = (i % 2 == 0 ? -1.0f : 1.0f);
        Vec3 p =
            origin +
            cue.directionWorld * (0.15f + Hash01(seed + 1.0f) * 1.05f) +
            cue.rightWorld * side * (0.18f + Hash01(seed + 2.0f) * cue.plumeWidth);
        p.y = game.water.Sample(p).height + 0.06f;
        const Vec3 sideVelocity =
            cue.rightWorld * side * (0.55f + cue.airborneSprayIntensity * 2.20f);
        SpawnSprayParticle(
            game,
            p,
            baseVelocity + sideVelocity + cue.directionWorld * (0.25f + cue.intensity * 0.40f),
            cue.airborneSprayIntensity,
            seed);
    }

    if (cue.surfaceFoamIntensity <= 0.04f) {
        return;
    }

    const int foamCount = std::min(4, 1 + static_cast<int>(cue.surfaceFoamIntensity * 3.0f));
    for (int i = 0; i < foamCount; ++i) {
        const float seed = game.time * 43.0f + static_cast<float>(i + 1) * 23.0f;
        const float side = Hash01(seed + 3.0f) * 2.0f - 1.0f;
        Vec3 p =
            origin -
            cue.directionWorld * (0.10f + Hash01(seed + 4.0f) * 0.95f) +
            cue.rightWorld * side * cue.plumeWidth * (0.18f + 0.65f * Hash01(seed + 5.0f));
        p.y = game.water.Sample(p).height + 0.025f;
        SpawnSurfaceFoamPatch(
            game,
            p,
            waterVelocity - cue.directionWorld * (0.08f + game.debug.speedThroughWater * 0.035f),
            cue.directionWorld + cue.rightWorld * side * 0.25f,
            cue.surfaceFoamIntensity,
            cue.foamRadius,
            cue.foamStretch,
            seed + 7.0f);
    }
}

void SpawnPropWash(GameState& game) {
    const RigidBodyState& state = game.simulator.GetState();
    const PropWashVisualCue cue =
        ComputePropWashVisualCue(state, game.debug, game.preset.hydroParams, game.preset.hullDimensions.length);
    if (cue.intensity <= 0.025f) {
        return;
    }

    const std::size_t driveCount = std::max<std::size_t>(cue.driveCount, 1u);
    for (std::size_t driveIndex = 0; driveIndex < driveCount; ++driveIndex) {
        const float driveSide =
            driveCount == 2
                ? (driveIndex == 0 ? -0.5f : 0.5f)
                : 0.0f;
        const float seed =
            game.time * 83.7f + static_cast<float>(driveIndex) * 29.0f + cue.intensity * 17.0f;
        Vec3 propOrigin = cue.originWorld + cue.rightWorld * (driveSide * cue.driveSeparation);
        const WaterSample propWater = game.water.Sample(propOrigin);
        propOrigin.y = propWater.height + 0.035f;

        const float foamChance = 0.10f + cue.surfaceFoamIntensity * 0.30f;
        if (Hash01(seed + 3.0f) < foamChance) {
            const float sideJitter = (Hash01(seed + 4.0f) * 2.0f - 1.0f) * cue.jetRadius * 0.48f;
            Vec3 p =
                propOrigin +
                cue.directionWorld * (0.18f + Hash01(seed + 5.0f) * (0.70f + cue.intensity * 0.75f)) +
                cue.rightWorld * sideJitter;
            p.y = game.water.Sample(p).height + 0.025f;
            SpawnSurfaceFoamPatch(
                game,
                p,
                propWater.velocity + cue.directionWorld * (0.16f + cue.washSpeed * 0.08f),
                cue.directionWorld,
                cue.surfaceFoamIntensity,
                cue.jetRadius * (0.22f + cue.surfaceFoamIntensity * 0.36f),
                cue.foamStretch,
                seed + 7.0f);
        }

        const float sprayChance = cue.airborneSprayIntensity * 0.18f;
        if (Hash01(seed + 11.0f) < sprayChance) {
            Vec3 p =
                propOrigin +
                cue.directionWorld * (0.35f + Hash01(seed + 12.0f) * 0.95f) +
                cue.rightWorld * ((Hash01(seed + 13.0f) * 2.0f - 1.0f) * cue.jetRadius * 0.34f);
            p.y = game.water.Sample(p).height + 0.08f;
            const Vec3 velocity =
                propWater.velocity +
                cue.directionWorld * (1.8f + cue.washSpeed * 0.35f) +
                cue.rightWorld * ((Hash01(seed + 14.0f) * 2.0f - 1.0f) * cue.washSpeed * 0.08f) +
                Vec3(0.0f, 0.65f + cue.airborneSprayIntensity * 2.20f, 0.0f);
            SpawnSprayParticle(
                game,
                p,
                velocity,
                cue.airborneSprayIntensity,
                seed + 17.0f);
        }
    }
}

void UpdateCameraLook(GameState& game, HWND hwnd) {
    const bool rightMouseDown = (GetAsyncKeyState(VK_RBUTTON) & 0x8000) != 0;
    const bool windowActive = GetForegroundWindow() == hwnd;
    POINT cursor{};
    const bool hasCursor = GetCursorPos(&cursor) != FALSE;
    if (hasCursor) {
        ScreenToClient(hwnd, &cursor);
    }

    if (rightMouseDown && windowActive && hasCursor) {
        if (!game.cameraLookActive) {
            game.cameraLookActive = true;
            game.lastMouseX = cursor.x;
            game.lastMouseY = cursor.y;
            SetCapture(hwnd);
            return;
        }

        const int dx = cursor.x - game.lastMouseX;
        const int dy = cursor.y - game.lastMouseY;
        game.lastMouseX = cursor.x;
        game.lastMouseY = cursor.y;

        game.cameraOrbitYaw += static_cast<float>(dx) * 0.0065f;
        if (game.chaseCamera) {
            game.cameraOrbitPitch = Clamp(
                game.cameraOrbitPitch - static_cast<float>(dy) * 0.0045f,
                Radians(-12.0f),
                Radians(38.0f));
        } else {
            game.cameraDistance = Clamp(
                game.cameraDistance + static_cast<float>(dy) * 0.07f,
                14.0f,
                120.0f);
        }
        return;
    }

    if (game.cameraLookActive) {
        game.cameraLookActive = false;
        if (GetCapture() == hwnd) {
            ReleaseCapture();
        }
    }
}

void StepGame(GameState& game, HWND hwnd) {
    UpdateCameraLook(game, hwnd);

    const bool cameraToggleDown = IsDown('C');
    if (cameraToggleDown && !game.cameraToggleWasDown) {
        game.chaseCamera = !game.chaseCamera;
    }
    game.cameraToggleWasDown = cameraToggleDown;

    const bool boatToggleDown = IsDown('5');
    if (boatToggleDown && !game.boatToggleWasDown) {
        game.ToggleBoat();
    }
    game.boatToggleWasDown = boatToggleDown;

    const bool trimToggleDown = IsDown('T');
    if (trimToggleDown && !game.trimToggleWasDown && HasPlaningTrimAssist(game.boatKind)) {
        game.autoTrim = !game.autoTrim;
        if (game.autoTrim) {
            game.trimTabManual = false;
        }
    }
    game.trimToggleWasDown = trimToggleDown;

    const bool currentToggleDown = IsDown('6');
    if (currentToggleDown && !game.currentToggleWasDown) {
        game.currentMode = (game.currentMode + 1) % 4;
        game.ConfigureWater();
    }
    game.currentToggleWasDown = currentToggleDown;

    const bool windToggleDown = IsDown('7');
    if (windToggleDown && !game.windToggleWasDown) {
        game.windMode = (game.windMode + 1) % 5;
        game.ConfigureWater();
    }
    game.windToggleWasDown = windToggleDown;

    const bool visualToggleDown = IsDown('8');
    if (visualToggleDown && !game.visualToggleWasDown) {
        game.visualDebugMode = (game.visualDebugMode + 1) % 4;
    }
    game.visualToggleWasDown = visualToggleDown;

    const bool seaDirectionToggleDown = IsDown('9');
    if (seaDirectionToggleDown && !game.seaDirectionToggleWasDown) {
        game.seaDirectionMode = (game.seaDirectionMode + 1) % 5;
        game.ConfigureWater();
    }
    game.seaDirectionToggleWasDown = seaDirectionToggleDown;

    if (IsDown('1') && game.seaState != 1) {
        game.seaState = 1;
        game.ConfigureWater();
    }
    if (IsDown('2') && game.seaState != 2) {
        game.seaState = 2;
        game.ConfigureWater();
    }
    if (IsDown('3') && game.seaState != 3) {
        game.seaState = 3;
        game.ConfigureWater();
    }
    if (IsDown('4') && game.seaState != 0) {
        game.seaState = 0;
        game.ConfigureWater();
    }
    if (IsDown('R')) {
        game.ResetBoat();
    }

    UpdateInput(game, kPhysicsDt);
    game.water.SetTime(game.time);
    game.water.ResetSampleStats();
    game.water.AdvanceWakes(kPhysicsDt);
    game.simulator.Step(game.controller, game.input, kPhysicsDt, game.water);
    game.debug = game.controller.GetLastDebugState();
    game.lastPhysicsWaterSampleStats = game.water.GetSampleStats();
    game.time += kPhysicsDt;
    UpdateChaseCameraFollow(game, kPhysicsDt);

    const RigidBodyState& state = game.simulator.GetState();
    game.wakeEmitter.emitDistance =
        UsesOffshoreTrimSchedule(game.boatKind) ? 2.2f :
        (game.boatKind == BoatKind::Displacement ? 1.0f : 1.35f);
    game.wakeEmitter.MaybeEmit(
        game.water,
        state,
        game.debug,
        game.preset.hullDimensions.length);

    BoatWaterVfxInput vfxInput;
    vfxInput.body = &state;
    vfxInput.hydro = &game.debug;
    vfxInput.params = &game.preset.hydroParams;
    vfxInput.water = &game.water;
    vfxInput.wakeSurface = &game.water;
    vfxInput.cameraPosition = EstimateWaterVfxCameraPosition(game);
    vfxInput.fixedDt = kPhysicsDt;
    vfxInput.timeSeconds = game.time;
    vfxInput.hullLength = game.preset.hullDimensions.length;
    vfxInput.beam = game.preset.hullDimensions.beam;
    vfxInput.visible = true;
    vfxInput.surfaceContext.kind = BoatWaterSurfaceKind::OpenOcean;
    vfxInput.surfaceContext.flowVelocity = game.water.GetCurrentVelocity();
    game.waterVfx.Update(vfxInput);
}

void Render(HWND hwnd, PixelBuffer& buffer, const GameState& game) {
    if (game.chaseCamera) {
        const Camera3D camera = MakeChaseCamera(buffer, game);
        DrawPerspectiveBackground(buffer);
        DrawPerspectiveWaterMesh(buffer, game, camera);
        DrawPerspectiveFoamFlecks(buffer, game, camera);
        DrawPerspectiveWakeCrests(buffer, game, camera);
        DrawPerspectiveSurfaceFoam(buffer, game, camera);
        DrawPerspectiveWake(buffer, game, camera);
        DrawPerspectiveSpray(buffer, game, camera);
        DrawPerspectiveBoat(buffer, game, camera);
        DrawPerspectiveVisualDebug(buffer, game, camera);
    } else {
        const RigidBodyState& state = game.simulator.GetState();
        const Vec3 forward = RotateHorizontalAroundUp(Vec3::Forward(), game.cameraOrbitYaw);
        Vec3 camera = state.position - forward * game.cameraDistance;
        camera.y = 0.0f;

        DrawWater(buffer, game, camera);
        DrawWakeCrests(buffer, game, camera);
        DrawSurfaceFoam(buffer, game, camera);
        DrawWake(buffer, game, camera);
        DrawSpray(buffer, game, camera);
        DrawBoat(buffer, game, camera);
        DrawTopDownVisualDebug(buffer, game, camera);
    }

    HDC dc = GetDC(hwnd);
    StretchDIBits(
        dc,
        0,
        0,
        buffer.width,
        buffer.height,
        0,
        0,
        buffer.width,
        buffer.height,
        buffer.pixels.data(),
        &buffer.bitmapInfo,
        DIB_RGB_COLORS,
        SRCCOPY);
    DrawHud(dc, game);
    ReleaseDC(hwnd, dc);
}

LRESULT CALLBACK WindowProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    auto* buffer = reinterpret_cast<PixelBuffer*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    switch (msg) {
    case WM_CREATE: {
        auto* create = reinterpret_cast<CREATESTRUCTW*>(lParam);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(create->lpCreateParams));
        return 0;
    }
    case WM_SIZE:
        if (buffer) {
            ResizeBuffer(*buffer, LOWORD(lParam), HIWORD(lParam));
        }
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_CLOSE:
        DestroyWindow(hwnd);
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    default:
        return DefWindowProcW(hwnd, msg, wParam, lParam);
    }
}

} // namespace

int main() {
    PixelBuffer buffer;
    ResizeBuffer(buffer, kInitialWidth, kInitialHeight);

    const HINSTANCE instance = GetModuleHandleW(nullptr);
    const wchar_t* className = L"ColaCowboy2BoatPrototypeWindow";

    WNDCLASSW wc{};
    wc.lpfnWndProc = WindowProc;
    wc.hInstance = instance;
    wc.lpszClassName = className;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    RegisterClassW(&wc);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"ColaCowboy2 Boat Prototype",
        WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        kInitialWidth,
        kInitialHeight,
        nullptr,
        nullptr,
        instance,
        &buffer);

    if (!hwnd) {
        return 1;
    }

    GameState game;
    auto previous = std::chrono::high_resolution_clock::now();
    float accumulator = 0.0f;
    bool running = true;

    while (running) {
        MSG msg{};
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                running = false;
            }
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }

        if (IsDown(VK_ESCAPE)) {
            running = false;
        }

        const auto now = std::chrono::high_resolution_clock::now();
        const float frameDt = std::min(
            std::chrono::duration<float>(now - previous).count(),
            0.08f);
        previous = now;
        accumulator += frameDt;

        while (accumulator >= kPhysicsDt) {
            StepGame(game, hwnd);
            accumulator -= kPhysicsDt;
        }

        Render(hwnd, buffer, game);
        Sleep(1);
    }

    return 0;
}
