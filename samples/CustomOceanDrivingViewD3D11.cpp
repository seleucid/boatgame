#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <d3d11.h>
#include <d3dcompiler.h>
#include <DirectXMath.h>
#include <wrl/client.h>

#include "BoatPhysics/BoatHullFactory.h"
#include "BoatPhysics/BoatPresets.h"
#include "BoatPhysics/BoatWaterVfx.h"
#include "BoatPhysics/CustomOcean.h"
#include "BoatPhysics/SimpleBoatSimulator.h"
#include "BoatPhysics/WaveAwareThrottleAssist.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

using Microsoft::WRL::ComPtr;
using namespace BoatPhysics;
using namespace DirectX;

namespace {

constexpr int kInitialWidth = 1600;
constexpr int kInitialHeight = 900;
constexpr int kOceanGrid = 384;
constexpr int kOceanNormalMapSize = 256;
constexpr int kSandDetailMapSize = 512;
constexpr int kRouteMapSize = 512;
constexpr int kTerrainGrid = 513;
constexpr int kSurfDomainGrid = 1537;
constexpr int kMangroveRouteStep = 2;
bool kRenderIslandVegetation = true;
constexpr int kMaxGpuOceanComponents = 48;
constexpr float kPhysicsDt = 1.0f / 120.0f;
constexpr float kTwoPi = 2.0f * Pi;
constexpr float kKelvinWakeAngle = 19.47f;
constexpr float kRouteTileSizeMeters = 4096.0f;
constexpr float kRouteDeepDepthMeters = 42.0f;
constexpr float kOceanRenderDomainMeters = 5200.0f;
constexpr float kOceanFogStartMeters = 650.0f;
constexpr float kOceanFogEndMeters = 2250.0f;
constexpr float kOceanDetailFadeStartMeters = 180.0f;
constexpr float kOceanDetailFadeEndMeters = 520.0f;
constexpr std::uint32_t kMaxBoatVertices = 250000u;
constexpr std::uint32_t kMaxSprayVertices = 32768u;
constexpr char kWindowClassName[] = "ColaCowboy2CustomOceanD3D11";
constexpr char kCoastLookDevTag[] = "CoastLD3";

struct Vertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b, a;
    float u, v;
};

struct RenderedHullContact {
    float aft = 0.0f;
    float mid = 0.0f;
    float fore = 0.0f;
    float total = 0.0f;
};

struct RouteLandSurfaceSample {
    bool valid = false;
    float groundY = -kRouteDeepDepthMeters;
    float terrainHeightRelativeToSeaMeters = -kRouteDeepDepthMeters;
    float signedShoreDistanceMeters = -10000.0f;
    float friction = 0.18f;
    Vec3 normal = Vec3::Up();
};

struct RouteContactPoint {
    Vec3 point = Vec3::Zero();
    Vec3 normal = Vec3::Up();
    float penetration = 0.0f;
    float friction = 0.18f;
    float dryLand = 0.0f;
};

struct MangroveInstance {
    XMFLOAT4X4 worldMatrix{};
    XMFLOAT4 environmentalTint{};
};

struct FrameConstants {
    XMFLOAT4X4 worldToClip{};
    XMFLOAT4X4 clipToWorld{};
    XMFLOAT4 frameCameraPosition{};
    XMFLOAT4 sunDirectionIntensity{};
    XMFLOAT4 sunColorSpecular{};
    XMFLOAT4 ambientColor{};
    XMFLOAT4 skyHorizonColor{};
    XMFLOAT4 skyZenithColor{};
    XMFLOAT4 subsurfaceColorStrength{};
    XMFLOAT4 postParams{};
};

struct OceanConstants {
    XMFLOAT4 centerDomainTimeCount{};
    XMFLOAT4 profile{};
    XMFLOAT4 whitecap{};
    XMFLOAT4 wakeCenterDomain{};
    XMFLOAT4 cameraPosition{};
    XMFLOAT4 appearanceParams{};
    XMFLOAT4 bottomParams{};
    XMFLOAT4 shallowSandColor{};
    XMFLOAT4 shallowWaterColor{};
    XMFLOAT4 deepWaterColor{};
    XMFLOAT4 seagrassColor{};
    XMFLOAT4 routeOriginInvSize{};
    XMFLOAT4 routeParams{};
    XMFLOAT4 fogParams{};
    XMFLOAT4 visualDebugParams{};
    XMFLOAT4 nearShoreParams{};
    XMFLOAT4 waveDirAmp[kMaxGpuOceanComponents]{};
    XMFLOAT4 wavePhaseOmegaSteepCrest[kMaxGpuOceanComponents]{};
};

struct MinimapConstants {
    XMFLOAT4 boatOriginForward{};
    XMFLOAT4 routeOriginInvSize{};
    XMFLOAT4 params{};
    XMFLOAT4 rect{};
};

struct RouteSampleCpu {
    float terrainHeightRelativeToSeaMeters = -kRouteDeepDepthMeters;
    float signedShoreDistanceMeters = -10000.0f;
    float materialBlend = 0.0f;
    float foamWetnessMask = 0.0f;
    float derivedWaterDepthMeters = kRouteDeepDepthMeters;
    bool valid = false;
};

// FEATURE: RouteMap/DataContract
// DATA: R=terrainHeightRelativeToSeaMeters, G=signedShoreDistanceMeters,
// DATA: B=materialBlend, A=foamWetnessMask.
inline float RouteTerrainHeightRelativeToSeaMeters(const XMFLOAT4& raw) { return raw.x; }
inline float RouteSignedShoreDistanceMeters(const XMFLOAT4& raw) { return raw.y; }
inline float RouteMaterialBlend(const XMFLOAT4& raw) { return raw.z; }
inline float RouteFoamWetnessMask(const XMFLOAT4& raw) { return raw.w; }
inline float RouteDerivedWaterDepthMeters(const XMFLOAT4& raw) {
    return std::max(-RouteTerrainHeightRelativeToSeaMeters(raw), 0.0f);
}

enum class CameraMode {
    WakeInspect,
    SideInspect,
    Chase,
    CoastInspect,
};

struct VisualVertex {
    Vec3 localPosition = Vec3::Zero();
    Vec3 localNormal = Vec3::Up();
    Vec3 localColor = Vec3(1.0f, 0.34f, 0.055f);
    float u = 0.0f;
    float v = 0.0f;
    std::uint8_t r = 255;
    std::uint8_t g = 80;
    std::uint8_t b = 16;
};

struct VisualTriangle {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    std::uint32_t c = 0;
};

struct VisualMesh {
    std::vector<VisualVertex> vertices;
    std::vector<VisualTriangle> triangles;
    std::filesystem::path texturePath;

    bool IsValid() const {
        return !vertices.empty() && !triangles.empty();
    }
};

struct SceneLighting {
    Vec3 sunDirection = NormalizeOr(Vec3(-0.35f, 0.68f, 0.55f), Vec3::Up());
    float sunIntensity = 1.0f;
    Vec3 sunColor = Vec3(1.0f, 0.94f, 0.82f);
    float specularIntensity = 12.0f;
    Vec3 ambientColor = Vec3(0.20f, 0.26f, 0.30f);
    Vec3 skyHorizonColor = Vec3(0.58f, 0.78f, 0.88f);
    Vec3 skyZenithColor = Vec3(0.05f, 0.24f, 0.58f);
    Vec3 subsurfaceColor = Vec3(0.02f, 0.82f, 0.64f);
    float subsurfaceStrength = 0.28f;
};

SceneLighting MakeSceneLighting(CustomOceanPreset preset) {
    SceneLighting lighting;
    switch (preset) {
    case CustomOceanPreset::MiamiModerate:
        lighting.sunDirection = NormalizeOr(Vec3(-0.24f, 0.82f, 0.52f), Vec3::Up());
        lighting.sunIntensity = 1.34f;
        lighting.sunColor = Vec3(1.0f, 0.985f, 0.925f);
        lighting.specularIntensity = 20.0f;
        lighting.ambientColor = Vec3(0.23f, 0.31f, 0.36f);
        lighting.skyHorizonColor = Vec3(0.70f, 0.90f, 0.96f);
        lighting.skyZenithColor = Vec3(0.10f, 0.42f, 0.82f);
        lighting.subsurfaceColor = Vec3(0.04f, 0.88f, 0.78f);
        lighting.subsurfaceStrength = 0.30f;
        break;

    case CustomOceanPreset::DeepOcean:
        lighting.sunDirection = NormalizeOr(Vec3(-0.38f, 0.70f, 0.54f), Vec3::Up());
        lighting.sunIntensity = 1.25f;
        lighting.sunColor = Vec3(0.96f, 0.98f, 1.0f);
        lighting.specularIntensity = 18.0f;
        lighting.ambientColor = Vec3(0.18f, 0.25f, 0.32f);
        lighting.skyHorizonColor = Vec3(0.64f, 0.86f, 0.94f);
        lighting.skyZenithColor = Vec3(0.03f, 0.18f, 0.54f);
        lighting.subsurfaceColor = Vec3(0.02f, 0.62f, 0.86f);
        lighting.subsurfaceStrength = 0.22f;
        break;

    case CustomOceanPreset::Rough:
        lighting.sunDirection = NormalizeOr(Vec3(-0.28f, 0.46f, 0.84f), Vec3::Up());
        lighting.sunIntensity = 0.92f;
        lighting.sunColor = Vec3(0.86f, 0.92f, 1.0f);
        lighting.specularIntensity = 10.0f;
        lighting.ambientColor = Vec3(0.17f, 0.22f, 0.27f);
        lighting.skyHorizonColor = Vec3(0.46f, 0.60f, 0.67f);
        lighting.skyZenithColor = Vec3(0.05f, 0.12f, 0.26f);
        lighting.subsurfaceColor = Vec3(0.02f, 0.52f, 0.64f);
        lighting.subsurfaceStrength = 0.18f;
        break;

    case CustomOceanPreset::ApacheReference:
        lighting.sunDirection = NormalizeOr(Vec3(-0.31f, 0.66f, 0.68f), Vec3::Up());
        lighting.sunIntensity = 1.08f;
        lighting.sunColor = Vec3(0.94f, 0.97f, 1.0f);
        lighting.specularIntensity = 15.0f;
        lighting.ambientColor = Vec3(0.18f, 0.26f, 0.32f);
        lighting.skyHorizonColor = Vec3(0.57f, 0.77f, 0.86f);
        lighting.skyZenithColor = Vec3(0.04f, 0.22f, 0.56f);
        lighting.subsurfaceColor = Vec3(0.02f, 0.65f, 0.76f);
        lighting.subsurfaceStrength = 0.22f;
        break;

    case CustomOceanPreset::Still:
    case CustomOceanPreset::Calm:
    default:
        lighting.sunDirection = NormalizeOr(Vec3(-0.30f, 0.74f, 0.48f), Vec3::Up());
        lighting.sunIntensity = 1.12f;
        lighting.sunColor = Vec3(0.98f, 0.98f, 0.90f);
        lighting.specularIntensity = 13.0f;
        lighting.ambientColor = Vec3(0.20f, 0.28f, 0.32f);
        lighting.skyHorizonColor = Vec3(0.62f, 0.84f, 0.88f);
        lighting.skyZenithColor = Vec3(0.06f, 0.28f, 0.62f);
        lighting.subsurfaceColor = Vec3(0.02f, 0.82f, 0.66f);
        lighting.subsurfaceStrength = 0.25f;
        break;
    }
    return lighting;
}

Vec3 RedOrangeTint(const VisualVertex& vertex);

std::filesystem::path AssetRootPath() {
#if defined(BOATPHYSICS_ASSET_ROOT)
    return std::filesystem::path(BOATPHYSICS_ASSET_ROOT);
#else
    std::error_code ec;
    const std::filesystem::path cwd = std::filesystem::current_path(ec);
    return ec ? std::filesystem::path("assets") : cwd / "assets";
#endif
}

float Random01(std::uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return static_cast<float>((state >> 8u) & 0x00FFFFFFu) /
        static_cast<float>(0x01000000u);
}

Vec3 RotateHorizontal(const Vec3& direction, float radians) {
    const float c = std::cos(radians);
    const float s = std::sin(radians);
    return NormalizeOr(
        Vec3(
            direction.x * c - direction.z * s,
            0.0f,
            direction.x * s + direction.z * c),
        Vec3::Forward());
}

void RecomputeVisualMeshNormals(VisualMesh& mesh) {
    for (VisualVertex& vertex : mesh.vertices) {
        vertex.localNormal = Vec3::Zero();
    }

    for (const VisualTriangle& tri : mesh.triangles) {
        if (tri.a >= mesh.vertices.size() ||
            tri.b >= mesh.vertices.size() ||
            tri.c >= mesh.vertices.size()) {
            continue;
        }

        const Vec3& a = mesh.vertices[tri.a].localPosition;
        const Vec3& b = mesh.vertices[tri.b].localPosition;
        const Vec3& c = mesh.vertices[tri.c].localPosition;
        const Vec3 normal = Cross(b - a, c - a);
        mesh.vertices[tri.a].localNormal += normal;
        mesh.vertices[tri.b].localNormal += normal;
        mesh.vertices[tri.c].localNormal += normal;
    }

    for (VisualVertex& vertex : mesh.vertices) {
        vertex.localNormal = NormalizeOr(vertex.localNormal, Vec3::Up());
    }
}

VisualMesh LoadVisualMesh(const std::filesystem::path& path) {
    VisualMesh mesh;
    std::ifstream in(path);
    if (!in) {
        return mesh;
    }

    bool recomputeNormals = false;
    std::string tag;
    while (in >> tag) {
        if (tag == "v") {
            VisualVertex vertex;
            int r = 255;
            int g = 80;
            int b = 16;
            in >> vertex.localPosition.x >>
                vertex.localPosition.y >>
                vertex.localPosition.z >>
                r >>
                g >>
                b;
            vertex.r = static_cast<std::uint8_t>(std::clamp(r, 0, 255));
            vertex.g = static_cast<std::uint8_t>(std::clamp(g, 0, 255));
            vertex.b = static_cast<std::uint8_t>(std::clamp(b, 0, 255));
            mesh.vertices.push_back(vertex);
            recomputeNormals = true;
        } else if (tag == "vt") {
            VisualVertex vertex;
            in >> vertex.localPosition.x >>
                vertex.localPosition.y >>
                vertex.localPosition.z >>
                vertex.localNormal.x >>
                vertex.localNormal.y >>
                vertex.localNormal.z >>
                vertex.u >>
                vertex.v;
            vertex.localNormal = NormalizeOr(vertex.localNormal, Vec3::Up());
            vertex.localColor = Vec3(1.0f, 1.0f, 1.0f);
            vertex.r = 255;
            vertex.g = 255;
            vertex.b = 255;
            mesh.vertices.push_back(vertex);
        } else if (tag == "f") {
            VisualTriangle tri;
            in >> tri.a >> tri.b >> tri.c;
            if (tri.a < mesh.vertices.size() &&
                tri.b < mesh.vertices.size() &&
                tri.c < mesh.vertices.size()) {
                mesh.triangles.push_back(tri);
            }
        } else if (tag == "texture") {
            std::string textureFile;
            in >> textureFile;
            if (!textureFile.empty()) {
                mesh.texturePath = path.parent_path() / textureFile;
            }
        } else {
            std::string ignored;
            std::getline(in, ignored);
        }
    }

    if (recomputeNormals) {
        RecomputeVisualMeshNormals(mesh);
    }
    for (VisualVertex& vertex : mesh.vertices) {
        if (mesh.texturePath.empty()) {
            vertex.localColor = Vec3(
                static_cast<float>(vertex.r) / 255.0f,
                static_cast<float>(vertex.g) / 255.0f,
                static_cast<float>(vertex.b) / 255.0f);
        }
    }
    return mesh;
}

std::string ReadPpmToken(std::istream& in) {
    std::string token;
    char ch = 0;
    while (in.get(ch)) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isspace(uch)) {
            continue;
        }
        if (ch == '#') {
            std::string ignored;
            std::getline(in, ignored);
            continue;
        }
        token.push_back(ch);
        break;
    }
    while (in.get(ch)) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isspace(uch)) {
            break;
        }
        if (ch == '#') {
            std::string ignored;
            std::getline(in, ignored);
            break;
        }
        token.push_back(ch);
    }
    return token;
}

bool CreateRgbaTexture(
    ID3D11Device* device,
    int width,
    int height,
    const std::vector<std::uint8_t>& rgba,
    ComPtr<ID3D11ShaderResourceView>& srv) {
    if (!device || width <= 0 || height <= 0 || rgba.empty()) {
        return false;
    }

    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = static_cast<UINT>(width);
    desc.Height = static_cast<UINT>(height);
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    desc.SampleDesc.Count = 1;
    desc.Usage = D3D11_USAGE_IMMUTABLE;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;

    D3D11_SUBRESOURCE_DATA data{};
    data.pSysMem = rgba.data();
    data.SysMemPitch = static_cast<UINT>(width * 4);

    ComPtr<ID3D11Texture2D> texture;
    if (FAILED(device->CreateTexture2D(&desc, &data, &texture))) {
        return false;
    }
    return SUCCEEDED(device->CreateShaderResourceView(texture.Get(), nullptr, &srv));
}

bool CreateSolidColorTexture(
    ID3D11Device* device,
    std::uint8_t r,
    std::uint8_t g,
    std::uint8_t b,
    std::uint8_t a,
    ComPtr<ID3D11ShaderResourceView>& srv) {
    const std::vector<std::uint8_t> rgba{r, g, b, a};
    return CreateRgbaTexture(device, 1, 1, rgba, srv);
}

bool LoadPpmTexture(
    ID3D11Device* device,
    const std::filesystem::path& path,
    ComPtr<ID3D11ShaderResourceView>& srv,
    std::string& error) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        error = "Unable to open boat texture " + path.string();
        return false;
    }

    const std::string magic = ReadPpmToken(in);
    const std::string widthToken = ReadPpmToken(in);
    const std::string heightToken = ReadPpmToken(in);
    const std::string maxToken = ReadPpmToken(in);
    if (magic != "P6" || widthToken.empty() || heightToken.empty() || maxToken.empty()) {
        error = "Invalid PPM header in " + path.string();
        return false;
    }

    const int width = std::stoi(widthToken);
    const int height = std::stoi(heightToken);
    const int maxValue = std::stoi(maxToken);
    if (width <= 0 || height <= 0 || maxValue != 255) {
        error = "Unsupported PPM dimensions or range in " + path.string();
        return false;
    }

    std::vector<std::uint8_t> rgb(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3u);
    in.read(reinterpret_cast<char*>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
    if (in.gcount() != static_cast<std::streamsize>(rgb.size())) {
        error = "Truncated PPM image data in " + path.string();
        return false;
    }

    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u);
    for (std::size_t i = 0, j = 0; i < rgb.size(); i += 3, j += 4) {
        rgba[j + 0] = rgb[i + 0];
        rgba[j + 1] = rgb[i + 1];
        rgba[j + 2] = rgb[i + 2];
        rgba[j + 3] = 255;
    }

    if (!CreateRgbaTexture(device, width, height, rgba, srv)) {
        error = "CreateTexture2D failed for boat texture " + path.string();
        return false;
    }
    return true;
}

Vec3 RedOrangeTint(const VisualVertex& vertex) {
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
    return Vec3(Saturate(color.x), Saturate(color.y), Saturate(color.z));
}

void PushTriangle(
    std::vector<Vertex>& vertices,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const Vec3& normal,
    const Vec3& color,
    float alpha = 1.0f) {
    const Vec3 cleanNormal = NormalizeOr(normal, Vec3::Up());
    const Vertex va{a.x, a.y, a.z, cleanNormal.x, cleanNormal.y, cleanNormal.z, color.x, color.y, color.z, alpha, 0.0f, 0.0f};
    const Vertex vb{b.x, b.y, b.z, cleanNormal.x, cleanNormal.y, cleanNormal.z, color.x, color.y, color.z, alpha, 1.0f, 0.0f};
    const Vertex vc{c.x, c.y, c.z, cleanNormal.x, cleanNormal.y, cleanNormal.z, color.x, color.y, color.z, alpha, 0.0f, 1.0f};
    vertices.push_back(va);
    vertices.push_back(vb);
    vertices.push_back(vc);
}

std::uint32_t HashGrid(std::uint32_t x, std::uint32_t y, std::uint32_t salt) {
    std::uint32_t h = x * 0x8da6b343u;
    h ^= y * 0xd8163841u;
    h ^= salt * 0xcb1ab31fu;
    h ^= h >> 16u;
    h *= 0x7feb352du;
    h ^= h >> 15u;
    h *= 0x846ca68bu;
    h ^= h >> 16u;
    return h;
}

float Hash01(std::uint32_t x, std::uint32_t y, std::uint32_t salt) {
    return static_cast<float>((HashGrid(x, y, salt) >> 8u) & 0x00FFFFFFu) /
        static_cast<float>(0x01000000u);
}

float WrappedAngleDistance(float a, float b) {
    float d = std::fmod(a - b + Pi, kTwoPi);
    if (d < 0.0f) {
        d += kTwoPi;
    }
    return std::abs(d - Pi);
}

float AngularLobe(float angle, float center, float halfWidth, float feather) {
    return 1.0f - SmoothStep(halfWidth, halfWidth + feather, WrappedAngleDistance(angle, center));
}

Vec3 InverseInertiaWorld(
    const Quat& orientation,
    const Vec3& inertiaLocal,
    const Vec3& angularImpulseWorld) {
    const Vec3 local = orientation.Conjugate().Rotate(angularImpulseWorld);
    const Vec3 divided(
        inertiaLocal.x > 1.0e-4f ? local.x / inertiaLocal.x : 0.0f,
        inertiaLocal.y > 1.0e-4f ? local.y / inertiaLocal.y : 0.0f,
        inertiaLocal.z > 1.0e-4f ? local.z / inertiaLocal.z : 0.0f);
    return orientation.Rotate(divided);
}

float ContactEffectiveMassDenominator(
    const RigidBodyState& body,
    const SimpleBoatSimulatorConfig& config,
    const Vec3& centerOfMassWorld,
    const Vec3& pointWorld,
    const Vec3& direction) {
    const float invMass = 1.0f / std::max(body.mass, 1.0f);
    const Vec3 r = pointWorld - centerOfMassWorld;
    const Vec3 angular = InverseInertiaWorld(
        body.orientation,
        config.inertiaLocal,
        Cross(r, direction));
    return std::max(invMass + Dot(Cross(angular, r), direction), invMass);
}

void ApplyImpulseAtPoint(
    RigidBodyState& body,
    const SimpleBoatSimulatorConfig& config,
    const Vec3& centerOfMassWorld,
    const Vec3& pointWorld,
    const Vec3& impulseWorld) {
    const float invMass = 1.0f / std::max(body.mass, 1.0f);
    body.linearVelocity += impulseWorld * invMass;
    body.angularVelocity += InverseInertiaWorld(
        body.orientation,
        config.inertiaLocal,
        Cross(pointWorld - centerOfMassWorld, impulseWorld));
}

void AppendQuad(
    std::vector<Vertex>& vertices,
    std::vector<std::uint32_t>& indices,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const Vec3& d,
    const Vec3& color) {
    const Vec3 normal = NormalizeOr(Cross(b - a, c - a), Vec3::Up());
    const std::uint32_t base = static_cast<std::uint32_t>(vertices.size());
    vertices.push_back(Vertex{a.x, a.y, a.z, normal.x, normal.y, normal.z, color.x, color.y, color.z, 1.0f, 0.0f, 0.0f});
    vertices.push_back(Vertex{b.x, b.y, b.z, normal.x, normal.y, normal.z, color.x, color.y, color.z, 1.0f, 1.0f, 0.0f});
    vertices.push_back(Vertex{c.x, c.y, c.z, normal.x, normal.y, normal.z, color.x, color.y, color.z, 1.0f, 1.0f, 1.0f});
    vertices.push_back(Vertex{d.x, d.y, d.z, normal.x, normal.y, normal.z, color.x, color.y, color.z, 1.0f, 0.0f, 1.0f});
    indices.push_back(base + 0u);
    indices.push_back(base + 1u);
    indices.push_back(base + 2u);
    indices.push_back(base + 0u);
    indices.push_back(base + 2u);
    indices.push_back(base + 3u);
}

void AddPrismSegment(
    std::vector<Vertex>& vertices,
    std::vector<std::uint32_t>& indices,
    const Vec3& start,
    const Vec3& end,
    float halfWidth,
    float halfDepth,
    const Vec3& color) {
    const Vec3 axis = NormalizeOr(end - start, Vec3::Up());
    Vec3 side = NormalizeOr(Cross(axis, Vec3::Up()), Vec3::Right());
    if (LengthSquared(side) < 1.0e-6f) {
        side = Vec3::Right();
    }
    const Vec3 up = NormalizeOr(Cross(side, axis), Vec3::Up());

    const Vec3 s0 = start - side * halfWidth - up * halfDepth;
    const Vec3 s1 = start + side * halfWidth - up * halfDepth;
    const Vec3 s2 = start + side * halfWidth + up * halfDepth;
    const Vec3 s3 = start - side * halfWidth + up * halfDepth;
    const Vec3 e0 = end - side * halfWidth - up * halfDepth;
    const Vec3 e1 = end + side * halfWidth - up * halfDepth;
    const Vec3 e2 = end + side * halfWidth + up * halfDepth;
    const Vec3 e3 = end - side * halfWidth + up * halfDepth;

    AppendQuad(vertices, indices, s0, e0, e1, s1, color);
    AppendQuad(vertices, indices, s1, e1, e2, s2, color);
    AppendQuad(vertices, indices, s2, e2, e3, s3, color);
    AppendQuad(vertices, indices, s3, e3, e0, s0, color);
    AppendQuad(vertices, indices, s3, s2, s1, s0, color);
    AppendQuad(vertices, indices, e0, e1, e2, e3, color);
}

void BuildMangroveRootMesh(std::vector<Vertex>& vertices, std::vector<std::uint32_t>& indices) {
    vertices.clear();
    indices.clear();
    const Vec3 white(1.0f, 1.0f, 1.0f);
    const std::array<Vec3, 5> starts = {
        Vec3(-0.18f, -0.32f, -0.18f),
        Vec3(0.16f, -0.35f, -0.10f),
        Vec3(-0.04f, -0.30f, 0.04f),
        Vec3(0.22f, -0.28f, 0.12f),
        Vec3(-0.22f, -0.34f, 0.16f),
    };
    const std::array<Vec3, 5> ends = {
        Vec3(-0.58f, 0.64f, 0.72f),
        Vec3(0.48f, 0.74f, 0.58f),
        Vec3(0.02f, 0.95f, 0.24f),
        Vec3(0.76f, 0.52f, 0.22f),
        Vec3(-0.72f, 0.42f, 0.26f),
    };
    for (std::size_t i = 0; i < starts.size(); ++i) {
        const float radius = 0.035f + static_cast<float>(i % 3u) * 0.006f;
        AddPrismSegment(vertices, indices, starts[i], ends[i], radius, radius * 0.82f, white);
    }
    AddPrismSegment(vertices, indices, Vec3(-0.20f, 0.48f, 0.08f), Vec3(0.22f, 1.02f, 0.04f), 0.050f, 0.040f, white);
}

void BuildMangroveCanopyMesh(std::vector<Vertex>& vertices, std::vector<std::uint32_t>& indices) {
    vertices.clear();
    indices.clear();
    constexpr int slices = 10;
    constexpr int rings = 6;
    const Vec3 white(1.0f, 1.0f, 1.0f);

    for (int r = 0; r <= rings; ++r) {
        const float t = static_cast<float>(r) / static_cast<float>(rings);
        const float phi = -Pi * 0.5f + t * Pi;
        const float cp = std::cos(phi);
        const float sp = std::sin(phi);
        for (int s = 0; s < slices; ++s) {
            const float u = static_cast<float>(s) / static_cast<float>(slices);
            const float theta = u * kTwoPi;
            const float lobe =
                1.0f +
                0.10f * std::sin(theta * 3.0f + static_cast<float>(r) * 1.7f) +
                0.07f * std::sin(theta * 5.0f + static_cast<float>(r) * 0.9f);
            const Vec3 p(
                std::cos(theta) * cp * 1.08f * lobe,
                sp * 0.66f * lobe,
                std::sin(theta) * cp * 0.92f * lobe);
            const Vec3 n = NormalizeOr(Vec3(p.x / 1.08f, p.y / 0.66f, p.z / 0.92f), Vec3::Up());
            vertices.push_back(Vertex{
                p.x,
                p.y,
                p.z,
                n.x,
                n.y,
                n.z,
                white.x,
                white.y,
                white.z,
                1.0f,
                u,
                t});
        }
    }

    for (int r = 0; r < rings; ++r) {
        for (int s = 0; s < slices; ++s) {
            const int sn = (s + 1) % slices;
            const std::uint32_t i0 = static_cast<std::uint32_t>(r * slices + s);
            const std::uint32_t i1 = static_cast<std::uint32_t>(r * slices + sn);
            const std::uint32_t i2 = static_cast<std::uint32_t>((r + 1) * slices + s);
            const std::uint32_t i3 = static_cast<std::uint32_t>((r + 1) * slices + sn);
            indices.push_back(i0);
            indices.push_back(i2);
            indices.push_back(i1);
            indices.push_back(i1);
            indices.push_back(i2);
            indices.push_back(i3);
        }
    }
}

const std::string& SharedShaderSource() {
    static const std::string source = [] {
        std::string shader;
        shader.reserve(131072);
        shader += R"(
#pragma pack_matrix(row_major)

cbuffer FrameConstants : register(b0)
{
    float4x4 g_worldToClip;
    float4x4 g_clipToWorld;
    float4 g_frameCameraPosition;
    float4 g_sunDirectionIntensity;
    float4 g_sunColorSpecular;
    float4 g_ambientColor;
    float4 g_skyHorizonColor;
    float4 g_skyZenithColor;
    float4 g_subsurfaceColorStrength;
    float4 g_postParams;
};

cbuffer OceanConstants : register(b1)
{
    float4 g_oceanCenterDomainTimeCount;
    float4 g_oceanProfile;
    float4 g_oceanWhitecap;
    float4 g_wakeCenterDomain;
    float4 g_cameraPosition;
    float4 g_oceanAppearanceParams;
    float4 g_oceanBottomParams;
    float4 g_keyWestSandColor;
    float4 g_keyWestShallowColor;
    float4 g_keyWestDeepColor;
    float4 g_keyWestGrassColor;
    float4 g_routeOriginInvSize;
    float4 g_routeParams;
    float4 g_oceanFogParams;
    float4 g_oceanVisualDebugParams;
    // x=angular frequency, y=Stockdon horizontal R2 reach,
    // z=deep-water wavelength, w=offshore significant height.
    float4 g_nearShoreParams;
    float4 g_waveDirAmp[48];
    float4 g_wavePhaseOmegaSteepCrest[48];
};

cbuffer MinimapConstants : register(b2)
{
    float4 g_minimapBoatOriginForward;
    float4 g_minimapRouteOriginInvSize;
    float4 g_minimapParams;
    float4 g_minimapRect;
};

Texture2D g_wakeTexture : register(t0);
Texture2D g_oceanNormalTexture : register(t1);
Texture2D g_hdrSceneTexture : register(t2);
Texture2D g_boatTexture : register(t3);
Texture2D<float> g_opaqueDepthTexture : register(t4);
Texture2D g_routeTexture : register(t5);
Texture2D g_sandDetailTexture : register(t6);
SamplerState g_wakeSampler : register(s0);
SamplerState g_oceanSampler : register(s1);
SamplerState g_routeSampler : register(s2);

float RouteTerrainHeightRelativeToSeaMeters(float4 raw) { return raw.r; }
float RouteSignedShoreDistanceMeters(float4 raw) { return raw.g; }
float RouteMaterialBlend(float4 raw) { return raw.b; }
float RouteFoamWetnessMask(float4 raw) { return raw.a; }
float RouteDerivedWaterDepthMeters(float4 raw) { return max(-RouteTerrainHeightRelativeToSeaMeters(raw), 0.0); }
float RouteDryLandMask(float4 raw)
{
    return smoothstep(0.02, 0.18, RouteTerrainHeightRelativeToSeaMeters(raw));
}

// FEATURE: Coastline/StationarySurfDomain
// Centralized surf-domain constants. Keep these as tunable LookDev knobs and
// do not replace them with camera-relative or boat-relative phase math.
static const float kSurfDomainDepthEnter = 0.06;
static const float kSurfDomainDepthFull = 0.28;
static const float kSurfDomainDepthFadeStart = 15.0;
static const float kSurfDomainDepthFadeEnd = 22.0;
static const float kSurfDomainSdfOffshoreEnter = -260.0;
static const float kSurfDomainSdfOffshoreFull = -190.0;
static const float kSurfDomainSdfLandFadeStart = 1.50;
static const float kSurfDomainSdfLandFadeEnd = 7.50;
static const float kSurfFoamPhaseToCycles = 0.159154943;
static const float kSurfFoamShoreUvScale = 0.075;
static const float kSurfFoamAdvectionPhaseRatio = 0.72;

struct VSInput
{
    float3 position : POSITION;
    float3 normal : NORMAL;
    float4 color : COLOR;
    float2 uv : TEXCOORD;
};

struct MangroveVSInput
{
    float3 position : POSITION;
    float3 normal : NORMAL;
    float4 color : COLOR;
    float2 uv : TEXCOORD0;
    float4 instanceRow0 : TEXCOORD1;
    float4 instanceRow1 : TEXCOORD2;
    float4 instanceRow2 : TEXCOORD3;
    float4 instanceRow3 : TEXCOORD4;
    float4 instanceTint : TEXCOORD5;
};

struct VSOutput
{
    float4 position : SV_Position;
    float3 normal : TEXCOORD0;
    float4 color : TEXCOORD1;
    float3 worldPosition : TEXCOORD2;
    float2 uv : TEXCOORD3;
    float foam : TEXCOORD4;
    float waveSlope : TEXCOORD5;
    float crestCue : TEXCOORD6;
    float troughCue : TEXCOORD7;
    float breakerCue : TEXCOORD8;
    float aeration : TEXCOORD9;
    float surfDomain : TEXCOORD10;
};

struct PostOutput
{
    float4 position : SV_Position;
    float2 uv : TEXCOORD0;
};

VSOutput VSBoat(VSInput input)
{
    VSOutput output;
    output.position = mul(float4(input.position, 1.0), g_worldToClip);
    output.normal = normalize(input.normal);
    output.color = input.color;
    output.worldPosition = input.position;
    output.uv = input.uv;
    output.foam = 0.0;
    output.waveSlope = 0.0;
    output.crestCue = 0.0;
    output.troughCue = 0.0;
    output.breakerCue = 0.0;
    output.aeration = 0.0;
    output.surfDomain = 0.0;
    return output;
}

VSOutput VSTerrain(VSInput input)
{
    VSOutput output;
    output.position = mul(float4(input.position, 1.0), g_worldToClip);
    output.normal = normalize(input.normal);
    output.color = input.color;
    output.worldPosition = input.position;
    output.uv = input.uv;
    output.foam = 0.0;
    output.waveSlope = 0.0;
    output.crestCue = 0.0;
    output.troughCue = 0.0;
    output.breakerCue = 0.0;
    output.aeration = 0.0;
    output.surfDomain = 0.0;
    return output;
}

VSOutput VSMangrove(MangroveVSInput input)
{
    const float4x4 instanceWorld = float4x4(
        input.instanceRow0,
        input.instanceRow1,
        input.instanceRow2,
        input.instanceRow3);
    const float4 world = mul(float4(input.position, 1.0), instanceWorld);
    const float3 normal = normalize(mul(float4(input.normal, 0.0), instanceWorld).xyz);

    VSOutput output;
    output.position = mul(world, g_worldToClip);
    output.normal = normal;
    output.color = float4(saturate(input.color.rgb * input.instanceTint.rgb), 1.0);
    output.worldPosition = world.xyz;
    output.uv = input.uv;
    output.foam = 0.0;
    output.waveSlope = 0.0;
    output.crestCue = 0.0;
    output.troughCue = 0.0;
    output.breakerCue = 0.0;
    output.aeration = 0.0;
    output.surfDomain = 0.0;
    return output;
}

PostOutput VSFullscreen(uint vertexId : SV_VertexID)
{
    PostOutput output;
    const float2 uv = float2((vertexId << 1) & 2, vertexId & 2);
    output.position = float4(uv * float2(2.0, -2.0) + float2(-1.0, 1.0), 0.0, 1.0);
    output.uv = uv;
    return output;
}

float Hash21(float2 value)
{
    return frac(sin(dot(value, float2(127.1, 311.7))) * 43758.5453);
}

float ValueNoise(float2 value)
{
    const float2 cell = floor(value);
    float2 f = frac(value);
    f = f * f * (3.0 - 2.0 * f);
    const float a = Hash21(cell);
    const float b = Hash21(cell + float2(1.0, 0.0));
    const float c = Hash21(cell + float2(0.0, 1.0));
    const float d = Hash21(cell + float2(1.0, 1.0));
    return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
}
)";
        shader += R"(

float3 AcesFilm(float3 color)
{
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return saturate((color * (a * color + b)) / (color * (c * color + d) + e));
}

float Luminance(float3 color)
{
    return dot(color, float3(0.2126, 0.7152, 0.0722));
}

float3 ResolveSceneAntiAlias(float2 uv, float2 texel)
{
    const float3 center = g_hdrSceneTexture.Sample(g_wakeSampler, uv).rgb;
    const float3 north = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(0.0, -1.0)).rgb;
    const float3 south = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(0.0, 1.0)).rgb;
    const float3 north2 = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(0.0, -2.5)).rgb;
    const float3 south2 = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(0.0, 2.5)).rgb;
    const float3 north4 = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(0.0, -5.0)).rgb;
    const float3 south4 = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(0.0, 5.0)).rgb;
    const float3 east = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(1.0, 0.0)).rgb;
    const float3 west = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(-1.0, 0.0)).rgb;
    const float3 northEast = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(1.0, -1.0)).rgb;
    const float3 southWest = g_hdrSceneTexture.Sample(g_wakeSampler, uv + texel * float2(-1.0, 1.0)).rgb;

    const float lumaCenter = Luminance(center);
    const float lumaMin = min(lumaCenter, min(min(Luminance(north), Luminance(south)), min(Luminance(east), Luminance(west))));
    const float lumaMax = max(lumaCenter, max(max(Luminance(north), Luminance(south)), max(Luminance(east), Luminance(west))));
    const float edge = smoothstep(0.020, 0.16, lumaMax - lumaMin);
    const float directionalEdge =
        abs(Luminance(north) - Luminance(south)) +
        abs(Luminance(east) - Luminance(west));
    const float aliasWeight = saturate(edge * smoothstep(0.018, 0.18, directionalEdge) * 0.72);
    const float3 resolved =
        center * 0.48 +
        (north + south + east + west) * 0.105 +
        (northEast + southWest) * 0.050;
    const float3 verticalLensResolve =
        center * 0.28 +
        (north + south) * 0.18 +
        (north2 + south2) * 0.12 +
        (north4 + south4) * 0.07;
    const float waterResolve = smoothstep(0.34, 0.54, uv.y);
    return lerp(lerp(center, resolved, aliasWeight), verticalLensResolve, waterResolve * 0.38);
}

float3 FresnelSchlick(float cosTheta, float3 f0);
float GgxDistribution(float nDotH, float roughness);
float GgxGeometrySmith(float nDotV, float nDotL, float roughness);
float3 AnalyticalSky(float3 direction);

struct TerrainRouteData
{
    float valid;
    float2 uv;
    float4 route;
    float terrainHeight;
    float shoreDistance;
    float materialBlend;
    float wetnessMask;
    float2 heightGradient;
    float2 sdfGradient;
};

struct SandDetailData
{
    float2 slope;
    float grain;
    float roughnessNoise;
    float flecks;
};

TerrainRouteData SampleTerrainRouteData(float3 worldPosition)
{
    TerrainRouteData data;
    data.valid = 0.0;
    data.uv = (worldPosition.xz - g_routeOriginInvSize.xy) * g_routeOriginInvSize.zw + 0.5;
    data.route = float4(worldPosition.y - g_oceanProfile.x, 1000.0, 0.85, 0.0);
    data.terrainHeight = worldPosition.y - g_oceanProfile.x;
    data.shoreDistance = 1000.0;
    data.materialBlend = 0.85;
    data.wetnessMask = 0.0;
    data.heightGradient = 0.0;
    data.sdfGradient = float2(0.0, 1.0);

    const bool inRoute =
        g_routeParams.z > 0.5 &&
        all(data.uv >= 0.0) &&
        all(data.uv <= 1.0);
    if (!inRoute) {
        return data;
    }

    const float sampleMeters = max(max(g_routeParams.x, g_routeParams.y) * 0.001953125, 3.5);
    const float2 uvStep = g_routeOriginInvSize.zw * sampleMeters;
    const float4 center = g_routeTexture.SampleLevel(g_routeSampler, data.uv, 0.0);
    const float4 east = g_routeTexture.SampleLevel(g_routeSampler, saturate(data.uv + float2(uvStep.x, 0.0)), 0.0);
    const float4 west = g_routeTexture.SampleLevel(g_routeSampler, saturate(data.uv - float2(uvStep.x, 0.0)), 0.0);
    const float4 north = g_routeTexture.SampleLevel(g_routeSampler, saturate(data.uv + float2(0.0, uvStep.y)), 0.0);
    const float4 south = g_routeTexture.SampleLevel(g_routeSampler, saturate(data.uv - float2(0.0, uvStep.y)), 0.0);
    const float invSpan = 1.0 / max(sampleMeters * 2.0, 0.001);

    data.valid = 1.0;
    data.route = center;
    data.terrainHeight = RouteTerrainHeightRelativeToSeaMeters(center);
    data.shoreDistance = RouteSignedShoreDistanceMeters(center);
    data.materialBlend = RouteMaterialBlend(center);
    data.wetnessMask = RouteFoamWetnessMask(center);
    data.heightGradient = float2(
        RouteTerrainHeightRelativeToSeaMeters(east) - RouteTerrainHeightRelativeToSeaMeters(west),
        RouteTerrainHeightRelativeToSeaMeters(north) - RouteTerrainHeightRelativeToSeaMeters(south)) * invSpan;
    data.sdfGradient = float2(
        RouteSignedShoreDistanceMeters(east) - RouteSignedShoreDistanceMeters(west),
        RouteSignedShoreDistanceMeters(north) - RouteSignedShoreDistanceMeters(south)) * invSpan;
    return data;
}

SandDetailData SampleSandDetail(float2 worldXZ, float2 shoreNormal, float2 shoreTangent, float wetMask)
{
    const float2 alignedUv =
        float2(dot(worldXZ, shoreTangent), dot(worldXZ, shoreNormal)) * float2(0.078, 0.185);
    const float2 grainUv =
        float2(dot(worldXZ, shoreTangent), dot(worldXZ, shoreNormal)) * float2(0.330, 0.620) +
        float2(17.0, -9.0);
    const float4 broad = g_sandDetailTexture.Sample(g_oceanSampler, alignedUv);
    const float4 fine = g_sandDetailTexture.Sample(g_oceanSampler, grainUv + (broad.rg - 0.5) * 0.18);

    SandDetailData detail;
    detail.slope =
        ((broad.rg * 2.0 - 1.0) * 0.050 +
         (fine.rg * 2.0 - 1.0) * 0.018) *
        lerp(1.18, 0.62, wetMask);
    detail.grain = saturate(broad.b * 0.58 + fine.b * 0.42);
    detail.roughnessNoise = saturate(broad.a * 0.52 + fine.a * 0.48);
    detail.flecks = smoothstep(0.91, 0.995, fine.b) * (1.0 - wetMask * 0.78);
    return detail;
}

struct RouteSwashState
{
    float waterCoverage;
    float foamCoverage;
    float breakerFoamBand;
    float swashFoamBand;
    float lace;
    float runupMeters;
    float thinRunupMeters;
    float pulse;
    float wetness;
    float thinSheet;
    float depthSoftness;
};

RouteSwashState EvaluateRouteSwash(
    float2 worldXZ,
    float shoreDistance,
    float terrainHeight,
    float routeWetnessMask,
    float waveScale,
    float time,
    float routeInfluence)
{
    // The cross-shore solver supplies the Stockdon et al. R2 reach. A normal
    // wave uses about half that extreme reach; group/noise modulation supplies
    // individual uprush and backwash without repainting a static shoreline ring.
    const float physicalRunupMeters = max(g_nearShoreParams.y, 2.5);
    const float swashBaseMeters = clamp(physicalRunupMeters * 0.52, 2.5, 18.0);
    const float swashNoise =
        ValueNoise(worldXZ * 0.024 + float2(time * 0.055, -time * 0.020)) * 0.58 +
        ValueNoise(worldXZ * 0.071 + 29.0) * 0.42;
    const float swashPulse =
        0.5 + 0.5 * sin(
            time * max(g_nearShoreParams.x * 0.62, 0.42) +
            shoreDistance * 0.24 +
            swashNoise * 5.2);
    const float runupMeters =
        swashBaseMeters * lerp(0.54, 1.20, swashPulse) +
        swashNoise * 1.15;
    const float thinRunupMeters =
        clamp(
            swashBaseMeters * lerp(0.18, 0.68, swashPulse) +
                (swashNoise - 0.5) * 1.15 +
                waveScale * 0.10,
            0.45,
            min(physicalRunupMeters, 12.0));
    const float offshoreWaterCoverage =
        1.0 - smoothstep(-0.55, 0.12, shoreDistance);
    const float swashSheetCoverage =
        (1.0 - smoothstep(thinRunupMeters - 0.12, thinRunupMeters + 0.72, shoreDistance)) *
        smoothstep(-0.20, 0.28, shoreDistance) *
        (0.20 + 0.24 * swashPulse);
    const float waterCoverage =
        saturate(max(offshoreWaterCoverage, swashSheetCoverage));
    const float breakerFoamBand =
        smoothstep(-6.5, -2.8, shoreDistance) *
        (1.0 - smoothstep(-0.90, 0.45, shoreDistance));
    const float swashFoamBand =
        smoothstep(-2.2, -0.25, shoreDistance) *
        (1.0 - smoothstep(0.65, 2.20, shoreDistance)) *
        lerp(0.72, 1.08, swashPulse);
    const float swashLace =
        smoothstep(
            0.34,
            0.82,
            ValueNoise(worldXZ * 0.180 + float2(time * 0.32, -time * 0.18)) * 0.60 +
            ValueNoise(worldXZ * 0.610 - float2(time * 0.56, time * 0.21)) * 0.40);
    const float foamCoverage =
        saturate(
            max(breakerFoamBand * 0.44, swashFoamBand * (0.10 + swashLace * 0.26))) *
        waterCoverage;
    const float waterlineWet =
        (1.0 - smoothstep(0.35, 3.8, shoreDistance)) *
        (1.0 - smoothstep(0.05, 0.75, terrainHeight));
    const float wetBackwashReach = min(runupMeters, 2.4);
    const float recentBackwash =
        (1.0 - smoothstep(-1.8, wetBackwashReach + 1.45, shoreDistance)) *
        (0.30 + 0.70 * swashPulse) *
        (1.0 - smoothstep(0.16, 0.92, terrainHeight));
    const float wetness =
        saturate(waterlineWet * 0.74 + recentBackwash * 0.22 + routeWetnessMask * 0.05);

    RouteSwashState state;
    state.waterCoverage = lerp(1.0, saturate(waterCoverage), routeInfluence);
    state.foamCoverage = lerp(1.0, foamCoverage, routeInfluence);
    state.breakerFoamBand = breakerFoamBand * routeInfluence;
    state.swashFoamBand = swashFoamBand * routeInfluence;
    state.lace = swashLace;
    state.runupMeters = runupMeters;
    state.thinRunupMeters = thinRunupMeters;
    state.pulse = swashPulse;
    state.wetness = wetness * routeInfluence;
    state.thinSheet = lerp(1.0, saturate(swashSheetCoverage * 2.4), routeInfluence);
    state.depthSoftness = 1.0;
    return state;
}

float TerrainWetMask(TerrainRouteData route, float2 worldXZ, float time)
{
    const RouteSwashState swash = EvaluateRouteSwash(
        worldXZ,
        route.shoreDistance,
        route.terrainHeight,
        route.wetnessMask,
        max(g_oceanProfile.z, 0.25),
        time,
        route.valid);
    return saturate(swash.wetness);
}

float RouteUnderwaterShelfMask(float signedShoreDistance)
{
    return smoothstep(-22.0, -2.0, signedShoreDistance) * (1.0 - step(0.0, signedShoreDistance));
}

float RouteWetSandDebugMask(float signedShoreDistance)
{
    return smoothstep(-2.0, -0.25, signedShoreDistance) * (1.0 - smoothstep(5.0, 6.0, signedShoreDistance));
}

float RouteWetSandMaterialMask(float signedShoreDistance)
{
    return smoothstep(-0.55, -0.08, signedShoreDistance) * (1.0 - smoothstep(0.45, 1.10, signedShoreDistance));
}

float3 RouteDrySandAlbedo()
{
    return float3(0.905, 0.885, 0.825);
}

float3 RouteWetSandAlbedo(float wetness)
{
    const float3 drySand = RouteDrySandAlbedo();
    return lerp(drySand, drySand * 0.72, saturate(wetness));
}

float EvaluateDynamicShoreDistance(
    float2 worldXZ,
    float staticShoreDistance,
    float2 shoreNormal,
    float time)
{
    const float2 safeNormal = length(shoreNormal) > 0.001
        ? normalize(shoreNormal)
        : float2(0.0, 1.0);
    const float2 shoreTangent = float2(-safeNormal.y, safeNormal.x);
    const float shorePhase = dot(worldXZ, shoreTangent);
    const float waveNoise = ValueNoise(worldXZ * 0.35 + float2(17.0, -9.0)) * 2.0 - 1.0;
    const float swash =
        waveNoise * 0.40 +
        sin(time * 2.0 + shorePhase * 0.50 + waveNoise * 1.2) * 0.80;
    return staticShoreDistance + swash;
}

float RouteDryBeachDebugMask(float signedShoreDistance)
{
    return smoothstep(6.0, 8.0, signedShoreDistance) * (1.0 - smoothstep(18.0, 22.0, signedShoreDistance));
}

float3 RouteSdfSeabedColor(float signedShoreDistance)
{
    const float shelf = RouteUnderwaterShelfMask(signedShoreDistance);
    const float contactSand =
        smoothstep(-4.0, -1.25, signedShoreDistance) *
        (1.0 - smoothstep(-0.20, 0.35, signedShoreDistance));
    const float3 submergedShelf = float3(0.070, 0.430, 0.475);
    const float3 contactFloor = lerp(submergedShelf, RouteWetSandAlbedo(0.52), 0.22);
    const float3 deepFloor = float3(0.040, 0.260, 0.320);
    return lerp(deepFloor, lerp(submergedShelf, contactFloor, contactSand), shelf);
}

float3 RouteCoastDebugColor(float signedShoreDistance)
{
    return saturate(float3(
        RouteWetSandDebugMask(signedShoreDistance),
        RouteUnderwaterShelfMask(signedShoreDistance),
        RouteDryBeachDebugMask(signedShoreDistance)));
}

)";
        shader += R"(
float4 PSTerrain(VSOutput input) : SV_Target
{
    clip(input.worldPosition.y - (g_oceanProfile.x - 0.015));

    const float time = g_oceanCenterDomainTimeCount.z;
    const TerrainRouteData route = SampleTerrainRouteData(input.worldPosition);
    const float2 worldXZ = input.worldPosition.xz;
    const float2 fallbackDirection = normalize(float2(0.84, 0.54));
    float2 shoreNormal = length(route.sdfGradient) > 0.0002
        ? normalize(route.sdfGradient)
        : fallbackDirection;
    const float2 shoreTangent = float2(-shoreNormal.y, shoreNormal.x);

    float3 normal = normalize(input.normal);
    if (route.valid > 0.5) {
        normal = normalize(float3(-route.heightGradient.x, 1.0, -route.heightGradient.y));
    }

    const float shoreDistance = route.shoreDistance;
    const float terrainHeight = route.terrainHeight;
    RouteSwashState terrainSwash = EvaluateRouteSwash(
        worldXZ,
        shoreDistance,
        terrainHeight,
        route.wetnessMask,
        max(g_oceanProfile.z, 0.25),
        time,
        route.valid);
    const float staticWetEdgeNoise =
        (ValueNoise(worldXZ * 0.42 + float2(31.0, -17.0)) * 2.0 - 1.0) * 0.22 +
        (ValueNoise(worldXZ * 1.15 + float2(-8.0, 43.0)) * 2.0 - 1.0) * 0.08;
    const float staticWetShoreDistance = shoreDistance + staticWetEdgeNoise;
    const float wetPatchNoise =
        ValueNoise(worldXZ * 1.85 + float2(12.0, -34.0)) * 0.55 +
        ValueNoise(worldXZ * 4.70 + float2(-27.0, 18.0)) * 0.45;
    const float wetEdgePerturb = (wetPatchNoise - 0.5) * 0.42;
    const float inlandEdgeNoise =
        (ValueNoise(worldXZ * 0.052 + float2(11.7, -4.3)) * 2.0 - 1.0) * 6.0 +
        (ValueNoise(worldXZ * 0.145 + float2(-8.5, 23.1)) * 2.0 - 1.0) * 3.2;
    const float fingerNoise =
        smoothstep(
            0.48,
            0.86,
            ValueNoise(
                float2(
                    dot(worldXZ, shoreNormal) * 0.050,
                    dot(worldXZ, shoreTangent) * 0.120) +
                37.0));
    const float sandFinger =
        fingerNoise *
        smoothstep(5.0, 10.0, shoreDistance) *
        (1.0 - smoothstep(16.0, 34.0, shoreDistance));
    const float zonedShoreDistance = shoreDistance + inlandEdgeNoise - sandFinger * 8.5;
    const float beachMask = route.valid * (1.0 - smoothstep(8.0, 16.0, zonedShoreDistance));
    const float dryBeachMask =
        route.valid *
        smoothstep(2.5, 6.5, zonedShoreDistance) *
        (1.0 - smoothstep(10.0, 16.0, zonedShoreDistance));
    const float inlandMask = route.valid * smoothstep(10.0, 22.0, zonedShoreDistance);
    const float wetCoreDistance = staticWetShoreDistance + wetEdgePerturb;
    const float explicitWetBand =
        route.valid *
        RouteWetSandMaterialMask(wetCoreDistance) *
        (1.0 - smoothstep(0.02, 1.65, terrainHeight));
    const float staticRouteWetness =
        route.valid *
        route.wetnessMask *
        (1.0 - smoothstep(0.05, 1.15, terrainHeight)) *
        (1.0 - smoothstep(1.6, 3.0, shoreDistance));
    const float swashReachNoise =
        (ValueNoise(worldXZ * 0.58 + float2(-19.0, 6.0)) * 2.0 - 1.0) * 0.16 +
        (ValueNoise(worldXZ * 2.20 + float2(47.0, -31.0)) * 2.0 - 1.0) * 0.06;
    const float swashReachDistance = shoreDistance + swashReachNoise;
    const float swashDampReach =
        terrainSwash.thinSheet *
        smoothstep(-0.10, 0.24, swashReachDistance) *
        (1.0 - smoothstep(
            terrainSwash.thinRunupMeters + 0.08,
            terrainSwash.thinRunupMeters + 0.78,
            swashReachDistance));
    const float swashDampUnderlay =
        route.valid *
        saturate(max(terrainSwash.wetness * 0.58, swashDampReach * 1.02)) *
        (1.0 - smoothstep(0.04, 1.42, terrainHeight));
    const float edgeMoisture =
        smoothstep(-0.70, -0.10, staticWetShoreDistance + wetEdgePerturb * 0.20) *
        (1.0 - smoothstep(0.82, 1.85, staticWetShoreDistance + wetEdgePerturb * 0.28));
    const float inlandDampFalloff =
        1.0 - smoothstep(0.95, 2.55, shoreDistance);
    const float dampHalo =
        route.valid *
        edgeMoisture *
        inlandDampFalloff *
        (1.0 - smoothstep(0.04, 1.35, terrainHeight)) *
        lerp(0.16, 0.38, wetPatchNoise);
    const float wetCoreMask =
        saturate(max(explicitWetBand * (0.32 + wetPatchNoise * 0.12), staticRouteWetness * 0.04)) *
        route.valid *
        (1.0 - smoothstep(1.2, 2.4, shoreDistance));
    const float dampWetMask = saturate(max(max(dampHalo, wetCoreMask * 0.35), swashDampUnderlay * 0.92));
    const float materialWetMask =
        saturate(max(wetCoreMask, swashDampUnderlay * 0.62));
    if (g_oceanVisualDebugParams.y > 0.5 && route.valid > 0.5) {
        return float4(RouteCoastDebugColor(shoreDistance), 1.0);
    }
    const SandDetailData sandDetail = SampleSandDetail(worldXZ, shoreNormal, shoreTangent, dampWetMask);
    const float cuspEnvelope =
        smoothstep(-6.0, 36.0, route.shoreDistance) *
        (1.0 - smoothstep(145.0, 310.0, route.shoreDistance));
    const float ripplePhase =
        dot(worldXZ, shoreTangent) * 0.205 +
        ValueNoise(worldXZ * 0.018 + 3.0) * 3.9 +
        route.shoreDistance * 0.018;
    const float cuspPhase =
        dot(worldXZ, shoreNormal) * 0.115 +
        ValueNoise(worldXZ * 0.010 + 19.0) * 4.5;
    const float2 cuspSlope =
        (shoreTangent * (cos(ripplePhase) * 0.020) +
         shoreNormal * (cos(cuspPhase) * 0.026)) *
        cuspEnvelope;
    const float2 detailSlope =
        shoreTangent * sandDetail.slope.x +
        shoreNormal * sandDetail.slope.y +
        cuspSlope;
    normal = normalize(normal + float3(-detailSlope.x, 0.0, -detailSlope.y));

    const float dryBlend =
        saturate(
            smoothstep(3.0, 9.0, zonedShoreDistance) *
            smoothstep(0.16, 1.08, terrainHeight) *
            (1.0 - inlandMask * 0.86));
    const float dampBlend = saturate(max((1.0 - materialWetMask) * (1.0 - dryBlend), dampWetMask * 0.48));
    const float3 drySand = RouteDrySandAlbedo();
    const float3 wetSand = RouteWetSandAlbedo(0.62);
    const float3 dampWetSand = RouteWetSandAlbedo(0.32);
    const float3 dampSand = RouteWetSandAlbedo(0.08);
    const float3 sunBleachedSand = float3(0.965, 0.955, 0.905);
    const float3 duneSand = float3(0.650, 0.620, 0.510);
    const float3 coastalSoil = float3(0.345, 0.330, 0.230);
    const float3 coastalScrub = float3(0.250, 0.365, 0.200);
    float3 albedo = lerp(dampSand, drySand, dryBlend);
    albedo = lerp(albedo, sunBleachedSand, saturate((sandDetail.grain - 0.50) * 0.58 + dryBlend * 0.10) * dryBeachMask);
    albedo = lerp(albedo, float3(0.970, 0.960, 0.920), sandDetail.flecks * 0.075 * dryBeachMask);
    const float inlandNoise =
        ValueNoise(worldXZ * 0.025 + 11.0) * 0.58 +
        ValueNoise(worldXZ * 0.086 - 7.0) * 0.42;
    const float scrubMask =
        smoothstep(0.42, 0.78, inlandNoise) *
        smoothstep(12.0, 30.0, zonedShoreDistance);
    const float3 inlandMaterial =
        lerp(
            duneSand,
            lerp(coastalSoil, coastalScrub, scrubMask),
            smoothstep(12.0, 27.0, zonedShoreDistance));
    albedo = lerp(albedo, inlandMaterial, inlandMask);
    albedo = lerp(albedo, dampWetSand, saturate((dampWetMask - materialWetMask * 0.12) * 0.52));
    albedo = lerp(albedo, wetSand, materialWetMask * 0.68);

    const float3 lightDirection = normalize(g_sunDirectionIntensity.xyz);
    const float3 viewDirection = normalize(g_cameraPosition.xyz - input.worldPosition);
    const float3 cameraToPixel = -viewDirection;
    const float3 halfVector = normalize(lightDirection + viewDirection);
    const float nDotL = saturate(dot(normal, lightDirection));
    const float nDotV = saturate(dot(normal, viewDirection));
    const float nDotH = saturate(dot(normal, halfVector));
    const float sunIntensity = max(g_sunDirectionIntensity.w, 0.0);
    const float dryRoughness =
        saturate(
            lerp(0.82, 0.58, dampBlend) +
            inlandMask * 0.14 +
            (sandDetail.roughnessNoise - 0.5) * 0.16);
    const float dampRoughness = lerp(dryRoughness, 0.56, dampWetMask * 0.32);
    const float roughness = lerp(dampRoughness, 0.20, materialWetMask * 0.72);
    const float3 f0 = lerp(float3(0.028, 0.027, 0.025), float3(0.185, 0.175, 0.155), materialWetMask);
    const float d = GgxDistribution(nDotH, max(roughness, 0.08));
    const float g = GgxGeometrySmith(nDotV, nDotL, max(roughness, 0.08));
    const float3 fresnel = FresnelSchlick(nDotV, f0);
    const float wetGrazingFresnel = pow(saturate(1.0 - nDotV), 5.0);
    const float wetSpecularWeight = materialWetMask * lerp(0.02, 0.35, wetGrazingFresnel);
    const float3 mutedWetSky =
        lerp(AnalyticalSky(reflect(cameraToPixel, normal)), g_ambientColor.rgb, 0.62);
    const float3 sunSpecular =
        min(d * g * fresnel / max(4.0 * nDotV * nDotL, 0.001), float3(5.0, 4.5, 3.8)) *
        nDotL *
        g_sunColorSpecular.rgb *
        sunIntensity *
        lerp(0.10, 2.35, materialWetMask);
    const float3 skyReflection =
        mutedWetSky *
        wetSpecularWeight *
        0.16;
    const float sandOcclusion =
        lerp(0.78, 1.0, smoothstep(0.42, 0.96, normal.y)) *
        lerp(0.90, 1.09, sandDetail.grain);
    const float wetDiffuseDamping = lerp(1.0, 0.58, materialWetMask);
    const float wetSheen =
        wetSpecularWeight *
        (0.20 + 0.45 * nDotL);
    const float3 ambient = g_ambientColor.rgb * albedo * lerp(0.44, 0.60, saturate(dryBlend + inlandMask * 0.35));
    const float3 diffuse = g_sunColorSpecular.rgb * albedo * nDotL * 0.66 * sunIntensity * wetDiffuseDamping * (1.0 - wetSpecularWeight);
    const float3 wetSkySheen = mutedWetSky * wetSheen * 0.055;
    return float4(saturate((ambient + diffuse) * sandOcclusion + sunSpecular + skyReflection + wetSkySheen), 1.0);
}
)";
        shader += R"(

float4 PSMangrove(VSOutput input) : SV_Target
{
    const float3 normal = normalize(input.normal);
    const float3 lightDirection = normalize(g_sunDirectionIntensity.xyz);
    const float nDotL = saturate(dot(normal, lightDirection));
    const float sunIntensity = max(g_sunDirectionIntensity.w, 0.0);
    const float underside = 1.0 - smoothstep(-0.18, 0.40, normal.y);
    const float3 baseColor = saturate(input.color.rgb);
    const float detail =
        lerp(0.82, 1.10, ValueNoise(input.worldPosition.xz * 0.17 + input.worldPosition.y * 0.31)) *
        lerp(0.92, 1.05, ValueNoise(input.worldPosition.xz * 0.043 + 5.0));
    const float3 ambient = g_ambientColor.rgb * baseColor * lerp(0.28, 0.18, underside);
    const float3 diffuse = g_sunColorSpecular.rgb * baseColor * nDotL * 0.72 * sunIntensity;
    return float4(saturate((ambient + diffuse) * detail), 1.0);
}

float3 BloomTap(float2 uv, float2 offset)
{
    const float3 color = g_hdrSceneTexture.Sample(g_wakeSampler, uv + offset).rgb;
    const float threshold = smoothstep(1.45, 6.0, Luminance(color));
    return max(color - 0.95, 0.0) * threshold;
}

float4 PSPostProcess(PostOutput input) : SV_Target
{
    const float2 texel = g_postParams.xy;
    const float3 hdr = ResolveSceneAntiAlias(input.uv, texel);
    float3 bloom = 0.0;
    bloom += BloomTap(input.uv, texel * float2( 1.5,  0.0)) * 0.14;
    bloom += BloomTap(input.uv, texel * float2(-1.5,  0.0)) * 0.14;
    bloom += BloomTap(input.uv, texel * float2( 0.0,  1.5)) * 0.14;
    bloom += BloomTap(input.uv, texel * float2( 0.0, -1.5)) * 0.14;
    bloom += BloomTap(input.uv, texel * float2( 3.0,  3.0)) * 0.06;
    bloom += BloomTap(input.uv, texel * float2(-3.0,  3.0)) * 0.06;
    bloom += BloomTap(input.uv, texel * float2( 3.0, -3.0)) * 0.06;
    bloom += BloomTap(input.uv, texel * float2(-3.0, -3.0)) * 0.06;
    const float3 exposed = (hdr + bloom * 0.24) * 0.86;
    const float3 mapped = AcesFilm(exposed);
    const float dither =
        (Hash21(input.position.xy + g_oceanCenterDomainTimeCount.z * float2(37.0, 19.0)) - 0.5) /
        255.0;
    return float4(pow(saturate(mapped + dither), 1.0 / 2.2), 1.0);
}
)";
        shader += R"(

PostOutput VSMinimap(uint vertexId : SV_VertexID)
{
    static const float2 quadUv[6] = {
        float2(0.0, 0.0),
        float2(1.0, 0.0),
        float2(0.0, 1.0),
        float2(1.0, 0.0),
        float2(1.0, 1.0),
        float2(0.0, 1.0)
    };

    PostOutput output;
    const float2 uv = quadUv[vertexId];
    output.position = float4(lerp(g_minimapRect.xy, g_minimapRect.zw, uv), 0.0, 1.0);
    output.uv = uv;
    return output;
}

float3 MinimapDepthColor(float depth)
{
    const float deepBlend = smoothstep(5.0, 22.0, depth);
    const float shoalBlend = 1.0 - smoothstep(1.2, 6.5, depth);
    float3 color = lerp(float3(0.00, 0.46, 0.62), float3(0.01, 0.08, 0.24), deepBlend);
    color = lerp(color, float3(0.08, 0.78, 0.74), shoalBlend * 0.72);
    return color;
}

float MinimapLine(float2 uv, float edge0, float edge1)
{
    const float2 distToEdge = min(uv, 1.0 - uv);
    const float edgeDistance = min(distToEdge.x, distToEdge.y);
    return 1.0 - smoothstep(edge0, edge1, edgeDistance);
}

float4 PSMinimap(PostOutput input) : SV_Target
{
    const float2 uv = input.uv;
    const float border = MinimapLine(uv, 0.012, 0.026);
    const float innerBorder = MinimapLine(uv, 0.030, 0.040) * (1.0 - border);
    const float worldMapMode = step(0.5, g_minimapParams.w);
    const float2 mapLocal = float2(uv.x - 0.5, uv.y - 0.5);
    const float2 boatWorld = g_minimapBoatOriginForward.xy;
    const float2 routeOrigin = g_minimapRouteOriginInvSize.xy;
    const float2 forward = normalize(g_minimapBoatOriginForward.zw);
    const float2 right = float2(forward.y, -forward.x);
    const float2 mapCenter = lerp(boatWorld, routeOrigin, worldMapMode);
    const float2 headUpOffset = right * mapLocal.x * g_minimapParams.x + forward * mapLocal.y * g_minimapParams.x;
    const float2 northUpOffset = mapLocal * g_minimapParams.x;
    const float2 worldXZ =
        mapCenter +
        lerp(headUpOffset, northUpOffset, worldMapMode);
    const float2 routeUv =
        (worldXZ - routeOrigin) *
        g_minimapRouteOriginInvSize.zw +
        0.5;
    const bool inRoute =
        g_minimapParams.z > 0.5 &&
        all(routeUv >= 0.0) &&
        all(routeUv <= 1.0);

    float3 mapColor = float3(0.015, 0.018, 0.024);
    float alpha = 0.76;
    if (inRoute) {
        const float4 route = g_routeTexture.SampleLevel(g_routeSampler, routeUv, 0.0);
        const float routeDepth = RouteDerivedWaterDepthMeters(route);
        const float routeHeight = RouteTerrainHeightRelativeToSeaMeters(route);
        const float routeDistance = RouteSignedShoreDistanceMeters(route);
        const float land = RouteDryLandMask(route);
        const float hazard = 1.0 - smoothstep(g_minimapParams.y, g_minimapParams.y + 0.85, routeDepth);
        const float shoalLine = 1.0 - smoothstep(4.8, 5.8, routeDepth);
        const float3 waterColor = MinimapDepthColor(routeDepth);
        const float3 reefTint = float3(0.86, 0.76, 0.52);
        const float landDryness = saturate(smoothstep(0.0, 82.0, routeDistance) * 0.74 + routeHeight * 0.26);
        const float3 landColor = lerp(float3(0.78, 0.66, 0.42), float3(0.94, 0.84, 0.58), landDryness);
        mapColor = lerp(waterColor, reefTint, RouteMaterialBlend(route) * 0.28 * (1.0 - land));
        mapColor = lerp(mapColor, float3(1.0, 0.10, 0.02), hazard * (1.0 - land) * 0.72);
        mapColor = lerp(mapColor, float3(0.95, 0.64, 0.16), shoalLine * (1.0 - land) * 0.18);
        mapColor = lerp(mapColor, landColor, land);
        alpha = 0.88;
    }
    alpha = lerp(alpha, max(alpha, 0.95), worldMapMode);

    const float2 grid = abs(frac(routeUv * 8.0) - 0.5);
    const float gridLine = inRoute ? (1.0 - smoothstep(0.012, 0.026, min(grid.x, grid.y))) : 0.0;
    mapColor = lerp(mapColor, float3(0.85, 0.96, 1.0), gridLine * 0.075);

    const float2 markerCenterLocal =
        lerp(float2(0.0, 0.0), (boatWorld - mapCenter) / max(g_minimapParams.x, 1.0), worldMapMode);
    const float2 markerLocal = mapLocal - markerCenterLocal;
    const float2 markerForwardVector = normalize(lerp(float2(0.0, 1.0), forward, worldMapMode));
    const float2 markerRightVector = float2(markerForwardVector.y, -markerForwardVector.x);
    const float markerForward = dot(markerLocal, markerForwardVector);
    const float markerRight = dot(markerLocal, markerRightVector);
    const float markerT = saturate((markerForward + 0.034) / 0.095);
    const float markerScale = lerp(1.0, 0.86, worldMapMode);
    const float markerHalfWidth = lerp(0.030, 0.004, markerT) * markerScale;
    const float marker =
        step(-0.034 * markerScale, markerForward) *
        step(markerForward, 0.061 * markerScale) *
        step(abs(markerRight), markerHalfWidth);
    const float markerOutline =
        step(-0.044 * markerScale, markerForward) *
        step(markerForward, 0.071 * markerScale) *
        step(abs(markerRight), markerHalfWidth + 0.010);
    const float centerDot = 1.0 - smoothstep(0.014 * markerScale, 0.022 * markerScale, length(markerLocal));
    mapColor = lerp(mapColor, float3(0.02, 0.025, 0.03), saturate(markerOutline - marker) * 0.95);
    mapColor = lerp(mapColor, float3(1.0, 1.0, 0.92), saturate(marker + centerDot));

    const float vignette = 1.0 - smoothstep(0.18, 0.88, length(mapLocal));
    mapColor *= 0.78 + vignette * 0.24;
    mapColor = lerp(mapColor, float3(0.01, 0.012, 0.016), innerBorder * 0.34);
    mapColor = lerp(mapColor, float3(0.012, 0.016, 0.020), border);
    alpha = max(alpha, border * 0.96 + innerBorder * 0.84);
    return float4(saturate(mapColor), alpha);
}

float4 PSBoat(VSOutput input) : SV_Target
{
    const float3 normal = normalize(input.normal);
    const float3 textureColor = pow(saturate(g_boatTexture.Sample(g_oceanSampler, input.uv).rgb), 2.2);
    const float3 albedo = saturate(input.color.rgb * textureColor);
    const float3 sunDirection = normalize(g_sunDirectionIntensity.xyz);
    const float3 viewDirection = normalize(g_frameCameraPosition.xyz - input.worldPosition);
    const float3 halfVector = normalize(sunDirection + viewDirection);
    const float ndotl = saturate(dot(normal, sunDirection));
    const float ndoth = saturate(dot(normal, halfVector));
    const float fresnel = pow(saturate(1.0 - abs(normal.y)), 2.0);
    const float translucent = 1.0 - step(0.995, input.color.a);
    const float foamBreakup = smoothstep(
        0.18,
        0.92,
        ValueNoise(input.worldPosition.xz * 1.7) * 0.55 +
        ValueNoise(input.worldPosition.xz * 5.3 + 11.0) * 0.45);
    const float3 direct = g_sunColorSpecular.rgb * ndotl * g_sunDirectionIntensity.w;
    const float3 hullAmbient = max(g_ambientColor.rgb, float3(0.22, 0.20, 0.18));
    const float luma = dot(albedo, float3(0.2126, 0.7152, 0.0722));
    const float varnish = smoothstep(0.10, 0.92, luma);
    const float specular = pow(ndoth, 88.0) * g_sunDirectionIntensity.w * (0.10 + varnish * 0.32);
    const float3 lit = saturate(
        albedo * (hullAmbient + direct * 0.96) +
        g_sunColorSpecular.rgb * specular +
        fresnel * 0.045);
    const float3 foam = saturate(albedo * (hullAmbient + direct * 0.74) * lerp(0.82, 1.18, foamBreakup));
    return float4(lerp(lit, foam, translucent), input.color.a);
}

float3 SprayFresnelSchlick(float cosTheta, float3 f0)
{
    const float f = pow(saturate(1.0 - cosTheta), 5.0);
    return f0 + (1.0 - f0) * f;
}

float SprayGgxDistribution(float nDotH, float roughness)
{
    const float a = max(roughness * roughness, 0.001);
    const float a2 = a * a;
    const float denom = nDotH * nDotH * (a2 - 1.0) + 1.0;
    return a2 / max(3.14159265 * denom * denom, 0.00001);
}

float SprayGgxGeometrySchlick(float nDotV, float roughness)
{
    const float r = roughness + 1.0;
    const float k = (r * r) * 0.125;
    return nDotV / max(nDotV * (1.0 - k) + k, 0.00001);
}

float SprayGgxGeometrySmith(float nDotV, float nDotL, float roughness)
{
    return SprayGgxGeometrySchlick(nDotV, roughness) * SprayGgxGeometrySchlick(nDotL, roughness);
}

float4 PSSpray(VSOutput input) : SV_Target
{
    const float2 centered = input.uv * 2.0 - 1.0;
    const float3 normal = normalize(input.normal);
    const float3 sunDirection = normalize(g_sunDirectionIntensity.xyz);
    const float3 viewDirection = normalize(g_frameCameraPosition.xyz - input.worldPosition);
    const float3 halfVector = normalize(sunDirection + viewDirection);
    const float nDotL = saturate(dot(normal, sunDirection));
    const float nDotV = saturate(dot(normal, viewDirection));
    const float nDotH = saturate(dot(normal, halfVector));
    const float vDotH = saturate(dot(viewDirection, halfVector));
    const float crossFade = 1.0 - smoothstep(0.10, 0.86, abs(centered.x));
    const float lengthFade = 1.0 - smoothstep(0.20, 1.0, abs(centered.y));
    const float sharpStreak = saturate(crossFade * lengthFade);
    const float radialFade = 1.0 - smoothstep(0.55, 1.05, length(centered));
    const float surfaceFoamMask = smoothstep(0.45, 0.82, normal.y);
    const float shapeFade = lerp(sharpStreak, max(sharpStreak, radialFade), surfaceFoamMask);
    const float2 dropletUv =
        input.worldPosition.xz * 10.5 +
        centered * float2(18.0, 5.2) +
        float2(g_oceanCenterDomainTimeCount.z * 2.7, -g_oceanCenterDomainTimeCount.z * 1.9);
    const float dropletNoise =
        ValueNoise(dropletUv) * 0.48 +
        ValueNoise(dropletUv * 2.7 + 17.0) * 0.34 +
        ValueNoise(dropletUv * 6.2 - 9.0) * 0.18;
    const float droplets = smoothstep(0.52, 0.88, dropletNoise);
    const float fineSparkle = smoothstep(0.965, 1.0, ValueNoise(dropletUv * 9.5 + 41.0));
    const float roughness = 0.045;
    const float3 f0 = float3(0.020, 0.020, 0.020);
    const float d = SprayGgxDistribution(nDotH, roughness);
    const float g = SprayGgxGeometrySmith(nDotV, nDotL, roughness);
    const float3 fresnel = SprayFresnelSchlick(vDotH, f0);
    const float3 specular =
        min(
            d * g * fresnel / max(4.0 * nDotV * nDotL, 0.001) *
            nDotL *
            g_sunColorSpecular.rgb *
            g_sunColorSpecular.w *
            g_sunDirectionIntensity.w *
            (0.40 + fineSparkle * 1.80),
            float3(8.0, 7.4, 6.5));
    const float3 baseWater = lerp(float3(0.72, 0.90, 0.96), float3(1.0, 0.98, 0.90), nDotL);
    const float3 lit =
        baseWater *
        saturate(g_ambientColor.rgb * 0.90 + g_sunColorSpecular.rgb * (0.22 + nDotL * 0.95) * g_sunDirectionIntensity.w) +
        specular;
    const float alpha = saturate(input.color.a * shapeFade * (0.10 + droplets * 1.25 + fineSparkle * 0.65));
    return float4(saturate(lit), alpha);
}
)";
        shader += R"(

float4 SampleWake(float2 worldXZ)
{
    const float domain = max(g_wakeCenterDomain.z, 1.0);
    const float2 uv = (worldXZ - g_wakeCenterDomain.xy) / domain + 0.5;
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0) {
        return 0.0;
    }
    return g_wakeTexture.SampleLevel(g_wakeSampler, uv, 0.0);
}

float WakeTurbulence(float4 wake)
{
    return saturate(min(wake.a, 0.49) / 0.49);
}

float WakeHullMask(float4 wake)
{
    return wake.a > 0.5 ? wake.a : 0.0;
}

float2 RouteMapUv(float2 worldXZ)
{
    return (worldXZ - g_routeOriginInvSize.xy) * g_routeOriginInvSize.zw + 0.5;
}

float4 RouteMapData(float2 worldXZ, out bool inRoute)
{
    const float2 uv = RouteMapUv(worldXZ);
    inRoute =
        g_routeParams.z > 0.5 &&
        all(uv >= 0.0) &&
        all(uv <= 1.0);
    if (!inRoute) {
        return float4(-g_routeParams.w, -10000.0, 0.0, 0.0);
    }

    return g_routeTexture.SampleLevel(g_routeSampler, uv, 0.0);
}

float2 RouteSdfNormal(float2 worldXZ)
{
    const float2 uv = RouteMapUv(worldXZ);
    const float sampleMeters = max(max(g_routeParams.x, g_routeParams.y) * 0.001953125, 3.5);
    const float2 uvStep = g_routeOriginInvSize.zw * sampleMeters;
    const float4 east = g_routeTexture.SampleLevel(g_routeSampler, saturate(uv + float2(uvStep.x, 0.0)), 0.0);
    const float4 west = g_routeTexture.SampleLevel(g_routeSampler, saturate(uv - float2(uvStep.x, 0.0)), 0.0);
    const float4 north = g_routeTexture.SampleLevel(g_routeSampler, saturate(uv + float2(0.0, uvStep.y)), 0.0);
    const float4 south = g_routeTexture.SampleLevel(g_routeSampler, saturate(uv - float2(0.0, uvStep.y)), 0.0);
    const float2 gradient = float2(
        RouteSignedShoreDistanceMeters(east) - RouteSignedShoreDistanceMeters(west),
        RouteSignedShoreDistanceMeters(north) - RouteSignedShoreDistanceMeters(south));
    return length(gradient) > 0.001 ? normalize(gradient) : float2(0.0, 1.0);
}

float KeyWestSandbarBlend(float2 worldXZ)
{
    bool inRoute = false;
    const float4 route = RouteMapData(worldXZ, inRoute);
    if (inRoute) {
        const float depth = RouteDerivedWaterDepthMeters(route);
        const float shallowBank = 1.0 - smoothstep(2.0, max(g_routeParams.w * 0.52, 3.0), depth);
        return saturate((shallowBank * 0.78 + RouteFoamWetnessMask(route) * 0.38) * (1.0 - RouteDryLandMask(route)));
    }

    const float sandbarScale = max(g_oceanBottomParams.y, 1.0);
    const float broad = ValueNoise(worldXZ / sandbarScale + float2(2.1, -4.7));
    const float contourNoise = ValueNoise(worldXZ / 180.0 + float2(-8.3, 6.2));
    const float bands = 0.5 + 0.5 * sin(worldXZ.x * 0.026 + worldXZ.y * 0.014 + contourNoise * 3.60);
    const float secondary = ValueNoise(worldXZ / 38.0 + float2(9.0, -1.5));
    return smoothstep(0.44, 0.88, broad * 0.42 + bands * 0.42 + secondary * 0.16);
}

float KeyWestDepthMeters(float2 worldXZ)
{
    bool inRoute = false;
    const float4 route = RouteMapData(worldXZ, inRoute);
    if (inRoute) {
        return max(RouteDerivedWaterDepthMeters(route), 0.03);
    }

    const float shallowDepth = max(g_oceanAppearanceParams.y, 0.05);
    const float deepDepth = max(g_oceanAppearanceParams.z, shallowDepth + 0.05);
    const float sandbar = KeyWestSandbarBlend(worldXZ);
    const float channelNoise = ValueNoise(worldXZ / 72.0 + float2(-5.0, 11.0));
    const float channelCut = smoothstep(0.58, 0.94, (1.0 - sandbar) * 0.72 + channelNoise * 0.28);
    return clamp(deepDepth - sandbar * (deepDepth - shallowDepth) + channelCut * 0.70, shallowDepth, deepDepth + 0.30);
}

float KeyWestSeagrassBlend(float2 worldXZ)
{
    bool inRoute = false;
    const float4 route = RouteMapData(worldXZ, inRoute);
    if (inRoute) {
        return 0.0;
    }

    const float depth = KeyWestDepthMeters(worldXZ);
    const float shallowDepth = max(g_oceanAppearanceParams.y, 0.05);
    const float deepDepth = max(g_oceanAppearanceParams.z, shallowDepth + 0.05);
    const float depthSupport =
        smoothstep(shallowDepth + 0.35, shallowDepth + 1.25, depth) *
        (1.0 - smoothstep(deepDepth - 0.65, deepDepth + 0.25, depth));
    const float grassScale = max(g_oceanBottomParams.z, 1.0);
    const float coverage = saturate(g_oceanBottomParams.x);
    const float broad = ValueNoise(worldXZ / grassScale + float2(13.0, -7.0));
    const float broken = ValueNoise(worldXZ / 15.5 + float2(-3.0, 21.0));
    const float strands =
        0.5 + 0.5 * sin(
            worldXZ.x * 0.17 -
            worldXZ.y * 0.055 +
            ValueNoise(worldXZ / 31.0) * 2.8);
    const float patch = broad * 0.58 + broken * 0.26 + strands * 0.16;
    const float threshold = lerp(0.74, 0.50, coverage);
    return saturate(smoothstep(threshold - 0.08, threshold + 0.10, patch) * depthSupport);
}

VSOutput VSSeabed(VSInput input)
{
    const float2 worldXZ = g_oceanCenterDomainTimeCount.xy + input.position.xz;
    bool inRoute = false;
    const float4 route = RouteMapData(worldXZ, inRoute);
    const float terrainHeight = inRoute
        ? -max(RouteDerivedWaterDepthMeters(route), 0.70)
        : -KeyWestDepthMeters(worldXZ);
    const float keyWestAppearance = step(0.5, g_oceanAppearanceParams.x);
    const float routeTerrainSeparation = 0.0;
    const float seabedY = g_oceanProfile.x + terrainHeight - routeTerrainSeparation;
    const float3 world = float3(worldXZ.x, seabedY, worldXZ.y);

    VSOutput output;
    output.position = mul(float4(world, 1.0), g_worldToClip);
    output.normal = float3(0.0, 1.0, 0.0);
    output.color = float4(1.0, 1.0, 1.0, keyWestAppearance);
    output.worldPosition = world;
    output.uv = input.uv;
    output.foam = 0.0;
    output.waveSlope = 0.0;
    output.crestCue = 0.0;
    output.troughCue = 0.0;
    output.breakerCue = 0.0;
    output.aeration = 0.0;
    output.surfDomain = 0.0;
    return output;
}

float LayeredCaustics(float2 worldXZ, float time, float depth)
{
    float2 uv1 = worldXZ * 0.42 + time * float2(0.03, 0.05);
    float2 uv2 = worldXZ * 0.78 + time * float2(-0.04, 0.03);
    float2 uv3 = worldXZ * 1.15 + time * float2(0.02, -0.06);

    uv2 += sin(uv1.yx + time * 1.2) * 0.85;
    uv3 += cos(uv2.xy - time * 0.8) * 0.62;

    const float c1 = 1.0 - abs(sin(uv1.x + uv1.y));
    const float c2 = 1.0 - abs(cos(uv2.x - uv2.y));
    const float c3 = 1.0 - abs(sin(uv3.x * 0.6 + uv3.y * 1.4));
    const float depthScale = lerp(1.0, 0.92, saturate(depth / 6.0));
    return pow(saturate(c1 * c2 + c2 * c3 * 0.65), 2.4) * 1.25 * depthScale;
}

float4 PSSeabed(VSOutput input) : SV_Target
{
    clip(input.color.a - 0.001);
    const float keyWestAppearance = input.color.a;
    const float2 worldXZ = input.worldPosition.xz;
    bool inRoute = false;
    const float4 route = RouteMapData(worldXZ, inRoute);
    const float depth = inRoute ? max(RouteDerivedWaterDepthMeters(route), 0.03) : KeyWestDepthMeters(worldXZ);
    const float bottomNoise =
        ValueNoise(worldXZ * 0.18) * 0.080 +
        ValueNoise(worldXZ * 0.72 + 13.0) * 0.040;
    if (inRoute) {
        const float signedShoreDistance = RouteSignedShoreDistanceMeters(route);
        if (g_oceanVisualDebugParams.y > 0.5) {
            return float4(RouteCoastDebugColor(signedShoreDistance), 1.0);
        }
        float3 routeFloor = RouteSdfSeabedColor(signedShoreDistance);
        routeFloor *= 0.96 + bottomNoise * 0.16;
        return float4(saturate(routeFloor), 1.0);
    }
    const float landMask = inRoute ? RouteDryLandMask(route) : 0.0;
    const float shoreSand = inRoute ? saturate(RouteFoamWetnessMask(route)) * (1.0 - landMask) : 0.0;
    const float grass = 0.0;
    const float shallowFactor = 1.0 - smoothstep(0.5, 5.0, depth);
    const float materialSand = 1.0 - grass;
    const float sandWeight = saturate(shallowFactor * shoreSand * materialSand);
    const float bottomVisibility =
        exp(-depth * 0.28) *
        (1.0 - smoothstep(4.0, 6.0, depth)) *
        (0.35 + sandWeight * 0.65);
    const float caustics =
        LayeredCaustics(worldXZ, g_oceanCenterDomainTimeCount.z, depth) *
        bottomVisibility *
        sandWeight;
    const float3 deepFloor = g_keyWestDeepColor.rgb * 0.28;
    const float3 sand = float3(0.68, 0.65, 0.55);
    const float3 grassColor = g_keyWestGrassColor.rgb * 0.70;
    float3 bottom = lerp(deepFloor, sand, sandWeight);
    bottom = lerp(bottom, grassColor, grass);
    bottom *= 0.88 + bottomNoise + sandWeight * 0.08;
    bottom += float3(1.0, 0.92, 0.66) * caustics * 0.18;
    return float4(lerp(deepFloor, saturate(bottom), keyWestAppearance), 1.0);
}
)";
        shader += R"(

float3 KeyWestBaseColor(float2 worldXZ, float heightAboveMean, float totalSlope)
{
    const float depth = KeyWestDepthMeters(worldXZ);
    const float shallowDepth = max(g_oceanAppearanceParams.y, 0.05);
    const float deepDepth = max(g_oceanAppearanceParams.z, shallowDepth + 0.05);
    const float clarity = max(g_oceanAppearanceParams.w, 0.25);
    const float depthBlend = smoothstep(shallowDepth, deepDepth, depth);
    const float grass = KeyWestSeagrassBlend(worldXZ);
    const float bottomVisibility = exp(-depth / clarity);
    const float sandbar = KeyWestSandbarBlend(worldXZ);

    const float3 absorption = exp(-float3(0.22, 0.070, 0.028) * depth);
    const float3 bottom = lerp(g_keyWestSandColor.rgb, g_keyWestGrassColor.rgb * 0.74, grass);
    const float3 waterColumn = lerp(g_keyWestShallowColor.rgb, g_keyWestDeepColor.rgb, depthBlend * 0.90);
    const float bottomBlend =
        bottomVisibility *
        (0.30 + sandbar * 0.22) *
        (1.0 - smoothstep(deepDepth - 0.90, deepDepth + 0.20, depth));
    float3 color =
        waterColumn * (1.0 - bottomBlend * 0.42) +
        bottom * absorption * bottomBlend;
    color = lerp(color, g_keyWestDeepColor.rgb * 0.72, saturate(depthBlend * 0.18));
    color = lerp(
        color,
        g_keyWestShallowColor.rgb * 1.08,
        saturate(max(heightAboveMean, 0.0) * 0.08 + totalSlope * 0.09));
    return saturate(color);
}

float3 RouteMapBaseColor(float4 routeData, float heightAboveMean, float totalSlope)
{
    const float depth = max(RouteDerivedWaterDepthMeters(routeData), 0.03);
    const float signedShoreDistance = RouteSignedShoreDistanceMeters(routeData);

    float3 waterColor = float3(0.120, 0.720, 0.790);
    waterColor = lerp(waterColor, float3(0.045, 0.560, 0.660), smoothstep(0.18, 1.80, depth));
    waterColor = lerp(waterColor, float3(0.015, 0.315, 0.500), smoothstep(2.00, 6.50, depth));
    waterColor = lerp(waterColor, float3(0.006, 0.085, 0.235), smoothstep(7.00, 16.00, depth));

    const float3 routeFloorTint = RouteSdfSeabedColor(signedShoreDistance);
    const float bottomHint =
        RouteUnderwaterShelfMask(signedShoreDistance) *
        (1.0 - smoothstep(0.05, 2.35, depth)) *
        0.12;
    float3 color = lerp(waterColor, routeFloorTint, bottomHint);

    color = lerp(color, waterColor * 1.05, saturate(max(heightAboveMean, 0.0) * 0.04 + totalSlope * 0.05));
    return saturate(color);
}

float3 OpenOceanBaseColor(
    float heightAboveMean,
    float totalSlope,
    float crestCue,
    float troughCue,
    float heightBand,
    float slopeBand)
{
    const float depthCue = saturate(
        0.50 -
        heightBand * 0.42 +
        troughCue * 0.66 -
        slopeBand * 0.10 +
        (1.0 - saturate(totalSlope * 1.15)) * 0.12);
    const float opticalDepth = lerp(10.0, 52.0, depthCue);
    const float3 absorption = exp(-float3(0.105, 0.047, 0.018) * opticalDepth);

    float3 color =
        g_keyWestDeepColor.rgb +
        g_keyWestShallowColor.rgb * absorption * float3(0.34, 0.66, 0.96);
    color = lerp(color, g_keyWestDeepColor.rgb * 0.48, saturate(troughCue * 0.62));
    color = lerp(
        color,
        g_keyWestShallowColor.rgb * 0.98,
        saturate(crestCue * 0.40 + slopeBand * 0.20 + max(heightAboveMean, 0.0) * 0.065));
    return saturate(color);
}

float3 BeerLambertCoastalWater(
    float3 currentWater,
    float3 bottomAlbedo,
    float viewPathMeters,
    float verticalDepthMeters,
    float foamDensity,
    float bottomVisibilityScale,
    float nDotL,
    float keyWestAppearance,
    float routeInfluence)
{
    const float clarity = max(g_oceanAppearanceParams.w, 2.2);
    const float pathDepth = clamp(viewPathMeters, 0.0, 34.0);
    const float verticalDepth = clamp(verticalDepthMeters, 0.02, 24.0);
    const float routePath = max(verticalDepth * 1.75, pathDepth * 0.18);
    const float opticalPath = clamp(lerp(pathDepth * 0.72, routePath, routeInfluence), 0.02, 32.0);
    const float depthCue = clamp(lerp(pathDepth * 0.58, verticalDepth, routeInfluence * 0.72), 0.02, 24.0);
    const float clarityScale = saturate((clarity - 2.0) / 12.0);
    const float3 absorptionCoeff = lerp(
        float3(0.58, 0.205, 0.070),
        float3(0.32, 0.115, 0.042),
        clarityScale);
    const float3 transmittance = exp(-absorptionCoeff * opticalPath);
    const float shallowToMid = smoothstep(0.45, 5.5, depthCue);
    const float midToDeep = smoothstep(4.5, 18.0, depthCue);
    const float3 shallowScatter = float3(0.220, 0.820, 0.820);
    const float3 midScatter = float3(0.045, 0.460, 0.550);
    const float3 deepScatter = float3(0.006, 0.130, 0.245);
    const float3 scatterColor = lerp(lerp(shallowScatter, midScatter, shallowToMid), deepScatter, midToDeep);
    const float bottomVisibility =
        exp(-opticalPath / max(clarity * 0.82, 1.5)) *
        (1.0 - smoothstep(8.0, 18.0, depthCue)) *
        lerp(1.0, 0.12, routeInfluence) *
        saturate(bottomVisibilityScale);
    const float3 attenuatedBottom = bottomAlbedo * transmittance * bottomVisibility;
    const float3 volumeScatter =
        scatterColor *
        (1.0 - transmittance) *
        (0.58 + 0.42 * saturate(nDotL));
    const float3 opticalColor = saturate(attenuatedBottom + volumeScatter);
    const float foamShield = 1.0 - saturate(foamDensity * 0.72);
    const float opticalWeight =
        smoothstep(0.08, 1.40, opticalPath) *
        lerp(0.58, 0.82, keyWestAppearance) *
        foamShield;
    return lerp(currentWater, opticalColor, saturate(opticalWeight));
}

float3 ScreenSpaceRefractedScene(
    float2 pixelPosition,
    float3 normal,
    float opticalDepthMeters,
    float foamDensity,
    float fresnelReflectance,
    float routeDepthSoftness,
    float routeInfluence)
{
    const float2 screenUv = pixelPosition * g_postParams.xy;
    const float shallowVisibility =
        (1.0 - smoothstep(1.25, 12.0, opticalDepthMeters)) *
        (1.0 - saturate(foamDensity * 0.72)) *
        (1.0 - saturate(fresnelReflectance * 2.8));
    const float routeSheetVisibility = lerp(1.0, saturate(routeDepthSoftness * 1.18), routeInfluence);
    const float distortionScale =
        (0.0011 + shallowVisibility * 0.0042) *
        routeSheetVisibility *
        (1.0 - saturate(foamDensity * 0.40));
    const float2 refractedUv = clamp(
        screenUv + normal.xz * distortionScale,
        g_postParams.xy * 2.0,
        1.0 - g_postParams.xy * 2.0);
    return ResolveSceneAntiAlias(refractedUv, g_postParams.xy);
}

float2 OpenOceanWindDirection()
{
    const float2 direction = g_waveDirAmp[0].xy;
    const float lengthSq = dot(direction, direction);
    return lengthSq > 1.0e-4 ? direction * rsqrt(lengthSq) : normalize(float2(0.42, 1.0));
}

float2 OpenOceanRippleSlope(float2 worldXZ, float time)
{
    const float2 wind = OpenOceanWindDirection();
    const float2 crossWind = float2(-wind.y, wind.x);
    const float2 dirA = normalize(wind * 0.82 + crossWind * 0.57);
    const float2 dirB = normalize(wind * 0.64 - crossWind * 0.77);
    const float broadNoise = ValueNoise(worldXZ * 0.115 + time * 0.035);
    const float fineNoise = ValueNoise(worldXZ * 0.34 - time * 0.070 + 9.0);
    const float gust = ValueNoise(worldXZ * 0.045 - time * 0.045);

    float2 slope = 0.0;
    slope += wind * (cos(dot(worldXZ, wind) * 1.20 - time * 2.35 + broadNoise * 1.8) * 0.090);
    slope += dirA * (cos(dot(worldXZ, dirA) * 2.55 - time * 3.95 + fineNoise * 1.2) * 0.060);
    slope += dirB * (cos(dot(worldXZ, dirB) * 5.20 - time * 6.75 + broadNoise * 2.0) * 0.030);
    return slope * lerp(0.78, 1.32, broadNoise) * lerp(0.88, 1.30, gust);
}

float SquallWeatherMask(float2 worldXZ, float time)
{
    const float2 wind = OpenOceanWindDirection();
    const float2 crossWind = float2(-wind.y, wind.x);
    const float along = dot(worldXZ, wind);
    const float across = dot(worldXZ, crossWind);
    const float wide =
        ValueNoise(float2(along * 0.0036 - time * 0.030, across * 0.0068 + time * 0.010));
    const float broken =
        ValueNoise(float2(along * 0.0100 - time * 0.085, across * 0.0180 + 19.0));
    const float front =
        0.5 + 0.5 * sin(along * 0.012 - time * 0.62 + broken * 4.2);
    const float band =
        0.5 + 0.5 * sin(across * 0.020 + along * 0.003 - time * 0.075 + wide * 2.6);
    const float cell = wide * 0.52 + broken * 0.24 + front * 0.14 + band * 0.10;
    return smoothstep(0.34, 0.72, cell);
}

float2 SquallWindStreakSlope(float2 worldXZ, float time)
{
    const float2 wind = OpenOceanWindDirection();
    const float2 crossWind = float2(-wind.y, wind.x);
    const float along = dot(worldXZ, wind);
    const float across = dot(worldXZ, crossWind);
    const float rowPhase = sin(along * 0.021 + across * 0.037) * 2.6;
    const float longRows =
        sin(across * 1.85 + rowPhase + time * 0.34);
    const float fineRows =
        sin(across * 5.60 - along * 0.065 + time * 1.25 + rowPhase * 1.7);
    return
        crossWind * (longRows * 0.026 + fineRows * 0.010) +
        wind * (sin(along * 0.80 - time * 2.10 + rowPhase) * 0.010);
}

float SquallFoamStreakMask(float2 worldXZ, float time)
{
    const float2 wind = OpenOceanWindDirection();
    const float2 crossWind = float2(-wind.y, wind.x);
    const float along = dot(worldXZ, wind);
    const float across = dot(worldXZ, crossWind);
    const float rowPhase = sin(along * 0.023 + across * 0.041) * 3.4;
    const float rows =
        0.5 + 0.5 * sin(across * 1.18 + rowPhase);
    const float torn =
        0.5 + 0.5 * sin(along * 0.048 - time * 0.36 + across * 0.19 + rowPhase * 0.7);
    return smoothstep(0.64, 0.94, rows * 0.58 + torn * 0.42);
}

float2 SampleNormalMapSlope(float2 uv)
{
    const float3 mapNormal = normalize(g_oceanNormalTexture.Sample(g_oceanSampler, uv).xyz * 2.0 - 1.0);
    return -mapNormal.xz / max(mapNormal.y, 0.16);
}

float2 CapillaryNormalSlope(float2 worldXZ, float time)
{
    const float2 wind = OpenOceanWindDirection();
    const float2 crossWind = float2(-wind.y, wind.x);
    const float2 dirA = normalize(wind * 0.94 + crossWind * 0.34);
    const float2 dirB = normalize(-wind * 0.72 + crossWind * 0.69);
    const float2 uvA =
        float2(dot(worldXZ, dirA), dot(worldXZ, float2(-dirA.y, dirA.x))) * 0.018 +
        float2(0.020, 0.006) * time;
    const float2 uvB =
        float2(dot(worldXZ, dirB), dot(worldXZ, float2(-dirB.y, dirB.x))) * 0.046 +
        float2(-0.034, 0.016) * time;
    const float2 uvC =
        worldXZ * 0.155 +
        float2(time * 0.050, -time * 0.041);
    const float2 uvD =
        worldXZ * 0.360 +
        float2(-time * 0.120, time * 0.085);
    return
        SampleNormalMapSlope(uvA) * 0.038 +
        SampleNormalMapSlope(uvB) * 0.018 +
        SampleNormalMapSlope(uvC) * 0.006 +
        SampleNormalMapSlope(uvD) * 0.0015;
}

)";
        shader += R"(

float2 ShallowMicroRippleSlope(float2 worldXZ, float time, float shallowStrength)
{
    const float2 wind = OpenOceanWindDirection();
    const float2 crossWind = float2(-wind.y, wind.x);
    const float2 dirA = normalize(wind * 0.78 + crossWind * 0.63);
    const float2 dirB = normalize(-wind * 0.38 + crossWind * 0.92);
    const float2 dirC = normalize(wind * 0.18 - crossWind * 0.98);
    const float phaseA =
        dot(worldXZ, dirA) * 9.8 +
        ValueNoise(worldXZ * 0.46 + float2(time * 0.34, -time * 0.21)) * 3.2 -
        time * 7.6;
    const float phaseB =
        dot(worldXZ, dirB) * 17.5 +
        ValueNoise(worldXZ * 0.92 - float2(time * 0.41, time * 0.29)) * 2.1 +
        time * 11.4;
    const float phaseC =
        dot(worldXZ, dirC) * 31.0 +
        ValueNoise(worldXZ * 1.70 + 23.0) * 1.7 -
        time * 16.0;
    const float packet =
        0.58 +
        0.42 * ValueNoise(float2(dot(worldXZ, wind) * 0.12 - time * 0.20, dot(worldXZ, crossWind) * 0.19));
    const float2 slope =
        dirA * cos(phaseA) * 0.026 +
        dirB * cos(phaseB) * 0.014 +
        dirC * cos(phaseC) * 0.007;
    return slope * packet * shallowStrength;
}

float3 FresnelSchlick(float cosTheta, float3 f0)
{
    const float f = pow(saturate(1.0 - cosTheta), 5.0);
    return f0 + (1.0 - f0) * f;
}

float3 AnalyticalSky(float3 direction)
{
    const float horizon = saturate(direction.y * 0.55 + 0.45);
    const float zenithBlend = smoothstep(0.02, 0.92, horizon);
    const float sunForward = pow(saturate(dot(normalize(direction), normalize(g_sunDirectionIntensity.xyz))), 24.0);
    return saturate(
        lerp(g_skyHorizonColor.rgb, g_skyZenithColor.rgb, zenithBlend) +
        g_sunColorSpecular.rgb * sunForward * g_sunColorSpecular.w * 0.045);
}

float GgxDistribution(float nDotH, float roughness)
{
    const float a = max(roughness * roughness, 0.001);
    const float a2 = a * a;
    const float denom = nDotH * nDotH * (a2 - 1.0) + 1.0;
    return a2 / max(3.14159265 * denom * denom, 0.00001);
}

float GgxGeometrySchlick(float nDotV, float roughness)
{
    const float r = roughness + 1.0;
    const float k = (r * r) * 0.125;
    return nDotV / max(nDotV * (1.0 - k) + k, 0.00001);
}

float GgxGeometrySmith(float nDotV, float nDotL, float roughness)
{
    return GgxGeometrySchlick(nDotV, roughness) * GgxGeometrySchlick(nDotL, roughness);
}

float FoamBreakupMask(float2 worldXZ, float time, float rawFoam)
{
    const float coarse = ValueNoise(worldXZ * 0.82 + float2(time * 0.06, -time * 0.03));
    const float mid = ValueNoise(worldXZ * 2.35 + float2(-time * 0.19, time * 0.11) + 17.0);
    const float fine = ValueNoise(worldXZ * 7.40 + float2(time * 0.43, -time * 0.31) + 41.0);
    const float2 cellUv = worldXZ * 1.35 + float2(time * 0.10, -time * 0.07);
    const float2 cell = floor(cellUv);
    const float2 local = frac(cellUv);
    float nearest = 8.0;
    [unroll]
    for (int y = -1; y <= 1; ++y) {
        [unroll]
        for (int x = -1; x <= 1; ++x) {
            const float2 offset = float2((float)x, (float)y);
            const float jitter = Hash21(cell + offset);
            const float2 feature =
                offset +
                float2(
                    frac(jitter * 17.13),
                    frac(jitter * 31.71)) -
                local;
            nearest = min(nearest, dot(feature, feature));
        }
    }
    const float bubble = smoothstep(0.020, 0.22, nearest);
    const float cells = smoothstep(0.38, 0.92, coarse * 0.40 + mid * 0.30 + fine * 0.16 + bubble * 0.14);
    const float threshold = lerp(0.56, 0.18, saturate(rawFoam));
    return smoothstep(threshold - 0.14, threshold + 0.18, rawFoam * (0.52 + cells * 1.18));
}

)";
        shader += R"(

VSOutput VSOcean(VSInput input)
{
    const float2 center = g_oceanCenterDomainTimeCount.xy;
    const float time = g_oceanCenterDomainTimeCount.z;
    const int componentCount = min((int)g_oceanCenterDomainTimeCount.w, 48);

    const float2 baseWorldXZ = center + input.position.xz;
    const float surfKeyWestAppearance = step(0.5, g_oceanAppearanceParams.x);
    bool inRouteForSurf = false;
    const float4 routeForSurf = RouteMapData(baseWorldXZ, inRouteForSurf);
    const float routeSurfInfluence = (inRouteForSurf ? 1.0 : 0.0) * surfKeyWestAppearance;
    const float routeSurfDepth = max(RouteDerivedWaterDepthMeters(routeForSurf), 0.10);
    const float routeSurfSdf = RouteSignedShoreDistanceMeters(routeForSurf);
    const float2 routeSurfNormal = routeSurfInfluence > 0.5 ? RouteSdfNormal(baseWorldXZ) : float2(0.0, 1.0);
    const float routeSurfBand =
        routeSurfInfluence *
        smoothstep(-32.0, -4.0, routeSurfSdf) *
        (1.0 - smoothstep(0.50, 7.00, routeSurfSdf));
    // FEATURE: Coastline/StationarySurfDomain
    // The boat/camera-centered open-ocean grid must not own shoreline shoaling.
    // Any depth-modulated surf geometry on this moving grid produces apparent
    // wave speed changes when the boat moves. The stationary surf-domain pass
    // owns broad breaker geometry and aeration.
    const float routeShoal = 0.0;
    const float surfWaveScale = max(g_oceanProfile.z, 0.25);
    float2 horizontalDisplacement = 0.0;
    float heightDelta = 0.0;
    float dhdx = 0.0;
    float dhdz = 0.0;
    float dDxDx = 0.0;
    float dDxDz = 0.0;
    float dDzDx = 0.0;
    float dDzDz = 0.0;

    [loop]
    for (int i = 0; i < 48; ++i) {
        if (i >= componentCount) {
            break;
        }

        const float2 direction = normalize(g_waveDirAmp[i].xy);
        const float shoreFacing = smoothstep(0.05, 0.72, dot(direction, routeSurfNormal));
        const float componentShoal = routeShoal * shoreFacing;
        const float ampGain = lerp(1.0, 1.55, componentShoal);
        const float steepnessGain = lerp(1.0, 2.15, componentShoal);
        const float amplitude = g_waveDirAmp[i].z * ampGain;
        const float wavelength = max(g_waveDirAmp[i].w, 0.01);
        const float phase = g_wavePhaseOmegaSteepCrest[i].x;
        const float omega = g_wavePhaseOmegaSteepCrest[i].y;
        const float steepness = g_wavePhaseOmegaSteepCrest[i].z;
        const float crestSharpness = g_wavePhaseOmegaSteepCrest[i].w;
        const float k = 6.28318530718 / wavelength;
        const float theta = k * dot(direction, baseWorldXZ) - omega * time + phase;
        const float s = sin(theta);
        const float c = cos(theta);
        const float sin2 = sin(theta * 2.0);
        const float cos2 = cos(theta * 2.0);
        const float sin3 = sin(theta * 3.0);
        const float cos3 = cos(theta * 3.0);
        const float shape = min(0.5 * crestSharpness * k * amplitude * amplitude, amplitude * 0.42);
        const float shape3 = min(
            0.16 * crestSharpness * crestSharpness * k * k * amplitude * amplitude * amplitude,
            amplitude * 0.16);

        const float positiveCrest = saturate(s);
        const float crestBlade = positiveCrest * positiveCrest * positiveCrest;
        const float crestNeedle = crestBlade * positiveCrest;
        const float choppiness = saturate(steepness * steepnessGain * (2.05 + crestSharpness * 1.90));
        const float crestPull = lerp(1.05, 1.85, crestBlade);
        const float chopAmplitude = min(amplitude * choppiness * crestPull, wavelength * 0.20);
        horizontalDisplacement += direction * (chopAmplitude * c);
        const float componentBreakerRatio =
            (amplitude * (1.45 + crestSharpness * 0.35 + steepness * 0.25)) /
            max(routeSurfDepth, 0.22);
        const float componentBreakCue =
            componentShoal *
            smoothstep(0.50, 0.75, componentBreakerRatio) *
            crestNeedle;
        const float crestPitch =
            min(1.15, amplitude * 0.85 + 0.18) *
            componentBreakCue;
        horizontalDisplacement += routeSurfNormal * crestPitch;
        const float jacobianTerm = -chopAmplitude * k * s;
        dDxDx += jacobianTerm * direction.x * direction.x;
        dDxDz += jacobianTerm * direction.x * direction.y;
        dDzDx += jacobianTerm * direction.y * direction.x;
        dDzDz += jacobianTerm * direction.y * direction.y;

        const float crestLift =
            min(amplitude * (0.22 + crestSharpness * 0.44 + steepness * 0.48), amplitude * 0.85) *
            crestNeedle;
        heightDelta += amplitude * s - shape * cos2 - shape3 * sin3 + crestLift;
        const float slope =
            amplitude * steepness * k * c +
            2.0 * shape * steepness * k * sin2 -
            3.0 * shape3 * steepness * k * cos3 +
            min(amplitude * (0.22 + crestSharpness * 0.44 + steepness * 0.48), amplitude * 0.85) *
                4.0 * positiveCrest * positiveCrest * positiveCrest *
                k * c;
        dhdx += slope * direction.x;
        dhdz += slope * direction.y;
    }

    // The camera-centered ocean grid cannot carry broad shoreline breaker
    // geometry without boat-speed/LOD artifacts. Keep this surf-train
    // diagnostic disabled until it is moved to a stationary shore ribbon mesh
    // or a stable spectral/tessellated surf surface.
    const float surfTrainRuntimeMask = 0.0;
    const float surfTrainBreakCue = 0.0;
    const float surfTrainAerationCue = 0.0;

    const float4 wake = SampleWake(baseWorldXZ);
    const float wakeNormalStep = 0.65;
    const float wakeDhdx =
        (SampleWake(baseWorldXZ + float2(wakeNormalStep, 0.0)).r -
         SampleWake(baseWorldXZ - float2(wakeNormalStep, 0.0)).r) /
        (wakeNormalStep * 2.0);
    const float wakeDhdz =
        (SampleWake(baseWorldXZ + float2(0.0, wakeNormalStep)).r -
         SampleWake(baseWorldXZ - float2(0.0, wakeNormalStep)).r) /
        (wakeNormalStep * 2.0);
    const float flatten = saturate(wake.b);
    const float ambientScale = 1.0 - flatten * 0.96;
    const float2 worldXZ = baseWorldXZ + horizontalDisplacement * ambientScale;
    const float height = g_oceanProfile.x + heightDelta * ambientScale + wake.r;
    const float totalDhdx = dhdx * ambientScale + wakeDhdx;
    const float totalDhdz = dhdz * ambientScale + wakeDhdz;
    const float totalSlope = length(float2(totalDhdx, totalDhdz));
    const float rawJacobian =
        (1.0 + dDxDx * ambientScale) * (1.0 + dDzDz * ambientScale) -
        (dDxDz * ambientScale) * (dDzDx * ambientScale);
    const float jacobianBreak = saturate(1.0 - smoothstep(0.22, 0.76, rawJacobian));
    const float breakerCue =
        jacobianBreak *
        smoothstep(0.055, 0.30, totalSlope) *
        smoothstep(g_oceanWhitecap.z * 0.20, max(g_oceanWhitecap.w * 0.62, g_oceanWhitecap.z + 0.001), max(heightDelta, 0.0));
    const float3 normal = normalize(float3(
        -totalDhdx,
        1.0,
        -totalDhdz));

    const float slopeCue = smoothstep(g_oceanWhitecap.x, max(g_oceanWhitecap.y, g_oceanWhitecap.x + 0.001), totalSlope);
    const float heightCue = smoothstep(g_oceanWhitecap.z, max(g_oceanWhitecap.w, g_oceanWhitecap.z + 0.001), abs(heightDelta));
    const float wakeFoam = saturate(wake.g + WakeTurbulence(wake) * 0.42);
    const float keyWestAppearance = step(0.5, g_oceanAppearanceParams.x);
    const float combinedBreakerCue = saturate(max(breakerCue, surfTrainBreakCue));
    const float whitecap = saturate(max(
        max(slopeCue * heightCue, combinedBreakerCue) * lerp(1.0, 0.82, keyWestAppearance),
        wakeFoam));

    const float waveScale = surfWaveScale;
    const float heightAboveMean = height - g_oceanProfile.x;
    const float heightBand = saturate(heightAboveMean / waveScale * 0.62 + 0.50);
    const float slopeBand = smoothstep(0.05, 0.58, totalSlope);
    const float crestCue = smoothstep(0.02, waveScale * 0.24, heightAboveMean) *
        smoothstep(0.06, 0.38, totalSlope);
    const float troughCue = smoothstep(0.02, waveScale * 0.40, -heightAboveMean) *
        (0.42 + 0.58 * slopeBand);
    const float surfAeration = surfTrainAerationCue;
    const float3 world = float3(worldXZ.x, height, worldXZ.y);
    const float3 openBaseColor =
        OpenOceanBaseColor(heightAboveMean, totalSlope, crestCue, troughCue, heightBand, slopeBand);
    const float3 keyWestBaseColor = KeyWestBaseColor(worldXZ, heightAboveMean, totalSlope);
    const float3 baseColor = lerp(openBaseColor, keyWestBaseColor, keyWestAppearance);

    VSOutput output;
    output.position = mul(float4(world, 1.0), g_worldToClip);
    output.normal = normal;
    output.color = float4(baseColor, 1.0);
    output.worldPosition = world;
    output.uv = input.uv;
    output.foam = whitecap;
    output.waveSlope = totalSlope;
    output.crestCue = crestCue;
    output.troughCue = troughCue;
    output.breakerCue = combinedBreakerCue;
    output.aeration = surfAeration;
    output.surfDomain = 0.0;
    return output;
}
)";
        shader += R"(

// FEATURE: Coastline/StationarySurfDomain
// ENTRY: VSSurfDomain
// DATA: absolute world-space surf ribbon, route SDF/depth, global time.
float4 OceanWaveHeightSlope(float2 worldXZ, float viewDistance);

VSOutput VSSurfDomain(VSInput input)
{
    const float time = g_oceanCenterDomainTimeCount.z;
    const float2 baseWorldXZ = input.position.xz;
    const float surfKeyWestAppearance = step(0.5, g_oceanAppearanceParams.x);

    bool inRoute = false;
    const float4 route = RouteMapData(baseWorldXZ, inRoute);
    const float routeInfluence = (inRoute ? 1.0 : 0.0) * surfKeyWestAppearance;
    const float depth = max(RouteDerivedWaterDepthMeters(route), 0.05);
    const float shoreDistance = RouteSignedShoreDistanceMeters(route);
    const float2 shoreNormal = routeInfluence > 0.5 ? RouteSdfNormal(baseWorldXZ) : float2(0.0, 1.0);

    const float surfDepthMask =
        smoothstep(kSurfDomainDepthEnter, kSurfDomainDepthFull, depth) *
        (1.0 - smoothstep(kSurfDomainDepthFadeStart, kSurfDomainDepthFadeEnd, depth));
    const float surfSdfMask =
        smoothstep(kSurfDomainSdfOffshoreEnter, kSurfDomainSdfOffshoreFull, shoreDistance) *
        (1.0 - smoothstep(kSurfDomainSdfLandFadeStart, kSurfDomainSdfLandFadeEnd, shoreDistance));
    const float surfMask = routeInfluence * surfDepthMask * surfSdfMask;
    const float waveScale = max(g_oceanProfile.z, 0.25);

    // BuildSurfDomainMesh bakes the finite-depth solution into otherwise unused
    // vertex channels: normal.xz=Snell-refracted direction, normal.y=k,
    // color=wave height/breaking/whitewater/setup, uv.x=integrated phase.
    const float2 waveDirection = length(input.normal.xz) > 0.001
        ? normalize(input.normal.xz)
        : shoreNormal;
    const float localK = max(input.normal.y, 0.001);
    const float waveHeight = max(input.color.r, 0.0);
    const float breakingEnergy = saturate(input.color.g);
    const float whitewaterEnergy = saturate(input.color.b);
    const float setupMeters = max(input.color.a, 0.0);
    const float theta = input.uv.x - g_nearShoreParams.x * time;
    const float s = sin(theta);
    const float c = cos(theta);
    const float groupTheta =
        theta * 0.27 +
        sin(baseWorldXZ.x * 0.009 + baseWorldXZ.y * 0.004) * 0.85;
    const float groupEnvelope =
        0.08 + 0.92 * smoothstep(-0.10, 0.62, sin(groupTheta));
    const float positive = saturate(s);
    const float crest = positive * positive * positive;
    const float lip = crest * positive;
    const float crestCore = smoothstep(0.42, 0.78, crest);

    const float amplitude = waveHeight * 0.5 * surfMask * sqrt(groupEnvelope);
    const float shallowNonlinearity = 1.0 - smoothstep(0.10, 1.10, localK * depth);
    const float secondHarmonic =
        min(amplitude * (0.06 + shallowNonlinearity * 0.20), amplitude * 0.28);
    const float sin2 = sin(theta * 2.0);
    const float cos2 = cos(theta * 2.0);
    const float breakerLift = amplitude * breakingEnergy * lip * 0.42;
    const float heightDelta =
        setupMeters * surfMask +
        amplitude * s -
        secondHarmonic * cos2 +
        breakerLift;
    const float crestPitch =
        amplitude * breakingEnergy * lip * 0.82;
    const float2 worldXZ = baseWorldXZ + waveDirection * crestPitch;

    const float slopeCross =
        localK *
        (amplitude * c +
         2.0 * secondHarmonic * sin2 +
         amplitude * breakingEnergy * 1.68 * crest * c);
    const float totalSlope = abs(slopeCross);
    const float3 normal = normalize(float3(
        -slopeCross * waveDirection.x,
        1.0,
        -slopeCross * waveDirection.y));

    const float height = g_oceanProfile.x + heightDelta;
    const float breakerCue =
        surfMask *
        breakingEnergy *
        crestCore *
        groupEnvelope;
    // Whitewater is downstream memory of resolved energy loss. It survives
    // behind a crest and decays with travel time in the CPU precomputation.
    const float surfZoneAeration =
        surfMask *
        whitewaterEnergy *
        (0.20 + 0.80 * groupEnvelope) *
        (0.12 + 0.30 * positive + 0.20 * crestCore);
    const float aeration =
        saturate(
            surfZoneAeration +
            breakerCue * (0.88 + lip * 0.62));

    const float heightBand = saturate(heightDelta / waveScale * 0.62 + 0.50);
    const float slopeBand = smoothstep(0.04, 0.46, totalSlope);
    const float crestCue =
        smoothstep(0.025, waveScale * 0.20, heightDelta) *
        smoothstep(0.045, 0.34, totalSlope);
    const float troughCue =
        smoothstep(0.025, waveScale * 0.32, -heightDelta) *
        (0.35 + 0.65 * slopeBand);
    const float3 world = float3(worldXZ.x, height, worldXZ.y);
    const float3 baseColor = KeyWestBaseColor(worldXZ, heightDelta, totalSlope);

    VSOutput output;
    output.position = mul(float4(world, 1.0), g_worldToClip);
    output.normal = normal;
    output.color = float4(baseColor, 1.0);
    output.worldPosition = world;
    output.uv = input.uv;
    output.foam = saturate(
        breakerCue * 1.28 +
        whitewaterEnergy * surfMask *
            (0.10 + 0.90 * groupEnvelope) *
            (0.12 + crestCore * 0.50));
    output.waveSlope = totalSlope;
    output.crestCue = crestCue;
    output.troughCue = troughCue;
    output.breakerCue = breakerCue;
    output.aeration = aeration;
    output.surfDomain = surfMask;
    return output;
}
)";
        shader += R"(

float4 OceanWaveHeightSlope(float2 worldXZ, float viewDistance)
{
    const float time = g_oceanCenterDomainTimeCount.z;
    const int componentCount = min((int)g_oceanCenterDomainTimeCount.w, 48);
    const float distanceFilter = smoothstep(50.0, 220.0, viewDistance);
    float heightDelta = 0.0;
    float dhdx = 0.0;
    float dhdz = 0.0;
    float dDxDx = 0.0;
    float dDxDz = 0.0;
    float dDzDx = 0.0;
    float dDzDz = 0.0;

    [loop]
    for (int i = 0; i < 48; ++i) {
        if (i >= componentCount) {
            break;
        }

        const float2 direction = normalize(g_waveDirAmp[i].xy);
        const float amplitude = g_waveDirAmp[i].z;
        const float wavelength = max(g_waveDirAmp[i].w, 0.01);
        const float phase = g_wavePhaseOmegaSteepCrest[i].x;
        const float omega = g_wavePhaseOmegaSteepCrest[i].y;
        const float steepness = g_wavePhaseOmegaSteepCrest[i].z;
        const float crestSharpness = g_wavePhaseOmegaSteepCrest[i].w;
        const float k = 6.28318530718 / wavelength;
        const float componentFilter = lerp(1.0, smoothstep(26.0, 75.0, wavelength), distanceFilter);
        const float filteredAmplitude = amplitude * componentFilter;
        const float theta = k * dot(direction, worldXZ) - omega * time + phase;
        const float s = sin(theta);
        const float c = cos(theta);
        const float sin2 = sin(theta * 2.0);
        const float cos2 = cos(theta * 2.0);
        const float sin3 = sin(theta * 3.0);
        const float cos3 = cos(theta * 3.0);
        const float shape = min(0.5 * crestSharpness * k * filteredAmplitude * filteredAmplitude, filteredAmplitude * 0.42);
        const float shape3 = min(
            0.16 * crestSharpness * crestSharpness * k * k * filteredAmplitude * filteredAmplitude * filteredAmplitude,
            filteredAmplitude * 0.16);
        const float positiveCrest = saturate(s);
        const float crestBlade = positiveCrest * positiveCrest * positiveCrest;
        const float crestNeedle = crestBlade * positiveCrest;
        const float choppiness = saturate(steepness * (2.05 + crestSharpness * 1.90));
        const float crestPull = lerp(1.05, 1.85, crestBlade);
        const float chopAmplitude = min(filteredAmplitude * choppiness * crestPull, wavelength * 0.20);
        const float jacobianTerm = -chopAmplitude * k * s;
        dDxDx += jacobianTerm * direction.x * direction.x;
        dDxDz += jacobianTerm * direction.x * direction.y;
        dDzDx += jacobianTerm * direction.y * direction.x;
        dDzDz += jacobianTerm * direction.y * direction.y;
        const float crestLift =
            min(filteredAmplitude * (0.22 + crestSharpness * 0.44 + steepness * 0.48), filteredAmplitude * 0.85) *
            crestNeedle;
        heightDelta += filteredAmplitude * s - shape * cos2 - shape3 * sin3 + crestLift;
        const float slope =
            filteredAmplitude * steepness * k * c +
            2.0 * shape * steepness * k * sin2 -
            3.0 * shape3 * steepness * k * cos3 +
            min(filteredAmplitude * (0.22 + crestSharpness * 0.44 + steepness * 0.48), filteredAmplitude * 0.85) *
                4.0 * positiveCrest * positiveCrest * positiveCrest *
                k * c;
        dhdx += slope * direction.x;
        dhdz += slope * direction.y;
    }

    const float rawJacobian = (1.0 + dDxDx) * (1.0 + dDzDz) - dDxDz * dDzDx;
    const float jacobianBreak = saturate(1.0 - smoothstep(0.22, 0.76, rawJacobian));
    return float4(heightDelta, dhdx, dhdz, jacobianBreak);
}
)";
        shader += R"(

float2 WakeDisplacementSlope(float2 worldXZ)
{
    const float wakeNormalStep = 0.65;
    return float2(
        (SampleWake(worldXZ + float2(wakeNormalStep, 0.0)).r -
         SampleWake(worldXZ - float2(wakeNormalStep, 0.0)).r) /
            (wakeNormalStep * 2.0),
        (SampleWake(worldXZ + float2(0.0, wakeNormalStep)).r -
         SampleWake(worldXZ - float2(0.0, wakeNormalStep)).r) /
            (wakeNormalStep * 2.0));
}

float3 ReconstructWorldFromDepth(float2 pixelPosition, float depth)
{
    const float2 uv = pixelPosition * g_postParams.xy;
    const float2 clip = uv * float2(2.0, -2.0) + float2(-1.0, 1.0);
    const float4 world = mul(float4(clip, depth, 1.0), g_clipToWorld);
    return world.xyz / max(abs(world.w), 0.00001);
}

float WaterColumnDepthMeters(VSOutput input)
{
    const int2 pixel = int2(input.position.xy);
    const float bottomDepth = g_opaqueDepthTexture.Load(int3(pixel, 0));
    if (bottomDepth >= 0.9999) {
        return 999.0;
    }

    const float3 bottomWorld = ReconstructWorldFromDepth(input.position.xy, bottomDepth);
    const float waterDistance = length(input.worldPosition - g_frameCameraPosition.xyz);
    const float bottomDistance = length(bottomWorld - g_frameCameraPosition.xyz);
    return max(bottomDistance - waterDistance, 0.0);
}
)";
        shader += R"(

float4 PSOcean(VSOutput input) : SV_Target
{
    // FEATURE: OceanRendering/PSOcean
    // ENTRY: route water volume, SDF shore foam, churn occlusion, final alpha stack.
    const float time = g_oceanCenterDomainTimeCount.z;
    const float keyWestAppearance = step(0.5, g_oceanAppearanceParams.x);
    const float openAppearance = 1.0 - keyWestAppearance;
    const float waveScale = max(g_oceanProfile.z, 0.25);
    const float openDetailStrength = smoothstep(1.35, 3.20, waveScale);
    const float4 wake = SampleWake(input.worldPosition.xz);
    clip(0.5 - WakeHullMask(wake));
    bool inRoute = false;
    const float4 routeData = RouteMapData(input.worldPosition.xz, inRoute);
    const float routeMaskInfluence = inRoute ? 1.0 : 0.0;
    const float routeInfluence = routeMaskInfluence * keyWestAppearance;
    const float routeShoreDistanceMeters = RouteSignedShoreDistanceMeters(routeData);
    const float routeTerrainHeightMeters = RouteTerrainHeightRelativeToSeaMeters(routeData);
    RouteSwashState routeSwash = EvaluateRouteSwash(
        input.worldPosition.xz,
        routeShoreDistanceMeters,
        routeTerrainHeightMeters,
        RouteFoamWetnessMask(routeData),
        waveScale,
        time,
        routeMaskInfluence);
    const float routeWaterCoverage = routeSwash.waterCoverage;
    const float routeStaticSurfRenderCoverage =
        lerp(
            1.0,
            1.0 - smoothstep(5.50, 8.50, routeShoreDistanceMeters),
            routeInfluence);
    const float routeThinWaterCoverage =
        max(routeWaterCoverage, routeInfluence * routeSwash.thinSheet * 0.075);
    clip(max(routeThinWaterCoverage, routeStaticSurfRenderCoverage * 0.050) - 0.0005);
    if (g_oceanVisualDebugParams.y > 0.5 && routeInfluence > 0.5) {
        return float4(RouteCoastDebugColor(routeShoreDistanceMeters), 1.0);
    }
    const float routeFoamCoverage = routeSwash.foamCoverage;
    const float routeDepthForSurfaceMeters = max(RouteDerivedWaterDepthMeters(routeData), 0.03);
    const float routeShoalSwellWeight =
        lerp(1.0, saturate(routeDepthForSurfaceMeters / 4.0), routeInfluence);
    const float routeShallowRippleBoost = routeInfluence * (1.0 - routeShoalSwellWeight);
    float2 routeShoreNormal = float2(0.0, 1.0);
    [branch]
    if (routeMaskInfluence > 0.5) {
        routeShoreNormal = RouteSdfNormal(input.worldPosition.xz);
    }
    const float2 routeShoreTangent = float2(-routeShoreNormal.y, routeShoreNormal.x);
    const float flatten = saturate(wake.b);
    const float3 cameraVector = g_cameraPosition.xyz - input.worldPosition;
    const float viewDistance = length(cameraVector);
    const float4 ambientWave = OceanWaveHeightSlope(input.worldPosition.xz, viewDistance);
    const float ambientScale = 1.0 - flatten * 0.96;
    const float2 swellSlope = ambientWave.yz * ambientScale;
    const float2 wakeSlope = WakeDisplacementSlope(input.worldPosition.xz);
    const float2 baseSlope =
        swellSlope * routeShoalSwellWeight +
        wakeSlope;
    const float pixelWaveSlope = length(baseSlope);
    const float pixelHeightAboveMean = ambientWave.x * ambientScale + wake.r;
    const float pixelHeightBand = saturate(pixelHeightAboveMean / waveScale * 0.62 + 0.50);
    const float pixelSlopeBand = smoothstep(0.05, 0.58, pixelWaveSlope);
    const float pixelCrestCue =
        smoothstep(0.02, waveScale * 0.24, pixelHeightAboveMean) *
        smoothstep(0.06, 0.38, pixelWaveSlope);
    const float pixelBreakerCue =
        saturate(max(input.breakerCue, ambientWave.w)) *
        smoothstep(0.045, 0.26, pixelWaveSlope) *
        lerp(1.0, 0.80, keyWestAppearance);
    const float routeShallowPotential =
        1.0 - smoothstep(0.40, 4.00, routeDepthForSurfaceMeters);
    const float routeShoreEnergyBand =
        smoothstep(-5.0, -1.0, routeShoreDistanceMeters) *
        (1.0 - smoothstep(0.0, 1.5, routeShoreDistanceMeters));
    const float stationarySurfDomainPresent =
        routeInfluence *
        routeWaterCoverage *
        smoothstep(0.002, 0.025, saturate(input.surfDomain));
    const float routeSurfOwnershipMask =
        step(0.001, g_nearShoreParams.w) *
        routeInfluence *
        routeWaterCoverage *
        smoothstep(kSurfDomainDepthEnter, kSurfDomainDepthFull, routeDepthForSurfaceMeters) *
        (1.0 - smoothstep(kSurfDomainDepthFadeStart, kSurfDomainDepthFadeEnd, routeDepthForSurfaceMeters)) *
        smoothstep(kSurfDomainSdfOffshoreEnter, kSurfDomainSdfOffshoreFull, routeShoreDistanceMeters) *
        (1.0 - smoothstep(kSurfDomainSdfLandFadeStart, kSurfDomainSdfLandFadeEnd, routeShoreDistanceMeters));
    const float movingGridSurfSuppression =
        routeSurfOwnershipMask *
        (1.0 - saturate(input.surfDomain));
    const float routeVertexAeration =
        stationarySurfDomainPresent *
        saturate(input.aeration);
    const float routeVertexBreaker =
        stationarySurfDomainPresent *
        saturate(input.breakerCue);
    const float routeAerationVisual =
        routeInfluence *
        routeWaterCoverage *
        smoothstep(0.045, 0.32, routeVertexAeration);
    const float routeAerationPlunge =
        routeInfluence *
        routeWaterCoverage *
        smoothstep(0.36, 0.78, routeVertexAeration);
    const float routeAerationOcclusion =
        routeInfluence *
        routeWaterCoverage *
        saturate(routeVertexAeration * 0.22 + routeAerationPlunge * 0.62);
    const float routeStationarySurfEvent =
        smoothstep(0.030, 0.32, routeVertexBreaker);
    const float routeStationarySurfEnergy =
        saturate(routeVertexBreaker * 2.65 + routeAerationPlunge * 0.85);
    const float routeBreakingCue =
        saturate(routeStationarySurfEnergy * 1.15);
    const float routeSurfZoneKineticEnergy =
        stationarySurfDomainPresent *
        routeWaterCoverage *
        routeShallowPotential *
        smoothstep(0.035, 0.24, routeVertexAeration) *
        (0.45 + 0.55 * saturate(routeVertexBreaker * 2.0 + routeAerationPlunge));
    const float routeWaveEnergy =
        routeInfluence * routeShallowPotential *
        saturate(routeShoreEnergyBand * routeBreakingCue + routeSurfZoneKineticEnergy * 0.68);
    const float routeWaveEnergyGate = smoothstep(0.035, 0.20, routeWaveEnergy);
    const float routeWaveHeightProxy =
        max(abs(pixelHeightAboveMean) * 1.55, waveScale * (0.20 + pixelCrestCue * 0.48));
    const float routeHeightDepthRatio =
        routeWaveHeightProxy / max(routeDepthForSurfaceMeters, 0.22);
    const float routeHeightDepthBreak =
        routeInfluence *
        routeShoreEnergyBand *
        routeShallowPotential *
        routeStationarySurfEvent *
        smoothstep(0.58, 0.86, routeHeightDepthRatio);
    const float routeFrontFaceInland =
        routeInfluence * smoothstep(0.010, 0.180, dot(-baseSlope, routeShoreNormal));
    const float routeFrontFaceOpposite =
        routeInfluence * smoothstep(0.010, 0.180, dot(baseSlope, routeShoreNormal));
    const float routeFrontFaceBias =
        saturate(routeFrontFaceInland + routeFrontFaceOpposite * 0.18);
    const float routeShoreBreakActivity =
        saturate(max(
                routeWaveEnergyGate,
                max(routeHeightDepthBreak, routeStationarySurfEnergy) *
                    lerp(0.38, 1.0, routeFrontFaceBias)));
    const float pixelTroughCue =
        smoothstep(0.02, waveScale * 0.40, -pixelHeightAboveMean) *
        (0.42 + 0.58 * pixelSlopeBand);
    const float distanceDetailFade =
        1.0 - smoothstep(g_oceanFogParams.z, max(g_oceanFogParams.w, g_oceanFogParams.z + 1.0), viewDistance);
    const float microDistanceFade = distanceDetailFade;
    const float ambientDetail = smoothstep(0.03, 0.18, g_oceanProfile.z);
    const float squallMask = SquallWeatherMask(input.worldPosition.xz, time);
    const float squallSeaBlend = smoothstep(0.08, 1.15, waveScale);
    const float squallVisual =
        saturate(squallMask * 1.35) *
        lerp(0.45, 1.0, squallSeaBlend) *
        lerp(0.65, 1.0, microDistanceFade);
    const float2 capillarySlope = CapillaryNormalSlope(input.worldPosition.xz, time) * ambientDetail;
    const float2 openRippleSlope =
        OpenOceanRippleSlope(input.worldPosition.xz, time) *
        openAppearance *
        ambientDetail *
        lerp(0.03, 0.30, openDetailStrength) *
        lerp(0.10, 1.0, microDistanceFade);
    const float2 squallStreakSlope =
        SquallWindStreakSlope(input.worldPosition.xz, time) *
        squallVisual *
        ambientDetail *
        lerp(0.35, 1.0, microDistanceFade);
    const float routeShallowMicro =
        routeInfluence *
        (1.0 - smoothstep(0.10, 4.00, routeDepthForSurfaceMeters)) *
        (1.0 - saturate(routeSwash.thinSheet * 0.18 + routeSwash.swashFoamBand * 0.12)) *
        lerp(0.28, 1.0, microDistanceFade) *
        lerp(0.90, 1.65, routeShallowRippleBoost) *
        lerp(0.45, 1.0, routeShoreBreakActivity);
    const float openShallowMicro =
        keyWestAppearance *
        (1.0 - routeInfluence) *
        (1.0 - smoothstep(0.50, 5.5, KeyWestDepthMeters(input.worldPosition.xz))) *
        lerp(0.12, 0.72, microDistanceFade);
    const float shallowMicroStrength =
        ambientDetail *
        saturate(routeShallowMicro + openShallowMicro) *
        (1.0 - saturate(squallVisual * 0.34));
    const float2 shallowMicroSlope =
        ShallowMicroRippleSlope(input.worldPosition.xz, time, shallowMicroStrength);
    const float shoreRipplePhaseA =
        dot(input.worldPosition.xz, routeShoreTangent) * 16.5 -
        routeShoreDistanceMeters * 2.4 -
        time * 5.8 +
        ValueNoise(input.worldPosition.xz * 0.24 + time * 0.12) * 2.6;
    const float shoreRipplePhaseB =
        dot(input.worldPosition.xz, routeShoreTangent) * 32.0 +
        routeShoreDistanceMeters * 3.8 +
        time * 8.4 +
        ValueNoise(input.worldPosition.xz * 0.62 - time * 0.18 + 17.0) * 1.7;
    const float shoreRippleEnergy =
        routeShoreBreakActivity;
    const float2 shoreAlignedRippleSlope =
        (routeShoreTangent * cos(shoreRipplePhaseA) * 0.048 +
         routeShoreNormal * cos(shoreRipplePhaseB) * 0.021) *
        routeShallowMicro *
        (1.0 + shoreRippleEnergy * 1.25) *
        (1.0 - saturate(routeFoamCoverage * 0.72));
    const float2 openDetailSlope =
        openRippleSlope * (1.0 + squallVisual * 2.15) +
        capillarySlope *
        lerp(0.24, lerp(0.10, 0.58, openDetailStrength), openAppearance) *
        lerp(0.18, 1.0, microDistanceFade) *
        (1.0 + squallVisual * 1.10) +
        squallStreakSlope * 1.85;
    const float2 shallowRippleSlope =
        (shallowMicroSlope + shoreAlignedRippleSlope) *
        lerp(1.0, 1.75, routeShallowRippleBoost);
    const float2 detailSlope = openDetailSlope + shallowRippleSlope;
    const float3 baseNormal = normalize(float3(
        -(baseSlope.x + openDetailSlope.x),
        1.0,
        -(baseSlope.y + openDetailSlope.y)));
    const float3 shallowNormal = normalize(float3(
        -shallowRippleSlope.x,
        1.0,
        -shallowRippleSlope.y));
    const float shallowNormalBlend =
        saturate(routeShallowMicro * 1.35 + openShallowMicro * 0.65);
    const float3 normal = normalize(float3(
        baseNormal.x + shallowNormal.x * shallowNormalBlend,
        baseNormal.y * lerp(1.0, max(shallowNormal.y, 0.35), shallowNormalBlend),
        baseNormal.z + shallowNormal.z * shallowNormalBlend));

)";
        shader += R"(
    const float3 viewDirection = normalize(cameraVector);
    const float3 cameraToPixel = -viewDirection;
    const float3 lightDirection = normalize(g_sunDirectionIntensity.xyz);
    const float nDotL = saturate(dot(normal, lightDirection));
    const float nDotV = saturate(dot(normal, viewDirection));
    const float3 halfVector = normalize(lightDirection + viewDirection);
    const float nDotH = saturate(dot(normal, halfVector));
    const float vDotH = saturate(dot(viewDirection, halfVector));
    const float sunIntensity = max(g_sunDirectionIntensity.w, 0.0);
    const float specularOverdrive = max(g_sunColorSpecular.w, 0.0);
    const float glintStrength = max(g_oceanBottomParams.w, 0.0);
    const float baseRoughness = lerp(0.13, lerp(0.13, 0.095, openDetailStrength), openAppearance);
    const float normalVariance =
        saturate(length(detailSlope) * 2.15 + (1.0 - microDistanceFade) * 1.05 + pixelWaveSlope * 0.16);
    const float roughness = max(baseRoughness, lerp(0.075, 0.54, normalVariance));
    const float3 f0 = float3(0.020, 0.020, 0.020);
    const float3 fresnel = FresnelSchlick(nDotV, f0);
    const float grazingFresnel = pow(saturate(1.0 - nDotV), 4.6);
    const float3 surfaceFresnel = saturate(
        fresnel * 1.18 +
        grazingFresnel * float3(0.12, 0.15, 0.18) * lerp(0.65, 1.0, keyWestAppearance));
    const float d = GgxDistribution(nDotH, roughness);
    const float g = GgxGeometrySmith(nDotV, nDotL, roughness);
    const float3 sunFresnel = FresnelSchlick(vDotH, f0);
    const float3 sunColor = g_sunColorSpecular.rgb;
    const float3 sunSpecular =
        min(
            (d * g * sunFresnel / max(4.0 * nDotV * nDotL, 0.001)) *
            nDotL *
            sunColor *
            glintStrength *
            (1.0 + shallowMicroStrength * 0.72) *
            specularOverdrive *
            sunIntensity,
            float3(12.0, 10.0, 7.0)) *
        lerp(0.18, 1.0, distanceDetailFade);

    const float wakeFoam = saturate(wake.g * 1.12 + WakeTurbulence(wake) * 0.34);
    const float slopeFoam =
        pixelCrestCue *
        smoothstep(0.065, 0.34, pixelWaveSlope) *
        lerp(0.84, 0.62, keyWestAppearance);
    const float crestLineFoam =
        smoothstep(0.62, 0.88, pixelHeightBand) *
        (0.30 + 0.70 * smoothstep(0.035, 0.28, pixelWaveSlope)) *
        lerp(0.76, 0.54, keyWestAppearance);
    const float squallWhitecap =
        SquallFoamStreakMask(input.worldPosition.xz, time) *
        squallVisual *
        smoothstep(0.025, 0.18, pixelWaveSlope) *
        saturate(pixelCrestCue * 0.82 + pixelBreakerCue * 0.44 + smoothstep(0.48, 0.80, pixelHeightBand) * 0.42);
    if (g_oceanVisualDebugParams.x > 0.5) {
        if (routeInfluence > 0.5) {
            const float surfDebugDomain = saturate(input.surfDomain);
            return float4(
                saturate(routeVertexBreaker * 2.0),
                saturate(routeVertexAeration * 2.0 + surfDebugDomain * 0.16),
                saturate(max(routeStationarySurfEvent, surfDebugDomain * 0.32)),
                1.0);
        }
        const float3 calmDebug = float3(0.015, 0.035, 0.070);
        const float3 squallDebug = float3(1.000, 0.840, 0.080);
        const float3 crestDebug = float3(1.000, 1.000, 1.000);
        return float4(
            lerp(lerp(calmDebug, squallDebug, squallVisual), crestDebug, saturate(squallWhitecap * 1.8)),
            1.0);
    }
    const float crestFoam = saturate(max(
        max(max(max(input.foam * lerp(0.25, 1.0, keyWestAppearance), slopeFoam), crestLineFoam), squallWhitecap),
        pixelBreakerCue * 1.18));
    const float gatedWakeFoam = wakeFoam * routeWaterCoverage;
    const float routeCrestFoamCoverage =
        lerp(1.0, saturate(routeFoamCoverage * routeStationarySurfEvent), routeInfluence);
    const float gatedCrestFoam = crestFoam * routeCrestFoamCoverage;
    const float rawFoam = saturate(max(gatedWakeFoam, gatedCrestFoam));
    const float farFoamFade = lerp(0.18, 1.0, distanceDetailFade);
    const float wakeFoamMask = FoamBreakupMask(input.worldPosition.xz, time, gatedWakeFoam * farFoamFade);
    const float crestFoamMask = FoamBreakupMask(input.worldPosition.xz * 1.17 + 23.0, time * 1.13, gatedCrestFoam * farFoamFade);
    // FEATURE: Coastline/StationarySurfDomain
    // Offshore/inner-surf whitewater must be a consequence of the stationary
    // breaker/aeration state. The legacy route-distance foam ring stays disabled;
    // only the later Stockdon-scaled, time-varying swash front may add waterline
    // foam after this crest-driven layer.
    const float stationarySurfU = dot(input.worldPosition.xz, routeShoreTangent);
    // Use VSSurfDomain interpolators as the only crest gate. Reconstructing a
    // separate sine phase in PSOcean desynchronizes foam from the displaced
    // surf geometry and brings back the static shoreline-paint failure mode.
    const float stationarySurfCrestGate =
        stationarySurfDomainPresent *
        saturate(input.foam * 0.78 + routeVertexBreaker * 1.22 + routeAerationPlunge * 0.36);
    const float2 stationarySurfFoamUv =
        float2(
            input.uv.x * kSurfFoamPhaseToCycles -
                time * g_nearShoreParams.x * kSurfFoamPhaseToCycles * kSurfFoamAdvectionPhaseRatio,
            stationarySurfU * kSurfFoamShoreUvScale);
    const float stationarySurfFoamNoise =
        ValueNoise(stationarySurfFoamUv) * 0.46 +
        ValueNoise(stationarySurfFoamUv * float2(2.4, 1.7) + float2(-time * 0.12, time * 0.06) + 37.0) * 0.36 +
        ValueNoise(stationarySurfFoamUv * float2(5.2, 3.1) + 91.0) * 0.18;
    const float stationarySurfFoamAa = max(fwidth(stationarySurfFoamNoise), 0.018);
    const float stationarySurfLace =
        smoothstep(0.50 - stationarySurfFoamAa, 0.72 + stationarySurfFoamAa, stationarySurfFoamNoise) *
        stationarySurfCrestGate;
    const float routePlungeFoamDensity =
        routeInfluence *
        routeWaterCoverage *
        stationarySurfCrestGate *
        saturate(routeVertexBreaker * (0.95 + routeAerationPlunge * 1.20)) *
        lerp(0.55, 1.0, routeFrontFaceBias) *
        lerp(0.12, 1.0, stationarySurfLace);
    const float routeResidualFoamDensity =
        stationarySurfLace *
        routeWaterCoverage *
        smoothstep(0.12, 0.56, saturate(routeVertexAeration + routeVertexBreaker * 0.35)) *
        0.46;
    const float routeSwashFrontFoamDensity =
        step(0.001, g_nearShoreParams.w) *
        routeInfluence *
        routeWaterCoverage *
        routeSwash.swashFoamBand *
        (0.08 + routeSwash.lace * 0.30) *
        (0.35 + routeSwash.pulse * 0.65);
    const float routeVisualFoamDensity =
        saturate(
            routePlungeFoamDensity +
            routeResidualFoamDensity +
            routeSwashFrontFoamDensity) *
        lerp(1.0, 0.86, routeInfluence);
    const float routeCrestFoamMask = lerp(
        crestFoamMask,
        max(crestFoamMask * 0.12, routeVisualFoamDensity),
        routeInfluence);
    const float routeFoamSignal = saturate(rawFoam * farFoamFade + routeVisualFoamDensity * routeInfluence);
    const float foam = saturate(
        max(wakeFoamMask, routeCrestFoamMask * 0.98) *
        smoothstep(0.010, 0.22, routeFoamSignal) +
        crestLineFoam * routeFoamCoverage * lerp(0.30, 0.045, routeInfluence) * farFoamFade +
        routeVisualFoamDensity * lerp(0.22, 0.70, routeShoreBreakActivity));

    const float faceLight = smoothstep(0.12, 0.68, pixelWaveSlope) * nDotL;
    const float faceShadow = smoothstep(0.10, 0.54, pixelWaveSlope) * pow(saturate(1.0 - nDotL), 1.35);
    const float glitterBreakup = smoothstep(
        0.60,
        0.96,
        ValueNoise(input.worldPosition.xz * 9.5 + time * 0.90) * 0.58 +
        ValueNoise(input.worldPosition.xz * 23.0 - time * 1.70 + 7.0) * 0.42);
    const float2 openWind = OpenOceanWindDirection();
    const float2 openCrossWind = float2(-openWind.y, openWind.x);
    const float longRidges = smoothstep(
        0.42,
        0.98,
        0.5 + 0.5 * sin(
            dot(input.worldPosition.xz, openWind) * 0.92 -
            time * 1.15 +
            ValueNoise(input.worldPosition.xz * 0.080) * 2.4));
    const float crossRidges = smoothstep(
        0.54,
        1.0,
        0.5 + 0.5 * sin(
            dot(input.worldPosition.xz, normalize(openWind * 0.45 + openCrossWind * 0.89)) * 2.35 -
            time * 2.40 +
            ValueNoise(input.worldPosition.xz * 0.180 + 4.0) * 1.8));
    const float rippleSheen =
        saturate(longRidges * 0.62 + crossRidges * 0.42) *
        saturate(length(detailSlope) * 3.8) *
        (0.36 + 0.64 * nDotL) *
        lerp(0.04, 0.34, openDetailStrength) *
        lerp(0.12, 1.0, microDistanceFade);

    const float3 reflectDirection = reflect(cameraToPixel, normal);
    const float3 skyReflection = AnalyticalSky(reflectDirection);
    const float backlight = saturate(dot(cameraToPixel, -lightDirection));
    const float thinCrest =
        saturate(pixelCrestCue * 0.72 + smoothstep(0.10, 0.64, pixelWaveSlope) * 0.34) *
        (1.0 - saturate(pixelTroughCue * 0.45));
    const float scatter =
        backlight *
        thinCrest *
        (0.35 + 0.65 * saturate(1.0 - nDotL)) *
        g_subsurfaceColorStrength.w *
        sunIntensity;
    const float troughScatter =
        backlight *
        pixelTroughCue *
        smoothstep(0.16, 0.82, pixelWaveSlope) *
        g_subsurfaceColorStrength.w *
        0.34;

    const float3 pixelOpenBase =
        OpenOceanBaseColor(
            pixelHeightAboveMean,
            pixelWaveSlope,
            pixelCrestCue,
            pixelTroughCue,
            pixelHeightBand,
            pixelSlopeBand);
    float3 openWater =
        saturate(
            pixelOpenBase * (0.48 + 0.52 * nDotL));
    openWater = lerp(openWater, g_keyWestDeepColor.rgb * 0.38, saturate(pixelTroughCue * 0.74 + faceShadow * 0.38));
    openWater = lerp(openWater, g_keyWestShallowColor.rgb * 0.76, saturate(faceLight * 0.20 + pixelCrestCue * 0.14));
    openWater = saturate(
        openWater +
        pixelCrestCue * float3(0.060, 0.140, 0.190) +
        rippleSheen * float3(0.012, 0.028, 0.038) +
        g_subsurfaceColorStrength.rgb * (scatter + troughScatter));

    float3 keyWestWater = KeyWestBaseColor(input.worldPosition.xz, pixelHeightAboveMean, pixelWaveSlope);
    keyWestWater = saturate(keyWestWater * (0.78 + 0.38 * nDotL));
    keyWestWater = lerp(keyWestWater, g_keyWestDeepColor.rgb * 0.82, saturate(pixelTroughCue * 0.20 + faceShadow * 0.12));
    keyWestWater = lerp(keyWestWater, g_keyWestShallowColor.rgb * 1.10, saturate(faceLight * 0.22 + pixelCrestCue * 0.13));
    keyWestWater = saturate(
        keyWestWater +
        pixelCrestCue * float3(0.045, 0.130, 0.090) +
        g_subsurfaceColorStrength.rgb * (scatter * 0.72 + troughScatter * 0.45));

    const float routeDepthMeters = max(RouteDerivedWaterDepthMeters(routeData), 0.03);
    const float routeSurfaceGapMeters =
        (input.worldPosition.y - g_oceanProfile.x) - routeTerrainHeightMeters;
    const float routeStrictEdgeFade = saturate(max(routeSurfaceGapMeters, 0.0) / 0.50);
    const float routeDepthSoftness = lerp(
        1.0,
        saturate(
            smoothstep(-0.04, 0.42, routeSurfaceGapMeters) * 0.72 +
            routeSwash.thinSheet * 0.28),
        routeInfluence);
    routeSwash.depthSoftness = routeDepthSoftness;
    float3 routeWater = RouteMapBaseColor(routeData, pixelHeightAboveMean, pixelWaveSlope);
    routeWater = saturate(routeWater * (0.70 + 0.34 * nDotL));
    routeWater = lerp(routeWater, g_keyWestDeepColor.rgb * 0.84, saturate(pixelTroughCue * 0.18 + faceShadow * 0.10));
    {
        const float3 shallowRouteBlue = float3(0.100, 0.680, 0.760);
        const float3 midRouteBlue = float3(0.020, 0.360, 0.540);
        const float3 routeBlue = lerp(shallowRouteBlue, midRouteBlue, smoothstep(0.45, 5.50, routeDepthMeters));
        routeWater = lerp(routeWater, routeBlue, 0.42);
    }
    routeWater = lerp(
        routeWater,
        g_keyWestShallowColor.rgb * 0.78,
        saturate(faceLight * 0.08 + pixelCrestCue * 0.05));
    routeWater = saturate(
        routeWater +
        pixelCrestCue * float3(0.040, 0.125, 0.086) +
        g_subsurfaceColorStrength.rgb * (scatter * 0.66 + troughScatter * 0.40));
    const float sceneWaterColumnDepth = WaterColumnDepthMeters(input);
    const float waterColumnDepth = lerp(sceneWaterColumnDepth, routeDepthMeters, routeInfluence * 0.98);
    const float opticalVerticalDepth = max(
        lerp(waterColumnDepth, routeDepthMeters, routeInfluence * 0.82),
        0.03);
    const float churnDepthWindow =
        smoothstep(0.12, 0.45, routeDepthMeters) *
        (1.0 - smoothstep(1.20, 2.10, routeDepthMeters));
    const float churnNoise =
        ValueNoise(input.worldPosition.xz * 1.95 + float2(time * 0.28, -time * 0.86) + 19.0) * 0.48 +
        ValueNoise(input.worldPosition.xz * 5.40 + float2(-time * 0.74, -time * 1.35) + 47.0) * 0.34 +
        ValueNoise(input.worldPosition.xz * 13.0 + float2(time * 1.25, -time * 2.10) + 83.0) * 0.18;
    const float churnAa = max(fwidth(churnNoise), 0.018);
    const float churnBreakup = smoothstep(0.42 - churnAa, 0.72 + churnAa, churnNoise);
    const float surfDomainChurn =
        stationarySurfDomainPresent *
        routeWaterCoverage *
        saturate(routeAerationPlunge * 0.65 + routeVertexBreaker * 0.55 + routeVertexAeration * 0.14) *
        (0.18 + routeShallowPotential * 0.58) *
        (0.60 + churnBreakup * 0.50);
    const float routeChurn =
        saturate(max(
            routeWaveEnergy * (0.40 + churnBreakup * 0.75),
            surfDomainChurn));
    const float churnCoveragePre =
        saturate(max(routeChurn * 0.75, routeAerationOcclusion));
    const float routeFoamCoverageForOcclusion = saturate(routeVisualFoamDensity * 0.65);
    const float wakeFoamCoverageForOcclusion = saturate(gatedWakeFoam * 0.35);
    const float crestFoamCoverageForOcclusion = saturate(gatedCrestFoam * 0.22);
    const float foamCoverageForOcclusion =
        saturate(
            routeFoamCoverageForOcclusion +
            wakeFoamCoverageForOcclusion +
            crestFoamCoverageForOcclusion);
    const float surfaceCoveragePre =
        saturate(churnCoveragePre + foamCoverageForOcclusion * (1.0 - churnCoveragePre));
    const float bottomVisibilityScale = 1.0 - surfaceCoveragePre;
    const float refractionVisibilityScale = 1.0 - surfaceCoveragePre;
    const float3 routeBottomColor = RouteSdfSeabedColor(routeShoreDistanceMeters);
    const float3 keyWestBottomColor = lerp(
        g_keyWestSandColor.rgb,
        g_keyWestGrassColor.rgb * 0.70,
        KeyWestSeagrassBlend(input.worldPosition.xz));
    const float3 opticalBottomColor = lerp(keyWestBottomColor, routeBottomColor, routeInfluence);

)";
        shader += R"(
    const float3 mappedWater = lerp(openWater, keyWestWater, keyWestAppearance);
    float3 refracted = lerp(mappedWater, routeWater, routeInfluence);
    refracted *= lerp(1.0f, 0.38f, pixelTroughCue);
    refracted = BeerLambertCoastalWater(
        refracted,
        opticalBottomColor,
        waterColumnDepth,
        opticalVerticalDepth,
        saturate(routeVisualFoamDensity + routeChurn * 0.65 + rawFoam * 0.20),
        bottomVisibilityScale,
        nDotL,
        keyWestAppearance,
        routeInfluence);
    const float refractionFoamShield = saturate(routeVisualFoamDensity + rawFoam * 0.22);
    const float3 opaqueSceneRefraction = ScreenSpaceRefractedScene(
        input.position.xy,
        normal,
        opticalVerticalDepth,
        refractionFoamShield,
        max(max(surfaceFresnel.r, surfaceFresnel.g), surfaceFresnel.b),
        routeDepthSoftness,
        routeInfluence);
    const float3 sceneAbsorption = exp(-float3(0.38, 0.145, 0.052) * clamp(opticalVerticalDepth * 1.18, 0.02, 16.0));
    const float3 refractedSceneColor = saturate(
        opaqueSceneRefraction * sceneAbsorption +
        g_keyWestShallowColor.rgb * (1.0 - sceneAbsorption) * float3(0.24, 0.44, 0.54));
    const float routeNearShoreRefraction =
        routeInfluence *
        (1.0 - smoothstep(0.35, 2.40, abs(routeShoreDistanceMeters))) *
        (1.0 - smoothstep(0.08, 1.15, routeDepthMeters));
    const float refractionBlend =
        keyWestAppearance *
        (1.0 - saturate(refractionFoamShield * 1.25)) *
        (1.0 - smoothstep(3.0, 9.0, opticalVerticalDepth)) *
        (1.0 - saturate(max(max(surfaceFresnel.r, surfaceFresnel.g), surfaceFresnel.b) * 2.55)) *
        lerp(0.22, 1.0, routeNearShoreRefraction) *
        refractionVisibilityScale;
    refracted = lerp(
        refracted,
        refractedSceneColor,
        saturate(refractionBlend * lerp(0.14, 0.18, routeNearShoreRefraction)));
    const float3 churnColor =
        lerp(
            lerp(float3(0.070, 0.500, 0.520), float3(0.760, 0.900, 0.840), churnBreakup),
            float3(0.930, 0.970, 0.900),
            routeAerationPlunge * 0.62) *
        (0.58 + 0.42 * nDotL);
    const float3 darkJadeTarget = float3(0.020f, 0.145f, 0.130f);
    const float3 brightJadeTarget = float3(0.060f, 0.320f, 0.275f);
    const float3 murkyCoastalJade = lerp(darkJadeTarget, brightJadeTarget, keyWestAppearance);
    const float murkyDepthCue = smoothstep(4.0, 24.0, lerp(waterColumnDepth, routeDepthMeters, routeInfluence));
    refracted = lerp(
        refracted,
        murkyCoastalJade,
        saturate(0.16f + murkyDepthCue * 0.46f + squallVisual * 0.22f) *
        lerp(1.0f, 0.72f, routeDepthSoftness * routeInfluence));
    const float heavyCrestGlow = scatter * pow(pixelCrestCue, 2.4f) * 1.95f;
    refracted += float3(0.035f, 0.150f, 0.125f) * heavyCrestGlow;
    refracted = lerp(
        refracted,
        refracted * float3(0.40f, 0.54f, 0.58f),
        saturate(squallVisual * (0.72f + pixelTroughCue * 0.36f)));
    refracted += float3(0.055f, 0.080f, 0.070f) * squallWhitecap;
    const float3 reflected =
        lerp(skyReflection, murkyCoastalJade * (0.52f + 0.48f * nDotL), 0.32f) *
        lerp(1.0f, 0.54f, squallVisual);
    const float3 coastalFresnel = surfaceFresnel * lerp(0.74f, 0.42f, squallVisual);
    const float3 waterBase = max(
        lerp(refracted, reflected, coastalFresnel) +
        sunSpecular * (0.12f + glitterBreakup * 0.46f * distanceDetailFade) * lerp(1.0f, 0.55f, squallVisual),
        0.0);
    const float3 waterlineTint =
        lerp(float3(0.030f, 0.460f, 0.520f), g_keyWestShallowColor.rgb * 0.78f, saturate(routeDepthMeters * 0.42f));
    const float waterlineColorFade =
        routeInfluence *
        (1.0f - routeDepthSoftness) *
        (1.0f - saturate(routeFoamCoverage * 0.85f));
    const float3 water = lerp(waterBase, waterlineTint, waterlineColorFade * 0.06f);
    const float3 foamLight = saturate(g_ambientColor.rgb + g_sunColorSpecular.rgb * (0.28 + nDotL * 0.95) * sunIntensity);
    const float3 foamShadow = lerp(float3(0.58, 0.68, 0.72), float3(1.0, 0.96, 0.86), nDotL);
    const float foamPorosity = saturate(max(max(max(wakeFoamMask, crestFoamMask), routeVisualFoamDensity), routeChurn));
    const float3 openFoamColor =
        saturate(float3(0.76, 0.90, 0.90) * foamLight * foamShadow * lerp(0.58, 0.94, foamPorosity));
    const float3 keyWestFoamColor =
        saturate(float3(0.82, 0.94, 0.88) * foamLight * foamShadow * lerp(0.60, 0.96, foamPorosity));
    const float3 foamTint = lerp(openFoamColor, keyWestFoamColor, keyWestAppearance);
    const float3 diffuseFoamBase = saturate(float3(0.80, 0.90, 0.87) * foamLight * foamShadow);
    const float3 foamColor =
        lerp(
            water * 0.76 + diffuseFoamBase * 0.24,
            foamTint,
            lerp(0.18, 0.48, saturate(max(max(rawFoam, routeVisualFoamDensity), routeChurn))));
    const float3 shoreFoamColor =
        saturate(lerp(foamColor, float3(0.90, 0.98, 0.94) * foamLight, routeVisualFoamDensity * 0.72));
    const float foamDepthSoftness = lerp(
        1.0,
        saturate(routeDepthSoftness + routeFoamCoverage * 0.86),
        routeInfluence);
    const float routeFoamAlphaLimit = lerp(
        1.0,
        0.42,
        routeInfluence * (1.0 - saturate(gatedWakeFoam * 1.8)));
    const float foamAlpha = min(
        routeFoamAlphaLimit,
        saturate(
        foam *
        lerp(0.12, 0.32, saturate(max(rawFoam, routeVisualFoamDensity))) *
        lerp(0.42, 0.72, foamPorosity) *
        foamDepthSoftness +
        routeVisualFoamDensity * lerp(0.18, 0.42, routeShoreBreakActivity) +
        routeAerationPlunge * 0.28));
    const float shallowWaterAlpha = lerp(0.18, 0.92, smoothstep(0.16, 4.85, waterColumnDepth));
    const float routeVolumeAlpha = 1.0 - exp(-routeDepthMeters * 1.05);
    const float routeWaterAlpha = lerp(0.48, 0.92, saturate(routeVolumeAlpha));
    const float routeThinSheetAlpha = lerp(
        1.0,
        saturate(max(
            routeDepthSoftness * lerp(0.68, 1.0, saturate(routeDepthMeters * 0.55 + routeSwash.breakerFoamBand * 0.85)),
            routeSwash.thinSheet * lerp(0.18, 0.34, routeSwash.pulse))),
        routeInfluence);
    const float screenDepthEdgeFade = saturate(waterColumnDepth / 0.50);
    const float baseStrictEdgeFade = lerp(
        1.0,
        lerp(screenDepthEdgeFade, routeStrictEdgeFade, routeInfluence),
        keyWestAppearance);
    const float offshoreTealHold =
        routeInfluence *
        (1.0 - smoothstep(-0.85, 0.10, routeShoreDistanceMeters)) *
        routeWaterCoverage *
        0.34;
    const float strictEdgeFade = max(baseStrictEdgeFade, offshoreTealHold);
    const float baseWaterAlpha =
        lerp(lerp(1.0, shallowWaterAlpha, keyWestAppearance), routeWaterAlpha, routeInfluence) *
        routeWaterCoverage *
        routeThinSheetAlpha *
        strictEdgeFade;
    const float routeTealAlphaFloor =
        routeInfluence *
        routeWaterCoverage *
        (1.0 - smoothstep(-0.12, 0.65, routeShoreDistanceMeters)) *
        (0.56 + 0.34 * saturate(routeVolumeAlpha));
    const float routeSwashAlphaFloor =
        routeInfluence *
        routeSwash.thinSheet *
        smoothstep(-0.18, 0.26, routeShoreDistanceMeters) *
        (0.18 + 0.24 * routeSwash.pulse) *
        (1.0 - saturate(routeFoamCoverage * 0.36));
    const float waterAlpha = max(max(baseWaterAlpha, routeTealAlphaFloor), routeSwashAlphaFloor);
    const float wakeFoamVisualWeight =
        saturate(gatedWakeFoam * 1.45) *
        (1.0 - saturate(routeVisualFoamDensity + routeChurn));
    const float3 wakeFoamColor =
        lerp(water * 0.65 + foamColor * 0.35, foamColor, saturate(foamAlpha * 0.55));
    const float3 shorelineFoamColor = lerp(foamColor, shoreFoamColor, routeVisualFoamDensity);
    const float3 baseVisibleFoamColor = lerp(shorelineFoamColor, wakeFoamColor, wakeFoamVisualWeight);
    const float3 visibleFoamColor =
        saturate(lerp(baseVisibleFoamColor, float3(0.94, 0.985, 0.955) * foamLight, routeAerationPlunge * 0.28));
    const float surfAerationCover = saturate(routeAerationVisual * 0.20 + routeAerationPlunge * 0.35);
    const float3 surfZoneWater =
        lerp(water, churnColor, surfAerationCover);
    const float3 churnedWater = lerp(surfZoneWater, churnColor, churnCoveragePre);
    const float3 coveredWater = lerp(churnedWater, visibleFoamColor, foamAlpha);
    const float finalAlpha = saturate(waterAlpha * (1.0 - surfaceCoveragePre) + surfaceCoveragePre);
    const float surfOwnershipAlphaScale =
        saturate(1.0 - movingGridSurfSuppression);
    const float horizonFog =
        smoothstep(g_oceanFogParams.x, max(g_oceanFogParams.y, g_oceanFogParams.x + 1.0), viewDistance);
    const float verticalHaze =
        smoothstep(-0.02, 0.32, saturate((input.worldPosition.y - g_frameCameraPosition.y) * 0.008 + 0.18));
    const float weatherFog = squallVisual * smoothstep(80.0, 850.0, viewDistance) * 0.30;
    const float fog = saturate(horizonFog * lerp(1.08, 0.86, verticalHaze) + weatherFog);
    const float3 hazeDirection = normalize(input.worldPosition - g_frameCameraPosition.xyz);
    const float3 hazeColor = lerp(
        lerp(g_skyHorizonColor.rgb, float3(0.52f, 0.60f, 0.60f), squallVisual * 0.36f),
        AnalyticalSky(hazeDirection),
        0.42);
    const float3 finalColor = lerp(coveredWater, hazeColor, fog);
    const float opaqueFarAlpha = lerp(finalAlpha * surfOwnershipAlphaScale, 1.0, fog);
    return float4(finalColor, opaqueFarAlpha);
}
)";
        return shader;
    }();
    return source;
}

BoatWaterVfxProfile MakeCustomOceanBoatWaterVfxProfile() {
    BoatWaterVfxProfile profile;
    profile.nearDetailedRange = 130.0f;
    profile.midDetailedRange = 240.0f;
    profile.farRange = 440.0f;
    profile.lowLodWakeStartRange = 50.0f;
    profile.maxFoamPatches = 192;
    profile.maxSprayParticles = 448;
    profile.maxRipplePatches = 64;
    profile.maxFrameCommands = 160;
    profile.bow.scale = 0.78f;
    profile.wash.scale = 0.34f;
    profile.propeller.scale = 0.52f;
    profile.entry.scale = 1.06f;
    profile.exit.scale = 0.42f;
    profile.ripple.scale = 0.34f;
    profile.dynamicFoam.scale = 0.22f;
    profile.dynamicDisturbance.scale = 0.34f;
    return profile;
}

std::wstring ToWide(const std::string& text) {
    return std::wstring(text.begin(), text.end());
}

class CustomOceanApp {
public:
    bool Initialize(HINSTANCE instance);
    int Run();
    const std::string& LastError() const { return lastError_; }

private:
    static LRESULT CALLBACK StaticWndProc(HWND hwnd, UINT message, WPARAM wparam, LPARAM lparam);
    LRESULT WndProc(UINT message, WPARAM wparam, LPARAM lparam);

    bool CreateDeviceResources();
    bool CreatePipeline();
    bool CreateBoatVisualResources();
    bool CreateSizeDependentResources();
    void ResetBoat();
    void ApplyPreset(CustomOceanPreset preset);
    void ApplyWindMode(CustomOceanProfile& profile) const;
    void ApplyStaticWaterlineCalibration(CustomOceanProfile& profile) const;
    const char* WindModeName() const;
    void Update(float dt);
    void FixedStep();
    RouteSampleCpu SampleRouteCpu(const Vec3& worldPosition) const;
    Vec3 RouteShoreNormal(const Vec3& worldPosition) const;
    Vec3 RouteTerrainNormal(const Vec3& worldPosition) const;
    RouteLandSurfaceSample SampleRouteLandSurface(const Vec3& worldPosition) const;
    void ApplyRouteGrounding(float dt);
    RenderedHullContact ComputeRenderedHullContact() const;
    void UpdateVfx(float dt);
    void EmitWaveCrestSpray(float dt);
    void EmitKelvinWakeSplats(float dt);
    void Render();
    bool SaveBackBufferBmp(const std::filesystem::path& path);
    void BuildOceanVertices();
    bool BuildTerrainMesh();
    bool BuildSurfDomainMesh();
    bool BuildMangroveSystem();
    void BuildBoatVertices();
    void BuildSprayVertices();
    void DrawMangroves(bool colorPass);
    bool EnsureWakeTexture();
    void UpdateOceanGpuResources();
    void UpdateWindowTitle(float dt);
    void UpdateCameraMatrix();

    bool CompileShader(const char* entryPoint, const char* target, ComPtr<ID3DBlob>& bytecode);
    bool CreateOceanNormalMap();
    bool CreateSandDetailTexture();
    bool CreateRouteMapTexture();
    bool CreateDynamicBuffer(std::uint32_t byteSize, ComPtr<ID3D11Buffer>& buffer);
    bool CreateImmutableBuffer(
        const void* data,
        std::uint32_t byteSize,
        UINT bindFlags,
        ComPtr<ID3D11Buffer>& buffer,
        const char* errorMessage);
    void UploadVertices(ID3D11Buffer* buffer, const std::vector<Vertex>& vertices);

    HWND hwnd_ = nullptr;
    int width_ = kInitialWidth;
    int height_ = kInitialHeight;
    bool running_ = true;

    ComPtr<ID3D11Device> device_;
    ComPtr<ID3D11DeviceContext> context_;
    ComPtr<IDXGISwapChain> swapChain_;
    ComPtr<ID3D11RenderTargetView> renderTarget_;
    ComPtr<ID3D11Texture2D> hdrSceneTexture_;
    ComPtr<ID3D11Texture2D> hdrResolvedTexture_;
    ComPtr<ID3D11RenderTargetView> hdrSceneRtv_;
    ComPtr<ID3D11ShaderResourceView> hdrSceneSrv_;
    UINT hdrSampleCount_ = 1;
    UINT hdrSampleQuality_ = 0;
    ComPtr<ID3D11Texture2D> depthTexture_;
    ComPtr<ID3D11DepthStencilView> depthView_;
    ComPtr<ID3D11Texture2D> opaqueDepthTexture_;
    ComPtr<ID3D11DepthStencilView> opaqueDepthView_;
    ComPtr<ID3D11ShaderResourceView> opaqueDepthSrv_;
    ComPtr<ID3D11VertexShader> boatVertexShader_;
    ComPtr<ID3D11PixelShader> boatPixelShader_;
    ComPtr<ID3D11PixelShader> sprayPixelShader_;
    ComPtr<ID3D11VertexShader> seabedVertexShader_;
    ComPtr<ID3D11PixelShader> seabedPixelShader_;
    ComPtr<ID3D11VertexShader> terrainVertexShader_;
    ComPtr<ID3D11PixelShader> terrainPixelShader_;
    ComPtr<ID3D11VertexShader> mangroveVertexShader_;
    ComPtr<ID3D11PixelShader> mangrovePixelShader_;
    ComPtr<ID3D11VertexShader> oceanVertexShader_;
    ComPtr<ID3D11VertexShader> surfDomainVertexShader_;
    ComPtr<ID3D11PixelShader> oceanPixelShader_;
    ComPtr<ID3D11VertexShader> postVertexShader_;
    ComPtr<ID3D11PixelShader> postPixelShader_;
    ComPtr<ID3D11VertexShader> minimapVertexShader_;
    ComPtr<ID3D11PixelShader> minimapPixelShader_;
    ComPtr<ID3D11InputLayout> inputLayout_;
    ComPtr<ID3D11InputLayout> mangroveInputLayout_;
    ComPtr<ID3D11Buffer> constantsBuffer_;
    ComPtr<ID3D11Buffer> oceanConstantsBuffer_;
    ComPtr<ID3D11Buffer> minimapConstantsBuffer_;
    ComPtr<ID3D11Buffer> oceanVertexBuffer_;
    ComPtr<ID3D11Buffer> oceanIndexBuffer_;
    ComPtr<ID3D11Buffer> surfDomainVertexBuffer_;
    ComPtr<ID3D11Buffer> surfDomainIndexBuffer_;
    ComPtr<ID3D11Buffer> terrainVertexBuffer_;
    ComPtr<ID3D11Buffer> terrainIndexBuffer_;
    ComPtr<ID3D11Buffer> mangroveRootVertexBuffer_;
    ComPtr<ID3D11Buffer> mangroveRootIndexBuffer_;
    ComPtr<ID3D11Buffer> mangroveRootInstanceBuffer_;
    ComPtr<ID3D11Buffer> mangroveCanopyVertexBuffer_;
    ComPtr<ID3D11Buffer> mangroveCanopyIndexBuffer_;
    ComPtr<ID3D11Buffer> mangroveCanopyInstanceBuffer_;
    ComPtr<ID3D11Buffer> palmVertexBuffer_;
    ComPtr<ID3D11Buffer> palmIndexBuffer_;
    ComPtr<ID3D11Buffer> palmInstanceBuffer_;
    ComPtr<ID3D11Buffer> boatVertexBuffer_;
    ComPtr<ID3D11Buffer> boatIndexBuffer_;
    ComPtr<ID3D11Buffer> sprayVertexBuffer_;
    ComPtr<ID3D11Texture2D> wakeTexture_;
    ComPtr<ID3D11ShaderResourceView> wakeSrv_;
    ComPtr<ID3D11Texture2D> oceanNormalTexture_;
    ComPtr<ID3D11ShaderResourceView> oceanNormalSrv_;
    ComPtr<ID3D11Texture2D> sandDetailTexture_;
    ComPtr<ID3D11ShaderResourceView> sandDetailSrv_;
    ComPtr<ID3D11ShaderResourceView> boatTextureSrv_;
    ComPtr<ID3D11Texture2D> routeMapTexture_;
    ComPtr<ID3D11ShaderResourceView> routeMapSrv_;
    ComPtr<ID3D11SamplerState> wakeSampler_;
    ComPtr<ID3D11SamplerState> oceanSampler_;
    ComPtr<ID3D11SamplerState> routeSampler_;
    ComPtr<ID3D11RasterizerState> rasterState_;
    ComPtr<ID3D11DepthStencilState> depthState_;
    ComPtr<ID3D11DepthStencilState> transparentDepthState_;
    ComPtr<ID3D11BlendState> opaqueBlendState_;
    ComPtr<ID3D11BlendState> alphaBlendState_;

    BoatPreset preset_ = MakeOffshore47DeepVPreset();
    SimpleBoatSimulator simulator_{preset_.simulatorConfig};
    BoatHydroController hydro_;
    BoatInput input_;
    WaveAwareThrottleAssist throttleAssist_;
    BoatWaterVfxSystem waterVfx_{MakeCustomOceanBoatWaterVfxProfile()};
    CustomOceanPreset currentPreset_ = CustomOceanPreset::ApacheReference;
    CustomOceanSurface ocean_{MakeCustomOceanProfile(CustomOceanPreset::ApacheReference)};

    VisualMesh visualMesh_;
    VisualMesh palmMesh_;
    std::vector<Vertex> oceanVertices_;
    std::vector<std::uint32_t> oceanIndices_;
    std::vector<Vertex> surfDomainVertices_;
    std::vector<std::uint32_t> surfDomainIndices_;
    std::vector<Vertex> terrainVertices_;
    std::vector<std::uint32_t> terrainIndices_;
    std::vector<Vertex> mangroveRootVertices_;
    std::vector<std::uint32_t> mangroveRootIndices_;
    std::vector<Vertex> mangroveCanopyVertices_;
    std::vector<std::uint32_t> mangroveCanopyIndices_;
    std::vector<Vertex> palmVertices_;
    std::vector<std::uint32_t> palmIndices_;
    std::vector<MangroveInstance> mangroveRootInstances_;
    std::vector<MangroveInstance> mangroveCanopyInstances_;
    std::vector<MangroveInstance> palmInstances_;
    std::vector<Vertex> boatVertices_;
    std::vector<std::uint32_t> boatIndices_;
    std::vector<Vertex> sprayVertices_;
    std::vector<XMFLOAT4> wakeUpload_;
    std::vector<XMFLOAT4> routeCpuData_;
    XMFLOAT2 routeOriginXZ_ = XMFLOAT2(0.0f, 0.0f);
    XMFLOAT2 routeSizeMeters_ = XMFLOAT2(kRouteTileSizeMeters, kRouteTileSizeMeters);
    float routeDeepDepthMeters_ = kRouteDeepDepthMeters;
    bool routeMapEnabled_ = true;
    int wakeTextureResolution_ = 0;
    std::chrono::steady_clock::time_point lastFrameTime_{};
    float physicsAccumulator_ = 0.0f;
    float manualTrimOffset_ = 0.0f;
    float fpsTimer_ = 0.0f;
    int fpsFrames_ = 0;
    float fps_ = 0.0f;
    float wakeSplatDistance_ = 0.0f;
    float liveHullContact01_ = 0.0f;
    float liveHullAftContact01_ = 0.0f;
    float liveHullMidContact01_ = 0.0f;
    float liveHullForeContact01_ = 0.0f;
    float sustainedHullOneSeconds_ = 0.0f;
    bool squallDebugView_ = false;
    bool coastlineDebugView_ = false;
    bool screenshotRequested_ = false;
    std::uint32_t rngState_ = 0xB0475EEDu;

    CameraMode cameraMode_ = CameraMode::SideInspect;
    float cameraDistance_ = 24.0f;
    float cameraPitch_ = Radians(12.0f);
    float cameraYawOffset_ = Radians(152.0f);
    bool rightMouseDown_ = false;
    bool hasLastMouse_ = false;
    double lastMouseX_ = 0.0;
    double lastMouseY_ = 0.0;

    bool keyForward_ = false;
    bool keyReverse_ = false;
    bool keyLeft_ = false;
    bool keyRight_ = false;
    bool keyTrimUp_ = false;
    bool keyTrimDown_ = false;
    bool showWorldMap_ = false;
    bool staticWaterlineCalibration_ = false;
    bool autoThrottleman_ = false;
    int windMode_ = 0;

    XMMATRIX worldToClip_ = XMMatrixIdentity();
    Vec3 cameraPosition_ = Vec3(0.0f, 8.0f, -18.0f);
    std::string lastError_;
};

bool CustomOceanApp::Initialize(HINSTANCE instance) {
    WNDCLASSEXA wc{};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = &CustomOceanApp::StaticWndProc;
    wc.hInstance = instance;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = kWindowClassName;
    if (!RegisterClassExA(&wc)) {
        lastError_ = "RegisterClassExA failed";
        return false;
    }

    RECT rect{0, 0, kInitialWidth, kInitialHeight};
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);
    hwnd_ = CreateWindowExA(
        0,
        kWindowClassName,
        "ColaCowboy2 Custom Ocean",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        rect.right - rect.left,
        rect.bottom - rect.top,
        nullptr,
        nullptr,
        instance,
        this);
    if (!hwnd_) {
        lastError_ = "CreateWindowExA failed";
        return false;
    }

    if (!CreateDeviceResources() || !CreatePipeline() || !CreateSizeDependentResources()) {
        return false;
    }

    hydro_.SetParams(preset_.hydroParams);
    HullMesh physicsHull = LoadHullMeshFromObj(
        AssetRootPath() / "boats" / "meshy_model" / "boat_physics_hull.obj");
    if (physicsHull.vertices.empty() || physicsHull.indices.empty()) {
        physicsHull = MakePlaningMonohullHull(preset_.hullDimensions);
    }
    hydro_.SetHullMesh(physicsHull);
    visualMesh_ = LoadVisualMesh(
        AssetRootPath() / "boats" / "meshy_model" / "boat_visual_80s_textured.btm");
    if (!visualMesh_.IsValid()) {
        visualMesh_ = LoadVisualMesh(
            AssetRootPath() / "boats" / "meshy_model" / "boat_visual_80s_lod.bvm");
    }
    if (!visualMesh_.IsValid()) {
        visualMesh_ = LoadVisualMesh(
            AssetRootPath() / "boats" / "meshy_model" / "boat_visual_lod.bvm");
    }
    if (!CreateBoatVisualResources()) {
        return false;
    }

    oceanIndices_.reserve(static_cast<std::size_t>((kOceanGrid - 1) * (kOceanGrid - 1) * 6));
    for (int z = 0; z < kOceanGrid - 1; ++z) {
        for (int x = 0; x < kOceanGrid - 1; ++x) {
            const std::uint32_t i0 = static_cast<std::uint32_t>(z * kOceanGrid + x);
            const std::uint32_t i1 = i0 + 1;
            const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(kOceanGrid);
            const std::uint32_t i3 = i2 + 1;
            oceanIndices_.push_back(i0);
            oceanIndices_.push_back(i2);
            oceanIndices_.push_back(i1);
            oceanIndices_.push_back(i1);
            oceanIndices_.push_back(i2);
            oceanIndices_.push_back(i3);
        }
    }

    D3D11_BUFFER_DESC ibDesc{};
    ibDesc.ByteWidth = static_cast<UINT>(oceanIndices_.size() * sizeof(std::uint32_t));
    ibDesc.Usage = D3D11_USAGE_IMMUTABLE;
    ibDesc.BindFlags = D3D11_BIND_INDEX_BUFFER;
    D3D11_SUBRESOURCE_DATA ibData{};
    ibData.pSysMem = oceanIndices_.data();
    if (FAILED(device_->CreateBuffer(&ibDesc, &ibData, &oceanIndexBuffer_))) {
        lastError_ = "CreateBuffer failed for immutable ocean index buffer";
        return false;
    }

    BuildOceanVertices();
    UploadVertices(oceanVertexBuffer_.Get(), oceanVertices_);

    ResetBoat();
    ShowWindow(hwnd_, SW_SHOW);
    lastFrameTime_ = std::chrono::steady_clock::now();
    return true;
}

bool CustomOceanApp::CreateDeviceResources() {
    DXGI_SWAP_CHAIN_DESC swapDesc{};
    swapDesc.BufferCount = 2;
    swapDesc.BufferDesc.Width = width_;
    swapDesc.BufferDesc.Height = height_;
    swapDesc.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    swapDesc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    swapDesc.OutputWindow = hwnd_;
    swapDesc.SampleDesc.Count = 1;
    swapDesc.Windowed = TRUE;
    swapDesc.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

    const D3D_FEATURE_LEVEL featureLevels[] = {
        D3D_FEATURE_LEVEL_11_0,
        D3D_FEATURE_LEVEL_10_1,
        D3D_FEATURE_LEVEL_10_0,
    };
    D3D_FEATURE_LEVEL featureLevel{};
    UINT flags = 0;
#if defined(_DEBUG)
    flags |= D3D11_CREATE_DEVICE_DEBUG;
#endif
    HRESULT hr = D3D11CreateDeviceAndSwapChain(
        nullptr,
        D3D_DRIVER_TYPE_HARDWARE,
        nullptr,
        flags,
        featureLevels,
        static_cast<UINT>(std::size(featureLevels)),
        D3D11_SDK_VERSION,
        &swapDesc,
        &swapChain_,
        &device_,
        &featureLevel,
        &context_);
    if (FAILED(hr)) {
        hr = D3D11CreateDeviceAndSwapChain(
            nullptr,
            D3D_DRIVER_TYPE_HARDWARE,
            nullptr,
            0,
            featureLevels,
            static_cast<UINT>(std::size(featureLevels)),
            D3D11_SDK_VERSION,
            &swapDesc,
            &swapChain_,
            &device_,
            &featureLevel,
            &context_);
    }
    if (FAILED(hr)) {
        lastError_ = "D3D11CreateDeviceAndSwapChain failed";
        return false;
    }
    return true;
}

bool CustomOceanApp::CompileShader(const char* entryPoint, const char* target, ComPtr<ID3DBlob>& bytecode) {
    ComPtr<ID3DBlob> errors;
    const UINT flags = D3DCOMPILE_ENABLE_STRICTNESS;
    const std::string& shaderSource = SharedShaderSource();
    const HRESULT hr = D3DCompile(
        shaderSource.data(),
        shaderSource.size(),
        nullptr,
        nullptr,
        nullptr,
        entryPoint,
        target,
        flags,
        0,
        &bytecode,
        &errors);
    if (FAILED(hr)) {
        if (errors) {
            lastError_ = static_cast<const char*>(errors->GetBufferPointer());
            OutputDebugStringA(lastError_.c_str());
        } else {
            lastError_ = std::string("D3DCompile failed for ") + entryPoint;
        }
        return false;
    }
    return true;
}

bool CustomOceanApp::CreatePipeline() {
    ComPtr<ID3DBlob> boatVs;
    ComPtr<ID3DBlob> boatPs;
    ComPtr<ID3DBlob> sprayPs;
    ComPtr<ID3DBlob> seabedVs;
    ComPtr<ID3DBlob> seabedPs;
    ComPtr<ID3DBlob> terrainVs;
    ComPtr<ID3DBlob> terrainPs;
    ComPtr<ID3DBlob> mangroveVs;
    ComPtr<ID3DBlob> mangrovePs;
    ComPtr<ID3DBlob> oceanVs;
    ComPtr<ID3DBlob> surfDomainVs;
    ComPtr<ID3DBlob> oceanPs;
    ComPtr<ID3DBlob> postVs;
    ComPtr<ID3DBlob> postPs;
    ComPtr<ID3DBlob> minimapVs;
    ComPtr<ID3DBlob> minimapPs;
    if (!CompileShader("VSBoat", "vs_5_0", boatVs) ||
        !CompileShader("PSBoat", "ps_5_0", boatPs) ||
        !CompileShader("PSSpray", "ps_5_0", sprayPs) ||
        !CompileShader("VSSeabed", "vs_5_0", seabedVs) ||
        !CompileShader("PSSeabed", "ps_5_0", seabedPs) ||
        !CompileShader("VSTerrain", "vs_5_0", terrainVs) ||
        !CompileShader("PSTerrain", "ps_5_0", terrainPs) ||
        !CompileShader("VSMangrove", "vs_5_0", mangroveVs) ||
        !CompileShader("PSMangrove", "ps_5_0", mangrovePs) ||
        !CompileShader("VSOcean", "vs_5_0", oceanVs) ||
        !CompileShader("VSSurfDomain", "vs_5_0", surfDomainVs) ||
        !CompileShader("PSOcean", "ps_5_0", oceanPs) ||
        !CompileShader("VSFullscreen", "vs_5_0", postVs) ||
        !CompileShader("PSPostProcess", "ps_5_0", postPs) ||
        !CompileShader("VSMinimap", "vs_5_0", minimapVs) ||
        !CompileShader("PSMinimap", "ps_5_0", minimapPs)) {
        return false;
    }

    if (FAILED(device_->CreateVertexShader(boatVs->GetBufferPointer(), boatVs->GetBufferSize(), nullptr, &boatVertexShader_)) ||
        FAILED(device_->CreatePixelShader(boatPs->GetBufferPointer(), boatPs->GetBufferSize(), nullptr, &boatPixelShader_)) ||
        FAILED(device_->CreatePixelShader(sprayPs->GetBufferPointer(), sprayPs->GetBufferSize(), nullptr, &sprayPixelShader_)) ||
        FAILED(device_->CreateVertexShader(seabedVs->GetBufferPointer(), seabedVs->GetBufferSize(), nullptr, &seabedVertexShader_)) ||
        FAILED(device_->CreatePixelShader(seabedPs->GetBufferPointer(), seabedPs->GetBufferSize(), nullptr, &seabedPixelShader_)) ||
        FAILED(device_->CreateVertexShader(terrainVs->GetBufferPointer(), terrainVs->GetBufferSize(), nullptr, &terrainVertexShader_)) ||
        FAILED(device_->CreatePixelShader(terrainPs->GetBufferPointer(), terrainPs->GetBufferSize(), nullptr, &terrainPixelShader_)) ||
        FAILED(device_->CreateVertexShader(mangroveVs->GetBufferPointer(), mangroveVs->GetBufferSize(), nullptr, &mangroveVertexShader_)) ||
        FAILED(device_->CreatePixelShader(mangrovePs->GetBufferPointer(), mangrovePs->GetBufferSize(), nullptr, &mangrovePixelShader_)) ||
        FAILED(device_->CreateVertexShader(oceanVs->GetBufferPointer(), oceanVs->GetBufferSize(), nullptr, &oceanVertexShader_)) ||
        FAILED(device_->CreateVertexShader(surfDomainVs->GetBufferPointer(), surfDomainVs->GetBufferSize(), nullptr, &surfDomainVertexShader_)) ||
        FAILED(device_->CreatePixelShader(oceanPs->GetBufferPointer(), oceanPs->GetBufferSize(), nullptr, &oceanPixelShader_)) ||
        FAILED(device_->CreateVertexShader(postVs->GetBufferPointer(), postVs->GetBufferSize(), nullptr, &postVertexShader_)) ||
        FAILED(device_->CreatePixelShader(postPs->GetBufferPointer(), postPs->GetBufferSize(), nullptr, &postPixelShader_)) ||
        FAILED(device_->CreateVertexShader(minimapVs->GetBufferPointer(), minimapVs->GetBufferSize(), nullptr, &minimapVertexShader_)) ||
        FAILED(device_->CreatePixelShader(minimapPs->GetBufferPointer(), minimapPs->GetBufferSize(), nullptr, &minimapPixelShader_))) {
        lastError_ = "CreateVertexShader or CreatePixelShader failed";
        return false;
    }

    const D3D11_INPUT_ELEMENT_DESC layout[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"COLOR", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 24, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 40, D3D11_INPUT_PER_VERTEX_DATA, 0},
    };
    if (FAILED(device_->CreateInputLayout(
            layout,
            static_cast<UINT>(std::size(layout)),
            boatVs->GetBufferPointer(),
            boatVs->GetBufferSize(),
            &inputLayout_))) {
        lastError_ = "CreateInputLayout failed";
        return false;
    }

    const D3D11_INPUT_ELEMENT_DESC mangroveLayout[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"COLOR", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 24, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 40, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"TEXCOORD", 1, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 0, D3D11_INPUT_PER_INSTANCE_DATA, 1},
        {"TEXCOORD", 2, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 16, D3D11_INPUT_PER_INSTANCE_DATA, 1},
        {"TEXCOORD", 3, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 32, D3D11_INPUT_PER_INSTANCE_DATA, 1},
        {"TEXCOORD", 4, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 48, D3D11_INPUT_PER_INSTANCE_DATA, 1},
        {"TEXCOORD", 5, DXGI_FORMAT_R32G32B32A32_FLOAT, 1, 64, D3D11_INPUT_PER_INSTANCE_DATA, 1},
    };
    if (FAILED(device_->CreateInputLayout(
            mangroveLayout,
            static_cast<UINT>(std::size(mangroveLayout)),
            mangroveVs->GetBufferPointer(),
            mangroveVs->GetBufferSize(),
            &mangroveInputLayout_))) {
        lastError_ = "CreateInputLayout failed for mangrove instances";
        return false;
    }

    D3D11_BUFFER_DESC cbDesc{};
    cbDesc.ByteWidth = sizeof(FrameConstants);
    cbDesc.Usage = D3D11_USAGE_DYNAMIC;
    cbDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    cbDesc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(device_->CreateBuffer(&cbDesc, nullptr, &constantsBuffer_))) {
        lastError_ = "CreateBuffer failed for frame constants";
        return false;
    }

    cbDesc.ByteWidth = sizeof(OceanConstants);
    if (FAILED(device_->CreateBuffer(&cbDesc, nullptr, &oceanConstantsBuffer_))) {
        lastError_ = "CreateBuffer failed for ocean constants";
        return false;
    }

    cbDesc.ByteWidth = sizeof(MinimapConstants);
    if (FAILED(device_->CreateBuffer(&cbDesc, nullptr, &minimapConstantsBuffer_))) {
        lastError_ = "CreateBuffer failed for minimap constants";
        return false;
    }

    if (!CreateDynamicBuffer(static_cast<std::uint32_t>(kOceanGrid * kOceanGrid * sizeof(Vertex)), oceanVertexBuffer_) ||
        !CreateDynamicBuffer(kMaxBoatVertices * sizeof(Vertex), boatVertexBuffer_) ||
        !CreateDynamicBuffer(kMaxSprayVertices * sizeof(Vertex), sprayVertexBuffer_)) {
        lastError_ = "CreateBuffer failed for dynamic vertex buffers";
        return false;
    }

    D3D11_SAMPLER_DESC samplerDesc{};
    samplerDesc.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    samplerDesc.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
    samplerDesc.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
    samplerDesc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    samplerDesc.MaxLOD = D3D11_FLOAT32_MAX;
    if (FAILED(device_->CreateSamplerState(&samplerDesc, &wakeSampler_))) {
        lastError_ = "CreateSamplerState failed for wake texture";
        return false;
    }
    if (FAILED(device_->CreateSamplerState(&samplerDesc, &routeSampler_))) {
        lastError_ = "CreateSamplerState failed for route map texture";
        return false;
    }
    samplerDesc.AddressU = D3D11_TEXTURE_ADDRESS_WRAP;
    samplerDesc.AddressV = D3D11_TEXTURE_ADDRESS_WRAP;
    samplerDesc.AddressW = D3D11_TEXTURE_ADDRESS_WRAP;
    if (FAILED(device_->CreateSamplerState(&samplerDesc, &oceanSampler_))) {
        lastError_ = "CreateSamplerState failed for ocean normal texture";
        return false;
    }

    if (!CreateOceanNormalMap()) {
        return false;
    }
    if (!CreateSandDetailTexture()) {
        return false;
    }
    if (!CreateRouteMapTexture()) {
        return false;
    }
    if (!BuildTerrainMesh()) {
        return false;
    }
    if (!BuildSurfDomainMesh()) {
        return false;
    }
    if (!BuildMangroveSystem()) {
        return false;
    }

    D3D11_RASTERIZER_DESC rsDesc{};
    rsDesc.FillMode = D3D11_FILL_SOLID;
    rsDesc.CullMode = D3D11_CULL_NONE;
    rsDesc.DepthClipEnable = TRUE;
    if (FAILED(device_->CreateRasterizerState(&rsDesc, &rasterState_))) {
        lastError_ = "CreateRasterizerState failed";
        return false;
    }

    D3D11_DEPTH_STENCIL_DESC dsDesc{};
    dsDesc.DepthEnable = TRUE;
    dsDesc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    dsDesc.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    if (FAILED(device_->CreateDepthStencilState(&dsDesc, &depthState_))) {
        lastError_ = "CreateDepthStencilState failed";
        return false;
    }
    dsDesc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    if (FAILED(device_->CreateDepthStencilState(&dsDesc, &transparentDepthState_))) {
        lastError_ = "CreateDepthStencilState failed for transparent pass";
        return false;
    }

    D3D11_BLEND_DESC opaque{};
    opaque.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(device_->CreateBlendState(&opaque, &opaqueBlendState_))) {
        lastError_ = "CreateBlendState failed for opaque state";
        return false;
    }

    D3D11_BLEND_DESC alpha{};
    alpha.RenderTarget[0].BlendEnable = TRUE;
    alpha.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
    alpha.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    alpha.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
    alpha.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
    alpha.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
    alpha.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
    alpha.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(device_->CreateBlendState(&alpha, &alphaBlendState_))) {
        lastError_ = "CreateBlendState failed for alpha state";
        return false;
    }

    return true;
}

bool CustomOceanApp::CreateBoatVisualResources() {
    boatIndices_.clear();
    boatIndexBuffer_.Reset();
    boatTextureSrv_.Reset();

    if (visualMesh_.IsValid()) {
        if (visualMesh_.vertices.size() > kMaxBoatVertices) {
            std::ostringstream message;
            message << "Boat visual mesh has " << visualMesh_.vertices.size()
                    << " vertices; maximum is " << kMaxBoatVertices;
            lastError_ = message.str();
            return false;
        }

        boatIndices_.reserve(visualMesh_.triangles.size() * 3u);
        for (const VisualTriangle& tri : visualMesh_.triangles) {
            boatIndices_.push_back(tri.a);
            boatIndices_.push_back(tri.b);
            boatIndices_.push_back(tri.c);
        }

        if (!boatIndices_.empty()) {
            D3D11_BUFFER_DESC ibDesc{};
            ibDesc.ByteWidth = static_cast<UINT>(boatIndices_.size() * sizeof(std::uint32_t));
            ibDesc.Usage = D3D11_USAGE_IMMUTABLE;
            ibDesc.BindFlags = D3D11_BIND_INDEX_BUFFER;

            D3D11_SUBRESOURCE_DATA ibData{};
            ibData.pSysMem = boatIndices_.data();
            if (FAILED(device_->CreateBuffer(&ibDesc, &ibData, &boatIndexBuffer_))) {
                lastError_ = "CreateBuffer failed for immutable boat index buffer";
                return false;
            }
        }

        if (!visualMesh_.texturePath.empty()) {
            std::string textureError;
            if (!LoadPpmTexture(device_.Get(), visualMesh_.texturePath, boatTextureSrv_, textureError)) {
                OutputDebugStringA(textureError.c_str());
                OutputDebugStringA("\n");
            }
        }
    }

    if (!boatTextureSrv_ &&
        !CreateSolidColorTexture(device_.Get(), 255, 255, 255, 255, boatTextureSrv_)) {
        lastError_ = "CreateTexture2D failed for fallback boat texture";
        return false;
    }

    return true;
}

bool CustomOceanApp::CreateOceanNormalMap() {
    std::vector<std::uint32_t> texels(
        static_cast<std::size_t>(kOceanNormalMapSize * kOceanNormalMapSize));

    struct NormalWave {
        int x;
        int y;
        float amplitude;
        float phase;
    };
    std::vector<NormalWave> waves;
    waves.reserve(40);
    std::uint32_t normalState = 0x5EA51DEu;
    for (int i = 0; i < 40; ++i) {
        const int band = i / 10;
        const int maxFrequency = band == 0 ? 7 : band == 1 ? 14 : band == 2 ? 24 : 38;
        int fx = 1 + static_cast<int>(Random01(normalState) * static_cast<float>(maxFrequency));
        int fy = 1 + static_cast<int>(Random01(normalState) * static_cast<float>(maxFrequency));
        if (Random01(normalState) < 0.5f) {
            fx = -fx;
        }
        if (Random01(normalState) < 0.5f) {
            fy = -fy;
        }
        const float frequency = std::sqrt(static_cast<float>(fx * fx + fy * fy));
        const float bandScale = band == 0 ? 0.105f : band == 1 ? 0.074f : band == 2 ? 0.052f : 0.036f;
        waves.push_back(NormalWave{
            fx,
            fy,
            bandScale * (0.72f + 0.56f * Random01(normalState)) / std::max(frequency, 1.0f),
            Random01(normalState) * kTwoPi});
    }

    for (int y = 0; y < kOceanNormalMapSize; ++y) {
        for (int x = 0; x < kOceanNormalMapSize; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(kOceanNormalMapSize);
            const float v = static_cast<float>(y) / static_cast<float>(kOceanNormalMapSize);
            float dhdu = 0.0f;
            float dhdv = 0.0f;
            for (const NormalWave& wave : waves) {
                const float theta =
                    kTwoPi * (static_cast<float>(wave.x) * u + static_cast<float>(wave.y) * v) +
                    wave.phase;
                const float c = std::cos(theta);
                dhdu += wave.amplitude * kTwoPi * static_cast<float>(wave.x) * c;
                dhdv += wave.amplitude * kTwoPi * static_cast<float>(wave.y) * c;
            }

            const Vec3 n = NormalizeOr(Vec3(-dhdu * 0.085f, 1.0f, -dhdv * 0.085f), Vec3::Up());
            const auto pack = [](float value) -> std::uint32_t {
                const float scaled = Saturate(value * 0.5f + 0.5f) * 255.0f + 0.5f;
                return static_cast<std::uint32_t>(scaled);
            };
            const std::uint32_t r = pack(n.x);
            const std::uint32_t g = pack(n.y);
            const std::uint32_t b = pack(n.z);
            texels[static_cast<std::size_t>(y * kOceanNormalMapSize + x)] =
                r | (g << 8u) | (b << 16u) | (255u << 24u);
        }
    }

    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = kOceanNormalMapSize;
    desc.Height = kOceanNormalMapSize;
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    desc.SampleDesc.Count = 1;
    desc.Usage = D3D11_USAGE_IMMUTABLE;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;

    D3D11_SUBRESOURCE_DATA data{};
    data.pSysMem = texels.data();
    data.SysMemPitch = kOceanNormalMapSize * sizeof(std::uint32_t);
    if (FAILED(device_->CreateTexture2D(&desc, &data, &oceanNormalTexture_))) {
        lastError_ = "CreateTexture2D failed for ocean normal texture";
        return false;
    }

    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc{};
    srvDesc.Format = desc.Format;
    srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    srvDesc.Texture2D.MipLevels = 1;
    if (FAILED(device_->CreateShaderResourceView(
            oceanNormalTexture_.Get(),
            &srvDesc,
            &oceanNormalSrv_))) {
        lastError_ = "CreateShaderResourceView failed for ocean normal texture";
        oceanNormalTexture_.Reset();
        return false;
    }

    return true;
}

bool CustomOceanApp::CreateSandDetailTexture() {
    std::vector<std::uint32_t> texels(
        static_cast<std::size_t>(kSandDetailMapSize * kSandDetailMapSize));

    struct SandWave {
        int x;
        int y;
        float amplitude;
        float phase;
    };

    std::vector<SandWave> waves;
    waves.reserve(52);
    std::uint32_t sandState = 0x5A9D2B11u;
    for (int i = 0; i < 52; ++i) {
        const int band = i / 13;
        const int maxFrequency = band == 0 ? 9 : band == 1 ? 21 : band == 2 ? 46 : 92;
        int fx = 1 + static_cast<int>(Random01(sandState) * static_cast<float>(maxFrequency));
        int fy = 1 + static_cast<int>(Random01(sandState) * static_cast<float>(maxFrequency));
        if (Random01(sandState) < 0.5f) {
            fx = -fx;
        }
        if (Random01(sandState) < 0.5f) {
            fy = -fy;
        }
        const float frequency = std::sqrt(static_cast<float>(fx * fx + fy * fy));
        const float bandScale =
            band == 0 ? 0.042f :
            band == 1 ? 0.026f :
            band == 2 ? 0.015f :
            0.0075f;
        waves.push_back(SandWave{
            fx,
            fy,
            bandScale * (0.70f + 0.60f * Random01(sandState)) / std::max(frequency, 1.0f),
            Random01(sandState) * kTwoPi});
    }

    const auto pack01 = [](float value) -> std::uint32_t {
        return static_cast<std::uint32_t>(Saturate(value) * 255.0f + 0.5f);
    };
    const auto packSigned = [](float value) -> std::uint32_t {
        return static_cast<std::uint32_t>(Saturate(value * 0.5f + 0.5f) * 255.0f + 0.5f);
    };

    for (int y = 0; y < kSandDetailMapSize; ++y) {
        for (int x = 0; x < kSandDetailMapSize; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(kSandDetailMapSize);
            const float v = static_cast<float>(y) / static_cast<float>(kSandDetailMapSize);
            float height = 0.0f;
            float dhdu = 0.0f;
            float dhdv = 0.0f;
            for (const SandWave& wave : waves) {
                const float theta =
                    kTwoPi * (static_cast<float>(wave.x) * u + static_cast<float>(wave.y) * v) +
                    wave.phase;
                const float s = std::sin(theta);
                const float c = std::cos(theta);
                height += wave.amplitude * s;
                dhdu += wave.amplitude * kTwoPi * static_cast<float>(wave.x) * c;
                dhdv += wave.amplitude * kTwoPi * static_cast<float>(wave.y) * c;
            }

            const float cellular =
                Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y), 91u) * 0.62f +
                Hash01(static_cast<std::uint32_t>(x / 3), static_cast<std::uint32_t>(y / 3), 92u) * 0.38f;
            const float fineGrain =
                0.5f +
                0.5f * std::sin(u * kTwoPi * 173.0f + v * kTwoPi * 41.0f + cellular * 5.7f);
            const float shellFleck =
                SmoothStep(0.965f, 0.996f, cellular) *
                (0.72f + 0.28f * fineGrain);
            const float albedo =
                Saturate(0.48f + height * 2.15f + fineGrain * 0.18f + shellFleck * 0.34f);
            const float roughness =
                Saturate(0.58f + (1.0f - fineGrain) * 0.22f - shellFleck * 0.18f + std::abs(height) * 0.80f);
            const float slopeX = Clamp(dhdu * 0.018f, -1.0f, 1.0f);
            const float slopeY = Clamp(dhdv * 0.018f, -1.0f, 1.0f);

            const std::uint32_t r = packSigned(slopeX);
            const std::uint32_t g = packSigned(slopeY);
            const std::uint32_t b = pack01(albedo);
            const std::uint32_t a = pack01(roughness);
            texels[static_cast<std::size_t>(y * kSandDetailMapSize + x)] =
                r | (g << 8u) | (b << 16u) | (a << 24u);
        }
    }

    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = kSandDetailMapSize;
    desc.Height = kSandDetailMapSize;
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    desc.SampleDesc.Count = 1;
    desc.Usage = D3D11_USAGE_IMMUTABLE;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;

    D3D11_SUBRESOURCE_DATA data{};
    data.pSysMem = texels.data();
    data.SysMemPitch = kSandDetailMapSize * sizeof(std::uint32_t);
    if (FAILED(device_->CreateTexture2D(&desc, &data, &sandDetailTexture_))) {
        lastError_ = "CreateTexture2D failed for sand detail texture";
        return false;
    }

    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc{};
    srvDesc.Format = desc.Format;
    srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    srvDesc.Texture2D.MipLevels = 1;
    if (FAILED(device_->CreateShaderResourceView(
            sandDetailTexture_.Get(),
            &srvDesc,
            &sandDetailSrv_))) {
        lastError_ = "CreateShaderResourceView failed for sand detail texture";
        sandDetailTexture_.Reset();
        return false;
    }

    return true;
}

bool CustomOceanApp::CreateRouteMapTexture() {
    routeCpuData_.assign(static_cast<std::size_t>(kRouteMapSize * kRouteMapSize), XMFLOAT4());
    for (int y = 0; y < kRouteMapSize; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(kRouteMapSize - 1);
        const float worldZ = (v - 0.5f) * kRouteTileSizeMeters;
        for (int x = 0; x < kRouteMapSize; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(kRouteMapSize - 1);
            const float worldX = (u - 0.5f) * kRouteTileSizeMeters;

            const float islandX = worldX;
            const float islandZ = worldZ - 760.0f;
            const float islandYaw = Radians(-7.0f);
            const float c = std::cos(islandYaw);
            const float s = std::sin(islandYaw);
            const float localX = islandX * c + islandZ * s;
            const float localZ = -islandX * s + islandZ * c;
            const float majorRadius = 930.0f;
            const float minorRadius = 600.0f;
            const float normX = localX / majorRadius;
            const float normZ = localZ / minorRadius;
            const float islandNorm = std::sqrt(normX * normX + normZ * normZ);
            const float islandAngle = std::atan2(normZ, normX);
            const float stormRidgeNoise =
                0.5f + 0.5f * std::sin(worldX * 0.010f + worldZ * -0.013f + std::sin(worldZ * 0.004f) * 1.6f);
            const float fineShoreNoise =
                std::sin(worldX * 0.020f + worldZ * 0.017f) * 0.030f +
                std::sin(worldX * -0.034f + worldZ * 0.027f + 1.8f) * 0.018f;
            float boundary =
                1.0f +
                std::sin(islandAngle * 2.0f + 0.55f) * 0.065f +
                std::sin(islandAngle * 3.0f - 1.20f) * 0.045f +
                std::sin(islandAngle * 6.0f + 2.40f) * 0.025f +
                fineShoreNoise;
            boundary += AngularLobe(islandAngle, Radians(18.0f), 0.28f, 0.20f) * 0.11f;
            boundary -= AngularLobe(islandAngle, Radians(96.0f), 0.32f, 0.22f) * 0.15f;
            boundary -= AngularLobe(islandAngle, Radians(-55.0f), 0.24f, 0.18f) * 0.10f;

            const float islandDistanceMeters =
                (boundary - islandNorm) *
                (minorRadius * (0.78f + 0.22f * std::abs(std::cos(islandAngle))));
            float signedShoreDistanceMeters = islandDistanceMeters;

            const float offshoreMeters = std::max(-signedShoreDistanceMeters, 0.0f);
            const float reefFlat = 1.0f - SmoothStep(80.0f, 520.0f, offshoreMeters);
            const float nearshore = 1.0f - SmoothStep(0.0f, 190.0f, offshoreMeters);
            const float channelNoise =
                0.5f + 0.5f * std::sin(worldX * 0.0062f + worldZ * 0.0038f + std::sin(worldZ * 0.0043f) * 1.2f);
            const float channelCut =
                SmoothStep(0.58f, 0.88f, channelNoise) *
                (1.0f - SmoothStep(220.0f, 520.0f, offshoreMeters));

            float waterDepth = kRouteDeepDepthMeters;
            const float bankDepth = 0.40f + offshoreMeters * 0.010f + channelCut * 2.4f;
            waterDepth = waterDepth + (bankDepth - waterDepth) * reefFlat;
            waterDepth = waterDepth + (0.10f - waterDepth) * nearshore;
            waterDepth = Clamp(waterDepth, 0.03f, kRouteDeepDepthMeters);

            const float dryLand = SmoothStep(0.0f, 46.0f, signedShoreDistanceMeters);
            const float shoreBand = 1.0f - SmoothStep(0.0f, 14.0f, std::abs(signedShoreDistanceMeters));
            const float surfBand =
                SmoothStep(-54.0f, -12.0f, signedShoreDistanceMeters) *
                (1.0f - SmoothStep(2.5f, 9.0f, signedShoreDistanceMeters));
            const float duneEnvelope =
                dryLand *
                SmoothStep(22.0f, 150.0f, signedShoreDistanceMeters) *
                (1.0f - SmoothStep(620.0f, 900.0f, signedShoreDistanceMeters));
            const float duneUndulation =
                duneEnvelope *
                (std::sin(localX * 0.018f + localZ * 0.006f + stormRidgeNoise * 2.8f) * 0.14f +
                 std::sin(localX * -0.009f + localZ * 0.021f + 1.7f) * 0.075f +
                 std::sin(worldX * 0.043f + worldZ * -0.031f + 0.4f) * 0.032f);
            const float duneRidge =
                0.52f +
                SmoothStep(35.0f, 190.0f, signedShoreDistanceMeters) * 0.74f +
                stormRidgeNoise * 0.18f;
            const float wetSlopeHeight = signedShoreDistanceMeters * 0.0125f;
            const float inlandHeight =
                std::min(
                    0.05f + signedShoreDistanceMeters * 0.0085f + duneUndulation,
                    duneRidge);
            const float terrainHeightRelativeToSeaMeters =
                signedShoreDistanceMeters > 0.0f
                    ? Clamp(inlandHeight, 0.02f, duneRidge)
                    : Clamp(wetSlopeHeight, -waterDepth, -0.03f);
            const float materialBlend = Saturate(0.56f + dryLand * 0.34f + shoreBand * 0.18f - reefFlat * 0.12f);
            const float foamWetnessMask =
                Saturate(std::max(shoreBand * 0.72f, surfBand));

            routeCpuData_[static_cast<std::size_t>(y * kRouteMapSize + x)] =
                XMFLOAT4(
                    terrainHeightRelativeToSeaMeters,
                    signedShoreDistanceMeters,
                    materialBlend,
                    foamWetnessMask);
        }
    }

    routeOriginXZ_ = XMFLOAT2(0.0f, 0.0f);
    routeSizeMeters_ = XMFLOAT2(kRouteTileSizeMeters, kRouteTileSizeMeters);
    routeDeepDepthMeters_ = kRouteDeepDepthMeters;
    routeMapEnabled_ = true;

    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = kRouteMapSize;
    desc.Height = kRouteMapSize;
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
    desc.SampleDesc.Count = 1;
    desc.Usage = D3D11_USAGE_IMMUTABLE;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;

    D3D11_SUBRESOURCE_DATA data{};
    data.pSysMem = routeCpuData_.data();
    data.SysMemPitch = kRouteMapSize * sizeof(XMFLOAT4);
    if (FAILED(device_->CreateTexture2D(&desc, &data, &routeMapTexture_))) {
        lastError_ = "CreateTexture2D failed for route map texture";
        return false;
    }

    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc{};
    srvDesc.Format = desc.Format;
    srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    srvDesc.Texture2D.MipLevels = 1;
    if (FAILED(device_->CreateShaderResourceView(routeMapTexture_.Get(), &srvDesc, &routeMapSrv_))) {
        lastError_ = "CreateShaderResourceView failed for route map texture";
        routeMapTexture_.Reset();
        return false;
    }

    return true;
}

bool CustomOceanApp::BuildTerrainMesh() {
    terrainVertices_.clear();
    terrainIndices_.clear();
    terrainVertexBuffer_.Reset();
    terrainIndexBuffer_.Reset();

    if (!routeMapEnabled_ ||
        routeCpuData_.size() != static_cast<std::size_t>(kRouteMapSize * kRouteMapSize) ||
        routeSizeMeters_.x <= 0.0f ||
        routeSizeMeters_.y <= 0.0f) {
        return true;
    }

    const int grid = kTerrainGrid;
    const float dx = routeSizeMeters_.x / static_cast<float>(grid - 1);
    const float dz = routeSizeMeters_.y / static_cast<float>(grid - 1);
    const Vec3 dampSand(0.78f, 0.74f, 0.66f);
    const Vec3 drySand(0.91f, 0.89f, 0.82f);

    std::vector<float> heights(static_cast<std::size_t>(grid * grid), 0.0f);
    std::vector<float> shoreDistances(static_cast<std::size_t>(grid * grid), -10000.0f);
    std::vector<Vec3> colors(static_cast<std::size_t>(grid * grid), drySand);
    const auto index = [grid](int x, int z) {
        return static_cast<std::size_t>(z * grid + x);
    };

    for (int z = 0; z < grid; ++z) {
        const float v = static_cast<float>(z) / static_cast<float>(grid - 1);
        const float worldZ = routeOriginXZ_.y + (v - 0.5f) * routeSizeMeters_.y;
        for (int x = 0; x < grid; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(grid - 1);
            const float worldX = routeOriginXZ_.x + (u - 0.5f) * routeSizeMeters_.x;
            const RouteSampleCpu sample = SampleRouteCpu(Vec3(worldX, 0.0f, worldZ));
            const float height = sample.valid
                ? sample.terrainHeightRelativeToSeaMeters
                : -routeDeepDepthMeters_;
            const float shoreDistance = sample.valid
                ? sample.signedShoreDistanceMeters
                : -10000.0f;
            const float colorNoise =
                0.90f +
                0.075f * std::sin(worldX * 0.021f + worldZ * 0.015f) +
                0.050f * std::sin(worldX * -0.053f + worldZ * 0.047f + 1.9f);
            const float dryBlend = SmoothStep(0.02f, 0.62f, height);
            const float wetBlend = 1.0f - SmoothStep(0.0f, 0.20f, std::abs(height));
            const Vec3 sand = dampSand * (1.0f - dryBlend) + drySand * dryBlend;
            const Vec3 color(
                Saturate(sand.x * colorNoise * (1.0f - wetBlend * 0.10f)),
                Saturate(sand.y * colorNoise * (1.0f - wetBlend * 0.08f)),
                Saturate(sand.z * colorNoise * (1.0f + wetBlend * 0.03f)));

            heights[index(x, z)] = height;
            shoreDistances[index(x, z)] = shoreDistance;
            colors[index(x, z)] = color;
        }
    }

    terrainVertices_.reserve(static_cast<std::size_t>(grid * grid));
    for (int z = 0; z < grid; ++z) {
        const float v = static_cast<float>(z) / static_cast<float>(grid - 1);
        const float worldZ = routeOriginXZ_.y + (v - 0.5f) * routeSizeMeters_.y;
        for (int x = 0; x < grid; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(grid - 1);
            const float worldX = routeOriginXZ_.x + (u - 0.5f) * routeSizeMeters_.x;
            const int x0 = std::max(x - 1, 0);
            const int x1 = std::min(x + 1, grid - 1);
            const int z0 = std::max(z - 1, 0);
            const int z1 = std::min(z + 1, grid - 1);
            const Vec3 tangentX(
                static_cast<float>(x1 - x0) * dx,
                heights[index(x1, z)] - heights[index(x0, z)],
                0.0f);
            const Vec3 tangentZ(
                0.0f,
                heights[index(x, z1)] - heights[index(x, z0)],
                static_cast<float>(z1 - z0) * dz);
            const Vec3 normal = NormalizeOr(Cross(tangentZ, tangentX), Vec3::Up());
            const Vec3 color = colors[index(x, z)];

            terrainVertices_.push_back(Vertex{
                worldX,
                heights[index(x, z)],
                worldZ,
                normal.x,
                normal.y,
                normal.z,
                color.x,
                color.y,
                color.z,
                1.0f,
                u,
                v});
        }
    }

    terrainIndices_.reserve(static_cast<std::size_t>((grid - 1) * (grid - 1) * 6));
    for (int z = 0; z < grid - 1; ++z) {
        for (int x = 0; x < grid - 1; ++x) {
            const std::uint32_t i0 = static_cast<std::uint32_t>(index(x, z));
            const std::uint32_t i1 = static_cast<std::uint32_t>(index(x + 1, z));
            const std::uint32_t i2 = static_cast<std::uint32_t>(index(x, z + 1));
            const std::uint32_t i3 = static_cast<std::uint32_t>(index(x + 1, z + 1));
            const float maxShoreDistance = std::max(
                std::max(shoreDistances[static_cast<std::size_t>(i0)], shoreDistances[static_cast<std::size_t>(i1)]),
                std::max(shoreDistances[static_cast<std::size_t>(i2)], shoreDistances[static_cast<std::size_t>(i3)]));
            if (maxShoreDistance <= -24.0f) {
                continue;
            }

            terrainIndices_.push_back(i0);
            terrainIndices_.push_back(i2);
            terrainIndices_.push_back(i1);
            terrainIndices_.push_back(i1);
            terrainIndices_.push_back(i2);
            terrainIndices_.push_back(i3);
        }
    }

    if (terrainVertices_.empty() || terrainIndices_.empty()) {
        return true;
    }

    D3D11_BUFFER_DESC vbDesc{};
    vbDesc.ByteWidth = static_cast<UINT>(terrainVertices_.size() * sizeof(Vertex));
    vbDesc.Usage = D3D11_USAGE_IMMUTABLE;
    vbDesc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    D3D11_SUBRESOURCE_DATA vbData{};
    vbData.pSysMem = terrainVertices_.data();
    if (FAILED(device_->CreateBuffer(&vbDesc, &vbData, &terrainVertexBuffer_))) {
        lastError_ = "CreateBuffer failed for immutable terrain vertex buffer";
        return false;
    }

    D3D11_BUFFER_DESC ibDesc{};
    ibDesc.ByteWidth = static_cast<UINT>(terrainIndices_.size() * sizeof(std::uint32_t));
    ibDesc.Usage = D3D11_USAGE_IMMUTABLE;
    ibDesc.BindFlags = D3D11_BIND_INDEX_BUFFER;
    D3D11_SUBRESOURCE_DATA ibData{};
    ibData.pSysMem = terrainIndices_.data();
    if (FAILED(device_->CreateBuffer(&ibDesc, &ibData, &terrainIndexBuffer_))) {
        lastError_ = "CreateBuffer failed for immutable terrain index buffer";
        return false;
    }

    return true;
}

bool CustomOceanApp::BuildSurfDomainMesh() {
    // FEATURE: Coastline/StationarySurfDomain
    // Build a stationary world-space surf band. This is separate from the
    // boat-centered kOceanGrid so future breakers cannot inherit boat speed.
    surfDomainVertices_.clear();
    surfDomainIndices_.clear();
    surfDomainVertexBuffer_.Reset();
    surfDomainIndexBuffer_.Reset();

    if (!routeMapEnabled_ ||
        routeCpuData_.size() != static_cast<std::size_t>(kRouteMapSize * kRouteMapSize) ||
        routeSizeMeters_.x <= 0.0f ||
        routeSizeMeters_.y <= 0.0f) {
        return true;
    }

    const int grid = kSurfDomainGrid;
    const float dx = routeSizeMeters_.x / static_cast<float>(grid - 1);
    const float dz = routeSizeMeters_.y / static_cast<float>(grid - 1);
    const auto sourceIndex = [grid](int x, int z) {
        return static_cast<std::size_t>(z * grid + x);
    };

    std::vector<float> depths(static_cast<std::size_t>(grid * grid), kRouteDeepDepthMeters);
    std::vector<float> shoreDistances(static_cast<std::size_t>(grid * grid), -10000.0f);
    std::vector<std::uint8_t> valid(static_cast<std::size_t>(grid * grid), 0u);
    for (int z = 0; z < grid; ++z) {
        const float v = static_cast<float>(z) / static_cast<float>(grid - 1);
        const float worldZ = routeOriginXZ_.y + (v - 0.5f) * routeSizeMeters_.y;
        for (int x = 0; x < grid; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(grid - 1);
            const float worldX = routeOriginXZ_.x + (u - 0.5f) * routeSizeMeters_.x;
            const RouteSampleCpu sample = SampleRouteCpu(Vec3(worldX, 0.0f, worldZ));
            const std::size_t idx = sourceIndex(x, z);
            valid[idx] = sample.valid ? 1u : 0u;
            depths[idx] = sample.valid ? sample.derivedWaterDepthMeters : kRouteDeepDepthMeters;
            shoreDistances[idx] = sample.valid ? sample.signedShoreDistanceMeters : -10000.0f;
        }
    }

    // Solve well outside the visible breaker ribbon so energy enters in water
    // deep enough for finite-depth dispersion and shoaling to be meaningful.
    constexpr int kProfileBins = 1024;
    constexpr float kProfileMinS = -1200.0f;
    constexpr float kProfileMaxS = 12.0f;
    constexpr float kProfileRange = kProfileMaxS - kProfileMinS;
    constexpr float kProfileBinWidth = kProfileRange / static_cast<float>(kProfileBins - 1);
    std::array<float, kProfileBins> depthSum{};
    std::array<float, kProfileBins> depthWeight{};
    for (std::size_t i = 0; i < depths.size(); ++i) {
        if (!valid[i]) {
            continue;
        }
        const float s = shoreDistances[i];
        if (s < kProfileMinS || s > kProfileMaxS) {
            continue;
        }
        const int bin = std::clamp(
            static_cast<int>((s - kProfileMinS) / kProfileRange * static_cast<float>(kProfileBins - 1)),
            0,
            kProfileBins - 1);
        depthSum[static_cast<std::size_t>(bin)] += depths[i];
        depthWeight[static_cast<std::size_t>(bin)] += 1.0f;
    }

    std::vector<NearShoreCrossShorePoint> crossShoreProfile;
    crossShoreProfile.reserve(kProfileBins);
    for (int i = 0; i < kProfileBins; ++i) {
        const float s = kProfileMinS + static_cast<float>(i) * kProfileBinWidth;
        const float fallbackDepth = Clamp(-s * 0.0125f, 0.03f, routeDeepDepthMeters_);
        const float avgDepth =
            depthWeight[static_cast<std::size_t>(i)] > 0.0f
                ? depthSum[static_cast<std::size_t>(i)] / depthWeight[static_cast<std::size_t>(i)]
                : fallbackDepth;
        crossShoreProfile.push_back(NearShoreCrossShorePoint{s, avgDepth});
    }

    const CustomOceanProfile& oceanProfile = ocean_.GetProfile();
    NearShoreWaveProfile nearShoreProfile;
    nearShoreProfile.gravity = oceanProfile.gravity;
    const bool ownsRouteSurf =
        oceanProfile.appearance.appearance == CustomOceanAppearance::KeyWestSandFlats ||
        currentPreset_ == CustomOceanPreset::ApacheReference;
    nearShoreProfile.significantWaveHeight =
        ownsRouteSurf
            ? std::sqrt(
                  oceanProfile.significantWaveHeight * oceanProfile.significantWaveHeight +
                  oceanProfile.swellHeight * oceanProfile.swellHeight)
            : 0.0f;
    nearShoreProfile.peakPeriodSeconds =
        oceanProfile.swellHeight > 0.05f
            ? std::sqrt(
                  kTwoPi * std::max(oceanProfile.swellWavelength, 1.0f) /
                  std::max(oceanProfile.gravity, 0.01f))
            : Clamp(5.15f + nearShoreProfile.significantWaveHeight * 0.45f, 4.8f, 6.8f);
    nearShoreProfile.offshoreDepthMeters = 15.0f;
    nearShoreProfile.offshoreDirection =
        oceanProfile.swellHeight > 0.05f
            ? oceanProfile.swellDirection
            : oceanProfile.windDirection;
    nearShoreProfile.breakerIndex = 0.78f;
    nearShoreProfile.stableWaveHeightDepthRatio = 0.40f;
    nearShoreProfile.breakingDecayCoefficient = 0.15f;
    nearShoreProfile.whitewaterDecaySeconds = 24.0f;
    nearShoreProfile.minimumWetDepthMeters = 0.06f;
    nearShoreProfile.fullWetDepthMeters = 0.28f;
    nearShoreProfile.landFadeStartMeters = 1.50f;
    nearShoreProfile.landFadeEndMeters = 7.50f;
    nearShoreProfile.foreshoreSlope = 0.0125f;
    nearShoreProfile.maximumSetupMeters = 0.65f;

    ocean_.ConfigureNearShoreWaves(
        nearShoreProfile,
        crossShoreProfile,
        [this](const Vec3& worldPosition) {
            const RouteSampleCpu route = SampleRouteCpu(worldPosition);
            NearShoreBathymetrySample bathymetry;
            bathymetry.valid = route.valid;
            bathymetry.stillWaterDepthMeters = route.derivedWaterDepthMeters;
            bathymetry.signedShoreDistanceMeters = route.signedShoreDistanceMeters;
            // RouteShoreNormal points toward open water; the transform model's
            // contract is the opposite, toward land.
            bathymetry.shorewardNormal = -RouteShoreNormal(worldPosition);
            return bathymetry;
        });

    const NearShoreWaveModel& nearShoreWaves = ocean_.GetNearShoreWaveModel();
    if (!nearShoreWaves.IsValid()) {
        return true;
    }

    std::vector<std::int32_t> remap(static_cast<std::size_t>(grid * grid), -1);
    const auto addVertex = [&](int x, int z) -> std::uint32_t {
        const std::size_t src = sourceIndex(x, z);
        if (remap[src] >= 0) {
            return static_cast<std::uint32_t>(remap[src]);
        }

        const float u = static_cast<float>(x) / static_cast<float>(grid - 1);
        const float v = static_cast<float>(z) / static_cast<float>(grid - 1);
        const float worldX = routeOriginXZ_.x + (u - 0.5f) * routeSizeMeters_.x;
        const float worldZ = routeOriginXZ_.y + (v - 0.5f) * routeSizeMeters_.y;
        const int xm = std::max(x - 1, 0);
        const int xp = std::min(x + 1, grid - 1);
        const int zm = std::max(z - 1, 0);
        const int zp = std::min(z + 1, grid - 1);
        const float dsdx =
            (shoreDistances[sourceIndex(xp, z)] - shoreDistances[sourceIndex(xm, z)]) /
            std::max(static_cast<float>(xp - xm) * dx, 0.001f);
        const float dsdz =
            (shoreDistances[sourceIndex(x, zp)] - shoreDistances[sourceIndex(x, zm)]) /
            std::max(static_cast<float>(zp - zm) * dz, 0.001f);
        const Vec3 shorewardNormal = NormalizeOr(
            Vec3(dsdx, 0.0f, dsdz),
            nearShoreProfile.offshoreDirection);
        NearShoreBathymetrySample bathymetry;
        bathymetry.valid = valid[src] != 0u;
        bathymetry.stillWaterDepthMeters = depths[src];
        bathymetry.signedShoreDistanceMeters = shoreDistances[src];
        bathymetry.shorewardNormal = shorewardNormal;
        const NearShoreWaveState wave = nearShoreWaves.Evaluate(
            Vec3(worldX, oceanProfile.meanHeight, worldZ),
            bathymetry);

        const std::uint32_t dst = static_cast<std::uint32_t>(surfDomainVertices_.size());
        surfDomainVertices_.push_back(Vertex{
            worldX,
            0.0f,
            worldZ,
            wave.direction.x,
            wave.waveNumber,
            wave.direction.z,
            wave.waveHeight,
            wave.breaking,
            wave.whitewater,
            wave.setupMeters,
            wave.phaseRadians,
            shoreDistances[src]});
        remap[src] = static_cast<std::int32_t>(dst);
        return dst;
    };

    surfDomainIndices_.reserve(static_cast<std::size_t>((grid - 1) * (grid - 1) * 6));
    for (int z = 0; z < grid - 1; ++z) {
        for (int x = 0; x < grid - 1; ++x) {
            const std::size_t i0 = sourceIndex(x, z);
            const std::size_t i1 = sourceIndex(x + 1, z);
            const std::size_t i2 = sourceIndex(x, z + 1);
            const std::size_t i3 = sourceIndex(x + 1, z + 1);
            if (!valid[i0] || !valid[i1] || !valid[i2] || !valid[i3]) {
                continue;
            }

            const float minDepth = std::min(std::min(depths[i0], depths[i1]), std::min(depths[i2], depths[i3]));
            const float maxDepth = std::max(std::max(depths[i0], depths[i1]), std::max(depths[i2], depths[i3]));
            const float minShoreDistance = std::min(
                std::min(shoreDistances[i0], shoreDistances[i1]),
                std::min(shoreDistances[i2], shoreDistances[i3]));
            const float maxShoreDistance = std::max(
                std::max(shoreDistances[i0], shoreDistances[i1]),
                std::max(shoreDistances[i2], shoreDistances[i3]));

            const bool inSurfSdfBand = maxShoreDistance > -300.0f && minShoreDistance < 8.0f;
            const bool inSurfDepthBand = maxDepth > 0.04f && minDepth < 22.0f;
            if (!inSurfSdfBand || !inSurfDepthBand) {
                continue;
            }

            const std::uint32_t v0 = addVertex(x, z);
            const std::uint32_t v1 = addVertex(x + 1, z);
            const std::uint32_t v2 = addVertex(x, z + 1);
            const std::uint32_t v3 = addVertex(x + 1, z + 1);
            surfDomainIndices_.push_back(v0);
            surfDomainIndices_.push_back(v2);
            surfDomainIndices_.push_back(v1);
            surfDomainIndices_.push_back(v1);
            surfDomainIndices_.push_back(v2);
            surfDomainIndices_.push_back(v3);
        }
    }

    if (surfDomainVertices_.empty() || surfDomainIndices_.empty()) {
        return true;
    }

    if (!CreateImmutableBuffer(
            surfDomainVertices_.data(),
            static_cast<std::uint32_t>(surfDomainVertices_.size() * sizeof(Vertex)),
            D3D11_BIND_VERTEX_BUFFER,
            surfDomainVertexBuffer_,
            "CreateBuffer failed for stationary surf-domain vertex buffer")) {
        return false;
    }
    if (!CreateImmutableBuffer(
            surfDomainIndices_.data(),
            static_cast<std::uint32_t>(surfDomainIndices_.size() * sizeof(std::uint32_t)),
            D3D11_BIND_INDEX_BUFFER,
            surfDomainIndexBuffer_,
            "CreateBuffer failed for stationary surf-domain index buffer")) {
        return false;
    }

    return true;
}

bool CustomOceanApp::CreateImmutableBuffer(
    const void* data,
    std::uint32_t byteSize,
    UINT bindFlags,
    ComPtr<ID3D11Buffer>& buffer,
    const char* errorMessage) {
    buffer.Reset();
    if (!data || byteSize == 0u) {
        return true;
    }

    D3D11_BUFFER_DESC desc{};
    desc.ByteWidth = byteSize;
    desc.Usage = D3D11_USAGE_IMMUTABLE;
    desc.BindFlags = bindFlags;
    D3D11_SUBRESOURCE_DATA subresource{};
    subresource.pSysMem = data;
    if (FAILED(device_->CreateBuffer(&desc, &subresource, &buffer))) {
        lastError_ = errorMessage;
        return false;
    }
    return true;
}

bool CustomOceanApp::BuildMangroveSystem() {
    mangroveRootVertices_.clear();
    mangroveRootIndices_.clear();
    mangroveCanopyVertices_.clear();
    mangroveCanopyIndices_.clear();
    palmVertices_.clear();
    palmIndices_.clear();
    mangroveRootInstances_.clear();
    mangroveCanopyInstances_.clear();
    palmInstances_.clear();

    mangroveRootVertexBuffer_.Reset();
    mangroveRootIndexBuffer_.Reset();
    mangroveRootInstanceBuffer_.Reset();
    mangroveCanopyVertexBuffer_.Reset();
    mangroveCanopyIndexBuffer_.Reset();
    mangroveCanopyInstanceBuffer_.Reset();
    palmVertexBuffer_.Reset();
    palmIndexBuffer_.Reset();
    palmInstanceBuffer_.Reset();

    if (!kRenderIslandVegetation) {
        return true;
    }

    if (!routeMapEnabled_ ||
        routeCpuData_.size() != static_cast<std::size_t>(kRouteMapSize * kRouteMapSize) ||
        routeSizeMeters_.x <= 0.0f ||
        routeSizeMeters_.y <= 0.0f) {
        return true;
    }

    if (!palmMesh_.IsValid()) {
        palmMesh_ = LoadVisualMesh(AssetRootPath() / "vegetation" / "tropical_palm_tree_lod.bvm");
    }
    BuildMangroveRootMesh(mangroveRootVertices_, mangroveRootIndices_);
    BuildMangroveCanopyMesh(mangroveCanopyVertices_, mangroveCanopyIndices_);
    if (palmMesh_.IsValid()) {
        palmVertices_.reserve(palmMesh_.vertices.size());
        palmIndices_.reserve(palmMesh_.triangles.size() * 3u);
        for (const VisualVertex& vertex : palmMesh_.vertices) {
            palmVertices_.push_back(Vertex{
                vertex.localPosition.x,
                vertex.localPosition.y,
                vertex.localPosition.z,
                vertex.localNormal.x,
                vertex.localNormal.y,
                vertex.localNormal.z,
                vertex.localColor.x,
                vertex.localColor.y,
                vertex.localColor.z,
                1.0f,
                vertex.u,
                vertex.v});
        }
        for (const VisualTriangle& triangle : palmMesh_.triangles) {
            palmIndices_.push_back(triangle.a);
            palmIndices_.push_back(triangle.b);
            palmIndices_.push_back(triangle.c);
        }
    }
    if (mangroveRootVertices_.empty() ||
        mangroveRootIndices_.empty() ||
        mangroveCanopyVertices_.empty() ||
        mangroveCanopyIndices_.empty()) {
        return true;
    }

    const auto texel = [&](int x, int z) -> const XMFLOAT4& {
        const int cx = Clamp(x, 0, kRouteMapSize - 1);
        const int cz = Clamp(z, 0, kRouteMapSize - 1);
        return routeCpuData_[static_cast<std::size_t>(cz * kRouteMapSize + cx)];
    };
    const auto makeInstance = [](
        const Vec3& position,
        float yaw,
        const Vec3& scale,
        const Vec3& tint) {
        MangroveInstance instance;
        const XMMATRIX world =
            XMMatrixScaling(scale.x, scale.y, scale.z) *
            XMMatrixRotationY(yaw) *
            XMMatrixTranslation(position.x, position.y, position.z);
        XMStoreFloat4x4(&instance.worldMatrix, world);
        instance.environmentalTint = XMFLOAT4(tint.x, tint.y, tint.z, 1.0f);
        return instance;
    };

    constexpr std::size_t kMaxRootInstances = 0u;
    constexpr std::size_t kMaxCanopyInstances = 0u;
    constexpr std::size_t kMaxPalmInstances = 260u;
    const float metersPerTexelX = routeSizeMeters_.x / static_cast<float>(kRouteMapSize - 1);
    const float metersPerTexelZ = routeSizeMeters_.y / static_cast<float>(kRouteMapSize - 1);
    const float jitterRadius = std::max(metersPerTexelX, metersPerTexelZ) * 1.35f;

    for (int z = 1; z < kRouteMapSize - 1; z += kMangroveRouteStep) {
        for (int x = 1; x < kRouteMapSize - 1; x += kMangroveRouteStep) {
            if (palmInstances_.size() >= kMaxPalmInstances) {
                break;
            }

            const XMFLOAT4& center = texel(x, z);
            const float centerHeight = RouteTerrainHeightRelativeToSeaMeters(center);
            const float centerDistance = RouteSignedShoreDistanceMeters(center);
            const float rawLand =
                SmoothStep(0.0f, 36.0f, centerDistance) *
                SmoothStep(0.02f, 0.24f, centerHeight);
            if (rawLand < 0.32f || rawLand > 0.52f) {
                continue;
            }

            const float gradientX =
                RouteSignedShoreDistanceMeters(texel(x + 1, z)) -
                RouteSignedShoreDistanceMeters(texel(x - 1, z));
            const float gradientZ =
                RouteSignedShoreDistanceMeters(texel(x, z + 1)) -
                RouteSignedShoreDistanceMeters(texel(x, z - 1));
            const Vec3 inland = NormalizeOr(Vec3(gradientX, 0.0f, gradientZ), Vec3::Zero());
            if (LengthSquared(inland) < 1.0e-6f) {
                continue;
            }
            const Vec3 waterNormal = inland * -1.0f;
            const Vec3 tangent = NormalizeOr(Cross(Vec3::Up(), waterNormal), Vec3::Right());
            const float edgeFactor =
                SmoothStep(0.32f, 0.38f, rawLand) *
                (1.0f - SmoothStep(0.46f, 0.54f, rawLand));
            const float density = 0.16f + edgeFactor * 0.22f;
            if (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 11u) > density) {
                continue;
            }

            const float u = static_cast<float>(x) / static_cast<float>(kRouteMapSize - 1);
            const float v = static_cast<float>(z) / static_cast<float>(kRouteMapSize - 1);
            Vec3 base(
                routeOriginXZ_.x + (u - 0.5f) * routeSizeMeters_.x,
                0.0f,
                routeOriginXZ_.y + (v - 0.5f) * routeSizeMeters_.y);

            const float jitterA = Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 21u) * 2.0f - 1.0f;
            const float jitterB = Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 22u) * 2.0f - 1.0f;
            base = base + tangent * (jitterA * jitterRadius) + waterNormal * (jitterB * jitterRadius * 0.42f);

            const float terrainHeight = centerHeight;

            const float yawToWater = std::atan2(waterNormal.x, waterNormal.z);
            const int rootCount = 0;
            for (int n = 0; n < rootCount && mangroveRootInstances_.size() < kMaxRootInstances; ++n) {
                const std::uint32_t salt = static_cast<std::uint32_t>(n * 37 + 31);
                const float yawNoise = (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt) - 0.5f) * 1.05f;
                const float rootScale = 1.00f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 1u) * 0.80f;
                const Vec3 rootPos =
                    base +
                    waterNormal * (6.5f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 2u) * 9.5f) +
                    tangent * ((Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 3u) - 0.5f) * jitterRadius * 1.4f);
                const float rootY = -0.46f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 4u) * 0.22f;
                const Vec3 rootTint(
                    0.23f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 5u) * 0.10f,
                    0.18f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 6u) * 0.08f,
                    0.13f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 7u) * 0.06f);
                mangroveRootInstances_.push_back(makeInstance(
                    Vec3(rootPos.x, rootY, rootPos.z),
                    yawToWater + yawNoise,
                    Vec3(rootScale, rootScale * 1.04f, rootScale * 0.92f),
                    rootTint));
            }

            const int canopyCount =
                1 +
                static_cast<int>(edgeFactor * 0.90f) +
                static_cast<int>(Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 40u) < edgeFactor * 0.35f);
            for (int n = 0; n < canopyCount && mangroveCanopyInstances_.size() < kMaxCanopyInstances; ++n) {
                const std::uint32_t salt = static_cast<std::uint32_t>(n * 41 + 41);
                const float outward = (n % 2 == 0)
                    ? (0.5f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 1u) * 1.25f)
                    : -(1.0f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 2u) * 5.5f);
                const Vec3 canopyPos =
                    base +
                    waterNormal * outward +
                    tangent * ((Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 3u) - 0.5f) * jitterRadius * 1.9f);
                const float sx = 1.7f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 4u) * 1.4f;
                const float sz = 1.7f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 5u) * 1.4f;
                const float sy = 0.42f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 6u) * 0.45f;
                const bool shadowSkirt = outward > 0.0f || n == 0;
                const float green = 0.115f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 7u) * 0.070f;
                const Vec3 tint = shadowSkirt
                    ? Vec3(0.020f, 0.050f, 0.020f)
                    : Vec3(
                        0.044f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 8u) * 0.025f,
                        green,
                        0.032f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 9u) * 0.022f);
                mangroveCanopyInstances_.push_back(makeInstance(
                    Vec3(canopyPos.x, std::max(terrainHeight + 0.76f + (shadowSkirt ? -0.16f : 0.16f), 0.60f), canopyPos.z),
                    Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 10u) * kTwoPi,
                    Vec3(sx, sy, sz),
                    tint));
            }
        }
    }

    for (int z = 2; z < kRouteMapSize - 2 && palmInstances_.size() < kMaxPalmInstances; z += 5) {
        for (int x = 2; x < kRouteMapSize - 2 && palmInstances_.size() < kMaxPalmInstances; x += 5) {
            const XMFLOAT4& center = texel(x, z);
            const float centerHeight = RouteTerrainHeightRelativeToSeaMeters(center);
            const float centerDistance = RouteSignedShoreDistanceMeters(center);
            const float rawLand =
                SmoothStep(0.0f, 42.0f, centerDistance) *
                SmoothStep(0.02f, 0.26f, centerHeight);
            if (centerHeight < 0.08f || centerDistance < 7.0f || rawLand < 0.20f) {
                continue;
            }

            const float edgeReject =
                SmoothStep(7.0f, 28.0f, centerDistance) *
                (1.0f - SmoothStep(95.0f, 150.0f, centerDistance));
            const float u = static_cast<float>(x) / static_cast<float>(kRouteMapSize - 1);
            const float v = static_cast<float>(z) / static_cast<float>(kRouteMapSize - 1);
            Vec3 base(
                routeOriginXZ_.x + (u - 0.5f) * routeSizeMeters_.x,
                0.0f,
                routeOriginXZ_.y + (v - 0.5f) * routeSizeMeters_.y);
            const float jitterX = (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 72u) * 2.0f - 1.0f) * jitterRadius * 1.85f;
            const float jitterZ = (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 73u) * 2.0f - 1.0f) * jitterRadius * 1.85f;
            base = base + Vec3(jitterX, 0.0f, jitterZ);

            const float terrainHeight = centerHeight;
            const float crown = SmoothStep(24.0f, 90.0f, centerDistance);

            if (!palmVertices_.empty() &&
                !palmIndices_.empty() &&
                palmInstances_.size() < kMaxPalmInstances &&
                centerDistance > 9.0f) {
                const float palmEdgeBlend =
                    SmoothStep(9.0f, 30.0f, centerDistance) *
                    (1.0f - SmoothStep(100.0f, 155.0f, centerDistance));
                const float palmDensity =
                    0.20f +
                    palmEdgeBlend * 0.40f +
                    SmoothStep(0.24f, 0.58f, centerHeight) * 0.18f;
                if (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 171u) < palmDensity) {
                    const float palmScale =
                        0.82f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 172u) * 0.52f;
                    const float leanYaw =
                        Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 173u) * kTwoPi;
                    const Vec3 palmOffset(
                        (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 174u) - 0.5f) * jitterRadius * 1.10f,
                        0.0f,
                        (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 175u) - 0.5f) * jitterRadius * 1.10f);
                    const float tintWarmth =
                        0.92f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 176u) * 0.18f;
                    palmInstances_.push_back(makeInstance(
                        Vec3(base.x + palmOffset.x, terrainHeight + 0.02f, base.z + palmOffset.z),
                        leanYaw,
                        Vec3(palmScale, palmScale * (1.0f + crown * 0.10f), palmScale),
                        Vec3(tintWarmth, tintWarmth, tintWarmth)));
                }
            }
        }
    }

    if (!CreateImmutableBuffer(
            mangroveRootVertices_.data(),
            static_cast<std::uint32_t>(mangroveRootVertices_.size() * sizeof(Vertex)),
            D3D11_BIND_VERTEX_BUFFER,
            mangroveRootVertexBuffer_,
            "CreateBuffer failed for mangrove root vertex buffer") ||
        !CreateImmutableBuffer(
            mangroveRootIndices_.data(),
            static_cast<std::uint32_t>(mangroveRootIndices_.size() * sizeof(std::uint32_t)),
            D3D11_BIND_INDEX_BUFFER,
            mangroveRootIndexBuffer_,
            "CreateBuffer failed for mangrove root index buffer") ||
        !CreateImmutableBuffer(
            mangroveCanopyVertices_.data(),
            static_cast<std::uint32_t>(mangroveCanopyVertices_.size() * sizeof(Vertex)),
            D3D11_BIND_VERTEX_BUFFER,
            mangroveCanopyVertexBuffer_,
            "CreateBuffer failed for mangrove canopy vertex buffer") ||
        !CreateImmutableBuffer(
            mangroveCanopyIndices_.data(),
            static_cast<std::uint32_t>(mangroveCanopyIndices_.size() * sizeof(std::uint32_t)),
            D3D11_BIND_INDEX_BUFFER,
            mangroveCanopyIndexBuffer_,
            "CreateBuffer failed for mangrove canopy index buffer") ||
        !CreateImmutableBuffer(
            palmVertices_.data(),
            static_cast<std::uint32_t>(palmVertices_.size() * sizeof(Vertex)),
            D3D11_BIND_VERTEX_BUFFER,
            palmVertexBuffer_,
            "CreateBuffer failed for palm vertex buffer") ||
        !CreateImmutableBuffer(
            palmIndices_.data(),
            static_cast<std::uint32_t>(palmIndices_.size() * sizeof(std::uint32_t)),
            D3D11_BIND_INDEX_BUFFER,
            palmIndexBuffer_,
            "CreateBuffer failed for palm index buffer")) {
        return false;
    }

    if (!mangroveRootInstances_.empty() &&
        !CreateImmutableBuffer(
            mangroveRootInstances_.data(),
            static_cast<std::uint32_t>(mangroveRootInstances_.size() * sizeof(MangroveInstance)),
            D3D11_BIND_VERTEX_BUFFER,
            mangroveRootInstanceBuffer_,
            "CreateBuffer failed for mangrove root instance buffer")) {
        return false;
    }
    if (!mangroveCanopyInstances_.empty() &&
        !CreateImmutableBuffer(
            mangroveCanopyInstances_.data(),
            static_cast<std::uint32_t>(mangroveCanopyInstances_.size() * sizeof(MangroveInstance)),
            D3D11_BIND_VERTEX_BUFFER,
            mangroveCanopyInstanceBuffer_,
            "CreateBuffer failed for mangrove canopy instance buffer")) {
        return false;
    }
    if (!palmInstances_.empty() &&
        !CreateImmutableBuffer(
            palmInstances_.data(),
            static_cast<std::uint32_t>(palmInstances_.size() * sizeof(MangroveInstance)),
            D3D11_BIND_VERTEX_BUFFER,
            palmInstanceBuffer_,
            "CreateBuffer failed for palm instance buffer")) {
        return false;
    }

    return true;
}

bool CustomOceanApp::CreateDynamicBuffer(std::uint32_t byteSize, ComPtr<ID3D11Buffer>& buffer) {
    D3D11_BUFFER_DESC desc{};
    desc.ByteWidth = byteSize;
    desc.Usage = D3D11_USAGE_DYNAMIC;
    desc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
    desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    return SUCCEEDED(device_->CreateBuffer(&desc, nullptr, &buffer));
}

bool CustomOceanApp::CreateSizeDependentResources() {
    renderTarget_.Reset();
    hdrSceneSrv_.Reset();
    hdrSceneRtv_.Reset();
    hdrResolvedTexture_.Reset();
    hdrSceneTexture_.Reset();
    depthView_.Reset();
    depthTexture_.Reset();
    opaqueDepthSrv_.Reset();
    opaqueDepthView_.Reset();
    opaqueDepthTexture_.Reset();

    if (swapChain_) {
        swapChain_->ResizeBuffers(0, static_cast<UINT>(width_), static_cast<UINT>(height_), DXGI_FORMAT_UNKNOWN, 0);
    }

    ComPtr<ID3D11Texture2D> backBuffer;
    if (FAILED(swapChain_->GetBuffer(0, IID_PPV_ARGS(&backBuffer))) ||
        FAILED(device_->CreateRenderTargetView(backBuffer.Get(), nullptr, &renderTarget_))) {
        lastError_ = "CreateDepthStencilView failed";
        return false;
    }

    hdrSampleCount_ = 1;
    hdrSampleQuality_ = 0;
    UINT hdrMsaaQuality = 0;
    UINT depthMsaaQuality = 0;
    if (SUCCEEDED(device_->CheckMultisampleQualityLevels(
            DXGI_FORMAT_R16G16B16A16_FLOAT,
            4,
            &hdrMsaaQuality)) &&
        SUCCEEDED(device_->CheckMultisampleQualityLevels(
            DXGI_FORMAT_D24_UNORM_S8_UINT,
            4,
            &depthMsaaQuality)) &&
        hdrMsaaQuality > 0 &&
        depthMsaaQuality > 0) {
        hdrSampleCount_ = 4;
        hdrSampleQuality_ = std::min(hdrMsaaQuality, depthMsaaQuality) - 1u;
    }

    D3D11_TEXTURE2D_DESC hdrDesc{};
    hdrDesc.Width = static_cast<UINT>(std::max(width_, 1));
    hdrDesc.Height = static_cast<UINT>(std::max(height_, 1));
    hdrDesc.MipLevels = 1;
    hdrDesc.ArraySize = 1;
    hdrDesc.Format = DXGI_FORMAT_R16G16B16A16_FLOAT;
    hdrDesc.SampleDesc.Count = hdrSampleCount_;
    hdrDesc.SampleDesc.Quality = hdrSampleQuality_;
    hdrDesc.Usage = D3D11_USAGE_DEFAULT;
    hdrDesc.BindFlags = D3D11_BIND_RENDER_TARGET;
    if (FAILED(device_->CreateTexture2D(&hdrDesc, nullptr, &hdrSceneTexture_)) ||
        FAILED(device_->CreateRenderTargetView(hdrSceneTexture_.Get(), nullptr, &hdrSceneRtv_))) {
        lastError_ = "CreateTexture2D failed for HDR scene target";
        return false;
    }

    D3D11_TEXTURE2D_DESC hdrResolvedDesc = hdrDesc;
    hdrResolvedDesc.SampleDesc.Count = 1;
    hdrResolvedDesc.SampleDesc.Quality = 0;
    hdrResolvedDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(device_->CreateTexture2D(&hdrResolvedDesc, nullptr, &hdrResolvedTexture_)) ||
        FAILED(device_->CreateShaderResourceView(hdrResolvedTexture_.Get(), nullptr, &hdrSceneSrv_))) {
        lastError_ = "CreateTexture2D failed for HDR resolve target";
        return false;
    }

    D3D11_TEXTURE2D_DESC depthDesc{};
    depthDesc.Width = static_cast<UINT>(std::max(width_, 1));
    depthDesc.Height = static_cast<UINT>(std::max(height_, 1));
    depthDesc.MipLevels = 1;
    depthDesc.ArraySize = 1;
    depthDesc.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
    depthDesc.SampleDesc.Count = hdrSampleCount_;
    depthDesc.SampleDesc.Quality = hdrSampleQuality_;
    depthDesc.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    if (FAILED(device_->CreateTexture2D(&depthDesc, nullptr, &depthTexture_)) ||
        FAILED(device_->CreateDepthStencilView(depthTexture_.Get(), nullptr, &depthView_))) {
        return false;
    }

    D3D11_TEXTURE2D_DESC opaqueDepthDesc{};
    opaqueDepthDesc.Width = static_cast<UINT>(std::max(width_, 1));
    opaqueDepthDesc.Height = static_cast<UINT>(std::max(height_, 1));
    opaqueDepthDesc.MipLevels = 1;
    opaqueDepthDesc.ArraySize = 1;
    opaqueDepthDesc.Format = DXGI_FORMAT_R24G8_TYPELESS;
    opaqueDepthDesc.SampleDesc.Count = 1;
    opaqueDepthDesc.SampleDesc.Quality = 0;
    opaqueDepthDesc.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(device_->CreateTexture2D(&opaqueDepthDesc, nullptr, &opaqueDepthTexture_))) {
        lastError_ = "CreateTexture2D failed for opaque depth texture";
        return false;
    }

    D3D11_DEPTH_STENCIL_VIEW_DESC opaqueDsvDesc{};
    opaqueDsvDesc.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
    opaqueDsvDesc.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;
    if (FAILED(device_->CreateDepthStencilView(opaqueDepthTexture_.Get(), &opaqueDsvDesc, &opaqueDepthView_))) {
        lastError_ = "CreateDepthStencilView failed for opaque depth texture";
        return false;
    }

    D3D11_SHADER_RESOURCE_VIEW_DESC opaqueSrvDesc{};
    opaqueSrvDesc.Format = DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
    opaqueSrvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    opaqueSrvDesc.Texture2D.MipLevels = 1;
    if (FAILED(device_->CreateShaderResourceView(opaqueDepthTexture_.Get(), &opaqueSrvDesc, &opaqueDepthSrv_))) {
        lastError_ = "CreateShaderResourceView failed for opaque depth texture";
        return false;
    }

    return true;
}

void CustomOceanApp::ApplyPreset(CustomOceanPreset preset) {
    currentPreset_ = preset;
    const Vec3 boatPosition = simulator_.GetState().position;
    CustomOceanProfile profile = MakeCustomOceanProfile(preset);
    profile.currentVelocity = Vec3::Zero();
    if (preset != CustomOceanPreset::Still) {
        ApplyWindMode(profile);
    }
    if (staticWaterlineCalibration_) {
        ApplyStaticWaterlineCalibration(profile);
    }
    ocean_.SetProfile(profile);
    ocean_.WakeBuffer().Reset(boatPosition);
    waterVfx_.Reset();
    if (device_ && !routeCpuData_.empty() && !BuildSurfDomainMesh()) {
        // Preserve the running ocean if a hot preset rebuild fails; LastError()
        // and the title/debug counters make the missing surf domain visible.
        surfDomainVertices_.clear();
        surfDomainIndices_.clear();
        surfDomainVertexBuffer_.Reset();
        surfDomainIndexBuffer_.Reset();
    }
}

void CustomOceanApp::ApplyWindMode(CustomOceanProfile& profile) const {
    const Vec3 baseDirection =
        NormalizeOr(ProjectOnPlane(profile.windDirection, Vec3::Up()), Vec3::Forward());
    const float presetWind = std::max(profile.windSpeed, 0.0f);
    switch (windMode_) {
    case 1:
        profile.windSpeed = 0.0f;
        profile.windDirection = baseDirection;
        profile.currentVelocity = Vec3::Zero();
        profile.significantWaveHeight = 0.0f;
        profile.amplitudeScale = 0.0f;
        profile.chopScale = 0.0f;
        profile.crestSharpness = 0.0f;
        profile.swellHeight = 0.0f;
        profile.swellComponentCount = 0;
        profile.physicsComponentCount = 0;
        profile.whitecapSlopeStart = 1.0f;
        profile.whitecapSlopeFull = 1.0f;
        profile.whitecapHeightStart = 1.0f;
        profile.whitecapHeightFull = 1.0f;
        break;
    case 2:
        profile.windSpeed = std::max(presetWind, 18.0f);
        profile.windDirection = Vec3(0.0f, 0.0f, -1.0f);
        break;
    case 3:
        profile.windSpeed = std::max(presetWind, 18.0f);
        profile.windDirection = Vec3(0.0f, 0.0f, 1.0f);
        break;
    case 4:
        profile.windSpeed = std::max(presetWind, 16.0f);
        profile.windDirection = Vec3(1.0f, 0.0f, 0.0f);
        break;
    default:
        profile.windSpeed = presetWind;
        profile.windDirection = baseDirection;
        break;
    }
}

void CustomOceanApp::ApplyStaticWaterlineCalibration(CustomOceanProfile& profile) const {
    profile.windSpeed = 0.0f;
    profile.currentVelocity = Vec3::Zero();
    profile.significantWaveHeight = 0.0f;
    profile.amplitudeScale = 0.0f;
    profile.chopScale = 0.0f;
    profile.crestSharpness = 0.0f;
    profile.swellHeight = 0.0f;
    profile.swellComponentCount = 0;
    profile.physicsComponentCount = 0;
    profile.whitecapSlopeStart = 1.0f;
    profile.whitecapSlopeFull = 1.0f;
    profile.whitecapHeightStart = 1.0f;
    profile.whitecapHeightFull = 1.0f;
}

const char* CustomOceanApp::WindModeName() const {
    switch (windMode_) {
    case 1: return "calm";
    case 2: return "head";
    case 3: return "tail";
    case 4: return "beam";
    default: return "preset";
    }
}

void CustomOceanApp::ResetBoat() {
    RigidBodyState initial = preset_.initialState;
    initial.position = Vec3(0.0f, 0.0f, 0.0f);
    if (routeMapEnabled_) {
        // The route island is centered north of the world origin, so (0, 0, 0)
        // is dry land. Start offshore with enough clear fetch to accelerate into
        // the reference sea before reaching the near-shore solver's domain.
        const Vec3 offshoreStart(
            routeOriginXZ_.x,
            0.0f,
            routeOriginXZ_.y - routeSizeMeters_.y * 0.34f);
        const RouteSampleCpu route = SampleRouteCpu(offshoreStart);
        if (route.valid &&
            route.signedShoreDistanceMeters < -250.0f &&
            route.derivedWaterDepthMeters > 4.0f) {
            initial.position = offshoreStart;
        }
    }
    initial.position.y = ocean_.Sample(initial.position).height + (staticWaterlineCalibration_ ? 0.70f : 0.95f);
    initial.orientation = Quat::Identity();
    initial.linearVelocity = Vec3::Zero();
    initial.angularVelocity = Vec3::Zero();
    simulator_.Reset(initial);
    hydro_.ResetDynamicState();
    throttleAssist_.Reset();
    ocean_.WakeBuffer().Reset(initial.position);
    waterVfx_.Reset();
    manualTrimOffset_ = 0.0f;
    wakeSplatDistance_ = 0.0f;
}

RouteSampleCpu CustomOceanApp::SampleRouteCpu(const Vec3& worldPosition) const {
    RouteSampleCpu invalid;
    invalid.terrainHeightRelativeToSeaMeters = -routeDeepDepthMeters_;
    invalid.signedShoreDistanceMeters = -10000.0f;
    invalid.derivedWaterDepthMeters = routeDeepDepthMeters_;
    if (!routeMapEnabled_ ||
        routeCpuData_.size() != static_cast<std::size_t>(kRouteMapSize * kRouteMapSize) ||
        routeSizeMeters_.x <= 0.0f ||
        routeSizeMeters_.y <= 0.0f) {
        return invalid;
    }

    const float u = (worldPosition.x - routeOriginXZ_.x) / routeSizeMeters_.x + 0.5f;
    const float v = (worldPosition.z - routeOriginXZ_.y) / routeSizeMeters_.y + 0.5f;
    if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f) {
        return invalid;
    }

    const float fx = u * static_cast<float>(kRouteMapSize - 1);
    const float fy = v * static_cast<float>(kRouteMapSize - 1);
    const int x0 = Clamp(static_cast<int>(std::floor(fx)), 0, kRouteMapSize - 1);
    const int y0 = Clamp(static_cast<int>(std::floor(fy)), 0, kRouteMapSize - 1);
    const int x1 = std::min(x0 + 1, kRouteMapSize - 1);
    const int y1 = std::min(y0 + 1, kRouteMapSize - 1);
    const float tx = fx - static_cast<float>(x0);
    const float ty = fy - static_cast<float>(y0);

    const auto texel = [&](int x, int y) -> const XMFLOAT4& {
        return routeCpuData_[static_cast<std::size_t>(y * kRouteMapSize + x)];
    };
    const XMFLOAT4& s00 = texel(x0, y0);
    const XMFLOAT4& s10 = texel(x1, y0);
    const XMFLOAT4& s01 = texel(x0, y1);
    const XMFLOAT4& s11 = texel(x1, y1);
    const auto bilinear = [&](const auto& accessor) {
        const float v00 = accessor(s00);
        const float v10 = accessor(s10);
        const float v01 = accessor(s01);
        const float v11 = accessor(s11);
        const float a = v00 + (v10 - v00) * tx;
        const float b = v01 + (v11 - v01) * tx;
        return a + (b - a) * ty;
    };

    RouteSampleCpu sample;
    sample.terrainHeightRelativeToSeaMeters = bilinear(RouteTerrainHeightRelativeToSeaMeters);
    sample.signedShoreDistanceMeters = bilinear(RouteSignedShoreDistanceMeters);
    sample.materialBlend = bilinear(RouteMaterialBlend);
    sample.foamWetnessMask = bilinear(RouteFoamWetnessMask);
    sample.derivedWaterDepthMeters = std::max(-sample.terrainHeightRelativeToSeaMeters, 0.0f);
    sample.valid = true;
    return sample;
}

Vec3 CustomOceanApp::RouteShoreNormal(const Vec3& worldPosition) const {
    const float texelMeters = std::max(
        std::max(routeSizeMeters_.x, routeSizeMeters_.y) / static_cast<float>(kRouteMapSize),
        1.0f);
    const float stepMeters = std::max(texelMeters * 1.75f, 6.0f);
    const RouteSampleCpu px = SampleRouteCpu(worldPosition + Vec3(stepMeters, 0.0f, 0.0f));
    const RouteSampleCpu nx = SampleRouteCpu(worldPosition - Vec3(stepMeters, 0.0f, 0.0f));
    const RouteSampleCpu pz = SampleRouteCpu(worldPosition + Vec3(0.0f, 0.0f, stepMeters));
    const RouteSampleCpu nz = SampleRouteCpu(worldPosition - Vec3(0.0f, 0.0f, stepMeters));
    if (!px.valid || !nx.valid || !pz.valid || !nz.valid) {
        return Vec3::Zero();
    }

    const float invSpan = 1.0f / std::max(stepMeters * 2.0f, 1.0e-4f);
    Vec3 normal(
        (nx.signedShoreDistanceMeters - px.signedShoreDistanceMeters) * invSpan,
        0.0f,
        (nz.signedShoreDistanceMeters - pz.signedShoreDistanceMeters) * invSpan);
    if (LengthSquared(normal) < 1.0e-8f) {
        normal = Vec3(worldPosition.x, 0.0f, worldPosition.z - 760.0f);
    }
    return NormalizeOr(ProjectOnPlane(normal, Vec3::Up()), Vec3::Zero());
}

Vec3 CustomOceanApp::RouteTerrainNormal(const Vec3& worldPosition) const {
    const float texelMeters = std::max(
        std::max(routeSizeMeters_.x, routeSizeMeters_.y) / static_cast<float>(kRouteMapSize),
        1.0f);
    const float stepMeters = std::max(texelMeters * 1.50f, 4.0f);
    const RouteSampleCpu px = SampleRouteCpu(worldPosition + Vec3(stepMeters, 0.0f, 0.0f));
    const RouteSampleCpu nx = SampleRouteCpu(worldPosition - Vec3(stepMeters, 0.0f, 0.0f));
    const RouteSampleCpu pz = SampleRouteCpu(worldPosition + Vec3(0.0f, 0.0f, stepMeters));
    const RouteSampleCpu nz = SampleRouteCpu(worldPosition - Vec3(0.0f, 0.0f, stepMeters));
    if (!px.valid || !nx.valid || !pz.valid || !nz.valid) {
        return Vec3::Up();
    }

    const float invSpan = 1.0f / std::max(stepMeters * 2.0f, 1.0e-4f);
    const float dhdx =
        (px.terrainHeightRelativeToSeaMeters - nx.terrainHeightRelativeToSeaMeters) * invSpan;
    const float dhdz =
        (pz.terrainHeightRelativeToSeaMeters - nz.terrainHeightRelativeToSeaMeters) * invSpan;
    return NormalizeOr(Vec3(-dhdx, 1.0f, -dhdz), Vec3::Up());
}

RouteLandSurfaceSample CustomOceanApp::SampleRouteLandSurface(const Vec3& worldPosition) const {
    RouteLandSurfaceSample surface;
    const RouteSampleCpu route = SampleRouteCpu(worldPosition);
    if (!route.valid) {
        return surface;
    }

    const float meanWaterHeight = ocean_.GetProfile().meanHeight;
    const float dryLand =
        SmoothStep(0.0f, 30.0f, route.signedShoreDistanceMeters) *
        SmoothStep(0.02f, 0.22f, route.terrainHeightRelativeToSeaMeters);
    const float wetness = route.foamWetnessMask * (1.0f - SmoothStep(0.35f, 1.40f, route.terrainHeightRelativeToSeaMeters));
    const float drySandFriction = 0.82f;
    const float wetSandFriction = 0.48f;
    const float seabedFriction = 0.18f;

    surface.valid = true;
    surface.groundY = meanWaterHeight + route.terrainHeightRelativeToSeaMeters;
    surface.terrainHeightRelativeToSeaMeters = route.terrainHeightRelativeToSeaMeters;
    surface.signedShoreDistanceMeters = route.signedShoreDistanceMeters;
    surface.normal = RouteTerrainNormal(worldPosition);
    const float sandFriction = drySandFriction + (wetSandFriction - drySandFriction) * Saturate(wetness);
    surface.friction = seabedFriction + (sandFriction - seabedFriction) * dryLand;
    return surface;
}

void CustomOceanApp::ApplyRouteGrounding(float dt) {
    if (dt <= 0.0f ||
        !routeMapEnabled_ ||
        routeCpuData_.size() != static_cast<std::size_t>(kRouteMapSize * kRouteMapSize)) {
        return;
    }

    RigidBodyState& body = simulator_.GetMutableState();
    const Vec3 basisRight = NormalizeOr(body.orientation.Rotate(Vec3::Right()), Vec3::Right());
    const Vec3 basisUp = NormalizeOr(body.orientation.Rotate(Vec3::Up()), Vec3::Up());
    const Vec3 basisForward = NormalizeOr(body.orientation.Rotate(Vec3::Forward()), Vec3::Forward());
    const auto transformPoint = [&](const Vec3& local) {
        return body.position +
            basisRight * local.x +
            basisUp * local.y +
            basisForward * local.z;
    };

    const float length = std::max(preset_.hullDimensions.length, 1.0f);
    const float beam = std::max(preset_.hullDimensions.beam, 0.5f);
    const float halfBeam = beam * 0.5f;
    const float keelY =
        preset_.hullDimensions.transomChineY -
        std::tan(Radians(preset_.hullDimensions.deadriseDegrees)) * halfBeam;
    const std::array<Vec3, 13> footprint = {
        Vec3(0.0f, keelY + preset_.hullDimensions.bowKeelRise * 0.42f, length * 0.48f),
        Vec3(0.0f, keelY + preset_.hullDimensions.bowKeelRise * 0.20f, length * 0.30f),
        Vec3(0.0f, keelY, length * 0.10f),
        Vec3(0.0f, keelY, -length * 0.16f),
        Vec3(0.0f, keelY, -length * 0.45f),
        Vec3(-beam * 0.34f, preset_.hullDimensions.transomChineY + 0.04f, length * 0.30f),
        Vec3(beam * 0.34f, preset_.hullDimensions.transomChineY + 0.04f, length * 0.30f),
        Vec3(-beam * 0.43f, preset_.hullDimensions.transomChineY + 0.02f, length * 0.05f),
        Vec3(beam * 0.43f, preset_.hullDimensions.transomChineY + 0.02f, length * 0.05f),
        Vec3(-beam * 0.43f, preset_.hullDimensions.transomChineY, -length * 0.20f),
        Vec3(beam * 0.43f, preset_.hullDimensions.transomChineY, -length * 0.20f),
        Vec3(-beam * 0.40f, preset_.hullDimensions.transomChineY, -length * 0.43f),
        Vec3(beam * 0.40f, preset_.hullDimensions.transomChineY, -length * 0.43f),
    };

    std::array<RouteContactPoint, footprint.size()> contacts{};
    std::size_t contactCount = 0;
    float beachContact = 0.0f;
    float maxPenetration = 0.0f;
    Vec3 correctionNormal = Vec3::Zero();

    for (const Vec3& localPoint : footprint) {
        const Vec3 point = transformPoint(localPoint);
        const RouteLandSurfaceSample surface = SampleRouteLandSurface(point);
        if (!surface.valid) {
            continue;
        }

        const float penetration = surface.groundY + 0.055f - point.y;
        if (penetration <= 0.0f || contactCount >= contacts.size()) {
            continue;
        }

        const float dryLand =
            SmoothStep(0.0f, 30.0f, surface.signedShoreDistanceMeters) *
            SmoothStep(0.02f, 0.22f, surface.terrainHeightRelativeToSeaMeters);
        contacts[contactCount++] = RouteContactPoint{
            point,
            NormalizeOr(surface.normal, Vec3::Up()),
            penetration,
            surface.friction,
            dryLand};
        beachContact = std::max(beachContact, dryLand);
        maxPenetration = std::max(maxPenetration, penetration);
        correctionNormal += NormalizeOr(surface.normal, Vec3::Up()) * Clamp(penetration, 0.0f, 0.35f);
    }

    if (contactCount == 0) {
        return;
    }

    const Vec3 centerOfMassWorld = body.CenterOfMassWorld();
    const float gravity = std::max(hydro_.GetParams().gravity, 0.1f);
    const float restingImpulseShare =
        body.mass * gravity * dt / static_cast<float>(std::max<std::size_t>(contactCount, 1));
    const auto pointVelocity = [&](const Vec3& pointWorld) {
        return body.linearVelocity + Cross(body.angularVelocity, pointWorld - centerOfMassWorld);
    };

    for (int iteration = 0; iteration < 5; ++iteration) {
        for (std::size_t i = 0; i < contactCount; ++i) {
            const RouteContactPoint& contact = contacts[i];
            const Vec3 normal = NormalizeOr(contact.normal, Vec3::Up());
            const Vec3 velocity = pointVelocity(contact.point);
            const float normalVelocity = Dot(velocity, normal);
            const float biasVelocity = Clamp(contact.penetration * 0.26f / dt, 0.0f, 1.35f);
            const float normalRemove = biasVelocity - normalVelocity;
            float normalImpulseMagnitude = 0.0f;
            if (normalRemove > 0.0f) {
                const float denominator = ContactEffectiveMassDenominator(
                    body,
                    preset_.simulatorConfig,
                    centerOfMassWorld,
                    contact.point,
                    normal);
                normalImpulseMagnitude = Clamp(
                    normalRemove / denominator,
                    0.0f,
                    body.mass * 0.42f);
                ApplyImpulseAtPoint(
                    body,
                    preset_.simulatorConfig,
                    centerOfMassWorld,
                    contact.point,
                    normal * normalImpulseMagnitude);
            }

            const Vec3 postNormalVelocity = pointVelocity(contact.point);
            const Vec3 tangentVelocity = ProjectOnPlane(postNormalVelocity, normal);
            const float tangentSpeed = Length(tangentVelocity);
            if (tangentSpeed > 1.0e-4f) {
                const Vec3 tangentDirection = tangentVelocity / tangentSpeed;
                const float tangentDenominator = ContactEffectiveMassDenominator(
                    body,
                    preset_.simulatorConfig,
                    centerOfMassWorld,
                    contact.point,
                    tangentDirection);
                const float normalBudget = normalImpulseMagnitude + restingImpulseShare * 0.58f;
                const float frictionImpulseMagnitude = std::min(
                    tangentSpeed / tangentDenominator,
                    normalBudget * Clamp(contact.friction, 0.05f, 1.10f));
                ApplyImpulseAtPoint(
                    body,
                    preset_.simulatorConfig,
                    centerOfMassWorld,
                    contact.point,
                    tangentDirection * -frictionImpulseMagnitude);
            }
        }
    }

    const Vec3 positionalNormal = NormalizeOr(correctionNormal, Vec3::Up());
    body.position += positionalNormal * Clamp((maxPenetration - 0.018f) * 0.22f, 0.0f, 0.075f);
    body.angularVelocity *= 1.0f - Clamp((0.45f + beachContact * 1.10f) * dt, 0.0f, 0.035f);
}

RenderedHullContact CustomOceanApp::ComputeRenderedHullContact() const {
    const RigidBodyState& body = simulator_.GetState();
    const Vec3 basisRight = NormalizeOr(body.orientation.Rotate(Vec3::Right()), Vec3::Right());
    const Vec3 basisUp = NormalizeOr(body.orientation.Rotate(Vec3::Up()), Vec3::Up());
    const Vec3 basisForward = NormalizeOr(body.orientation.Rotate(Vec3::Forward()), Vec3::Forward());
    const Quat visualPitch =
        Quat::FromAxisAngle(Vec3::Right(), preset_.visualMeshPitchOffsetRadians);
    const auto transformVisualPoint = [&](const Vec3& local) {
        const Vec3 visualLocal = visualPitch.Rotate(local) + preset_.visualMeshLocalOffset;
        return body.position +
            basisRight * visualLocal.x +
            basisUp * visualLocal.y +
            basisForward * visualLocal.z;
    };

    const std::vector<PlaningHullSectionGeometry>& sections =
        hydro_.GetPlaningHullSections();
    if (sections.size() >= 4) {
        struct ZoneSum {
            float contact = 0.0f;
            int count = 0;
        };
        ZoneSum aft;
        ZoneSum mid;
        ZoneSum fore;
        const float minZ = sections.front().localZ;
        const float maxZ = sections.back().localZ;
        const float range = std::max(maxZ - minZ, 0.01f);
        const float visualKeelCorrection =
            -std::max(hydro_.GetParams().visualPhysicsWaterlineError, 0.0f);
        const auto pointContact = [&](Vec3 local) {
            local.y += visualKeelCorrection;
            const Vec3 world = body.position +
                basisRight * local.x +
                basisUp * local.y +
                basisForward * local.z;
            const WaterSample sample = ocean_.Sample(world);
            return SmoothStep(-0.035f, 0.11f, sample.height - world.y);
        };
        for (const PlaningHullSectionGeometry& section : sections) {
            const float keel = pointContact(section.keelLocal);
            const float port = pointContact(section.portChineLocal);
            const float starboard = pointContact(section.starboardChineLocal);
            const float sectionContact =
                keel * 0.35f + port * 0.325f + starboard * 0.325f;
            const float fraction = Saturate((section.localZ - minZ) / range);
            ZoneSum* zone = fraction < 0.34f ? &aft : (fraction < 0.67f ? &mid : &fore);
            zone->contact += sectionContact;
            ++zone->count;
        }
        const auto average = [](const ZoneSum& zone) {
            return zone.count > 0 ? Saturate(zone.contact / static_cast<float>(zone.count)) : 0.0f;
        };
        RenderedHullContact contact;
        contact.aft = average(aft);
        contact.mid = average(mid);
        contact.fore = average(fore);
        contact.total = std::max(contact.aft, std::max(contact.mid, contact.fore));
        return contact;
    }

    const float length = std::max(preset_.hullDimensions.length, 1.0f);
    const float beam = std::max(preset_.hullDimensions.beam, 0.5f);
    const float halfBeam = beam * 0.5f;
    const float keelY =
        preset_.hullDimensions.transomChineY -
        std::tan(Radians(preset_.hullDimensions.deadriseDegrees)) * halfBeam;

    const auto probeContact = [&](const Vec3& localProbe) {
        const Vec3 probe = transformVisualPoint(localProbe);
        const WaterSample sample = ocean_.Sample(probe);
        const float visualDepth = sample.height - probe.y;
        return SmoothStep(-0.045f, 0.18f, visualDepth);
    };
    const auto zoneContact = [&](const auto& probes) {
        float contactSum = 0.0f;
        float contactMax = 0.0f;
        for (const Vec3& localProbe : probes) {
            const float contact = probeContact(localProbe);
            contactSum += contact;
            contactMax = std::max(contactMax, contact);
        }
        const float meanContact = contactSum / static_cast<float>(probes.size());
        return Saturate(contactMax * 0.72f + meanContact * 0.48f);
    };

    const std::array<Vec3, 4> aftProbes = {{
        Vec3(0.0f, keelY, -length * 0.48f),
        Vec3(-beam * 0.40f, preset_.hullDimensions.transomChineY, -length * 0.40f),
        Vec3(beam * 0.40f, preset_.hullDimensions.transomChineY, -length * 0.40f),
        Vec3(0.0f, keelY, -length * 0.32f),
    }};
    const std::array<Vec3, 4> midProbes = {{
        Vec3(0.0f, keelY, -length * 0.18f),
        Vec3(0.0f, keelY, length * 0.02f),
        Vec3(-beam * 0.43f, preset_.hullDimensions.transomChineY + 0.02f, length * 0.05f),
        Vec3(beam * 0.43f, preset_.hullDimensions.transomChineY + 0.02f, length * 0.05f),
    }};
    const std::array<Vec3, 4> foreProbes = {{
        Vec3(0.0f, keelY + preset_.hullDimensions.bowKeelRise * 0.34f, length * 0.43f),
        Vec3(0.0f, keelY + preset_.hullDimensions.bowKeelRise * 0.18f, length * 0.28f),
        Vec3(-beam * 0.30f, preset_.hullDimensions.transomChineY + 0.06f, length * 0.28f),
        Vec3(beam * 0.30f, preset_.hullDimensions.transomChineY + 0.06f, length * 0.28f),
    }};

    RenderedHullContact contact;
    contact.aft = zoneContact(aftProbes);
    contact.mid = zoneContact(midProbes);
    contact.fore = zoneContact(foreProbes);
    contact.total = std::max(contact.aft, std::max(contact.mid, contact.fore));
    return contact;
}

void CustomOceanApp::FixedStep() {
    const bool stillWater = currentPreset_ == CustomOceanPreset::Still;
    ocean_.AdvanceTime(kPhysicsDt);
    ocean_.WakeBuffer().Recenter(simulator_.GetState().position);
    ocean_.WakeBuffer().Advance(kPhysicsDt, ocean_.GetProfile());

    BoatInput physicsInput = input_;
    physicsInput.throttle = throttleAssist_.Update(
        input_.throttle,
        hydro_.GetLastDebugState(),
        kPhysicsDt,
        autoThrottleman_);
    simulator_.Step(hydro_, physicsInput, kPhysicsDt, ocean_);
    ApplyRouteGrounding(kPhysicsDt);
    const RenderedHullContact hullContact = ComputeRenderedHullContact();
    liveHullContact01_ = hullContact.total;
    liveHullAftContact01_ = hullContact.aft;
    liveHullMidContact01_ = hullContact.mid;
    liveHullForeContact01_ = hullContact.fore;
    const HydroDebugState& contactDebug = hydro_.GetLastDebugState();
    const bool highSpeedHullAudit =
        contactDebug.planingLengthFroude >=
        std::max(preset_.hydroParams.sprayRootMinimumFroude, 0.70f);
    const bool hullOneContact =
        highSpeedHullAudit &&
        ((liveHullAftContact01_ > 0.72f &&
          liveHullMidContact01_ > 0.72f &&
          liveHullForeContact01_ > 0.72f) ||
         (contactDebug.maximumHullSideImmersion > 0.18f && liveHullContact01_ > 0.80f));
    sustainedHullOneSeconds_ = hullOneContact
        ? sustainedHullOneSeconds_ + kPhysicsDt
        : 0.0f;
    if (!staticWaterlineCalibration_ && !stillWater) {
        UpdateVfx(kPhysicsDt);
        EmitKelvinWakeSplats(kPhysicsDt);
    } else if (stillWater) {
        wakeSplatDistance_ = 0.0f;
    }
}

void CustomOceanApp::UpdateVfx(float dt) {
    const RigidBodyState& body = simulator_.GetState();
    const HydroDebugState& debug = hydro_.GetLastDebugState();
    BoatWaterVfxInput vfxInput;
    vfxInput.body = &body;
    vfxInput.hydro = &debug;
    vfxInput.params = &preset_.hydroParams;
    vfxInput.water = &ocean_;
    vfxInput.cameraPosition = body.position + Vec3(0.0f, 5.0f, -12.0f);
    vfxInput.fixedDt = dt;
    vfxInput.timeSeconds = ocean_.GetTime();
    vfxInput.hullLength = preset_.hullDimensions.length;
    vfxInput.beam = preset_.hullDimensions.beam;
    vfxInput.visible = true;
    vfxInput.surfaceContext.kind = BoatWaterSurfaceKind::OpenOcean;
    waterVfx_.Update(vfxInput);
    EmitWaveCrestSpray(dt);

    const bool anyHullSurfaceContact = liveHullContact01_ > 0.12f;
    const bool aftSurfaceContact = liveHullAftContact01_ > 0.12f;
    if (!anyHullSurfaceContact) {
        return;
    }

    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());
    const float speed = std::max(debug.speedThroughWater, Length(ProjectOnPlane(body.linearVelocity, Vec3::Up())));
    const float speedWidthScale = Clamp(0.68f + speed * 0.010f, 0.68f, 1.08f);
    const float speedLengthScale = Clamp(0.78f + speed * 0.015f, 0.78f, 1.36f);
    const float speedFoamScale = Clamp(0.34f + speed * 0.006f, 0.34f, 0.68f);
    const float speedEnergyScale = Clamp(0.72f + speed * 0.050f, 0.72f, 2.65f);
    const float spreadScale = SmoothStep(8.0f, 30.0f, speed) * 0.42f;
    const auto isAttachedWakeEffect = [](BoatWaterEffectKind kind) {
        return kind == BoatWaterEffectKind::RunningSurface ||
            kind == BoatWaterEffectKind::Chine ||
            kind == BoatWaterEffectKind::WakeArm ||
            kind == BoatWaterEffectKind::SternWave ||
            kind == BoatWaterEffectKind::WakeRipple ||
            kind == BoatWaterEffectKind::Propeller ||
            kind == BoatWaterEffectKind::Wash;
    };
    for (const BoatWaterFoamSplat& splat : waterVfx_.GetFoamSplats()) {
        if (!aftSurfaceContact && isAttachedWakeEffect(splat.kind)) {
            continue;
        }
        BoatWaterFoamSplat scaled = splat;
        scaled.radius *= speedWidthScale;
        scaled.stretch *= speedLengthScale;
        float kindScale = 0.42f;
        if (scaled.kind == BoatWaterEffectKind::RunningSurface) {
            kindScale = 0.12f;
            scaled.radius *= 0.62f;
            scaled.stretch *= 0.62f;
        } else if (scaled.kind == BoatWaterEffectKind::WakeArm ||
                   scaled.kind == BoatWaterEffectKind::SternWave ||
                   scaled.kind == BoatWaterEffectKind::WakeRipple) {
            kindScale = 0.16f;
            scaled.radius *= 0.64f;
            scaled.stretch *= 0.74f;
        } else if (scaled.kind == BoatWaterEffectKind::Chine) {
            kindScale = 0.30f;
            scaled.radius *= 0.72f;
            scaled.stretch *= 0.74f;
        } else if (scaled.kind == BoatWaterEffectKind::Bow ||
                   scaled.kind == BoatWaterEffectKind::Entry ||
                   scaled.kind == BoatWaterEffectKind::Propeller ||
                   scaled.kind == BoatWaterEffectKind::Wash) {
            kindScale = 0.48f;
        }
        scaled.intensity = Saturate(splat.intensity * speedFoamScale * kindScale);
        if (scaled.intensity <= 0.015f) {
            continue;
        }
        if (scaled.kind == BoatWaterEffectKind::Bow ||
            scaled.kind == BoatWaterEffectKind::Chine ||
            scaled.kind == BoatWaterEffectKind::WakeArm) {
            const float side = Dot(ProjectOnPlane(scaled.direction, Vec3::Up()), right);
            if (std::abs(side) > 0.025f) {
                scaled.direction =
                    NormalizeOr(scaled.direction + right * (std::copysign(spreadScale, side)), scaled.direction);
            }
        }
        ocean_.WakeBuffer().AddFoamSplat(scaled);
    }
    for (const BoatWaterDisturbanceImpulse& impulse : waterVfx_.GetDisturbanceImpulses()) {
        if (!aftSurfaceContact && isAttachedWakeEffect(impulse.kind)) {
            continue;
        }
        BoatWaterDisturbanceImpulse scaled = impulse;
        scaled.radius *= Clamp(0.90f + speed * 0.022f, 0.90f, 1.72f);
        scaled.strength = Clamp(impulse.strength * speedEnergyScale, -1.0f, 1.0f);
        ocean_.WakeBuffer().AddDisturbance(scaled);
    }
}

void CustomOceanApp::EmitWaveCrestSpray(float dt) {
    const CustomOceanProfile& profile = ocean_.GetProfile();
    if (profile.appearance.appearance == CustomOceanAppearance::KeyWestSandFlats) {
        return;
    }

    const float seaHeight =
        std::sqrt(profile.significantWaveHeight * profile.significantWaveHeight +
            profile.swellHeight * profile.swellHeight);
    if (seaHeight < 1.15f || profile.windSpeed < 4.0f) {
        return;
    }

    const std::vector<CustomOceanComponent>& components = ocean_.GetComponents();
    if (components.empty()) {
        return;
    }

    const RigidBodyState& body = simulator_.GetState();
    const Vec3 forward = NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());
    const Vec3 windDirection =
        NormalizeOr(ProjectOnPlane(profile.windDirection, Vec3::Up()), forward);
    const float time = ocean_.GetTime();
    const int attempts = seaHeight > 3.5f ? 7 : 4;
    const int componentCount = std::min<int>(static_cast<int>(components.size()), kMaxGpuOceanComponents);

    for (int attempt = 0; attempt < attempts; ++attempt) {
        const float ahead = -10.0f + Random01(rngState_) * 78.0f;
        const float lateral = (Random01(rngState_) - 0.5f) * 72.0f;
        Vec3 probe = body.position + forward * ahead + right * lateral;
        if (Length(ProjectOnPlane(probe - cameraPosition_, Vec3::Up())) > 150.0f) {
            continue;
        }

        float heightDelta = 0.0f;
        float dhdx = 0.0f;
        float dhdz = 0.0f;
        float dDxDx = 0.0f;
        float dDxDz = 0.0f;
        float dDzDx = 0.0f;
        float dDzDz = 0.0f;
        Vec3 horizontalDisplacement = Vec3::Zero();
        Vec3 dominantDirection = windDirection;
        float dominantAmplitude = 0.0f;

        for (int i = 0; i < componentCount; ++i) {
            const CustomOceanComponent& component = components[static_cast<std::size_t>(i)];
            const Vec3 direction3 = NormalizeOr(ProjectOnPlane(component.direction, Vec3::Up()), Vec3::Forward());
            const float dirX = direction3.x;
            const float dirZ = direction3.z;
            const float amplitude = component.amplitude;
            const float wavelength = std::max(component.wavelength, 0.01f);
            const float steepness = component.steepness;
            const float crestSharpness = component.crestSharpness;
            const float k = kTwoPi / wavelength;
            const float theta = k * (dirX * probe.x + dirZ * probe.z) -
                component.angularFrequency * time +
                component.phase;
            const float s = std::sin(theta);
            const float c = std::cos(theta);
            const float sin2 = std::sin(theta * 2.0f);
            const float cos2 = std::cos(theta * 2.0f);
            const float sin3 = std::sin(theta * 3.0f);
            const float cos3 = std::cos(theta * 3.0f);
            const float shape = std::min(0.5f * crestSharpness * k * amplitude * amplitude, amplitude * 0.42f);
            const float shape3 = std::min(
                0.16f * crestSharpness * crestSharpness * k * k * amplitude * amplitude * amplitude,
                amplitude * 0.16f);
            const float positiveCrest = Saturate(s);
            const float crestBlade = positiveCrest * positiveCrest * positiveCrest;
            const float crestNeedle = crestBlade * positiveCrest;
            const float choppiness = Saturate(steepness * (2.05f + crestSharpness * 1.90f));
            const float crestPull = 1.05f + (1.85f - 1.05f) * crestBlade;
            const float chopAmplitude = std::min(amplitude * choppiness * crestPull, wavelength * 0.20f);
            horizontalDisplacement += direction3 * (chopAmplitude * c);
            const float jacobianTerm = -chopAmplitude * k * s;
            dDxDx += jacobianTerm * dirX * dirX;
            dDxDz += jacobianTerm * dirX * dirZ;
            dDzDx += jacobianTerm * dirZ * dirX;
            dDzDz += jacobianTerm * dirZ * dirZ;

            const float crestLift =
                std::min(amplitude * (0.22f + crestSharpness * 0.44f + steepness * 0.48f), amplitude * 0.85f) *
                crestNeedle;
            heightDelta += amplitude * s - shape * cos2 - shape3 * sin3 + crestLift;
            const float slope =
                amplitude * steepness * k * c +
                2.0f * shape * steepness * k * sin2 -
                3.0f * shape3 * steepness * k * cos3 +
                std::min(amplitude * (0.22f + crestSharpness * 0.44f + steepness * 0.48f), amplitude * 0.85f) *
                    4.0f * positiveCrest * positiveCrest * positiveCrest *
                    k * c;
            dhdx += slope * dirX;
            dhdz += slope * dirZ;

            if (amplitude > dominantAmplitude) {
                dominantAmplitude = amplitude;
                dominantDirection = direction3;
            }
        }

        const float totalSlope = Length(Vec3(dhdx, 0.0f, dhdz));
        const float rawJacobian = (1.0f + dDxDx) * (1.0f + dDzDz) - dDxDz * dDzDx;
        const float jacobianBreak = Saturate(1.0f - SmoothStep(0.22f, 0.76f, rawJacobian));
        const float breakerCue =
            jacobianBreak *
            SmoothStep(0.055f, 0.30f, totalSlope) *
            SmoothStep(
                profile.whitecapHeightStart * 0.20f,
                std::max(profile.whitecapHeightFull * 0.62f, profile.whitecapHeightStart + 0.001f),
                std::max(heightDelta, 0.0f));
        if (breakerCue < 0.20f || Random01(rngState_) > breakerCue * Clamp(dt * 3.0f, 0.010f, 0.040f)) {
            continue;
        }

        probe += horizontalDisplacement;
        probe.y = profile.meanHeight + heightDelta + 0.18f + Random01(rngState_) * 0.18f;

        BoatSprayParticle particle;
        particle.position = probe;
        particle.velocity =
            windDirection * (0.65f + profile.windSpeed * 0.10f) +
            dominantDirection * (0.35f + breakerCue * 0.65f) +
            Vec3::Up() * (0.45f + breakerCue * 1.25f + Random01(rngState_) * 0.45f);
        particle.lifetime = 0.34f + Random01(rngState_) * 0.46f;
        particle.radius = 0.13f + breakerCue * 0.34f;
        particle.intensity = Saturate(breakerCue * (0.55f + seaHeight * 0.05f));
        particle.kind = BoatWaterEffectKind::WaveCrest;
        waterVfx_.EmitExternalSpray(particle);
    }
}

void CustomOceanApp::EmitKelvinWakeSplats(float dt) {
    const RigidBodyState& body = simulator_.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 aft = -forward;
    const float speed = Length(ProjectOnPlane(body.linearVelocity, Vec3::Up()));
    if (speed < 2.0f) {
        return;
    }

    const bool aftSurfaceContact = liveHullAftContact01_ > 0.12f;
    if (!aftSurfaceContact) {
        wakeSplatDistance_ = 0.0f;
        return;
    }

    wakeSplatDistance_ += speed * dt;
    const float spacing = Clamp(1.25f + speed * 0.030f, 1.25f, 2.25f);
    if (wakeSplatDistance_ < spacing) {
        return;
    }
    wakeSplatDistance_ = 0.0f;

    const float speedBlend = SmoothStep(2.0f, 28.0f, speed);
    const float widthScale = Clamp(0.78f + speed * 0.034f, 0.78f, 2.28f);
    const float lengthScale = Clamp(0.90f + speed * 0.055f, 0.90f, 2.95f);
    const float energyScale = Clamp(0.64f + speed * 0.052f, 0.64f, 2.75f);
    const float foamScale = Clamp(std::exp(std::max(speed - 7.0f, 0.0f) * 0.052f), 0.80f, 3.60f);
    const float spreadDegrees = 4.5f + speedBlend * 4.0f + Clamp((speed - 14.0f) * 0.26f, 0.0f, 5.0f);
    const float beam = preset_.hullDimensions.beam;
    const Vec3 stern = body.position - forward * (preset_.hullDimensions.length * 0.58f);
    const float jitter = (Random01(rngState_) - 0.5f) * beam * 0.12f;
    const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());

    CustomOceanWakeSplat center;
    center.position = stern + right * jitter;
    center.direction = aft;
    center.radius = Clamp(beam * (0.22f + 0.12f * speedBlend) * widthScale, 0.50f, 2.45f);
    center.stretch = Clamp((3.6f + speed * 0.11f) * lengthScale, 3.8f, 16.8f);
    center.displacement = -0.010f * speedBlend * energyScale;
    center.foam = Saturate((0.060f + 0.125f * speedBlend) * foamScale);
    center.flatten = Saturate((0.18f + 0.22f * speedBlend) * Clamp(0.75f + speed * 0.025f, 0.75f, 1.65f));
    center.turbulence = Saturate((0.12f + 0.28f * speedBlend) * energyScale);
    center.directionalTaper = 0.92f;
    center.breakup = 0.64f;
    ocean_.WakeBuffer().AddSplat(center);

    for (float sign : {-1.0f, 1.0f}) {
        CustomOceanWakeSplat shoulder;
        shoulder.position = stern + right * (sign * beam * (0.24f + 0.10f * speedBlend) * widthScale);
        shoulder.direction = RotateHorizontal(aft, sign * Radians(spreadDegrees));
        shoulder.radius = Clamp(beam * (0.16f + 0.08f * speedBlend) * widthScale, 0.36f, 1.75f);
        shoulder.stretch = Clamp((3.2f + speed * 0.10f) * lengthScale, 3.4f, 14.6f);
        shoulder.displacement = (0.004f + 0.009f * speedBlend) * energyScale;
        shoulder.foam = Saturate((0.052f + 0.105f * speedBlend) * foamScale);
        shoulder.flatten = Saturate((0.06f + 0.08f * speedBlend) * energyScale);
        shoulder.turbulence = Saturate((0.07f + 0.15f * speedBlend) * energyScale);
        shoulder.directionalTaper = 0.88f;
        shoulder.breakup = 0.58f;
        shoulder.foamEdgeBias = 0.34f;
        ocean_.WakeBuffer().AddSplat(shoulder);
    }

    const float kelvin = Radians(kKelvinWakeAngle + speedBlend * 3.8f + Clamp((speed - 16.0f) * 0.18f, 0.0f, 4.0f));
    for (float sign : {-1.0f, 1.0f}) {
        CustomOceanWakeSplat arm;
        arm.position = stern - forward * (0.8f + Random01(rngState_) * 1.2f);
        arm.direction = RotateHorizontal(aft, sign * kelvin);
        arm.radius = Clamp((0.44f + speed * 0.013f) * widthScale, 0.44f, 1.95f);
        arm.stretch = Clamp((5.8f + speed * 0.18f) * lengthScale, 5.8f, 24.0f);
        arm.displacement = (0.014f + 0.022f * speedBlend) * energyScale;
        arm.foam = Saturate((0.020f + 0.052f * speedBlend) * foamScale);
        arm.flatten = Saturate((0.012f + 0.024f * speedBlend) * energyScale);
        arm.turbulence = Saturate((0.018f + 0.038f * speedBlend) * energyScale);
        arm.directionalTaper = 0.80f;
        arm.breakup = 0.46f;
        arm.foamEdgeBias = 0.72f;
        ocean_.WakeBuffer().AddSplat(arm);
    }
}

void CustomOceanApp::Update(float dt) {
    const float speed = Length(ProjectOnPlane(simulator_.GetState().linearVelocity, Vec3::Up()));
    const RenderedHullContact hullContact = ComputeRenderedHullContact();
    liveHullContact01_ = hullContact.total;
    liveHullAftContact01_ = hullContact.aft;
    liveHullMidContact01_ = hullContact.mid;
    liveHullForeContact01_ = hullContact.fore;
    if (staticWaterlineCalibration_) {
        input_.throttle = 0.0f;
        input_.steering = 0.0f;
        input_.trim = 0.0f;
        input_.trimTabs = 0.0f;
        input_.trimTabBalance = 0.0f;
        manualTrimOffset_ = 0.0f;
    } else {
        input_.throttle = keyReverse_ ? -1.0f : (keyForward_ ? 1.0f : 0.0f);
        input_.steering = (keyRight_ ? 1.0f : 0.0f) + (keyLeft_ ? -1.0f : 0.0f);
        manualTrimOffset_ += (keyTrimUp_ ? 1.0f : 0.0f) * dt * 0.45f;
        manualTrimOffset_ -= (keyTrimDown_ ? 1.0f : 0.0f) * dt * 0.45f;
        manualTrimOffset_ = Clamp(manualTrimOffset_, -0.22f, 0.22f);
        const float scheduledTrim =
            Clamp(0.035f + 0.095f * SmoothStep(8.0f, 32.0f, speed) + manualTrimOffset_, -0.22f, 0.42f);
        const float trimOutAuthority = SmoothStep(0.10f, 0.46f, liveHullAftContact01_);
        input_.trim = scheduledTrim > 0.0f
            ? scheduledTrim * trimOutAuthority
            : scheduledTrim;
        const float planingRelief =
            SmoothStep(0.75f, 1.20f, hydro_.GetLastDebugState().lengthFroude);
        input_.trimTabs = 0.16f * (1.0f - planingRelief);
        input_.trimTabBalance = 0.0f;
    }

    physicsAccumulator_ += std::min(dt, 0.05f);
    int steps = 0;
    while (physicsAccumulator_ >= kPhysicsDt && steps < 8) {
        FixedStep();
        physicsAccumulator_ -= kPhysicsDt;
        ++steps;
    }

    UpdateCameraMatrix();
    UpdateWindowTitle(dt);
}

void CustomOceanApp::UpdateCameraMatrix() {
    const RigidBodyState& body = simulator_.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    Vec3 eye;
    Vec3 target;
    if (cameraMode_ == CameraMode::WakeInspect) {
        const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());
        const Vec3 aft = -forward;
        const Vec3 wakeViewDirection = NormalizeOr(aft + right * 0.34f, aft);
        eye = body.position + wakeViewDirection * 46.0f + Vec3::Up() * 21.0f;
        target = body.position + aft * 16.0f + Vec3::Up() * 1.1f;
    } else if (cameraMode_ == CameraMode::SideInspect) {
        const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());
        eye = body.position + right * 58.0f - forward * 3.5f + Vec3::Up() * 13.5f;
        target = body.position + forward * 1.5f + Vec3::Up() * 1.15f;
    } else if (cameraMode_ == CameraMode::CoastInspect) {
        const Vec3 shoreward = NormalizeOr(
            -RouteShoreNormal(body.position),
            forward);
        const Vec3 coastRight = NormalizeOr(Cross(Vec3::Up(), shoreward), Vec3::Right());
        eye = body.position - shoreward * 105.0f + coastRight * 115.0f + Vec3::Up() * 145.0f;
        target = body.position + shoreward * 92.0f + Vec3::Up() * 0.5f;
    } else {
        const Vec3 chaseDirection =
            NormalizeOr(Quat::FromAxisAngle(Vec3::Up(), cameraYawOffset_).Rotate(-forward), -forward);
        const float horizontal = std::cos(cameraPitch_) * cameraDistance_;
        const float vertical = std::sin(cameraPitch_) * cameraDistance_;
        eye = body.position + chaseDirection * horizontal + Vec3::Up() * vertical;
        target = body.position + Vec3::Up() * 1.9f + forward * 4.2f;
    }

    const XMVECTOR eyeV = XMVectorSet(eye.x, eye.y, eye.z, 1.0f);
    const XMVECTOR targetV = XMVectorSet(target.x, target.y, target.z, 1.0f);
    const XMVECTOR upV = XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f);
    const XMMATRIX view = XMMatrixLookAtLH(eyeV, targetV, upV);
    const float aspect = static_cast<float>(std::max(width_, 1)) / static_cast<float>(std::max(height_, 1));
    const XMMATRIX proj = XMMatrixPerspectiveFovLH(Radians(60.0f), aspect, 0.10f, 4600.0f);
    worldToClip_ = view * proj;
    cameraPosition_ = eye;
}

void CustomOceanApp::BuildOceanVertices() {
    oceanVertices_.resize(static_cast<std::size_t>(kOceanGrid * kOceanGrid));
    const float domain = kOceanRenderDomainMeters;
    const float half = domain * 0.5f;
    const auto shapedCoordinate = [half](int index) {
        const float linear =
            (static_cast<float>(index) / static_cast<float>(kOceanGrid - 1)) * 2.0f - 1.0f;
        const float sign = linear < 0.0f ? -1.0f : 1.0f;
        const float magnitude = std::abs(linear);
        const float curved = sign * std::pow(magnitude, 2.05f);
        const float shaped = linear * 0.20f + curved * 0.80f;
        return shaped * half;
    };

    for (int z = 0; z < kOceanGrid; ++z) {
        for (int x = 0; x < kOceanGrid; ++x) {
            const Vec3 local(
                shapedCoordinate(x),
                0.0f,
                shapedCoordinate(z));
            const Vec3 color(0.050f, 0.330f, 0.395f);

            oceanVertices_[static_cast<std::size_t>(z * kOceanGrid + x)] = Vertex{
                local.x, local.y, local.z,
                0.0f, 1.0f, 0.0f,
                color.x, color.y, color.z, 1.0f,
                static_cast<float>(x) / static_cast<float>(kOceanGrid - 1),
                static_cast<float>(z) / static_cast<float>(kOceanGrid - 1)};
        }
    }
}

bool CustomOceanApp::EnsureWakeTexture() {
    const int resolution = ocean_.WakeBuffer().GetResolution();
    if (resolution <= 0) {
        return false;
    }
    if (wakeTexture_ && wakeSrv_ && wakeTextureResolution_ == resolution) {
        return true;
    }

    wakeSrv_.Reset();
    wakeTexture_.Reset();
    wakeTextureResolution_ = 0;

    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = static_cast<UINT>(resolution);
    desc.Height = static_cast<UINT>(resolution);
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
    desc.SampleDesc.Count = 1;
    desc.Usage = D3D11_USAGE_DEFAULT;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(device_->CreateTexture2D(&desc, nullptr, &wakeTexture_))) {
        lastError_ = "CreateTexture2D failed for custom ocean wake texture";
        return false;
    }

    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc{};
    srvDesc.Format = desc.Format;
    srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    srvDesc.Texture2D.MipLevels = 1;
    if (FAILED(device_->CreateShaderResourceView(wakeTexture_.Get(), &srvDesc, &wakeSrv_))) {
        lastError_ = "CreateShaderResourceView failed for custom ocean wake texture";
        wakeTexture_.Reset();
        return false;
    }

    wakeTextureResolution_ = resolution;
    return true;
}

void CustomOceanApp::UpdateOceanGpuResources() {
    if (!EnsureWakeTexture()) {
        return;
    }

    const std::vector<CustomOceanWakeSample>& cells = ocean_.WakeBuffer().GetCells();
    if (!cells.empty()) {
        wakeUpload_.resize(cells.size());
        for (std::size_t i = 0; i < cells.size(); ++i) {
            const CustomOceanWakeSample& cell = cells[i];
            wakeUpload_[i] = XMFLOAT4(
                cell.displacement,
                Saturate(cell.foam),
                Saturate(cell.flatten),
                std::max(Saturate(cell.turbulence) * 0.49f, Saturate(cell.hullMask)));
        }
        context_->UpdateSubresource(
            wakeTexture_.Get(),
            0,
            nullptr,
            wakeUpload_.data(),
            static_cast<UINT>(wakeTextureResolution_ * sizeof(XMFLOAT4)),
            0);
    }

    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(context_->Map(oceanConstantsBuffer_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
        return;
    }

    OceanConstants constants{};
    const RigidBodyState& body = simulator_.GetState();
    const CustomOceanProfile& profile = ocean_.GetProfile();
    const std::vector<CustomOceanComponent>& components = ocean_.GetComponents();
    const int componentCount = std::min<int>(static_cast<int>(components.size()), kMaxGpuOceanComponents);
    const Vec3 wakeCenter = ocean_.WakeBuffer().GetCenter();
    constants.centerDomainTimeCount = XMFLOAT4(
        body.position.x,
        body.position.z,
        ocean_.GetTime(),
        static_cast<float>(componentCount));
    constants.profile = XMFLOAT4(
        profile.meanHeight,
        profile.gravity,
        std::sqrt(
            profile.significantWaveHeight * profile.significantWaveHeight +
            profile.swellHeight * profile.swellHeight),
        profile.crestSharpness);
    constants.whitecap = XMFLOAT4(
        profile.whitecapSlopeStart,
        profile.whitecapSlopeFull,
        profile.whitecapHeightStart,
        profile.whitecapHeightFull);
    constants.wakeCenterDomain = XMFLOAT4(
        wakeCenter.x,
        wakeCenter.z,
        ocean_.WakeBuffer().GetDomainMeters(),
        0.0f);
    constants.cameraPosition = XMFLOAT4(
        cameraPosition_.x,
        cameraPosition_.y,
        cameraPosition_.z,
        1.0f);
    const CustomOceanAppearanceProfile& appearance = profile.appearance;
    constants.appearanceParams = XMFLOAT4(
        appearance.appearance == CustomOceanAppearance::KeyWestSandFlats ? 1.0f : 0.0f,
        appearance.shallowDepthMeters,
        appearance.deepDepthMeters,
        appearance.clarityMeters);
    constants.bottomParams = XMFLOAT4(
        appearance.seagrassCoverage,
        appearance.sandbarScaleMeters,
        appearance.seagrassPatchScaleMeters,
        appearance.glintStrength);
    constants.shallowSandColor = XMFLOAT4(
        Saturate(appearance.shallowSandColor.x),
        Saturate(appearance.shallowSandColor.y),
        Saturate(appearance.shallowSandColor.z),
        1.0f);
    constants.shallowWaterColor = XMFLOAT4(
        Saturate(appearance.shallowWaterColor.x),
        Saturate(appearance.shallowWaterColor.y),
        Saturate(appearance.shallowWaterColor.z),
        1.0f);
    constants.deepWaterColor = XMFLOAT4(
        Saturate(appearance.deepWaterColor.x),
        Saturate(appearance.deepWaterColor.y),
        Saturate(appearance.deepWaterColor.z),
        1.0f);
    constants.seagrassColor = XMFLOAT4(
        Saturate(appearance.seagrassColor.x),
        Saturate(appearance.seagrassColor.y),
        Saturate(appearance.seagrassColor.z),
        1.0f);
    constants.routeOriginInvSize = XMFLOAT4(
        routeOriginXZ_.x,
        routeOriginXZ_.y,
        routeSizeMeters_.x > 0.0f ? 1.0f / routeSizeMeters_.x : 0.0f,
        routeSizeMeters_.y > 0.0f ? 1.0f / routeSizeMeters_.y : 0.0f);
    constants.routeParams = XMFLOAT4(
        routeSizeMeters_.x,
        routeSizeMeters_.y,
        routeMapEnabled_ && routeMapSrv_ ? 1.0f : 0.0f,
        routeDeepDepthMeters_);
    constants.fogParams = XMFLOAT4(
        kOceanFogStartMeters,
        kOceanFogEndMeters,
        kOceanDetailFadeStartMeters,
        kOceanDetailFadeEndMeters);
    constants.visualDebugParams = XMFLOAT4(
        squallDebugView_ ? 1.0f : 0.0f,
        coastlineDebugView_ ? 1.0f : 0.0f,
        0.0f,
        0.0f);
    const NearShoreWaveModel& nearShoreWaves = ocean_.GetNearShoreWaveModel();
    constants.nearShoreParams = nearShoreWaves.IsValid()
        ? XMFLOAT4(
              nearShoreWaves.GetAngularFrequency(),
              nearShoreWaves.EstimateHorizontalRunupMeters(),
              nearShoreWaves.GetDeepWaterWavelengthMeters(),
              nearShoreWaves.GetProfile().significantWaveHeight)
        : XMFLOAT4(0.0f, 0.0f, 0.0f, 0.0f);

    for (int i = 0; i < componentCount; ++i) {
        const CustomOceanComponent& component = components[static_cast<std::size_t>(i)];
        const Vec3 direction = NormalizeOr(ProjectOnPlane(component.direction, Vec3::Up()), Vec3::Forward());
        constants.waveDirAmp[i] = XMFLOAT4(
            direction.x,
            direction.z,
            component.amplitude,
            component.wavelength);
        constants.wavePhaseOmegaSteepCrest[i] = XMFLOAT4(
            component.phase,
            component.angularFrequency,
            component.steepness,
            component.crestSharpness);
    }

    std::memcpy(mapped.pData, &constants, sizeof(constants));
    context_->Unmap(oceanConstantsBuffer_.Get(), 0);
}

void CustomOceanApp::BuildBoatVertices() {
    boatVertices_.clear();
    boatVertices_.reserve(std::min<std::size_t>(visualMesh_.vertices.size(), kMaxBoatVertices));
    const RigidBodyState& body = simulator_.GetState();
    const Vec3 basisRight = NormalizeOr(body.orientation.Rotate(Vec3::Right()), Vec3::Right());
    const Vec3 basisUp = NormalizeOr(body.orientation.Rotate(Vec3::Up()), Vec3::Up());
    const Vec3 basisForward = NormalizeOr(body.orientation.Rotate(Vec3::Forward()), Vec3::Forward());
    auto transformPoint = [&](const Vec3& local) {
        return body.position +
            basisRight * local.x +
            basisUp * local.y +
            basisForward * local.z;
    };
    auto transformDirection = [&](const Vec3& local) {
        return NormalizeOr(
            basisRight * local.x +
                basisUp * local.y +
                basisForward * local.z,
            Vec3::Up());
    };
    const Quat visualPitch =
        Quat::FromAxisAngle(Vec3::Right(), preset_.visualMeshPitchOffsetRadians);
    const auto visualLocalPosition = [&](const Vec3& local) {
        return visualPitch.Rotate(local) + preset_.visualMeshLocalOffset;
    };
    const auto visualLocalNormal = [&](const Vec3& local) {
        return visualPitch.Rotate(local);
    };

    if (visualMesh_.IsValid()) {
        for (const VisualVertex& vertex : visualMesh_.vertices) {
            if (boatVertices_.size() >= kMaxBoatVertices) {
                break;
            }
            const Vec3 worldPosition = transformPoint(visualLocalPosition(vertex.localPosition));
            const Vec3 worldNormal = transformDirection(visualLocalNormal(vertex.localNormal));
            const Vec3 color = vertex.localColor;
            boatVertices_.push_back(Vertex{
                worldPosition.x,
                worldPosition.y,
                worldPosition.z,
                worldNormal.x,
                worldNormal.y,
                worldNormal.z,
                color.x,
                color.y,
                color.z,
                1.0f,
                vertex.u,
                vertex.v});
        }
        return;
    }

    const Vec3 forward = body.orientation.Rotate(Vec3::Forward());
    const Vec3 right = body.orientation.Rotate(Vec3::Right());
    const Vec3 up = body.orientation.Rotate(Vec3::Up());
    const float length = preset_.hullDimensions.length;
    const float beam = preset_.hullDimensions.beam;
    const Vec3 bow = body.position + forward * (length * 0.50f);
    const Vec3 stern = body.position - forward * (length * 0.50f);
    const Vec3 deck = body.position + up * 0.80f;
    const Vec3 color(1.0f, 0.28f, 0.04f);
    PushTriangle(boatVertices_, bow, stern + right * beam, deck, up, color);
    PushTriangle(boatVertices_, stern - right * beam, bow, deck, up, color);
}

void CustomOceanApp::BuildSprayVertices() {
    sprayVertices_.clear();
    sprayVertices_.reserve(kMaxSprayVertices);

    const auto waterSurfacePoint = [&](const Vec3& world) {
        const WaterSample sample = ocean_.Sample(world);
        return Vec3(world.x, sample.height + 0.045f, world.z);
    };

    const auto pushVertex = [&](const Vec3& position, const Vec3& normal, const Vec3& color, float alpha, float u, float v) {
        sprayVertices_.push_back(Vertex{
            position.x,
            position.y,
            position.z,
            normal.x,
            normal.y,
            normal.z,
            color.x,
            color.y,
            color.z,
            alpha,
            u,
            v});
    };

    const auto pushTriangle = [&](const Vec3& a,
                                  const Vec3& b,
                                  const Vec3& c,
                                  const Vec3& normal,
                                  const Vec3& color,
                                  float alphaA,
                                  float alphaB,
                                  float alphaC,
                                  const Vec3& uvA,
                                  const Vec3& uvB,
                                  const Vec3& uvC) {
        if (sprayVertices_.size() + 3u > kMaxSprayVertices) {
            return;
        }
        const Vec3 cleanNormal = NormalizeOr(normal, Vec3::Up());
        pushVertex(a, cleanNormal, color, alphaA, uvA.x, uvA.y);
        pushVertex(b, cleanNormal, color, alphaB, uvB.x, uvB.y);
        pushVertex(c, cleanNormal, color, alphaC, uvC.x, uvC.y);
    };

    const auto addWaterFoamSplat = [&](const Vec3& center,
                                       const Vec3& forward,
                                       const Vec3& right,
                                       float halfLength,
                                       float halfWidth,
                                       const Vec3& color,
                                       float alpha,
                                       float seed) {
        alpha = Saturate(alpha);
        if (alpha <= 0.018f || halfLength <= 0.02f || halfWidth <= 0.02f) {
            return;
        }

        const Vec3 f = NormalizeOr(ProjectOnPlane(forward, Vec3::Up()), Vec3::Forward());
        const Vec3 r = NormalizeOr(ProjectOnPlane(right, Vec3::Up()), Vec3::Right());
        const Vec3 c = waterSurfacePoint(center);
        constexpr int kSegments = 10;
        std::array<Vec3, kSegments> ring{};
        std::array<Vec3, kSegments> uvRing{};
        for (int i = 0; i < kSegments; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(kSegments);
            const float angle = t * 2.0f * Pi;
            const float ca = std::cos(angle);
            const float sa = std::sin(angle);
            const float jitter =
                0.76f + 0.30f *
                (0.5f + 0.5f * std::sin(seed + static_cast<float>(i) * 5.113f));
            const float frontScale =
                halfLength * (0.90f + 0.14f * std::sin(seed * 0.73f + static_cast<float>(i) * 2.071f));
            const float sideScale =
                halfWidth * (0.86f + 0.16f * std::cos(seed * 0.41f + static_cast<float>(i) * 3.719f));
            ring[static_cast<std::size_t>(i)] =
                waterSurfacePoint(center + f * (ca * frontScale * jitter) +
                    r * (sa * sideScale * jitter));
            uvRing[static_cast<std::size_t>(i)] = Vec3(0.5f + ca * 0.5f, 0.5f + sa * 0.5f, 0.0f);
        }

        const Vec3 uvCenter(0.5f, 0.5f, 0.0f);
        const float edgeAlpha = alpha * 0.06f;
        for (int i = 0; i < kSegments; ++i) {
            pushTriangle(
                c,
                ring[static_cast<std::size_t>(i)],
                ring[static_cast<std::size_t>((i + 1) % kSegments)],
                Vec3::Up(),
                color,
                alpha,
                edgeAlpha,
                edgeAlpha,
                uvCenter,
                uvRing[static_cast<std::size_t>(i)],
                uvRing[static_cast<std::size_t>((i + 1) % kSegments)]);
        }
    };

    const auto addBillboardSplat = [&](const Vec3& center,
                                       const Vec3& billboardRight,
                                       const Vec3& billboardUp,
                                       float halfWidth,
                                       float halfHeight,
                                       const Vec3& color,
                                       float alpha,
                                       float seed) {
        alpha = Saturate(alpha);
        if (alpha <= 0.018f || halfWidth <= 0.02f || halfHeight <= 0.02f) {
            return;
        }

        const Vec3 r = NormalizeOr(billboardRight, Vec3::Right());
        const Vec3 u = NormalizeOr(billboardUp, Vec3::Up());
        const Vec3 n = NormalizeOr(Cross(r, u), Vec3::Forward());
        constexpr int kSegments = 10;
        std::array<Vec3, kSegments> ring{};
        std::array<Vec3, kSegments> uvRing{};
        for (int i = 0; i < kSegments; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(kSegments);
            const float angle = t * 2.0f * Pi;
            const float ca = std::cos(angle);
            const float sa = std::sin(angle);
            const float jitter =
                0.78f + 0.28f *
                (0.5f + 0.5f * std::sin(seed + static_cast<float>(i) * 4.619f));
            ring[static_cast<std::size_t>(i)] =
                center +
                r * (ca * halfWidth * jitter) +
                u * (sa * halfHeight * jitter);
            uvRing[static_cast<std::size_t>(i)] = Vec3(0.5f + ca * 0.5f, 0.5f + sa * 0.5f, 0.0f);
        }

        const Vec3 uvCenter(0.5f, 0.5f, 0.0f);
        const float edgeAlpha = alpha * 0.04f;
        for (int i = 0; i < kSegments; ++i) {
            pushTriangle(
                center,
                ring[static_cast<std::size_t>(i)],
                ring[static_cast<std::size_t>((i + 1) % kSegments)],
                n,
                color,
                alpha,
                edgeAlpha,
                edgeAlpha,
                uvCenter,
                uvRing[static_cast<std::size_t>(i)],
                uvRing[static_cast<std::size_t>((i + 1) % kSegments)]);
        }
    };

    const auto addFoamPatchVisual = [&](const BoatFoamPatch& patch) {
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
        if (runningSurface || wakeArm || sternWave || propeller) {
            return;
        }

        float halfLength = std::max(patch.radius * std::max(patch.stretch, 0.35f), 0.04f);
        float halfWidth = std::max(patch.radius * 0.72f, 0.035f);
        if (runningSurface) {
            halfLength *= 0.92f;
            halfWidth = Clamp(
                std::max(halfWidth * 2.15f, beam * (0.48f + alpha * 0.48f)),
                0.54f,
                beam * 1.45f);

            addWaterFoamSplat(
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

        addWaterFoamSplat(
            patch.position,
            direction,
            right,
            halfLength,
            halfWidth,
            hardWhitewater ? foamWhite : foamMist,
            alpha * (runningSurface ? 0.24f : wakeArm ? 0.42f : sternWave ? 0.20f : propeller ? 0.24f : 0.58f),
            patch.position.x * 0.37f + patch.position.z * 0.61f + patch.age * 2.1f);

        if (runningSurface && alpha > 0.12f) {
            addWaterFoamSplat(
                patch.position,
                direction,
                right,
                halfLength * 0.82f,
                halfWidth * 0.58f,
                foamWhite,
                std::min(alpha * 0.12f, 0.22f),
                patch.position.x * 0.53f + patch.position.z * 0.21f + 17.0f);
        } else if (chine && alpha > 0.10f) {
            addWaterFoamSplat(
                patch.position + right * (halfWidth * 0.24f),
                direction,
                right,
                halfLength * 0.72f,
                halfWidth * 0.42f,
                foamWhite,
                std::min(alpha * 0.34f, 0.46f),
                patch.position.x * 0.67f + patch.position.z * 0.18f + 73.0f);
        } else if (wakeArm && alpha > 0.08f) {
            addWaterFoamSplat(
                patch.position,
                direction,
                right,
                halfLength * 0.92f,
                halfWidth * 1.55f,
                Vec3(0.74f, 0.91f, 0.95f),
                alpha * 0.14f,
                patch.position.x * 0.11f + patch.position.z * 0.71f + 47.0f);
        } else if (sternWave && alpha > 0.06f) {
            addWaterFoamSplat(
                patch.position,
                direction,
                right,
                halfLength * 1.18f,
                halfWidth * 1.9f,
                Vec3(0.70f, 0.88f, 0.93f),
                alpha * 0.075f,
                patch.position.x * 0.09f + patch.position.z * 0.42f + 89.0f);
        }
    };

    const auto addFoamSplatCommandVisual = [&](const BoatWaterFoamSplat& splat) {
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
        if (runningSurface || wakeArm || sternWave || propeller || splat.kind == BoatWaterEffectKind::WakeRipple) {
            return;
        }
        const Vec3 color = runningSurface || propeller ? Vec3(0.86f, 0.97f, 0.99f) : Vec3(0.98f, 1.0f, 1.0f);
        const float beam = std::max(preset_.hullDimensions.beam, 0.1f);
        const float halfWidth = runningSurface
            ? Clamp(splat.radius * 2.20f, 0.56f, beam * 1.36f)
            : chine
                ? Clamp(splat.radius * 0.72f, 0.14f, beam * 0.34f)
            : wakeArm
                ? Clamp(splat.radius * 1.10f, 0.18f, beam * 0.48f)
            : sternWave
                ? Clamp(splat.radius * 0.40f, 0.08f, beam * 0.28f)
            : propeller
                ? Clamp(splat.radius * 1.95f, 0.28f, beam * 0.76f)
            : std::max(splat.radius * 0.72f, 0.04f);
        const float halfLength = std::max(splat.radius * std::max(splat.stretch, 0.35f), 0.06f);

        addWaterFoamSplat(
            splat.position,
            direction,
            right,
            halfLength,
            halfWidth,
            wakeArm || sternWave ? Vec3(0.76f, 0.92f, 0.96f) : color,
            runningSurface ? alpha * 0.068f : wakeArm ? alpha * 0.12f : sternWave ? alpha * 0.06f : propeller ? alpha * 0.11f : alpha * 0.26f,
            splat.position.x * 0.43f + splat.position.z * 0.39f + static_cast<float>(splat.kind) * 17.0f);
    };

    const auto addRipplePatchVisual = [&](const BoatRipplePatch& ripple) {
        const float life = Saturate(1.0f - ripple.age / std::max(ripple.lifetime, 0.01f));
        const float alpha = Saturate(ripple.intensity) * life * 0.085f;
        if (alpha <= 0.018f) {
            return;
        }

        addWaterFoamSplat(
            ripple.position,
            ripple.direction,
            NormalizeOr(Cross(Vec3::Up(), ripple.direction), Vec3::Right()),
            std::max(ripple.radius * 1.4f, 0.10f),
            std::max(ripple.radius * 0.18f, 0.035f),
            Vec3(0.64f, 0.84f, 0.90f),
            alpha,
            ripple.position.x * 0.23f + ripple.position.z * 0.47f + ripple.rotationRadians);
    };

    const bool attachedWakeContact = liveHullAftContact01_ > 0.12f;
    const auto isAttachedSurfaceEffect = [](BoatWaterEffectKind kind) {
        return kind == BoatWaterEffectKind::RunningSurface ||
            kind == BoatWaterEffectKind::Chine ||
            kind == BoatWaterEffectKind::WakeArm ||
            kind == BoatWaterEffectKind::SternWave ||
            kind == BoatWaterEffectKind::WakeRipple ||
            kind == BoatWaterEffectKind::Propeller ||
            kind == BoatWaterEffectKind::Wash;
    };

    for (const BoatFoamPatch& patch : waterVfx_.GetFoamPatches()) {
        if (!attachedWakeContact && isAttachedSurfaceEffect(patch.kind)) {
            continue;
        }
        addFoamPatchVisual(patch);
    }
    for (const BoatWaterFoamSplat& splat : waterVfx_.GetFoamSplats()) {
        if (!attachedWakeContact && isAttachedSurfaceEffect(splat.kind)) {
            continue;
        }
        addFoamSplatCommandVisual(splat);
    }
    for (const BoatRipplePatch& ripple : waterVfx_.GetRipplePatches()) {
        if (!attachedWakeContact && isAttachedSurfaceEffect(ripple.kind)) {
            continue;
        }
        addRipplePatchVisual(ripple);
    }

    // Touchdown sheets are coherent ribbons emitted from the moving spray
    // root. Secondary particles below add breakup and mist; they no longer
    // have to imply the entire displaced water mass by themselves.
    for (const BoatSpraySheet& sheet : waterVfx_.GetSpraySheets()) {
        if (sheet.lifetime <= 0.0f || sheet.age >= sheet.lifetime || sheet.intensity <= 0.01f) {
            continue;
        }
        constexpr int kSheetSegments = 5;
        if (sprayVertices_.size() + static_cast<std::size_t>(kSheetSegments * 6) > kMaxSprayVertices) {
            break;
        }

        const float age01 = Saturate(sheet.age / sheet.lifetime);
        const float life = 1.0f - age01;
        const Vec3 path = NormalizeOr(
            ProjectOnPlane(sheet.pathDirection, Vec3::Up()),
            Vec3::Forward());
        const Vec3 side = NormalizeOr(
            ProjectOnPlane(sheet.sideDirection, Vec3::Up()),
            Vec3::Right());
        const Vec3 color =
            Vec3(0.88f, 0.975f, 1.0f) * (0.86f + 0.14f * sheet.intensity);
        const Vec3 normal = NormalizeOr(cameraPosition_ - sheet.position, Vec3::Forward());

        std::array<Vec3, kSheetSegments + 1> left{};
        std::array<Vec3, kSheetSegments + 1> right{};
        std::array<float, kSheetSegments + 1> alpha{};
        for (int i = 0; i <= kSheetSegments; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(kSheetSegments);
            const float arch = std::sin(t * Pi);
            const Vec3 center =
                sheet.position +
                side * (sheet.width * t) -
                path * (sheet.length * (0.10f * t + 0.45f * t * t)) +
                Vec3::Up() * (sheet.height * arch * (0.48f + 0.52f * life));
            const float halfRootLength =
                sheet.length * (0.22f - 0.13f * t) * (0.72f + 0.28f * life);
            left[static_cast<std::size_t>(i)] = center - path * halfRootLength;
            right[static_cast<std::size_t>(i)] = center + path * halfRootLength;
            alpha[static_cast<std::size_t>(i)] =
                Saturate(sheet.intensity * life * (0.92f - 0.66f * t));
        }

        for (int i = 0; i < kSheetSegments; ++i) {
            const std::size_t a = static_cast<std::size_t>(i);
            const std::size_t b = static_cast<std::size_t>(i + 1);
            const float u0 = static_cast<float>(i) / static_cast<float>(kSheetSegments);
            const float u1 = static_cast<float>(i + 1) / static_cast<float>(kSheetSegments);
            pushTriangle(
                left[a], right[a], right[b], normal, color,
                alpha[a], alpha[a], alpha[b],
                Vec3(u0, 0.0f, 0.0f), Vec3(u0, 1.0f, 0.0f), Vec3(u1, 1.0f, 0.0f));
            pushTriangle(
                left[a], right[b], left[b], normal, color,
                alpha[a], alpha[b], alpha[b],
                Vec3(u0, 0.0f, 0.0f), Vec3(u1, 1.0f, 0.0f), Vec3(u1, 0.0f, 0.0f));
        }
    }

    for (const BoatSprayParticle& particle : waterVfx_.GetSprayParticles()) {
        if (sprayVertices_.size() + 6u > kMaxSprayVertices ||
            particle.lifetime <= 0.0f ||
            particle.age >= particle.lifetime ||
            particle.intensity <= 0.01f) {
            continue;
        }

        const float age01 = Clamp(particle.age / particle.lifetime, 0.0f, 1.0f);
        const float fade =
            SmoothStep(0.0f, 0.14f, age01) *
            (1.0f - SmoothStep(0.62f, 1.0f, age01));
        const float alpha = Saturate(particle.intensity * fade * 0.92f);
        if (alpha <= 0.01f) {
            continue;
        }

        const Vec3 toCamera = NormalizeOr(cameraPosition_ - particle.position, Vec3::Forward());
        const float particleSpeed = Length(particle.velocity);
        Vec3 trailAxis = particle.velocity - toCamera * Dot(particle.velocity, toCamera);
        if (Length(trailAxis) <= 0.02f) {
            trailAxis = Vec3::Up() - toCamera * Dot(Vec3::Up(), toCamera);
        }
        trailAxis = NormalizeOr(trailAxis, Vec3::Up());
        Vec3 widthAxis = NormalizeOr(Cross(toCamera, trailAxis), Vec3::Right());
        if (Length(widthAxis) <= 0.01f) {
            widthAxis = Vec3::Right();
        }
        const float radius = Clamp(particle.radius * (1.0f - age01 * 0.22f), 0.025f, 0.55f);
        const float trailLength = Clamp(
            radius * (1.35f + particleSpeed * 0.13f + particle.intensity * 1.15f),
            radius * 1.25f,
            radius * 6.20f);
        const Vec3 right = widthAxis * radius;
        const Vec3 tail = particle.position - trailAxis * (trailLength * 0.68f);
        const Vec3 head = particle.position + trailAxis * (trailLength * 0.32f);
        const Vec3 color(1.0f, 1.0f, 1.0f);
        const Vec3 normal = toCamera;

        pushTriangle(
            tail - right,
            tail + right,
            head + right,
            normal,
            color,
            alpha,
            alpha,
            alpha,
            Vec3(0.0f, 1.0f, 0.0f),
            Vec3(1.0f, 1.0f, 0.0f),
            Vec3(1.0f, 0.0f, 0.0f));
        pushTriangle(
            tail - right,
            head + right,
            head - right,
            normal,
            color,
            alpha,
            alpha,
            alpha,
            Vec3(0.0f, 1.0f, 0.0f),
            Vec3(1.0f, 0.0f, 0.0f),
            Vec3(0.0f, 0.0f, 0.0f));
    }
}

void CustomOceanApp::UploadVertices(ID3D11Buffer* buffer, const std::vector<Vertex>& vertices) {
    if (vertices.empty()) {
        return;
    }

    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (SUCCEEDED(context_->Map(buffer, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
        std::memcpy(mapped.pData, vertices.data(), vertices.size() * sizeof(Vertex));
        context_->Unmap(buffer, 0);
    }
}

void CustomOceanApp::DrawMangroves(bool colorPass) {
    if (!mangroveVertexShader_ || !mangroveInputLayout_) {
        return;
    }

    const auto drawLayer = [&](
        ID3D11Buffer* vertexBuffer,
        ID3D11Buffer* indexBuffer,
        ID3D11Buffer* instanceBuffer,
        std::size_t indexCount,
        std::size_t instanceCount) {
        if (!vertexBuffer || !indexBuffer || !instanceBuffer || indexCount == 0 || instanceCount == 0) {
            return;
        }

        ID3D11Buffer* buffers[] = {vertexBuffer, instanceBuffer};
        const UINT strides[] = {sizeof(Vertex), sizeof(MangroveInstance)};
        const UINT offsets[] = {0u, 0u};
        context_->IASetVertexBuffers(0, 2, buffers, strides, offsets);
        context_->IASetIndexBuffer(indexBuffer, DXGI_FORMAT_R32_UINT, 0);
        context_->DrawIndexedInstanced(
            static_cast<UINT>(indexCount),
            static_cast<UINT>(instanceCount),
            0,
            0,
            0);
    };

    context_->IASetInputLayout(mangroveInputLayout_.Get());
    context_->VSSetShader(mangroveVertexShader_.Get(), nullptr, 0);
    context_->PSSetShader(colorPass ? mangrovePixelShader_.Get() : nullptr, nullptr, 0);
    context_->VSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
    if (colorPass) {
        context_->PSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
    }

    drawLayer(
        mangroveRootVertexBuffer_.Get(),
        mangroveRootIndexBuffer_.Get(),
        mangroveRootInstanceBuffer_.Get(),
        mangroveRootIndices_.size(),
        mangroveRootInstances_.size());
    drawLayer(
        mangroveCanopyVertexBuffer_.Get(),
        mangroveCanopyIndexBuffer_.Get(),
        mangroveCanopyInstanceBuffer_.Get(),
        mangroveCanopyIndices_.size(),
        mangroveCanopyInstances_.size());
    drawLayer(
        palmVertexBuffer_.Get(),
        palmIndexBuffer_.Get(),
        palmInstanceBuffer_.Get(),
        palmIndices_.size(),
        palmInstances_.size());
}

void CustomOceanApp::Render() {
    if (!renderTarget_ || !hdrSceneRtv_ || !hdrSceneSrv_ || !hdrResolvedTexture_ ||
        !opaqueDepthView_ || !opaqueDepthSrv_) {
        return;
    }

    BuildBoatVertices();
    BuildSprayVertices();
    UploadVertices(boatVertexBuffer_.Get(), boatVertices_);
    UploadVertices(sprayVertexBuffer_.Get(), sprayVertices_);
    UpdateOceanGpuResources();

    const SceneLighting lighting = MakeSceneLighting(currentPreset_);
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (SUCCEEDED(context_->Map(constantsBuffer_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
        FrameConstants constants;
        XMStoreFloat4x4(&constants.worldToClip, worldToClip_);
        const XMMATRIX clipToWorld = XMMatrixInverse(nullptr, worldToClip_);
        XMStoreFloat4x4(&constants.clipToWorld, clipToWorld);
        constants.frameCameraPosition = XMFLOAT4(
            cameraPosition_.x,
            cameraPosition_.y,
            cameraPosition_.z,
            1.0f);
        constants.sunDirectionIntensity = XMFLOAT4(
            lighting.sunDirection.x,
            lighting.sunDirection.y,
            lighting.sunDirection.z,
            lighting.sunIntensity);
        constants.sunColorSpecular = XMFLOAT4(
            lighting.sunColor.x,
            lighting.sunColor.y,
            lighting.sunColor.z,
            lighting.specularIntensity);
        constants.ambientColor = XMFLOAT4(
            lighting.ambientColor.x,
            lighting.ambientColor.y,
            lighting.ambientColor.z,
            1.0f);
        constants.skyHorizonColor = XMFLOAT4(
            lighting.skyHorizonColor.x,
            lighting.skyHorizonColor.y,
            lighting.skyHorizonColor.z,
            1.0f);
        constants.skyZenithColor = XMFLOAT4(
            lighting.skyZenithColor.x,
            lighting.skyZenithColor.y,
            lighting.skyZenithColor.z,
            1.0f);
        constants.subsurfaceColorStrength = XMFLOAT4(
            lighting.subsurfaceColor.x,
            lighting.subsurfaceColor.y,
            lighting.subsurfaceColor.z,
            lighting.subsurfaceStrength);
        constants.postParams = XMFLOAT4(
            1.0f / static_cast<float>(std::max(width_, 1)),
            1.0f / static_cast<float>(std::max(height_, 1)),
            static_cast<float>(width_),
            static_cast<float>(height_));
        std::memcpy(mapped.pData, &constants, sizeof(constants));
        context_->Unmap(constantsBuffer_.Get(), 0);
    }

    const Vec3 clearSky = lighting.skyHorizonColor * 0.42f + lighting.skyZenithColor * 0.58f;
    const float clear[] = {
        Saturate(clearSky.x),
        Saturate(clearSky.y),
        Saturate(clearSky.z),
        1.0f};
    context_->OMSetRenderTargets(1, hdrSceneRtv_.GetAddressOf(), depthView_.Get());
    context_->ClearRenderTargetView(hdrSceneRtv_.Get(), clear);
    context_->ClearDepthStencilView(depthView_.Get(), D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, 1.0f, 0);

    D3D11_VIEWPORT viewport{};
    viewport.Width = static_cast<float>(width_);
    viewport.Height = static_cast<float>(height_);
    viewport.MinDepth = 0.0f;
    viewport.MaxDepth = 1.0f;
    context_->RSSetViewports(1, &viewport);
    context_->RSSetState(rasterState_.Get());
    context_->OMSetDepthStencilState(depthState_.Get(), 0);
    const float blendFactor[] = {0.0f, 0.0f, 0.0f, 0.0f};
    context_->OMSetBlendState(opaqueBlendState_.Get(), blendFactor, 0xffffffffu);

    context_->IASetInputLayout(inputLayout_.Get());
    context_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

    UINT stride = sizeof(Vertex);
    UINT offset = 0;
    ID3D11Buffer* oceanConstantBuffers[] = {
        constantsBuffer_.Get(),
        oceanConstantsBuffer_.Get(),
    };
    const bool renderKeyWestAppearance =
        ocean_.GetProfile().appearance.appearance == CustomOceanAppearance::KeyWestSandFlats;
    const bool renderSeabed =
        renderKeyWestAppearance;
    const bool renderTerrain =
        terrainVertexBuffer_ &&
        terrainIndexBuffer_ &&
        !terrainIndices_.empty();
    const bool renderMangroves =
        (mangroveRootInstanceBuffer_ && !mangroveRootInstances_.empty()) ||
        (mangroveCanopyInstanceBuffer_ && !mangroveCanopyInstances_.empty()) ||
        (palmInstanceBuffer_ && !palmInstances_.empty());
    context_->IASetVertexBuffers(0, 1, oceanVertexBuffer_.GetAddressOf(), &stride, &offset);
    context_->IASetIndexBuffer(oceanIndexBuffer_.Get(), DXGI_FORMAT_R32_UINT, 0);
    context_->VSSetShaderResources(5, 1, routeMapSrv_.GetAddressOf());
    context_->PSSetShaderResources(5, 1, routeMapSrv_.GetAddressOf());
    context_->VSSetSamplers(2, 1, routeSampler_.GetAddressOf());
    context_->PSSetSamplers(2, 1, routeSampler_.GetAddressOf());

    ID3D11ShaderResourceView* nullDepthSrv[] = {nullptr};
    context_->PSSetShaderResources(4, 1, nullDepthSrv);
    context_->OMSetRenderTargets(0, nullptr, opaqueDepthView_.Get());
    context_->ClearDepthStencilView(opaqueDepthView_.Get(), D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, 1.0f, 0);
    if (renderSeabed) {
        context_->VSSetShader(seabedVertexShader_.Get(), nullptr, 0);
        context_->PSSetShader(seabedPixelShader_.Get(), nullptr, 0);
        context_->VSSetConstantBuffers(0, 2, oceanConstantBuffers);
        context_->PSSetConstantBuffers(0, 2, oceanConstantBuffers);
        context_->DrawIndexed(static_cast<UINT>(oceanIndices_.size()), 0, 0);
    }
    if (renderTerrain) {
        context_->VSSetShader(terrainVertexShader_.Get(), nullptr, 0);
        context_->PSSetShader(nullptr, nullptr, 0);
        context_->VSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
        context_->IASetVertexBuffers(0, 1, terrainVertexBuffer_.GetAddressOf(), &stride, &offset);
        context_->IASetIndexBuffer(terrainIndexBuffer_.Get(), DXGI_FORMAT_R32_UINT, 0);
        context_->DrawIndexed(static_cast<UINT>(terrainIndices_.size()), 0, 0);
    }
    if (renderMangroves) {
        DrawMangroves(false);
    }

    context_->OMSetRenderTargets(1, hdrSceneRtv_.GetAddressOf(), depthView_.Get());
    context_->IASetInputLayout(inputLayout_.Get());
    if (renderSeabed) {
        context_->IASetVertexBuffers(0, 1, oceanVertexBuffer_.GetAddressOf(), &stride, &offset);
        context_->IASetIndexBuffer(oceanIndexBuffer_.Get(), DXGI_FORMAT_R32_UINT, 0);
        context_->VSSetShader(seabedVertexShader_.Get(), nullptr, 0);
        context_->PSSetShader(seabedPixelShader_.Get(), nullptr, 0);
        context_->VSSetConstantBuffers(0, 2, oceanConstantBuffers);
        context_->PSSetConstantBuffers(0, 2, oceanConstantBuffers);
        context_->DrawIndexed(static_cast<UINT>(oceanIndices_.size()), 0, 0);
    }
    if (renderTerrain) {
        context_->VSSetShader(terrainVertexShader_.Get(), nullptr, 0);
        context_->PSSetShader(terrainPixelShader_.Get(), nullptr, 0);
        context_->VSSetConstantBuffers(0, 2, oceanConstantBuffers);
        context_->PSSetConstantBuffers(0, 2, oceanConstantBuffers);
        context_->PSSetShaderResources(6, 1, sandDetailSrv_.GetAddressOf());
        context_->IASetVertexBuffers(0, 1, terrainVertexBuffer_.GetAddressOf(), &stride, &offset);
        context_->IASetIndexBuffer(terrainIndexBuffer_.Get(), DXGI_FORMAT_R32_UINT, 0);
        context_->DrawIndexed(static_cast<UINT>(terrainIndices_.size()), 0, 0);
    }
    if (renderMangroves) {
        DrawMangroves(true);
    }
    context_->IASetInputLayout(inputLayout_.Get());

    if (!boatVertices_.empty()) {
        ID3D11ShaderResourceView* nullSrvs[] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
        context_->VSSetShaderResources(0, 7, nullSrvs);
        context_->PSSetShaderResources(0, 7, nullSrvs);
        context_->PSSetShaderResources(3, 1, boatTextureSrv_.GetAddressOf());
        context_->PSSetSamplers(1, 1, oceanSampler_.GetAddressOf());
        context_->VSSetShader(boatVertexShader_.Get(), nullptr, 0);
        context_->PSSetShader(boatPixelShader_.Get(), nullptr, 0);
        context_->VSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
        context_->PSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
        context_->IASetVertexBuffers(0, 1, boatVertexBuffer_.GetAddressOf(), &stride, &offset);
        if (visualMesh_.IsValid() && boatIndexBuffer_) {
            context_->IASetIndexBuffer(boatIndexBuffer_.Get(), DXGI_FORMAT_R32_UINT, 0);
            context_->DrawIndexed(static_cast<UINT>(boatIndices_.size()), 0, 0);
        } else {
            context_->IASetIndexBuffer(nullptr, DXGI_FORMAT_UNKNOWN, 0);
            context_->Draw(static_cast<UINT>(boatVertices_.size()), 0);
        }
        ID3D11ShaderResourceView* nullBoatSrv[] = {nullptr};
        context_->PSSetShaderResources(3, 1, nullBoatSrv);
    }

    context_->OMSetRenderTargets(0, nullptr, nullptr);
    if (hdrSampleCount_ > 1) {
        context_->ResolveSubresource(
            hdrResolvedTexture_.Get(),
            0,
            hdrSceneTexture_.Get(),
            0,
            DXGI_FORMAT_R16G16B16A16_FLOAT);
    } else {
        context_->CopyResource(hdrResolvedTexture_.Get(), hdrSceneTexture_.Get());
    }
    context_->OMSetRenderTargets(1, hdrSceneRtv_.GetAddressOf(), depthView_.Get());

    context_->OMSetDepthStencilState(transparentDepthState_.Get(), 0);
    context_->OMSetBlendState(alphaBlendState_.Get(), blendFactor, 0xffffffffu);
    context_->IASetVertexBuffers(0, 1, oceanVertexBuffer_.GetAddressOf(), &stride, &offset);
    context_->IASetIndexBuffer(oceanIndexBuffer_.Get(), DXGI_FORMAT_R32_UINT, 0);
    context_->VSSetShader(oceanVertexShader_.Get(), nullptr, 0);
    context_->PSSetShader(oceanPixelShader_.Get(), nullptr, 0);
    context_->VSSetConstantBuffers(0, 2, oceanConstantBuffers);
    context_->PSSetConstantBuffers(0, 2, oceanConstantBuffers);
    context_->VSSetShaderResources(0, 1, wakeSrv_.GetAddressOf());
    context_->VSSetShaderResources(5, 1, routeMapSrv_.GetAddressOf());
    ID3D11ShaderResourceView* oceanSrvs[] = {
        wakeSrv_.Get(),
        oceanNormalSrv_.Get(),
        hdrSceneSrv_.Get(),
        nullptr,
        opaqueDepthSrv_.Get(),
        routeMapSrv_.Get(),
        nullptr,
    };
    context_->PSSetShaderResources(0, 7, oceanSrvs);
    context_->VSSetSamplers(0, 1, wakeSampler_.GetAddressOf());
    context_->VSSetSamplers(2, 1, routeSampler_.GetAddressOf());
    context_->PSSetSamplers(0, 1, wakeSampler_.GetAddressOf());
    context_->PSSetSamplers(1, 1, oceanSampler_.GetAddressOf());
    context_->PSSetSamplers(2, 1, routeSampler_.GetAddressOf());
    context_->DrawIndexed(static_cast<UINT>(oceanIndices_.size()), 0, 0);

    if (surfDomainVertexBuffer_ && surfDomainIndexBuffer_ && !surfDomainIndices_.empty()) {
        // FEATURE: Coastline/StationarySurfDomain
        // Draw after the boat-centered ocean grid so surf phase and geometry are
        // anchored to the route SDF instead of inheriting camera/boat velocity.
        context_->IASetVertexBuffers(0, 1, surfDomainVertexBuffer_.GetAddressOf(), &stride, &offset);
        context_->IASetIndexBuffer(surfDomainIndexBuffer_.Get(), DXGI_FORMAT_R32_UINT, 0);
        context_->VSSetShader(surfDomainVertexShader_.Get(), nullptr, 0);
        context_->DrawIndexed(static_cast<UINT>(surfDomainIndices_.size()), 0, 0);
    }

    if (!sprayVertices_.empty()) {
        context_->OMSetBlendState(alphaBlendState_.Get(), blendFactor, 0xffffffffu);
        context_->VSSetShader(boatVertexShader_.Get(), nullptr, 0);
        context_->PSSetShader(sprayPixelShader_.Get(), nullptr, 0);
        context_->VSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
        context_->PSSetConstantBuffers(0, 2, oceanConstantBuffers);
        context_->IASetVertexBuffers(0, 1, sprayVertexBuffer_.GetAddressOf(), &stride, &offset);
        context_->IASetIndexBuffer(nullptr, DXGI_FORMAT_UNKNOWN, 0);
        context_->Draw(static_cast<UINT>(sprayVertices_.size()), 0);
    }
    context_->OMSetDepthStencilState(depthState_.Get(), 0);
    context_->OMSetBlendState(opaqueBlendState_.Get(), blendFactor, 0xffffffffu);

    ID3D11ShaderResourceView* clearOceanSrvs[] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
    context_->VSSetShaderResources(0, 7, clearOceanSrvs);
    context_->PSSetShaderResources(0, 7, clearOceanSrvs);
    context_->OMSetRenderTargets(0, nullptr, nullptr);
    if (hdrSampleCount_ > 1) {
        context_->ResolveSubresource(
            hdrResolvedTexture_.Get(),
            0,
            hdrSceneTexture_.Get(),
            0,
            DXGI_FORMAT_R16G16B16A16_FLOAT);
    } else {
        context_->CopyResource(hdrResolvedTexture_.Get(), hdrSceneTexture_.Get());
    }
    context_->OMSetRenderTargets(1, renderTarget_.GetAddressOf(), nullptr);
    context_->OMSetBlendState(opaqueBlendState_.Get(), blendFactor, 0xffffffffu);
    context_->OMSetDepthStencilState(nullptr, 0);
    context_->IASetInputLayout(nullptr);
    context_->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    context_->VSSetShader(postVertexShader_.Get(), nullptr, 0);
    context_->PSSetShader(postPixelShader_.Get(), nullptr, 0);
    context_->VSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
    ID3D11Buffer* postConstantBuffers[] = {
        constantsBuffer_.Get(),
        oceanConstantsBuffer_.Get(),
    };
    context_->PSSetConstantBuffers(0, 2, postConstantBuffers);
    ID3D11ShaderResourceView* postSrvs[] = {nullptr, nullptr, hdrSceneSrv_.Get()};
    context_->PSSetShaderResources(0, 3, postSrvs);
    context_->PSSetSamplers(0, 1, wakeSampler_.GetAddressOf());
    context_->Draw(3, 0);

    if (routeMapEnabled_ && routeMapSrv_ && minimapVertexShader_ && minimapPixelShader_ && minimapConstantsBuffer_) {
        const RigidBodyState& body = simulator_.GetState();
        const Vec3 forward =
            NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
        const float widthPixels = static_cast<float>(std::max(width_, 1));
        const float heightPixels = static_cast<float>(std::max(height_, 1));
        const bool worldMap = showWorldMap_;
        float mapPixels = 0.0f;
        float xMin = 0.0f;
        float yMin = 0.0f;
        float xMax = 0.0f;
        float yMax = 0.0f;
        float mapZoomMeters = 900.0f;
        if (worldMap) {
            mapPixels = Clamp(
                static_cast<float>(std::min(std::max(width_, 1), std::max(height_, 1))) * 0.84f,
                460.0f,
                920.0f);
            const float halfX = mapPixels / widthPixels;
            const float halfY = mapPixels / heightPixels;
            xMin = -halfX;
            xMax = halfX;
            yMin = -halfY;
            yMax = halfY;
            mapZoomMeters = std::max(routeSizeMeters_.x, routeSizeMeters_.y) * 1.04f;
        } else {
            mapPixels = Clamp(
                static_cast<float>(std::min(std::max(width_, 1), std::max(height_, 1))) * 0.255f,
                176.0f,
                270.0f);
            const float marginPixels = 18.0f;
            xMax = 1.0f - marginPixels * 2.0f / widthPixels;
            yMax = 1.0f - marginPixels * 2.0f / heightPixels;
            xMin = xMax - mapPixels * 2.0f / widthPixels;
            yMin = yMax - mapPixels * 2.0f / heightPixels;
        }

        D3D11_MAPPED_SUBRESOURCE minimapMapped{};
        if (SUCCEEDED(context_->Map(minimapConstantsBuffer_.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &minimapMapped))) {
            MinimapConstants minimapConstants;
            minimapConstants.boatOriginForward = XMFLOAT4(
                body.position.x,
                body.position.z,
                forward.x,
                forward.z);
            minimapConstants.routeOriginInvSize = XMFLOAT4(
                routeOriginXZ_.x,
                routeOriginXZ_.y,
                routeSizeMeters_.x > 0.0f ? 1.0f / routeSizeMeters_.x : 0.0f,
                routeSizeMeters_.y > 0.0f ? 1.0f / routeSizeMeters_.y : 0.0f);
            minimapConstants.params = XMFLOAT4(
                mapZoomMeters,
                2.0f,
                1.0f,
                worldMap ? 1.0f : 0.0f);
            minimapConstants.rect = XMFLOAT4(xMin, yMin, xMax, yMax);
            std::memcpy(minimapMapped.pData, &minimapConstants, sizeof(minimapConstants));
            context_->Unmap(minimapConstantsBuffer_.Get(), 0);
        }

        context_->OMSetBlendState(alphaBlendState_.Get(), blendFactor, 0xffffffffu);
        context_->VSSetShader(minimapVertexShader_.Get(), nullptr, 0);
        context_->PSSetShader(minimapPixelShader_.Get(), nullptr, 0);
        context_->VSSetConstantBuffers(2, 1, minimapConstantsBuffer_.GetAddressOf());
        context_->PSSetConstantBuffers(2, 1, minimapConstantsBuffer_.GetAddressOf());
        context_->PSSetShaderResources(5, 1, routeMapSrv_.GetAddressOf());
        context_->PSSetSamplers(2, 1, routeSampler_.GetAddressOf());
        context_->Draw(6, 0);
    }

    ID3D11ShaderResourceView* nullPostSrvs[] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
    context_->VSSetShaderResources(0, 6, nullPostSrvs);
    context_->PSSetShaderResources(0, 6, nullPostSrvs);

    if (screenshotRequested_) {
        SaveBackBufferBmp(std::filesystem::path("captures") / "HardWaterValidation.bmp");
        screenshotRequested_ = false;
    }
    swapChain_->Present(0, 0);
}

bool CustomOceanApp::SaveBackBufferBmp(const std::filesystem::path& path) {
    if (!device_ || !context_ || !swapChain_) {
        return false;
    }

    ComPtr<ID3D11Texture2D> backBuffer;
    if (FAILED(swapChain_->GetBuffer(0, IID_PPV_ARGS(&backBuffer)))) {
        return false;
    }
    D3D11_TEXTURE2D_DESC desc{};
    backBuffer->GetDesc(&desc);
    desc.Usage = D3D11_USAGE_STAGING;
    desc.BindFlags = 0;
    desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    desc.MiscFlags = 0;
    desc.SampleDesc.Count = 1;
    desc.SampleDesc.Quality = 0;

    ComPtr<ID3D11Texture2D> staging;
    if (FAILED(device_->CreateTexture2D(&desc, nullptr, &staging))) {
        return false;
    }
    context_->CopyResource(staging.Get(), backBuffer.Get());

    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(context_->Map(staging.Get(), 0, D3D11_MAP_READ, 0, &mapped))) {
        return false;
    }

    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    std::ofstream file(path, std::ios::binary);
    if (!file.good()) {
        context_->Unmap(staging.Get(), 0);
        return false;
    }

    const std::uint32_t rowBytes = desc.Width * 4u;
    BITMAPFILEHEADER fileHeader{};
    BITMAPINFOHEADER infoHeader{};
    fileHeader.bfType = 0x4D42;
    fileHeader.bfOffBits = sizeof(BITMAPFILEHEADER) + sizeof(BITMAPINFOHEADER);
    fileHeader.bfSize = fileHeader.bfOffBits + rowBytes * desc.Height;
    infoHeader.biSize = sizeof(BITMAPINFOHEADER);
    infoHeader.biWidth = static_cast<LONG>(desc.Width);
    infoHeader.biHeight = -static_cast<LONG>(desc.Height);
    infoHeader.biPlanes = 1;
    infoHeader.biBitCount = 32;
    infoHeader.biCompression = BI_RGB;
    infoHeader.biSizeImage = rowBytes * desc.Height;
    file.write(reinterpret_cast<const char*>(&fileHeader), sizeof(fileHeader));
    file.write(reinterpret_cast<const char*>(&infoHeader), sizeof(infoHeader));

    std::vector<std::uint8_t> bgraRow(rowBytes);
    const auto* pixels = static_cast<const std::uint8_t*>(mapped.pData);
    for (UINT y = 0; y < desc.Height; ++y) {
        const std::uint8_t* rgba = pixels + static_cast<std::size_t>(y) * mapped.RowPitch;
        for (UINT x = 0; x < desc.Width; ++x) {
            bgraRow[x * 4u + 0u] = rgba[x * 4u + 2u];
            bgraRow[x * 4u + 1u] = rgba[x * 4u + 1u];
            bgraRow[x * 4u + 2u] = rgba[x * 4u + 0u];
            bgraRow[x * 4u + 3u] = 255u;
        }
        file.write(reinterpret_cast<const char*>(bgraRow.data()), rowBytes);
    }
    context_->Unmap(staging.Get(), 0);
    return file.good();
}

void CustomOceanApp::UpdateWindowTitle(float dt) {
    fpsTimer_ += dt;
    ++fpsFrames_;
    bool refreshTitle = false;
    if (fpsTimer_ >= 0.35f) {
        fps_ = static_cast<float>(fpsFrames_) / std::max(fpsTimer_, 1.0e-4f);
        fpsTimer_ = 0.0f;
        fpsFrames_ = 0;
        refreshTitle = true;
    }
    if (!refreshTitle) {
        return;
    }

    const RigidBodyState& body = simulator_.GetState();
    const float speed = Length(ProjectOnPlane(body.linearVelocity, Vec3::Up()));
    const HydroDebugState& hydro = hydro_.GetLastDebugState();
    const Vec3 bodyForward = body.orientation.Rotate(Vec3::Forward());
    const float pitchDegrees = Degrees(std::asin(Clamp(bodyForward.y, -1.0f, 1.0f)));
    const float pitchRateDegrees =
        Degrees(body.orientation.Conjugate().Rotate(body.angularVelocity).x);
    const float weight = std::max(body.mass * 9.80665f, 1.0f);
    const float bowImpactToWeight = Length(hydro.bowImpactForce) / weight;
    const float waveSlopeToWeight = Length(hydro.waveSlopeResistanceForce) / weight;
    const float sectionalToWeight = Length(hydro.sectionalReentryForce) / weight;
    const char* hullOneStatus =
        sustainedHullOneSeconds_ > 0.18f ? "HULL1-FAIL" : "HULL-OK";
    const CustomOceanStats stats = ocean_.GetStats();
    const BoatWaterVfxStats& vfxStats = waterVfx_.GetStats();
    const char* presetName =
        currentPreset_ == CustomOceanPreset::Still
            ? "Still"
            : currentPreset_ == CustomOceanPreset::Calm
            ? "Calm"
            : currentPreset_ == CustomOceanPreset::Rough
                ? "Rough"
                : currentPreset_ == CustomOceanPreset::DeepOcean
                    ? "DeepOcean"
                    : currentPreset_ == CustomOceanPreset::ApacheReference ? "Apache" : "Miami";
    const char* cameraName =
        cameraMode_ == CameraMode::WakeInspect
            ? " WAKECAM"
            : cameraMode_ == CameraMode::SideInspect
                ? " SIDECAM"
                : cameraMode_ == CameraMode::CoastInspect ? " COASTCAM" : "";
    const char* calibrationName = staticWaterlineCalibration_ ? " CAL" : "";
    const CustomOceanProfile& profile = ocean_.GetProfile();
    const float windSpeed = std::max(profile.windSpeed, 0.0f);
    const char* appearanceName =
        profile.appearance.appearance == CustomOceanAppearance::KeyWestSandFlats
            ? " KeyWest"
            : " OpenOcean";
    const char* coastlineDebugName = coastlineDebugView_ ? " CDBG8" : "";
    char title[1024]{};
    std::snprintf(
        title,
        sizeof(title),
        "ColaCowboy2 Custom Ocean %s %s%s%s%s | %.0f FPS | %.1f kt / %.1f mph | %.1f m/s | %s %.2fs%s | pitch %.1f deg %.1f deg/s | wind %s %.0f m/s sea %.1f m swell %.1f m air %.1f aero %.0f N | bow %.2fW e%.2f climb %.2f slope %.2fW | hull %.2f a/m/f %.2f/%.2f/%.2f duty %.2f wet %.2f prop %.2f %s %.2fs | keel %.2f/%.2f/%.2f chine %.2f/%.2f root %.2fx%.2f A%.2f q%.0fk Cp%.2f ma%.0f F%.1fW pen%.2f J%.2f | foam %.2f flat %.2f disp %.2f | splats %u drop %u surf %zu/%zu | P%zu S%zu B %.2f/%.2f C%zu E%zu c%.2f%s%s",
        kCoastLookDevTag,
        presetName,
        appearanceName,
        calibrationName,
        cameraName,
        fps_,
        speed * 1.94384f,
        speed * 2.23694f,
        speed,
        HydroRidePhaseName(hydro.ridePhase),
        hydro.ridePhaseTime,
        autoThrottleman_ ? " AUTO-T" : "",
        pitchDegrees,
        pitchRateDegrees,
        WindModeName(),
        windSpeed,
        profile.significantWaveHeight,
        profile.swellHeight,
        hydro.airRelativeSpeed,
        Length(hydro.aerodynamicForce),
        bowImpactToWeight,
        hydro.bowImpactEngagement,
        hydro.waveClimbSlope,
        waveSlopeToWeight,
        liveHullContact01_,
        liveHullAftContact01_,
        liveHullMidContact01_,
        liveHullForeContact01_,
        hydro.contactDutyCycle,
        hydro.submergedArea,
        hydro.propellerSubmersion,
        hullOneStatus,
        sustainedHullOneSeconds_,
        hydro.aftKeelDepth,
        hydro.midKeelDepth,
        hydro.foreKeelDepth,
        hydro.portChineClearance,
        hydro.starboardChineClearance,
        hydro.sprayRootWettedBeam,
        hydro.sprayRootWettedLength,
        hydro.sprayRootProjectedArea,
        hydro.planingDynamicPressure / 1000.0f,
        hydro.planingPressureCoefficient,
        hydro.sectionalAddedMass,
        sectionalToWeight,
        hydro.touchdownPenetrationBeforePeak,
        hydro.touchdownNormalMomentumClosure,
        stats.maxWakeFoam,
        stats.maxWakeFlatten,
        stats.maxWakeDisplacement,
        stats.wakeSplatCount,
        stats.droppedWakeSplatCount,
        surfDomainVertices_.size(),
        surfDomainIndices_.size(),
        palmInstances_.size(),
        waterVfx_.GetSpraySheets().size(),
        vfxStats.portImpactBurstEnergy,
        vfxStats.starboardImpactBurstEnergy,
        vfxStats.activeChineSprayParticleCount,
        vfxStats.activeEntrySprayParticleCount,
        vfxStats.impactContact01,
        coastlineDebugName,
        vfxStats.forcedImpactBurstActive
            ? (squallDebugView_ ? " F11 SURF9" : " F11")
            : (squallDebugView_ ? " SURF9" : ""));
    SetWindowTextA(hwnd_, title);
}

int CustomOceanApp::Run() {
    MSG msg{};
    while (running_) {
        while (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                running_ = false;
                break;
            }
            TranslateMessage(&msg);
            DispatchMessage(&msg);
        }

        const auto now = std::chrono::steady_clock::now();
        const float dt =
            std::chrono::duration<float>(now - lastFrameTime_).count();
        lastFrameTime_ = now;
        ocean_.ResetStats();
        Update(dt);
        Render();
    }
    return static_cast<int>(msg.wParam);
}

LRESULT CALLBACK CustomOceanApp::StaticWndProc(HWND hwnd, UINT message, WPARAM wparam, LPARAM lparam) {
    CustomOceanApp* app = nullptr;
    if (message == WM_NCCREATE) {
        CREATESTRUCTA* create = reinterpret_cast<CREATESTRUCTA*>(lparam);
        app = static_cast<CustomOceanApp*>(create->lpCreateParams);
        app->hwnd_ = hwnd;
        SetWindowLongPtrA(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(app));
    } else {
        app = reinterpret_cast<CustomOceanApp*>(GetWindowLongPtrA(hwnd, GWLP_USERDATA));
    }

    return app ? app->WndProc(message, wparam, lparam) : DefWindowProcA(hwnd, message, wparam, lparam);
}

LRESULT CustomOceanApp::WndProc(UINT message, WPARAM wparam, LPARAM lparam) {
    switch (message) {
    case WM_SIZE:
        width_ = std::max(1, static_cast<int>(LOWORD(lparam)));
        height_ = std::max(1, static_cast<int>(HIWORD(lparam)));
        if (swapChain_) {
            CreateSizeDependentResources();
        }
        return 0;

    case WM_DESTROY:
        running_ = false;
        PostQuitMessage(0);
        return 0;

    case WM_KEYDOWN:
    case WM_KEYUP:
    case WM_SYSKEYDOWN:
    case WM_SYSKEYUP: {
        const bool pressed = message == WM_KEYDOWN || message == WM_SYSKEYDOWN;
        switch (wparam) {
        case 'W': keyForward_ = pressed; return 0;
        case 'S': keyReverse_ = pressed; return 0;
        case 'A': keyLeft_ = pressed; return 0;
        case 'D': keyRight_ = pressed; return 0;
        case 'Q': keyTrimDown_ = pressed; return 0;
        case 'E': keyTrimUp_ = pressed; return 0;
        case 'M':
            if (pressed && ((lparam & (1u << 30)) == 0)) {
                showWorldMap_ = !showWorldMap_;
            }
            return 0;
        case 'C':
            if (pressed) {
                cameraMode_ =
                    cameraMode_ == CameraMode::SideInspect
                        ? CameraMode::WakeInspect
                        : cameraMode_ == CameraMode::WakeInspect
                            ? CameraMode::Chase
                            : cameraMode_ == CameraMode::Chase
                                ? CameraMode::CoastInspect
                                : CameraMode::SideInspect;
            }
            return 0;
        case 'R':
            if (pressed) {
                ResetBoat();
            }
            return 0;
        case 'T':
            if (pressed && ((lparam & (1u << 30)) == 0)) {
                autoThrottleman_ = !autoThrottleman_;
                throttleAssist_.Reset(input_.throttle);
            }
            return 0;
        case '1':
            if (pressed) {
                ApplyPreset(CustomOceanPreset::Calm);
            }
            return 0;
        case '2':
            if (pressed) {
                ApplyPreset(CustomOceanPreset::MiamiModerate);
            }
            return 0;
        case '3':
            if (pressed) {
                ApplyPreset(CustomOceanPreset::Rough);
            }
            return 0;
        case '4':
            if (pressed) {
                ApplyPreset(CustomOceanPreset::DeepOcean);
            }
            return 0;
        case '5':
            if (pressed) {
                ApplyPreset(CustomOceanPreset::Still);
            }
            return 0;
        case '6':
            if (pressed) {
                ApplyPreset(CustomOceanPreset::ApacheReference);
            }
            return 0;
        case '7':
            if (pressed) {
                windMode_ = (windMode_ + 1) % 5;
                ApplyPreset(currentPreset_);
            }
            return 0;
        case '8':
            if (pressed && ((lparam & (1u << 30)) == 0)) {
                coastlineDebugView_ = !coastlineDebugView_;
            }
            return 0;
        case '9':
            if (pressed && ((lparam & (1u << 30)) == 0)) {
                squallDebugView_ = !squallDebugView_;
            }
            return 0;
        case VK_F5:
            if (pressed && ((lparam & (1u << 30)) == 0)) {
                staticWaterlineCalibration_ = !staticWaterlineCalibration_;
                ApplyPreset(currentPreset_);
                ResetBoat();
            }
            return 0;
        case VK_F10:
            return 0;
        case VK_F11:
            if (pressed && ((lparam & (1u << 30)) == 0)) {
                waterVfx_.TriggerDebugImpactBurst(0.95f, 0.35f);
            }
            return 0;
        case VK_F12:
            if (pressed && ((lparam & (1u << 30)) == 0)) {
                screenshotRequested_ = true;
            }
            return 0;
        case VK_ESCAPE:
            if (pressed) {
                DestroyWindow(hwnd_);
            }
            return 0;
        default:
            break;
        }
        break;
    }

    case WM_RBUTTONDOWN:
        cameraMode_ = CameraMode::Chase;
        rightMouseDown_ = true;
        hasLastMouse_ = false;
        SetCapture(hwnd_);
        return 0;

    case WM_RBUTTONUP:
        rightMouseDown_ = false;
        ReleaseCapture();
        return 0;

    case WM_MOUSEMOVE:
        if (rightMouseDown_) {
            const double x = static_cast<short>(LOWORD(lparam));
            const double y = static_cast<short>(HIWORD(lparam));
            if (hasLastMouse_) {
                cameraYawOffset_ -= static_cast<float>(x - lastMouseX_) * 0.0045f;
                cameraPitch_ = Clamp(
                    cameraPitch_ + static_cast<float>(y - lastMouseY_) * 0.0030f,
                    Radians(5.0f),
                    Radians(42.0f));
            }
            lastMouseX_ = x;
            lastMouseY_ = y;
            hasLastMouse_ = true;
        }
        return 0;

    case WM_MOUSEWHEEL:
        cameraDistance_ = Clamp(
            cameraDistance_ - static_cast<float>(GET_WHEEL_DELTA_WPARAM(wparam)) / WHEEL_DELTA * 1.6f,
            10.0f,
            58.0f);
        return 0;

    default:
        break;
    }

    return DefWindowProcA(hwnd_, message, wparam, lparam);
}

} // namespace

int WINAPI WinMain(HINSTANCE instance, HINSTANCE, LPSTR, int) {
    CustomOceanApp app;
    if (!app.Initialize(instance)) {
        std::string message = "Failed to initialize the custom ocean D3D11 sample.";
        if (!app.LastError().empty()) {
            message += "\n\n";
            message += app.LastError();
        }
        MessageBoxA(nullptr, message.c_str(), "Custom Ocean", MB_OK | MB_ICONERROR);
        return 1;
    }
    return app.Run();
}
