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
constexpr int kRouteMapSize = 512;
constexpr int kTerrainGrid = 161;
constexpr int kMangroveRouteStep = 2;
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
constexpr std::uint32_t kMaxSprayVertices = 4096u;
constexpr char kWindowClassName[] = "ColaCowboy2CustomOceanD3D11";

struct Vertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b, a;
    float u, v;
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
    float depthMeters = kRouteDeepDepthMeters;
    float landMask = 0.0f;
    float material = 0.0f;
    float shore = 0.0f;
    bool valid = false;
};

enum class CameraMode {
    WakeInspect,
    SideInspect,
    Chase,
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
        lighting.sunDirection = NormalizeOr(Vec3(0.50f, 0.20f, 0.80f), Vec3::Up());
        lighting.sunIntensity = 1.55f;
        lighting.sunColor = Vec3(1.0f, 0.58f, 0.22f);
        lighting.specularIntensity = 22.0f;
        lighting.ambientColor = Vec3(0.16f, 0.13f, 0.20f);
        lighting.skyHorizonColor = Vec3(1.0f, 0.48f, 0.16f);
        lighting.skyZenithColor = Vec3(0.07f, 0.04f, 0.20f);
        lighting.subsurfaceColor = Vec3(0.03f, 0.82f, 0.58f);
        lighting.subsurfaceStrength = 0.34f;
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
        shader.reserve(32768);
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
SamplerState g_wakeSampler : register(s0);
SamplerState g_oceanSampler : register(s1);
SamplerState g_routeSampler : register(s2);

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

float4 PSTerrain(VSOutput input) : SV_Target
{
    const float3 normal = normalize(input.normal);
    const float3 lightDirection = normalize(g_sunDirectionIntensity.xyz);
    const float nDotL = saturate(dot(normal, lightDirection));
    const float sunIntensity = max(g_sunDirectionIntensity.w, 0.0);
    const float3 baseColor = saturate(input.color.rgb);
    const float vegetationNoise =
        lerp(0.90, 1.05, ValueNoise(input.worldPosition.xz * 0.024)) *
        lerp(0.96, 1.04, ValueNoise(input.worldPosition.xz * 0.105 + 17.0));
    const float3 ambient = g_ambientColor.rgb * baseColor * 0.34;
    const float3 diffuse = g_sunColorSpecular.rgb * baseColor * nDotL * 0.62 * sunIntensity;
    return float4(saturate((ambient + diffuse) * vegetationNoise), 1.0);
}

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
        const float land = smoothstep(0.42, 0.66, route.g);
        const float hazard = 1.0 - smoothstep(g_minimapParams.y, g_minimapParams.y + 0.85, route.r);
        const float shoalLine = 1.0 - smoothstep(4.8, 5.8, route.r);
        const float3 waterColor = MinimapDepthColor(route.r);
        const float3 grassTint = float3(0.08, 0.38, 0.20);
        const float3 landColor = lerp(float3(0.70, 0.62, 0.42), float3(0.40, 0.54, 0.28), saturate(route.b * 0.58 + route.a * 0.18));
        mapColor = lerp(waterColor, grassTint, route.b * 0.38 * (1.0 - land));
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
    const float alpha = saturate(input.color.a * sharpStreak * (0.10 + droplets * 1.25 + fineSparkle * 0.65));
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
        return float4(g_routeParams.w, 0.0, 0.0, 0.0);
    }

    return g_routeTexture.SampleLevel(g_routeSampler, uv, 0.0);
}

float KeyWestSandbarBlend(float2 worldXZ)
{
    bool inRoute = false;
    const float4 route = RouteMapData(worldXZ, inRoute);
    if (inRoute) {
        const float shallowBank = 1.0 - smoothstep(2.0, max(g_routeParams.w * 0.52, 3.0), route.r);
        return saturate((shallowBank * 0.78 + route.a * 0.38) * (1.0 - route.g));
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
        return max(route.r, 0.03);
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
        return saturate(route.b * (1.0 - route.g));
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
    const float routeActive = inRoute ? 1.0 : 0.0;
    const float depth = inRoute ? max(route.r, 0.03) : KeyWestDepthMeters(worldXZ);
    const float keyWestAppearance = step(0.5, g_oceanAppearanceParams.x);
    const float seabedY = g_oceanProfile.x - depth;
    const float3 world = float3(worldXZ.x, seabedY, worldXZ.y);

    VSOutput output;
    output.position = mul(float4(world, 1.0), g_worldToClip);
    output.normal = float3(0.0, 1.0, 0.0);
    output.color = float4(1.0, 1.0, 1.0, max(keyWestAppearance, routeActive));
    output.worldPosition = world;
    output.uv = input.uv;
    output.foam = 0.0;
    output.waveSlope = 0.0;
    output.crestCue = 0.0;
    output.troughCue = 0.0;
    output.breakerCue = 0.0;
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
    const float depth = inRoute ? max(route.r, 0.03) : KeyWestDepthMeters(worldXZ);
    const float landMask = inRoute ? saturate(route.g) : 0.0;
    const float shoreSand = inRoute ? saturate(route.a) * (1.0 - landMask) : 0.0;
    const float grass = inRoute ? saturate(route.b) * (1.0 - landMask) : 0.0;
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
    const float bottomNoise =
        ValueNoise(worldXZ * 0.18) * 0.080 +
        ValueNoise(worldXZ * 0.72 + 13.0) * 0.040;
    const float3 deepFloor = g_keyWestDeepColor.rgb * 0.28;
    const float3 sand = float3(0.68, 0.65, 0.55);
    const float3 grassColor = g_keyWestGrassColor.rgb * 0.70;
    float3 bottom = lerp(deepFloor, sand, sandWeight);
    bottom = lerp(bottom, grassColor, grass);
    bottom *= 0.88 + bottomNoise + sandWeight * 0.08;
    bottom += float3(1.0, 0.92, 0.66) * caustics * 0.18;
    return float4(lerp(deepFloor, saturate(bottom), keyWestAppearance), 1.0);
}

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
    const float depth = max(routeData.r, 0.03);
    const float material = saturate(routeData.b);
    const float shore = saturate(routeData.a);
    const float grassMask = pow(material, 1.15);

    float3 waterColor = float3(0.72, 0.95, 0.90);
    waterColor = lerp(waterColor, float3(0.08, 0.86, 0.78), smoothstep(0.08, 0.75, depth));
    waterColor = lerp(waterColor, float3(0.03, 0.34, 0.48), smoothstep(1.60, 5.50, depth));
    waterColor = lerp(waterColor, float3(0.01, 0.08, 0.24), smoothstep(6.00, 12.00, depth));

    const float3 sandBottom = float3(0.90, 0.86, 0.66) * (1.0 + shore * 0.10);
    const float3 grassBottom = float3(0.055, 0.120, 0.045);
    const float3 bottomColor = lerp(sandBottom, grassBottom, grassMask);
    const float bottomVisibility =
        exp(-depth / max(g_oceanAppearanceParams.w * 0.70, 3.0)) *
        (1.0 - smoothstep(4.0, 7.0, depth));

    float3 color =
        waterColor * (1.0 - bottomVisibility * 0.25) +
        bottomColor * bottomVisibility * 0.58;

    const float shallowGrass = grassMask * bottomVisibility * (1.0 - smoothstep(4.0, 7.0, depth));
    color *= lerp(float3(1.0, 1.0, 1.0), float3(0.82, 0.92, 0.76), shallowGrass * 0.35);
    color = lerp(color, waterColor * 1.08, saturate(max(heightAboveMean, 0.0) * 0.06 + totalSlope * 0.07 + shore * 0.08));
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
        const float amplitude = g_waveDirAmp[i].z;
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
        const float choppiness = saturate(steepness * (2.05 + crestSharpness * 1.90));
        const float crestPull = lerp(1.05, 1.85, crestBlade);
        const float chopAmplitude = min(amplitude * choppiness * crestPull, wavelength * 0.20);
        horizontalDisplacement += direction * (chopAmplitude * c);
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
    const float whitecap = saturate(max(
        max(slopeCue * heightCue, breakerCue) * lerp(1.0, 0.82, keyWestAppearance),
        wakeFoam));

    const float waveScale = max(g_oceanProfile.z, 0.25);
    const float heightAboveMean = height - g_oceanProfile.x;
    const float heightBand = saturate(heightAboveMean / waveScale * 0.62 + 0.50);
    const float slopeBand = smoothstep(0.05, 0.58, totalSlope);
    const float crestCue = smoothstep(0.02, waveScale * 0.24, heightAboveMean) *
        smoothstep(0.06, 0.38, totalSlope);
    const float troughCue = smoothstep(0.02, waveScale * 0.40, -heightAboveMean) *
        (0.42 + 0.58 * slopeBand);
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
    output.breakerCue = breakerCue;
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
    const float time = g_oceanCenterDomainTimeCount.z;
    const float keyWestAppearance = step(0.5, g_oceanAppearanceParams.x);
    const float openAppearance = 1.0 - keyWestAppearance;
    const float waveScale = max(g_oceanProfile.z, 0.25);
    const float openDetailStrength = smoothstep(1.35, 3.20, waveScale);
    const float4 wake = SampleWake(input.worldPosition.xz);
    clip(0.5 - WakeHullMask(wake));
    bool inRoute = false;
    const float4 routeData = RouteMapData(input.worldPosition.xz, inRoute);
    const float routeInfluence = inRoute ? 1.0 : 0.0;
    clip(lerp(1.0, 0.52 - routeData.g, routeInfluence));
    const float flatten = saturate(wake.b);
    const float3 cameraVector = g_cameraPosition.xyz - input.worldPosition;
    const float viewDistance = length(cameraVector);
    const float4 ambientWave = OceanWaveHeightSlope(input.worldPosition.xz, viewDistance);
    const float ambientScale = 1.0 - flatten * 0.96;
    const float2 baseSlope =
        ambientWave.yz * ambientScale +
        WakeDisplacementSlope(input.worldPosition.xz);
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
    const float pixelTroughCue =
        smoothstep(0.02, waveScale * 0.40, -pixelHeightAboveMean) *
        (0.42 + 0.58 * pixelSlopeBand);
    const float distanceDetailFade =
        1.0 - smoothstep(g_oceanFogParams.z, max(g_oceanFogParams.w, g_oceanFogParams.z + 1.0), viewDistance);
    const float microDistanceFade = distanceDetailFade;
    const float2 capillarySlope = CapillaryNormalSlope(input.worldPosition.xz, time);
    const float2 openRippleSlope =
        OpenOceanRippleSlope(input.worldPosition.xz, time) *
        openAppearance *
        lerp(0.03, 0.30, openDetailStrength) *
        lerp(0.10, 1.0, microDistanceFade);
    const float2 detailSlope =
        openRippleSlope +
        capillarySlope *
        lerp(0.24, lerp(0.10, 0.58, openDetailStrength), openAppearance) *
        lerp(0.18, 1.0, microDistanceFade);
    const float3 normal = normalize(float3(
        -(baseSlope.x + detailSlope.x),
        1.0,
        -(baseSlope.y + detailSlope.y)));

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
    const float crestFoam = saturate(max(
        max(max(input.foam * lerp(0.25, 1.0, keyWestAppearance), slopeFoam), crestLineFoam),
        pixelBreakerCue * 1.18));
    const float rawFoam = saturate(max(wakeFoam, crestFoam));
    const float farFoamFade = lerp(0.18, 1.0, distanceDetailFade);
    const float wakeFoamMask = FoamBreakupMask(input.worldPosition.xz, time, wakeFoam * farFoamFade);
    const float crestFoamMask = FoamBreakupMask(input.worldPosition.xz * 1.17 + 23.0, time * 1.13, crestFoam * farFoamFade);
    const float foam = saturate(
        max(wakeFoamMask, crestFoamMask * 0.98) *
        smoothstep(0.010, 0.22, rawFoam * farFoamFade) +
        crestLineFoam * 0.36 * farFoamFade);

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

    const float routeDepthMeters = max(routeData.r, 0.03);
    float3 routeWater = RouteMapBaseColor(routeData, pixelHeightAboveMean, pixelWaveSlope);
    routeWater = saturate(routeWater * (0.78 + 0.38 * nDotL));
    routeWater = lerp(routeWater, g_keyWestDeepColor.rgb * 0.78, saturate(pixelTroughCue * 0.18 + faceShadow * 0.10));
    {
        const float shallowRoute = 1.0 - smoothstep(0.60, 6.00, routeDepthMeters);
        const float shoreRoute = routeData.a * (1.0 - smoothstep(2.50, 8.00, routeDepthMeters));
        const float3 shallowLens = float3(0.08, 0.85, 0.78);
        const float3 deepLens = g_keyWestDeepColor.rgb * 0.92;
        const float3 routeLens = lerp(shallowLens, deepLens, smoothstep(0.80, 8.50, routeDepthMeters));
        routeWater = lerp(routeWater, routeLens, saturate(shallowRoute * 0.46 + shoreRoute * 0.18));
    }
    routeWater = lerp(
        routeWater,
        g_keyWestShallowColor.rgb * 1.13,
        saturate(faceLight * 0.20 + pixelCrestCue * 0.12 + routeData.a * 0.10));
    routeWater = saturate(
        routeWater +
        pixelCrestCue * float3(0.040, 0.125, 0.086) +
        g_subsurfaceColorStrength.rgb * (scatter * 0.66 + troughScatter * 0.40));

    const float3 mappedWater = lerp(openWater, keyWestWater, keyWestAppearance);
    const float3 refracted = lerp(mappedWater, routeWater, routeInfluence);
    const float3 reflected = skyReflection;
    const float3 water = max(
        lerp(refracted, reflected, fresnel) +
        sunSpecular * (0.20 + glitterBreakup * 0.82 * distanceDetailFade),
        0.0);
    const float3 foamLight = saturate(g_ambientColor.rgb + g_sunColorSpecular.rgb * (0.28 + nDotL * 0.95) * sunIntensity);
    const float3 foamShadow = lerp(float3(0.58, 0.68, 0.72), float3(1.0, 0.96, 0.86), nDotL);
    const float foamPorosity = saturate(max(wakeFoamMask, crestFoamMask));
    const float3 openFoamColor =
        saturate(float3(0.82, 0.94, 0.94) * foamLight * foamShadow * lerp(0.66, 1.06, foamPorosity));
    const float3 keyWestFoamColor =
        saturate(float3(0.88, 0.97, 0.92) * foamLight * foamShadow * lerp(0.70, 1.08, foamPorosity));
    const float3 foamTint = lerp(openFoamColor, keyWestFoamColor, keyWestAppearance);
    const float3 foamColor = lerp(water * 1.05, foamTint, lerp(0.58, 0.82, saturate(rawFoam)));
    const float foamAlpha = saturate(foam * lerp(0.52, 0.90, saturate(rawFoam)) * lerp(0.62, 1.0, foamPorosity));
    const float waterColumnDepth = WaterColumnDepthMeters(input);
    const float shallowWaterAlpha = lerp(0.18, 0.92, smoothstep(0.16, 4.85, waterColumnDepth));
    const float routeWaterAlpha = lerp(0.52, 0.96, smoothstep(0.20, 6.00, routeDepthMeters));
    const float waterAlpha = lerp(lerp(1.0, shallowWaterAlpha, keyWestAppearance), routeWaterAlpha, routeInfluence);
    const float finalAlpha = saturate(max(waterAlpha, foamAlpha));
    const float horizonFog =
        smoothstep(g_oceanFogParams.x, max(g_oceanFogParams.y, g_oceanFogParams.x + 1.0), viewDistance);
    const float verticalHaze =
        smoothstep(-0.02, 0.32, saturate((input.worldPosition.y - g_frameCameraPosition.y) * 0.008 + 0.18));
    const float fog = saturate(horizonFog * lerp(1.08, 0.86, verticalHaze));
    const float3 hazeDirection = normalize(input.worldPosition - g_frameCameraPosition.xyz);
    const float3 hazeColor = lerp(g_skyHorizonColor.rgb, AnalyticalSky(hazeDirection), 0.42);
    const float3 finalColor = lerp(lerp(water, foamColor, foamAlpha), hazeColor, fog);
    const float opaqueFarAlpha = lerp(finalAlpha, 1.0, fog);
    return float4(finalColor, opaqueFarAlpha);
}
)";
        return shader;
    }();
    return source;
}

BoatWaterVfxProfile MakeCustomOceanBoatWaterVfxProfile() {
    BoatWaterVfxProfile profile;
    profile.nearDetailedRange = 90.0f;
    profile.midDetailedRange = 180.0f;
    profile.farRange = 360.0f;
    profile.lowLodWakeStartRange = 50.0f;
    profile.maxFoamPatches = 48;
    profile.maxSprayParticles = 192;
    profile.maxRipplePatches = 24;
    profile.maxFrameCommands = 56;
    profile.bow.scale = 0.34f;
    profile.wash.scale = 0.18f;
    profile.propeller.scale = 0.22f;
    profile.ripple.scale = 0.22f;
    profile.dynamicFoam.scale = 0.16f;
    profile.dynamicDisturbance.scale = 0.18f;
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
    void ApplyRouteGrounding(float dt);
    void UpdateVfx(float dt);
    void EmitWaveCrestSpray(float dt);
    void EmitKelvinWakeSplats(float dt);
    void Render();
    void BuildOceanVertices();
    bool BuildTerrainMesh();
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
    ComPtr<ID3D11Buffer> terrainVertexBuffer_;
    ComPtr<ID3D11Buffer> terrainIndexBuffer_;
    ComPtr<ID3D11Buffer> mangroveRootVertexBuffer_;
    ComPtr<ID3D11Buffer> mangroveRootIndexBuffer_;
    ComPtr<ID3D11Buffer> mangroveRootInstanceBuffer_;
    ComPtr<ID3D11Buffer> mangroveCanopyVertexBuffer_;
    ComPtr<ID3D11Buffer> mangroveCanopyIndexBuffer_;
    ComPtr<ID3D11Buffer> mangroveCanopyInstanceBuffer_;
    ComPtr<ID3D11Buffer> boatVertexBuffer_;
    ComPtr<ID3D11Buffer> boatIndexBuffer_;
    ComPtr<ID3D11Buffer> sprayVertexBuffer_;
    ComPtr<ID3D11Texture2D> wakeTexture_;
    ComPtr<ID3D11ShaderResourceView> wakeSrv_;
    ComPtr<ID3D11Texture2D> oceanNormalTexture_;
    ComPtr<ID3D11ShaderResourceView> oceanNormalSrv_;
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
    BoatWaterVfxSystem waterVfx_{MakeCustomOceanBoatWaterVfxProfile()};
    CustomOceanPreset currentPreset_ = CustomOceanPreset::MiamiModerate;
    CustomOceanSurface ocean_{MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate)};

    VisualMesh visualMesh_;
    std::vector<Vertex> oceanVertices_;
    std::vector<std::uint32_t> oceanIndices_;
    std::vector<Vertex> terrainVertices_;
    std::vector<std::uint32_t> terrainIndices_;
    std::vector<Vertex> mangroveRootVertices_;
    std::vector<std::uint32_t> mangroveRootIndices_;
    std::vector<Vertex> mangroveCanopyVertices_;
    std::vector<std::uint32_t> mangroveCanopyIndices_;
    std::vector<MangroveInstance> mangroveRootInstances_;
    std::vector<MangroveInstance> mangroveCanopyInstances_;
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
    hydro_.SetHullMesh(MakePlaningMonohullHull(preset_.hullDimensions));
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
    if (!CreateRouteMapTexture()) {
        return false;
    }
    if (!BuildTerrainMesh()) {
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

bool CustomOceanApp::CreateRouteMapTexture() {
    routeCpuData_.assign(static_cast<std::size_t>(kRouteMapSize * kRouteMapSize), XMFLOAT4());
    for (int y = 0; y < kRouteMapSize; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(kRouteMapSize - 1);
        const float worldZ = (v - 0.5f) * kRouteTileSizeMeters;
        for (int x = 0; x < kRouteMapSize; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(kRouteMapSize - 1);
            const float worldX = (u - 0.5f) * kRouteTileSizeMeters;

            const float islandX = worldX - 930.0f;
            const float islandZ = worldZ - 330.0f;
            const float islandNorm = std::sqrt(
                (islandX * islandX) / (520.0f * 520.0f) +
                (islandZ * islandZ) / (250.0f * 250.0f));
            const float landMask = 1.0f - SmoothStep(0.92f, 1.03f, islandNorm);
            const float islandShelf = 1.0f - SmoothStep(1.02f, 2.85f, islandNorm);

            const float sandbarCenterZ =
                -230.0f +
                std::sin(worldX * 0.0031f) * 90.0f +
                std::sin(worldX * 0.0074f + 1.7f) * 35.0f;
            const float barAcross = std::abs(worldZ - sandbarCenterZ) /
                (260.0f + 65.0f * std::sin(worldX * 0.0020f + 0.6f));
            const float barAlong = std::abs(worldX + 280.0f) / 1650.0f;
            const float sandbar =
                (1.0f - SmoothStep(0.64f, 1.76f, barAcross)) *
                (1.0f - SmoothStep(0.82f, 1.10f, barAlong));

            const float outerBank =
                (1.0f - SmoothStep(0.48f, 1.15f, std::abs(worldZ + 710.0f) / 520.0f)) *
                (1.0f - SmoothStep(0.70f, 1.12f, std::abs(worldX - 320.0f) / 1920.0f));
            const float bank = Saturate(std::max(std::max(islandShelf, sandbar), outerBank * 0.64f));
            const float channelNoise =
                0.5f + 0.5f * std::sin(worldX * 0.0068f + worldZ * 0.0032f + std::sin(worldZ * 0.0041f) * 1.3f);
            const float channelCut =
                SmoothStep(0.46f, 0.86f, channelNoise) *
                (1.0f - SmoothStep(0.62f, 1.18f, std::abs(worldZ - 120.0f) / 420.0f));

            float depth = kRouteDeepDepthMeters;
            const float bankDepth = 1.15f + (1.0f - bank) * 9.0f + channelCut * 5.0f;
            depth = depth + (bankDepth - depth) * bank;
            depth = depth + (0.05f - depth) * landMask;
            depth = Clamp(depth, 0.03f, kRouteDeepDepthMeters);

            const float grassPatch =
                0.5f + 0.5f * std::sin(worldX * 0.012f - worldZ * 0.018f + std::sin(worldX * 0.004f) * 1.8f);
            const float grassFine =
                0.5f + 0.5f * std::sin(worldX * 0.037f + worldZ * 0.029f + 4.1f);
            const float depthForGrass =
                SmoothStep(2.0f, 5.2f, depth) *
                (1.0f - SmoothStep(15.0f, 29.0f, depth));
            const float material =
                Saturate((grassPatch * 0.68f + grassFine * 0.22f + islandShelf * 0.10f - 0.34f) * 1.65f) *
                depthForGrass *
                (1.0f - landMask);
            const float shoreInfluence =
                Saturate(std::max(
                    1.0f - SmoothStep(1.0f, 2.35f, islandNorm),
                    std::max(bank * 0.58f, landMask)));

            routeCpuData_[static_cast<std::size_t>(y * kRouteMapSize + x)] =
                XMFLOAT4(depth, landMask, material, shoreInfluence);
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
    const Vec3 mangrove(0.12f, 0.20f, 0.08f);

    std::vector<float> heights(static_cast<std::size_t>(grid * grid), 0.0f);
    std::vector<float> rawLandWeights(static_cast<std::size_t>(grid * grid), 0.0f);
    std::vector<float> landWeights(static_cast<std::size_t>(grid * grid), 0.0f);
    std::vector<Vec3> colors(static_cast<std::size_t>(grid * grid), mangrove);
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
            const float rawLand = Saturate(sample.landMask);
            const float land = SmoothStep(0.12f, 0.78f, sample.landMask);
            const float landHeight =
                land * (1.25f + sample.shore * 0.35f) +
                land * land * 0.65f;
            const float heightBlend = SmoothStep(0.35f, 0.78f, rawLand);
            const float height = landHeight * heightBlend;
            const float colorNoise =
                0.90f +
                0.075f * std::sin(worldX * 0.021f + worldZ * 0.015f) +
                0.050f * std::sin(worldX * -0.053f + worldZ * 0.047f + 1.9f);
            const Vec3 color(
                Saturate(mangrove.x * colorNoise),
                Saturate(mangrove.y * colorNoise),
                Saturate(mangrove.z * colorNoise));

            heights[index(x, z)] = height;
            rawLandWeights[index(x, z)] = rawLand;
            landWeights[index(x, z)] = land;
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
            const float maxLand = std::max(
                std::max(rawLandWeights[index(x, z)], rawLandWeights[index(x + 1, z)]),
                std::max(rawLandWeights[index(x, z + 1)], rawLandWeights[index(x + 1, z + 1)]));
            const float avgLand =
                (rawLandWeights[index(x, z)] +
                 rawLandWeights[index(x + 1, z)] +
                 rawLandWeights[index(x, z + 1)] +
                 rawLandWeights[index(x + 1, z + 1)]) *
                0.25f;
            if (maxLand <= 0.35f || avgLand <= 0.28f) {
                continue;
            }

            const std::uint32_t i0 = static_cast<std::uint32_t>(index(x, z));
            const std::uint32_t i1 = static_cast<std::uint32_t>(index(x + 1, z));
            const std::uint32_t i2 = static_cast<std::uint32_t>(index(x, z + 1));
            const std::uint32_t i3 = static_cast<std::uint32_t>(index(x + 1, z + 1));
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
    mangroveRootInstances_.clear();
    mangroveCanopyInstances_.clear();

    mangroveRootVertexBuffer_.Reset();
    mangroveRootIndexBuffer_.Reset();
    mangroveRootInstanceBuffer_.Reset();
    mangroveCanopyVertexBuffer_.Reset();
    mangroveCanopyIndexBuffer_.Reset();
    mangroveCanopyInstanceBuffer_.Reset();

    if (!routeMapEnabled_ ||
        routeCpuData_.size() != static_cast<std::size_t>(kRouteMapSize * kRouteMapSize) ||
        routeSizeMeters_.x <= 0.0f ||
        routeSizeMeters_.y <= 0.0f) {
        return true;
    }

    BuildMangroveRootMesh(mangroveRootVertices_, mangroveRootIndices_);
    BuildMangroveCanopyMesh(mangroveCanopyVertices_, mangroveCanopyIndices_);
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

    constexpr std::size_t kMaxRootInstances = 3200u;
    constexpr std::size_t kMaxCanopyInstances = 7200u;
    const float metersPerTexelX = routeSizeMeters_.x / static_cast<float>(kRouteMapSize - 1);
    const float metersPerTexelZ = routeSizeMeters_.y / static_cast<float>(kRouteMapSize - 1);
    const float jitterRadius = std::max(metersPerTexelX, metersPerTexelZ) * 1.35f;

    for (int z = 1; z < kRouteMapSize - 1; z += kMangroveRouteStep) {
        for (int x = 1; x < kRouteMapSize - 1; x += kMangroveRouteStep) {
            if (mangroveRootInstances_.size() >= kMaxRootInstances ||
                mangroveCanopyInstances_.size() >= kMaxCanopyInstances) {
                break;
            }

            const XMFLOAT4& center = texel(x, z);
            const float rawLand = Saturate(center.y);
            if (rawLand < 0.32f || rawLand > 0.52f) {
                continue;
            }

            const float gradientX = texel(x + 1, z).y - texel(x - 1, z).y;
            const float gradientZ = texel(x, z + 1).y - texel(x, z - 1).y;
            const Vec3 inland = NormalizeOr(Vec3(gradientX, 0.0f, gradientZ), Vec3::Zero());
            if (LengthSquared(inland) < 1.0e-6f) {
                continue;
            }
            const Vec3 waterNormal = inland * -1.0f;
            const Vec3 tangent = NormalizeOr(Cross(Vec3::Up(), waterNormal), Vec3::Right());
            const float edgeFactor =
                SmoothStep(0.32f, 0.38f, rawLand) *
                (1.0f - SmoothStep(0.46f, 0.54f, rawLand));
            const float density = 0.64f + edgeFactor * 0.34f;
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

            const float land = SmoothStep(0.12f, 0.78f, rawLand);
            const float landHeight =
                land * (1.25f + center.w * 0.35f) +
                land * land * 0.65f;
            const float terrainHeight = landHeight * SmoothStep(0.35f, 0.78f, rawLand);

            const float yawToWater = std::atan2(waterNormal.x, waterNormal.z);
            const int rootCount = 2 + static_cast<int>(Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 30u) < edgeFactor * 0.92f);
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
                3 +
                static_cast<int>(edgeFactor * 1.70f) +
                static_cast<int>(Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 40u) < edgeFactor * 0.80f);
            for (int n = 0; n < canopyCount && mangroveCanopyInstances_.size() < kMaxCanopyInstances; ++n) {
                const std::uint32_t salt = static_cast<std::uint32_t>(n * 41 + 41);
                const float outward = (n % 2 == 0)
                    ? (0.5f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 1u) * 1.25f)
                    : -(1.0f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 2u) * 5.5f);
                const Vec3 canopyPos =
                    base +
                    waterNormal * outward +
                    tangent * ((Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 3u) - 0.5f) * jitterRadius * 1.9f);
                const float sx = 3.0f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 4u) * 2.5f;
                const float sz = 3.0f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 5u) * 2.5f;
                const float sy = 0.90f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), salt + 6u) * 0.90f;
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

    for (int z = 2; z < kRouteMapSize - 2 && mangroveCanopyInstances_.size() < kMaxCanopyInstances; z += 5) {
        for (int x = 2; x < kRouteMapSize - 2 && mangroveCanopyInstances_.size() < kMaxCanopyInstances; x += 5) {
            const XMFLOAT4& center = texel(x, z);
            const float rawLand = Saturate(center.y);
            if (rawLand < 0.58f) {
                continue;
            }

            const float edgeReject =
                SmoothStep(0.58f, 0.76f, rawLand) *
                (1.0f - SmoothStep(0.98f, 1.01f, rawLand));
            const float density =
                0.16f +
                edgeReject * 0.24f +
                SmoothStep(0.74f, 0.95f, rawLand) * 0.18f;
            if (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 71u) > density) {
                continue;
            }

            const float u = static_cast<float>(x) / static_cast<float>(kRouteMapSize - 1);
            const float v = static_cast<float>(z) / static_cast<float>(kRouteMapSize - 1);
            Vec3 base(
                routeOriginXZ_.x + (u - 0.5f) * routeSizeMeters_.x,
                0.0f,
                routeOriginXZ_.y + (v - 0.5f) * routeSizeMeters_.y);
            const float jitterX = (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 72u) * 2.0f - 1.0f) * jitterRadius * 1.85f;
            const float jitterZ = (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 73u) * 2.0f - 1.0f) * jitterRadius * 1.85f;
            base = base + Vec3(jitterX, 0.0f, jitterZ);

            const float land = SmoothStep(0.12f, 0.78f, rawLand);
            const float landHeight =
                land * (1.25f + center.w * 0.35f) +
                land * land * 0.65f;
            const float terrainHeight = landHeight * SmoothStep(0.35f, 0.78f, rawLand);
            const float crown = SmoothStep(0.70f, 0.98f, rawLand);
            const float scaleBase = 1.52f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 74u) * 1.05f;
            const float heightBoost = 1.0f + crown * (0.18f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 75u) * 0.42f);
            const float green = 0.118f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 76u) * 0.095f;
            const Vec3 tint(
                0.043f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 77u) * 0.028f,
                green,
                0.030f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 78u) * 0.028f);
            mangroveCanopyInstances_.push_back(makeInstance(
                Vec3(base.x, terrainHeight + 1.14f + crown * 0.42f, base.z),
                Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 79u) * kTwoPi,
                Vec3(scaleBase * 1.32f, scaleBase * 0.92f * heightBoost, scaleBase * 1.06f),
                tint));

            if (rawLand > 0.78f &&
                Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 81u) < 0.18f &&
                mangroveCanopyInstances_.size() < kMaxCanopyInstances) {
                const float towerScale = scaleBase * (0.82f + Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 82u) * 0.38f);
                mangroveCanopyInstances_.push_back(makeInstance(
                    Vec3(
                        base.x + (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 83u) - 0.5f) * jitterRadius,
                        terrainHeight + 1.92f,
                        base.z + (Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 84u) - 0.5f) * jitterRadius),
                    Hash01(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(z), 85u) * kTwoPi,
                    Vec3(towerScale * 0.96f, towerScale * 1.36f, towerScale * 0.88f),
                    Vec3(tint.x * 1.12f, tint.y * 1.10f, tint.z * 1.08f)));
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
            "CreateBuffer failed for mangrove canopy index buffer")) {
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
    ApplyWindMode(profile);
    if (staticWaterlineCalibration_) {
        ApplyStaticWaterlineCalibration(profile);
    }
    ocean_.SetProfile(profile);
    ocean_.WakeBuffer().Reset(boatPosition);
    waterVfx_.Reset();
}

void CustomOceanApp::ApplyWindMode(CustomOceanProfile& profile) const {
    const Vec3 baseDirection =
        NormalizeOr(ProjectOnPlane(profile.windDirection, Vec3::Up()), Vec3::Forward());
    const float presetWind = std::max(profile.windSpeed, 0.0f);
    switch (windMode_) {
    case 1:
        profile.windSpeed = 0.0f;
        profile.windDirection = baseDirection;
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
    initial.position.y = ocean_.Sample(initial.position).height + (staticWaterlineCalibration_ ? 0.70f : 0.95f);
    initial.orientation = Quat::Identity();
    initial.linearVelocity = Vec3::Zero();
    initial.angularVelocity = Vec3::Zero();
    simulator_.Reset(initial);
    ocean_.WakeBuffer().Reset(initial.position);
    waterVfx_.Reset();
    manualTrimOffset_ = 0.0f;
    wakeSplatDistance_ = 0.0f;
}

RouteSampleCpu CustomOceanApp::SampleRouteCpu(const Vec3& worldPosition) const {
    RouteSampleCpu invalid;
    invalid.depthMeters = routeDeepDepthMeters_;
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
    const auto bilinear = [&](float XMFLOAT4::*field) {
        const float a = s00.*field + (s10.*field - s00.*field) * tx;
        const float b = s01.*field + (s11.*field - s01.*field) * tx;
        return a + (b - a) * ty;
    };

    RouteSampleCpu sample;
    sample.depthMeters = bilinear(&XMFLOAT4::x);
    sample.landMask = bilinear(&XMFLOAT4::y);
    sample.material = bilinear(&XMFLOAT4::z);
    sample.shore = bilinear(&XMFLOAT4::w);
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
    const Vec3 depthGradient(
        (px.depthMeters - nx.depthMeters) * invSpan,
        0.0f,
        (pz.depthMeters - nz.depthMeters) * invSpan);
    const Vec3 landGradient(
        (px.landMask - nx.landMask) * invSpan,
        0.0f,
        (pz.landMask - nz.landMask) * invSpan);

    Vec3 normal = depthGradient - landGradient * 7.5f;
    if (LengthSquared(normal) < 1.0e-8f) {
        normal = Vec3(worldPosition.x - 930.0f, 0.0f, worldPosition.z - 330.0f);
    }
    return NormalizeOr(ProjectOnPlane(normal, Vec3::Up()), Vec3::Zero());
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
    const std::array<Vec3, 7> footprint = {
        Vec3(0.0f, keelY + preset_.hullDimensions.bowKeelRise * 0.34f, length * 0.43f),
        Vec3(0.0f, keelY, length * 0.10f),
        Vec3(0.0f, keelY, -length * 0.42f),
        Vec3(-beam * 0.43f, preset_.hullDimensions.transomChineY + 0.02f, length * 0.05f),
        Vec3(beam * 0.43f, preset_.hullDimensions.transomChineY + 0.02f, length * 0.05f),
        Vec3(-beam * 0.40f, preset_.hullDimensions.transomChineY, -length * 0.40f),
        Vec3(beam * 0.40f, preset_.hullDimensions.transomChineY, -length * 0.40f),
    };

    const float meanWaterHeight = ocean_.GetProfile().meanHeight;
    Vec3 shoreNormalSum = Vec3::Zero();
    float shoreContact = 0.0f;
    float bottomContact = 0.0f;
    float verticalCorrection = 0.0f;

    for (const Vec3& localPoint : footprint) {
        const Vec3 point = transformPoint(localPoint);
        const RouteSampleCpu sample = SampleRouteCpu(point);
        if (!sample.valid) {
            continue;
        }

        const float land = SmoothStep(0.36f, 0.72f, sample.landMask);
        const float seabedY = meanWaterHeight - sample.depthMeters;
        const float landY = meanWaterHeight + 0.08f + sample.shore * 1.12f;
        const float groundY = land > 0.01f ? std::max(seabedY, landY) : seabedY;
        const float penetration = groundY + 0.05f - point.y;
        const float bottom = SmoothStep(0.02f, 0.54f, penetration);
        if (land <= 0.0f && bottom <= 0.0f) {
            continue;
        }

        const Vec3 normal = RouteShoreNormal(point);
        if (LengthSquared(normal) > 1.0e-8f) {
            shoreNormalSum += normal * (land + bottom * 0.22f);
        }
        shoreContact = std::max(shoreContact, land);
        bottomContact = std::max(bottomContact, bottom);
        verticalCorrection = std::max(verticalCorrection, penetration * std::max(bottom, land * 0.60f));
    }

    const float contact = std::max(shoreContact, bottomContact);
    if (contact <= 0.0f) {
        return;
    }

    const Vec3 shoreNormal = NormalizeOr(shoreNormalSum, Vec3::Zero());
    Vec3 horizontalVelocity = ProjectOnPlane(body.linearVelocity, Vec3::Up());
    if (LengthSquared(shoreNormal) > 1.0e-8f && shoreContact > 0.01f) {
        const float intoShore = Dot(horizontalVelocity, shoreNormal);
        if (intoShore < 0.0f) {
            body.linearVelocity -= shoreNormal * (intoShore * Clamp(0.70f + shoreContact * 0.24f, 0.0f, 0.96f));
        }
        const float pushMeters =
            Clamp(shoreContact * 0.030f + std::max(-intoShore, 0.0f) * dt * 0.72f, 0.0f, 0.16f);
        body.position += shoreNormal * pushMeters;
    }

    if (verticalCorrection > 0.0f) {
        body.position.y += Clamp(verticalCorrection * 0.58f, 0.0f, 0.14f);
        if (body.linearVelocity.y < 0.0f) {
            body.linearVelocity.y *= 1.0f - Clamp(bottomContact * 0.88f, 0.0f, 0.92f);
        }
    }

    horizontalVelocity = ProjectOnPlane(body.linearVelocity, Vec3::Up());
    const float horizontalDamping = Clamp(bottomContact * 0.045f + shoreContact * 0.075f, 0.0f, 0.16f);
    body.linearVelocity -= horizontalVelocity * horizontalDamping;
    body.angularVelocity *= 1.0f - Clamp(contact * 0.070f, 0.0f, 0.14f);
}

void CustomOceanApp::FixedStep() {
    ocean_.AdvanceTime(kPhysicsDt);
    ocean_.WakeBuffer().Recenter(simulator_.GetState().position);
    ocean_.WakeBuffer().Advance(kPhysicsDt, ocean_.GetProfile());

    simulator_.Step(hydro_, input_, kPhysicsDt, ocean_);
    ApplyRouteGrounding(kPhysicsDt);
    const RigidBodyState& body = simulator_.GetState();
    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const float speed = Length(ProjectOnPlane(body.linearVelocity, Vec3::Up()));
    ocean_.WakeBuffer().AddHullMask(
        body.position + forward * (preset_.hullDimensions.length * 0.02f),
        forward,
        preset_.hullDimensions.length * Clamp(0.72f + speed * 0.006f, 0.72f, 0.88f),
        preset_.hullDimensions.beam * Clamp(0.50f + speed * 0.004f, 0.50f, 0.66f));
    if (!staticWaterlineCalibration_) {
        UpdateVfx(kPhysicsDt);
        EmitKelvinWakeSplats(kPhysicsDt);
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

    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 right = NormalizeOr(Cross(Vec3::Up(), forward), Vec3::Right());
    const float speed = std::max(debug.speedThroughWater, Length(ProjectOnPlane(body.linearVelocity, Vec3::Up())));
    const float speedWidthScale = Clamp(0.82f + speed * 0.026f, 0.82f, 1.85f);
    const float speedLengthScale = Clamp(0.88f + speed * 0.044f, 0.88f, 2.45f);
    const float speedFoamScale = Clamp(std::exp(std::max(speed - 7.0f, 0.0f) * 0.048f), 0.86f, 3.25f);
    const float speedEnergyScale = Clamp(0.72f + speed * 0.050f, 0.72f, 2.65f);
    const float spreadScale = SmoothStep(8.0f, 30.0f, speed) * 0.42f;

    for (const BoatWaterFoamSplat& splat : waterVfx_.GetFoamSplats()) {
        BoatWaterFoamSplat scaled = splat;
        scaled.radius *= speedWidthScale;
        scaled.stretch *= speedLengthScale;
        scaled.intensity = Saturate(splat.intensity * speedFoamScale);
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
    const Vec3 stern = body.position - forward * (preset_.hullDimensions.length * 0.43f);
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
    if (staticWaterlineCalibration_) {
        input_.throttle = 0.0f;
        input_.steering = 0.0f;
        input_.trim = 0.0f;
        manualTrimOffset_ = 0.0f;
    } else {
        input_.throttle = keyReverse_ ? -1.0f : (keyForward_ ? 1.0f : 0.0f);
        input_.steering = (keyRight_ ? 1.0f : 0.0f) + (keyLeft_ ? -1.0f : 0.0f);
        manualTrimOffset_ += (keyTrimUp_ ? 1.0f : 0.0f) * dt * 0.45f;
        manualTrimOffset_ -= (keyTrimDown_ ? 1.0f : 0.0f) * dt * 0.45f;
        manualTrimOffset_ = Clamp(manualTrimOffset_, -0.22f, 0.22f);
        input_.trim = Clamp(0.040f + 0.125f * SmoothStep(10.0f, 26.0f, speed) + manualTrimOffset_, -0.22f, 0.36f);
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

        const Vec3 p0 = tail - right;
        const Vec3 p1 = tail + right;
        const Vec3 p2 = head + right;
        const Vec3 p3 = head - right;

        const auto push = [&](const Vec3& p, float u, float v) {
            sprayVertices_.push_back(Vertex{
                p.x,
                p.y,
                p.z,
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

        push(p0, 0.0f, 1.0f);
        push(p1, 1.0f, 1.0f);
        push(p2, 1.0f, 0.0f);
        push(p0, 0.0f, 1.0f);
        push(p2, 1.0f, 0.0f);
        push(p3, 0.0f, 0.0f);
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
    const bool renderRouteMap = routeMapEnabled_ && routeMapSrv_;
    const bool renderSeabed =
        ocean_.GetProfile().appearance.appearance == CustomOceanAppearance::KeyWestSandFlats ||
        renderRouteMap;
    const bool renderTerrain =
        terrainVertexBuffer_ &&
        terrainIndexBuffer_ &&
        !terrainIndices_.empty();
    const bool renderMangroves =
        mangroveRootInstanceBuffer_ &&
        mangroveCanopyInstanceBuffer_ &&
        !mangroveRootInstances_.empty() &&
        !mangroveCanopyInstances_.empty();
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
        context_->VSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
        context_->PSSetConstantBuffers(0, 1, constantsBuffer_.GetAddressOf());
        context_->IASetVertexBuffers(0, 1, terrainVertexBuffer_.GetAddressOf(), &stride, &offset);
        context_->IASetIndexBuffer(terrainIndexBuffer_.Get(), DXGI_FORMAT_R32_UINT, 0);
        context_->DrawIndexed(static_cast<UINT>(terrainIndices_.size()), 0, 0);
    }
    if (renderMangroves) {
        DrawMangroves(true);
    }
    context_->IASetInputLayout(inputLayout_.Get());

    if (!boatVertices_.empty()) {
        ID3D11ShaderResourceView* nullSrvs[] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
        context_->VSSetShaderResources(0, 6, nullSrvs);
        context_->PSSetShaderResources(0, 6, nullSrvs);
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
        nullptr,
        nullptr,
        opaqueDepthSrv_.Get(),
        routeMapSrv_.Get(),
    };
    context_->PSSetShaderResources(0, 6, oceanSrvs);
    context_->VSSetSamplers(0, 1, wakeSampler_.GetAddressOf());
    context_->VSSetSamplers(2, 1, routeSampler_.GetAddressOf());
    context_->PSSetSamplers(0, 1, wakeSampler_.GetAddressOf());
    context_->PSSetSamplers(1, 1, oceanSampler_.GetAddressOf());
    context_->PSSetSamplers(2, 1, routeSampler_.GetAddressOf());
    context_->DrawIndexed(static_cast<UINT>(oceanIndices_.size()), 0, 0);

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

    ID3D11ShaderResourceView* clearOceanSrvs[] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
    context_->VSSetShaderResources(0, 6, clearOceanSrvs);
    context_->PSSetShaderResources(0, 6, clearOceanSrvs);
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

    swapChain_->Present(0, 0);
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
    const CustomOceanStats stats = ocean_.GetStats();
    const char* presetName =
        currentPreset_ == CustomOceanPreset::Calm
            ? "Calm"
            : currentPreset_ == CustomOceanPreset::Rough
                ? "Rough"
                : currentPreset_ == CustomOceanPreset::DeepOcean ? "DeepOcean" : "Miami";
    const char* cameraName =
        cameraMode_ == CameraMode::WakeInspect
            ? " WAKECAM"
            : cameraMode_ == CameraMode::SideInspect ? " SIDECAM" : "";
    const char* calibrationName = staticWaterlineCalibration_ ? " CAL" : "";
    const CustomOceanProfile& profile = ocean_.GetProfile();
    const float windSpeed = std::max(profile.windSpeed, 0.0f);
    const char* appearanceName =
        profile.appearance.appearance == CustomOceanAppearance::KeyWestSandFlats
            ? " KeyWest"
            : " OpenOcean";
    char title[768]{};
    std::snprintf(
        title,
        sizeof(title),
        "ColaCowboy2 Custom Ocean %s%s%s%s | %.0f FPS | %.1f kt / %.1f mph | %.1f m/s | pitch %.1f deg %.1f deg/s | wind %s %.0f m/s swell %.1f m air %.1f aero %.0f N | wet %.2f prop %.2f | foam %.2f flat %.2f disp %.2f | splats %u drop %u",
        presetName,
        appearanceName,
        calibrationName,
        cameraName,
        fps_,
        speed * 1.94384f,
        speed * 2.23694f,
        speed,
        pitchDegrees,
        pitchRateDegrees,
        WindModeName(),
        windSpeed,
        profile.swellHeight,
        hydro.airRelativeSpeed,
        Length(hydro.aerodynamicForce),
        hydro.submergedArea,
        hydro.propellerSubmersion,
        stats.maxWakeFoam,
        stats.maxWakeFlatten,
        stats.maxWakeDisplacement,
        stats.wakeSplatCount,
        stats.droppedWakeSplatCount);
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
    case WM_KEYUP: {
        const bool pressed = message == WM_KEYDOWN;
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
                        : cameraMode_ == CameraMode::WakeInspect ? CameraMode::Chase : CameraMode::SideInspect;
            }
            return 0;
        case 'R':
            if (pressed) {
                ResetBoat();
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
        case '7':
            if (pressed) {
                windMode_ = (windMode_ + 1) % 5;
                ApplyPreset(currentPreset_);
            }
            return 0;
        case VK_F5:
            if (pressed && ((lparam & (1u << 30)) == 0)) {
                staticWaterlineCalibration_ = !staticWaterlineCalibration_;
                ApplyPreset(currentPreset_);
                ResetBoat();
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
