#include "BoatPhysics/OpenWaterWaveSurface.h"
#include "BoatPhysics/WaterVisualShading.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using namespace BoatPhysics;

namespace {

constexpr int kWidth = 384;
constexpr int kHeight = 216;

struct Camera {
    Vec3 position = Vec3::Zero();
    Vec3 forward = Vec3::Forward();
    Vec3 right = Vec3::Right();
    Vec3 up = Vec3::Up();
    float focalLength = 1.0f;
};

struct ProjectedPoint {
    float x = 0.0f;
    float y = 0.0f;
    float depth = 0.0f;
    bool visible = false;
};

WaterVisualRgb ShadeSky(int y) {
    const float t = static_cast<float>(y) / static_cast<float>(kHeight);
    return LerpWaterVisualColor(
        MakeWaterVisualRgb(102, 166, 204),
        MakeWaterVisualRgb(211, 231, 234),
        SmoothStep(0.0f, 0.80f, t));
}

void ConfigureWater(OpenWaterWaveSurface& water) {
    const WindSeaPreset sea =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Rough, Vec3(0.20f, 0.0f, 1.0f), 113);
    water.BuildWindSea(sea);
    water.SetTime(17.35f);
}

Camera MakeCamera() {
    Camera camera;
    camera.position = Vec3(0.0f, 8.2f, -23.0f);
    const Vec3 target = Vec3(0.0f, 0.0f, 66.0f);
    camera.forward = NormalizeOr(target - camera.position, Vec3::Forward());
    camera.right = NormalizeOr(Cross(Vec3::Up(), camera.forward), Vec3::Right());
    camera.up = NormalizeOr(Cross(camera.forward, camera.right), Vec3::Up());
    camera.focalLength = static_cast<float>(kHeight) * 0.92f;
    return camera;
}

ProjectedPoint ProjectPoint(const Camera& camera, const Vec3& world) {
    const Vec3 rel = world - camera.position;
    const float depth = Dot(rel, camera.forward);
    if (depth <= 0.25f) {
        return ProjectedPoint{};
    }

    const float viewX = Dot(rel, camera.right);
    const float viewY = Dot(rel, camera.up);
    return ProjectedPoint{
        static_cast<float>(kWidth) * 0.5f + viewX / depth * camera.focalLength,
        static_cast<float>(kHeight) * 0.52f - viewY / depth * camera.focalLength,
        depth,
        true};
}

float WaterGridDistance(float t) {
    return 3.0f + (620.0f - 3.0f) * std::pow(Saturate(t), 1.72f);
}

float WaterGridHalfWidth(const Camera& camera, float distance) {
    const float screenHalfRatio =
        static_cast<float>(kWidth) * 0.58f / std::max(camera.focalLength, 1.0f);
    return std::max(18.0f, distance * screenHalfRatio + 16.0f);
}

void WriteBmp(const std::filesystem::path& path, const std::vector<WaterVisualRgb>& pixels) {
    std::ofstream out(path, std::ios::binary);
    const std::uint32_t rowStride = static_cast<std::uint32_t>((kWidth * 3 + 3) & ~3);
    const std::uint32_t pixelBytes = rowStride * static_cast<std::uint32_t>(kHeight);
    const std::uint32_t fileSize = 14u + 40u + pixelBytes;

    auto writeU16 = [&](std::uint16_t value) {
        const char bytes[2] = {
            static_cast<char>(value & 0xFFu),
            static_cast<char>((value >> 8u) & 0xFFu)};
        out.write(bytes, sizeof(bytes));
    };
    auto writeU32 = [&](std::uint32_t value) {
        const char bytes[4] = {
            static_cast<char>(value & 0xFFu),
            static_cast<char>((value >> 8u) & 0xFFu),
            static_cast<char>((value >> 16u) & 0xFFu),
            static_cast<char>((value >> 24u) & 0xFFu)};
        out.write(bytes, sizeof(bytes));
    };
    auto writeI32 = [&](std::int32_t value) {
        writeU32(static_cast<std::uint32_t>(value));
    };

    out.put('B');
    out.put('M');
    writeU32(fileSize);
    writeU16(0);
    writeU16(0);
    writeU32(14u + 40u);

    writeU32(40u);
    writeI32(kWidth);
    writeI32(-kHeight);
    writeU16(1);
    writeU16(24);
    writeU32(0);
    writeU32(pixelBytes);
    writeI32(2835);
    writeI32(2835);
    writeU32(0);
    writeU32(0);

    std::vector<char> padding(static_cast<std::size_t>(rowStride - kWidth * 3), 0);
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            const WaterVisualRgb& color = pixels[static_cast<std::size_t>(y * kWidth + x)];
            const char bytes[3] = {
                static_cast<char>(color.b),
                static_cast<char>(color.g),
                static_cast<char>(color.r)};
            out.write(bytes, sizeof(bytes));
        }
        if (!padding.empty()) {
            out.write(padding.data(), static_cast<std::streamsize>(padding.size()));
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    const std::filesystem::path outputPath = argc > 1
        ? std::filesystem::path(argv[1])
        : std::filesystem::path("water_visual_probe.bmp");

    OpenWaterWaveSurface water;
    ConfigureWater(water);
    const Camera camera = MakeCamera();

    std::vector<WaterVisualRgb> pixels(static_cast<std::size_t>(kWidth * kHeight));
    int waterPixels = 0;
    int foamPixels = 0;
    int foamTexturePixels = 0;
    int glintPixels = 0;
    int windStreakPixels = 0;
    int crestHighlightPixels = 0;
    int troughShadowPixels = 0;
    int anisotropicGlintPixels = 0;
    int sunGlitterPixels = 0;
    int horizonReflectionPixels = 0;
    int keyWestShallowPixels = 0;
    int keyWestChannelPixels = 0;
    int keyWestSeagrassPixels = 0;
    float minLum = 1.0e9f;
    float maxLum = -1.0e9f;
    double sumLum = 0.0;
    double sumLumSq = 0.0;
    double sumFoamTexture = 0.0;
    double sumWindStreak = 0.0;
    double sumCrestHighlight = 0.0;
    double sumTroughShadow = 0.0;
    double sumAnisotropicGlint = 0.0;
    double sumSunGlitter = 0.0;
    double sumHorizonReflection = 0.0;
    double sumKeyWestDepth = 0.0;
    double sumKeyWestSeagrass = 0.0;
    double sumProjectedWaveOffset = 0.0;
    double sumProjectedChopOffset = 0.0;
    float minProjectedWaveOffset = 1.0e9f;
    float maxProjectedWaveOffset = -1.0e9f;
    float maxProjectedChopOffset = 0.0f;
    int projectedWaveSamples = 0;
    int projectedChopSamples = 0;
    int projectedChopActiveSamples = 0;

    const float centerX = static_cast<float>(kWidth) * 0.5f;
    const float centerY = static_cast<float>(kHeight) * 0.52f;

    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            const Vec3 ray = NormalizeOr(
                camera.forward +
                    camera.right * ((static_cast<float>(x) - centerX) / camera.focalLength) +
                    camera.up * ((centerY - static_cast<float>(y)) / camera.focalLength),
                camera.forward);

            WaterVisualRgb color = ShadeSky(y);
            if (ray.y < -0.015f) {
                const float distance = (0.0f - camera.position.y) / ray.y;
                if (distance > 0.0f && distance < 650.0f) {
                    Vec3 world = camera.position + ray * distance;
                    const WaterSample sample = water.Sample(world);
                    world.y = sample.height;
                    world = ChoppyWaterVisualPosition(sample, world, 0.72f, 0.58f);
                    const Vec3 normal =
                        DetailWaterNormal(NormalizeOr(sample.normal, Vec3::Up()), world, 17.35f, sample.windVelocity);
                    const float foam = FoamBlendForWaterSample(sample, normal);
                    const float foamTexture = FoamTextureBlendForWaterSample(sample, normal, world, 17.35f);
                    const float windStreak = WindStreakBlendForWaterSample(sample, world, 17.35f);
                    const float crestHighlight = CrestHighlightBlendForWaterSample(sample, normal, distance);
                    const float troughShadow = TroughShadowBlendForWaterSample(sample, normal);
                    const float anisotropicGlint =
                        AnisotropicGlintBlendForWaterSample(sample, normal, -ray, world, 17.35f);
                    const float sunGlitter =
                        SunGlitterBlendForWaterSample(sample, normal, -ray, world, distance, 17.35f);
                    const float horizonReflection =
                        HorizonReflectionBlendForWaterSample(sample, normal, -ray, distance);
                    const float keyWestDepth = KeyWestSandFlatDepthMeters(world);
                    const float keyWestSeagrass = KeyWestSeagrassBlend(world);
                    color = ShadeKeyWestSandFlatsSample(sample, world, -ray, distance, 17.35f);

                    ++waterPixels;
                    sumFoamTexture += foamTexture;
                    sumWindStreak += windStreak;
                    sumCrestHighlight += crestHighlight;
                    sumTroughShadow += troughShadow;
                    sumAnisotropicGlint += anisotropicGlint;
                    sumSunGlitter += sunGlitter;
                    sumHorizonReflection += horizonReflection;
                    sumKeyWestDepth += keyWestDepth;
                    sumKeyWestSeagrass += keyWestSeagrass;
                    if (foam > 0.30f) {
                        ++foamPixels;
                    }
                    if (foamTexture > 0.30f) {
                        ++foamTexturePixels;
                    }
                    if (WaterVisualLuminance(color) > 188.0f) {
                        ++glintPixels;
                    }
                    if (windStreak > 0.25f) {
                        ++windStreakPixels;
                    }
                    if (crestHighlight > 0.25f) {
                        ++crestHighlightPixels;
                    }
                    if (troughShadow > 0.22f) {
                        ++troughShadowPixels;
                    }
                    if (anisotropicGlint > 0.006f) {
                        ++anisotropicGlintPixels;
                    }
                    if (sunGlitter > 0.006f) {
                        ++sunGlitterPixels;
                    }
                    if (horizonReflection > 0.10f) {
                        ++horizonReflectionPixels;
                    }
                    if (keyWestDepth < 2.2f) {
                        ++keyWestShallowPixels;
                    }
                    if (keyWestDepth > 4.4f) {
                        ++keyWestChannelPixels;
                    }
                    if (keyWestSeagrass > 0.35f) {
                        ++keyWestSeagrassPixels;
                    }
                }
            }

            pixels[static_cast<std::size_t>(y * kWidth + x)] = color;
            const float lum = WaterVisualLuminance(color);
            minLum = std::min(minLum, lum);
            maxLum = std::max(maxLum, lum);
            sumLum += lum;
            sumLumSq += static_cast<double>(lum) * static_cast<double>(lum);
        }
    }

    const Vec3 viewForward =
        NormalizeOr(ProjectOnPlane(camera.forward, Vec3::Up()), Vec3::Forward());
    const Vec3 viewRight =
        NormalizeOr(ProjectOnPlane(camera.right, Vec3::Up()), Cross(Vec3::Up(), viewForward));
    const Vec3 origin(camera.position.x, 0.0f, camera.position.z);
    constexpr int kGridRows = 36;
    constexpr int kGridCols = 48;
    for (int row = 0; row <= kGridRows; ++row) {
        const float rowT = static_cast<float>(row) / static_cast<float>(kGridRows);
        const float distance = WaterGridDistance(rowT);
        const float halfWidth = WaterGridHalfWidth(camera, distance);
        for (int col = 0; col <= kGridCols; ++col) {
            const float u = static_cast<float>(col) / static_cast<float>(kGridCols);
            Vec3 flatPoint =
                origin +
                viewForward * distance +
                viewRight * ((u * 2.0f - 1.0f) * halfWidth);
            const WaterSample sample = water.Sample(flatPoint);
            Vec3 wavePoint = flatPoint;
            wavePoint.y = sample.height;
            const Vec3 choppyPoint = ChoppyWaterVisualPosition(sample, wavePoint, 0.72f, 0.58f);
            const ProjectedPoint flatProjected = ProjectPoint(camera, flatPoint);
            const ProjectedPoint waveProjected = ProjectPoint(camera, wavePoint);
            const ProjectedPoint choppyProjected = ProjectPoint(camera, choppyPoint);
            if (!flatProjected.visible || !waveProjected.visible ||
                waveProjected.x < -32.0f ||
                waveProjected.x > static_cast<float>(kWidth + 32) ||
                waveProjected.y < -32.0f ||
                waveProjected.y > static_cast<float>(kHeight + 32)) {
                continue;
            }

            const float offset = flatProjected.y - waveProjected.y;
            minProjectedWaveOffset = std::min(minProjectedWaveOffset, offset);
            maxProjectedWaveOffset = std::max(maxProjectedWaveOffset, offset);
            sumProjectedWaveOffset += std::abs(offset);
            ++projectedWaveSamples;

            if (choppyProjected.visible &&
                choppyProjected.x >= -32.0f &&
                choppyProjected.x <= static_cast<float>(kWidth + 32) &&
                choppyProjected.y >= -32.0f &&
                choppyProjected.y <= static_cast<float>(kHeight + 32)) {
                const float dx = choppyProjected.x - waveProjected.x;
                const float dy = choppyProjected.y - waveProjected.y;
                const float chopOffset = std::sqrt(dx * dx + dy * dy);
                maxProjectedChopOffset = std::max(maxProjectedChopOffset, chopOffset);
                sumProjectedChopOffset += chopOffset;
                ++projectedChopSamples;
                if (chopOffset > 0.10f) {
                    ++projectedChopActiveSamples;
                }
            }
        }
    }

    const double pixelCount = static_cast<double>(pixels.size());
    const double meanLum = sumLum / pixelCount;
    const double variance = std::max(0.0, sumLumSq / pixelCount - meanLum * meanLum);
    const double stddevLum = std::sqrt(variance);
    const float projectedWaveOffsetSpan =
        projectedWaveSamples > 0 ? maxProjectedWaveOffset - minProjectedWaveOffset : 0.0f;
    const double meanProjectedWaveOffset =
        projectedWaveSamples > 0 ? sumProjectedWaveOffset / projectedWaveSamples : 0.0;
    const double meanProjectedChopOffset =
        projectedChopSamples > 0 ? sumProjectedChopOffset / projectedChopSamples : 0.0;

    std::filesystem::create_directories(outputPath.parent_path().empty() ? "." : outputPath.parent_path());
    WriteBmp(outputPath, pixels);

    std::cout << "output," << outputPath.string() << '\n';
    std::cout << "water_pixels," << waterPixels << '\n';
    std::cout << "foam_pixels," << foamPixels << '\n';
    std::cout << "foam_texture_pixels," << foamTexturePixels << '\n';
    std::cout << "foam_texture_mean," << (waterPixels > 0 ? sumFoamTexture / waterPixels : 0.0) << '\n';
    std::cout << "glint_pixels," << glintPixels << '\n';
    std::cout << "wind_streak_pixels," << windStreakPixels << '\n';
    std::cout << "wind_streak_mean," << (waterPixels > 0 ? sumWindStreak / waterPixels : 0.0) << '\n';
    std::cout << "crest_highlight_pixels," << crestHighlightPixels << '\n';
    std::cout << "crest_highlight_mean," << (waterPixels > 0 ? sumCrestHighlight / waterPixels : 0.0) << '\n';
    std::cout << "trough_shadow_pixels," << troughShadowPixels << '\n';
    std::cout << "trough_shadow_mean," << (waterPixels > 0 ? sumTroughShadow / waterPixels : 0.0) << '\n';
    std::cout << "anisotropic_glint_pixels," << anisotropicGlintPixels << '\n';
    std::cout << "anisotropic_glint_mean," << (waterPixels > 0 ? sumAnisotropicGlint / waterPixels : 0.0) << '\n';
    std::cout << "sun_glitter_pixels," << sunGlitterPixels << '\n';
    std::cout << "sun_glitter_mean," << (waterPixels > 0 ? sumSunGlitter / waterPixels : 0.0) << '\n';
    std::cout << "horizon_reflection_pixels," << horizonReflectionPixels << '\n';
    std::cout << "horizon_reflection_mean," << (waterPixels > 0 ? sumHorizonReflection / waterPixels : 0.0) << '\n';
    std::cout << "key_west_shallow_pixels," << keyWestShallowPixels << '\n';
    std::cout << "key_west_channel_pixels," << keyWestChannelPixels << '\n';
    std::cout << "key_west_seagrass_pixels," << keyWestSeagrassPixels << '\n';
    std::cout << "key_west_depth_mean," << (waterPixels > 0 ? sumKeyWestDepth / waterPixels : 0.0) << '\n';
    std::cout << "key_west_seagrass_mean," << (waterPixels > 0 ? sumKeyWestSeagrass / waterPixels : 0.0) << '\n';
    std::cout << "projected_wave_samples," << projectedWaveSamples << '\n';
    std::cout << "projected_wave_height_span_px," << projectedWaveOffsetSpan << '\n';
    std::cout << "projected_wave_height_mean_abs_px," << meanProjectedWaveOffset << '\n';
    std::cout << "projected_chop_samples," << projectedChopSamples << '\n';
    std::cout << "projected_chop_active_samples," << projectedChopActiveSamples << '\n';
    std::cout << "projected_chop_max_px," << maxProjectedChopOffset << '\n';
    std::cout << "projected_chop_mean_px," << meanProjectedChopOffset << '\n';
    std::cout << "luminance_min," << minLum << '\n';
    std::cout << "luminance_max," << maxLum << '\n';
    std::cout << "luminance_stddev," << stddevLum << '\n';

    const bool pass =
        waterPixels > kWidth * kHeight / 3 &&
        foamPixels > 80 &&
        foamTexturePixels > 40 &&
        (waterPixels > 0 ? sumFoamTexture / waterPixels : 0.0) > 0.004 &&
        glintPixels > 4 &&
        windStreakPixels > 800 &&
        crestHighlightPixels > 1200 &&
        troughShadowPixels > 800 &&
        anisotropicGlintPixels > 20 &&
        sunGlitterPixels > 450 &&
        horizonReflectionPixels > 2000 &&
        keyWestShallowPixels > 1000 &&
        keyWestChannelPixels > 1000 &&
        keyWestSeagrassPixels > 200 &&
        (waterPixels > 0 ? sumWindStreak / waterPixels : 0.0) > 0.02 &&
        (waterPixels > 0 ? sumCrestHighlight / waterPixels : 0.0) > 0.03 &&
        (waterPixels > 0 ? sumTroughShadow / waterPixels : 0.0) > 0.02 &&
        (waterPixels > 0 ? sumAnisotropicGlint / waterPixels : 0.0) > 0.0002 &&
        (waterPixels > 0 ? sumSunGlitter / waterPixels : 0.0) > 0.004 &&
        (waterPixels > 0 ? sumHorizonReflection / waterPixels : 0.0) > 0.025 &&
        (waterPixels > 0 ? sumKeyWestDepth / waterPixels : 0.0) > 2.0 &&
        (waterPixels > 0 ? sumKeyWestDepth / waterPixels : 0.0) < 5.0 &&
        (waterPixels > 0 ? sumKeyWestSeagrass / waterPixels : 0.0) > 0.01 &&
        projectedWaveSamples > 500 &&
        projectedWaveOffsetSpan > 7.0f &&
        meanProjectedWaveOffset > 0.35 &&
        projectedChopSamples > 500 &&
        projectedChopActiveSamples > 20 &&
        maxProjectedChopOffset > 0.30f &&
        meanProjectedChopOffset > 0.008 &&
        (maxLum - minLum) > 120.0f &&
        stddevLum > 24.0;
    if (!pass) {
        std::cerr << "Water visual probe failed thresholds\n";
        return 1;
    }

    return 0;
}
