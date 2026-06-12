#pragma once

#include "BoatPhysics/BoatHydroController.h"

#include <cstdint>

namespace BoatPhysics {

struct WaterVisualRgb {
    std::uint8_t r = 0;
    std::uint8_t g = 0;
    std::uint8_t b = 0;
};

constexpr WaterVisualRgb MakeWaterVisualRgb(std::uint8_t r, std::uint8_t g, std::uint8_t b) {
    return WaterVisualRgb{r, g, b};
}

WaterVisualRgb LerpWaterVisualColor(const WaterVisualRgb& a, const WaterVisualRgb& b, float t);
float WaterVisualLuminance(const WaterVisualRgb& color);

float WaterVisualHash01(float value);
float FoamBlendFromAeration(float aeration);
WaterVisualRgb ApplyWaterFoamTint(
    const WaterVisualRgb& baseColor,
    float aeration,
    float visibility = 1.0f);

Vec3 ChoppyWaterVisualPosition(
    const WaterSample& sample,
    const Vec3& worldOnHeightSurface,
    float strength = 1.0f,
    float maxOffsetMeters = 0.85f);
Vec3 DetailWaterNormal(const Vec3& baseNormal, const Vec3& world, float time);
Vec3 DetailWaterNormal(const Vec3& baseNormal, const Vec3& world, float time, const Vec3& windVelocity);
float WindStreakBlendForWaterSample(const WaterSample& sample, const Vec3& world, float time);
float CrestHighlightBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    float distanceMeters);
float TroughShadowBlendForWaterSample(const WaterSample& sample, const Vec3& detailedNormal);
float AnisotropicGlintBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    const Vec3& viewToCamera,
    const Vec3& world,
    float time);
float SunGlitterBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    const Vec3& viewToCamera,
    const Vec3& world,
    float distanceMeters,
    float time);
float HorizonReflectionBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    const Vec3& viewToCamera,
    float distanceMeters);
float KeyWestSandFlatDepthMeters(const Vec3& world);
float KeyWestSeagrassBlend(const Vec3& world);
float FoamBlendForWaterSample(const WaterSample& sample, const Vec3& detailedNormal);
float FoamTextureBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    const Vec3& world,
    float time);
WaterVisualRgb ShadeOpenWaterSample(
    const WaterSample& sample,
    const Vec3& world,
    const Vec3& viewToCamera,
    float distanceMeters,
    float time,
    float foamVisibility = 1.0f);
WaterVisualRgb ShadeKeyWestSandFlatsSample(
    const WaterSample& sample,
    const Vec3& world,
    const Vec3& viewToCamera,
    float distanceMeters,
    float time,
    float foamVisibility = 1.0f);

} // namespace BoatPhysics
