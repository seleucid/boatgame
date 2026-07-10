#include "BoatPhysics/WaterVisualShading.h"

#include <algorithm>
#include <cmath>

namespace BoatPhysics {
namespace {

Vec3 HorizontalDirectionOrForward(const Vec3& direction) {
    return NormalizeOr(ProjectOnPlane(direction, Vec3::Up()), Vec3::Forward());
}

float WindSpeedBlend(const Vec3& windVelocity) {
    return SmoothStep(2.5f, 13.0f, Length(ProjectOnPlane(windVelocity, Vec3::Up())));
}

Vec3 ClampVisualMagnitude(const Vec3& value, float maxMagnitude) {
    if (maxMagnitude <= 0.0f) {
        return Vec3::Zero();
    }

    const float lenSq = LengthSquared(value);
    if (lenSq <= maxMagnitude * maxMagnitude) {
        return value;
    }

    return value * (maxMagnitude / std::sqrt(lenSq));
}

float ValueNoise2D(float x, float z) {
    const float ix = std::floor(x);
    const float iz = std::floor(z);
    const float fx = x - ix;
    const float fz = z - iz;
    const float sx = fx * fx * (3.0f - 2.0f * fx);
    const float sz = fz * fz * (3.0f - 2.0f * fz);
    const float a = WaterVisualHash01(ix * 127.1f + iz * 311.7f);
    const float b = WaterVisualHash01((ix + 1.0f) * 127.1f + iz * 311.7f);
    const float c = WaterVisualHash01(ix * 127.1f + (iz + 1.0f) * 311.7f);
    const float d = WaterVisualHash01((ix + 1.0f) * 127.1f + (iz + 1.0f) * 311.7f);
    const float ab = a + (b - a) * sx;
    const float cd = c + (d - c) * sx;
    return ab + (cd - ab) * sz;
}

float KeyWestSandbarBlend(const Vec3& world) {
    const float broad = ValueNoise2D(world.x / 115.0f + 2.1f, world.z / 115.0f - 4.7f);
    const float contourNoise = ValueNoise2D(world.x / 180.0f - 8.3f, world.z / 180.0f + 6.2f);
    const float bands =
        0.5f + 0.5f * std::sin(
            world.x * 0.026f +
            world.z * 0.014f +
            contourNoise * 3.60f);
    const float secondary = ValueNoise2D(world.x / 38.0f + 9.0f, world.z / 38.0f - 1.5f);
    return SmoothStep(0.44f, 0.88f, broad * 0.42f + bands * 0.42f + secondary * 0.16f);
}

} // namespace

WaterVisualRgb LerpWaterVisualColor(const WaterVisualRgb& a, const WaterVisualRgb& b, float t) {
    t = Saturate(t);
    return WaterVisualRgb{
        static_cast<std::uint8_t>(static_cast<int>(a.r) + static_cast<int>((static_cast<int>(b.r) - a.r) * t)),
        static_cast<std::uint8_t>(static_cast<int>(a.g) + static_cast<int>((static_cast<int>(b.g) - a.g) * t)),
        static_cast<std::uint8_t>(static_cast<int>(a.b) + static_cast<int>((static_cast<int>(b.b) - a.b) * t))};
}

float WaterVisualLuminance(const WaterVisualRgb& color) {
    return 0.2126f * static_cast<float>(color.r) +
           0.7152f * static_cast<float>(color.g) +
           0.0722f * static_cast<float>(color.b);
}

float WaterVisualHash01(float value) {
    const float s = std::sin(value * 12.9898f) * 43758.5453f;
    return s - std::floor(s);
}

float FoamBlendFromAeration(float aeration) {
    return SmoothStep(0.025f, 0.45f, Saturate(aeration));
}

WaterVisualRgb ApplyWaterFoamTint(const WaterVisualRgb& baseColor, float aeration, float visibility) {
    const float foamBlend = FoamBlendFromAeration(aeration) * Saturate(visibility);
    return LerpWaterVisualColor(baseColor, MakeWaterVisualRgb(223, 248, 248), foamBlend);
}

Vec3 ChoppyWaterVisualPosition(
    const WaterSample& sample,
    const Vec3& worldOnHeightSurface,
    float strength,
    float maxOffsetMeters) {
    const Vec3 normal = NormalizeOr(sample.normal, Vec3::Up());
    const float invNormalY = 1.0f / std::max(normal.y, 0.20f);
    const Vec3 gradient(-normal.x * invNormalY, 0.0f, -normal.z * invNormalY);
    const float slope = Length(gradient);
    if (slope <= 0.001f || strength <= 0.0f || maxOffsetMeters <= 0.0f) {
        return worldOnHeightSurface;
    }

    const float crestSupport =
        Saturate(
            SmoothStep(0.04f, 0.52f, std::max(sample.height, 0.0f)) * 0.70f +
            SmoothStep(0.06f, 0.34f, slope) * 0.38f +
            sample.aeration * 0.42f);
    const float offsetMagnitude =
        Saturate(strength) *
        maxOffsetMeters *
        SmoothStep(0.025f, 0.36f, slope) *
        (0.18f + crestSupport * 0.82f);
    const Vec3 horizontalOffset =
        ClampVisualMagnitude(NormalizeOr(gradient, Vec3::Forward()) * offsetMagnitude, maxOffsetMeters);
    return worldOnHeightSurface + horizontalOffset;
}

Vec3 DetailWaterNormal(const Vec3& baseNormal, const Vec3& world, float time) {
    return DetailWaterNormal(baseNormal, world, time, Vec3::Zero());
}

float WindStreakBlendForWaterSample(const WaterSample& sample, const Vec3& world, float time) {
    const Vec3 wind = ProjectOnPlane(sample.windVelocity, Vec3::Up());
    const float windBlend = WindSpeedBlend(wind);
    if (windBlend <= 0.0f) {
        return 0.0f;
    }

    const Vec3 direction = HorizontalDirectionOrForward(wind);
    const Vec3 crossWind = NormalizeOr(Cross(Vec3::Up(), direction), Vec3::Right());
    const float along = Dot(world, direction);
    const float across = Dot(world, crossWind);
    const float movingGust =
        WaterVisualHash01(std::floor(along * 0.045f) * 19.37f +
                          std::floor(across * 0.16f) * 7.11f +
                          std::floor(time * 0.55f) * 13.29f);
    const float longRows =
        0.5f + 0.5f * std::sin(
            across * 0.42f +
            std::sin(along * 0.055f + time * 0.34f) * 1.35f -
            time * 0.22f);
    const float fineRows =
        0.5f + 0.5f * std::sin(across * 1.18f + along * 0.075f - time * 0.72f);
    const float streakRows =
        SmoothStep(0.56f, 0.96f, longRows * 0.72f + fineRows * 0.20f + movingGust * 0.16f);
    const float crestSupport =
        Saturate(0.35f + sample.aeration * 0.85f + SmoothStep(0.05f, 0.40f, std::max(sample.height, 0.0f)) * 0.30f);
    return Saturate(streakRows * windBlend * crestSupport);
}

float CrestHighlightBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    float distanceMeters) {
    const float slope = Saturate(1.0f - detailedNormal.y);
    const float heightCrest = SmoothStep(0.06f, 0.44f, std::max(sample.height, 0.0f));
    const float slopeCrest = SmoothStep(0.035f, 0.22f, slope);
    const float distanceFade = 1.0f - SmoothStep(260.0f, 620.0f, distanceMeters);
    return Saturate((heightCrest * 0.70f + slopeCrest * 0.34f + sample.aeration * 0.70f) * distanceFade);
}

float TroughShadowBlendForWaterSample(const WaterSample& sample, const Vec3& detailedNormal) {
    const float slope = Saturate(1.0f - detailedNormal.y);
    const float troughDepth = SmoothStep(0.05f, 0.58f, std::max(-sample.height, 0.0f));
    const float steepFace = SmoothStep(0.035f, 0.20f, slope);
    return Saturate(troughDepth * (0.54f + steepFace * 0.46f) * (1.0f - sample.aeration * 0.45f));
}

Vec3 DetailWaterNormal(const Vec3& baseNormal, const Vec3& world, float time, const Vec3& windVelocity) {
    const float shortRipple = std::sin(world.x * 2.70f + world.z * 0.90f + time * 2.40f);
    const float crossRipple = std::sin(world.x * -1.10f + world.z * 3.10f - time * 3.00f);
    const float capillary = std::sin((world.x - world.z) * 6.20f + time * 5.10f);
    const Vec3 wind = ProjectOnPlane(windVelocity, Vec3::Up());
    const Vec3 direction = HorizontalDirectionOrForward(wind);
    const Vec3 crossWind = NormalizeOr(Cross(Vec3::Up(), direction), Vec3::Right());
    const float along = Dot(world, direction);
    const float across = Dot(world, crossWind);
    const float windBlend = WindSpeedBlend(wind);
    const float windRows = std::sin(
        across * 1.45f +
        std::sin(along * 0.08f + time * 0.40f) * 0.85f -
        time * 0.85f);
    const Vec3 windRipple =
        crossWind * (windRows * 0.030f * windBlend) +
        direction * (std::sin(along * 0.72f - time * 1.20f) * 0.010f * windBlend);
    return NormalizeOr(
        baseNormal +
            Vec3(shortRipple * 0.040f + capillary * 0.014f, 0.0f, crossRipple * 0.036f) +
            windRipple,
        baseNormal);
}

float AnisotropicGlintBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    const Vec3& viewToCamera,
    const Vec3& world,
    float time) {
    const Vec3 wind = ProjectOnPlane(sample.windVelocity, Vec3::Up());
    const float windBlend = WindSpeedBlend(wind);
    if (windBlend <= 0.0f) {
        return 0.0f;
    }

    const Vec3 normal = NormalizeOr(detailedNormal, Vec3::Up());
    const Vec3 view = NormalizeOr(viewToCamera, Vec3::Up());
    const Vec3 sun = NormalizeOr(Vec3(-0.28f, 0.82f, -0.50f), Vec3::Up());
    const Vec3 halfVector = NormalizeOr(sun + view, sun);
    const Vec3 windDirection = HorizontalDirectionOrForward(wind);
    const Vec3 crossWind = NormalizeOr(Cross(Vec3::Up(), windDirection), Vec3::Right());
    const Vec3 halfTangent = NormalizeOr(ProjectOnPlane(halfVector, normal), crossWind);

    const float slope = Saturate(1.0f - normal.y);
    const float fresnel = std::pow(1.0f - Saturate(Dot(normal, view)), 5.0f);
    const float broadSpecular = std::pow(Saturate(Dot(normal, halfVector)), 20.0f);
    const float elongation =
        0.30f + 0.70f * SmoothStep(0.30f, 0.96f, std::abs(Dot(halfTangent, crossWind)));
    const float streakSupport = WindStreakBlendForWaterSample(sample, world, time);
    const float brokenRows =
        WaterVisualHash01(
            std::floor(Dot(world, windDirection) * 0.32f) * 23.11f +
            std::floor(Dot(world, crossWind) * 0.55f) * 5.73f +
            std::floor(time * 9.0f) * 0.61f);
    const float rowMask = SmoothStep(0.22f, 0.82f, streakSupport * 0.72f + brokenRows * 0.22f + slope * 0.26f);
    const float grazingSheen = SmoothStep(0.035f, 0.34f, fresnel + slope * 0.72f) * 0.18f;
    return Saturate(
        (broadSpecular * 1.05f + grazingSheen) *
        windBlend *
        elongation *
        rowMask *
        (0.60f + fresnel * 1.00f));
}

float SunGlitterBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    const Vec3& viewToCamera,
    const Vec3& world,
    float distanceMeters,
    float time) {
    const Vec3 normal = NormalizeOr(detailedNormal, Vec3::Up());
    const Vec3 view = NormalizeOr(viewToCamera, Vec3::Up());
    const Vec3 sun = NormalizeOr(Vec3(-0.28f, 0.82f, -0.50f), Vec3::Up());
    const Vec3 halfVector = NormalizeOr(sun + view, sun);
    const Vec3 wind = ProjectOnPlane(sample.windVelocity, Vec3::Up());
    const float windBlend = WindSpeedBlend(wind);
    const Vec3 windDirection = HorizontalDirectionOrForward(wind);
    const Vec3 crossWind = NormalizeOr(Cross(Vec3::Up(), windDirection), Vec3::Right());

    const float slope = Saturate(1.0f - normal.y);
    const float fresnel = std::pow(1.0f - Saturate(Dot(normal, view)), 4.0f);
    const float broadSpecular = std::pow(Saturate(Dot(normal, halfVector)), 10.0f);
    const float tightSpecular = std::pow(Saturate(Dot(normal, halfVector)), 46.0f);
    const float distanceWindow =
        SmoothStep(35.0f, 120.0f, distanceMeters) *
        (1.0f - SmoothStep(620.0f, 940.0f, distanceMeters));

    const float along = Dot(world, windDirection);
    const float across = Dot(world, crossWind);
    const float lowFrequency =
        0.5f + 0.5f * std::sin(
            across * 0.16f +
            std::sin(along * 0.030f + time * 0.19f) * 1.10f -
            time * 0.08f);
    const float highFrequency =
        0.5f + 0.5f * std::sin(across * 1.35f + along * 0.18f - time * 0.92f);
    const float sparkleBreakup =
        WaterVisualHash01(
            std::floor(along * 0.55f) * 17.29f +
            std::floor(across * 0.82f) * 6.73f +
            std::floor(time * 14.0f) * 0.43f);
    const float gustRoughness =
        SmoothStep(
            0.28f,
            0.94f,
            lowFrequency * 0.36f +
                highFrequency * (0.26f + windBlend * 0.12f) +
                sparkleBreakup * 0.26f +
                slope * 0.24f);

    return Saturate(
        (broadSpecular * 0.42f + tightSpecular * 1.15f + fresnel * 0.10f) *
        distanceWindow *
        gustRoughness *
        (0.46f + windBlend * 0.74f) *
        (0.70f + SmoothStep(0.02f, 0.20f, slope) * 0.36f));
}

float HorizonReflectionBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    const Vec3& viewToCamera,
    float distanceMeters) {
    const Vec3 normal = NormalizeOr(detailedNormal, Vec3::Up());
    const Vec3 view = NormalizeOr(viewToCamera, Vec3::Up());
    const float grazing = std::pow(1.0f - Saturate(Dot(normal, view)), 2.0f);
    const float distanceBlend = SmoothStep(90.0f, 520.0f, distanceMeters);
    const float crestRelief = 1.0f - Saturate(sample.aeration * 0.38f + std::max(sample.height, 0.0f) * 0.08f);
    return Saturate(distanceBlend * (0.24f + grazing * 0.96f) * crestRelief);
}

float KeyWestSandFlatDepthMeters(const Vec3& world) {
    const float sandbar = KeyWestSandbarBlend(world);
    const float channelNoise = ValueNoise2D(world.x / 72.0f - 5.0f, world.z / 72.0f + 11.0f);
    const float channelCut =
        SmoothStep(
            0.58f,
            0.94f,
            (1.0f - sandbar) * 0.72f + channelNoise * 0.28f);
    return Clamp(5.5f - sandbar * 4.3f + channelCut * 0.70f, 1.2f, 5.8f);
}

float KeyWestSeagrassBlend(const Vec3& world) {
    const float depth = KeyWestSandFlatDepthMeters(world);
    const float depthSupport =
        SmoothStep(1.55f, 2.45f, depth) *
        (1.0f - SmoothStep(4.85f, 5.75f, depth));
    const float broad = ValueNoise2D(world.x / 44.0f + 13.0f, world.z / 44.0f - 7.0f);
    const float broken = ValueNoise2D(world.x / 15.5f - 3.0f, world.z / 15.5f + 21.0f);
    const float strands =
        0.5f + 0.5f * std::sin(
            world.x * 0.17f -
            world.z * 0.055f +
            ValueNoise2D(world.x / 31.0f, world.z / 31.0f) * 2.8f);
    const float patch = broad * 0.58f + broken * 0.26f + strands * 0.16f;
    return Saturate(SmoothStep(0.58f, 0.78f, patch) * depthSupport);
}

float FoamBlendForWaterSample(const WaterSample& sample, const Vec3& detailedNormal) {
    const float slope = Saturate(1.0f - detailedNormal.y);
    const float heightFoam = SmoothStep(0.12f, 0.48f, std::max(sample.height, 0.0f));
    const float slopeFoam = SmoothStep(0.13f, 0.36f, slope);
    return Saturate(sample.aeration * 1.20f + heightFoam * 0.38f + slopeFoam * 0.44f);
}

float FoamTextureBlendForWaterSample(
    const WaterSample& sample,
    const Vec3& detailedNormal,
    const Vec3& world,
    float time) {
    const float baseFoam = FoamBlendForWaterSample(sample, detailedNormal);
    if (baseFoam <= 0.001f) {
        return 0.0f;
    }

    const Vec3 wind = ProjectOnPlane(sample.windVelocity, Vec3::Up());
    const float windSpeed = Length(wind);
    const float windBlend = WindSpeedBlend(wind);
    const Vec3 direction = windSpeed > 0.10f
        ? HorizontalDirectionOrForward(wind)
        : Vec3::Forward();
    const Vec3 crossWind = NormalizeOr(Cross(Vec3::Up(), direction), Vec3::Right());
    const float along = Dot(world, direction);
    const float across = Dot(world, crossWind);
    const float drift = time * (0.18f + windSpeed * 0.052f);

    const float longCells =
        0.5f + 0.5f * std::sin(
            across * (0.42f + windBlend * 0.18f) +
            std::sin((along + drift) * 0.075f + time * 0.23f) * 1.45f -
            time * 0.18f);
    const float streakCells =
        0.5f + 0.5f * std::sin(
            across * (1.72f + windBlend * 0.62f) +
            (along + drift) * 0.18f -
            time * 1.06f);
    const float cellular =
        WaterVisualHash01(
            std::floor((along + drift) * 0.42f) * 31.71f +
            std::floor(across * 0.86f) * 13.37f +
            std::floor(time * 2.5f) * 0.61f);
    const float bubbleFine =
        WaterVisualHash01(world.x * 5.73f + world.z * 7.19f + std::floor(time * 11.0f) * 0.83f);
    const float bubbleCoarse =
        WaterVisualHash01(
            std::floor(world.x * 1.35f) * 17.13f +
            std::floor(world.z * 1.81f) * 9.71f +
            std::floor(time * 4.0f) * 0.47f);

    const float densityNoise =
        SmoothStep(
            0.38f,
            0.88f,
            longCells * 0.38f +
                streakCells * (0.28f + windBlend * 0.10f) +
                cellular * 0.22f +
                bubbleFine * 0.14f);
    const float bubbleMask =
        SmoothStep(0.63f, 0.96f, bubbleFine * 0.62f + bubbleCoarse * 0.38f);
    const float foldedCrest =
        Saturate(SmoothStep(0.12f, 0.36f, 1.0f - detailedNormal.y) + sample.aeration * 0.55f);

    return Saturate(
        baseFoam *
        (0.24f + densityNoise * 0.72f + bubbleMask * 0.20f) *
        (0.82f + foldedCrest * 0.28f));
}

WaterVisualRgb ShadeOpenWaterSample(
    const WaterSample& sample,
    const Vec3& world,
    const Vec3& viewToCamera,
    float distanceMeters,
    float time,
    float foamVisibility) {
    const Vec3 normal = DetailWaterNormal(NormalizeOr(sample.normal, Vec3::Up()), world, time, sample.windVelocity);
    const Vec3 view = NormalizeOr(viewToCamera, Vec3::Up());
    const Vec3 sun = NormalizeOr(Vec3(-0.28f, 0.82f, -0.50f), Vec3::Up());
    const Vec3 halfVector = NormalizeOr(sun + view, sun);

    const float sunDiffuse = Saturate(Dot(normal, sun) * 0.56f + 0.44f);
    const float fresnel = std::pow(1.0f - Saturate(Dot(normal, view)), 5.0f);
    const float specular = std::pow(Saturate(Dot(normal, halfVector)), 88.0f);
    const float distanceFog = SmoothStep(42.0f, 230.0f, distanceMeters);
    const float heightLift = Saturate(sample.height * 0.22f + 0.46f);
    const float slope = Saturate(1.0f - normal.y);
    const float crestHighlight = CrestHighlightBlendForWaterSample(sample, normal, distanceMeters);
    const float troughShadow = TroughShadowBlendForWaterSample(sample, normal);
    const float anisotropicGlint =
        AnisotropicGlintBlendForWaterSample(sample, normal, viewToCamera, world, time);
    const float sunGlitter =
        SunGlitterBlendForWaterSample(sample, normal, viewToCamera, world, distanceMeters, time);
    const float horizonReflection =
        HorizonReflectionBlendForWaterSample(sample, normal, viewToCamera, distanceMeters);

    WaterVisualRgb color = LerpWaterVisualColor(
        MakeWaterVisualRgb(4, 42, 66),
        MakeWaterVisualRgb(9, 96, 113),
        0.28f + heightLift * 0.25f + sunDiffuse * 0.28f);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(1, 25, 45),
        troughShadow * 0.46f);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(65, 164, 182),
        Saturate(slope * 1.28f + sample.aeration * 0.52f));
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(114, 197, 207),
        crestHighlight * 0.20f);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(154, 207, 218),
        Saturate(fresnel * 0.68f + distanceFog * 0.18f));
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(150, 206, 218),
        horizonReflection * 0.34f);

    const float windStreak = WindStreakBlendForWaterSample(sample, world, time);
    const float windSheen = windStreak * (0.08f + fresnel * 0.20f + slope * 0.10f);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(128, 192, 204),
        Saturate(windSheen));

    const float glitterNoise =
        WaterVisualHash01(world.x * 0.71f + world.z * 1.43f + std::floor(time * 7.0f) * 0.37f);
    const float glitter =
        specular *
        SmoothStep(0.48f, 0.94f, glitterNoise + slope * 0.46f) *
        (0.34f + fresnel * 0.92f);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(198, 232, 235),
        anisotropicGlint * 0.56f);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(244, 252, 246),
        Saturate(glitter + anisotropicGlint * 0.32f + sunGlitter * 0.78f));

    const float windWhiteStreak =
        windStreak *
        SmoothStep(8.0f, 15.0f, Length(ProjectOnPlane(sample.windVelocity, Vec3::Up()))) *
        SmoothStep(0.08f, 0.28f, slope) *
        0.18f;
    const float foam =
        Saturate(FoamTextureBlendForWaterSample(sample, normal, world, time) + windWhiteStreak + crestHighlight * 0.04f) *
        Saturate(foamVisibility);
    return LerpWaterVisualColor(color, MakeWaterVisualRgb(223, 248, 248), foam);
}

WaterVisualRgb ShadeKeyWestSandFlatsSample(
    const WaterSample& sample,
    const Vec3& world,
    const Vec3& viewToCamera,
    float distanceMeters,
    float time,
    float foamVisibility) {
    const Vec3 normal = DetailWaterNormal(NormalizeOr(sample.normal, Vec3::Up()), world, time, sample.windVelocity);
    const Vec3 view = NormalizeOr(viewToCamera, Vec3::Up());
    const Vec3 sun = NormalizeOr(Vec3(-0.28f, 0.82f, -0.50f), Vec3::Up());
    const Vec3 halfVector = NormalizeOr(sun + view, sun);

    const float depth = KeyWestSandFlatDepthMeters(world);
    const float depthBlend = SmoothStep(1.2f, 5.5f, depth);
    const float grass = KeyWestSeagrassBlend(world);
    const float waterClarity = std::exp(-depth / 8.0f);
    const float sunDiffuse = Saturate(Dot(normal, sun) * 0.50f + 0.50f);
    const float fresnel = std::pow(1.0f - Saturate(Dot(normal, view)), 4.0f);
    const float slope = Saturate(1.0f - normal.y);
    const float crestHighlight = CrestHighlightBlendForWaterSample(sample, normal, distanceMeters);
    const float troughShadow = TroughShadowBlendForWaterSample(sample, normal);
    const float anisotropicGlint =
        AnisotropicGlintBlendForWaterSample(sample, normal, viewToCamera, world, time);
    const float sunGlitter =
        SunGlitterBlendForWaterSample(sample, normal, viewToCamera, world, distanceMeters, time);
    const float horizonReflection =
        HorizonReflectionBlendForWaterSample(sample, normal, viewToCamera, distanceMeters);
    const float specular = std::pow(Saturate(Dot(normal, halfVector)), 78.0f);

    WaterVisualRgb color = LerpWaterVisualColor(
        MakeWaterVisualRgb(36, 214, 204),
        MakeWaterVisualRgb(2, 51, 82),
        depthBlend * 0.88f);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(220, 205, 143),
        waterClarity * (1.0f - grass) * (0.36f + (1.0f - depthBlend) * 0.26f));
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(6, 39, 24),
        grass * (0.68f + waterClarity * 0.24f));
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(5, 58, 86),
        troughShadow * 0.28f * (0.45f + depthBlend * 0.55f));
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(103, 225, 215),
        Saturate(crestHighlight * 0.12f + sunDiffuse * 0.10f + slope * 0.08f));
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(171, 224, 226),
        Saturate(fresnel * 0.26f + horizonReflection * 0.18f));

    const float windStreak = WindStreakBlendForWaterSample(sample, world, time);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(155, 229, 224),
        Saturate(windStreak * (0.10f + fresnel * 0.18f + slope * 0.08f)));

    const float glitterNoise =
        WaterVisualHash01(world.x * 0.77f + world.z * 1.49f + std::floor(time * 8.0f) * 0.41f);
    const float glitter =
        specular *
        SmoothStep(0.40f, 0.92f, glitterNoise + slope * 0.52f) *
        (0.42f + fresnel * 0.96f);
    color = LerpWaterVisualColor(
        color,
        MakeWaterVisualRgb(215, 248, 238),
        Saturate(glitter * 0.72f + anisotropicGlint * 0.70f + sunGlitter * 1.05f));

    const float windWhiteStreak =
        windStreak *
        SmoothStep(9.0f, 16.0f, Length(ProjectOnPlane(sample.windVelocity, Vec3::Up()))) *
        SmoothStep(0.12f, 0.34f, slope) *
        0.10f;
    const float foam =
        Saturate(
            FoamTextureBlendForWaterSample(sample, normal, world, time) * 0.82f +
            windWhiteStreak +
            crestHighlight * 0.018f) *
        Saturate(foamVisibility);
    return LerpWaterVisualColor(color, MakeWaterVisualRgb(235, 252, 242), foam);
}

} // namespace BoatPhysics
