#include "BoatPhysics/CustomOcean.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace BoatPhysics {
namespace {

constexpr float kTwoPi = 2.0f * Pi;
constexpr float kKelvinWakeAngle = 19.47f;
constexpr bool kWakeFoamEnabled = true;
constexpr bool kWakeFoamContributesToPhysicsAeration = false;
constexpr bool kWakeDisplacementContributesToPhysics = false;

float Hash01(std::uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return static_cast<float>((state >> 8u) & 0x00FFFFFFu) /
        static_cast<float>(0x01000000u);
}

float Gaussian01(std::uint32_t& state) {
    const float u1 = std::max(Hash01(state), 1.0e-6f);
    const float u2 = Hash01(state);
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(kTwoPi * u2);
}

Vec3 HorizontalDirectionOrForward(const Vec3& direction) {
    return NormalizeOr(ProjectOnPlane(direction, Vec3::Up()), Vec3::Forward());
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

Vec3 HorizontalRightFromDirection(const Vec3& direction) {
    return NormalizeOr(Cross(Vec3::Up(), HorizontalDirectionOrForward(direction)), Vec3::Right());
}

float PhillipsWeight(
    float waveNumber,
    const Vec3& direction,
    const Vec3& windDirection,
    float windSpeed,
    float amplitudeScale) {
    if (waveNumber <= 1.0e-5f) {
        return 0.0f;
    }

    const float largestWave = std::max(windSpeed * windSpeed / 9.80665f, 0.25f);
    const float kL = waveNumber * largestWave;
    const float directional = Dot(direction, windDirection);
    const float directionalWeight = directional > 0.0f
        ? directional * directional
        : 0.18f * directional * directional;
    const float smallWaveDampingLength = largestWave * 0.035f;
    const float damping = std::exp(-waveNumber * waveNumber * smallWaveDampingLength * smallWaveDampingLength);
    return std::max(
        amplitudeScale *
            std::exp(-1.0f / std::max(kL * kL, 1.0e-5f)) /
            std::max(waveNumber * waveNumber * waveNumber * waveNumber, 1.0e-5f) *
            directionalWeight *
            damping,
        0.0f);
}

float ExpDecay(float dt, float seconds) {
    if (!std::isfinite(seconds)) {
        return seconds > 0.0f ? 1.0f : 0.0f;
    }
    if (seconds <= 1.0e-4f) {
        return 0.0f;
    }
    return std::exp(-std::max(dt, 0.0f) / seconds);
}

float WakeBreakupNoise(float worldX, float worldZ) {
    const float coarse = std::sin(worldX * 1.173f + worldZ * 2.219f) *
        std::sin(worldX * -0.731f + worldZ * 1.497f);
    const float fine = std::sin(worldX * 5.071f + worldZ * 3.313f + 1.7f) *
        std::sin(worldX * -2.887f + worldZ * 4.619f);
    return Saturate(0.50f + 0.34f * coarse + 0.16f * fine);
}

CustomOceanWakeSample ClampWakeSample(const CustomOceanWakeSample& sample) {
    CustomOceanWakeSample clean;
    clean.displacement = Clamp(sample.displacement, -0.65f, 0.65f);
    clean.foam = kWakeFoamEnabled ? Saturate(sample.foam) : 0.0f;
    clean.flatten = Saturate(sample.flatten);
    clean.turbulence = Saturate(sample.turbulence);
    clean.hullMask = Saturate(sample.hullMask);
    return clean;
}

} // namespace

CustomOceanProfile MakeCustomOceanProfile(CustomOceanPreset preset) {
    CustomOceanProfile profile;
    profile.windDirection = Vec3(0.22f, 0.0f, 1.0f);
    profile.currentVelocity = Vec3::Zero();
    profile.fftSize = 256;
    profile.wakeResolution = 512;
    profile.wakeDomainMeters = 180.0f;
    profile.appearance.appearance = CustomOceanAppearance::KeyWestSandFlats;
    profile.appearance.shallowSandColor = Vec3(0.86f, 0.80f, 0.56f);
    profile.appearance.shallowWaterColor = Vec3(0.14f, 0.84f, 0.80f);
    profile.appearance.deepWaterColor = Vec3(0.006f, 0.200f, 0.320f);
    profile.appearance.seagrassColor = Vec3(0.030f, 0.160f, 0.090f);
    profile.appearance.shallowDepthMeters = 1.2f;
    profile.appearance.deepDepthMeters = 5.5f;
    profile.appearance.clarityMeters = 8.0f;
    profile.appearance.seagrassCoverage = 0.22f;
    profile.appearance.sandbarScaleMeters = 115.0f;
    profile.appearance.seagrassPatchScaleMeters = 44.0f;
    profile.appearance.glintStrength = 1.35f;

    switch (preset) {
    case CustomOceanPreset::Still:
        profile.seed = 101u;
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
        profile.appearance.glintStrength = 1.05f;
        break;

    case CustomOceanPreset::Calm:
        profile.seed = 193u;
        profile.windSpeed = 4.8f;
        profile.significantWaveHeight = 0.42f;
        profile.amplitudeScale = 0.82f;
        profile.chopScale = 0.38f;
        profile.crestSharpness = 0.20f;
        profile.swellHeight = 0.32f;
        profile.swellWavelength = 58.0f;
        profile.swellDirection = Vec3(0.58f, 0.0f, 1.0f);
        profile.swellComponentCount = 5;
        profile.swellDirectionalSpreadDegrees = 7.0f;
        profile.swellSteepness = 0.32f;
        profile.swellCrestSharpness = 0.06f;
        profile.physicsComponentCount = 24;
        profile.whitecapSlopeStart = 0.30f;
        profile.whitecapSlopeFull = 0.68f;
        profile.whitecapHeightStart = 0.22f;
        profile.whitecapHeightFull = 0.70f;
        profile.appearance.appearance = CustomOceanAppearance::OpenOcean;
        profile.appearance.shallowWaterColor = Vec3(0.090f, 0.520f, 0.620f);
        profile.appearance.deepWaterColor = Vec3(0.010f, 0.180f, 0.260f);
        profile.appearance.shallowSandColor = Vec3(0.16f, 0.28f, 0.30f);
        profile.appearance.seagrassColor = Vec3(0.010f, 0.070f, 0.080f);
        profile.appearance.clarityMeters = 22.0f;
        profile.appearance.seagrassCoverage = 0.0f;
        profile.appearance.glintStrength = 1.26f;
        break;

    case CustomOceanPreset::Rough:
        profile.seed = 917u;
        profile.windSpeed = 13.0f;
        profile.significantWaveHeight = 1.85f;
        profile.amplitudeScale = 1.50f;
        profile.chopScale = 0.92f;
        profile.crestSharpness = 0.70f;
        profile.physicsComponentCount = 36;
        profile.whitecapSlopeStart = 0.24f;
        profile.whitecapSlopeFull = 0.62f;
        profile.whitecapHeightStart = 0.08f;
        profile.whitecapHeightFull = 0.42f;
        profile.appearance.glintStrength = 1.52f;
        break;

    case CustomOceanPreset::DeepOcean:
        profile.seed = 1229u;
        profile.windSpeed = 18.0f;
        profile.windDirection = Vec3(0.42f, 0.0f, 1.0f);
        profile.significantWaveHeight = 3.0f;
        profile.amplitudeScale = 1.35f;
        profile.chopScale = 0.62f;
        profile.crestSharpness = 0.36f;
        profile.swellHeight = 1.35f;
        profile.swellWavelength = 125.0f;
        profile.swellDirection = Vec3(0.34f, 0.0f, 1.0f);
        profile.swellComponentCount = 4;
        profile.swellDirectionalSpreadDegrees = 8.0f;
        profile.swellSteepness = 0.38f;
        profile.swellCrestSharpness = 0.05f;
        profile.physicsComponentCount = 40;
        profile.whitecapSlopeStart = 0.20f;
        profile.whitecapSlopeFull = 0.54f;
        profile.whitecapHeightStart = 0.20f;
        profile.whitecapHeightFull = 0.72f;
        profile.appearance.appearance = CustomOceanAppearance::OpenOcean;
        profile.appearance.shallowWaterColor = Vec3(0.060f, 0.470f, 0.740f);
        profile.appearance.deepWaterColor = Vec3(0.004f, 0.055f, 0.170f);
        profile.appearance.shallowSandColor = Vec3(0.20f, 0.30f, 0.35f);
        profile.appearance.seagrassColor = Vec3(0.010f, 0.080f, 0.100f);
        profile.appearance.clarityMeters = 30.0f;
        profile.appearance.seagrassCoverage = 0.0f;
        profile.appearance.glintStrength = 2.35f;
        break;

    case CustomOceanPreset::MiamiModerate:
    default:
        profile.seed = 811u;
        profile.windSpeed = 8.8f;
        profile.significantWaveHeight = 0.95f;
        profile.amplitudeScale = 1.0f;
        profile.chopScale = 0.82f;
        profile.crestSharpness = 0.56f;
        profile.physicsComponentCount = 28;
        profile.whitecapSlopeStart = 0.18f;
        profile.whitecapSlopeFull = 0.48f;
        profile.whitecapHeightStart = 0.06f;
        profile.whitecapHeightFull = 0.26f;
        profile.appearance.glintStrength = 1.38f;
        break;
    }

    return profile;
}

void CustomOceanWakeBuffer::Configure(int resolution, float domainMeters) {
    resolution_ = std::max(resolution, 8);
    domainMeters_ = std::max(domainMeters, 1.0f);
    cellSizeMeters_ = domainMeters_ / static_cast<float>(resolution_);
    cells_.assign(static_cast<std::size_t>(resolution_ * resolution_), CustomOceanWakeSample{});
    scratch_.assign(cells_.size(), CustomOceanWakeSample{});
    ResetFrameStats();
}

void CustomOceanWakeBuffer::Reset(const Vec3& center) {
    center_ = Vec3(center.x, 0.0f, center.z);
    std::fill(cells_.begin(), cells_.end(), CustomOceanWakeSample{});
    std::fill(scratch_.begin(), scratch_.end(), CustomOceanWakeSample{});
    ResetFrameStats();
}

void CustomOceanWakeBuffer::ResetFrameStats() {
    frameSplatCount_ = 0;
    frameDroppedSplatCount_ = 0;
}

CustomOceanWakeBuffer::CellCoord CustomOceanWakeBuffer::ClampCoord(int x, int z) const {
    return CellCoord{
        std::max(0, std::min(x, resolution_ - 1)),
        std::max(0, std::min(z, resolution_ - 1))};
}

bool CustomOceanWakeBuffer::WorldToGrid(const Vec3& worldPosition, float& gx, float& gz) const {
    if (resolution_ <= 0 || domainMeters_ <= 0.0f) {
        gx = 0.0f;
        gz = 0.0f;
        return false;
    }

    gx = ((worldPosition.x - center_.x) / domainMeters_ + 0.5f) * static_cast<float>(resolution_) - 0.5f;
    gz = ((worldPosition.z - center_.z) / domainMeters_ + 0.5f) * static_cast<float>(resolution_) - 0.5f;
    return gx >= -1.0f &&
        gz >= -1.0f &&
        gx <= static_cast<float>(resolution_) &&
        gz <= static_cast<float>(resolution_);
}

void CustomOceanWakeBuffer::Recenter(const Vec3& requestedCenter) {
    if (resolution_ <= 0 || cells_.empty()) {
        return;
    }

    const Vec3 cleanCenter(requestedCenter.x, 0.0f, requestedCenter.z);
    const int dx = static_cast<int>(std::floor((cleanCenter.x - center_.x) / cellSizeMeters_ + 0.5f));
    const int dz = static_cast<int>(std::floor((cleanCenter.z - center_.z) / cellSizeMeters_ + 0.5f));
    if (dx == 0 && dz == 0) {
        return;
    }

    if (std::abs(dx) >= resolution_ / 2 || std::abs(dz) >= resolution_ / 2) {
        center_ = cleanCenter;
        std::fill(cells_.begin(), cells_.end(), CustomOceanWakeSample{});
        return;
    }

    std::fill(scratch_.begin(), scratch_.end(), CustomOceanWakeSample{});
    for (int z = 0; z < resolution_; ++z) {
        const int sourceZ = z + dz;
        if (sourceZ < 0 || sourceZ >= resolution_) {
            continue;
        }
        for (int x = 0; x < resolution_; ++x) {
            const int sourceX = x + dx;
            if (sourceX < 0 || sourceX >= resolution_) {
                continue;
            }
            scratch_[Index(x, z)] = cells_[Index(sourceX, sourceZ)];
        }
    }

    cells_.swap(scratch_);
    center_.x += static_cast<float>(dx) * cellSizeMeters_;
    center_.z += static_cast<float>(dz) * cellSizeMeters_;
}

void CustomOceanWakeBuffer::Advance(float fixedDt, const CustomOceanProfile& profile) {
    if (cells_.empty() || !std::isfinite(fixedDt) || fixedDt <= 0.0f) {
        return;
    }

    // Preserve the established diffusion at 120 Hz, scaling it with elapsed
    // time at other rates. Bound catch-up work after a long pause; decay and
    // current still use the full elapsed time and every blend stays stable.
    constexpr float referenceRate = 120.0f;
    constexpr int maxSubsteps = 120;
    const int substeps = static_cast<int>(std::min(
        std::max(1.0, std::ceil(static_cast<double>(fixedDt) * referenceRate - 1.0e-6)),
        static_cast<double>(maxSubsteps)));
    const float dt = fixedDt / static_cast<float>(std::max(substeps, 1));
    const float stepScale = dt * referenceRate;
    const float displacementMix = std::min(0.075f * stepScale, 0.25f);
    const float foamMix = std::min(0.045f * stepScale, 0.25f);
    const float flattenMix = std::min(0.030f * stepScale, 0.25f);
    const float turbulenceMix = std::min(0.060f * stepScale, 0.25f);
    const float displacementDecay = ExpDecay(dt, profile.wakeDisplacementDecaySeconds);
    const float foamDecay = ExpDecay(dt, profile.wakeFoamDecaySeconds);
    const float flattenDecay = ExpDecay(dt, profile.wakeFlattenDecaySeconds);
    const float turbulenceDecay = ExpDecay(dt, profile.wakeTurbulenceDecaySeconds);

    const auto currentOffset = [&](float velocity) {
        if (!std::isfinite(velocity)) {
            return 0.0f;
        }
        const double offset = static_cast<double>(velocity) * dt / cellSizeMeters_;
        const double limit = static_cast<double>(resolution_) + 1.0;
        return static_cast<float>(std::clamp(offset, -limit, limit));
    };
    const float offsetX = currentOffset(profile.currentVelocity.x);
    const float offsetZ = currentOffset(profile.currentVelocity.z);
    const bool advect = offsetX != 0.0f || offsetZ != 0.0f;

    const CustomOceanWakeSample empty;
    const auto sourceCell = [&](int x, int z) -> const CustomOceanWakeSample& {
        return x >= 0 && x < resolution_ && z >= 0 && z < resolution_
            ? cells_[Index(x, z)] : empty;
    };
    const auto advectedSample = [&](int x, int z) {
        // Backtrace in the world-aligned buffer, independent of boat motion.
        // Empty inflow lets old wake leave the domain instead of sticking to
        // a clamped border texel.
        const float sx = static_cast<float>(x) - offsetX;
        const float sz = static_cast<float>(z) - offsetZ;
        if (sx <= -1.0f || sz <= -1.0f ||
            sx >= static_cast<float>(resolution_) || sz >= static_cast<float>(resolution_)) {
            return CustomOceanWakeSample{};
        }
        const int x0 = static_cast<int>(std::floor(sx));
        const int z0 = static_cast<int>(std::floor(sz));
        const float tx = sx - static_cast<float>(x0);
        const float tz = sz - static_cast<float>(z0);
        const CustomOceanWakeSample& a = sourceCell(x0, z0);
        const CustomOceanWakeSample& b = sourceCell(x0 + 1, z0);
        const CustomOceanWakeSample& c = sourceCell(x0, z0 + 1);
        const CustomOceanWakeSample& d = sourceCell(x0 + 1, z0 + 1);
        const auto bilerp = [&](float av, float bv, float cv, float dv) {
            return (av + (bv - av) * tx) * (1.0f - tz) +
                (cv + (dv - cv) * tx) * tz;
        };
        return CustomOceanWakeSample{
            bilerp(a.displacement, b.displacement, c.displacement, d.displacement),
            bilerp(a.foam, b.foam, c.foam, d.foam),
            bilerp(a.flatten, b.flatten, c.flatten, d.flatten),
            bilerp(a.turbulence, b.turbulence, c.turbulence, d.turbulence),
            0.0f};
    };

    for (int step = 0; step < substeps; ++step) {
        for (int z = 0; z < resolution_; ++z) {
            for (int x = 0; x < resolution_; ++x) {
                CustomOceanWakeSample sample = advect ? advectedSample(x, z) : cells_[Index(x, z)];
                sample.displacement *= displacementDecay;
                sample.foam = kWakeFoamEnabled ? sample.foam * foamDecay : 0.0f;
                sample.flatten *= flattenDecay;
                sample.turbulence *= turbulenceDecay;
                sample.hullMask = 0.0f;
                scratch_[Index(x, z)] = sample;
            }
        }

        for (int z = 1; z < resolution_ - 1; ++z) {
            for (int x = 1; x < resolution_ - 1; ++x) {
                const CustomOceanWakeSample& c = scratch_[Index(x, z)];
                const CustomOceanWakeSample& l = scratch_[Index(x - 1, z)];
                const CustomOceanWakeSample& r = scratch_[Index(x + 1, z)];
                const CustomOceanWakeSample& u = scratch_[Index(x, z - 1)];
                const CustomOceanWakeSample& d = scratch_[Index(x, z + 1)];

                CustomOceanWakeSample blurred = c;
                blurred.displacement =
                    c.displacement * (1.0f - 4.0f * displacementMix) +
                    (l.displacement + r.displacement + u.displacement + d.displacement) * displacementMix;
                blurred.foam = kWakeFoamEnabled
                    ? c.foam * (1.0f - 4.0f * foamMix) +
                        (l.foam + r.foam + u.foam + d.foam) * foamMix
                    : 0.0f;
                blurred.flatten =
                    c.flatten * (1.0f - 4.0f * flattenMix) +
                    (l.flatten + r.flatten + u.flatten + d.flatten) * flattenMix;
                blurred.turbulence =
                    c.turbulence * (1.0f - 4.0f * turbulenceMix) +
                    (l.turbulence + r.turbulence + u.turbulence + d.turbulence) * turbulenceMix;
                blurred.hullMask = 0.0f;
                cells_[Index(x, z)] = ClampWakeSample(blurred);
            }
        }

        for (int x = 0; x < resolution_; ++x) {
            cells_[Index(x, 0)] = scratch_[Index(x, 0)];
            cells_[Index(x, resolution_ - 1)] = scratch_[Index(x, resolution_ - 1)];
        }
        for (int z = 0; z < resolution_; ++z) {
            cells_[Index(0, z)] = scratch_[Index(0, z)];
            cells_[Index(resolution_ - 1, z)] = scratch_[Index(resolution_ - 1, z)];
        }
    }
}

void CustomOceanWakeBuffer::AddSplat(const CustomOceanWakeSplat& splat) {
    if (resolution_ <= 0 || cells_.empty() || splat.radius <= 0.0f) {
        ++frameDroppedSplatCount_;
        return;
    }

    float centerX = 0.0f;
    float centerZ = 0.0f;
    if (!WorldToGrid(splat.position, centerX, centerZ)) {
        ++frameDroppedSplatCount_;
        return;
    }

    const Vec3 direction = HorizontalDirectionOrForward(splat.direction);
    const Vec3 right = HorizontalRightFromDirection(direction);
    const float radius = std::max(splat.radius, cellSizeMeters_);
    const float stretch = std::max(splat.stretch, 0.15f);
    const float alongRadius = radius * stretch;
    const float crossRadius = radius;
    const int gridRadius =
        static_cast<int>(std::ceil(std::max(alongRadius, crossRadius) / cellSizeMeters_ * 2.0f)) + 2;
    const int minX = std::max(0, static_cast<int>(std::floor(centerX)) - gridRadius);
    const int maxX = std::min(resolution_ - 1, static_cast<int>(std::ceil(centerX)) + gridRadius);
    const int minZ = std::max(0, static_cast<int>(std::floor(centerZ)) - gridRadius);
    const int maxZ = std::min(resolution_ - 1, static_cast<int>(std::ceil(centerZ)) + gridRadius);

    bool wrote = false;
    for (int z = minZ; z <= maxZ; ++z) {
        const float worldZ =
            center_.z + ((static_cast<float>(z) + 0.5f) / static_cast<float>(resolution_) - 0.5f) * domainMeters_;
        for (int x = minX; x <= maxX; ++x) {
            const float worldX =
                center_.x + ((static_cast<float>(x) + 0.5f) / static_cast<float>(resolution_) - 0.5f) * domainMeters_;
            const Vec3 rel = Vec3(worldX - splat.position.x, 0.0f, worldZ - splat.position.z);
            const float along = Dot(rel, direction) / std::max(alongRadius, 1.0e-4f);
            const float cross = Dot(rel, right) / std::max(crossRadius, 1.0e-4f);
            const float ellipse = along * along + cross * cross;
            if (ellipse > 1.0f || (splat.trailingOnly && along < 0.0f)) {
                continue;
            }

            float mask = std::exp(-2.85f * ellipse);
            const float taper = Saturate(splat.directionalTaper);
            if (taper > 0.0f) {
                const float leadingFade = SmoothStep(-0.20f, 0.08f, along);
                const float tailFade = 1.0f - SmoothStep(0.62f, 1.0f, along);
                mask *= (1.0f - taper) + taper * Saturate(leadingFade * tailFade);
            }

            const float breakup = Saturate(splat.breakup);
            if (breakup > 0.0f) {
                const float noise = SmoothStep(0.18f, 0.90f, WakeBreakupNoise(worldX, worldZ));
                const float coreSupport = SmoothStep(0.90f, 0.10f, std::abs(cross));
                mask *= (1.0f - breakup) + breakup * Saturate(noise * 0.78f + coreSupport * 0.28f);
            }

            float foamMask = mask;
            const float edgeBias = Saturate(splat.foamEdgeBias);
            if (edgeBias > 0.0f) {
                const float absCross = std::abs(cross);
                const float sideRidge =
                    SmoothStep(0.16f, 0.62f, absCross) *
                    (1.0f - SmoothStep(0.80f, 1.0f, absCross));
                foamMask *= (1.0f - edgeBias) + edgeBias * Saturate(0.22f + sideRidge * 1.05f);
            }

            CustomOceanWakeSample& cell = cells_[Index(x, z)];
            cell.displacement =
                Clamp(cell.displacement + splat.displacement * mask, -1.25f, 1.25f);
            cell.foam = kWakeFoamEnabled ? Saturate(cell.foam + splat.foam * foamMask) : 0.0f;
            cell.flatten = Saturate(cell.flatten + splat.flatten * mask);
            cell.turbulence = Saturate(cell.turbulence + splat.turbulence * mask);
            wrote = true;
        }
    }

    if (wrote) {
        ++frameSplatCount_;
    } else {
        ++frameDroppedSplatCount_;
    }
}

void CustomOceanWakeBuffer::AddFoamSplat(const BoatWaterFoamSplat& splat) {
    const float intensity = Saturate(splat.intensity);
    CustomOceanWakeSplat wake;
    wake.position = splat.position;
    wake.direction = splat.direction;
    wake.radius = std::max(splat.radius, 0.05f);
    wake.stretch = std::max(splat.stretch, 0.15f);
    wake.foam = 0.16f * intensity;
    wake.flatten = 0.09f * intensity;
    wake.turbulence = 0.10f * intensity;
    wake.breakup = 0.20f;
    wake.trailingOnly =
        splat.kind == BoatWaterEffectKind::RunningSurface ||
        splat.kind == BoatWaterEffectKind::Propeller ||
        splat.kind == BoatWaterEffectKind::Wash ||
        splat.kind == BoatWaterEffectKind::WakeArm ||
        splat.kind == BoatWaterEffectKind::SternWave ||
        splat.kind == BoatWaterEffectKind::WakeRipple ||
        splat.kind == BoatWaterEffectKind::LowLodWake;

    switch (splat.kind) {
    case BoatWaterEffectKind::WakeArm:
        wake.displacement = 0.020f * intensity;
        wake.flatten = 0.035f * intensity;
        wake.directionalTaper = 0.68f;
        wake.breakup = 0.42f;
        wake.foamEdgeBias = 0.58f;
        break;
    case BoatWaterEffectKind::Propeller:
    case BoatWaterEffectKind::Wash:
        wake.displacement = -0.014f * intensity;
        wake.flatten = 0.16f * intensity;
        wake.turbulence = 0.18f * intensity;
        wake.foam = 0.12f * intensity;
        wake.radius *= 0.78f;
        wake.stretch *= 1.25f;
        wake.directionalTaper = 0.86f;
        wake.breakup = 0.58f;
        break;
    case BoatWaterEffectKind::Bow:
    case BoatWaterEffectKind::Chine:
        wake.displacement = 0.012f * intensity;
        wake.flatten = 0.070f * intensity;
        wake.directionalTaper = 0.28f;
        wake.breakup = 0.32f;
        break;
    default:
        wake.displacement = 0.006f * intensity;
        break;
    }

    AddSplat(wake);
}

void CustomOceanWakeBuffer::AddDisturbance(const BoatWaterDisturbanceImpulse& impulse) {
    const float strength = Clamp(impulse.strength, -1.0f, 1.0f);
    CustomOceanWakeSplat wake;
    wake.position = impulse.position;
    wake.direction = Vec3::Forward();
    wake.radius = std::max(impulse.radius, 0.05f);
    wake.stretch = 1.0f;
    wake.displacement = strength;
    wake.foam = std::abs(strength) * 0.20f;
    wake.flatten = std::abs(strength) * 0.16f;
    wake.turbulence = std::abs(strength) * 0.20f;
    AddSplat(wake);
}

void CustomOceanWakeBuffer::AddHullMask(
    const Vec3& center,
    const Vec3& direction,
    float length,
    float beam,
    float intensity) {
    const float cleanIntensity = Saturate(intensity);
    if (resolution_ <= 0 || cells_.empty() || cleanIntensity <= 0.0f || length <= 0.0f || beam <= 0.0f) {
        return;
    }

    float centerX = 0.0f;
    float centerZ = 0.0f;
    if (!WorldToGrid(center, centerX, centerZ)) {
        return;
    }

    const Vec3 forward = HorizontalDirectionOrForward(direction);
    const Vec3 right = HorizontalRightFromDirection(forward);
    const float halfLength = std::max(length * 0.5f, cellSizeMeters_ * 1.5f);
    const float halfBeam = std::max(beam * 0.5f, cellSizeMeters_);
    const int gridRadius =
        static_cast<int>(std::ceil(std::max(halfLength, halfBeam) / cellSizeMeters_)) + 3;
    const int minX = std::max(0, static_cast<int>(std::floor(centerX)) - gridRadius);
    const int maxX = std::min(resolution_ - 1, static_cast<int>(std::ceil(centerX)) + gridRadius);
    const int minZ = std::max(0, static_cast<int>(std::floor(centerZ)) - gridRadius);
    const int maxZ = std::min(resolution_ - 1, static_cast<int>(std::ceil(centerZ)) + gridRadius);

    for (int z = minZ; z <= maxZ; ++z) {
        const float worldZ =
            center_.z + ((static_cast<float>(z) + 0.5f) / static_cast<float>(resolution_) - 0.5f) * domainMeters_;
        for (int x = minX; x <= maxX; ++x) {
            const float worldX =
                center_.x + ((static_cast<float>(x) + 0.5f) / static_cast<float>(resolution_) - 0.5f) * domainMeters_;
            const Vec3 rel = Vec3(worldX - center.x, 0.0f, worldZ - center.z);
            const float alongMeters = Dot(rel, forward);
            const float along = alongMeters / halfLength;
            if (std::abs(along) > 1.04f) {
                continue;
            }

            const float bowTaper = 1.0f - 0.68f * SmoothStep(0.36f, 1.0f, std::max(along, 0.0f));
            const float sternTaper = 1.0f - 0.24f * SmoothStep(0.72f, 1.0f, std::max(-along, 0.0f));
            const float localHalfBeam = std::max(halfBeam * bowTaper * sternTaper, halfBeam * 0.24f);
            const float cross = Dot(rel, right) / std::max(localHalfBeam, 1.0e-4f);
            const float footprint = along * along * along * along + cross * cross;
            if (footprint > 1.08f) {
                continue;
            }

            const float feather = 1.0f - SmoothStep(0.78f, 1.04f, footprint);
            CustomOceanWakeSample& cell = cells_[Index(x, z)];
            cell.hullMask = std::max(cell.hullMask, feather * cleanIntensity);
        }
    }
}

CustomOceanWakeSample CustomOceanWakeBuffer::Sample(const Vec3& worldPosition) const {
    float gx = 0.0f;
    float gz = 0.0f;
    if (!WorldToGrid(worldPosition, gx, gz) || cells_.empty()) {
        return {};
    }

    const int x0 = static_cast<int>(std::floor(gx));
    const int z0 = static_cast<int>(std::floor(gz));
    const float tx = Saturate(gx - static_cast<float>(x0));
    const float tz = Saturate(gz - static_cast<float>(z0));
    const CellCoord c00 = ClampCoord(x0, z0);
    const CellCoord c10 = ClampCoord(x0 + 1, z0);
    const CellCoord c01 = ClampCoord(x0, z0 + 1);
    const CellCoord c11 = ClampCoord(x0 + 1, z0 + 1);

    const CustomOceanWakeSample& a = cells_[Index(c00.x, c00.z)];
    const CustomOceanWakeSample& b = cells_[Index(c10.x, c10.z)];
    const CustomOceanWakeSample& c = cells_[Index(c01.x, c01.z)];
    const CustomOceanWakeSample& d = cells_[Index(c11.x, c11.z)];

    auto bilerp = [&](float av, float bv, float cv, float dv) {
        const float ab = av * (1.0f - tx) + bv * tx;
        const float cd = cv * (1.0f - tx) + dv * tx;
        return ab * (1.0f - tz) + cd * tz;
    };

    return ClampWakeSample(CustomOceanWakeSample{
        bilerp(a.displacement, b.displacement, c.displacement, d.displacement),
        bilerp(a.foam, b.foam, c.foam, d.foam),
        bilerp(a.flatten, b.flatten, c.flatten, d.flatten),
        bilerp(a.turbulence, b.turbulence, c.turbulence, d.turbulence),
        bilerp(a.hullMask, b.hullMask, c.hullMask, d.hullMask)});
}

void CustomOceanWakeBuffer::FillStats(CustomOceanStats& stats) const {
    stats.wakeResolution = resolution_;
    stats.wakeDomainMeters = domainMeters_;
    stats.wakeSplatCount = frameSplatCount_;
    stats.droppedWakeSplatCount = frameDroppedSplatCount_;

    float maxFoam = 0.0f;
    float maxFlatten = 0.0f;
    float maxDisplacement = 0.0f;
    for (const CustomOceanWakeSample& cell : cells_) {
        maxFoam = std::max(maxFoam, cell.foam);
        maxFlatten = std::max(maxFlatten, cell.flatten);
        maxDisplacement = std::max(maxDisplacement, std::abs(cell.displacement));
    }
    stats.maxWakeFoam = maxFoam;
    stats.maxWakeFlatten = maxFlatten;
    stats.maxWakeDisplacement = maxDisplacement;
}

CustomOceanSurface::CustomOceanSurface()
    : CustomOceanSurface(MakeCustomOceanProfile(CustomOceanPreset::MiamiModerate)) {}

CustomOceanSurface::CustomOceanSurface(const CustomOceanProfile& profile) {
    SetProfile(profile);
}

void CustomOceanSurface::SetProfile(const CustomOceanProfile& profile) {
    profile_ = profile;
    profile_.physicsComponentCount = std::max(profile_.physicsComponentCount, 0);
    profile_.windDirection = HorizontalDirectionOrForward(profile_.windDirection);
    profile_.swellHeight = std::max(profile_.swellHeight, 0.0f);
    profile_.swellWavelength = std::max(profile_.swellWavelength, 0.5f);
    profile_.swellDirection = HorizontalDirectionOrForward(profile_.swellDirection);
    profile_.swellComponentCount = std::max(profile_.swellComponentCount, 0);
    profile_.swellDirectionalSpreadDegrees =
        Clamp(profile_.swellDirectionalSpreadDegrees, 0.0f, 45.0f);
    profile_.swellSteepness = Clamp(profile_.swellSteepness, 0.05f, 0.95f);
    profile_.swellCrestSharpness = Clamp(profile_.swellCrestSharpness, 0.0f, 1.0f);
    profile_.appearance.shallowDepthMeters =
        std::max(profile_.appearance.shallowDepthMeters, 0.05f);
    profile_.appearance.deepDepthMeters =
        std::max(profile_.appearance.deepDepthMeters, profile_.appearance.shallowDepthMeters + 0.05f);
    profile_.appearance.clarityMeters =
        std::max(profile_.appearance.clarityMeters, 0.25f);
    profile_.appearance.seagrassCoverage = Saturate(profile_.appearance.seagrassCoverage);
    profile_.appearance.sandbarScaleMeters =
        std::max(profile_.appearance.sandbarScaleMeters, 1.0f);
    profile_.appearance.seagrassPatchScaleMeters =
        std::max(profile_.appearance.seagrassPatchScaleMeters, 1.0f);
    profile_.appearance.glintStrength =
        std::max(profile_.appearance.glintStrength, 0.0f);
    BuildSpectrum();
    wakeBuffer_.Configure(profile_.wakeResolution, profile_.wakeDomainMeters);
    wakeBuffer_.Reset();
}

void CustomOceanSurface::ResetStats() {
    stats_ = CustomOceanStats{};
    wakeBuffer_.ResetFrameStats();
}

CustomOceanStats CustomOceanSurface::GetStats() const {
    CustomOceanStats stats = stats_;
    wakeBuffer_.FillStats(stats);
    return stats;
}

void CustomOceanSurface::ConfigureNearShoreWaves(
    const NearShoreWaveProfile& profile,
    const std::vector<NearShoreCrossShorePoint>& crossShoreProfile,
    NearShoreBathymetrySampler bathymetrySampler) {
    nearShoreWaves_.Build(profile, crossShoreProfile);
    nearShoreBathymetrySampler_ = std::move(bathymetrySampler);
}

void CustomOceanSurface::ClearNearShoreWaves() {
    nearShoreWaves_.Clear();
    nearShoreBathymetrySampler_ = {};
}

void CustomOceanSurface::BuildSpectrum() {
    components_.clear();
    const int count = std::max(profile_.physicsComponentCount, 0);
    if (count == 0 ||
        (profile_.significantWaveHeight <= 0.0f && profile_.swellHeight <= 0.0f)) {
        return;
    }

    components_.reserve(static_cast<std::size_t>(count));
    const Vec3 wind = HorizontalDirectionOrForward(profile_.windDirection);
    const float windSpeed = std::max(profile_.windSpeed, 0.5f);
    const float peakWavelength = Clamp(windSpeed * windSpeed / std::max(profile_.gravity, 0.01f), 2.0f, 220.0f);
    const float targetVariance = std::pow(std::max(profile_.significantWaveHeight, 0.0f) * 0.25f, 2.0f);
    std::uint32_t random = profile_.seed == 0 ? 1u : profile_.seed;
    const bool highOpenOcean =
        profile_.appearance.appearance == CustomOceanAppearance::OpenOcean &&
        profile_.significantWaveHeight >= 4.0f;

    if (highOpenOcean) {
        struct DominantSwell {
            float angleRadians;
            float wavelengthScale;
            float amplitudeScale;
            float steepnessScale;
        };
        const DominantSwell swells[] = {
            {Radians(0.0f), 1.18f, 0.36f, 0.82f},
            {Radians(12.0f), 0.82f, 0.25f, 0.74f},
            {Radians(-17.0f), 1.72f, 0.20f, 0.66f},
            {Radians(31.0f), 0.62f, 0.10f, 0.54f},
            {Radians(-35.0f), 2.25f, 0.08f, 0.50f},
        };
        const int dominantCount =
            std::min<int>(count, static_cast<int>(std::size(swells)));
        for (int i = 0; i < dominantCount; ++i) {
            const DominantSwell& swell = swells[i];
            CustomOceanComponent component;
            component.direction = RotateHorizontal(wind, swell.angleRadians);
            component.wavelength = Clamp(peakWavelength * swell.wavelengthScale, 10.0f, 260.0f);
            component.phase = Hash01(random) * kTwoPi;
            const float k = kTwoPi / std::max(component.wavelength, 0.01f);
            component.angularFrequency = std::sqrt(std::max(profile_.gravity * k, 0.0f));
            component.amplitude = std::max(profile_.significantWaveHeight * swell.amplitudeScale, 0.0f);
            component.steepness = Clamp(
                (0.36f + profile_.chopScale * 0.38f) * swell.steepnessScale,
                0.08f,
                0.90f);
            component.crestSharpness = Clamp(profile_.crestSharpness, 0.0f, 1.0f);
            components_.push_back(component);
        }
    }

    const int remainingForSwell =
        count - static_cast<int>(components_.size());
    const int swellCount =
        std::min(std::max(profile_.swellComponentCount, 0), std::max(remainingForSwell, 0));
    const float swellVariance =
        std::pow(std::max(profile_.swellHeight, 0.0f) * 0.25f, 2.0f);
    if (swellCount > 0 && swellVariance > 0.0f) {
        struct PendingSwell {
            CustomOceanComponent component;
            float weight = 0.0f;
        };

        std::vector<PendingSwell> pending;
        pending.reserve(static_cast<std::size_t>(swellCount));
        float totalSwellWeight = 0.0f;
        const Vec3 swellDirection = HorizontalDirectionOrForward(profile_.swellDirection);
        const float swellSpreadRadians = Radians(profile_.swellDirectionalSpreadDegrees);

        for (int i = 0; i < swellCount; ++i) {
            const float u = (static_cast<float>(i) + 0.5f) / static_cast<float>(swellCount);
            const float lengthScale = std::pow(2.0f, (u - 0.5f) * 0.72f);
            const float randomLength = 0.88f + Hash01(random) * 0.24f;
            const float centeredRandom =
                (Hash01(random) + Hash01(random) + Hash01(random)) / 3.0f - 0.5f;

            CustomOceanComponent component;
            component.direction =
                RotateHorizontal(swellDirection, centeredRandom * 2.0f * swellSpreadRadians);
            component.wavelength =
                Clamp(profile_.swellWavelength * lengthScale * randomLength, 8.0f, 360.0f);
            component.phase = Hash01(random) * kTwoPi;
            const float k = kTwoPi / std::max(component.wavelength, 0.01f);
            component.angularFrequency = std::sqrt(std::max(profile_.gravity * k, 0.0f));
            component.steepness = profile_.swellSteepness;
            component.crestSharpness = profile_.swellCrestSharpness;

            const float logRatio =
                std::log(std::max(component.wavelength, 0.01f) /
                         std::max(profile_.swellWavelength, 0.01f));
            const float spectralWeight =
                std::exp(-0.5f * logRatio * logRatio / (0.34f * 0.34f));
            const float randomEnergy = 0.82f + 0.36f * Hash01(random);
            const float weight = spectralWeight * randomEnergy;
            pending.push_back(PendingSwell{component, weight});
            totalSwellWeight += weight;
        }

        if (totalSwellWeight > 0.0f) {
            for (PendingSwell& item : pending) {
                const float varianceShare = swellVariance * item.weight / totalSwellWeight;
                item.component.amplitude = std::sqrt(std::max(2.0f * varianceShare, 0.0f));
                const float k = kTwoPi / std::max(item.component.wavelength, 0.01f);
                const float maxSteepness =
                    item.component.amplitude * k > 1.0e-5f
                        ? 0.62f / (item.component.amplitude * k)
                        : 1.0f;
                item.component.steepness =
                    Clamp(std::min(item.component.steepness, maxSteepness), 0.05f, 0.95f);
                components_.push_back(item.component);
            }
        }
    }

    struct Candidate {
        CustomOceanComponent component;
        float weight = 0.0f;
    };
    std::vector<Candidate> candidates;
    const int stochasticCount =
        highOpenOcean ? 0 : std::max(0, count - static_cast<int>(components_.size()));
    candidates.reserve(static_cast<std::size_t>(stochasticCount));
    float totalWeight = 0.0f;

    for (int i = 0; i < stochasticCount; ++i) {
        const float u = (static_cast<float>(i) + 0.5f) / static_cast<float>(std::max(stochasticCount, 1));
        const float lengthScale = std::pow(2.0f, (u - 0.5f) * (highOpenOcean ? 2.4f : 4.6f));
        const float randomLength = 0.82f + Hash01(random) * 0.36f;
        const float wavelength = Clamp(
            peakWavelength * lengthScale * randomLength,
            highOpenOcean ? 48.0f : 0.90f,
            260.0f);
        const float k = kTwoPi / wavelength;
        const float directionNoise =
            (Gaussian01(random) * Radians(highOpenOcean ? 10.0f : 22.0f)) *
            (wavelength < peakWavelength ? 1.35f : 0.75f);
        const Vec3 direction = RotateHorizontal(wind, directionNoise);
        const float phillips = PhillipsWeight(
            k,
            direction,
            wind,
            windSpeed,
            std::max(profile_.amplitudeScale, 0.0f));
        const float randomEnergy = 0.72f + 0.56f * Hash01(random);

        CustomOceanComponent component;
        component.direction = direction;
        component.wavelength = wavelength;
        component.phase = Hash01(random) * kTwoPi;
        component.angularFrequency = std::sqrt(std::max(profile_.gravity * k, 0.0f));
        component.steepness = Clamp(
            (highOpenOcean ? 0.11f : 0.18f) + profile_.chopScale * (0.38f + 0.30f * Hash01(random)),
            0.02f,
            0.92f);
        component.crestSharpness =
            Clamp(highOpenOcean ? profile_.crestSharpness * 0.42f : profile_.crestSharpness, 0.0f, 1.0f);

        const float weight = phillips * randomEnergy;
        candidates.push_back(Candidate{component, weight});
        totalWeight += weight;
    }

    if (totalWeight <= 0.0f) {
        return;
    }

    const float stochasticVariance = highOpenOcean ? targetVariance * 0.055f : targetVariance;
    for (Candidate& candidate : candidates) {
        const float varianceShare = stochasticVariance * candidate.weight / totalWeight;
        candidate.component.amplitude = std::sqrt(std::max(2.0f * varianceShare, 0.0f));
        const float k = kTwoPi / std::max(candidate.component.wavelength, 0.01f);
        const float maxSteepness =
            candidate.component.amplitude * k > 1.0e-5f
                ? 0.78f / (candidate.component.amplitude * k)
                : 1.0f;
        candidate.component.steepness = Clamp(
            std::min(candidate.component.steepness, maxSteepness),
            0.02f,
            0.95f);
        components_.push_back(candidate.component);
    }
}

CustomOceanSurface::AmbientEval CustomOceanSurface::EvaluateAmbient(
    const Vec3& worldPosition,
    float minWavelengthMeters) const {
    ++stats_.ambientEvaluations;

    AmbientEval eval;
    eval.velocity = profile_.currentVelocity;
    const float wavelengthCutoff = std::max(minWavelengthMeters, 0.0f);

    for (const CustomOceanComponent& component : components_) {
        if (component.wavelength < wavelengthCutoff) {
            continue;
        }
        const float k = kTwoPi / std::max(component.wavelength, 0.01f);
        const float theta =
            k * (component.direction.x * worldPosition.x + component.direction.z * worldPosition.z) -
            component.angularFrequency * timeSeconds_ +
            component.phase;
        const float s = std::sin(theta);
        const float c = std::cos(theta);
        const float shape =
            std::min(0.5f * component.crestSharpness * k * component.amplitude * component.amplitude,
                     component.amplitude * 0.42f);
        const float shape3 =
            std::min(0.16f *
                         component.crestSharpness *
                         component.crestSharpness *
                         k *
                         k *
                         component.amplitude *
                         component.amplitude *
                         component.amplitude,
                     component.amplitude * 0.16f);
        const float sin2 = std::sin(2.0f * theta);
        const float cos2 = std::cos(2.0f * theta);
        const float sin3 = std::sin(3.0f * theta);
        const float cos3 = std::cos(3.0f * theta);

        eval.heightDelta += component.amplitude * s - shape * cos2 - shape3 * sin3;
        const float slope =
            component.amplitude * component.steepness * k * c +
            2.0f * shape * component.steepness * k * sin2 -
            3.0f * shape3 * component.steepness * k * cos3;
        eval.dhdx += slope * component.direction.x;
        eval.dhdz += slope * component.direction.z;
        eval.velocity += component.direction *
            (component.amplitude * component.steepness * component.angularFrequency * c);
        eval.velocity.y += component.amplitude * component.steepness * component.angularFrequency * s;

        const float jacobianCue =
            SmoothStep(0.18f, 0.78f, component.amplitude * component.steepness * k) *
            SmoothStep(0.45f, 0.98f, s);
        eval.whitecap = 1.0f - (1.0f - eval.whitecap) * (1.0f - Saturate(jacobianCue * 0.38f));
    }

    const float slopeMagnitude = std::sqrt(eval.dhdx * eval.dhdx + eval.dhdz * eval.dhdz);
    const float aggregateWhitecap =
        SmoothStep(profile_.whitecapSlopeStart, profile_.whitecapSlopeFull, slopeMagnitude) *
        SmoothStep(profile_.whitecapHeightStart, profile_.whitecapHeightFull, std::max(eval.heightDelta, 0.0f));
    eval.whitecap = 1.0f - (1.0f - eval.whitecap) * (1.0f - Saturate(aggregateWhitecap));
    return eval;
}

WaterSample CustomOceanSurface::Sample(const Vec3& worldPosition) const {
    return SampleFiltered(worldPosition, 0.0f);
}

WaterSample CustomOceanSurface::SampleFiltered(
    const Vec3& worldPosition,
    float minWavelengthMeters) const {
    ++stats_.sampleCount;

    const AmbientEval ambient = EvaluateAmbient(worldPosition, minWavelengthMeters);
    NearShoreSurfaceSample nearShore;
    if (nearShoreWaves_.IsValid() &&
        nearShoreBathymetrySampler_ &&
        nearShoreWaves_.GetDeepWaterWavelengthMeters() >= minWavelengthMeters) {
        ++stats_.nearShoreSamples;
        const NearShoreBathymetrySample bathymetry =
            nearShoreBathymetrySampler_(worldPosition);
        nearShore = nearShoreWaves_.SampleSurface(
            worldPosition,
            profile_.meanHeight,
            timeSeconds_,
            bathymetry);
    }

    const float nearShoreBlend = nearShore.valid ? Saturate(nearShore.blend) : 0.0f;
    const float ambientMotionScale = 1.0f - nearShoreBlend;
    const float transformedHeightDelta =
        ambient.heightDelta * ambientMotionScale +
        nearShore.heightDelta * nearShoreBlend;
    const float transformedDhdx =
        ambient.dhdx * ambientMotionScale +
        nearShore.dhdx * nearShoreBlend;
    const float transformedDhdz =
        ambient.dhdz * ambientMotionScale +
        nearShore.dhdz * nearShoreBlend;
    const Vec3 ambientOrbitalVelocity = ambient.velocity - profile_.currentVelocity;
    const Vec3 transformedVelocity =
        profile_.currentVelocity +
        ambientOrbitalVelocity * ambientMotionScale +
        nearShore.orbitalVelocity * nearShoreBlend;
    const float transformedWhitecap =
        ambient.whitecap * ambientMotionScale +
        std::max(ambient.whitecap, nearShore.aeration) * nearShoreBlend;

    ++stats_.wakeSamples;
    const CustomOceanWakeSample wake = wakeBuffer_.Sample(worldPosition);
    const bool includeWakeShape =
        kWakeDisplacementContributesToPhysics || minWavelengthMeters <= 0.0f;

    const float flatten = includeWakeShape ? Saturate(wake.flatten) : 0.0f;
    const float height =
        profile_.meanHeight +
        transformedHeightDelta * (1.0f - flatten) +
        (includeWakeShape ? wake.displacement : 0.0f);

    const float normalSpacing = 0.65f;
    const CustomOceanWakeSample wakeX0 =
        wakeBuffer_.Sample(worldPosition - Vec3(normalSpacing, 0.0f, 0.0f));
    const CustomOceanWakeSample wakeX1 =
        wakeBuffer_.Sample(worldPosition + Vec3(normalSpacing, 0.0f, 0.0f));
    const CustomOceanWakeSample wakeZ0 =
        wakeBuffer_.Sample(worldPosition - Vec3(0.0f, 0.0f, normalSpacing));
    const CustomOceanWakeSample wakeZ1 =
        wakeBuffer_.Sample(worldPosition + Vec3(0.0f, 0.0f, normalSpacing));

    const float wakeDhdx = includeWakeShape
        ? (wakeX1.displacement - wakeX0.displacement) / (2.0f * normalSpacing)
        : 0.0f;
    const float wakeDhdz = includeWakeShape
        ? (wakeZ1.displacement - wakeZ0.displacement) / (2.0f * normalSpacing)
        : 0.0f;

    WaterSample sample;
    sample.height = height;
    sample.normal = NormalizeOr(
        Vec3(
            -(transformedDhdx * (1.0f - flatten) + wakeDhdx),
            1.0f,
            -(transformedDhdz * (1.0f - flatten) + wakeDhdz)),
        Vec3::Up());
    sample.velocity = transformedVelocity * (1.0f - flatten) + profile_.currentVelocity * flatten;
    sample.windVelocity = HorizontalDirectionOrForward(profile_.windDirection) * profile_.windSpeed;
    const float wakeAeration = kWakeFoamContributesToPhysicsAeration
        ? wake.foam * 0.85f + wake.turbulence * 0.30f
        : 0.0f;
    sample.aeration = Saturate(
        transformedWhitecap * (1.0f - flatten * 0.65f) +
        wakeAeration);
    return sample;
}

} // namespace BoatPhysics
