#include "BoatPhysics/OpenWaterWaveSurface.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace BoatPhysics {
namespace {

float Hash01(std::uint32_t& state) {
    // Small deterministic LCG; good enough for stable wave presets.
    state = state * 1664525u + 1013904223u;
    return static_cast<float>((state >> 8) & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
}

Vec3 HorizontalDirectionOrForward(const Vec3& direction) {
    const Vec3 horizontal(direction.x, 0.0f, direction.z);
    return NormalizeOr(horizontal, Vec3::Forward());
}

Vec3 RotateHorizontal(const Vec3& direction, float radians) {
    const float c = std::cos(radians);
    const float s = std::sin(radians);
    return NormalizeOr(Vec3(
        direction.x * c - direction.z * s,
        0.0f,
        direction.x * s + direction.z * c), Vec3::Forward());
}

Vec3 HorizontalRightFromDirection(const Vec3& direction) {
    return NormalizeOr(Cross(Vec3::Up(), HorizontalDirectionOrForward(direction)), Vec3::Right());
}

float DeepWaterAngularFrequency(float gravity, float waveNumber) {
    // Deep-water dispersion relation: omega^2 = g * k.
    return std::sqrt(std::max(gravity * waveNumber, 0.0f));
}

float SecondOrderShapeAmplitude(const WaveComponent& wave, float waveNumber) {
    // A lightweight deep-water Stokes-style second harmonic:
    //   eta2 ~= 0.5 * k * a^2 * cos(2 theta)
    // This code uses a sine-primary wave, so the equivalent term is
    // -shapeAmplitude * cos(2 theta). It raises crests, makes troughs shallower,
    // and steepens the shoulders without changing the mean water level. The cap
    // keeps gameplay waves below the self-intersection/breaking limit.
    const float shape = Saturate(wave.crestSharpness);
    const float stokesAmplitude =
        0.5f * waveNumber * wave.amplitude * wave.amplitude * shape;
    return std::min(stokesAmplitude, wave.amplitude * 0.35f);
}

float JonswapLikeEnergyWeight(
    float wavelength,
    float peakWavelength,
    float peakEnhancement) {
    if (wavelength <= 0.01f || peakWavelength <= 0.01f) {
        return 0.0f;
    }

    // Evaluate a compact JONSWAP/Pierson-Moskowitz-like shape in frequency
    // ratio form. Deep water gives f/fp = sqrt(Lp/L), so this keeps a broad
    // low-frequency shoulder, a peaked wind-sea core, and a decaying short-wave
    // tail without needing runtime FFT machinery.
    const float frequencyRatio = std::sqrt(peakWavelength / wavelength);
    const float safeRatio = std::max(frequencyRatio, 0.05f);
    const float pmShape =
        std::pow(safeRatio, -5.0f) *
        std::exp(-1.25f * std::pow(safeRatio, -4.0f));
    const float sigma = safeRatio <= 1.0f ? 0.07f : 0.09f;
    const float peakExponent =
        std::exp(
            -0.5f *
            (safeRatio - 1.0f) *
            (safeRatio - 1.0f) /
            (sigma * sigma));
    const float gamma = std::max(peakEnhancement, 1.0f);
    const float peakedness = std::pow(gamma, peakExponent);

    return std::max(pmShape * peakedness, 0.0f);
}

struct PendingWave {
    WaveComponent wave;
    float energyWeight = 0.0f;
};

float WakeEnvelope(const WakePulse& wake, const Vec3& worldPosition, float& along, float& cross) {
    const Vec3 direction = HorizontalDirectionOrForward(wake.direction);
    const Vec3 right = HorizontalRightFromDirection(direction);
    const Vec3 rel = worldPosition - wake.origin;
    along = Dot(rel, direction);
    cross = Dot(rel, right);

    if (along < 0.0f || along > wake.length || wake.age >= wake.lifetime) {
        return 0.0f;
    }

    const float halfWidth = std::max(wake.halfWidth, 0.05f);
    if (std::abs(cross) > halfWidth * 4.0f) {
        return 0.0f;
    }

    const float widthFalloff = std::exp(-0.5f * (cross * cross) / (halfWidth * halfWidth));
    const float leadingFade = SmoothStep(0.0f, std::max(wake.wavelength * 0.50f, 0.10f), along);
    const float tailFade = 1.0f - SmoothStep(wake.length * 0.72f, wake.length, along);
    const float ageFade = 1.0f - SmoothStep(wake.lifetime * 0.72f, wake.lifetime, wake.age);
    return Saturate(widthFalloff * leadingFade * tailFade * ageFade);
}

} // namespace

void BoatWakeEmitter::Reset() {
    lastSternPosition = Vec3::Zero();
    hasLastSternPosition = false;
}

bool BoatWakeEmitter::MaybeEmit(
    OpenWaterWaveSurface& water,
    const RigidBodyState& body,
    const HydroDebugState& hydro,
    float hullLength) {
    const Vec3 relativeHorizontalVelocity =
        ProjectOnPlane(body.linearVelocity - hydro.waterReferenceVelocity, Vec3::Up());
    const float wakeSpeed = Length(relativeHorizontalVelocity);
    if (wakeSpeed < minSpeed || hydro.submergedArea < minSubmergedArea) {
        return false;
    }

    const Vec3 forward =
        NormalizeOr(ProjectOnPlane(body.orientation.Rotate(Vec3::Forward()), Vec3::Up()), Vec3::Forward());
    const Vec3 stern =
        body.position - forward * (std::max(hullLength, 0.1f) * 0.5f);
    const float cleanEmitDistance = std::max(emitDistance, 0.10f);
    const Vec3 horizontalSternTravel = ProjectOnPlane(stern - lastSternPosition, Vec3::Up());
    if (hasLastSternPosition &&
        Length(horizontalSternTravel) <= cleanEmitDistance) {
        return false;
    }

    const Vec3 travelDirection = NormalizeOr(relativeHorizontalVelocity, forward);
    water.AddBoatWake(stern, travelDirection, wakeSpeed, hydro.submergedArea);
    lastSternPosition = stern;
    hasLastSternPosition = true;
    return true;
}

OpenWaterWaveSurface::OpenWaterWaveSurface() {
    wakePulses_.reserve(maxWakePulses_);
}

OpenWaterWaveSurface::OpenWaterWaveSurface(float gravity)
    : gravity_(gravity) {
    wakePulses_.reserve(maxWakePulses_);
}

void OpenWaterWaveSurface::ClearWaves() {
    waves_.clear();
}

void OpenWaterWaveSurface::SetWakeCapacity(std::size_t capacity) {
    maxWakePulses_ = capacity;
    if (wakePulses_.size() > maxWakePulses_) {
        wakePulses_.erase(wakePulses_.begin(), wakePulses_.begin() + (wakePulses_.size() - maxWakePulses_));
    }
    wakePulses_.reserve(maxWakePulses_);
}

void OpenWaterWaveSurface::ClearWakes() {
    wakePulses_.clear();
}

void OpenWaterWaveSurface::ResetSampleStats() {
    sampleStats_ = OpenWaterSampleStats{};
}

void OpenWaterWaveSurface::AdvanceWakes(float fixedDt) {
    if (fixedDt <= 0.0f || wakePulses_.empty()) {
        return;
    }

    for (WakePulse& wake : wakePulses_) {
        wake.age += fixedDt;
        wake.origin += currentVelocity_ * fixedDt;
    }

    wakePulses_.erase(
        std::remove_if(
            wakePulses_.begin(),
            wakePulses_.end(),
            [](const WakePulse& wake) {
                return wake.age >= wake.lifetime ||
                       wake.amplitude <= 0.0f ||
                       wake.length <= 0.0f ||
                       wake.halfWidth <= 0.0f;
            }),
        wakePulses_.end());
}

void OpenWaterWaveSurface::AddWakePulse(const WakePulse& wake) {
    if (maxWakePulses_ == 0 ||
        wake.amplitude <= 0.0f ||
        wake.wavelength <= 0.01f ||
        wake.lifetime <= 0.0f ||
        wake.length <= 0.0f ||
        wake.halfWidth <= 0.0f) {
        return;
    }

    WakePulse clean = wake;
    clean.direction = HorizontalDirectionOrForward(wake.direction);
    clean.amplitude = Clamp(wake.amplitude, 0.0f, 1.25f);
    clean.wavelength = Clamp(wake.wavelength, 0.25f, 40.0f);
    clean.age = std::max(wake.age, 0.0f);
    clean.lifetime = Clamp(wake.lifetime, 0.1f, 45.0f);
    clean.halfWidth = Clamp(wake.halfWidth, 0.05f, 40.0f);
    clean.length = Clamp(wake.length, 0.25f, 250.0f);
    clean.steepness = Clamp(wake.steepness, 0.0f, 1.0f);
    clean.crestSharpness = Clamp(wake.crestSharpness, 0.0f, 1.0f);

    if (wakePulses_.size() < maxWakePulses_) {
        wakePulses_.push_back(clean);
        return;
    }

    auto oldest = std::max_element(
        wakePulses_.begin(),
        wakePulses_.end(),
        [](const WakePulse& a, const WakePulse& b) {
            return a.age < b.age;
        });
    if (oldest != wakePulses_.end()) {
        *oldest = clean;
    }
}

void OpenWaterWaveSurface::AddBoatWake(
    const Vec3& sternWorldPosition,
    const Vec3& forwardDirection,
    float speed,
    float submergedArea) {
    const float cleanSpeed = std::max(speed, 0.0f);
    if (cleanSpeed < 1.5f || submergedArea <= 0.05f) {
        return;
    }

    const Vec3 forward = HorizontalDirectionOrForward(forwardDirection);
    const Vec3 aft = -forward;
    const float speedBlend = SmoothStep(1.5f, 16.0f, cleanSpeed);
    const float areaScale = Clamp(submergedArea / 8.0f, 0.25f, 2.25f);
    const float baseAmplitude =
        Clamp((0.012f + 0.060f * speedBlend) * std::sqrt(areaScale), 0.01f, 0.34f);
    const float hullWaveLength =
        Clamp(1.20f + cleanSpeed * cleanSpeed / std::max(gravity_, 0.01f) * 0.075f, 1.20f, 11.0f);
    const float lifetime = Clamp(7.0f + cleanSpeed * 0.35f, 7.0f, 18.0f);
    const float length = Clamp(cleanSpeed * lifetime * 0.55f, 10.0f, 90.0f);
    const float halfWidth = Clamp(0.65f + std::sqrt(std::max(submergedArea, 0.0f)) * 0.16f, 0.65f, 2.30f);

    WakePulse transverse;
    transverse.origin = sternWorldPosition;
    transverse.direction = aft;
    transverse.amplitude = baseAmplitude * 0.58f;
    transverse.wavelength = hullWaveLength * 0.70f;
    transverse.phase = Pi * 0.5f;
    transverse.lifetime = lifetime * 0.75f;
    transverse.halfWidth = halfWidth * 1.45f;
    transverse.length = length * 0.62f;
    transverse.steepness = 0.70f;
    transverse.crestSharpness = 0.18f;
    AddWakePulse(transverse);

    const float kelvinAngle = Radians(19.47f);
    for (float sign : {-1.0f, 1.0f}) {
        WakePulse arm;
        arm.origin = sternWorldPosition;
        arm.direction = RotateHorizontal(aft, sign * kelvinAngle);
        arm.amplitude = baseAmplitude;
        arm.wavelength = hullWaveLength;
        arm.phase = Pi * 0.35f;
        arm.lifetime = lifetime;
        arm.halfWidth = halfWidth;
        arm.length = length;
        arm.steepness = 0.78f;
        arm.crestSharpness = 0.20f;
        AddWakePulse(arm);
    }
}

WindSeaPreset MakeOpenWaterSeaPreset(
    OpenWaterSeaStatePreset seaState,
    const Vec3& windDirection,
    std::uint32_t seed) {
    WindSeaPreset sea;
    sea.windDirection = windDirection;
    sea.seed = seed != 0
        ? seed
        : 9u + static_cast<std::uint32_t>(seaState) * 31u;

    switch (seaState) {
    case OpenWaterSeaStatePreset::Flat:
        sea.windSpeed = 0.0f;
        sea.significantWaveHeight = 0.0f;
        sea.componentCount = 0;
        sea.shortWaveFraction = 0.0f;
        sea.crestSharpness = 0.0f;
        sea.swellHeight = 0.0f;
        sea.swellComponentCount = 0;
        return sea;

    case OpenWaterSeaStatePreset::Calm:
        sea.windSpeed = 4.5f;
        sea.significantWaveHeight = 0.16f;
        sea.componentCount = 8;
        sea.shortWaveFraction = 0.20f;
        sea.crestSharpness = 0.12f;
        sea.swellHeight = 0.08f;
        sea.swellWavelength = 38.0f;
        sea.swellComponentCount = 2;
        sea.swellCrestSharpness = 0.06f;
        return sea;

    case OpenWaterSeaStatePreset::Moderate:
        sea.windSpeed = 8.0f;
        sea.significantWaveHeight = 0.45f;
        sea.componentCount = 12;
        sea.shortWaveFraction = 0.35f;
        sea.crestSharpness = 0.30f;
        sea.swellHeight = 0.34f;
        sea.swellWavelength = 68.0f;
        sea.swellDirection = Vec3(0.55f, 0.0f, 1.0f);
        sea.swellComponentCount = 4;
        sea.swellDirectionalSpreadDegrees = 6.0f;
        sea.swellSteepness = 0.50f;
        sea.swellCrestSharpness = 0.14f;
        return sea;

    case OpenWaterSeaStatePreset::Rough:
    default:
        sea.windSpeed = 12.5f;
        sea.significantWaveHeight = 0.95f;
        sea.componentCount = 18;
        sea.shortWaveFraction = 0.48f;
        sea.crestSharpness = 0.42f;
        sea.swellHeight = 0.68f;
        sea.swellWavelength = 92.0f;
        sea.swellDirection = Vec3(-0.35f, 0.0f, 1.0f);
        sea.swellComponentCount = 5;
        sea.swellDirectionalSpreadDegrees = 8.0f;
        sea.swellSteepness = 0.52f;
        sea.swellCrestSharpness = 0.18f;
        return sea;
    }
}

WindSeaPreset MakeApacheReferenceSeaPreset(
    const Vec3& dominantDirection,
    std::uint32_t seed) {
    WindSeaPreset sea;
    sea.windSpeed = 10.5f;
    sea.windDirection = dominantDirection;
    sea.significantWaveHeight = 0.78f;
    sea.componentCount = 24;
    sea.seed = seed != 0 ? seed : 4141u;
    sea.shortWaveFraction = 0.58f;
    sea.peakWavelengthScale = 0.88f;
    sea.directionalSpreadDegrees = 34.0f;
    sea.spectralPeakEnhancement = 4.6f;
    sea.crestSharpness = 0.48f;

    // A lower-energy crossing swell prevents a perfectly repetitive head-sea
    // metronome while keeping the dominant encounters shorter than the hull.
    sea.swellHeight = 0.30f;
    sea.swellWavelength = 44.0f;
    sea.swellDirection = Vec3(-0.24f, 0.0f, 1.0f);
    sea.swellComponentCount = 4;
    sea.swellDirectionalSpreadDegrees = 7.0f;
    sea.swellSteepness = 0.58f;
    sea.swellCrestSharpness = 0.16f;

    // Rough-water whitewater must be observable by hull, appendage, and prop
    // samples. These thresholds still require a steep elevated crest; they do
    // not paint a broad static foam band.
    sea.crestAerationSlopeStart = 0.12f;
    sea.crestAerationSlopeFull = 0.32f;
    sea.crestAerationHeightStart = 0.045f;
    sea.crestAerationHeightFull = 0.22f;
    sea.crestAerationScale = 0.92f;
    sea.aerationDepthScale = 0.85f;
    return sea;
}

void OpenWaterWaveSurface::AddWave(const WaveComponent& wave) {
    if (wave.amplitude <= 0.0f || wave.wavelength <= 0.01f) {
        return;
    }

    WaveComponent clean = wave;
    clean.direction = HorizontalDirectionOrForward(wave.direction);
    clean.steepness = Clamp(wave.steepness, 0.0f, 1.0f);
    clean.crestSharpness = Clamp(wave.crestSharpness, 0.0f, 1.0f);
    waves_.push_back(clean);
}

void OpenWaterWaveSurface::BuildWindSea(const WindSeaPreset& preset) {
    ClearWaves();

    const int count = std::max(preset.componentCount, 1);
    const Vec3 wind = HorizontalDirectionOrForward(preset.windDirection);
    const float windSpeed = std::max(preset.windSpeed, 0.5f);
    windVelocity_ = wind * windSpeed;

    // A compact fetch-limited wind sea. The peak wavelength scales with U^2/g,
    // then components are distributed over logarithmic wavelength bands and
    // normalized so sum(a^2)/2 matches (Hs/4)^2. That gives predictable sea-state
    // energy for physics tests while keeping the runtime water sampler simple.
    const float peakWavelengthScale = std::max(preset.peakWavelengthScale, 0.05f);
    const float peakWavelength = Clamp(
        (windSpeed * windSpeed) / std::max(gravity_, 0.01f) * peakWavelengthScale,
        3.0f,
        180.0f);
    const float targetVariance =
        std::pow(std::max(preset.significantWaveHeight, 0.0f) * 0.25f, 2.0f);
    const float shortWaveFraction = Clamp(preset.shortWaveFraction, 0.0f, 0.9f);
    const float spreadRadians = Radians(Clamp(preset.directionalSpreadDegrees, 0.0f, 85.0f));
    const float peakEnhancement = std::max(preset.spectralPeakEnhancement, 1.0f);
    const float crestSharpness = Clamp(preset.crestSharpness, 0.0f, 1.0f);
    crestAerationSlopeStart_ = std::max(preset.crestAerationSlopeStart, 0.0f);
    crestAerationSlopeFull_ =
        std::max(preset.crestAerationSlopeFull, crestAerationSlopeStart_ + 0.01f);
    crestAerationHeightStart_ = std::max(preset.crestAerationHeightStart, 0.0f);
    crestAerationHeightFull_ =
        std::max(preset.crestAerationHeightFull, crestAerationHeightStart_ + 0.01f);
    crestAerationScale_ = std::max(preset.crestAerationScale, 0.0f);
    aerationDepthScale_ = std::max(preset.aerationDepthScale, 0.05f);

    std::uint32_t random = preset.seed == 0 ? 1u : preset.seed;
    if (targetVariance > 0.0f) {
        std::vector<PendingWave> pending;
        pending.reserve(static_cast<std::size_t>(count));
        float totalEnergyWeight = 0.0f;

        for (int i = 0; i < count; ++i) {
            const float u = (static_cast<float>(i) + 0.5f) / static_cast<float>(count);
            const float randomLength = 0.75f + Hash01(random) * 0.5f;
            const float lengthScale = std::pow(2.0f, (u - 0.5f) * 3.2f);
            const bool isShortChop = Hash01(random) < shortWaveFraction;
            const float shortMix = isShortChop ? 0.28f + 0.35f * Hash01(random) : 1.0f;

            WaveComponent wave;
            wave.wavelength = Clamp(peakWavelength * lengthScale * randomLength * shortMix, 0.8f, 220.0f);

            const float shortSpreadBoost = isShortChop ? 1.35f : 1.0f;
            const float centeredRandom =
                (Hash01(random) + Hash01(random) + Hash01(random)) / 3.0f - 0.5f;
            const float angle = centeredRandom * 2.0f * spreadRadians * shortSpreadBoost;
            wave.direction = RotateHorizontal(wind, angle);

            const float spectralWeight = JonswapLikeEnergyWeight(
                wave.wavelength,
                peakWavelength,
                peakEnhancement);
            const float randomEnergy = 0.70f + 0.60f * Hash01(random);
            const float shortChopEnergy = isShortChop ? 0.32f : 1.0f;
            const float energyWeight = spectralWeight * randomEnergy * shortChopEnergy;

            wave.phase = Hash01(random) * 2.0f * Pi;

            pending.push_back(PendingWave{wave, energyWeight});
            totalEnergyWeight += energyWeight;
        }

        if (totalEnergyWeight > 0.0f) {
            for (PendingWave& item : pending) {
                const float varianceShare = targetVariance * item.energyWeight / totalEnergyWeight;
                item.wave.amplitude = std::sqrt(std::max(2.0f * varianceShare, 0.0f));

                const float waveNumber = 2.0f * Pi / std::max(item.wave.wavelength, 0.01f);
                const float spectralShare = item.energyWeight / totalEnergyWeight;
                const float relativeEnergy =
                    Saturate(std::sqrt(spectralShare * static_cast<float>(count)));
                const float steepnessFromSpectrum = 0.20f + 0.55f * relativeEnergy;
                const float steepnessFromGeometry =
                    item.wave.amplitude * waveNumber > 1.0e-4f
                        ? 0.40f / (item.wave.amplitude * waveNumber)
                        : 1.0f;
                item.wave.steepness = Clamp(
                    std::min(steepnessFromSpectrum, steepnessFromGeometry),
                    0.08f,
                    0.95f);
                item.wave.crestSharpness = Clamp(
                    crestSharpness * (0.55f + 0.45f * item.wave.steepness),
                    0.0f,
                    1.0f);
                AddWave(item.wave);
            }
        }
    }

    const int swellCount = std::max(preset.swellComponentCount, 0);
    const float swellVariance =
        std::pow(std::max(preset.swellHeight, 0.0f) * 0.25f, 2.0f);
    if (swellVariance <= 0.0f || swellCount == 0) {
        return;
    }

    const Vec3 swellDirection = HorizontalDirectionOrForward(preset.swellDirection);
    const float swellWavelength = Clamp(preset.swellWavelength, 3.0f, 400.0f);
    const float swellSpreadRadians =
        Radians(Clamp(preset.swellDirectionalSpreadDegrees, 0.0f, 45.0f));
    const float swellSteepness = Clamp(preset.swellSteepness, 0.05f, 0.95f);
    const float swellCrestSharpness = Clamp(preset.swellCrestSharpness, 0.0f, 1.0f);

    std::vector<PendingWave> swellPending;
    swellPending.reserve(static_cast<std::size_t>(swellCount));
    float totalSwellWeight = 0.0f;

    for (int i = 0; i < swellCount; ++i) {
        const float u = (static_cast<float>(i) + 0.5f) / static_cast<float>(swellCount);
        const float randomLength = 0.86f + 0.28f * Hash01(random);
        const float lengthScale = std::pow(2.0f, (u - 0.5f) * 0.55f);

        WaveComponent wave;
        wave.wavelength = Clamp(swellWavelength * lengthScale * randomLength, 3.0f, 420.0f);
        const float centeredRandom =
            (Hash01(random) + Hash01(random) + Hash01(random)) / 3.0f - 0.5f;
        wave.direction = RotateHorizontal(swellDirection, centeredRandom * 2.0f * swellSpreadRadians);
        wave.phase = Hash01(random) * 2.0f * Pi;

        const float logRatio =
            std::log(std::max(wave.wavelength, 0.01f) / std::max(swellWavelength, 0.01f));
        const float spectralWeight =
            std::exp(-0.5f * logRatio * logRatio / (0.35f * 0.35f));
        const float randomEnergy = 0.80f + 0.40f * Hash01(random);
        const float energyWeight = spectralWeight * randomEnergy;
        swellPending.push_back(PendingWave{wave, energyWeight});
        totalSwellWeight += energyWeight;
    }

    if (totalSwellWeight <= 0.0f) {
        return;
    }

    for (PendingWave& item : swellPending) {
        const float varianceShare = swellVariance * item.energyWeight / totalSwellWeight;
        item.wave.amplitude = std::sqrt(std::max(2.0f * varianceShare, 0.0f));
        const float waveNumber = 2.0f * Pi / std::max(item.wave.wavelength, 0.01f);
        const float steepnessFromGeometry =
            item.wave.amplitude * waveNumber > 1.0e-4f
                ? 0.55f / (item.wave.amplitude * waveNumber)
                : 1.0f;
        item.wave.steepness =
            Clamp(std::min(swellSteepness, steepnessFromGeometry), 0.05f, 0.95f);
        item.wave.crestSharpness = swellCrestSharpness;
        AddWave(item.wave);
    }
}

WaterSample OpenWaterWaveSurface::Sample(const Vec3& worldPosition) const {
    return SampleFiltered(worldPosition, 0.0f);
}

WaterSample OpenWaterWaveSurface::SampleFiltered(
    const Vec3& worldPosition,
    float minWavelengthMeters) const {
    const bool trackStats = sampleStatsEnabled_;
    if (trackStats) {
        ++sampleStats_.sampleCount;
    }

    float height = meanHeight_;
    float dhdx = 0.0f;
    float dhdz = 0.0f;
    float surfaceAeration = 0.0f;

    for (const WaveComponent& wave : waves_) {
        if (wave.wavelength < minWavelengthMeters) {
            continue;
        }
        if (trackStats) {
            ++sampleStats_.waveHeightEvaluations;
        }

        const Vec3 direction = HorizontalDirectionOrForward(wave.direction);
        const float waveNumber = 2.0f * Pi / std::max(wave.wavelength, 0.01f);
        const float omega = DeepWaterAngularFrequency(gravity_, waveNumber);
        const float theta =
            waveNumber * (direction.x * worldPosition.x + direction.z * worldPosition.z) -
            omega * timeSeconds_ +
            wave.phase;
        const float s = std::sin(theta);
        const float c = std::cos(theta);
        const float effectiveAmplitude = wave.amplitude * wave.steepness;
        const float shapeAmplitude = SecondOrderShapeAmplitude(wave, waveNumber);
        const float sin2 = std::sin(2.0f * theta);
        const float cos2 = std::cos(2.0f * theta);
        const float effectiveShapeAmplitude = shapeAmplitude * wave.steepness;

        height += wave.amplitude * s - shapeAmplitude * cos2;
        const float slopeAmplitude =
            effectiveAmplitude * waveNumber * c +
            2.0f * effectiveShapeAmplitude * waveNumber * sin2;
        dhdx += slopeAmplitude * direction.x;
        dhdz += slopeAmplitude * direction.z;

        // Lightweight whitewater/aeration cue for physics. Deep-water waves
        // start to break when crest steepness gets high; this is not a visual
        // foam solver, just a bounded scalar for reduced density/prop bite near
        // steep crests.
        const float localSteepness = effectiveAmplitude * waveNumber;
        const float steepCrestBlend =
            SmoothStep(0.20f, 0.40f, localSteepness) *
            SmoothStep(0.35f, 0.95f, s);
        surfaceAeration =
            1.0f - (1.0f - Saturate(surfaceAeration)) * (1.0f - Saturate(steepCrestBlend));
    }

    for (const WakePulse& wake : wakePulses_) {
        if (wake.wavelength < minWavelengthMeters) {
            continue;
        }
        float along = 0.0f;
        float cross = 0.0f;
        if (trackStats) {
            ++sampleStats_.wakeEnvelopeTests;
        }
        const float envelope = WakeEnvelope(wake, worldPosition, along, cross);
        if (envelope <= 1.0e-5f) {
            continue;
        }
        if (trackStats) {
            ++sampleStats_.wakeHeightContributions;
        }

        const Vec3 direction = HorizontalDirectionOrForward(wake.direction);
        const Vec3 right = HorizontalRightFromDirection(direction);
        const float waveNumber = 2.0f * Pi / std::max(wake.wavelength, 0.01f);
        const float theta = waveNumber * along - DeepWaterAngularFrequency(gravity_, waveNumber) * wake.age + wake.phase;
        const float s = std::sin(theta);
        const float c = std::cos(theta);
        const float sin2 = std::sin(2.0f * theta);
        const float cos2 = std::cos(2.0f * theta);
        const float shapeAmplitude = std::min(
            0.5f * Saturate(wake.crestSharpness) * waveNumber * wake.amplitude * wake.amplitude,
            wake.amplitude * 0.30f);
        const float localHeight = wake.amplitude * s - shapeAmplitude * cos2;
        const float effectiveAmplitude = wake.amplitude * wake.steepness;
        const float effectiveShapeAmplitude = shapeAmplitude * wake.steepness;
        const float phaseSlope =
            envelope *
            (effectiveAmplitude * waveNumber * c +
             2.0f * effectiveShapeAmplitude * waveNumber * sin2);
        const float halfWidth = std::max(wake.halfWidth, 0.05f);
        const float crossEnvelopeSlope = envelope * (-cross / (halfWidth * halfWidth));
        const Vec3 gradient =
            direction * phaseSlope +
            right * (localHeight * crossEnvelopeSlope);

        height += localHeight * envelope;
        dhdx += gradient.x;
        dhdz += gradient.z;

        const float wakeAeration =
            SmoothStep(0.015f, 0.11f, wake.amplitude * envelope) *
            SmoothStep(0.30f, 0.95f, s) *
            0.55f;
        surfaceAeration =
            1.0f - (1.0f - Saturate(surfaceAeration)) * (1.0f - Saturate(wakeAeration));
    }

    const float aggregateSlope = std::sqrt(dhdx * dhdx + dhdz * dhdz);
    const float crestHeight = std::max(height - meanHeight_, 0.0f);
    const float aggregateCrestBlend =
        SmoothStep(crestAerationSlopeStart_, crestAerationSlopeFull_, aggregateSlope) *
        SmoothStep(crestAerationHeightStart_, crestAerationHeightFull_, crestHeight) *
        crestAerationScale_;
    surfaceAeration =
        1.0f -
        (1.0f - Saturate(surfaceAeration)) *
            (1.0f - Saturate(aggregateCrestBlend));

    Vec3 velocity = currentVelocity_;
    const float depthBelowSurface = std::max(height - worldPosition.y, 0.0f);
    for (const WaveComponent& wave : waves_) {
        if (wave.wavelength < minWavelengthMeters) {
            continue;
        }
        if (trackStats) {
            ++sampleStats_.waveVelocityEvaluations;
        }

        const Vec3 direction = HorizontalDirectionOrForward(wave.direction);
        const float waveNumber = 2.0f * Pi / std::max(wave.wavelength, 0.01f);
        const float omega = DeepWaterAngularFrequency(gravity_, waveNumber);
        const float theta =
            waveNumber * (direction.x * worldPosition.x + direction.z * worldPosition.z) -
            omega * timeSeconds_ +
            wave.phase;
        const float s = std::sin(theta);
        const float c = std::cos(theta);
        const float effectiveAmplitude = wave.amplitude * wave.steepness;
        const float depthAttenuation = std::exp(-waveNumber * depthBelowSurface);
        const float shapeAmplitude = SecondOrderShapeAmplitude(wave, waveNumber);
        const float effectiveShapeAmplitude = shapeAmplitude * wave.steepness;
        const float sin2 = std::sin(2.0f * theta);
        const float cos2 = std::cos(2.0f * theta);
        const float secondOrderAttenuation = std::exp(-2.0f * waveNumber * depthBelowSurface);

        // Linear deep-water orbital velocity decays exponentially with depth:
        // exp(-k * depth). This matters for hull panels, rudders, and props
        // below the surface; otherwise deep submerged points get unrealistically
        // shoved around by short surface chop.
        velocity += direction * (effectiveAmplitude * omega * c * depthAttenuation);
        velocity.y += effectiveAmplitude * omega * s * depthAttenuation;
        velocity += direction * (2.0f * effectiveShapeAmplitude * omega * sin2 * secondOrderAttenuation);
        velocity.y += -2.0f * effectiveShapeAmplitude * omega * cos2 * secondOrderAttenuation;
    }

    for (const WakePulse& wake : wakePulses_) {
        if (wake.wavelength < minWavelengthMeters) {
            continue;
        }
        float along = 0.0f;
        float cross = 0.0f;
        if (trackStats) {
            ++sampleStats_.wakeEnvelopeTests;
        }
        const float envelope = WakeEnvelope(wake, worldPosition, along, cross);
        if (envelope <= 1.0e-5f) {
            continue;
        }
        if (trackStats) {
            ++sampleStats_.wakeVelocityContributions;
        }

        const Vec3 direction = HorizontalDirectionOrForward(wake.direction);
        const float waveNumber = 2.0f * Pi / std::max(wake.wavelength, 0.01f);
        const float omega = DeepWaterAngularFrequency(gravity_, waveNumber);
        const float theta = waveNumber * along - omega * wake.age + wake.phase;
        const float s = std::sin(theta);
        const float c = std::cos(theta);
        const float sin2 = std::sin(2.0f * theta);
        const float cos2 = std::cos(2.0f * theta);
        const float effectiveAmplitude = wake.amplitude * wake.steepness;
        const float shapeAmplitude = std::min(
            0.5f * Saturate(wake.crestSharpness) * waveNumber * wake.amplitude * wake.amplitude,
            wake.amplitude * 0.30f);
        const float effectiveShapeAmplitude = shapeAmplitude * wake.steepness;
        const float depthAttenuation = std::exp(-waveNumber * depthBelowSurface);
        const float secondOrderAttenuation = std::exp(-2.0f * waveNumber * depthBelowSurface);

        velocity += direction * (envelope * effectiveAmplitude * omega * c * depthAttenuation);
        velocity.y += envelope * effectiveAmplitude * omega * s * depthAttenuation;
        velocity += direction * (envelope * 2.0f * effectiveShapeAmplitude * omega * sin2 * secondOrderAttenuation);
        velocity.y += envelope * -2.0f * effectiveShapeAmplitude * omega * cos2 * secondOrderAttenuation;
    }

    WaterSample sample;
    sample.height = height;
    sample.normal = NormalizeOr(Vec3(-dhdx, 1.0f, -dhdz), Vec3::Up());
    sample.velocity = velocity;
    sample.windVelocity = windVelocity_;
    sample.aeration =
        Saturate(surfaceAeration * std::exp(-depthBelowSurface / aerationDepthScale_));
    return sample;
}

} // namespace BoatPhysics
