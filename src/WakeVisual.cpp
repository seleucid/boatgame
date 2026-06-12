#include "BoatPhysics/WakeVisual.h"

#include <algorithm>
#include <cmath>

namespace BoatPhysics {
namespace {

Vec3 WakeVisualDirection(const WakePulse& wake) {
    return NormalizeOr(ProjectOnPlane(wake.direction, Vec3::Up()), Vec3::Forward());
}

Vec3 WakeVisualRight(const WakePulse& wake) {
    return NormalizeOr(Cross(Vec3::Up(), WakeVisualDirection(wake)), Vec3::Right());
}

float WakeVisualEnvelope(const WakePulse& wake, float along) {
    if (along < 0.0f || along > wake.length || wake.age >= wake.lifetime) {
        return 0.0f;
    }

    const float leadingFade = SmoothStep(0.0f, std::max(wake.wavelength * 0.50f, 0.10f), along);
    const float tailFade = 1.0f - SmoothStep(wake.length * 0.72f, wake.length, along);
    const float ageFade = 1.0f - SmoothStep(wake.lifetime * 0.72f, wake.lifetime, wake.age);
    return Saturate(leadingFade * tailFade * ageFade);
}

} // namespace

std::size_t CollectWakeVisualCrestSegments(
    const OpenWaterWaveSurface& water,
    std::vector<WakeVisualCrestSegment>& outSegments,
    int maxCrestsPerWake,
    bool append) {
    if (!append) {
        outSegments.clear();
    }

    const std::size_t startCount = outSegments.size();
    const int cleanMaxCrests = std::max(maxCrestsPerWake, 1);
    for (const WakePulse& wake : water.GetWakePulses()) {
        if (wake.age >= wake.lifetime ||
            wake.amplitude <= 0.01f ||
            wake.wavelength <= 0.01f ||
            wake.length <= 0.10f ||
            wake.halfWidth <= 0.01f) {
            continue;
        }

        const Vec3 direction = WakeVisualDirection(wake);
        const Vec3 right = WakeVisualRight(wake);
        const float waveNumber = 2.0f * Pi / wake.wavelength;
        const float omega = std::sqrt(std::max(water.GetGravity() * waveNumber, 0.0f));
        const float base = Pi * 0.5f - wake.phase + omega * wake.age;
        const int first = static_cast<int>(std::ceil((-base) / (2.0f * Pi)));
        const int last = static_cast<int>(std::floor((waveNumber * wake.length - base) / (2.0f * Pi)));
        if (last < first) {
            continue;
        }

        const int crestCount = last - first + 1;
        const int stride = std::max(1, (crestCount + cleanMaxCrests - 1) / cleanMaxCrests);
        for (int n = first; n <= last; n += stride) {
            const float along = (base + 2.0f * Pi * static_cast<float>(n)) / waveNumber;
            const float envelope = WakeVisualEnvelope(wake, along);
            const float strength =
                envelope *
                SmoothStep(0.012f, 0.10f, wake.amplitude) *
                (1.0f - SmoothStep(wake.length * 0.88f, wake.length, along));
            if (strength <= 0.025f) {
                continue;
            }

            const float span = wake.halfWidth * (1.25f + 1.25f * strength);
            Vec3 center = wake.origin + direction * along;
            const WaterSample sample = water.Sample(center);
            center.y = sample.height + 0.045f;

            WakeVisualCrestSegment segment;
            segment.center = center;
            segment.start = center - right * span;
            segment.end = center + right * span;
            segment.strength = strength;
            outSegments.push_back(segment);
        }
    }

    return outSegments.size() - startCount;
}

} // namespace BoatPhysics
