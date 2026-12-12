#include "BoatPhysics/BoatVisualContact.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace BoatPhysics {
namespace {

constexpr float kGeometryEpsilon = 1.0e-5f;
constexpr float kFullContactDepth = 0.12f;

struct SectionSegment {
    Vec3 a;
    Vec3 b;
};

void AddPlaneIntersection(
    const Vec3& a,
    const Vec3& b,
    float z,
    std::vector<Vec3>& intersections) {
    const float da = a.z - z;
    const float db = b.z - z;
    auto addUnique = [&](Vec3 point) {
        point.z = z;
        for (const Vec3& existing : intersections) {
            if (LengthSquared(existing - point) < kGeometryEpsilon * kGeometryEpsilon) {
                return;
            }
        }
        intersections.push_back(point);
    };
    if (std::abs(da) <= kGeometryEpsilon) {
        addUnique(a);
    }
    if (std::abs(db) <= kGeometryEpsilon) {
        addUnique(b);
    }
    if ((da < 0.0f && db > 0.0f) || (da > 0.0f && db < 0.0f)) {
        addUnique(a + (b - a) * (da / (da - db)));
    }
}

float SegmentDistanceSquared(const Vec3& point, const Vec3& a, const Vec3& b) {
    const Vec3 delta = b - a;
    const float lengthSquared = LengthSquared(delta);
    const float fraction = lengthSquared > 1.0e-12f
        ? Saturate(Dot(point - a, delta) / lengthSquared)
        : 0.0f;
    return LengthSquared(point - (a + delta * fraction));
}

// Preserve the keel, chines and upper side endpoints before adding flatter
// spans. Selection is based on geometric error, not vertex density in the GLB.
std::vector<Vec3> SimplifyProfile(const std::vector<Vec3>& points) {
    if (points.size() <= BoatVisualContactSampler::PointsPerSection) {
        return points;
    }
    std::vector<std::size_t> selected{0, points.size() - 1};
    while (selected.size() < BoatVisualContactSampler::PointsPerSection) {
        float greatestError = -1.0f;
        std::size_t chosen = 0;
        for (std::size_t interval = 0; interval + 1 < selected.size(); ++interval) {
            const std::size_t begin = selected[interval];
            const std::size_t end = selected[interval + 1];
            for (std::size_t i = begin + 1; i < end; ++i) {
                const float error = SegmentDistanceSquared(points[i], points[begin], points[end]);
                if (error > greatestError) {
                    greatestError = error;
                    chosen = i;
                }
            }
        }
        if (greatestError < 0.0f) {
            break;
        }
        if (greatestError < 1.0e-8f) {
            // Once the shape is represented, spend the remaining probe budget
            // on even water sampling. Numerical ties on a straight V-bottom
            // must not cluster all probes near one chine or the keel.
            float longestSpan = -1.0f;
            for (std::size_t interval = 0; interval + 1 < selected.size(); ++interval) {
                const std::size_t begin = selected[interval];
                const std::size_t end = selected[interval + 1];
                if (end <= begin + 1) {
                    continue;
                }
                const float span = LengthSquared(points[end] - points[begin]);
                if (span > longestSpan) {
                    longestSpan = span;
                    const Vec3 midpoint = (points[begin] + points[end]) * 0.5f;
                    float nearestMidpoint = std::numeric_limits<float>::max();
                    for (std::size_t i = begin + 1; i < end; ++i) {
                        const float distance = LengthSquared(points[i] - midpoint);
                        if (distance < nearestMidpoint) {
                            nearestMidpoint = distance;
                            chosen = i;
                        }
                    }
                }
            }
        }
        selected.insert(std::lower_bound(selected.begin(), selected.end(), chosen), chosen);
    }
    std::vector<Vec3> result;
    result.reserve(selected.size());
    for (std::size_t index : selected) {
        result.push_back(points[index]);
    }
    return result;
}

struct ContactPoint {
    Vec3 world;
    float depth = 0.0f;
};

struct RootCandidate {
    bool valid = false;
    ContactPoint a;
    ContactPoint b;
    Vec3 position;
    float strength = 0.0f;
};

Vec3 IntersectWater(const ContactPoint& a, const ContactPoint& b) {
    const float denominator = a.depth - b.depth;
    const float fraction = std::abs(denominator) > 1.0e-8f
        ? Saturate(a.depth / denominator)
        : 0.0f;
    return a.world + (b.world - a.world) * fraction;
}

} // namespace

bool BoatVisualContactSampler::Build(
    const std::vector<Vec3>& localPositions,
    const std::vector<std::uint32_t>& triangleIndices) {
    valid_ = false;
    sections_ = {};
    if (localPositions.empty() || triangleIndices.size() < 3) {
        return false;
    }
    float minZ = std::numeric_limits<float>::max();
    float maxZ = -std::numeric_limits<float>::max();
    for (const Vec3& position : localPositions) {
        if (!IsFinite(position)) {
            return false;
        }
        minZ = std::min(minZ, position.z);
        maxZ = std::max(maxZ, position.z);
    }
    if (maxZ - minZ < 0.1f || triangleIndices.size() % 3 != 0) {
        return false;
    }
    for (std::uint32_t index : triangleIndices) {
        if (index >= localPositions.size()) {
            return false;
        }
    }

    std::size_t usableSections = 0;
    for (std::size_t sectionIndex = 0; sectionIndex < SectionCount; ++sectionIndex) {
        Section& section = sections_[sectionIndex];
        section.fractionFromStern = static_cast<float>(sectionIndex) / (SectionCount - 1);
        // A tiny inset avoids an arbitrary coplanar transom/deck triangulation
        // determining the endpoint profile.
        const float fraction = Clamp(section.fractionFromStern, 0.0001f, 0.9999f);
        const float z = minZ + (maxZ - minZ) * fraction;
        std::vector<SectionSegment> segments;
        for (std::size_t i = 0; i < triangleIndices.size(); i += 3) {
            const Vec3& a = localPositions[triangleIndices[i]];
            const Vec3& b = localPositions[triangleIndices[i + 1]];
            const Vec3& c = localPositions[triangleIndices[i + 2]];
            if (z < std::min({a.z, b.z, c.z}) - kGeometryEpsilon ||
                z > std::max({a.z, b.z, c.z}) + kGeometryEpsilon) {
                continue;
            }
            std::vector<Vec3> intersections;
            intersections.reserve(3);
            AddPlaneIntersection(a, b, z, intersections);
            AddPlaneIntersection(b, c, z, intersections);
            AddPlaneIntersection(c, a, z, intersections);
            if (intersections.size() == 2) {
                segments.push_back({intersections[0], intersections[1]});
            } else if (intersections.size() == 3) {
                segments.push_back({intersections[0], intersections[1]});
                segments.push_back({intersections[1], intersections[2]});
                segments.push_back({intersections[2], intersections[0]});
            }
        }
        if (segments.empty()) {
            continue;
        }

        float minX = std::numeric_limits<float>::max();
        float maxX = -std::numeric_limits<float>::max();
        for (const SectionSegment& segment : segments) {
            minX = std::min({minX, segment.a.x, segment.b.x});
            maxX = std::max({maxX, segment.a.x, segment.b.x});
        }
        if (maxX - minX <= kGeometryEpsilon) {
            continue;
        }

        // Only the lowest exterior at a given lateral coordinate can make a
        // lower-hull contact. Cabin/deck tessellation cannot move this envelope.
        // Retain upper side endpoints to bracket waterline crossings on steep
        // hull sides instead of projecting a submerged chine onto empty space.
        std::vector<Vec3> denseProfile;
        constexpr std::size_t denseSamples = 65;
        float portUpper = -std::numeric_limits<float>::max();
        float starboardUpper = portUpper;
        for (std::size_t xIndex = 0; xIndex < denseSamples; ++xIndex) {
            const float x = minX + (maxX - minX) * static_cast<float>(xIndex) / (denseSamples - 1);
            float bottom = std::numeric_limits<float>::max();
            float top = -std::numeric_limits<float>::max();
            for (const SectionSegment& segment : segments) {
                if (x < std::min(segment.a.x, segment.b.x) - kGeometryEpsilon ||
                    x > std::max(segment.a.x, segment.b.x) + kGeometryEpsilon) {
                    continue;
                }
                const float dx = segment.b.x - segment.a.x;
                if (std::abs(dx) < kGeometryEpsilon) {
                    bottom = std::min({bottom, segment.a.y, segment.b.y});
                    top = std::max({top, segment.a.y, segment.b.y});
                } else {
                    const float t = Saturate((x - segment.a.x) / dx);
                    const float y = segment.a.y + (segment.b.y - segment.a.y) * t;
                    bottom = std::min(bottom, y);
                    top = std::max(top, y);
                }
            }
            if (bottom == std::numeric_limits<float>::max()) {
                // Disconnected geometry must not be bridged through open air.
                denseProfile.clear();
                break;
            }
            if (xIndex == 0) {
                portUpper = top;
            }
            if (xIndex + 1 == denseSamples) {
                starboardUpper = top;
            }
            denseProfile.push_back(Vec3(x, bottom, z));
        }
        if (denseProfile.empty()) {
            continue;
        }
        if (portUpper > denseProfile.front().y + kGeometryEpsilon) {
            denseProfile.insert(denseProfile.begin(), Vec3(minX, portUpper, z));
        }
        if (starboardUpper > denseProfile.back().y + kGeometryEpsilon) {
            denseProfile.push_back(Vec3(maxX, starboardUpper, z));
        }
        section.points = SimplifyProfile(denseProfile);
        ++usableSections;
    }
    valid_ = usableSections >= 3;
    return valid_;
}

BoatVisualHullContact BoatVisualContactSampler::Sample(
    const RigidBodyState& body,
    const IWaterSurface& water,
    const Vec3& visualLocalOffset,
    float visualPitchOffsetRadians) const {
    BoatVisualHullContact result;
    result.valid = valid_;
    if (!valid_) {
        return result;
    }
    const Quat visualPitch = Quat::FromAxisAngle(Vec3::Right(), visualPitchOffsetRadians);
    auto transform = [&](const Vec3& local) {
        return body.position + body.orientation.Rotate(visualPitch.Rotate(local) + visualLocalOffset);
    };
    auto samplePoint = [&](const Vec3& world) {
        ++result.waterSampleCount;
        const float height = water.Sample(world).height;
        return ContactPoint{world, std::isfinite(height) ? height - world.y : -1.0f};
    };

    RootCandidate portRoot;
    RootCandidate starboardRoot;
    Vec3 sternCenter;
    Vec3 bowCenter;
    bool haveContact = false;
    bool connectedRunEnded = false;
    float zoneMaximum[3]{};
    float zoneSum[3]{};
    std::size_t zoneCount[3]{};

    for (const Section& section : sections_) {
        if (section.points.empty()) {
            if (haveContact) {
                connectedRunEnded = true;
            }
            continue;
        }
        std::array<ContactPoint, PointsPerSection> points;
        float maximumDepth = 0.0f;
        float portDepth = 0.0f;
        float starboardDepth = 0.0f;
        const float centerX = (section.points.front().x + section.points.back().x) * 0.5f;
        std::size_t deepestIndex = 0;
        for (std::size_t i = 0; i < section.points.size(); ++i) {
            points[i] = samplePoint(transform(section.points[i]));
            if (points[i].depth > maximumDepth) {
                maximumDepth = points[i].depth;
                deepestIndex = i;
            }
            if (section.points[i].x <= centerX + kGeometryEpsilon) {
                portDepth = std::max(portDepth, points[i].depth);
            }
            if (section.points[i].x >= centerX - kGeometryEpsilon) {
                starboardDepth = std::max(starboardDepth, points[i].depth);
            }
        }
        // The GLB keel need not land exactly at x=0. Include the interpolated
        // center depth so a slightly off-center keel cannot disable one side.
        for (std::size_t i = 0; i + 1 < section.points.size(); ++i) {
            const float dx = section.points[i + 1].x - section.points[i].x;
            if (dx > kGeometryEpsilon && section.points[i].x <= centerX &&
                section.points[i + 1].x >= centerX) {
                const float t = (centerX - section.points[i].x) / dx;
                const float centerDepth = points[i].depth + (points[i + 1].depth - points[i].depth) * t;
                portDepth = std::max(portDepth, centerDepth);
                starboardDepth = std::max(starboardDepth, centerDepth);
            }
        }
        const float contact = SmoothStep(0.0f, kFullContactDepth, maximumDepth);
        const int zone = section.fractionFromStern < 0.40f ? 0
            : (section.fractionFromStern < 0.72f ? 1 : 2);
        zoneMaximum[zone] = std::max(zoneMaximum[zone], contact);
        zoneSum[zone] += contact;
        ++zoneCount[zone];
        if (maximumDepth <= 0.0f) {
            if (haveContact) {
                connectedRunEnded = true;
            }
            continue;
        }

        RootCandidate rowPort;
        RootCandidate rowStarboard;
        for (std::size_t i = 0; i + 1 < section.points.size(); ++i) {
            const ContactPoint& a = points[i];
            const ContactPoint& b = points[i + 1];
            if ((a.depth >= 0.0f) == (b.depth >= 0.0f)) {
                continue;
            }
            const Vec3 position = IntersectWater(a, b);
            const float t = Saturate(a.depth / (a.depth - b.depth));
            const float localX = section.points[i].x + (section.points[i + 1].x - section.points[i].x) * t;
            RootCandidate candidate{true, a, b, position, contact};
            if (localX <= centerX) {
                if (!rowPort.valid) {
                    rowPort = candidate;
                }
            } else {
                rowStarboard = candidate;
            }
        }
        // A fully submerged profile has no surface launch boundary. Keep its
        // contact weight, but do not manufacture spray by raising its bottom.
        Vec3 rowCenter = points[deepestIndex].world;
        if (rowPort.valid && rowStarboard.valid) {
            rowCenter = (rowPort.position + rowStarboard.position) * 0.5f;
        } else if (rowPort.valid) {
            rowCenter = rowPort.position;
        } else if (rowStarboard.valid) {
            rowCenter = rowStarboard.position;
        }
        if (!haveContact) {
            sternCenter = rowCenter;
        }
        bowCenter = rowCenter;
        haveContact = true;

        // Main running spray follows the forward edge of the continuous wet
        // region behind the boat. An isolated bow slap gets fore contact and a
        // bow position, but cannot pull the running spray root up to the bow.
        if (!connectedRunEnded) {
            if (rowPort.valid && portDepth > 0.0f) {
                rowPort.strength = SmoothStep(0.0f, kFullContactDepth, portDepth);
                if (!portRoot.valid || rowPort.strength >= 0.08f) {
                    portRoot = rowPort;
                }
            }
            if (rowStarboard.valid && starboardDepth > 0.0f) {
                rowStarboard.strength = SmoothStep(0.0f, kFullContactDepth, starboardDepth);
                if (!starboardRoot.valid || rowStarboard.strength >= 0.08f) {
                    starboardRoot = rowStarboard;
                }
            }
        }
    }
    auto zoneWeight = [&](int zone) {
        const float mean = zoneCount[zone] > 0
            ? zoneSum[zone] / static_cast<float>(zoneCount[zone]) : 0.0f;
        return Saturate(zoneMaximum[zone] * 0.72f + mean * 0.28f);
    };
    result.aft = zoneWeight(0);
    result.mid = zoneWeight(1);
    result.fore = zoneWeight(2);
    result.total = std::max({result.aft, result.mid, result.fore});

    auto refineRoot = [&](RootCandidate candidate) {
        // Four bounded samples refine the water crossing along the cached hull
        // edge; wave curvature cannot move the root into a dry bounding box.
        for (int i = 0; i < 4; ++i) {
            const ContactPoint point = samplePoint(IntersectWater(candidate.a, candidate.b));
            candidate.position = point.world;
            if (std::abs(point.depth) < 1.0e-4f) {
                break;
            }
            if ((candidate.a.depth >= 0.0f) == (point.depth >= 0.0f)) {
                candidate.a = point;
            } else {
                candidate.b = point;
            }
        }
        return candidate.position;
    };
    if (portRoot.valid) {
        result.port = portRoot.strength;
        result.portRootWorld = refineRoot(portRoot);
    }
    if (starboardRoot.valid) {
        result.starboard = starboardRoot.strength;
        result.starboardRootWorld = refineRoot(starboardRoot);
    }
    if (haveContact) {
        // Centers are between the measured side boundaries. They are wake
        // attachment positions, not additional hull-intersection claims.
        const ContactPoint stern = samplePoint(sternCenter);
        const ContactPoint bow = samplePoint(bowCenter);
        result.sternPositionWorld = stern.world + Vec3::Up() * stern.depth;
        result.bowPositionWorld = bow.world + Vec3::Up() * bow.depth;
    }
    return result;
}

} // namespace BoatPhysics
