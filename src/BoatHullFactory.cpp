#include "BoatPhysics/BoatHullFactory.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace BoatPhysics {
namespace {

float SmoothBow(float u) {
    return SmoothStep(0.55f, 1.0f, u);
}

void AddTriangle(HullMesh& mesh, std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    mesh.indices.push_back(a);
    mesh.indices.push_back(b);
    mesh.indices.push_back(c);
}

void AddQuad(HullMesh& mesh, std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) {
    AddTriangle(mesh, a, b, c);
    AddTriangle(mesh, a, c, d);
}

bool IsLineType(const std::string& line, char type) {
    return line.size() >= 2 &&
        line[0] == type &&
        (line[1] == ' ' || line[1] == '\t');
}

bool ParseObjVertex(const std::string& line, Vec3& outVertex) {
    std::istringstream stream(line.substr(1));
    stream >> outVertex.x >> outVertex.y >> outVertex.z;
    return !stream.fail() && IsFinite(outVertex);
}

bool ParseObjFaceIndex(const std::string& token, std::size_t vertexCount, std::uint32_t& outIndex) {
    if (token.empty() || vertexCount == 0) {
        return false;
    }

    char* end = nullptr;
    const long rawIndex = std::strtol(token.c_str(), &end, 10);
    if (end == token.c_str() || rawIndex == 0) {
        return false;
    }

    const long resolvedIndex = rawIndex > 0
        ? rawIndex - 1
        : static_cast<long>(vertexCount) + rawIndex;
    if (resolvedIndex < 0 || static_cast<std::size_t>(resolvedIndex) >= vertexCount) {
        return false;
    }

    outIndex = static_cast<std::uint32_t>(resolvedIndex);
    return true;
}

Vec3 BoundsCenter(const std::vector<Vec3>& vertices) {
    Vec3 minBounds(
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max());
    Vec3 maxBounds(
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max(),
        -std::numeric_limits<float>::max());

    for (const Vec3& vertex : vertices) {
        minBounds.x = std::min(minBounds.x, vertex.x);
        minBounds.y = std::min(minBounds.y, vertex.y);
        minBounds.z = std::min(minBounds.z, vertex.z);
        maxBounds.x = std::max(maxBounds.x, vertex.x);
        maxBounds.y = std::max(maxBounds.y, vertex.y);
        maxBounds.z = std::max(maxBounds.z, vertex.z);
    }

    return (minBounds + maxBounds) * 0.5f;
}

} // namespace

HullMesh MakePlaningMonohullHull(const PlaningHullDimensions& dimensions) {
    HullMesh mesh;

    const int segments = std::max(dimensions.longitudinalSegments, 3);
    const int sectionCount = segments + 1;
    const float halfLength = dimensions.length * 0.5f;
    const float halfBeam = dimensions.beam * 0.5f;
    const float deadriseRadians = Radians(dimensions.deadriseDegrees);

    mesh.vertices.reserve(static_cast<std::size_t>(sectionCount * 5));
    mesh.indices.reserve(static_cast<std::size_t>(segments * 10 * 3));

    auto vertexIndex = [](int section, int point) {
        return static_cast<std::uint32_t>(section * 5 + point);
    };

    for (int i = 0; i < sectionCount; ++i) {
        const float u = static_cast<float>(i) / static_cast<float>(segments);
        const float z = -halfLength + dimensions.length * u;
        const float bow = SmoothBow(u);
        const float widthScale = std::max(1.0f - dimensions.bowNarrowing * bow, 0.08f);
        const float chineHalfBeam = halfBeam * widthScale;

        const float chineY = dimensions.transomChineY + 0.22f * bow;
        const float keelDrop = std::tan(deadriseRadians) * chineHalfBeam;
        const float keelY = chineY - keelDrop * (1.0f - dimensions.bowKeelRise * bow);
        const float sheerHalfBeam = chineHalfBeam * (1.02f + 0.08f * (1.0f - bow));
        const float sheerY = dimensions.freeboard + 0.10f * bow;

        mesh.vertices.push_back(Vec3(0.0f, keelY, z));                 // 0 keel
        mesh.vertices.push_back(Vec3(-chineHalfBeam, chineY, z));      // 1 port chine
        mesh.vertices.push_back(Vec3(chineHalfBeam, chineY, z));       // 2 starboard chine
        mesh.vertices.push_back(Vec3(-sheerHalfBeam, sheerY, z));      // 3 port sheer
        mesh.vertices.push_back(Vec3(sheerHalfBeam, sheerY, z));       // 4 starboard sheer
    }

    for (int i = 0; i < segments; ++i) {
        const int j = i + 1;

        const std::uint32_t keel0 = vertexIndex(i, 0);
        const std::uint32_t portChine0 = vertexIndex(i, 1);
        const std::uint32_t starChine0 = vertexIndex(i, 2);
        const std::uint32_t portSheer0 = vertexIndex(i, 3);
        const std::uint32_t starSheer0 = vertexIndex(i, 4);

        const std::uint32_t keel1 = vertexIndex(j, 0);
        const std::uint32_t portChine1 = vertexIndex(j, 1);
        const std::uint32_t starChine1 = vertexIndex(j, 2);
        const std::uint32_t portSheer1 = vertexIndex(j, 3);
        const std::uint32_t starSheer1 = vertexIndex(j, 4);

        AddQuad(mesh, keel0, keel1, portChine1, portChine0);           // port bottom, outward down/left
        AddQuad(mesh, keel0, starChine0, starChine1, keel1);           // starboard bottom, outward down/right
        AddQuad(mesh, portChine0, portChine1, portSheer1, portSheer0); // port side
        AddQuad(mesh, starChine0, starSheer0, starSheer1, starChine1); // starboard side
        AddQuad(mesh, portSheer0, portSheer1, starSheer1, starSheer0); // deck/closure
    }

    // Transom closure, outward -Z.
    AddTriangle(mesh, vertexIndex(0, 0), vertexIndex(0, 1), vertexIndex(0, 2));
    AddTriangle(mesh, vertexIndex(0, 1), vertexIndex(0, 3), vertexIndex(0, 4));
    AddTriangle(mesh, vertexIndex(0, 1), vertexIndex(0, 4), vertexIndex(0, 2));

    // Bow closure, outward +Z.
    const int bow = segments;
    AddTriangle(mesh, vertexIndex(bow, 0), vertexIndex(bow, 2), vertexIndex(bow, 1));
    AddTriangle(mesh, vertexIndex(bow, 1), vertexIndex(bow, 4), vertexIndex(bow, 3));
    AddTriangle(mesh, vertexIndex(bow, 1), vertexIndex(bow, 2), vertexIndex(bow, 4));

    return mesh;
}

HullMesh LoadHullMeshFromObj(const std::filesystem::path& path, const ObjHullLoadOptions& options) {
    HullMesh mesh;

    std::ifstream file(path);
    if (!file) {
        return mesh;
    }

    std::string line;
    std::vector<std::uint32_t> face;
    while (std::getline(file, line)) {
        const std::size_t first = line.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
            continue;
        }
        if (first > 0) {
            line.erase(0, first);
        }

        if (IsLineType(line, 'v')) {
            Vec3 vertex;
            if (ParseObjVertex(line, vertex)) {
                mesh.vertices.push_back(vertex);
            }
            continue;
        }

        if (!IsLineType(line, 'f')) {
            continue;
        }

        face.clear();
        std::istringstream stream(line.substr(1));
        std::string token;
        while (stream >> token) {
            std::uint32_t index = 0;
            if (ParseObjFaceIndex(token, mesh.vertices.size(), index)) {
                face.push_back(index);
            }
        }

        if (face.size() < 3) {
            continue;
        }

        for (std::size_t i = 1; i + 1 < face.size(); ++i) {
            if (options.flipWinding) {
                AddTriangle(mesh, face[0], face[i + 1], face[i]);
            } else {
                AddTriangle(mesh, face[0], face[i], face[i + 1]);
            }
        }
    }

    float scale = options.uniformScale;
    if (!std::isfinite(scale) || std::abs(scale) <= 1.0e-8f) {
        scale = 1.0f;
    }

    for (Vec3& vertex : mesh.vertices) {
        vertex *= scale;
    }

    const Vec3 center = options.centerToBounds && !mesh.vertices.empty()
        ? BoundsCenter(mesh.vertices)
        : Vec3::Zero();
    for (Vec3& vertex : mesh.vertices) {
        vertex = vertex - center + options.translation;
    }

    return mesh;
}

std::vector<PlaningHullSectionGeometry> ExtractPlaningHullSections(const HullMesh& mesh) {
    std::vector<PlaningHullSectionGeometry> sections;
    if (mesh.vertices.size() < 12) {
        return sections;
    }

    float minZ = std::numeric_limits<float>::max();
    float maxZ = -std::numeric_limits<float>::max();
    for (const Vec3& vertex : mesh.vertices) {
        minZ = std::min(minZ, vertex.z);
        maxZ = std::max(maxZ, vertex.z);
    }
    const float length = maxZ - minZ;
    if (!std::isfinite(length) || length < 0.5f) {
        return sections;
    }

    // The staged and procedural hulls are longitudinal section meshes. Merge
    // only nearly coincident Z stations; a dense arbitrary render mesh is
    // intentionally rejected rather than interpreted as hydrodynamic strips.
    const float zTolerance = std::max(length * 1.0e-5f, 1.0e-5f);
    std::vector<float> stationZ;
    stationZ.reserve(mesh.vertices.size());
    for (const Vec3& vertex : mesh.vertices) {
        const auto station = std::find_if(
            stationZ.begin(),
            stationZ.end(),
            [&](float z) { return std::abs(vertex.z - z) <= zTolerance; });
        if (station == stationZ.end()) {
            stationZ.push_back(vertex.z);
        }
    }
    std::sort(stationZ.begin(), stationZ.end());
    if (stationZ.size() < 4 || stationZ.size() > 128) {
        return sections;
    }

    for (float z : stationZ) {
        bool foundKeel = false;
        bool foundPort = false;
        bool foundStarboard = false;
        Vec3 keel;
        Vec3 port;
        Vec3 starboard;
        float keelAbsX = std::numeric_limits<float>::max();
        float portY = std::numeric_limits<float>::max();
        float starboardY = std::numeric_limits<float>::max();

        for (const Vec3& vertex : mesh.vertices) {
            if (std::abs(vertex.z - z) > zTolerance) {
                continue;
            }
            const float absX = std::abs(vertex.x);
            if (!foundKeel || absX < keelAbsX ||
                (std::abs(absX - keelAbsX) <= 1.0e-5f && vertex.y < keel.y)) {
                keel = vertex;
                keelAbsX = absX;
                foundKeel = true;
            }
            if (vertex.x < -0.02f && (!foundPort || vertex.y < portY)) {
                port = vertex;
                portY = vertex.y;
                foundPort = true;
            }
            if (vertex.x > 0.02f && (!foundStarboard || vertex.y < starboardY)) {
                starboard = vertex;
                starboardY = vertex.y;
                foundStarboard = true;
            }
        }

        if (!foundKeel || !foundPort || !foundStarboard) {
            continue;
        }
        const float portWidth = keel.x - port.x;
        const float starboardWidth = starboard.x - keel.x;
        const bool vBottom =
            portWidth > 0.05f &&
            starboardWidth > 0.05f &&
            port.y > keel.y - 0.08f &&
            starboard.y > keel.y - 0.08f;
        if (!vBottom) {
            continue;
        }
        sections.push_back(PlaningHullSectionGeometry{z, keel, port, starboard});
    }

    if (sections.size() < 4) {
        sections.clear();
    } else if (sections.size() > 13) {
        // Thirteen stations resolve a 47 ft deep-V at roughly one-metre strip
        // spacing while keeping the open-water sampling budget bounded.
        std::vector<PlaningHullSectionGeometry> reduced;
        reduced.reserve(13);
        const std::size_t last = sections.size() - 1;
        for (std::size_t i = 0; i < 13; ++i) {
            const std::size_t sourceIndex =
                (i * last + 6) / 12;
            if (reduced.empty() ||
                sourceIndex != (i > 0 ? (static_cast<std::size_t>((i - 1) * last + 6) / 12) : last + 1)) {
                reduced.push_back(sections[sourceIndex]);
            }
        }
        sections = std::move(reduced);
    }
    return sections;
}

} // namespace BoatPhysics
