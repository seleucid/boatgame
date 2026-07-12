#pragma once

#include "BoatPhysics/BoatHydroController.h"

#include <filesystem>

namespace BoatPhysics {

struct PlaningHullDimensions {
    float length = 6.5f;
    float beam = 2.35f;
    float freeboard = 0.9f;
    float transomChineY = -0.08f;
    float deadriseDegrees = 18.0f;
    float bowNarrowing = 0.86f;
    float bowKeelRise = 0.70f;
    int longitudinalSegments = 12;
};

// Generates a low-poly, outward-wound monohull physics mesh. It is intended for
// hydro force sampling, not rendering. The transom is at local -Z and the bow is
// at local +Z. Bottom triangles are wound with downward-facing outward normals so
// they are automatically tagged as planing surfaces by BoatHydroController.
HullMesh MakePlaningMonohullHull(const PlaningHullDimensions& dimensions);

struct ObjHullLoadOptions {
    float uniformScale = 1.0f;
    Vec3 translation = Vec3::Zero();
    bool centerToBounds = false;
    bool flipWinding = false;
};

// Loads a low-poly OBJ as an engine-space hydrodynamic hull. This loader is
// intentionally narrow: vertices and polygon faces only, with fan
// triangulation for quads/ngons. Author the OBJ in local +Z forward, +X
// starboard/right, +Y up coordinates before loading it here.
HullMesh LoadHullMeshFromObj(
    const std::filesystem::path& path,
    const ObjHullLoadOptions& options = ObjHullLoadOptions{});

// Extracts usable keel/port-chine/starboard-chine stations from a sectioned
// hydrodynamic mesh. Arbitrary meshes without enough coherent stations return
// an empty vector instead of inventing contact geometry.
std::vector<PlaningHullSectionGeometry> ExtractPlaningHullSections(const HullMesh& mesh);

} // namespace BoatPhysics
