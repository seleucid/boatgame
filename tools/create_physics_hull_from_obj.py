#!/usr/bin/env python3
"""Build a coarse hydrodynamic OBJ hull from a dense visual OBJ.

The output is a five-point-per-section monohull in engine coordinates:
+Z forward, +X starboard/right, +Y up. It is a starter physics hull, not a
decimator for render geometry. Clean it in Blender when the source mesh has
deck hardware, rails, interior parts, or disconnected pieces.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path


AXIS_INDEX = {"x": 0, "y": 1, "z": 2}


def percentile(values: list[float], t: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    position = max(0.0, min(1.0, t)) * (len(ordered) - 1)
    lo = int(math.floor(position))
    hi = int(math.ceil(position))
    if lo == hi:
        return ordered[lo]
    blend = position - lo
    return ordered[lo] * (1.0 - blend) + ordered[hi] * blend


def read_obj_vertices(path: Path) -> list[tuple[float, float, float]]:
    vertices: list[tuple[float, float, float]] = []
    with path.open("r", encoding="utf-8", errors="ignore") as file:
        for line in file:
            if not line.startswith("v "):
                continue
            parts = line.split()
            if len(parts) < 4:
                continue
            try:
                vertex = (float(parts[1]), float(parts[2]), float(parts[3]))
            except ValueError:
                continue
            if all(math.isfinite(component) for component in vertex):
                vertices.append(vertex)
    return vertices


def transform_vertices(
    vertices: list[tuple[float, float, float]],
    source_right_axis: str,
    source_up_axis: str,
    source_forward_axis: str,
    right_sign: float,
    up_sign: float,
    forward_sign: float,
    target_length: float,
    target_beam: float,
    target_freeboard: float,
) -> list[tuple[float, float, float]]:
    right_i = AXIS_INDEX[source_right_axis]
    up_i = AXIS_INDEX[source_up_axis]
    forward_i = AXIS_INDEX[source_forward_axis]

    remapped = [
        (
            vertex[right_i] * right_sign,
            vertex[up_i] * up_sign,
            vertex[forward_i] * forward_sign,
        )
        for vertex in vertices
    ]

    min_forward = min(vertex[2] for vertex in remapped)
    max_forward = max(vertex[2] for vertex in remapped)
    source_length = max_forward - min_forward
    if source_length <= 1.0e-6:
        raise ValueError("source OBJ has no measurable length on the forward axis")

    scale = target_length / source_length
    min_right = min(vertex[0] for vertex in remapped)
    max_right = max(vertex[0] for vertex in remapped)
    min_up = min(vertex[1] for vertex in remapped)
    max_up = max(vertex[1] for vertex in remapped)

    right_center = (min_right + max_right) * 0.5
    forward_center = (min_forward + max_forward) * 0.5
    up_offset = target_freeboard / scale - max_up

    scaled = [
        (
            (right - right_center) * scale,
            (up + up_offset) * scale,
            (forward - forward_center) * scale,
        )
        for right, up, forward in remapped
    ]

    if target_beam > 0.0:
        current_beam = max(vertex[0] for vertex in scaled) - min(vertex[0] for vertex in scaled)
        if current_beam > 1.0e-6:
            beam_scale = target_beam / current_beam
            scaled = [(right * beam_scale, up, forward) for right, up, forward in scaled]

    return scaled


def section_points(
    vertices: list[tuple[float, float, float]],
    section_z: float,
    section_width: float,
) -> list[tuple[float, float, float]]:
    half_window = section_width * 0.70
    points = [vertex for vertex in vertices if abs(vertex[2] - section_z) <= half_window]
    if len(points) >= 16:
        return points

    nearest = sorted(vertices, key=lambda vertex: abs(vertex[2] - section_z))
    return nearest[: min(len(nearest), 96)]


def build_section(points: list[tuple[float, float, float]], fallback_half_beam: float) -> list[tuple[float, float, float]]:
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    min_y = min(ys)
    max_y = max(ys)
    y_span = max(max_y - min_y, 0.001)
    lower_cut = min_y + y_span * 0.42
    lower = [point for point in points if point[1] <= lower_cut]
    if len(lower) < 8:
        lower = points

    lower_xs = [point[0] for point in lower]
    port_chine_x = percentile(lower_xs, 0.04)
    starboard_chine_x = percentile(lower_xs, 0.96)
    if starboard_chine_x - port_chine_x < fallback_half_beam * 0.35:
        port_chine_x = percentile(xs, 0.06)
        starboard_chine_x = percentile(xs, 0.94)

    half_beam = max((starboard_chine_x - port_chine_x) * 0.5, fallback_half_beam * 0.08)
    port_chine_x = -half_beam
    starboard_chine_x = half_beam

    side_band = max(half_beam * 0.12, 0.03)
    side_y = [
        point[1]
        for point in lower
        if abs(abs(point[0]) - half_beam) <= side_band or abs(point[0]) >= half_beam * 0.82
    ]
    chine_y = percentile(side_y if side_y else [point[1] for point in lower], 0.62)

    central_half_width = max(half_beam * 0.18, 0.02)
    keel_candidates = [point[1] for point in lower if abs(point[0]) <= central_half_width]
    keel_y = percentile(keel_candidates if keel_candidates else [point[1] for point in lower], 0.02)

    sheer_half_beam = max(percentile([abs(x) for x in xs], 0.98), half_beam * 1.02)
    sheer_y = max_y

    return [
        (0.0, keel_y, 0.0),
        (-half_beam, chine_y, 0.0),
        (half_beam, chine_y, 0.0),
        (-sheer_half_beam, sheer_y, 0.0),
        (sheer_half_beam, sheer_y, 0.0),
    ]


def write_physics_hull(
    path: Path,
    source_path: Path,
    vertices: list[tuple[float, float, float]],
    segments: int,
) -> None:
    min_z = min(vertex[2] for vertex in vertices)
    max_z = max(vertex[2] for vertex in vertices)
    length = max_z - min_z
    section_spacing = length / segments
    fallback_half_beam = (max(vertex[0] for vertex in vertices) - min(vertex[0] for vertex in vertices)) * 0.25

    mesh_vertices: list[tuple[float, float, float]] = []
    for section in range(segments + 1):
        z = min_z + section_spacing * section
        points = section_points(vertices, z, section_spacing)
        section_vertices = build_section(points, fallback_half_beam)
        for x, y, _ in section_vertices:
            mesh_vertices.append((x, y, z))

    def idx(section: int, point: int) -> int:
        return section * 5 + point + 1

    faces: list[tuple[int, int, int]] = []

    def tri(a: int, b: int, c: int) -> None:
        faces.append((a, b, c))

    def quad(a: int, b: int, c: int, d: int) -> None:
        tri(a, b, c)
        tri(a, c, d)

    for section in range(segments):
        next_section = section + 1
        keel0 = idx(section, 0)
        port_chine0 = idx(section, 1)
        star_chine0 = idx(section, 2)
        port_sheer0 = idx(section, 3)
        star_sheer0 = idx(section, 4)

        keel1 = idx(next_section, 0)
        port_chine1 = idx(next_section, 1)
        star_chine1 = idx(next_section, 2)
        port_sheer1 = idx(next_section, 3)
        star_sheer1 = idx(next_section, 4)

        quad(keel0, keel1, port_chine1, port_chine0)
        quad(keel0, star_chine0, star_chine1, keel1)
        quad(port_chine0, port_chine1, port_sheer1, port_sheer0)
        quad(star_chine0, star_sheer0, star_sheer1, star_chine1)
        quad(port_sheer0, port_sheer1, star_sheer1, star_sheer0)

    tri(idx(0, 0), idx(0, 1), idx(0, 2))
    tri(idx(0, 1), idx(0, 3), idx(0, 4))
    tri(idx(0, 1), idx(0, 4), idx(0, 2))

    bow = segments
    tri(idx(bow, 0), idx(bow, 2), idx(bow, 1))
    tri(idx(bow, 1), idx(bow, 4), idx(bow, 3))
    tri(idx(bow, 1), idx(bow, 2), idx(bow, 4))

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as file:
        file.write("# Coarse hydrodynamic hull generated from dense visual OBJ.\n")
        file.write(f"# Source: {source_path}\n")
        file.write("# Coordinates: +Z forward, +X starboard/right, +Y up. Units: meters.\n")
        for x, y, z in mesh_vertices:
            file.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
        for a, b, c in faces:
            file.write(f"f {a} {b} {c}\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--target-length", type=float, default=14.33)
    parser.add_argument("--target-beam", type=float, default=0.0)
    parser.add_argument("--target-freeboard", type=float, default=1.28)
    parser.add_argument("--segments", type=int, default=20)
    parser.add_argument("--source-forward-axis", choices=AXIS_INDEX.keys(), default="x")
    parser.add_argument("--source-up-axis", choices=AXIS_INDEX.keys(), default="y")
    parser.add_argument("--source-right-axis", choices=AXIS_INDEX.keys(), default="z")
    parser.add_argument("--forward-sign", type=float, default=1.0)
    parser.add_argument("--up-sign", type=float, default=1.0)
    parser.add_argument("--right-sign", type=float, default=1.0)
    args = parser.parse_args()

    segments = max(args.segments, 3)
    source_vertices = read_obj_vertices(args.input)
    if len(source_vertices) < 16:
        raise ValueError("source OBJ does not contain enough vertices")

    transformed = transform_vertices(
        source_vertices,
        args.source_right_axis,
        args.source_up_axis,
        args.source_forward_axis,
        args.right_sign,
        args.up_sign,
        args.forward_sign,
        args.target_length,
        args.target_beam,
        args.target_freeboard,
    )
    write_physics_hull(args.output, args.input, transformed, segments)

    triangle_count = segments * 10 + 6
    print(
        f"wrote {args.output} with {segments + 1} sections, "
        f"{(segments + 1) * 5} vertices, {triangle_count} triangles"
    )


if __name__ == "__main__":
    main()
