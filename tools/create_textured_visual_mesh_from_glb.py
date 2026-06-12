#!/usr/bin/env python3
"""Create a textured boat visual mesh from a GLB for the D3D11 demo.

This keeps the attributes needed for proper livery rendering: position, normal,
UV, and triangle indices. The embedded GLB image is extracted as a simple PPM so
the sample can load it without a heavyweight image codec dependency.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import create_visual_mesh_from_glb as glb


def normalize(v):
    length = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if length <= 1.0e-8:
        return (0.0, 1.0, 0.0)
    return (v[0] / length, v[1] / length, v[2] / length)


def triangle_area(a, b, c) -> float:
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    cross = (
        ab[1] * ac[2] - ab[2] * ac[1],
        ab[2] * ac[0] - ab[0] * ac[2],
        ab[0] * ac[1] - ab[1] * ac[0],
    )
    return 0.5 * math.sqrt(cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--texture-output", type=Path, required=True)
    parser.add_argument("--target-length", type=float, default=14.33)
    parser.add_argument("--target-beam", type=float, default=2.85)
    parser.add_argument("--forward-sign", type=float, default=-1.0)
    parser.add_argument("--bow-taper", type=float, default=0.18)
    parser.add_argument("--min-area", type=float, default=1.0e-7)
    args = parser.parse_args()

    gltf, binary = glb.read_glb(args.input)
    primitive = gltf["meshes"][0]["primitives"][0]
    positions = glb.read_accessor(gltf, binary, primitive["attributes"]["POSITION"])
    normals = glb.read_accessor(gltf, binary, primitive["attributes"]["NORMAL"])
    uvs = glb.read_accessor(gltf, binary, primitive["attributes"]["TEXCOORD_0"])
    indices = [value[0] for value in glb.read_accessor(gltf, binary, primitive["indices"])]
    texture = glb.load_embedded_texture(gltf, binary)
    if texture is None:
        raise ValueError(f"{args.input} does not contain an embedded texture")

    min_x = min(p[0] for p in positions)
    max_x = max(p[0] for p in positions)
    min_y = min(p[1] for p in positions)
    max_y = max(p[1] for p in positions)
    min_z = min(p[2] for p in positions)
    max_z = max(p[2] for p in positions)
    center_x = (min_x + max_x) * 0.5
    center_y = (min_y + max_y) * 0.5
    center_z = (min_z + max_z) * 0.5
    length_scale = args.target_length / max(max_x - min_x, 1.0e-6)
    beam_scale = args.target_beam / max(max_z - min_z, 1.0e-6)
    bow_taper = max(0.0, min(args.bow_taper, 0.85))

    vertices = []
    for position, normal, uv in zip(positions, normals, uvs):
        engine_z = (position[0] - center_x) * length_scale * args.forward_sign
        bow_t = max(0.0, min(engine_z / max(args.target_length * 0.5, 1.0e-6), 1.0))
        bow_t = bow_t * bow_t * (3.0 - 2.0 * bow_t)
        x_taper = 1.0 - bow_taper * bow_t

        engine = (
            (position[2] - center_z) * beam_scale * x_taper,
            (position[1] - center_y) * length_scale,
            engine_z,
        )
        engine_normal = normalize(
            (
                normal[2] / max(beam_scale, 1.0e-6),
                normal[1] / max(length_scale, 1.0e-6),
                normal[0] * args.forward_sign / max(length_scale, 1.0e-6),
            )
        )
        vertices.append((engine, engine_normal, uv))

    triangles = []
    for i in range(0, len(indices), 3):
        a = indices[i]
        b = indices[i + 1]
        c = indices[i + 2]
        if a == b or b == c or a == c:
            continue
        if triangle_area(vertices[a][0], vertices[b][0], vertices[c][0]) < args.min_area:
            continue
        if args.forward_sign < 0.0:
            triangles.append((a, c, b))
        else:
            triangles.append((a, b, c))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.texture_output.parent.mkdir(parents=True, exist_ok=True)
    texture.save(args.texture_output, format="PPM")

    texture_name = args.texture_output.name
    with args.output.open("w", encoding="utf-8", newline="\n") as out:
        out.write("# BoatTexturedMesh v1 generated from GLB\n")
        out.write(f"# source {args.input.as_posix()}\n")
        out.write(f"texture {texture_name}\n")
        out.write(f"# vertices {len(vertices)} triangles {len(triangles)}\n")
        for position, normal, uv in vertices:
            out.write(
                "vt "
                f"{position[0]:.6f} {position[1]:.6f} {position[2]:.6f} "
                f"{normal[0]:.6f} {normal[1]:.6f} {normal[2]:.6f} "
                f"{uv[0]:.8f} {uv[1]:.8f}\n"
            )
        for a, b, c in triangles:
            out.write(f"f {a} {b} {c}\n")

    print(
        f"Wrote {args.output} and {args.texture_output} from "
        f"{len(vertices)} GLB vertices and {len(indices) // 3} triangles -> "
        f"{len(triangles)} triangles"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
