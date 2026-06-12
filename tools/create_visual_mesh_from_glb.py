#!/usr/bin/env python3
"""Create a lightweight software-renderable visual mesh from a GLB.

The Win32 prototype is a dependency-free GDI renderer, so it cannot draw a dense
222k-triangle textured GLB directly at interactive rates. This tool parses the
GLB, clusters vertices in source-model space, bakes approximate vertex colors
from the embedded texture, and writes a compact ASCII mesh that the prototype
can draw in boat-local coordinates.
"""

from __future__ import annotations

import argparse
import io
import json
import math
import struct
from pathlib import Path

from PIL import Image


COMPONENT_FORMATS = {
    5120: "b",
    5121: "B",
    5122: "h",
    5123: "H",
    5125: "I",
    5126: "f",
}

COMPONENT_SIZES = {
    5120: 1,
    5121: 1,
    5122: 2,
    5123: 2,
    5125: 4,
    5126: 4,
}

TYPE_COMPONENTS = {
    "SCALAR": 1,
    "VEC2": 2,
    "VEC3": 3,
    "VEC4": 4,
}


def read_glb(path: Path):
    data = path.read_bytes()
    if len(data) < 20:
        raise ValueError(f"{path} is too small to be a GLB")
    magic, version, declared_length = struct.unpack_from("<III", data, 0)
    if magic != 0x46546C67 or version != 2 or declared_length != len(data):
        raise ValueError(f"{path} is not a valid glTF 2.0 GLB")

    json_chunk = None
    bin_chunk = None
    offset = 12
    while offset < len(data):
        chunk_length, chunk_type = struct.unpack_from("<II", data, offset)
        offset += 8
        chunk = data[offset : offset + chunk_length]
        offset += chunk_length
        if chunk_type == 0x4E4F534A:
            json_chunk = chunk
        elif chunk_type == 0x004E4942:
            bin_chunk = chunk

    if json_chunk is None or bin_chunk is None:
        raise ValueError(f"{path} must contain JSON and BIN chunks")
    gltf = json.loads(json_chunk.rstrip(b"\0 \t\r\n"))
    return gltf, bin_chunk


def read_accessor(gltf: dict, binary: bytes, accessor_index: int):
    accessor = gltf["accessors"][accessor_index]
    view = gltf["bufferViews"][accessor["bufferView"]]
    component_type = accessor["componentType"]
    component_count = TYPE_COMPONENTS[accessor["type"]]
    component_size = COMPONENT_SIZES[component_type]
    fmt = "<" + COMPONENT_FORMATS[component_type] * component_count
    stride = view.get("byteStride", component_size * component_count)
    start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
    values = []
    for i in range(accessor["count"]):
        values.append(struct.unpack_from(fmt, binary, start + i * stride))
    return values


def load_embedded_texture(gltf: dict, binary: bytes) -> Image.Image | None:
    images = gltf.get("images", [])
    if not images:
        return None
    image = images[0]
    view = gltf["bufferViews"][image["bufferView"]]
    start = view.get("byteOffset", 0)
    raw = binary[start : start + view["byteLength"]]
    return Image.open(io.BytesIO(raw)).convert("RGB")


def sample_texture(texture: Image.Image | None, uv) -> tuple[int, int, int]:
    if texture is None:
        return (210, 36, 34)
    u = max(0.0, min(float(uv[0]), 1.0))
    v = max(0.0, min(float(uv[1]), 1.0))
    x = int(u * (texture.width - 1) + 0.5)
    y = int((1.0 - v) * (texture.height - 1) + 0.5)
    return texture.getpixel((x, y))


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
    parser.add_argument("--target-length", type=float, default=14.33)
    parser.add_argument("--target-beam", type=float, default=2.85)
    parser.add_argument("--length-cells", type=int, default=44)
    parser.add_argument("--height-cells", type=int, default=14)
    parser.add_argument("--beam-cells", type=int, default=16)
    parser.add_argument("--min-area", type=float, default=0.0015)
    parser.add_argument(
        "--bow-taper",
        type=float,
        default=0.0,
        help="Optional 0..1 visual-only X taper toward engine +Z bow after source scaling.",
    )
    parser.add_argument(
        "--forward-sign",
        type=float,
        default=1.0,
        help="Use -1 when the source model's visual bow points toward negative source X.",
    )
    args = parser.parse_args()

    gltf, binary = read_glb(args.input)
    primitive = gltf["meshes"][0]["primitives"][0]
    positions = read_accessor(gltf, binary, primitive["attributes"]["POSITION"])
    uvs = read_accessor(gltf, binary, primitive["attributes"]["TEXCOORD_0"])
    indices = [value[0] for value in read_accessor(gltf, binary, primitive["indices"])]
    texture = load_embedded_texture(gltf, binary)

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

    nx = max(args.length_cells, 2)
    ny = max(args.height_cells, 2)
    nz = max(args.beam_cells, 2)

    cluster_by_key: dict[tuple[int, int, int], int] = {}
    remap: list[int] = []
    sums: list[list[float]] = []
    counts: list[int] = []

    for position, uv in zip(positions, uvs):
        qx = min(nx - 1, max(0, int((position[0] - min_x) / (max_x - min_x) * nx)))
        qy = min(ny - 1, max(0, int((position[1] - min_y) / (max_y - min_y) * ny)))
        qz = min(nz - 1, max(0, int((position[2] - min_z) / (max_z - min_z) * nz)))
        key = (qx, qy, qz)
        cluster_index = cluster_by_key.get(key)
        if cluster_index is None:
            cluster_index = len(sums)
            cluster_by_key[key] = cluster_index
            sums.append([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            counts.append(0)

        color = sample_texture(texture, uv)
        engine_z = (position[0] - center_x) * length_scale * args.forward_sign
        bow_t = max(0.0, min(engine_z / max(args.target_length * 0.5, 1.0e-6), 1.0))
        bow_t = bow_t * bow_t * (3.0 - 2.0 * bow_t)
        x_taper = 1.0 - max(0.0, min(args.bow_taper, 0.85)) * bow_t
        engine = (
            (position[2] - center_z) * beam_scale * x_taper,
            (position[1] - center_y) * length_scale,
            engine_z,
        )
        sums[cluster_index][0] += engine[0]
        sums[cluster_index][1] += engine[1]
        sums[cluster_index][2] += engine[2]
        sums[cluster_index][3] += color[0]
        sums[cluster_index][4] += color[1]
        sums[cluster_index][5] += color[2]
        counts[cluster_index] += 1
        remap.append(cluster_index)

    vertices = []
    for total, count in zip(sums, counts):
        inv = 1.0 / max(count, 1)
        vertices.append(
            (
                total[0] * inv,
                total[1] * inv,
                total[2] * inv,
                int(total[3] * inv + 0.5),
                int(total[4] * inv + 0.5),
                int(total[5] * inv + 0.5),
            )
        )

    triangles = []
    seen = set()
    for i in range(0, len(indices), 3):
        a = remap[indices[i]]
        b = remap[indices[i + 1]]
        c = remap[indices[i + 2]]
        if a == b or b == c or a == c:
            continue
        key = tuple(sorted((a, b, c)))
        if key in seen:
            continue
        if triangle_area(vertices[a], vertices[b], vertices[c]) < args.min_area:
            continue
        seen.add(key)
        if args.forward_sign < 0.0:
            triangles.append((a, c, b))
        else:
            triangles.append((a, b, c))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8", newline="\n") as out:
        out.write("# BoatVisualMesh v1 generated from GLB\n")
        out.write(f"# source {args.input.as_posix()}\n")
        out.write(f"# forward_sign {args.forward_sign:.3f}\n")
        out.write(f"# vertices {len(vertices)} triangles {len(triangles)}\n")
        for x, y, z, r, g, b in vertices:
            out.write(f"v {x:.6f} {y:.6f} {z:.6f} {r} {g} {b}\n")
        for a, b, c in triangles:
            out.write(f"f {a} {b} {c}\n")

    print(
        f"Wrote {args.output} from {len(positions)} GLB vertices and "
        f"{len(indices) // 3} triangles -> {len(vertices)} vertices, {len(triangles)} triangles"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
