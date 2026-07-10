#!/usr/bin/env python3
"""Bake a multi-mesh material-colored GLB to the simple BVM vertex-color format."""
from __future__ import annotations

import argparse
import json
import math
import struct
from pathlib import Path

COMPONENT_FORMATS = {5120: 'b', 5121: 'B', 5122: 'h', 5123: 'H', 5125: 'I', 5126: 'f'}
COMPONENT_SIZES = {5120: 1, 5121: 1, 5122: 2, 5123: 2, 5125: 4, 5126: 4}
TYPE_COMPONENTS = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}

def read_glb(path: Path):
    data = path.read_bytes()
    if len(data) < 20:
        raise ValueError(f'{path} is too small to be a GLB')
    magic, version, declared_length = struct.unpack_from('<III', data, 0)
    if magic != 0x46546C67 or version != 2 or declared_length != len(data):
        raise ValueError(f'{path} is not a valid glTF 2.0 GLB')
    gltf = None
    binary = None
    offset = 12
    while offset < len(data):
        chunk_length, chunk_type = struct.unpack_from('<II', data, offset)
        offset += 8
        chunk = data[offset:offset + chunk_length]
        offset += chunk_length
        if chunk_type == 0x4E4F534A:
            gltf = json.loads(chunk.rstrip(b'\0 \t\r\n'))
        elif chunk_type == 0x004E4942:
            binary = chunk
    if gltf is None or binary is None:
        raise ValueError(f'{path} must contain JSON and BIN chunks')
    return gltf, binary

def read_accessor(gltf: dict, binary: bytes, accessor_index: int):
    accessor = gltf['accessors'][accessor_index]
    view = gltf['bufferViews'][accessor['bufferView']]
    component_type = accessor['componentType']
    component_count = TYPE_COMPONENTS[accessor['type']]
    component_size = COMPONENT_SIZES[component_type]
    fmt = '<' + COMPONENT_FORMATS[component_type] * component_count
    stride = view.get('byteStride', component_size * component_count)
    start = view.get('byteOffset', 0) + accessor.get('byteOffset', 0)
    return [struct.unpack_from(fmt, binary, start + i * stride) for i in range(accessor['count'])]

def triangle_area(a, b, c) -> float:
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    cross = (
        ab[1] * ac[2] - ab[2] * ac[1],
        ab[2] * ac[0] - ab[0] * ac[2],
        ab[0] * ac[1] - ab[1] * ac[0],
    )
    return 0.5 * math.sqrt(cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2])

def mat_color(gltf: dict, material_index: int | None):
    if material_index is None:
        return (180, 210, 120)
    mat = gltf.get('materials', [])[material_index]
    factor = mat.get('pbrMetallicRoughness', {}).get('baseColorFactor', [0.75, 0.85, 0.45, 1.0])
    return tuple(max(0, min(255, int(round(c * 255.0)))) for c in factor[:3])

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--height', type=float, default=8.2)
    parser.add_argument('--min-area', type=float, default=0.000015)
    args = parser.parse_args()

    gltf, binary = read_glb(args.input)
    bounds = []
    primitives = []
    for mesh in gltf.get('meshes', []):
        for primitive in mesh.get('primitives', []):
            pos_index = primitive.get('attributes', {}).get('POSITION')
            if pos_index is None or 'indices' not in primitive:
                continue
            positions = read_accessor(gltf, binary, pos_index)
            indices = [v[0] for v in read_accessor(gltf, binary, primitive['indices'])]
            color = mat_color(gltf, primitive.get('material'))
            primitives.append((positions, indices, color))
            bounds.extend(positions)
    if not bounds:
        raise ValueError('No indexed POSITION primitives found')

    min_x = min(p[0] for p in bounds)
    max_x = max(p[0] for p in bounds)
    min_y = min(p[1] for p in bounds)
    max_y = max(p[1] for p in bounds)
    min_z = min(p[2] for p in bounds)
    max_z = max(p[2] for p in bounds)
    center_x = (min_x + max_x) * 0.5
    center_z = (min_z + max_z) * 0.5
    scale = args.height / max(max_y - min_y, 1.0e-6)

    vertices = []
    triangles = []
    for positions, indices, color in primitives:
        base = len(vertices)
        for p in positions:
            vertices.append(((p[0] - center_x) * scale, (p[1] - min_y) * scale, (p[2] - center_z) * scale, *color))
        for i in range(0, len(indices), 3):
            a = base + indices[i]
            b = base + indices[i + 1]
            c = base + indices[i + 2]
            if a == b or b == c or a == c:
                continue
            if triangle_area(vertices[a], vertices[b], vertices[c]) < args.min_area:
                continue
            triangles.append((a, b, c))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w', encoding='utf-8', newline='\n') as out:
        out.write(f'# source {args.input.name}\n')
        out.write(f'# vertices {len(vertices)} triangles {len(triangles)} height {args.height}\n')
        for x, y, z, r, g, b in vertices:
            out.write(f'v {x:.6f} {y:.6f} {z:.6f} {r} {g} {b}\n')
        for a, b, c in triangles:
            out.write(f'f {a} {b} {c}\n')
    print(f'Wrote {args.output} with {len(vertices)} vertices and {len(triangles)} triangles')
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
