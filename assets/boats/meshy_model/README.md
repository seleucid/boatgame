# Meshy Boat Asset

This folder stages the first user-provided Meshy/OBJ boat asset.

## Files

- `boat_visual.glb`: dense textured visual model exported from Meshy as glTF 2.0 binary.
- `boat_visual_80s.glb`: newer 80s offshore textured GLB supplied for the D3D11 driving demo.
- `boat_visual_source.obj`: high-detail OBJ source for visual cleanup or re-export.
- `boat_visual_source.blend`: Blender source scene for visual cleanup or re-export.
- `boat_visual_lod.bvm`: clustered GLB-derived visual mesh used by the Win32 driving prototype.
- `boat_visual_80s_lod.bvm`: denser clustered mesh baked from `boat_visual_80s.glb`; this is preferred by `CustomOceanDrivingViewD3D11`.
- `boat_visual_80s_textured.btm`: full-resolution textured visual mesh used by `CustomOceanDrivingViewD3D11`.
- `boat_visual_80s_texture.ppm`: embedded `boat_visual_80s.glb` texture extracted for the D3D11 sample.
- `boat_livery_topdown.sprite`: GLB-derived raw RGBA livery sprite projected onto a boat-space deck quad in the Win32 prototype.
- `boat_physics_hull.obj`: low-poly hydrodynamic hull generated from `C:\Users\telius\Downloads\model.obj`.
- `asset_manifest.json`: package metadata for the future renderer/import pipeline.

The visual GLB and source OBJ are dense exports with about 222k triangles. Keep them as
visual/source assets only. Do not use them directly for hydrodynamic sampling.

The `.meshy` file is Meshy project data. Export it to `GLB` from Meshy or Blender before using it
as a game visual model.

The current Win32 prototype is a software/GDI physics test window. It renders `boat_visual_lod.bvm`,
a clustered mesh extracted from the GLB, in boat-local space. A real engine renderer should load
`boat_visual.glb` directly and use `boat_physics_hull.obj` only for hydrodynamic sampling.

## Coordinate And Scale Assumptions

The generated physics hull is already in engine coordinates:

- `+Z` forward
- `+X` starboard/right
- `+Y` up
- meters
- centered around the hull midpoint
- length roughly `14.33 m`
- beam roughly `2.85 m`

The physics-hull extraction assumed the source OBJ used `X` as length/forward, `Y` as up, and
`Z` as width. The GLB visual is baked with `--forward-sign -1` because this Meshy model's bow
points toward source `-X` after import.

## Regenerate

```powershell
python .\tools\create_physics_hull_from_obj.py `
  --input 'C:\Users\telius\Downloads\model.obj' `
  --output '.\assets\boats\meshy_model\boat_physics_hull.obj' `
  --target-length 14.33 `
  --target-beam 2.85 `
  --target-freeboard 1.28 `
  --segments 20 `
  --forward-sign -1
```

Use the generated hull as a first-pass physics mesh, then clean it manually in Blender if the
source model has rails, cabin/interior geometry, or disconnected details that distort the section
extraction.

```powershell
python .\tools\create_visual_mesh_from_glb.py `
  --input '.\assets\boats\meshy_model\boat_visual.glb' `
  --output '.\assets\boats\meshy_model\boat_visual_lod.bvm' `
  --target-length 14.33 `
  --target-beam 2.85 `
  --length-cells 68 `
  --height-cells 22 `
  --beam-cells 22 `
  --min-area 0.00085 `
  --forward-sign -1 `
  --bow-taper 0.18
```

Use the generated visual mesh only for the software prototype. It is a GLB-derived LOD, not a
replacement for native GLB rendering in the final engine.

```powershell
python .\tools\create_textured_visual_mesh_from_glb.py `
  --input '.\assets\boats\meshy_model\boat_visual_80s.glb' `
  --output '.\assets\boats\meshy_model\boat_visual_80s_textured.btm' `
  --texture-output '.\assets\boats\meshy_model\boat_visual_80s_texture.ppm' `
  --target-length 14.33 `
  --target-beam 2.85 `
  --forward-sign -1 `
  --bow-taper 0.18
```

Use the textured mesh for the D3D11 custom-ocean sample. Unlike the `.bvm` path, this keeps UVs
and samples the boat texture in the pixel shader, so decals and livery details remain per-pixel.
