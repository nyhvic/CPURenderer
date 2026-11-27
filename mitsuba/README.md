# Mitsuba reference renders

Reference images for validating CPURenderer against [Mitsuba 3](https://www.mitsuba-renderer.org/).
The scenes use **the same OBJ / MTL files and camera** as the renderer (`assets/`, `app/common/scene_presets.cpp`),
so any remaining difference comes from the renderers, not from the scenes.

This folder is Python only and is not part of the CMake build.

## Layout

```
mitsuba/
├─ README.md
├─ requirements.txt         # pinned Mitsuba version
├─ split_obj.py             # assets/<scene>.obj → meshes*/cornell_<material>.obj (one shape per material, vn kept)
├─ make_sphere_scene.py     # writes assets/CornellBox-Sphere*.obj / .mtl (Day 27)
├─ render.py                # renders the references (kReferenceConfigs) into output/
├─ compare.py               # metrics (mean ratio, RMSE, relMSE, block bias), CLI + module
├─ reference_compare.ipynb  # compare our PFMs with the references (clear outputs before committing)
├─ make_doc_images.py       # PNGs for the docs (ours | Mitsuba | difference)
├─ export_png.py            # PFM / PPM → PNG (same display conversion as savePPM), not Mitsuba specific
├─ scenes/
│   ├─ cornell_box.xml      # Cornell box + variants (tallbox_bsdf, shortbox_bsdf)
│   └─ cornell_sphere.xml   # boxes replaced by a 16x8 sphere (sphere_bsdf, mesh_dir, sphere_face_normals)
├─ meshes/                  # split of CornellBox-Original.obj (committed, small)
├─ meshes_sphere/           # split of CornellBox-Sphere.obj (sphere with vn)
├─ meshes_sphereflat/       # split of CornellBox-SphereFlat.obj (same sphere, no vn)
└─ output/                  # render results (git-ignored)
```

Scene variants (`render.py` `kScenes`, same names as our scene presets):
`original`, `mirror`, `glass`, `mirrorglass` (cornell_box.xml), `sphere`, `spheremirror`, `sphereglass`,
`sphereflat` (cornell_sphere.xml).

## Setup

```
pip install -r requirements.txt
python -c "import mitsuba as mi; print(mi.__version__, mi.variants())"
```

- Mitsuba: `3.8.0` 
- Variant: `cuda_ad_rgb` (GPU) — same results as `scalar_rgb` (CPU), both RGB
  - Do not use spectral variants: RGB ↔ spectrum conversion changes the colors slightly.

## Usage

```
cd mitsuba
python split_obj.py                  # only when assets/CornellBox-Original.obj changes
python make_sphere_scene.py          # only when the sphere scene changes, then split it:
python split_obj.py --input ../assets/CornellBox-Sphere.obj --output meshes_sphere
python split_obj.py --input ../assets/CornellBox-SphereFlat.obj --output meshes_sphereflat
python render.py                     # all references (existing files are skipped), --scene <name> for one
```

Single render from the command line:

```
mitsuba -m scalar_rgb -D max_depth=2 -D spp=4096 -o output/ref_d2_4096spp.pfm scenes/cornell_box.xml
```

## Settings: CPURenderer ↔ Mitsuba

| CPURenderer | Mitsuba | Note |
|---|---|---|
| `maxDepth = D` | `max_depth = D + 1` | Mitsuba counts the camera segment (`max_depth = 2` = direct lighting) |
| `rrDepth` | `rr_depth` | RR keeps the mean; references use RR off (`rr_depth` > `max_depth`) |
| pixel jitter, equal weights | `<rfilter type="box"/>` | Mitsuba default is gaussian |
| `kVFovDegrees` (vertical) | `fov` + `fov_axis="y"` | Mitsuba default axis is x |
| `Camera(lookFrom, lookAt, up)` | `<lookat origin target up/>` | |
| face normals (no `vn`) | `face_normals="true"` | otherwise Mitsuba makes its own smooth vertex normals |
| OBJ `vn` → shading normal | `face_normals="false"` on that shape | sphere scene; walls stay `true` |
| `PCG32` per pixel | `independent` sampler | compare statistically, not per pixel |
| `Material { albedo }` | `diffuse` `reflectance` | |
| `Material { emission }` | `area` emitter `radiance` | one-sided, front face = triangle winding in both |
| light albedo 0.78 | `diffuse` BSDF on the light shape | the light also reflects |
| `savePFM` (linear) | `hdrfilm`, `pfm`, `rgb`, `float32` | no gamma |

## License

`meshes*/` and the sphere scene files are generated from `assets/CornellBox-Original.obj` / `.mtl`
(Morgan McGuire, Computer Graphics Archive, CC BY 3.0) — see `assets/copyright.txt`.