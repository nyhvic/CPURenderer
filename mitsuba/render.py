"""Render Mitsuba reference images for CPURenderer.

Usage (from anywhere):
    python mitsuba/render.py                 # renders every entry of kReferenceConfigs (skips existing files)
    python mitsuba/render.py --force         # re-render even if the file exists
    python mitsuba/render.py --variant scalar_rgb
    python mitsuba/render.py --scene glass   # only one scene variant

From Python / the notebook:
    import render
    path, seconds = render.render_reference(max_depth=9, spp=4096, scene="mirror")

The scene values live in scenes/cornell_box.xml; this file only chooses scene variant / max_depth / spp / rr_depth /
Mitsuba variant. References are not committed (output/ is git-ignored): kReferenceConfigs is the record of how they
were made.
"""

import argparse
import os
import time

kHere = os.path.dirname(os.path.abspath(__file__))
kSceneDir = os.path.join(kHere, "scenes")
kSceneFile = os.path.join(kSceneDir, "cornell_box.xml")          # default XML (scene entries may name another)
kOutputDir = os.path.join(kHere, "output")

# cuda_ad_rgb (GPU) and scalar_rgb (CPU) give the same result (both RGB). Never a spectral variant.
kDefaultVariant = "scalar_rgb"
kRROff = 100                      # rr_depth > max_depth → no Russian roulette (lowest noise for references)

# scene variant → XML file (default cornell_box.xml) + parameters. Names = our scene presets (app/common/scene_presets.cpp)
kScenes = {
    "original":    {"mtl": "CornellBox-Original.mtl",    "params": {}},
    "mirror":      {"mtl": "CornellBox-Mirror.mtl",      "params": {"tallbox_bsdf": "mirror"}},
    "glass":       {"mtl": "CornellBox-Glass.mtl",       "params": {"shortbox_bsdf": "glass"}},
    "mirrorglass": {"mtl": "CornellBox-MirrorGlass.mtl", "params": {"tallbox_bsdf": "mirror", "shortbox_bsdf": "glass"}},
    # Day 27: CornellBox-Sphere.obj (16x8 sphere with vn) / CornellBox-SphereFlat.obj (same sphere, no vn)
    "sphere":       {"xml": "cornell_sphere.xml", "obj": "CornellBox-Sphere.obj", "mtl": "CornellBox-Sphere.mtl",
                     "params": {}},
    "spheremirror": {"xml": "cornell_sphere.xml", "obj": "CornellBox-Sphere.obj", "mtl": "CornellBox-SphereMirror.mtl",
                     "params": {"sphere_bsdf": "mirror"}},
    "sphereglass":  {"xml": "cornell_sphere.xml", "obj": "CornellBox-Sphere.obj", "mtl": "CornellBox-SphereGlass.mtl",
                     "params": {"sphere_bsdf": "glass"}},
    "sphereflat":   {"xml": "cornell_sphere.xml", "obj": "CornellBox-SphereFlat.obj", "mtl": "CornellBox-Sphere.mtl",
                     "params": {"mesh_dir": "../meshes_sphereflat", "sphere_face_normals": "true"}},
}

# ours maxDepth D ↔ Mitsuba max_depth D + 1
kReferenceConfigs = [
    {"scene": "original",    "max_depth": 2, "spp": 4096, "rr_depth": kRROff},   # ours maxDepth 1 (direct lighting)
    {"scene": "original",    "max_depth": 9, "spp": 4096, "rr_depth": kRROff},   # ours maxDepth 8 (full GI)
    {"scene": "mirror",      "max_depth": 9, "spp": 4096, "rr_depth": kRROff},
    {"scene": "glass",       "max_depth": 9, "spp": 4096, "rr_depth": kRROff},
    {"scene": "mirrorglass", "max_depth": 9, "spp": 4096, "rr_depth": kRROff},
    {"scene": "sphere",       "max_depth": 9, "spp": 4096, "rr_depth": kRROff},
    {"scene": "spheremirror", "max_depth": 9, "spp": 4096, "rr_depth": kRROff},
    {"scene": "sphereglass",  "max_depth": 9, "spp": 4096, "rr_depth": kRROff},
    {"scene": "sphereflat",   "max_depth": 9, "spp": 4096, "rr_depth": kRROff},
]


def reference_path(max_depth, spp, rr_depth=kRROff, scene="original"):
    """output/ref_[<scene>_]d<max_depth>[_rr<k>]_<spp>spp.pfm ('original' keeps the old names, '_rr' only when RR is on)."""
    prefix = "" if scene == "original" else f"{scene}_"
    rr = "" if rr_depth > max_depth else f"_rr{rr_depth}"
    return os.path.join(kOutputDir, f"ref_{prefix}d{max_depth}{rr}_{spp}spp.pfm")


def render_reference(max_depth, spp, rr_depth=kRROff, scene="original", variant=kDefaultVariant, force=False, path=None):
    """Render one reference. Returns (path, seconds); seconds is None when an existing file was reused."""
    if scene not in kScenes:
        raise ValueError(f"unknown scene variant '{scene}', expected one of {list(kScenes)}")
    path = path or reference_path(max_depth, spp, rr_depth, scene)
    if os.path.exists(path) and not force:
        return path, None

    import mitsuba as mi                                  # imported here so compare-only use needs no Mitsuba
    mi.set_variant(variant)
    xml = os.path.join(kSceneDir, kScenes[scene].get("xml", "cornell_box.xml"))
    scene_obj = mi.load_file(xml, max_depth=max_depth, spp=spp, rr_depth=rr_depth, **kScenes[scene]["params"])

    start = time.perf_counter()
    image = mi.render(scene_obj)
    if hasattr(image, "numpy"):
        image.numpy()                                     # JIT variants are lazy: force evaluation before timing
    seconds = time.perf_counter() - start

    os.makedirs(os.path.dirname(path), exist_ok=True)
    mi.util.write_bitmap(path, image, write_async=False)   # async (default) may still be writing when read back
    return path, seconds


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--variant", default=kDefaultVariant, help="Mitsuba variant (cuda_ad_rgb, scalar_rgb, ...)")
    parser.add_argument("--scene", choices=list(kScenes), help="render only this scene variant")
    parser.add_argument("--force", action="store_true", help="re-render existing references")
    args = parser.parse_args()

    for config in kReferenceConfigs:
        if args.scene and config["scene"] != args.scene:
            continue
        path, seconds = render_reference(**config, variant=args.variant, force=args.force)
        status = "exists, skipped" if seconds is None else f"{seconds:.1f} s"
        print(f"{config['scene']:12s} max_depth {config['max_depth']}, {config['spp']} spp, "
              f"rr_depth {config['rr_depth']}: {os.path.relpath(path)} ({status})")


if __name__ == "__main__":
    main()
