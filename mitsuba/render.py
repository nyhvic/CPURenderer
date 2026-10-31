"""Render Mitsuba reference images for CPURenderer.

Usage (from anywhere):
    python mitsuba/render.py                 # renders every entry of kReferenceConfigs (skips existing files)
    python mitsuba/render.py --force         # re-render even if the file exists
    python mitsuba/render.py --variant scalar_rgb

From Python / the notebook:
    import render
    path, seconds = render.render_reference(max_depth=9, spp=4096)

The scene values live in scenes/cornell_box.xml; this file only chooses max_depth / spp / rr_depth / variant.
References are not committed (output/ is git-ignored): kReferenceConfigs is the record of how they were made.
"""

import argparse
import os
import time

kHere = os.path.dirname(os.path.abspath(__file__))
kSceneFile = os.path.join(kHere, "scenes", "cornell_box.xml")
kOutputDir = os.path.join(kHere, "output")

# cuda_ad_rgb (GPU) and scalar_rgb (CPU) give the same result (both RGB). Never a spectral variant.
kDefaultVariant = "cuda_ad_rgb"
kRROff = 100                      # rr_depth > max_depth → no Russian roulette (lowest noise for references)

# ours maxDepth D ↔ Mitsuba max_depth D + 1
kReferenceConfigs = [
    {"max_depth": 2, "spp": 4096, "rr_depth": kRROff},   # ours maxDepth 1 (direct lighting)
    {"max_depth": 9, "spp": 4096, "rr_depth": kRROff},   # ours maxDepth 8 (full GI)
]


def reference_path(max_depth, spp, rr_depth=kRROff):
    """output/ref_d<max_depth>_<spp>spp.pfm, '_rr<k>' added only when RR is on."""
    rr = "" if rr_depth > max_depth else f"_rr{rr_depth}"
    return os.path.join(kOutputDir, f"ref_d{max_depth}{rr}_{spp}spp.pfm")


def render_reference(max_depth, spp, rr_depth=kRROff, variant=kDefaultVariant, force=False, path=None):
    """Render one reference. Returns (path, seconds); seconds is None when an existing file was reused."""
    path = path or reference_path(max_depth, spp, rr_depth)
    if os.path.exists(path) and not force:
        return path, None

    import mitsuba as mi                                  # imported here so compare-only use needs no Mitsuba
    mi.set_variant(variant)
    scene = mi.load_file(kSceneFile, max_depth=max_depth, spp=spp, rr_depth=rr_depth)

    start = time.perf_counter()
    image = mi.render(scene)
    if hasattr(image, "numpy"):
        image.numpy()                                     # JIT variants are lazy: force evaluation before timing
    seconds = time.perf_counter() - start

    os.makedirs(os.path.dirname(path), exist_ok=True)
    mi.util.write_bitmap(path, image)
    return path, seconds


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--variant", default=kDefaultVariant)
    parser.add_argument("--force", action="store_true", help="re-render existing references")
    args = parser.parse_args()

    for config in kReferenceConfigs:
        path, seconds = render_reference(**config, variant=args.variant, force=args.force)
        status = "exists, skipped" if seconds is None else f"{seconds:.1f} s"
        print(f"max_depth {config['max_depth']}, {config['spp']} spp, rr_depth {config['rr_depth']}: "
              f"{os.path.relpath(path)} ({status})")


if __name__ == "__main__":
    main()