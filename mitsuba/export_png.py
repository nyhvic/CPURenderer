"""Convert PFM / PPM renders to PNG for the repository (GitHub shows PNG inline, PFM is 4 MB and not viewable).

Usage (from the mitsuba/ folder):
    python export_png.py ../output/day24_glass_d8_256spp.pfm --out-dir ../outputexample
    python export_png.py ../output/*.pfm --out-dir ../outputexample --exposure 1.5
    python export_png.py ../outputexample/*.pfm ../outputexample/*.ppm --out-dir ../outputexample   # old examples

PFM (linear HDR): same display conversion as the renderer's savePPM / toRGB8 (clip to [0, 1], gamma 1/2.2), so the PNG
looks like render.ppm and the viewer. NaN pixels become magenta, like toRGB8. --exposure applies to PFM only.
PPM (already 8-bit display values): copied pixel for pixel.
PFM stays local (output/ is git-ignored).
"""

import argparse
import glob
import os
import sys

import numpy as np
from PIL import Image

from compare import read_pfm, tonemap


def load_display_image(path, exposure):
    """PFM → tone mapped 8-bit image, PPM → as is."""
    if path.lower().endswith(".ppm"):
        return Image.open(path).convert("RGB")
    image = read_pfm(path)
    nan = np.isnan(image).any(axis=2)
    rgb = tonemap(np.nan_to_num(image, nan=0.0), exposure)
    rgb8 = (rgb * 255.0 + 0.5).astype(np.uint8)          # same rounding as linearToSrgb8
    rgb8[nan] = (255, 0, 255)
    return Image.fromarray(rgb8)


def to_png(path, out_dir, exposure):
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, os.path.splitext(os.path.basename(path))[0] + ".png")
    load_display_image(path, exposure).save(out, optimize=True)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("inputs", nargs="+", help="PFM / PPM files (wildcards work on Windows too)")
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--exposure", type=float, default=1.0)
    args = parser.parse_args()

    paths = [p for pattern in args.inputs for p in (glob.glob(pattern) or [pattern])]
    failed = 0
    for path in paths:
        try:
            out = to_png(path, args.out_dir, args.exposure)
            print(f"{path} -> {out} ({os.path.getsize(out) // 1024} KB)")
        except (OSError, ValueError) as e:
            print(f"{path}: {e}")
            failed += 1
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())