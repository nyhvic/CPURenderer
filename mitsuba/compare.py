"""Compare a CPURenderer image with a Mitsuba reference (both PFM, linear RGB).

Usage (from the mitsuba/ folder):
    python compare.py ours.pfm output/ref_d9_4096spp.pfm
    python compare.py ours.pfm ref.pfm --diff output/diff.png --label "Path d8 rr5, 256 spp" --ref-label "d9 4096 spp"

Metrics:
    mean ratio   per channel, whole image            → overall energy bias (units, materials)
    RMSE         sqrt(mean((o - r)^2)), masked         → noise + bias
    relMSE       mean((o - r)^2 / (r^2 + eps)), masked → relative error, dark areas count too
    blocks       b x b block means of intensity        → local bias (noise averages out, bias stays)
    flip check   RMSE of 8px block averages: as is / mirrored / upside down → image orientation mistakes

Mask: pixels whose reference intensity >= --mask-max (emitters) plus a --mask-dilate px ring around them are excluded
      from RMSE / relMSE. Partially covered edge pixels (17 vs ~0.06) have huge jitter variance:
      in a direct-lighting 256 spp render, 0.05% of the pixels carried ~30% of the squared error.
Intensity = plain channel mean (not luminance; luminance is defined later with a cited source).

Exit code: 1 if the images differ in size or contain NaN / Inf, else 0.
"""

import argparse
import datetime
import sys

import numpy as np

kRelMSEEpsilon = 1e-2


def read_pfm(path):
    """PFM → (H, W, 3) float64, rows top to bottom."""
    with open(path, "rb") as f:
        header = f.readline().strip()
        if header == b"PF":
            channels = 3
        elif header == b"Pf":
            channels = 1
        else:
            raise ValueError(f"{path}: not a PFM file (header {header!r})")
        width, height = map(int, f.readline().split())
        scale = float(f.readline())
        dtype = "<f4" if scale < 0 else ">f4"
        data = np.frombuffer(f.read(), dtype=dtype)

    expected = width * height * channels
    if data.size != expected:
        raise ValueError(f"{path}: expected {expected} floats, got {data.size} (truncated file?)")

    image = data.reshape(height, width, channels)[::-1].astype(np.float64)   # PFM stores bottom row first
    if channels == 1:
        image = np.repeat(image, 3, axis=2)
    return image


def intensity(image):
    return image.mean(axis=2)


def check_image(name, image):
    """Print NaN / Inf / negative counts, return True if usable."""
    nan = int(np.isnan(image).sum())
    inf = int(np.isinf(image).sum())
    neg = int((image < 0).sum())
    print(f"  {name:5s}: {image.shape[1]}x{image.shape[0]}, NaN {nan}, Inf {inf}, negative {neg}, "
          f"max {np.nanmax(image):.3f}")
    return nan == 0 and inf == 0


def dilate(mask, radius):
    """Grow a boolean mask by `radius` pixels (square neighborhood), no wrap-around at the borders."""
    if radius <= 0:
        return mask.copy()
    h, w = mask.shape
    padded = np.pad(mask, radius, mode="constant", constant_values=False)
    out = np.zeros_like(mask)
    for dy in range(2 * radius + 1):
        for dx in range(2 * radius + 1):
            out |= padded[dy:dy + h, dx:dx + w]
    return out


def emitter_mask(ref, mask_max=1.0, mask_dilate=2):
    """True = pixel used for RMSE / relMSE. Emitters (ref >= mask_max) and a ring of `mask_dilate` px are excluded."""
    return ~dilate(intensity(ref) >= mask_max, mask_dilate)


def rmse(ours, ref, mask):
    return float(np.sqrt(((ours - ref) ** 2)[mask].mean()))


def metrics(ours, ref, mask):
    return {
        "mean_ratio": ours.mean(axis=(0, 1)) / ref.mean(axis=(0, 1)),
        "rmse": rmse(ours, ref, mask),
        "relmse": float(((ours - ref) ** 2 / (ref ** 2 + kRelMSEEpsilon))[mask].mean()),
        **flip_check(ours, ref),
    }


def _downsample(image, block):
    h, w = image.shape[0] // block * block, image.shape[1] // block * block
    return image[:h, :w].reshape(h // block, block, w // block, block, -1).mean(axis=(1, 3))


def flip_check(ours, ref, block=8):
    """RMSE of block-averaged images: as is / mirrored / upside down. Block averaging removes most pixel noise,
    so a correct orientation stays clearly better even with caustic fireflies."""
    o, r = _downsample(ours, block), _downsample(ref, block)
    err = lambda a: float(np.sqrt(((a - r) ** 2).mean()))
    return {"flip_rmse": err(o), "rmse_mirror_lr": err(o[:, ::-1]), "rmse_flip_ud": err(o[::-1])}


def _block_means(image, block):
    h, w = image.shape[0] // block * block, image.shape[1] // block * block
    return intensity(image[:h, :w]).reshape(h // block, block, w // block, block).mean(axis=(1, 3))


def block_rel_map(ours, ref, block, low=0.01, high=1.0):
    """(H/b, W/b) map of relative block differences (ours - ref) / ref, NaN where the block is not valid."""
    o, r = _block_means(ours, block), _block_means(ref, block)
    rel = np.full(r.shape, np.nan)
    valid = (r > low) & (r < high)                     # skip black background and emitter blocks
    rel[valid] = (o[valid] - r[valid]) / r[valid]
    return rel


def block_stats(ours, ref, block, low=0.01, high=1.0):
    rel = block_rel_map(ours, ref, block, low, high)
    rel = rel[np.isfinite(rel)]
    if rel.size == 0:
        return None
    return {
        "count": int(rel.size),
        "mean": float(rel.mean()),                     # signed: ~0 = no bias, noise cancels
        "median": float(np.median(np.abs(rel))),
        "p95": float(np.percentile(np.abs(rel), 95)),
        "max": float(np.abs(rel).max()),
    }


def diff_rgb(ours, ref, scale):
    """Signed difference as RGB in [0, 1]: red = ours brighter, blue = ours darker, |d| / scale clipped to 1."""
    d = intensity(ours) - intensity(ref)
    rgb = np.zeros(d.shape + (3,))
    rgb[..., 0] = np.clip(d / scale, 0.0, 1.0)
    rgb[..., 2] = np.clip(-d / scale, 0.0, 1.0)
    return rgb


def save_diff(ours, ref, path, scale):
    from PIL import Image

    Image.fromarray((diff_rgb(ours, ref, scale) * 255.0 + 0.5).astype(np.uint8)).save(path)


def tonemap(image, exposure=1.0, gamma=2.2):
    """Linear HDR → display [0, 1], same as our savePPM (clip + gamma 1/2.2)."""
    return np.clip(image * exposure, 0.0, 1.0) ** (1.0 / gamma)


def compare_images(ours, ref, block=25, mask_max=1.0, mask_dilate=2):
    """All metrics in one dict (used by main() and the notebook)."""
    if ours.shape != ref.shape:
        raise ValueError(f"size mismatch: ours {ours.shape}, ref {ref.shape}")
    mask = emitter_mask(ref, mask_max, mask_dilate)
    result = metrics(ours, ref, mask)
    result["masked_out"] = int((~mask).sum())
    result["blocks"] = block_stats(ours, ref, block)
    result["block_size"] = block
    return result


def print_report(result):
    ratio = result["mean_ratio"]
    b = result["blocks"]
    print(f"masked out (emitter + ring) : {result['masked_out']} px")
    print(f"mean ratio (ours / ref)     : R {ratio[0]:.5f}  G {ratio[1]:.5f}  B {ratio[2]:.5f}")
    print(f"RMSE                        : {result['rmse']:.6f}")
    print(f"relMSE (eps {kRelMSEEpsilon:g})           : {result['relmse']:.6e}")
    print(f"flip check (8px blocks)     : as is {result['flip_rmse']:.5f}, mirrored {result['rmse_mirror_lr']:.5f}, "
          f"upside down {result['rmse_flip_ud']:.5f} (flipped should be much larger)")
    if min(result["rmse_mirror_lr"], result["rmse_flip_ud"]) < 2.0 * result["flip_rmse"]:
        print("  WARNING: a flipped image matches almost as well — check image orientation")
    if b is None:
        print(f"blocks ({result['block_size']}px)                 : no valid blocks")
    else:
        print(f"blocks ({result['block_size']}px, {b['count']} valid)   : signed mean {b['mean'] * 100:+.3f}%, "
              f"|rel| median {b['median'] * 100:.3f}%, p95 {b['p95'] * 100:.3f}%, max {b['max'] * 100:.3f}%")


kTableHeader = "| Date | Commit | Ours | Reference | Mean ratio | RMSE | relMSE | Block median | Block max | Note |"


def table_row(result, label="", ref_label="", note=""):
    """One row for docs/performance.md, "Reference Compare" section (Commit left empty)."""
    b = result["blocks"]
    blocks = "- | -" if b is None else f"{b['median'] * 100:.2f} % | {b['max'] * 100:.2f} %"
    return (f"| {datetime.date.today().isoformat()} |  | {label} | {ref_label} | {float(result['mean_ratio'].mean()):.4f} | "
            f"{result['rmse']:.5f} | {result['relmse']:.3e} | {blocks} | {note} |")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("ours")
    parser.add_argument("ref")
    parser.add_argument("--diff", help="write signed difference image (PNG)")
    parser.add_argument("--diff-scale", type=float, default=0.02, help="|difference| shown at full color")
    parser.add_argument("--block", type=int, default=25, help="block size in pixels")
    parser.add_argument("--mask-max", type=float, default=1.0, help="exclude pixels with ref intensity >= this")
    parser.add_argument("--mask-dilate", type=int, default=2, help="also exclude this many px around emitters")
    parser.add_argument("--label", default="", help="ours, for the table row (e.g. 'Path d8 rr5, 256 spp')")
    parser.add_argument("--ref-label", default="", help="reference, for the table row (e.g. 'd9 4096 spp')")
    args = parser.parse_args()

    ours, ref = read_pfm(args.ours), read_pfm(args.ref)
    print("images")
    ok = check_image("ours", ours) & check_image("ref", ref)
    if ours.shape != ref.shape:
        print(f"size mismatch: ours {ours.shape}, ref {ref.shape}")
        return 1
    if not ok:
        print("NaN / Inf found, metrics would be meaningless")
        return 1

    result = compare_images(ours, ref, args.block, args.mask_max, args.mask_dilate)
    print_report(result)
    if args.diff:
        save_diff(ours, ref, args.diff, args.diff_scale)
        print(f"diff image                  : {args.diff} (red = ours brighter, blue = darker, "
              f"full color at {args.diff_scale:g})")

    print()
    print(kTableHeader)
    print(table_row(result, args.label, args.ref_label))
    return 0


if __name__ == "__main__":
    sys.exit(main())
