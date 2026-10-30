import mitsuba as mi
import drjit as dr
import os

mi.set_variant("cuda_ad_rgb")

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
xml_path = os.path.join(BASE_DIR, "scenes", "cornell_box.xml")
output_dir = os.path.join(BASE_DIR, "output")
os.makedirs(output_dir, exist_ok=True)

configs = [
    {"max_depth": 2, "spp": 4096},   # ours maxDepth 1 (direct)
    {"max_depth": 9, "spp": 4096},   # ours maxDepth 8 (full GI)
]
for c in configs:
    scene = mi.load_file(xml_path, **c)
    image = mi.render(scene)
    out_path = os.path.join(output_dir, f"ref_d{c['max_depth']}_{c['spp']}spp.pfm")
    mi.util.write_bitmap(out_path, image)
