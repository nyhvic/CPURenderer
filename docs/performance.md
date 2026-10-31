# Performance log

## Rules
- Release build, run without debugger (Ctrl+F5)
- Same settings, 5 runs, record the min / median
- Compare only within the same machine section
- Record the commit hash of the measured code

## format
| Date | Commit | Scene | Res | spp | Mode(maxDepth) | Threads | Render ms (min / median of 5) | Notes |
|---|---|---|---|---|---|---|---|---|

## Machine A
AMD Ryzen 7 7800X3D 8-Core Processor (4.20 GHz), 8/16, Windows <25H2>, MSVC <18.10.3>

| Date | Commit | Scene | Res | spp | Mode | Threads | Render ms (min / median of 5) | Notes |
|---|---|---|---|---|---|---|---|---|

### 64spp
| 2026-10-23 | Add direct light integrator (day15B) | Cornell (36 tris) | 800×450 | 64 | Normal | 16 | 266.22 ms / 279.983 ms | Day 15 baseline: camera rays only |
| 2026-10-23 | Add direct light integrator (day15B) | Cornell (36 tris) | 800×450 | 64 | Visibility | 16 | 454.455 ms / 466.378 ms | + light sample, shadow ray |
| 2026-10-23 | Add direct light integrator (day15B) | Cornell (36 tris) | 800×450 | 64 | Direct | 16 | 461.781 ms / 465.858 ms | + BSDF eval |
| 2026-10-24 | Add : BSDF sampling, indirect render (day 16) | Cornell (36 tris) | 800×450 | 64 | PathBSDF(d8) | 16 | 1677.6 ms / 1692.48 ms | BSDF sampling, indirect |
| 2026-10-27 | Feat : add path tracing using NEE+BDSF sampling MIS(day17) | Cornell (36 tris) | 800×450 | 64 | Path(d8) | 16 | 2773.16 ms / 2815.16 ms | Path tracing with MIS |
| 2026-10-27 | Feat : russian roulette to Path(day 18) | Cornell (36 tris) | 800×450 | 64 | Path(d8, r5) | 16 | 2080.61 ms / 2189.3 ms | Path tracing with MIS |

### 256spp
| 2026-10-30 | Feat : russian roulette to Path(day 18) | Cornell (36 tris) | 800×450 | 256 | Path(d1) | 16 | 3130.13 ms / 3203.9 ms | direct, 256spp to compare with ref d2 |
| 2026-10-30 | Feat : russian roulette to Path(day 18) | Cornell (36 tris) | 800×450 | 256 | Path(d8, r5) | 16 | 8429.01 ms / 8546.6 ms | d8, r5 256spp to compare with ref d9 |


## Reference Compare
mitsuba 3.8.0, same scene, 4096spp

| Date | Commit | Ours | Reference | Mean ratio | RMSE | relMSE | Block median | Block max | Note |
|---|---|---|---|---|---|---|---|---|---|
| 2026-10-31 |  | Path d1, 256 spp | d2 4096 spp, cuda_ad_rgb | 0.9999 | 0.00085 | 2.976e-05 | 0.04 % | 0.92 % |  |
| 2026-10-31 |  | Path d8 rr5, 256 spp | d9 4096 spp, cuda_ad_rgb | 1.0002 | 0.00295 | 3.974e-04 | 0.12 % | 1.13 % |  |