# Performance log

## Rules
- Release build, run without debugger (Ctrl+F5)
- Same settings, 5 runs, record the min / median
- Compare only within the same machine section
- Record the commit hash of the measured code

## format
| Date | Commit | Scene | Res | spp | Mode | Threads | Render ms (min / median of 5) | Notes |
|---|---|---|---|---|---|---|---|---|

## Machine A
AMD Ryzen 7 7800X3D 8-Core Processor (4.20 GHz), 8/16, Windows <25H2>, MSVC <18.10.3>

| Date | Commit | Scene | Res | spp | Mode | Threads | Render ms (min / median of 5) | Notes |
|---|---|---|---|---|---|---|---|---|
| 2026-10-23 | Add direct light integrator (day15B) | Cornell (36 tris) | 800×450 | 64 | Normal | 16 | 266.22 ms / 279.983 ms | Day 15 baseline: camera rays only |
| 2026-10-23 | Add direct light integrator (day15B) | Cornell (36 tris) | 800×450 | 64 | Visibility | 16 | 454.455 ms / 466.378 ms | + light sample, shadow ray |
| 2026-10-23 | Add direct light integrator (day15B) | Cornell (36 tris) | 800×450 | 64 | Direct | 16 | 461.781 ms / 465.858 ms | + BSDF eval |