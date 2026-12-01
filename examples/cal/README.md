# Calibration models

Placeholder models. None of these has been printed or measured on a real machine yet. Geometry below is the CAD nominal, checked on the STEP and STL. A print that matches it is still required before any of these is treated as proven. Do not close related issues from these files alone.

Built in SolidCraft. Units are millimetres. Origin is the part's minimum X/Y/Z corner. Z is up from the bed. Sizes are exact nominals with no compensation, fillets, or chamfers. Top-face labels are recessed 0.30 mm.

Each part has a binary STL and an AP242 STEP. CAMpanion slices the STL. The STEP is the same solid.

These are not example printer or process settings. Job files elsewhere in `examples/` that use example values remain example values for tests only, not recommendations.

| Part | Size (mm) | What it is for |
|---|---|---|
| `cal_dim` | 50 × 40 × 20 | FDM and resin dimensional check. 50 × 20 × 4 mm plate with through holes Ø2, Ø4, Ø6, Ø8, Ø10, fused to a 20 mm cube. |
| `cal_fdm_bridge` | 41 × 32 × 8.5 | FDM bridges of 15 mm and 25 mm clear span, and a 45° underside wedge. One solid. |
| `cal_sla_fine` | 48 × 24 × 8 | Resin fine-feature check: thin walls, slots, and pins. |
| `cal_sla_support` | 48 × 16 × 8.5 | Resin support check. Three pads A, B, C, each with an unsupported underside. |
| `wave_ledge` | 32 × 30 × 7 | First wave-overhang check. One fused solid. The hole is a true Ø5 cylinder. This is not the older mesh in `examples/fff/wave_ledge.stl`. |
| `cal_wave_angles` | 48.5 × 16.392 × 12 | Wave start on 0°, 30°, 45°, and 60° undersides (bed-to-face). Angled-wave generation is not in CAMpanion yet. Until it is, the sloped bays slice as ordinary walls. |

`examples/fff/example_wave.fff.json` still slices `examples/fff/wave_ledge.stl`. That older mesh is kept so the existing example G-code stays unchanged. Print `examples/cal/wave_ledge.stl` for the physical wave check.
