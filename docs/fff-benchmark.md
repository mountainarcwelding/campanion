# FFF benchmark against PrusaSlicer (F1)

A side-by-side output comparison, as the [FDM plan](fdm-plan.md#test-strategy) asks. No code was
shared: PrusaSlicer 2.8.1 was run as a separate program and only its G-code output was measured.
Neither output has been printed.

**Part:** `examples/fff/block_with_hole.stl`, a 20 × 20 × 10 mm block with an 8 mm through hole.
**Settings:** `examples/fff/example.fff.json` and the example printer and filament (example values
for tests only), matched in PrusaSlicer: 0.2 mm layers, widths 0.45 / 0.4 top / 0.5 first layer,
2 perimeters, 4 top and 3 bottom layers, 20 % rectilinear infill at 45°, one skirt loop at 3 mm,
no brim, aligned seam, retraction 0.8 mm at 35 mm/s over 1 mm travel, 0.2 mm lift, the same speeds
and cooling, thin walls and gap fill off, Marlin 2 flavour with absolute E.

Both files were read by the same small script, which skips the start and end G-code and sums
extrusion and extruding path length per layer.

| | CAMpanion 0.33.0 | PrusaSlicer 2.8.1 | Difference |
| --- | --- | --- | --- |
| Layers | 50 | 50 | 0 |
| Filament pushed (mm) | 706.7 | 777.4 | −9.1 % |
| Extruding path length (mm) | 20 862 | 22 606 | −7.7 % |
| Retractions | 302 | 217 | +85 |
| Extrusion XY bounds (mm) | 96.75 … 123.25 | 96.77 … 123.23 | ≤ 0.02 |

Per layer:

- **Solid layers** (bottom 3, top 3): path length and filament within about 1.8 %. Filament per mm
  of path is the same, so the bead model agrees.
- **Sparse layers**: about 10 % shorter in CAMpanion. PrusaSlicer adds infill anchors (short runs
  along the inner perimeter joining infill lines), which F1 does not.
- **First solid layers over sparse infill** (Z 9.2 and 9.4): PrusaSlicer prints the first layer
  over infill as an internal bridge with extra flow (+27 % and +25 % filament there). F1 has no
  bridge detection; that is F2.
- **Retractions**: F1 joins infill lines only where the connector is short and crosses no edge;
  elsewhere it travels and retracts. PrusaSlicer's anchors and travel routing avoid more of them.

Conclusion: geometry (layer count, outlines, bounds) and flow per mm match. The total difference
comes from features F1 does not have yet (infill anchors, internal bridges), not from a flow error.

## F2 first part (0.34.0)

Same part, same settings and the same script, re-run with CAMpanion 0.34.0 and PrusaSlicer 2.8.1.
Only one setting changes per row, in both programs: `infill.pattern` (`fill_pattern`) or
`top_fill` (`top_fill_pattern`). Output only; neither has been printed.

| Variant | Filament CAMpanion / PrusaSlicer (mm) | Path length (mm) | Retractions | Bounds |
| --- | --- | --- | --- | --- |
| Lines, zigzag tops (as 0.33) | 706.7 / 777.4 (−9.1 %) | 20 862 / 22 606 (−7.7 %) | 302 / 217 | ≤ 0.02 mm |
| Grid infill | 682.5 / 756.8 (−9.8 %) | 20 149 / 21 998 (−8.4 %) | 388 / 261 | ≤ 0.02 mm |
| Gyroid infill | 734.1 / 764.5 (−4.0 %) | 21 672 / 22 206 (−2.4 %) | 344 / 268 | ≤ 0.02 mm |
| Monotonic tops | 706.3 / 777.6 (−9.2 %) | 20 850 / 22 610 (−7.8 %) | 328 / 218 | ≤ 0.02 mm |

- **Lines** output is unchanged from 0.33 apart from the 0.33.1 first approach.
- **Grid**: sparse layers are about 11 % lighter than PrusaSlicer's, as with lines; the gap is the
  infill anchors CAMpanion does not have yet. More retractions, because a crossing grid has more
  line ends that cannot be joined by a short connector.
- **Gyroid**: sparse layers within about 2–6 %. The curve pieces cut by the boundary are joined
  with the same short-connector rule as the zigzag lines; before that join (during development)
  the same part had 906 retractions.
- **Monotonic tops**: the top layer is 1.3 % shorter than zigzag (fewer connectors) and has more
  travel breaks (+26 retractions), the expected cost of laying every row in order.
- The first solid layer over sparse infill (Z 9.4) is still about 25 % lighter than PrusaSlicer's
  internal bridge layer; bridges are planned for the next release.
