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

## F2 second part (0.35.0)

Re-run with CAMpanion 0.35.0 and PrusaSlicer 2.8.1 using the same comparison script, extended to
count wipe moves (moves with negative E) and to measure bridge moves on one layer. Both programs
get the same bridge values: flow 80 %, 25 mm/s, fan 100 %. PrusaSlicer has `thick_bridges`,
`overhangs` and dynamic overhang speeds turned off, because CAMpanion has neither thick bridges
nor bridged perimeters. Output only; neither has been printed.

| Variant | Filament CAMpanion / PrusaSlicer (mm) | Path length (mm) | Retractions in place / wipe moves | Bounds |
| --- | --- | --- | --- | --- |
| Block, lines (routing only) | 706.7 / 773.7 (−8.7 %) | 20 862 / 22 668 (−8.0 %) | 302 / 0 vs 217 / 0 | ≤ 0.02 mm |
| Block, internal bridges | 702.2 / 773.7 (−9.2 %) | 20 862 / 22 668 (−8.0 %) | 302 / 0 vs 217 / 0 | ≤ 0.02 mm |
| Block, wipe (CAMpanion 1.5 mm, PrusaSlicer `wipe = 1`) | 706.7 / 773.7 (−8.7 %) | 20 862 / 22 668 (−8.0 %) | 1 / 920 vs 50 / 527 | ≤ 0.02 mm |
| Two pillars under a deck (`examples/fff/bridge_deck.stl`) | 1 166.6 / 1 271.5 (−8.2 %) | 35 181 / 37 514 (−6.2 %) | 236 / 0 vs 245 / 0 | ≤ 0.02 mm |

- **Travel routing** does not change the extrusion: filament and path length are the same as in
  0.34 for the block. The tests check that no travel inside an island crosses its external
  perimeter. The script does not measure travel paths.
- **Wipe**: CAMpanion wipes on every retracted travel after printing, so only the end-of-print
  retraction stays in place. One wipe is written as several moves when it follows a curve or turns
  a corner, which is why it shows more wipe moves.
- **Bridge direction**: on the deck's first layer (Z 10.2), both programs lay the bridge lines
  along X, from pillar to pillar (the most common direction by length is 0° in both).
- **Bridge extrusion**: on that layer CAMpanion's bridge moves extrude 30.7 mm against
  PrusaSlicer's 39.5 mm. PrusaSlicer's bridge lines also cover 1 418 mm of path against 1 117 mm;
  they run further onto the pillars than CAMpanion's anchor of one bead spacing. The whole layer is
  17 % lighter; the layer above is within 4 %.
- **Internal bridges** (block, Z 9.4): the lengths match (604 / 612 mm of bridge path, both at
  45°). CAMpanion extrudes about 37 % less there, because it lays a solid bead at the user's 80 %
  flow, while PrusaSlicer's internal bridge extrudes about 1.6 times as much per millimetre. Until
  a print shows which is better, `flow_percent` is the user's control. Z 9.2 (the last sparse
  layer) is still lighter than PrusaSlicer's, because CAMpanion has no infill anchors yet (0.36).

## F2 third part (0.36.0)

Re-run with CAMpanion 0.36.0 and PrusaSlicer 2.8.1. The comparison script now also sums path
length and filament per feature (CAMpanion `;FEATURE`, PrusaSlicer `;TYPE:`) and, for one layer,
the wall length printed at or below a speed. The settings are those of 0.35 plus, in both
programs: infill anchors of 2.5 mm (`infill_anchor` = `infill_anchor_max` = 2.5), gap fill at
20 mm/s, and for the support part the values of `examples/fff/example_support.fff.json`. Output
only; neither has been printed.

| Variant | Filament CAMpanion / PrusaSlicer (mm) | Path length (mm) | Retractions | Bounds |
| --- | --- | --- | --- | --- |
| Block, anchors 2.5 mm | 724.1 / 773.7 (−6.4 %) | 21 378 / 22 668 (−5.7 %) | 302 / 217 | ≤ 0.02 mm |
| Block, anchors and gap fill | 724.1 / 773.7 (−6.4 %) | 21 378 / 22 668 (−5.7 %) | 302 / 217 | ≤ 0.02 mm |
| Post under a slab, fin (`examples/fff/overhang_tee.stl`) | 702.4 / 798.3 (−12.0 %) | 21 133 / 21 268 (−0.6 %) | 255 / 261 | see below |

- **Anchors**: the block's filament gap to PrusaSlicer drops from −8.7 % (0.35, where PrusaSlicer
  anchored with its own defaults) to −6.4 %. PrusaSlicer's total is the same with either anchor
  setting (773.7 mm), so its anchors are limited by the room along the infill edge, not by the
  setting. The remaining difference was not broken down further in this run.
- **Gap fill**: neither program writes gap fill on the block; there are no gaps there.
- **Gap fill on the 2 mm fin**: CAMpanion writes 843 mm of gap fill (22.6 mm of filament) down the
  fin's middle. PrusaSlicer writes none: its default perimeter generator (Arachne) widens the
  perimeters instead. CAMpanion's perimeters plus gap fill come to 168.2 mm of filament, against
  PrusaSlicer's perimeters at 166.3 mm.
- **Supports**: PrusaSlicer prints support on its own heights (79 layers against 55), so the
  per-layer rows do not line up; the per-feature totals do. Support: 3 987 mm / 135.4 mm of
  filament against 4 393 mm / 196.2 mm. Interface: 655 mm / 22.2 mm against 487 mm / 22.9 mm.
  PrusaSlicer's first support layer is dense and grown outwards (1 166 mm of path against
  CAMpanion's 108 mm), and its support reaches about 4.8 mm beyond the slab's outline; CAMpanion's
  stays inside the overhang (X 95.00 … 125.00). That is most of the filament difference.
- **Overhang slowdown**: on the slab's first layer (Z 8.2), CAMpanion prints 113.7 of 153.1 mm of
  walls at or below 15 mm/s, PrusaSlicer 120.2 of 153.0 mm. PrusaSlicer's table has fixed rows at
  0, 25, 50 and 75 % overlap (set to 10, 15, 15 mm/s and 100 %); CAMpanion's has the two rows of
  the example (0 % → 10, 50 % → 15).
- **Bridges over the support**: both programs treat the slab's underside as a bridge (CAMpanion
  385 mm bridge plus 589 mm internal bridge, PrusaSlicer 1 118 mm of bridge infill).
- **Travel between islands** is not measured by the script; the tests check that no travel
  crosses an island that holds neither end.
