# Planar FFF (FDM) slicing

This is the implementation plan for step 8 of `docs/processes-plan.md` (M12 baseline: planar
fused-filament printing). It replaces the draft on the unmerged `docs/fff-plan` branch. The main
changes are that a printer post now ships in the first milestone, so a sliced part can go to a
printer, and that wave overhangs follow the wave-propagation method described below rather than
recursive arcs.

FFF and FDM mean the same process here. Code and file keys use `fff`.

## Ground rules

- **Clean room.** No code from PrusaSlicer, Slic3r, SuperSlicer, OrcaSlicer, Bambu Studio, Cura,
  CuraEngine, Clipper, arc-overhang, the wave-overhang forks, or any other slicer. Their manuals,
  help pages, published papers, issue threads and user discussion are read for behaviour only. The
  arc-overhang scripts are GPL-3.0 and both wave-overhang forks are AGPL-3.0. Only their READMEs and
  public documentation pages were read for this plan, and nobody working on this reads their
  source. Running those programs to compare output (benchmarking) is fine.
- **No invented machine or material numbers.** Every temperature, speed, acceleration, fan level,
  retraction, line width, layer height, filament diameter, flow factor, bed size and overhang
  setting comes from the user's machine profile, filament file or job. A missing value is an error
  that names the key. CAMpanion ships no printer, filament or process presets with numbers in them.
  Examples and tests use values marked as example values, not meant for any printer.
- **Optional features are off unless asked for.** A feature with no block in the job (cooling
  slowdown, z-hop, brim, wave overhangs, …) does not run. If a block is present, every key in it is
  required. Essentials (layer height, line width, temperatures, retraction, speeds) have no "off"
  state, so leaving them out is a refusal.
- **Report every missing key at once.** A refusal lists every missing or invalid key in one
  message, so the user can fix the file in one pass.
- **Geometry tolerances are not machine data.** Internal snapping and simplification tolerances
  (the existing `Tolerance`) are numerical-method constants, not printer settings, and are allowed.
- **Derived values are definitions, not defaults.** For example, sparse infill spacing from a
  density is `line_width / density`, and bead cross-section from width and height uses a stated
  geometric model. These are documented formulas, not guessed machine numbers.

## What the established slicers ship

The table covers the current releases: PrusaSlicer 2.9.x, OrcaSlicer 2.3/2.4, Bambu Studio 2.x,
UltiMaker Cura 5.x and SuperSlicer 2.7 (beta). "Yes" means the feature is shipped. "?" means
it was not confirmed from a primary source for this plan. The last column
is the milestone in this plan.

| Feature | PrusaSlicer | OrcaSlicer | Bambu Studio | Cura | SuperSlicer | CAMpanion |
| --- | --- | --- | --- | --- | --- | --- |
| Classic perimeters (fixed width) | yes | yes | yes | no (variable only) | yes | F1 |
| Variable-width walls (Arachne-style) | yes (default) | yes (default) | yes | yes (default) | yes | F4 |
| Gap fill / thin walls | yes | yes | yes | yes | yes, extended | F2 (report-only in F1) |
| Rectilinear / zigzag infill | yes | yes | yes | yes | yes | F1 |
| Grid, triangles, cubic, gyroid, honeycomb | yes | yes | yes | yes | yes | F2 grid/gyroid, F4 others |
| Lightning, adaptive cubic, support cubic | yes | yes | yes | yes | partial | F4 |
| Top/bottom solid layers, monotonic | yes | yes | yes | yes | yes | F1 (monotonic in F2) |
| Ironing | yes | yes | yes | yes | yes | F4 |
| Seam: aligned / nearest / rear / random | yes | yes | yes | yes | yes | F1 aligned+rear, F2 rest |
| Seam painting, scarf seams | yes (scarf since 2.9) | yes | yes | ? | yes | F4 |
| Normal (grid/snug) supports | yes | yes | yes | yes | yes | F2 |
| Tree / organic supports | yes (organic) | yes | yes | yes | ? | F4 |
| Bridge detection, bridge flow/speed/fan | yes | yes | yes | yes | yes | F2 |
| Overhang slowdown by overlap | yes (dynamic) | yes | yes | partial | yes | F2 |
| Extra perimeters on overhangs | yes (experimental) | yes | ? | no | yes | not planned (waves cover it) |
| Arc overhangs | post-process script only | script only; requests open | no | no | no | F3 option (see below) |
| Wave overhangs | community fork only | community fork only | no | no | no | **F3** |
| Variable / adaptive layer height | yes | yes | yes | yes | yes | F4 |
| Retraction, wipe, z-hop | yes | yes | yes | yes (coasting too) | yes | F1 retraction + optional z-hop, F2 wipe |
| Travel avoiding perimeters (combing) | yes | yes | yes | yes | yes | F2 |
| Cooling: fan by layer, min layer time | yes | yes | yes | yes | yes | F1 |
| First-layer height, width, speed, temps | yes | yes | yes | yes | yes | F1 |
| Skirt, brim | yes | yes | yes | yes | yes | F1 |
| Brim ears, raft | partial | yes | yes | yes | yes | F4 |
| Multi-material (MMU, AMS, toolchanger, wipe tower) | yes | yes | yes | yes | yes | F4 (crib exists) |
| Modifiers / per-region settings | yes | yes | yes | yes | yes | F4 |
| Calibration prints (PA, flow, retraction) | partial | yes, built in | yes | plugins | yes | F4 |
| Flavours: Marlin, RepRap, Klipper | yes | yes | Bambu only | yes | yes | F1 Marlin + Prusa-Firmware |
| Thumbnails (PNG/QOI, binary G-code) | yes | yes | yes | yes | yes | F4 |
| Arc fitting (G2/G3) | yes | yes | yes | plugin | yes | F4 |

Newer and smaller projects: several from-scratch FFF slicers in Rust have appeared (for example
Fable Slicer and SlicerX, both early). None ships wave overhangs. SuperSlicer development has
largely stalled since its 2.7.62 beta (November 2025). OrcaSlicer is now the most common
recommendation for non-Prusa printers.

## What users love and complain about

Summary of forum, Reddit and issue-tracker discussion. Sources are linked.

**Most valued**

- **Built-in calibration and tuning tools** are the main reason people move to OrcaSlicer: pressure
  advance, flow and retraction tests
  ([r/3Dprinting comparison](https://www.reddit.com/r/3Dprinting/comments/1lri5ng/orca_slicer_vs_prusaslicer_vs_cura_my_honest_take/)).
- **Reliable, predictable output** is what PrusaSlicer users cite: "very reliable and predictable
  slicing" (same thread).
- **Organic/tree supports** use less material and leave fewer scars than grid supports. Grid or snug
  supports are still preferred under large flat overhangs
  ([r/3Dprinting](https://www.reddit.com/r/3Dprinting/comments/11wgoab/prusa_organic_supports_are_the_real_deal/),
  [Prusa KB](https://help.prusa3d.com/article/organic-supports_480131)).
- **Variable-width walls** give sharper text and thin features
  ([Prusa KB: Arachne](https://help.prusa3d.com/article/arachne-perimeter-generator_352769)).
- **Monotonic top surfaces plus ironing** for clean tops, and **per-object / variable layer height**
  ([r/OrcaSlicer](https://www.reddit.com/r/OrcaSlicer/comments/1n5va3o/psa_the_perobject_layer_heights_feature_is_awesome/)).
- **Gyroid infill** for strength in every direction, and because it never crosses itself in a
  layer, so the nozzle doesn't knock over crossings
  ([Prusa KB: infill patterns](https://help.prusa3d.com/article/infill-patterns_177130),
  [r/3Dprinting](https://www.reddit.com/r/3Dprinting/comments/1qoyqf6/why_gyroid_infil/)).
- **Dynamic overhang slowdown** (speed drops as overlap with the layer below drops)
  ([Prusa KB: speed settings](https://help.prusa3d.com/article/speed-settings_480325)).

**Most complained about**

- **Profile and settings management.** OrcaSlicer 2.4 hid users' custom presets after an update
  ([issue #14420](https://github.com/OrcaSlicer/OrcaSlicer/issues/14420),
  [r/OrcaSlicer](https://www.reddit.com/r/OrcaSlicer/comments/1uk7a9x/all_my_settings_and_profiles_are_gone_after/)).
  Cura's huge, scattered settings list is hard to tune
  ([r/3Dprinting](https://www.reddit.com/r/3Dprinting/comments/1oyerya/anyone_still_use_cura/)).
  *Plan response:* plain JSON files the user owns and versions, no hidden inheritance, and no
  silent preset migration (the same approach as machine files).
- **Slow slicing and memory use on complex models** (Cura 5.9:
  [UltiMaker forum](https://community.ultimaker.com/topic/46773-59-taking-huge-amount-of-memory-and-running-very-slowly/)).
  *Plan response:* per-layer work runs in parallel and is bounded, with caps like the resin slicer.
- **Variable-width wall artefacts**: gaps and short or missing thin walls
  ([PrusaSlicer #11463](https://github.com/prusa3d/PrusaSlicer/issues/11463),
  [#13977](https://github.com/prusa3d/PrusaSlicer/issues/13977)). Users fall back to classic
  perimeters. *Plan response:* classic first, and an area too thin for a perimeter is reported and
  shown in the preview, never silently dropped.
- **Seams and scarf seams.** Visible zits, and scarf seams ending up on the face side
  ([r/OrcaSlicer](https://www.reddit.com/r/OrcaSlicer/comments/1voxx9e/scarf_seams_make_it_even_worse/),
  [Orca #7326](https://github.com/OrcaSlicer/OrcaSlicer/issues/7326)).
- **Z-hop and stringing.** Z-hop can pull strings. Users want better wipe and combing instead
  ([PrusaSlicer #2507](https://github.com/prusa3d/PrusaSlicer/issues/2507),
  [Prusa KB](https://help.prusa3d.com/article/stringing-and-oozing_1805)). *Plan response:* z-hop is
  optional and off unless configured. Travel routing inside the part comes in F2.
- **"Extra perimeters on overhangs" starting in mid-air**
  ([PrusaSlicer #9480](https://github.com/prusa3d/PrusaSlicer/issues/9480),
  [forum](https://forum.prusa3d.com/forum/prusaslicer/what-is-the-extra-perimeters-on-overhangs-setting-actually-good-for/)).
- **Vendor lock-in and cloud requirements.** Bambu's authorization firmware pushed users to
  OrcaSlicer and LAN mode
  ([Filamentors](https://www.filamentors.com/news/bambu-authorization-control-orcaslicer)).
  *Plan response:* offline only, with plain G-code output.
- **Arc overhangs never got into a slicer.** The OrcaSlicer requests stay open, and the existing
  post-processing scripts are fragile (Python dependencies, wrong time estimates)
  ([Orca #6634](https://github.com/OrcaSlicer/OrcaSlicer/issues/6634),
  [#409](https://github.com/OrcaSlicer/OrcaSlicer/issues/409),
  [Fabbaloo](https://www.fabbaloo.com/news/try-out-the-arc-overhang-technique-in-prusaslicer-for-3d-printing-without-supports)).

## Wave overhangs: findings

**Arc overhangs (2022).** Steven McCulloch's method fills a horizontal overhang with concentric arcs.
The first arc is the largest arc centred on a supported edge. Later arcs grow from points on
earlier arcs until they hit the boundary, branching as needed, until the leftover gap is below a
threshold (half a line width in the proof of concept). Beads on one Z overlap slightly and fuse
sideways. Recommended conditions were printing cold, maximum part cooling, and about 5 mm/s or
slower. The author noted depth-first growth as a weakness and suggested breadth-first.
Sources: [Hackaday.io](https://hackaday.io/project/188704-arc-overhangs),
[README (read only for its description)](https://github.com/stmcculloch/arc-overhang/blob/main/README.md),
[CNC Kitchen](https://www.cnckitchen.com/blog/arc-overhangs-a-new-way-of-printing-without-supports).
Problems reported: rough undersides with dimples at arc starts ("nipple overhangs"), warping once
later layers cool on top, layers 0.1 to 0.5 mm thicker than planned, and 2 to 5 mm/s speeds.

**Wave overhangs (2026).** Janis A. Andersons, Solemé Sanchez and Tom Vaneker, *Wave-inspired
path-planning strategy for support-free horizontal overhangs in FDM*, Additive Manufacturing
Letters, 2026 ([doi:10.1016/j.addlet.2026.100392](https://doi.org/10.1016/j.addlet.2026.100392)).
Toolpaths follow Huygens' wavefront construction: every point on the current front is a source,
and the next front is the envelope at a fixed distance. Fronts diffract around concave corners and
holes. That fixes the two failures of earlier methods:

- Plain offsets of the supported edge leave unanchored pieces at concave corners. (That earlier
  method is attributed to a 2019 "Print on Air" paper.)
- Arc nuclei are short beads that droop before they cool.

The authors state three premises:

1. Each new track keeps a fixed distance to the previous one at every point.
2. Each track is as long as possible, so the previous one has time to solidify.
3. The method can fill any shape.

Reported results: up to 66% less sag than arc paths, 39% less material than a supported print, and
72% longer print time at about 2 mm/s in the overhang (PLA, a small bed-slinger). Sources:
[Fabbaloo](https://www.fabbaloo.com/news/support-free-horizontal-fff-overhangs-with-wave-based-toolpaths),
[author video](https://www.youtube.com/watch?v=IhAzIXTE-FE).

**Community slicer ports** (AGPL forks; only their public docs were read):
[PrusaSlicer-WaveOverhangs](https://github.com/stmcculloch/PrusaSlicer-WaveOverhangs) and
[OrcaSlicer-WaveOverhangs](https://github.com/dennisklappe/OrcaSlicer-WaveOverhangs), documented at
[waveoverhangs.com](https://waveoverhangs.com/)
([algorithm description](https://waveoverhangs.com/docs/algorithms),
[settings](https://waveoverhangs.com/docs/settings)). The publicly described behaviour:

- The seed is a narrow band of the overhang along the boundary with the layer below.
- Each step offsets the accumulated covered region outward by the line spacing, intersects it with
  the region the waves may fill, and emits the new boundary as a front.
- The loop stops when the new area falls below a threshold.
- Fronts are clipped half a line width inside the kept outer perimeter.
- Narrow necks can be split before propagation.
- Traversal is monotonic, zig-zag, or "start each line at its better-supported end".

They publish no presets, on purpose: the tuning space is large and untested. Reported practice:

- PLA with maximum cooling works. PETG, ABS and PC are likely to fail.
- About 1.5 to 2.5 mm/s in the wave region.
- Warping on large spans. Mitigations are "floor" layers above the wave with their own speed and
  fan, and corner reinforcement.
- Debug comments around wave blocks help users verify output.

## Wave overhang design for CAMpanion (clean room)

Written from the paper abstract, talks, articles and public documentation above. No source code
was consulted.

**Inputs per layer `n`:** the layer's islands `L_n` after perimeters are planned, and the previous
layer's islands `L_{n-1}`.

1. **Overhang.** `supported = offset(L_{n-1}, +s)`, where `s` is the job's
   `overhang.supported_width` in mm: how far a bead may extend past the layer below and still count
   as supported. It has no default. `overhang = L_n − supported`. Overhang areas smaller than the
   job's `wave.min_area` are left to normal paths.
2. **Wave region.** Keep the job's `wave.outer_perimeters` count of normal perimeters around the
   overhang. Everything inside them is the wave region `W`. The trim boundary is `W` inset by half
   the wave line width, minus the job's `wave.perimeter_overlap`.
3. **Seed.** `seed = overhang ∩ offset(supported, +wave.line_spacing)`, a band one spacing wide
   along the supported edge. An overhang component with no seed, meaning an island with nothing
   below and no supported edge, cannot start a wave. It is reported as needing support, and F2
   supports pick it up when they are enabled.
4. **Propagation (Huygens step).** `C_0 = seed ∩ W`, then `C_{k+1} = offset(C_k, +spacing) ∩ W`.
   The offset of a set by `d` is the union of disks of radius `d` centred on it, which is exactly
   the wavelet envelope. Because it runs inside `W`, fronts diffract around concave corners and
   holes. The front `F_{k+1}` is the boundary of `C_{k+1}` minus the parts lying on `W`'s boundary,
   clipped to the trim boundary. It is returned as open polylines. A single step can cross a gap in
   `W` narrower than one spacing. That is a stated limit: such gaps are below one bead and get
   reported. The existing `offset_region` and `boolean_regions` (cavalier_contours) cover every
   operation here.
5. **Stop.** Stop when `C_{k+1}` adds less than the job's `wave.min_new_area`, when it is empty, or
   at the job's `wave.max_fronts` (a safety cap, required). Leftover area is reported as a covered
   fraction.
6. **Neck split (F3b).** Where `W` is narrower than `wave.min_width`, split it with a thin cut
   before propagating, so a fragile branch doesn't form. Necks are found from `W` inset by half
   that width and re-grown (a morphological opening). A neck is where the opening disconnects.
7. **Order.** Fronts print strictly in order `k = 0, 1, …` (breadth-first, as the arc author
   recommended and the paper implies). Within a front, each polyline starts at its end with the
   most support: the end closest to `C_{k-1}`'s seed, or to the supported region. A `monotonic`
   mode keeps one direction. `zigzag` joins neighbours to cut travel and is opt-in.
8. **Motion and process.** Wave moves carry their own feature tag and the job's required wave
   settings: line width (or volume per mm), speed, travel speed, fan, and an optional nozzle
   temperature change (sent without waiting, restored after). An optional minimum time per front
   adds a dwell or slows down if a front prints too fast. Every number comes from the job.
9. **Floor layers (F3b).** An optional `wave.floor` block sets a layer count above a wave region,
   with its own speed, fan and infill spacing, to counter warping.
10. **Bridges vs waves.** In F3 the job's `overhang.strategy` is one of `wave`, `bridge_then_wave`
    (F2 bridges when the region is anchored on opposite sides, waves elsewhere), or `none`. It is
    required once the slicer finds an overhang, so the choice is never silent.

**Arc mode.** Recursive arcs can be added later as `overhang.strategy: arc` for comparison, built
from the published description (largest arc centred on the supported edge, arcs on arcs,
breadth-first). The paper reports worse sag, so it is not on the critical path.

**Wave checks** (run in `verify`, not only in tests):

- Every wave vertex lies in `W`.
- Every front `F_{k+1}` stays within spacing ± tolerance of `F_k`, sampled along its length (the
  fixed-distance premise).
- Every front polyline has its start within spacing of earlier material (anchoring).
- Fronts print in non-decreasing `k`.
- No wave bead overlaps an earlier bead by more than the job's overlap allowance.
- The covered fraction and unseeded islands appear in the report.

**Wave tests:**

- Rectangular ledge: fronts are straight lines parallel to the edge, `n` fronts for width/spacing.
- Disk on a smaller disk: concentric circles from the supported radius.
- L-shaped ledge with a concave corner: the front stays continuous around the corner (the case that
  breaks plain offsets).
- Ledge with a hole: fronts wrap the hole and rejoin past it.
- A floating island reports "needs support".
- Randomized polygons: properties only (containment, spacing, anchoring, coverage at least the
  analytic area minus one spacing band at the boundary).

## Data model

All numbers are user-entered. Units are millimetres, seconds and mm/s on disk unless a key says
otherwise. Temperatures keep the unit the user typed (as the nozzle crib does today). The post
converts °F to °C with the exact formula when the dialect needs °C, and the report shows both.

**Printer: machine profile v3, extruder head** (exists, extended additively):

- `bed`: X and Y (exists). `work_area.z_max`: required for FFF, the build height.
- New `fff` block on the extruder head (as built in F1; the nozzle crib is not used for FFF):
  - `nozzle_diameter`
  - `filament_diameter`
  - `e_mode`: `absolute` or `relative`, matching the firmware
  - `max_volumetric_speed`: optional; when present it is checked, never used to pick speeds
  - `max_speed`: optional per-axis limits, checked when present (not in F1)
  - `printer_model`: optional, for the `prusa_fff` `M862.3` check
  - `start_gcode` and `end_gcode`: user-entered lines with `{placeholders}` for temperatures and
    the bed. Written verbatim, as `head_change` lines are.
  - `post`: the head's dialect (exists).

**Filament: new user file** `filaments/<name>.json` (`campanion-filament/1`) in the config tree,
beside `machines/`:

- `diameter` (checked against the head)
- `nozzle_temp` and `nozzle_temp_first_layer`
- `bed_temp` and `bed_temp_first_layer` (0 allowed explicitly for an unheated bed)
- `flow_multiplier`
- `retract` block: `length`, `speed`, `recover_extra` (may be 0)
- `fan` block: `first_layer`, `from_layer`, `normal`, `bridge`
- `cooling` block (optional): `min_layer_time`, `min_speed`
- `density` and `cost` (optional, report only)

**Process: in the job's `fff` operation** (or a user file it names), with every key required:

- `layer_height`, `first_layer_height`
- `line_width` per feature: perimeter, external perimeter, infill, solid, top, first layer, skirt
- `perimeters`, `top_layers`, `bottom_layers`
- `infill`: pattern, density (or spacing), angle
- `speeds` per feature: perimeter, external, infill, solid, top, first layer, travel, plus z speed
- `retract_min_travel`
- `seam`
- `skirt` or `brim` blocks: optional; loops, distance and width when present
- `zhop`: optional
- `overhang` and `wave` blocks: F3
- `supports`: F2

**Bead model.** A bead `w` wide and `h` tall is a rectangle with semicircular sides:
`A = (w − h)·h + π·h²/4`, valid for `w ≥ h`. A width below the layer height is refused. Filament
per path mm is `A · flow_multiplier / (π·d²/4)`. The model and its limit are documented, and the
user can override the result with an explicit per-feature volume per mm (used by wave beads, which
hang in air and are not squashed).

## Fit with the IR, posts and machine profile

**IR (`campanion-ir/3`, additive; `/2` files load unchanged).**

- `Linear` and `Arc` feeds gain optional `extrude_mm`: filament length pushed during the move,
  computed by the operation as path length × filament per path mm. This replaces the earlier
  "deposited length × flow" wording with the same idea, and it is simple to verify.
- A retraction is a `Linear` with no XYZ change, negative `extrude_mm` and role `retract`. Recovery
  is the matching positive move.
- An optional `feature` tag is added (perimeter, external_perimeter, infill, solid, top, skirt,
  brim, support, wave, …) for the preview, the report and per-feature checks.
- Temperatures (nozzle, bed, with or without waiting) and fan level are process events with a value
  and unit. Layer changes are `Event::Custom` layer markers so posts and the preview can count them.
  (As built: dedicated `heater`, `fan`, `layer` and `feature` events instead of custom markers.)
- Mill, lathe, torch and laser programs never carry `extrude_mm`. Their verify output must not
  change; the existing sample IRs are the regression.

**Verify (deposited-strand model).** It runs only when a program extrudes:

- Each `extrude_mm` matches path length × the declared filament per mm, within tolerance.
- Travel longer than `retract_min_travel` is retracted. Shorter travel is not, including the
  equal-to-threshold case.
- E never goes below the retracted state, and every retraction is recovered before the next
  extrusion.
- Volumetric rate stays within `max_volumetric_speed` when given.
- Every move stays inside the bed and `z_max`.
- Temperatures are reached (a wait) before the first extrusion.
- Travel does not cross an already-laid bead on the same layer unless z-hop is on (F2 adds
  routing). Not in F1: this check is moved to F2 with the routing.

**Posts.** (As built, F1 uses a separate extruder post type, built in as `marlin_fff` and `prusa_fff` or loaded from a JSON file, rather than
a block in the cutting post definition; a cutting post cannot be given an FFF program and an
extruder post cannot be given a cutting program.) The plan was a new optional `extrusion` block in
the post definition holding:

- the E letter, the absolute or relative mode words, and the E reset word
- nozzle and bed temperature words, set and wait
- fan words, with a scale (0 to 255 for Marlin)
- an optional progress word
- references

A post without the block refuses an extruding program. Two dialects ship in F1, each cited only
from its public reference, with golden files and read-back that includes E:

- `marlin_fff`: [Marlin G-code reference](https://marlinfw.org/meta/gcode/)
- `prusa_fff`: [Prusa-Firmware G-code list](https://prusa3d.github.io/Prusa-Firmware-Doc/Prusa-Firmware/group__GCodes.html),
  the Marlin fork for the MK3 family. It also writes `M862.x` printer and nozzle checks only when
  the user's profile supplies the values.

Start and end lines are the user's. Arcs are written as line segments in F1.

**Machine profile.** An FFF job requires a named machine with an extruder head. (As built: there
is no generic FFF output; a job without a machine profile, or whose head has no `fff` block, is
refused.) Head selection, the nozzle crib, and the T number space work as they do
for other heads. Multi-material through the crib is F4.

**Inputs.**

- STL through `campanion-mesh` (exists).
- STEP through SolidCraft as a separate program: CAMpanion runs `solidcraft-cli` with a script that
  opens the STEP and calls SolidCraft's documented `file.export_stl`, in the same way the existing
  `step.rs` runs its DXF export. It never links SolidCraft.
- 3MF is F4.

**Code layout.**

- New crate `campanion-fff`, covering:
  - mesh to layer contours
  - layer regions and solid/sparse classification
  - perimeters, infill, skins, skirt/brim and seams
  - ordering and travel
  - waves (F3)
  - feature-tagged layer toolpaths, with no IR or G-code knowledge
- `campanion-cli` builds IR from those paths, adds machine/filament/process loading and checks, and
  wires the `fff` op into `campanion run`.
- The post crate gains the `extrusion` block and the two dialects.
- The viewer shows a layer range (one layer, or up to a layer) with feature colours through the
  existing `Polyline3` scene, in both `campanion-view` and the GUI 3D viewport.

**Reused code.**

- `campanion-geom`: `offset_region`, `offset_rings` and `boolean_regions` (cavalier_contours,
  already a dependency, MIT/Apache) for perimeters, skins and waves.
- Region and contour orientation and containment.
- The pocket zigzag idea for rectilinear fill. It gets a shared `campanion-path` entry for open
  zigzag lines inside a region.
- `campanion-mesh`: STL parsing, `Mesh` and `Aabb`.
- The resin slicer's per-layer triangle bucketing and placement. Its raster spans are *not* reused,
  because FFF needs vector contours.
- Post golden-file and read-back test patterns, the report, the GUI viewport and the
  generic-output warning.

## Milestones

**F1: minimum working planar slice.**

1. Mesh to contours:
   - Weld vertices, then slice each layer at its mid-height.
   - Intersection points are keyed by mesh edge, so stitching is topological, not by distance.
   - A vertex exactly on the plane counts as above it.
   - Remaining open chains are closed only across gaps under the geometric tolerance and reported.
   - Islands and holes come from orientation and containment.
   - A layer exists while its mid-plane is below the model top (a stated predicate). Layer 1 uses
     `first_layer_height`.
2. Perimeters: classic fixed-width insets. External perimeter at half its width, the rest at their
   widths. Holes are handled by `offset_region`. Areas too thin for one bead are reported and shown,
   never widened.
3. Top/bottom solid: a region is solid where it is not covered within `top_layers` above or
   `bottom_layers` below (region booleans across layers). Rectilinear fill, alternating angle.
4. Sparse infill: rectilinear zigzag at the job's angle and density, alternating per layer.
5. Skirt and brim: optional blocks.
6. Seam:
   - `aligned`: the sharpest concave corner, else nearest to the previous layer's seam.
   - `rear`: the maximum Y.
7. Ordering and travel:
   - Perimeters inside-out with the external one last, then infill.
   - Nearest-neighbour island order.
   - Retraction on travel longer than `retract_min_travel`. Optional z-hop.
8. Cooling: fan by layer, with optional minimum layer time slowdown.
9. First-layer width, speed and temperatures. Temperature waits before the first extrusion.
10. IR `/3` fields, the deposited-strand verify checks, and the `marlin_fff` and `prusa_fff` posts
    with goldens and read-back.
11. Preview by layer in `campanion-view` and the GUI viewport, with screenshots.
12. CLI: `campanion run part.fff.json` writes `.gcode` plus a report: layers, filament length and
    mass, an estimated time from programmed feeds (marked as feeds-only), thin-area and
    needs-support warnings.
13. STEP input through SolidCraft's `file.export_stl`.
14. Docs: a job-file section, an example job with values marked as example values, the changelog,
    and a release.

**F1 as built (v0.33.0).** Nothing has been printed yet. Differences from the plan above:

- The job is its own file format, `campanion-fff/1` (`campanion fff JOB` or `campanion run JOB`),
  not an `fff` operation inside `campanion-job/1`. See [fff.md](fff.md).
- Nozzle and filament diameters, E mode, start and end G-code, the optional volumetric limit and
  the optional printer model live in a new `fff` block on the head. The nozzle crib is not used.
- A machine profile with `work_area` X, Y and `z_max` is required; there is no generic FFF output.
- Extruder posts are a separate post type (`marlin_fff`, `prusa_fff`), not an `extrusion` block.
- IR `/3` uses dedicated heater, fan, layer and feature events.
- No `recover_extra`, no bridge fan, no per-feature skirt width (the skirt and brim use the
  first-layer width), no infill pattern choice (rectilinear zigzag only), no `cost`.
- Sparse and solid fill are scanline zigzag lines: adjacent lines are joined when the connector is
  short (at most three line spacings) and crosses no region edge; otherwise the nozzle travels.
- The travel-crosses-a-bead check and travel routing move to F2. Travel may cross printed
  perimeters; z-hop, when set, lifts over them.
- Arcs are not written; an FFF program containing an arc is refused by the post.
- The first approach (v0.33.1) is a Z raise to the user-supplied `approach_height`
  (or first-layer height plus `zhop`), then XY at that height, then a Z-down. A
  combined XYZ first approach is refused. The program also lifts Z at the end from a
  user value (`end_lift`, `zhop`, or `approach_height`). No height is invented.
- The GUI FDM workspace has the layer preview (slider, single layer, travels, feature legend).
  The standalone `campanion-view` window shows the whole program without a layer slider.
- Benchmark against PrusaSlicer 2.8.1: see [fff-benchmark.md](fff-benchmark.md).

**F2, first part as built (v0.34.0).** Nothing has been printed yet.

- Seams: `nearest` (vertex nearest the nozzle), `random` (from a required `seam_seed`, repeatable),
  `hint` (vertex nearest a required `seam_point`).
- `top_fill: monotonic`: rows strictly in order across the area, alternating direction, short
  connectors only where they stay inside.
- `infill.pattern`: `lines`, `grid` (both directions every layer at twice the spacing), `gyroid`
  (marching-squares cross-section, period from the measured unit length per area).
- `infill.pattern` and `top_fill` are required; jobs from 0.33 need both added.
- `campanion send` / `campanion link` and a GUI button upload to PrusaLink over its documented v1
  API (Digest auth, `PUT /api/v1/files/...`), upload only unless asked to start. Tested against a
  mock server only. See [prusalink.md](prusalink.md).
- Not yet: supports, bridges, overhang slowdown, gap fill, infill anchors, travel routing, wipe.

**F2, second part as built (v0.35.0).** Nothing has been printed yet.

- Travel routing: inside one island, travel stays inside the external perimeter's centre line,
  passing inside corners half an external width in (shortest path over those corners). The
  retract decision uses the routed length. Travel between islands stays straight, retracted and
  lifted as before.
- Wipe: optional `process.wipe.distance`. Retraction happens while moving back over the path just
  printed, at the travel speed or slower so filament is never pulled faster than the retract
  speed. Verify allows moving retractions only with a wipe distance, at one height and within it.
- Bridges: optional `process.bridge` (internal, flow_percent, speed, fan_percent; all required
  when given). The bridge region is the skin whose support below, inset by one solid bead spacing
  (the anchor), is missing. Direction: of 180 directions 1° apart, the least run without
  support at both ends, then the shortest longest run. Internal bridges: the first solid layer over sparse infill.
  Bridges are not slowed for cooling; the fan switches after the travel to the bridge.
- Not in this part: bridged perimeters (walls over a gap print as ordinary walls), and top skin
  directly over sparse infill (when `top_layers` is 1) is not an internal bridge.
- Supports, infill anchors, gap fill and overhang slowdown move to v0.36.0.

**F2, third part as built (v0.36.0).** Nothing has been printed yet.

- Supports: optional `process.support`, every value the user's. Rows in a frame turned to the line
  direction, swept from the top layer down: needs support = part on `L+1` minus the part on `L`
  grown by `h·tan(angle)`; carried = (carried ∪ needs) minus the part grown by the XY gap plus half
  a support width; printed = carried minus the part within the Z gap above and below; interface =
  printed where the part is `z_gap + 1` to `z_gap + interface_layers` layers up. `lines` or `grid`
  (both directions every layer); interface at 90°. Zigzag links may not cross the part grown by the
  XY gap or the part inside the Z gaps. Support prints before the part on each layer.
- Infill anchors: optional `infill.anchor_length`; sparse ends run along the infill edge inset by
  half a width, towards the larger free stretch, stopping half a bead spacing short of the midpoint
  to the next end; only where the area is sparse.
- Gap fill: optional `gap_fill` (min_width, speed). Gap = inside wall k minus its opening by half
  the next spacing (solid spacing inside the last wall). Two-frame scan rows give the middle and
  width; per-segment bead widths; verify accepts gap-fill flow within the width range.
- Overhang slowdown: optional `overhang_speeds` table. Per-segment supported fraction of wall
  beads from the signed distance to the layer below; first table row at or above it caps the speed.
- Travel between islands: convex obstacles per island (external perimeter centre line grown by
  one external width); shortest path round their corners when an island holding neither end is in
  the way; straight otherwise.
- Not in this part: tree supports, blockers and enforcers, bridged perimeters, skin over supports
  is still planned as over nothing (bridge or bottom).

**F2: supports, seams, bridges.**

- Normal (grid/snug) supports with a contact Z gap and XY gap, interface layers, and
  needs-support detection from the same overhang computation the waves use.
- Bridges: detect regions anchored on two sides, choose a bridge direction across the shortest
  span, use the bridge flow, speed and fan.
- Overhang slowdown by overlap fraction (user table, no built-in table).
- Seams: nearest, random, plus a seam hint point in the job.
- Monotonic top fill, grid and gyroid infill, gap fill.
- Travel routing inside the part (avoid crossing perimeters), and wipe on retract.

**F3: wave overhangs.** The design above. Wave checks in verify. Analytic and randomized tests.

*F3 as built (0.37.0, not yet printed).* Followed the design with these differences:
- One `process.wave` block holds the geometry and the print values (flow as mm³ per mm of
  front, speed, travel speed, fan, nozzle temperature); there is no `overhang.strategy` key.
  Waves take the seeded overhang; whatever they leave (unseeded pieces, and area beyond the last
  front when the cap or minimum new area stops them) keeps the normal paths: skin, bridges when
  on, or supports when on.
- Front 0 lies half a spacing past the supported edge (its bead's inner edge on the edge); later
  fronts are a full spacing apart. Fronts are the boundary of the grown area inside the trim line
  and off the domain boundary.
- Each piece starts at its best-supported point (nearest the front before, or the layer below);
  when that point is inside the piece it is split there and both halves print outward. A piece
  with no point within one wave width of the front before is dropped and reported.
- The walls further in than `outer_perimeters` are cut where they cross the waves' area (the
  covered area grown by one wave width, within the seeded overhang); skin, infill and gap fill
  keep out of it too. Kept walls print after the fronts.
- Front markers are IR comments (`WAVE_FRONT region=R index=K`), not a new event kind, so the
  posts write them as G-code comments without change.
- Verify: inside the overhang (≥ supported width from the layer below's centre lines), spacing
  (≥ spacing − tol everywhere, ≤ spacing + tol away from the ends), start next to earlier material
  (front 0 within supported width + spacing/2 + external width; later fronts within one wave
  width) and order. The tolerance is a geometry tolerance (0.02 mm), not machine data.
- Arc mode: skipped (not cheap). Neck split, floor layers and corner tightening remain F3b.
Preview colour and G-code comments around wave blocks. A printed test part with ledges (straight,
concave corner, with a hole) as the physical check.

*F3 temperature wait (0.37.1, not yet printed).* The design's "temperature change sent without
waiting" is replaced: the change to the wave nozzle temperature, and the restore after, park
(lift by the user's z-hop, or to the user's approach height when z-hop is unset and that height
is above the layer) and wait with `M109 R` until the target is reached, including cooling.
Marlin waits for cooling with the R form (<https://marlinfw.org/docs/gcode/M109.html>);
Prusa-Firmware treats S and R the same and always waits for both cool-down and heat-up
(<https://prusa3d.github.io/Prusa-Firmware-Doc/Prusa-Firmware/group__GCodes.html>). The job is
refused when neither height would raise the nozzle. Verify requires the parked reach-wait before
the first front and before later moves after the run.

*F3 park retract (0.37.2, not yet printed).* `process.wave.park_retract` (mm of filament, required,
no default) is retracted at the filament's retract speed before the lift, held through the
`M109 R` wait, and recovered only after lowering, just before printing resumes. Optional
`park_lift` raises by that height instead of z-hop. Verify requires the filament to be retracted
by at least `park_retract` and Z to be lifted at the wait. A short travel at park height after
that wait is not a needless travel retract: the retract is held for the wait.

- F3b: neck splitting, floor layers and corner tightening.
- Optional arc mode for comparison.

**F4: more.** Each item ships only on request:

- variable-width walls
- adaptive and variable layer height (requested for the roadmap on 2026-12-01; not started)
- ironing
- tree supports
- lightning and cubic infill
- scarf seams
- modifiers
- multi-material through the nozzle crib, with a wipe tower
- arc fitting
- thumbnails (PNG comment blocks, and binary G-code for printers that use it)
- 3MF input
- calibration prints
- Klipper and RepRap dialects

## Test strategy

- **Unit and analytic tests:**
  - Slicing: box, cylinder, cone, torus and stacked boxes at known Z, checking area, island and
    hole counts, and coplanar top/bottom faces.
  - Perimeter count and inset distance. Solid layers at top/bottom counts on a stepped part.
  - Infill stays inside the inner perimeter. Spacing from density.
  - Bead area formula and filament per mm.
- **Property tests (randomized meshes and polygons):**
  - Closed contours are simple, holes lie inside islands, and slice area matches sampled
    cross-sections.
  - No path leaves its region.
  - Retraction is on and off around the threshold.
  - Extrusion totals match path length × flow.
- **Golden G-code** for each dialect on small parts (a cube, a cylinder with a hole, a stepped
  ledge), with read-back that rebuilds positions and E and compares them to the IR.
- **Mill regression:** every existing IR's verify output is unchanged.
- **Benchmark comparison (no code shared):** slice the same STL in PrusaSlicer or OrcaSlicer and in
  CAMpanion with matched settings, then compare layer count, total filament length (within a stated
  band), bounding boxes and per-layer path length. Differences are investigated, not copied.
- **Physical test before any FFF issue is closed:** a calibration cube, a cylinder with a hole, and
  later the wave ledge part. Measured dimensions and photos are recorded.

## Risks

- **Bad meshes** (open, self-intersecting, flipped normals). Topological stitching plus reports.
  Repair is out of scope; a mesh that cannot be sliced is refused, naming the layer.
- **Layer-to-layer region booleans can be slow.** They are bounded and run per layer in parallel.
- **IR field additions touch many motion constructors.** Done mechanically in its own PR before the
  slicing PRs.
- **Wave beads hang in air,** so their real cross-section differs from the squashed-bead model. An
  explicit volume per mm is required for them.
- **Wave warping on large spans** is a known physical limit. The floor-layer controls and the
  needs-support report are the mitigations. It is never claimed as solved.
