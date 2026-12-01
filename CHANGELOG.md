# Changelog

## [Unreleased]

### Fixed

- Resin layer count no longer writes a trailing empty layer when the model's height leaves less
  than half a layer above a sample plane. Layer `i` is still sampled at `(i + 0.5) × layer height`,
  and the count is `floor(height / layer height − 0.5) + 1` (at least one when the model has
  height), so the last sample is not above the mesh. A model whose height is an exact number of
  layers is unchanged. A real gap in the middle of a model still warns. Not printer-tested.

### Added

- `campanion resin --antialias` with required `--aa-min-grey N` (1–14, no default). Grow-only:
  pixels that are on stay fully on, and a pixel that is off can gain grey from the covered
  fraction of its square when that grey is at least N. Void and drain pixels stay off. Exposure
  and lift are unchanged. Whether this printer shows grey as dimmer light is not printer-tested.
  `resin-info` reports `grey pixels` only when the file contains greys from 1 to 14.
- `campanion resin --hollow` with required `--hollow-wall` and `--drains`. The void is a distance
  on this printer's pixel and layer grid, so the wall is not thinner than requested. Only the part
  is hollowed; use it with `--supports`, not a pre-supported STL. Drains are user-placed cylinders
  that must reach the void. A hollow that traps resin is refused unless `--hollow-fill-undrained`.
  A hollow suction cup is refused unless `--allow-cups`. Cups and trapped voids that belong to the
  model's own shape are warnings. The check does not run when `--hollow` is off. Not printer-tested.
  No wall, drain diameter, or exposure is invented.

## 0.38.1 — 2026-12-01

### Added

- Placeholder calibration models in `examples/cal/`: `cal_dim`, `cal_fdm_bridge`, `cal_sla_fine`,
  `cal_sla_support`, `cal_wave_angles`, and `wave_ledge`, each as a binary STL and an AP242 STEP,
  with `examples/cal/README.md`. None has been printed or measured on a real machine. The sizes
  are CAD nominals checked on the STEP and STL. A physical print is still required before any of
  them is treated as proven. `examples/fff/wave_ledge.stl`, `examples/fff/example_wave.fff.json`,
  and the golden `fff_wave_ledge.marlin_fff.gcode` are unchanged. `examples/cal/wave_ledge.stl`
  is a separate SolidCraft rebuild (one fused solid, true Ø5) to print for the physical wave
  check. `cal_wave_angles` sloped bays still slice as ordinary walls; angled-wave generation is
  not included.

## 0.38.0 — 2026-12-01

**Not yet run on a machine.** Vector laser fill, raster dither, and true-shape nesting on one
sheet. `grbl_laser` cut and score posting is unchanged. Remnants and extra sheets are not in
this release.

### Added

- `laser_fill` fills closed contours with a kerf tool. `fill.style` is `hatch`, `offset` or
  `both`. `fill.step` and `power` are required. `fill.angle_deg` defaults to 0 on a hatch and is
  rejected on offset-only. The beam centre stays at least half the kerf inside the true curve.
  When any contour has an arc, the whole shape, straight edges included, is inset by one extra
  chord tolerance so a chord cannot enter that clearance. Holes stay clear. Each line turns the
  laser on for the burn and off before the rapid. Only a post with
  `power_scale` can write that power: `grbl_laser` writes the scaled `S` word. The default
  output and any post without `power_scale` (`grbl`, `linuxcnc`, `mach3`, `haas`, `plasma`,
  and a custom post file) refuse a fill and write nothing. No `S` value is invented. That
  refusal is `campanion run`, `campanion post`, and a GUI export. A fill toolpath is marked
  `laser_fill` in the IR. The flag is omitted when false, so a cut, score, engrave or raster
  file from before the flag still posts, including a bare `M3` on a post that does not write
  laser power. A fill IR written before the `laser_fill` flag, which only unreleased builds of
  this change could write, is not recognised as a fill. `campanion post` of that file to a post
  without `power_scale` is not a supported fill. Regenerate the IR with `campanion run --ir`
  from this version. A profile or an engrave that omits power still posts `S0` and warns.
  `campanion run`, `campanion post` and a GUI export refuse a laser vector program that still
  rapids with the beam on, and write nothing. Hatch lines cover the inset region out to its
  edges. When `step` is wider than the kerf, the run warns that uncut stripes will be left.
  Depth and the raster image keys are rejected.
- `laser_raster` accepts `.png`, `.jpg` and `.jpeg` as well as PGM. Width and height still place
  the image. A file DPI is not read, and a missing width or height still refuses the job. PNG
  and JPEG dimensions are read from the file header and an image over the pixel cap is refused
  before the pixels are decoded. PNG with an alpha channel is refused. JPEG must be 8-bit
  grayscale or RGB. Optional `dither`:
  `bayer`, `floyd_steinberg`, `atkinson`, or `{ "type": "threshold", "threshold" }`. The three
  named algorithms use their published binary quantizer (below 1/2 is black). Threshold refuses
  the job when the level is missing. Omitted dither stays grayscale. A linear grey map then
  posts beam on/off.
- `nest.shape` `contour` packs closed outlines on the existing single sheet, for any 2D job that
  already uses `sheet` and `nest` (laser, plasma, router, and the rest). Order is unchanged:
  input order, then lowest Y, then lowest X, then rotation index. Overlap is a filled-area
  intersection, so a shared edge with no area is allowed at gap 0 and a collinear overlap with
  area is refused. A part that would sit inside another part's hole is refused as well: cutting
  that hole frees the slug, and the nest does not reorder operations, so the contained part
  cannot be guaranteed to be cut first. Nothing is written. The sheet margin, `gap`, and
  keep-outs (`tool_radius + gap`) still apply.
  Open geometry falls back to its rectangle. Arcs are chorded at the job chord tolerance. The
  sheet test is the placed bounds, the true axis-aligned extent including the bulge of every arc,
  so a circle or a round hole can sit on the margin, including when it is the first part, and a
  later part cannot be placed past the margin or the sheet edge. Chord vertices alone are not
  that test. Candidate poses are ordered with `total_cmp`. Near-duplicates are dropped after
  that sort; they are not compared as equal inside it. The collision outline is grown by the
  same tolerance and is used for the gap,
  overlap and keep-out tests. `x`, `y`, `width` and `height` in
  `campanion-nest/1` stay the placed bounds; a contour pack also writes `"shape": "contour"`.
  The same input places the same way. This is not a yield optimiser. Omitted `shape` remains the
  rectangle packer, and `examples/nest.placements.json` is unchanged.

### Not in this change

- Remnants and multiple sheets. The job has one sheet and the placement file has no remnant
  consumer. Adding sheets would need an explicit list; this packer does not invent a count.
- Common-line cutting.

## 0.37.2 — 2026-11-28

**NOT yet printed.** Wave temperature parks retract by a required user amount and stay
retracted through the wait.

### Fixed

- `process.wave.park_retract` (mm of filament, required, no default) is retracted at the
  filament's retract speed before the nozzle lifts for a wave temperature wait, held through
  the `M109 R` wait, and recovered only after lowering, just before printing resumes. The
  nozzle does not drop onto the part, recover, and retract again. A short travel at park
  height after that wait is not flagged as a needless travel retract: the retract is held
  for the wait.
- Optional `process.wave.park_lift` (mm): when set, the nozzle lifts by this height instead
  of z-hop while it waits. The job is still refused when neither `park_lift`, z-hop, nor
  approach height would raise the nozzle.
- Verify requires the filament to be retracted by at least `park_retract` and Z to be lifted
  at each wave `M109 R`.

## 0.37.1 — 2026-11-28

**NOT yet printed.** The wave nozzle temperature change now waits until the target is reached,
including cooling, and parks first.

### Fixed

- The change to the wave nozzle temperature, and the restore after, wait with `M109 R` until the
  temperature is reached. Marlin waits for cooling only with the R form
  (<https://marlinfw.org/docs/gcode/M109.html>); Prusa-Firmware treats S and R the same and always
  waits for both cool-down and heat-up
  (<https://prusa3d.github.io/Prusa-Firmware-Doc/Prusa-Firmware/group__GCodes.html>). `M104` (no
  wait) and `M109 S` (Marlin waits only when heating) are not used for this change.
- The nozzle parks before it waits: it lifts by the user's z-hop, or to the user's approach
  height when z-hop is unset and that height is above the layer. The job is refused when neither
  would raise the nozzle. If retraction is in use, the filament is retracted for the wait and
  recovered after lowering.
- Verify requires the parked reach-wait before the first front and before later moves after the
  run. The IR heater event gains `reach` (schema `campanion-ir/3`).

## 0.37.0 — 2026-11-28

**NOT yet printed.** FDM milestone F3 (`docs/fdm-plan.md`): wave overhangs, written clean room
from the published method (paper abstract, articles and the public documentation; no code read).

### Added

- `process.wave`: optional wave overhangs. Every key is required when the block is given:
  `supported_width`, `line_spacing`, `line_width`, `outer_perimeters`, `perimeter_overlap`,
  `min_area`, `min_new_area`, `max_fronts`, `flow_mm3_per_mm`, `speed`, `travel_speed`,
  `fan_percent`, `nozzle_temp`. No defaults.
- The overhang (inside the kept walls, minus the layer below grown by the supported width) is
  filled with fronts grown from the supported edge by the line spacing and clipped to it; they
  bend round corners and part round holes. Fronts print strictly in order, each piece from its
  best-supported point; propagation stops on the minimum new area or the front cap. Skin,
  infill, gap fill and the walls further in than the kept ones keep out of the waves' area; kept
  walls print after the fronts.
- Overhangs with no supported edge are reported as needing support; with supports on, supports
  print under them (and no longer under waves or the walls laid against them).
- Wave fronts print with your flow (volume per millimetre), speed (not slowed for layer cooling),
  travel speed, fan and nozzle temperature (set without waiting, restored after), between
  `WAVE_OVERHANG_START` / `WAVE_OVERHANG_END` comments, with a `WAVE_FRONT region=R index=K`
  comment before each piece. The report shows wave regions, fronts and covered area.
- IR feature `wave_overhang` (schema `campanion-ir/3` gains the value) with its own preview colour.
- Checks: fronts stay inside the overhang, keep their spacing, start next to earlier material
  and print in order.
- `examples/fff/example_wave.fff.json` and `wave_ledge.stl` (straight edge, the post's corner, a
  notch and a hole) for a physical check; GUI screenshot set `fdm-wave`.

### Not yet

Neck splitting, floor layers and corner tightening (F3b); arc overhang mode (skipped); waves on
the first layer; per-front dwell and end-of-line retract.

## 0.36.0 — 2026-11-28

**NOT yet printed.** Third part of FDM milestone F2 (`docs/fdm-plan.md`): supports, infill
anchors, gap fill, overhang slowdown, and travel between islands.

### Added

- `process.support`: normal supports, `lines` or `grid`, with interface layers, a Z gap (a whole
  number of layers, above and below the part) and an XY gap. Every value is required when the
  block is given: `overhang_angle_deg`, `pattern`, `spacing`, `angle_deg`, `line_width`, `z_gap`,
  `xy_gap`, `interface_layers`, `interface_spacing`, `speed`, `interface_speed`. Support prints
  first on each layer; lines join into zigzags where the link stays clear of the part.
- `process.infill.anchor_length`: optional. Sparse line ends run along the infill area's edge for
  at most this far, staying a bead spacing from the next anchor and out of skin.
- `process.gap_fill`: optional `{ "min_width", "speed" }`. Gaps inside the walls get one bead down
  their middle whose width follows the gap (at most the solid width).
- `process.overhang_speeds`: optional list of `{ "overlap_percent", "speed" }`. Wall segments are
  slowed by how much of their bead rests on the layer below. No built-in table.
- Travel between islands goes round any island that holds neither end, instead of over it.
- IR features `support`, `support_interface` and `gap_fill` (schema `campanion-ir/3` gains the
  three values). Verify checks gap fill flow within its width range.
- `examples/fff/example_support.fff.json` and `overhang_tee.stl`; GUI screenshots of it.

### Not yet

Tree supports, support blockers and enforcers, bridged perimeters, variable-width walls. Wave
overhangs are F3.

## 0.35.0 — 2026-11-28

**NOT yet printed.** Second part of FDM milestone F2 (`docs/fdm-plan.md`): travel routing,
wipe and bridges.

### Added

- Travel inside an island is routed around its holes and notches so it never crosses the
  island's external perimeter. The retract decision uses the routed length.
- `process.wipe`: optional `{ "distance" }`. On a retracted travel after printing, the nozzle moves
  back over the path just printed while the retraction is pulled, no faster than the retract speed.
- `process.bridge`: optional `{ "internal", "flow_percent", "speed", "fan_percent" }` (all required
  when given). Skin over nothing becomes bridge lines across the shortest way, anchored one bead
  spacing onto the support at each end; with `internal`, the first solid layer over sparse infill
  is an internal bridge. Bridges use your flow, speed (no cooling slowdown) and fan.
- IR features `bridge` and `internal_bridge` (schema `campanion-ir/3` gains the two values).
- Checks: a wipe must stay at one height and within the wipe distance; bridge extrusion is checked
  against the bridge flow.

### Not yet

Supports, infill anchors, gap fill and overhang slowdown (planned for 0.36). Perimeters over a gap
are not bridged. Travel between islands is still straight (retracted and lifted).

## 0.34.0 — 2026-11-28

**NOT yet printed, and the PrusaLink upload has not been tried on a real printer.** First part of
FDM milestone F2 (`docs/fdm-plan.md`).

### Added

- `campanion send FILE.gcode --link NAME [--name REMOTE.gcode] [--overwrite] [--start]` and
  `campanion link set|list|show`: upload G-code written by `campanion fff` to PrusaLink using only
  its documented v1 API (HTTP Digest, `GET /api/version`, `GET /api/v1/storage`,
  `PUT /api/v1/files/STORAGE/NAME`). Upload only by default; the print starts only with
  `--start`. Settings are entered by you and saved owner-only (0600) in
  `CONFIG/prusalink/NAME.json`; the password is stored there in plain text and never printed.
  Plain HTTP only. Tested against a local mock server. See `docs/prusalink.md`.
- New crate `campanion-link`: a small HTTP/1.1 client and MD5 Digest authentication.
- GUI: the FDM Export tab has a PrusaLink row (saved settings, a settings form with no values
  filled in, name on printer, Overwrite, "Start printing after upload" which clears after each
  send).
- Seams `nearest`, `random` (with a required `seam_seed`) and `hint` (with a required
  `seam_point`).
- `top_fill`: `zigzag` or `monotonic`.
- `infill.pattern`: `lines`, `grid` or `gyroid`.

### Changed

- `process.top_fill` and `process.infill.pattern` are required. Add `"top_fill": "zigzag"` and
  `"pattern": "lines"` to a 0.33 job to get the same G-code as before.

### Not yet

Supports, bridges, overhang slowdown, gap fill, infill anchors, travel routing inside the part,
and wipe. Travel can still cross printed perimeters.

## 0.33.1 — 2026-11-28

**NOT yet printed.** The first travel after the start G-code no longer moves X, Y and Z together.

### Changed

- The first approach raises Z to a user-supplied `approach_height` (or, if that is omitted, to
  first-layer height plus `zhop`), travels in XY at that height, then lowers Z to the first
  layer. A job with neither `approach_height` nor `zhop` is refused; no height is invented.
- After the last extrusion the program lifts Z, without moving XY, to at least the approach
  height and by `end_lift` or `zhop` when one is set.
- `verify_fff` refuses a combined XYZ first approach, a first XY travel below the approach
  height, and a program with no end lift.
- The `marlin_fff` and `prusa_fff` posts write only the commanded axes, so the first approach
  is `G0 Z…` then `G0 X… Y…` then `G0 Z…`.

Nothing has been printed on a real printer. Read the G-code and watch the first layer.

## 0.33.0 — 2026-11-27

**NOT yet printed.** Planar FFF (FDM) slicing, milestone F1 of `docs/fdm-plan.md`. The G-code has
been checked by the deposited-strand verify rules, read-back, golden files and a comparison with
PrusaSlicer output on one part; nothing has been printed on a real printer. Read the G-code
before the first print and watch the first layer. CAMpanion is still primarily command-line
driven; the GUI is in development.

### Added

- `campanion fff JOB.fff.json [-o OUT.gcode] [--ir OUT.json]`, and `campanion run` on a
  `campanion-fff/1` job. A job names an STL or STEP model (STEP through SolidCraft's
  `solidcraft-cli` `file.export_stl`), a machine profile, a `campanion-filament/1` file, an
  extruder post, the placement and the process values. Every missing value is listed at once and
  the job is refused; no value has a default. See `docs/fff.md`.
- New crate `campanion-fff`: mid-plane layer slicing with topological stitching, perimeters (inner
  to outer), top/bottom/solid skins and rectilinear sparse infill by scanline with short-connector
  zigzag linking, skirt and brim, aligned or rear seam, nearest-island order, retraction over a
  threshold, optional z-hop, fan by layer, minimum layer time slowdown and an optional volumetric
  cap. Warnings for open meshes, areas too thin for one bead and skin over air.
- IR `campanion-ir/3`: `extrude_mm` on linear moves; heater, fan, layer and feature events;
  `verify_fff` checks extrusion against path length, retraction rules, E state, volumetric rate,
  bed and build height, and heater waits before the first extrusion. `/1` and `/2` files still read.
- Extruder posts `marlin_fff` and `prusa_fff` (M73 progress, M862.3/M862.1 checks when the head
  names them), absolute or relative E, start and end G-code placeholders, and read-back with E.
- Machine profile: optional `fff` block on a head (`nozzle_diameter`, `filament_diameter`,
  `e_mode`, `start_gcode`, `end_gcode`, optional `max_volumetric_speed` and `printer_model`).
- GUI FDM workspace: open a job, slice, layer-by-layer preview with feature colours, single-layer
  and travel toggles, arrow-key stepping, report, and G-code export. `--screenshot DIR
  --screenshot-set fdm` photographs it.
- `examples/fff/`: a block-with-hole STL, an example printer, filament and job (example values for
  tests only). `docs/fff-benchmark.md`: comparison with PrusaSlicer 2.8.1 on that part.

### Not yet

Supports, bridges, overhang slowdown, travel routing around perimeters, wipe, gap fill, other
infill patterns, arcs, multi-material, 3MF, and wave overhangs (F2 and F3).

## 0.32.0 — 2026-11-27

**NOT hardware-tested.** Multi-head Layer 2: head-change G-code for plasma and laser peers, and a
generic-output notice on jobs without a machine profile. The head-change output has been checked
by read-back, the modal audit and tests only; it has not been run on a machine. Prove the first
program with the torch and laser off and a hand on feed hold. CAMpanion is still primarily
command-line driven; the GUI is in development.

### Added

- Head change on a job whose heads are all plasma or laser heads: process off, a `G53` retract
  to the outgoing head's `retract_z` (machine Z0, the top of travel, when unset), the incoming
  head's corridor points, the outgoing head's park lines, the incoming head's activate and
  offset lines, then a rapid in X and Y and a separate rapid in Z. The block sits between
  `(HEAD CHANGE a TO b)` and `(END HEAD CHANGE)` comments. Every line and number comes from the
  new per-head `head_change` block in the machine profile; CAMpanion writes no offset values.
  See `docs/head-change.md`.
- Posts `linuxcnc`, `linuxcnc_router`, `plasma` and `grbl` have a `head_change` block. Other posts
  refuse a multi-head job with a clear message, and so does `run` without `--post`.
- Job setup rules J12 (every head of a multi-head job needs `head_change.offset` lines, the
  reference head included) and J13 (heads that do not share X and Y need a swap corridor). Heads
  that share X and Y (one carriage) need no corridor.
- IR `campanion-ir/2`: a `head_change` event and an optional `head` on `tool_change`. `/1` files
  still read, and a program without a head change is still written as `/1`, so single-head IR
  and G-code are byte-identical. `docs/schema/campanion-ir-2.schema.json`; the `/1` schema stays.
- GUI timeline marks each head change with the head names. `campanion-gui FILE --screenshot DIR
  --screenshot-set l2` captures the Export and Simulate views of FILE. The envelope-sweep collision check
  of a head change is deferred.
- A job with no machine profile (and a lathe job with no `machine` block, and `campanion post`
  of an IR file) is posted with a comment block right after the post header:
  `GENERIC OUTPUT: no machine profile.` / `Not checked against any machine.` /
  `Review before running. Use at operator's discretion.` The lines carry no sequence number. The
  CLI prints `campanion: warning: GENERIC OUTPUT: ...` on stderr, and the GUI shows the warning on
  Export and with preview and export messages.

### Changed

- Golden files for jobs without a machine profile gained exactly the three notice lines (31
  goldens under `crates/cli/tests/golden`, 3 lines added and none removed in each). Nothing
  else in them changed. Jobs with a machine profile are unchanged.
- A job on plasma and laser heads is no longer refused as "not supported yet" when its setup is
  complete. Multi-head jobs with any other head kind still are.

## 0.31.0 — 2026-11-27

**NOT hardware-tested.** Multi-head Layer 1: machine heads as peers, typed tool cribs, and setup
checks. This release changes no G-code: posted output for existing jobs and profiles is
byte-identical (golden tests unchanged, plus new tests that compare a v2 profile with the same
machine written as v3). Head-change G-code is not written yet. CAMpanion is still primarily
command-line driven; the GUI is in development.

### Added

- Machine profile format `campanion-machine/3`. `campanion-machine/2` (and `/1`) files load as
  the same machine and are saved as v3. New optional keys:
  - `changer.crib`: `spindle` or `extruder`. A spindle crib holds `cutter` tools (`diameter`,
    `length`, `h`), an extruder crib holds `nozzle` tools (`nozzle_diameter`, `hotend`,
    `material`, `temp`, `standby`; temperatures keep their C or F unit).
  - `changer.tools[].t`: the tool number. One T space and one offset (H) table per machine.
  - `reference_head`: the head other heads' offsets are measured from.
  - `heads[].shared_axes`: axes a head shares with another head (for example `["x", "y"]` on a
    plasma and a laser on one gantry).
  No value is defaulted; bed size, offsets and every tool number are entered by you.
- Profile setup rules P1 to P13, checked on load and before a GUI save. Every problem is listed
  together with its rule id. Plasma, laser and other crib-less heads can't have a crib (a
  legacy untyped changer on one is refused); a crib must match its head; a nozzle can't go in a
  spindle crib; T, H and crib tool ids are unique on the machine.
- Job file (`campanion-job/2`) keys `operations[].head` (pin an operation to a head) and
  `tools[].crib` (link a job tool to a crib tool), and nested arrays in `cut_order` as blocks.
- Job setup rules J1 to J11, checked before planning: unknown or missing heads, links outside
  the head's crib, a crib link on a plasma or laser op, spindle-only ops on a thermal head, a
  block that mixes heads, incomplete crib tools, links whose diameter, T or H disagree with the
  posted numbers, a multi-tool job on a spindle head with no `tool_change` setup, and missing
  reference head or offsets on a job that uses more than one head.
- `campanion machine PROFILE.json [--job JOB.json] [-o OUT.json]`: print a profile's heads,
  cribs, reference head and shared axes, run the setup rules, and write it as v3.
- GUI Machines window: each head's kind and crib (or why it has none), its mount (reference
  head or offset), shared axes, a reference-head picker, and a Setup check list. Saving a
  profile that breaks a rule is refused.
- A job that runs on more than one head is checked but refused by `run` and export ("not
  supported yet"), since head-change output is Layer 2.

### Fixed

- A changer tool with no name was saved as `"name": ""` and the profile then failed to load.
- Saving a profile from the GUI dropped head offsets, `safe_z`, `max_power`, a custom head kind,
  and a bed that was not derived from the work area.

### Changed

- A job that names a machine profile and runs more than one tool on a spindle or extruder head
  whose profile has no `tool_change` block is now refused (J10). Jobs without a machine profile
  are unchanged.

## 0.30.0 — 2026-11-27

**NOT hardware-tested.** This is a safety fix for mill and router tool changes. The new output has
been checked by read-back, the modal audit and tests only; it has not been run on a machine.
Dry-run the first program with the spindle off, Z well clear, and a hand on feed hold. CAMpanion
is still primarily command-line driven; the GUI is in development.

### Fixed

- Tool changes on `linuxcnc`, `linuxcnc_router`, `mach3` and `mach4` could crash the new tool
  into the part: they wrote `T M6` with no retract and no tool-length offset, then moved X, Y and
  Z together to the next cut with no tool-length offset applied. Each change now:
  - turns off cutter compensation, the spindle (or other running process) and coolant;
  - retracts in machine coordinates with `G53 G0 Z0` (the top of Z on a machine homed at the
    top), or the machine profile's `tool_change.retract_z`;
  - writes `T{tool} M6`, then `G43 H{tool}`;
  - turns the spindle and coolant back on at the same speed, with an optional user dwell;
  - moves to the next cut in X and Y at the retract height, then lowers Z in a separate move.
  A feed move straight after a change is refused.

### Added

- Machine profile head `tool_change` block: `length` (`controller` or `probe`), optional
  `retract_z`, optional `spin_up_dwell`, and with `probe` a tool-setter `probe` block (`x`, `y`,
  `setter_z`, `clearance`, `overtravel`, `feed`). Every probe value is required; none is
  defaulted. See `docs/machine-profile.md`.
- Job file `tools[].approx_length`: the operator's approximate tool length, used to start the
  probe move. Required for every tool when the head uses `probe`.
- LinuxCNC tool-setter cycle (`linuxcnc`, `linuxcnc_router`) with `length` `probe`: `G49`, move
  to the setter with `G53`, `G38.2` probe, store the measured length with `G10 L1`, retract, then
  `G43 H`. Mach3 and Mach4 use `controller` (the M6 macro or operator measures the tool).
- Post definition `tool_change_sequence` block (`retract`, `length`, optional `probe`); read-back
  and the modal audit accept the probe expression lines only when they match the post's template.

### Changed

- Golden G-code for the four posts above gains the retract and `G43` lines at each change and
  the split first rapid; the LinuxCNC files are renumbered (`N` words) because of the added
  lines. Haas, Fanuc and the other posts are unchanged.
- A post without `tool_change_sequence` refuses a machine profile `tool_change` block instead of
  ignoring it.

### Known limits

- Not hardware-tested.
- `G53 G0 Z0` assumes Z homes at the top of travel. Set `retract_z` if yours does not.
- No CAMpanion probe cycle on Mach3 or Mach4 yet; `probe` is refused there.
- `haas` and `fanuc` keep their earlier tool change, which already writes `G43 H` but moves X, Y
  and Z together on the first rapid. `linuxcnc_5ax` and `linuxcnc_5ax_tcp` are unchanged.
- The spindle restart after a change reuses the speed that was running before it; the next
  operation's speed follows when it differs.

## 0.29.0 — 2026-11-20

**NOT printer-tested.** Image orientation is unverified until an asymmetric test part is printed.
Check any `.pm7m` on the printer screen and print a test before a real job. CAMpanion is still
primarily command-line driven; the GUI is in development.

### Added

- Painted zones. In the Supports tab, Paint support, Paint no-support and Erase paint brush part
  faces in the 3D view (left-drag; a ring shows the brush). Support faces get supports at the
  painted zone spacing even below the overhang angle; no-support faces never get an automatic
  support. Marks are stored per triangle, so they follow the part through pose changes. One
  stroke is one undo step. On the CLI: `--zones FILE.json` with `--zone-spacing`.
- Cross-bracing between pillars (`--brace-diameter`, `--brace-span`, `--brace-pitch`, or the
  Cross-bracing section). Struts follow a minimum spanning tree of neighbouring pillars and are
  left out where they would come near the part.
- Tip penetration (`--tip-penetration`, or per preset): tips sink into the part instead of
  touching it at a point.
- Saved tip presets and a preset mix. The GUI saves named presets to `resin-tip-presets.json` in
  the user config folder; each kind of support (overhang, island, lowest band, painted, added by
  hand) can use a different preset, and a selected support can be switched. On the CLI:
  `--presets FILE.json` and `--preset-mix overhang=fine,island=heavy`.
- Slice islands. `campanion resin` warns about regions that start with nothing under them. The
  Slice tab colours and outlines them, counts them, and has Previous / Next island buttons.

### Known limits

- Nothing in this release has been printer-tested. Image orientation is unverified.
- The only `.pm7m` format written is the Anycubic Photon Mono M7 Max layout.
- Branching trees, hollowing, auto-orient and calibration-print geometry are not included.
- Braces are straight zig-zag struts along the spanning tree only.
- Painted faces that face up or sideways, or have part below them, cannot take a vertical
  support; they are counted, not supported.
- The brush paints whole triangles: every front-facing triangle with a corner or centre inside
  the brush. On a coarse mesh one large triangle can paint a wide area.
- The slice island check is pixel overlap with the layer below only.
- The GUI is still in development. CAMpanion remains primarily command-line driven.

## 0.28.2 — 2026-11-20

**NOT printer-tested.** Image orientation is unverified until an asymmetric test part is printed.
Check any `.pm7m` on the printer screen and print a test before a real job. CAMpanion is still
primarily command-line driven; the GUI is in development.

Support generation on a many-triangle part is now dominated by a one-time XY index of
the mesh, not a full walk of every triangle for every self-support ray. Island detection
still uses the user-entered layer height (or the detection step the user typed). The
Supports tab shows a progress bar while generate runs in the background.

### Fixed

- Placing supports on a fine mesh was unusably slow: each overhang sample shot a
  vertical ray that tested every triangle. A 177,558-triangle part took 113 s at
  0.50 mm layer height, almost all of it in those rays (about 97,600 rays × 177,558
  tests). Placement now builds a uniform XY grid (with a Z range check) and tests
  only the triangles whose bounds overlap the ray. The same part finishes in 0.34 s
  at 0.50 mm and 0.40 s at 0.05 mm on the same machine. Results match the previous
  linear walk on the synthetic regression meshes, and on a grid of vertical rays
  through that 177,558-triangle part.

### Known limits

- Nothing in this release has been printer-tested. Image orientation is unverified until
  an asymmetric test part is printed.
- Paint-on supports, no-support zones, branching trees, hollowing, auto-orient, and
  calibration-print geometry are not included.
- The undercut chamfered raft is unchanged and still unprinted. The only `.pm7m` format
  written is the Anycubic Photon Mono M7 Max layout derived from the sample file.
- The GUI is still in development. CAMpanion remains primarily command-line driven.
- Cutting processes still use the 2D viewport. FDM toolpath drawing is not wired up yet.


## 0.28.1 — 2026-11-20

**NOT printer-tested.** Image orientation is unverified until an asymmetric test part is printed.
Check any `.pm7m` on the printer screen and print a test before a real job. CAMpanion is still
primarily command-line driven; the GUI is in development.

The resin Orient tab can now move a part: typed X/Y/Z with snap, left-drag in the 3D
viewport, Center on plate, and Drop to plate. Generate supports runs on a background
thread with progress and cancel, so a long detection walk no longer freezes the window.
A panic hook writes a crash log under `~/.cache/campanion/crash-*.log` (or
`$CAMPANION_CACHE_DIR`) and prints the path.

### Fixed

- Orient Position and Rotation fields were displayed but never applied to the mesh,
  the viewport, generate, or slice, so a part could not be translated. Empty fields
  still mean "as imported." Once a pose is set, slice keeps that XY instead of
  recentring the plate.
- Generate supports (and Optimize) ran on the UI thread. Island detection on a
  fine, many-triangle mesh can take well over a minute; the window would stop
  responding and look as if the program had crashed. Work now runs in the
  background, reports the current stage and layer, and can be cancelled at the next
  layer or stage check. Errors are shown as plain messages. A panic during this
  work writes a crash log and names its path rather than vanishing.

### Known limits

- Nothing in this release has been printer-tested. Image orientation is unverified until
  an asymmetric test part is printed.
- Paint-on supports, no-support zones, branching trees, hollowing, auto-orient, and
  calibration-print geometry are not included.
- The undercut chamfered raft is unchanged and still unprinted. The only `.pm7m` format
  written is the Anycubic Photon Mono M7 Max layout derived from the sample file.
- The GUI is still in development. CAMpanion remains primarily command-line driven.
- Cutting processes still use the 2D viewport. FDM toolpath drawing is not wired up yet.


## 0.28.0 — 2026-11-20

**NOT printer-tested.** Image orientation is unverified until an asymmetric test part is printed.
Check any `.pm7m` on the printer screen and print a test before a real job. CAMpanion is still
primarily command-line driven; the GUI is in development.

A shared 3D viewport for resin (and later FDM and other processes): orbit, pan, zoom, fit-all,
and Top / Front / Side / Iso. Support tips can be added on the part surface, dragged, deleted,
and undone in any view, not only Top. Cutting workspaces keep the existing 2D viewport.

### Added

- A reusable orthographic 3D viewport (Z-up, machine millimetres). Mouse bindings follow
  SolidCraft's documented default (https://docs.solidcraft.io/guide/ui-tour.html): right-drag
  orbits, middle-drag pans, and the wheel zooms at the pointer. Shaded meshes are drawn with
  a software z-buffer so depth reads correctly and the image appears in screenshots. The
  scene API accepts polylines for later FDM and toolpath drawing.
- The resin Orient, Supports, and Slice solid panes use this viewport. Part, raft, pillars,
  and islands are coloured as before. The build volume is drawn only when the selected
  machine profile has a bed or screen size; otherwise the control explains that those fields
  must be entered. Fit all frames the volume when it is known.
- Direct support editing in 3D: click the part surface (ray pick) to add a tip, drag a tip
  along the surface, Delete removes the selection, Ctrl+Z undoes. Disabled controls still
  say why and what to enter.

### Known limits

- Nothing in this release has been printer-tested. Image orientation is unverified until
  an asymmetric test part is printed.
- Paint-on supports, no-support zones, branching trees, hollowing, auto-orient, and
  calibration-print geometry are not included. Fitting measurements to constants is not
  implemented.
- The undercut chamfered raft is unchanged and still unprinted. The only `.pm7m` format
  written is the Anycubic Photon Mono M7 Max layout derived from the sample file.
- The GUI is still in development. CAMpanion remains primarily command-line driven.

## 0.27.0 — 2026-11-20

**NOT printer-tested.** Image orientation is unverified until an asymmetric test part is printed.
Check any `.pm7m` on the printer screen and print a test before a real job. CAMpanion is still
primarily command-line driven; the GUI is in development.

Resin island detection, a calibration-backed support optimizer, a first Supports tab, and GUI
Slice/Export that write a real `.pm7m` with the same slicer as `campanion resin`.


### Added

- First-appearance island detection (including mid-air bodies) at a user-entered layer
  height and cell size. Auto placement can cover every detected island, with an optional
  ignore-area and optional denser spacing in a lowest band (height and spacing must be
  given together).
- A versioned calibration profile (`campanion-resin-calibration/1`). Every optimizer
  constant comes from that file. Missing values are errors. There are no shipped numeric
  defaults. Fitting measurements to constants is not implemented; enter fitted constants
  directly. The geometry of a calibration test print is not defined in this work.
- An automated optimized-supports backend: feature classification (islands, lowest band,
  area jumps, overhangs, cups/suction, thin features) and the holding-force check
  `sum(tip capacity) ≥ safety factor × (peel + suction + weight)`. The optimizer tightens
  spacing or upgrades within the user's tip palette to meet the check while preferring
  smaller scar area. It refuses to run without a complete profile. Uniform and manual
  modes still work without one.
- `campanion supports` / `campanion resin --supports` flags: `--layer-height` (on
  `supports`; `resin` reuses its slice layer height), `--detect-cell`,
  `--island-ignore-area`, `--lowest-band-height` / `--lowest-band-spacing`,
  `--calibration`, `--optimize`, and `--points-out`. Points files also accept an optional
  preset column.
- Resin GUI (v0.4 theme): Orient, Supports, Slice, and Export with a clear primary action
  on each tab. The Supports tab lists and colours islands, edits tips by click and drag
  with undo, has a palette editor that stays empty until a preset is saved, and a
  Calibration panel that lists missing constants (plain labels with units, not JSON keys)
  and keeps Optimize disabled with a wrapped reason until the profile is complete.
  Disabled controls say why and what to enter. Fields have units and tooltips. No numeric
  defaults are shipped. A Top / Front / Side / 3D view shows pillar heights and mid-air
  islands. The laser-style operation timeline is hidden on resin tabs. The machine
  selector is used; Export names the target printer. Hover readouts sit next to the cursor
  in the viewport.
- The Slice tab runs the same slicer as `campanion resin`. Export writes a real `.pm7m`,
  including supports and the raft when they were generated. Print settings come from a
  user-chosen sample `.pm7m` (the same file `--params-from` uses); missing settings are
  refused. For the same inputs, GUI export bytes match the CLI. The LCD layer view is the
  real raster, zoomed to exposed pixels.
- Standard gravity is the physical constant 9.80665 m/s². It is not a user calibration
  value and is not listed as missing.

### Known limits

- Nothing in this release has been printer-tested. Image orientation is unverified until
  an asymmetric test part is printed.
- Paint-on supports, no-support zones, branching trees, hollowing, auto-orient, and
  calibration-print geometry are not included. Fitting measurements to constants is not
  implemented.
- The undercut chamfered raft is unchanged and still unprinted. The only `.pm7m` format
  written is the Anycubic Photon Mono M7 Max layout derived from the sample file.
- The GUI is still in development. CAMpanion remains primarily command-line driven.

## 0.26.1 — 2026-11-19

Run-tab viewport follows the planned job while streaming. **NOT hardware-tested. First run: low
power, hand on the power switch.**

### Fixed

- The Run view now draws the planned toolpath, fitted to the job, instead of clipping the
  viewport to only the few millimetres already acknowledged. The completed prefix is highlighted
  from acknowledged lines, and a live head marks the DRO/status work position. The same view
  holds when idle, paused, in alarm, and after Stop.
- Jog pad buttons and the jog-feed field are visibly disabled, with a lock message, while the
  controller is running or in hold.

## 0.26.0 — 2026-11-19

Grbl-class laser streaming on the Run tab and a `campanion stream` command, following the public
Grbl v1.1 interface and commands documents. **NOT hardware-tested. First run: low power, hand on
the power switch.** CAMpanion is still primarily command-line driven.

### Added

- A live **Run** tab for a connected Grbl-class controller over USB serial: port picker, a baud
  rate you select or type (Grbl documents 115200 8-N-1; nothing is assumed), connect and
  disconnect, status polling with `?`, a DRO, Start, Pause/Resume (`!` / `~`), STOP (`0x18`
  soft-reset followed by `M5` verification), alarm and error display with the numeric code, and
  `$X` unlock only after confirm.
- Character-counting streaming that uses a serial RX buffer size entered on the machine profile.
  If that size is unset, character-counting is refused with a clear message. Send-response safe
  mode needs no buffer size.
- Frame traces the job bounding box with the laser off (`M5`/`S0`) at a frame feed you enter.
  Jog uses `$J=` only when the controller is idle, with a jog feed you enter; jog is locked in
  hold. The playhead follows acknowledged G-code lines. The last acknowledged line is kept on
  Stop. While running, only Pause and STOP stay available. The STOP button on every tab becomes
  live once a controller is connected.
- `campanion stream` sends a posted G-code file over a serial port with the same protocols.
  `--list` prints ports. On Linux, membership in the dialout group is typically required to open
  a USB serial device.
- Optional machine-profile field `rx_buffer` (character count). Omitted by default; never
  invented.

### Known limits

- This release has not been hardware-tested. First run: low power, hand on the power switch.
- Home (`$H`) and Set Origin are not sent in this slice. Resin Orient/Supports remain later
  milestones. Movable start-point markers, visual height planes, colour selectors, and laser fill
  raster sources are still later work. Off-sheet is a warning, not an export refusal.
- The in-process `mock-grbl` port is only offered when `CAMPANION_STREAM_MOCK` is set or when
  taking screenshots. It is a simulator, not a machine.

## 0.25.0 — 2026-11-19

Simulate and Export for the graphical cutting workspace, so a first-time user can go from a new
machine profile to saved G-code that matches the CLI. **Not physically tested.** CAMpanion is
still primarily command-line driven; this release does not talk to a machine.

### Added

- A **Simulate** tab on cutting workspaces, between Operations and Export. Playback, play/pause,
  preview-speed, and the existing scrubber are linked to a G-code listing: the current line is
  highlighted, and clicking a line jumps the playhead. Cuts and rapids stay visually distinct.
- A run-time estimate that uses only feeds and delays already on the planned IR (values you
  entered). Rapids with no entered rate are omitted from the total; the UI does not invent a
  rapid rate. Preview speed on the tab is not a machine rate.
- Pre-flight checks on Simulate and Export: off-bed and empty operations (or missing cut feeds)
  block export; unused contours, crossing lead-ins, off-sheet parts, missing material values,
  and a laser operation with no power are warnings. Preview G-code stays available when export
  is blocked; writing the file still uses the same off-bed refusal as `campanion run --post`.
- The Export post chooser lists posts documented for the selected head (for a laser,
  `grbl_laser`), plus a post already named on the machine profile.
- A short graphical-workspace Quick start in the README, after the CLI Quick start. The
  CLI-first notice is unchanged: the GUI is still in development and does not talk to a
  machine.

### Fixed

- Saving or exporting after an operation is selected no longer writes stale Setup placement
  fields onto the first part. A part dragged or typed off the bed still blocks export.

### Known limits

- Movable start-point markers in the viewport, visual height planes, and applying colour
  selectors are not in this slice. Laser fill still needs a raster source. A laser post may
  omit Z when it does not emit height words; planned IR Z still follows `z_zero`.
- 3D place-on-face is not in the job format. Off-sheet is a warning, not an export refusal.
  Off-bed export is still refused. The Run tab, including serial streaming to a controller, and
  resin Orient/Supports, remain later milestones.
- This release has not been physically tested.

## 0.24.1 — 2026-11-19

Operations review fixes for the graphical workspace. **Not physically tested.** CAMpanion is still
primarily command-line driven; this release does not talk to a machine.

### Fixed

- New operations are assigned to every imported part by default, not to a layer that may exist on
  only one file. The layer list shows names from every part (for example `OUTER` from an SVG and
  `LEFT` / `RIGHT` from a DXF). An operation that matches no geometry shows an inline warning on
  the operation itself, not only in the status bar.
- Multi-part planning skips a part that has no geometry for a selected layer, with a warning,
  instead of failing the whole job. A typo layer that matches nothing on any part is still refused.
- The Operations screenshot and demo job now assign by part and keep the planned toolpaths in the
  viewport (stale toolpaths stay dimmed). Previously a leftover layer filter and a scene refresh
  could leave the viewport with part outlines only.
- Switching to a resin machine clears the previous cutting job's post id and export file name.
- Cut-order up/down buttons stay on one row with the operation name.

### Known limits

- Movable start-point markers in the viewport, visual height planes, and applying colour
  selectors are not in this slice. Laser fill still needs a raster source. A laser post may
  omit Z when it does not emit height words; planned IR Z still follows `z_zero`.
- 3D place-on-face is not in the job format. Off-sheet is a warning, not an export refusal.
  Off-bed export is still refused. Run, and resin Orient/Supports, remain later milestones.
- This release has not been physically tested.

## 0.24.0 — 2026-11-19

Setup bug fixes and the first Operations milestone (G2) for the graphical workspace.
**Not physically tested.** CAMpanion is still primarily command-line driven; this release
does not talk to a machine.

### Added

- Operations: Add Operation is limited to the types the selected head can run (laser cut /
  score / fill, plasma and jet profile, spindle face / profile / pocket / drill first). Assign
  by part, layer, or contour. Automatic cut-order rules (`inner_first`, `cuts_last`) with a
  drag-or-arrow override in an ordered list; explicit `cut_order` still wins. Tabs/bridges,
  lead-ins, and job-level clearance/retract fields stay empty until typed. Real-unit material
  presets with orange per-field overrides, Reset, and Save to library. Plasma small-hole
  rules are stored as entered; posts do not invent THC codes.
- Auto-regenerate after edits (about 300 ms debounce, background thread, cancel on newer
  edits, stale toolpaths drawn dimmed). The temporary Regenerate button is gone.
- Planning applies stored Setup hooks when they are set: `z_zero` of `bed` raises posted Z by
  the user-entered stock thickness; `start_from` of `user_origin` or `current_position` with a
  `job_origin` shifts XY so that anchor is program (0, 0); `order_rules` sort operations when
  `cut_order` is empty. Omitted keys stay byte-identical to previous releases.

### Fixed

- Array and Arrange tool windows no longer cover the bed-size label.
- The properties panel scrolls, so Origin and Sheet fields stay reachable.
- Opening `examples/laser_rect.job.json` from the repository root no longer looks for
  `examples/examples/laser_rect.svg`.
- Resin screenshot frames show a labelled example resin machine, not the example laser card.
- `job-machine-picker.png` now captures the open machine-profile dropdown.

### Known limits

- Movable start-point markers in the viewport, visual height planes, and applying colour
  selectors are not in this slice. Laser fill still needs a raster source. A laser post may
  omit Z when it does not emit height words; planned IR Z still follows `z_zero`.
- 3D place-on-face is not in the job format. Off-sheet is a warning, not an export refusal.
  Off-bed export is still refused. Run, and resin Orient/Supports, remain later milestones.
- This release has not been physically tested.

## 0.23.1 — 2026-11-19

Setup review fixes for the graphical workspace. **Not physically tested.** CAMpanion is still
primarily command-line driven; this release does not talk to a machine.

### Changed

- The top-left ribbon card is the machine selector: it shows the selected machine name and
  type, a dropdown of machine profiles, and Manage…. The workspace family is no longer chosen
  in the UI; the process comes from the selected machine head.
- Setup properties show placement for the selected part. Origin and sheet live in a
  collapsible Job section. Array, Arrange, and Rotate parameters are in those tools' panels.
- Until Operations auto-regenerate ships, a temporary regenerate action lives only on the
  Operations tab. Generate buttons were removed from Setup, the process tree, and Export.
- The viewport draws the machine-profile bed at its stored size, with the sheet inside it,
  and fits the view to the bed when a job or machine is opened.

### Fixed

- Multi-part import, linked copies, and Array now have a GUI path that populates the Parts
  list with instances. Array and Arrange no longer depend on hidden fields in the properties
  panel.

### Known limits

- Limits listed under 0.23.0 still apply. This release has not been physically tested.

## 0.23.0 — 2026-11-19

Setup milestone for the graphical workspace: a New Job flow, a drawn bed, multi-part import,
linked copies, array, arrange, align, mirror, rotate, and typed origin fields, saving
`campanion-job/2`. **Not physically tested.** CAMpanion is still primarily command-line driven;
the GUI can now lay out and save a multi-part job and generate toolpaths through the existing
CLI path, but it does not talk to a machine.

### Added

- Optional `campanion-job/2` hooks, omitted by default: `z_zero`, `stock_thickness`, `datum`,
  `start_from`, `job_origin`, and `order_rules`. Old files that omit them still load, and
  posted G-code stays byte-identical when those keys are omitted. A set `datum` is applied to
  instance placements (it needs a sheet or a stock box). `z_zero` of `bed` is stored; posted Z
  still uses stock-top as zero until a later change applies the thickness shift. `order_rules`
  and `start_from` / `job_origin` are stored for later Operations and Run work.
- Optional machine-profile `kinematics` path and a nested head `changer` (child tools with
  optional XYZ offsets and an optional change-sequence id). No change codes or machine limits
  are invented. Existing profiles that omit these keys still load and save without them.
- Setup UI: Job tab (machine, process, units), Parts list, multi-part import, linked copies,
  array, arrange (empty gap is 0 mm and is noted), align, mirror, rotate, place at origin,
  typed placement including scale and mirror, sheet versus bed, off-bed parts drawn in red,
  off-sheet parts warned. The GUI saves multi-part `campanion-job/2` files the CLI can run.
  The CLI-first banner is unchanged.

### Known limits

- 3D place-on-face is not in the job format; STL/STEP footprints can only be moved in X and Y.
- Off-sheet parts warn and are not refused at export. Off-bed export is still refused.
- Automatic `order_rules` are not applied to planning yet. `cut_order` or file order still wins.
- Start-from and job-origin are stored, not yet used by Run or Frame.
- Nested changers are stored, not posted.
- The Run tab, resin Orient/Supports, and auto-regeneration after every edit remain later
  milestones.

## 0.22.1 — 2026-11-17

The chamfered raft is inverted so the bed contact is smaller than the top, forming an undercut a
scraper can get under. **Not printer-tested and not physically tested.** CAMpanion is still
primarily command-line driven; this is a CLI fix and the GUI is a work in progress.

### Fixed

- The raft's top outline is now the part footprint plus `--raft-margin`, and the bottom (bed side)
  is inset by `thickness / tan(chamfer angle)`, with the angle still measured from the plate.
  v0.22.0 put the slope the other way (wide on the bed, narrow on the part). An inset that would
  collapse the bottom face is refused. Corner relief is still applied to the wide top face.

## 0.22.0 — 2026-11-17

Resin support generation with a chamfered raft, so a scraper can get under the base to take the
part off the plate. **Not printer-tested and not physically tested:** the geometry was checked by
unit tests, a slice round-trip, and previews, and has not been printed. CAMpanion is still
primarily command-line driven; this is a CLI feature and the GUI is a work in progress. There is
no on-screen support editor yet.

### Added

- `campanion supports MODEL.stl -o OUT.stl` writes a watertight multi-body STL: the part is lifted
  off the plate, a raft sits under it, and vertical pillar supports reach downward-facing overhangs.
  The raft's bottom outline is the footprint plus a user-set margin; the top is inset by
  `thickness / tan(chamfer angle)`, with the angle measured from the plate, so the edge slopes
  inward going up. Optional corner relief cuts each corner back along both edges (`0` keeps sharp
  corners).
- Pillars are a foot, a straight shaft, and a tapered tip. Overhangs are faces whose angle from
  vertical is at or above `--overhang-angle`. `--points FILE` adds explicit `x y` or `x y z`
  contacts (millimetres); `--points-only` uses only those points. `--preview FILE.png` writes a
  shaded 3/4 view.
- `campanion resin --supports` generates the same supports and slices them to `.pm7m` in one step.
  `--supports-out` writes the supported STL as well.
- Every support length and angle is required, from a flag or from `--support-params FILE.json`
  (flags override it). Nothing is assumed. `--part-lift` is the gap from the raft top to the
  lowest point of the part, and is a different flag from resin's `--lift-height` (the printer's
  peel move). Units are millimetres.

### Deferred

- Painted no-support zones, per-region settings, branching tree supports, scaffolding, and GUI
  editing of supports are not in this release. Anti-aliasing is still not implemented.

## 0.21.0 — 2026-11-17

Resin MSLA output for the Anycubic Photon Mono M7 Max. **Not printer-tested:** the output was checked
against one slicer export and by reading it back, and has not been printed. CAMpanion is still
primarily command-line driven; this is a CLI feature and the GUI is a work in progress.

### Added

- `campanion resin MODEL.stl -o OUT.pm7m` slices an STL into 6480 x 3600 layer bitmaps and writes a
  `.pm7m` (machine name `Anycubic Photon Mono M7 Max`). No exposure, lift or layer value has a default:
  each comes from a flag or from `--params-from` an existing `.pm7m`. The result is read back before it is
  written. No supports, rafts or anti-aliasing yet.
- `campanion resin-info FILE.pm7m` checks a `.pm7m` and prints its layer settings.
- New crate `campanion-resin`: the `.pw0Img` run-length codec, a mesh slicer (non-zero winding fill), the
  `.pm7m` writer and reader, a small zip reader/writer, and thumbnails. It adds the `png` and
  `miniz_oxide` dependencies.
- Format notes, assumptions and gaps are in `docs/resin.md`. Against the sample, all 592 layer images
  re-encode byte for byte and `scene.slice` is rebuilt byte for byte.

## 0.20.0 — 2026-11-15

Backend data model for the approved GUI v0.4 spec: `campanion-machine/2`,
`campanion-job/2` with a parts list and linked instances, and a cancellable planner
that runs every instance in order. CAMpanion is still primarily command-line driven;
the GUI is a work in progress and has not been machine-tested. This release is
CLI-first. The current GUI keeps compiling on the new model with only a minimal
adaptation; the machine selector, New Job, Setup, and Operations UIs come later.

### Added

- `campanion-machine/2` distinguishes gantry (user-entered bed and a mix of heads) from
  resin (no heads; user-entered screen/bed). Heads may be laser, plasma, spindle,
  extruder, or another kind. Per-head XYZ offsets, safe-Z, and max power are stored only
  when the user enters them. `campanion-machine/1` files are migrated on load.
- `campanion-job/2` names a machine and head, a job type (`cut_route` or `print`) derived
  from that head, a parts list with linked instances, operation selectors (whole part,
  layers, colour, or stable contour ids), an explicit cut order, per-contour overrides,
  and material presets in real units (percent or watts, mm/min, passes). Raw `0..=1`
  power is rejected. `campanion-job/1` files are migrated on load.
- The planner plans every instance in order, warns about parts off the bed, contours
  with no operation, and lead-ins that appear to cross another part, and refuses G-code
  export when a part is off a user-entered bed or work area. `plan_job_cancellable`
  stops at the next instance or operation boundary.
- `campanion run` accepts a multi-part job. An arrayed two-instance laser job has a
  G-code golden; equivalent single-instance v1 and v2 jobs produce the same output.

### Changed

- Opening a v2 or multi-part job in the current GUI generates and posts from the loaded
  file so instances are not dropped. Saving that file from the current Setup editor is
  refused until the Setup UI can represent it.

## 0.19.1 — 2026-11-15

Generate toolpaths after importing a part from another folder, or before the job
is saved. CAMpanion is still primarily command-line driven; the GUI is a work in
progress and has not been machine-tested.

### Fixed

- Importing an SVG or DXF from an arbitrary folder and clicking Generate no longer
  fails with "source path must be relative to the job file". Unsaved jobs plan
  from the absolute path already in memory. On Save, the job stores a path
  relative to the job file when one can be formed (including `..`); otherwise it
  stores the absolute path. The job format and CLI accept either form.

## 0.19.0 — 2026-11-15

User machine profiles live in the config directory, with one or more heads and a per-head
material library. CAMpanion is still primarily command-line driven; the GUI is a work in
progress and has not been machine-tested.

### Added

- A `campanion-machine/1` profile file (see `docs/machine-profile.md`) stored under
  `CAMPANION_CONFIG_DIR/machines`, `$XDG_CONFIG_HOME/campanion/machines`, or
  `$HOME/.config/campanion/machines`. A profile has a name, units, an optional work area,
  optional controller and post, and one or more heads. Each head has a process, an optional
  post, and a user-entered material library. No machine limits, posts, or material values are
  shipped.
- A `campanion-job/1` file may set `machine` with `profile` (the file stem) or `path`, and an
  optional `head`. Planning refuses a toolpath that leaves the entered work area, or a missing
  profile. `machine.model` remains the existing lathe Haas check and is rejected on a cutting
  job.
- The GUI Machines manager (Setup ribbon Machines…, or Machine → Machines…) can create, edit,
  duplicate, delete, import and export profiles. The process tree has a machine and head
  picker; a material button fills only the operation (and tool size) fields that the library
  entry contains. Properties stay filtered to the selected head's process.

## 0.18.2 — 2026-11-15

The graphical workspace now puts the workspace selector, CAM stage tabs, and
tool controls in the same corners as SolidCraft, so switching between the two
is less disorienting. CAMpanion is still primarily command-line driven; the GUI
is a work in progress and has not been machine-tested.

### Changed

- The workspace selector sits in a card at the top-left of the ribbon, with the
  CAM stage tabs (Process, Setup, Operations, Export, and Run on cutting
  workspaces; Orient, Supports, Slice, Export, and Run on resin; Orient, Slice,
  Export, and Run on FDM) immediately to its right. Tool and operation actions
  are grouped under the selected tab. The CAMpanion wordmark is in the
  application bar. The pinned STOP button stays on the right of every tab. The
  CLI-first banner, lockout rules, file dialogs, placement, editing, and
  process-filtered properties are unchanged.

## 0.18.1 — 2026-11-15

The graphical workspace uses a native file chooser, imports typical SVG files without silently
guessing a scale, can place a part in the job, and filters properties to the active process
(#188, #190). CAMpanion is still primarily command-line driven; the GUI is a work in progress and has
not been machine-tested.

### Added

- File → Open, Import part, Save As, and Export G-code use a native chooser (`rfd` with the
  xdg-desktop-portal backend on Linux, so the release binary does not need an extra GTK install).
  When no chooser is available, a typed-path box shows the current directory and accepts relative
  paths and `~`. File → Enter path… opens that fallback on demand.
- A `campanion-job/1` file may set optional `placement` (`x`, `y`, `rotate_deg`) for a DXF, SVG or
  STEP source. Values are in file units; rotation is counterclockwise about the drawing bounds
  centre, then the translation is applied. Omitted placement is the identity. An STL source may not
  set placement. The GUI can drag the part in the viewport or type the same offsets, and `campanion
  run` applies the transform when planning.
- Tools and operations can be copied, pasted and duplicated (Ctrl+C, Ctrl+V, Ctrl+D, and the Edit
  menu). Delete (Delete, the context menu, and Edit → Delete) removes a tool, an operation, or the
  imported part, and refuses a tool that an operation still uses. Ctrl+Z undoes those edits.

### Changed

- SVG import accepts typical Inkscape and LightBurn files (groups, transforms, `px` or unitless
  page size, hidden elements skipped). When page units are ambiguous, a warning is shown and the
  existing CSS-pixel scale (`96px` = `1in`) is kept; the importer does not silently treat user
  units as millimetres. Import failures are prefixed so the GUI can show them clearly.
- Properties show only fields that belong to the active process. A laser job no longer offers wire
  diameter, pierce delay, or other process-foreign settings. Cut direction `auto` is preserved in
  the job file and shown as `auto`, not as climb.
- Export names from `*.job.json` and `*.ir.json` no longer keep a leftover `.job` or `.ir` stem.
  The 2D viewport waits for a usable pane size before fitting, and refits if the pane is resized
  unless the user has zoomed or panned. `campanion-gui --screenshot DIR FILE` plans and posts the
  opened job. Screenshot completion is printed once.

## 0.18.0 — 2026-11-15

The graphical workspace can now open a part or job, edit operations, generate toolpaths and
export G-code through the existing backend (#185). CAMpanion is still primarily command-line
driven; the GUI is a work in progress and has not been machine-tested.

### Added

- `campanion-gui` can open or import a 2D part (DXF/SVG) or a `campanion-job/1` file, add tools and profile operations, generate toolpaths in the viewport, choose a post, preview G-code, and export `.ngc` / `.gcode` through the same planner the CLI uses. Material values stay blank until the user enters them. Backend warnings and refusals (omitted laser power posting `S0`, a slot narrower than the kerf) are shown in the UI. A banner, the status bar, and Help > About state that this is a preview: CAMpanion is primarily command-line driven and the GUI is still in development. The Run tab, STOP, and all machine I/O stay inert. Resin and FDM remain placeholders. Per-contour kerf and lead-in overrides are not in the job format and stay as a labeled placeholder. `examples/laser_rect.svg` and `examples/laser_rect.job.json` are a small laser job that posts with `grbl_laser`.

## 0.17.0 — 2026-11-15

An early graphical layout preview: menus, workspaces, mode tabs and viewports, with no machine I/O (#183).
CAMpanion is primarily command-line driven; this GUI was a layout preview and is still in development.

### Added

- `campanion-gui` (also `campanion gui`) opens a dark-themed layout shell. The workspace selector chooses Mill/Route, Turning, Thermal/Jet Cutting, Wire Cutting, Resin (SLA) or FDM; Custom stays parked. Mode tabs follow the prep stages for each family, with a Run tab after Export and a STOP button that stays on every tab. The centre viewport can open a `campanion-ir` file and show the toolpath using the existing preview model, with G-code text beside it on the Export tab when a sibling `.ngc` or `.gcode` file is present. Resin Orient, Supports, Slice and Export, and the Run tab, are layout placeholders. The window does not open a serial port or move a machine. This is an early layout preview.

## 0.16.0 — 2026-11-13

Tilting kerf heads share one tool-axis path for waterjet lead and taper and oxy-fuel bevel (#180). This output has not been proven on a machine.

### Added

- A kerf `profile` may set `tilt` with `lead_deg` (along travel, toward the feed when positive) and `taper_deg` (across the wall, toward the waste when positive). Oxy-fuel bevel uses `taper_deg`. The path stores the requested angles as a comment and as the commanded tool axis. An optional `tilt.chart` is a user-supplied JSON table that remaps only the requested taper to a head angle and must include a `reference` citation. The core never supplies a chart. Head travel limits come from the kinematics file the job names. `examples/gantry_head_ab.kin.json` is an illustrative two-joint gantry head; its ±60° limits and 80 mm pivot are example values, not measured machine data. The `waterjet` and `oxyfuel` posts write continuous five-axis A/B with inverse-time `G93` / `G94` when the program has kinematics. `five_axis.retract` is empty because no machine retract is cited. `chord_tol` 0.005 and `axis_tol_deg` 0.1 are post parameters, not measured settings. A post without continuous five-axis output, including `plasma`, refuses a tilted path. This output has not been proven on a machine.

## 0.15.0 — 2026-11-13

A LinuxCNC-style `wire_edm` post writes 2-axis wire EDM paths: a kerf-sized offset of wire radius plus the spark gap named by each pass, a lead from a supplied start hole, tabs, skim passes, and wire off on rapids (#178). This output has not been proven on a machine.

### Added

- A built-in `wire_edm` post, beside `plasma`, `waterjet` and `oxyfuel`, for LinuxCNC-style 2-axis wire EDM. The wire is `Other` process `wire_edm` and uses the LinuxCNC spindle-control words `M3 S{power}` / `M5`. Flush is coolant flood `M8` / `M9`. Named program stop `wire_stop` is `M0`. Codes are from the LinuxCNC M-code manual. `process_cycle` is `per_cut`, so the wire is off on every rapid. The post stores no upper guide. Mill and five-axis audit accept `M0` and `M1` as program and optional stops that do not change motion or modal state. This output has not been proven on a machine.
- A `campanion-job/1` profile may set tool field `wire` (the wire diameter) together with `spark_gap` and `start_hole`. The compensated path sits the wire radius plus that pass's spark gap off the contour. The lead starts at the supplied start hole. Optional `skims` are further profiles, each of which must name a strictly smaller `spark_gap`; feeds and power on a skim are optional. Optional `flush` writes flood coolant around the operation and leaves it on through rapids. A tab leaves the slug attached: the path stops at the tab, the wire turns off, and `wire_stop` is written. The path stays at Z=0. Spark gaps, feeds and the wire diameter are job data, not machine defaults. 4-axis UV / an upper guide, and a second-control dialect, are out of scope.

## 0.14.0 — 2026-11-13

A LinuxCNC-style `oxyfuel` post writes preheat and cutting-oxygen events for a single vertical torch (#176). This output has not been proven on a machine.

### Added

- A built-in `oxyfuel` post, beside `plasma` and `waterjet`, for LinuxCNC-style straight oxy-fuel cuts. The cutting flame is a Torch process and uses the LinuxCNC spindle-control words `M3 S1` / `M5`. Named `Other` processes `preheat` and `cutting_oxygen` are immediate digital outputs `M64 Pn` / `M65 Pn`. `digital_out.preheat_pin` and `digital_out.cutting_oxygen_pin` are post parameters that default to 0 and 1; they are not machine pin assignments. Height-control words stay empty. `process_cycle` is `per_cut`, so cutting oxygen turns off before preheat, and preheat before the torch, on a rapid. Codes are from the LinuxCNC M-code manual. This output has not been proven on a machine.
- A kerf `profile` in a `campanion-job/1` file may set `preheat`. When true, `campanion run` writes `preheat` on, the existing pierce dwell, then `cutting_oxygen` on, and turns cutting oxygen off before preheat before the torch. `min_preheat` is required with `preheat` and is the shortest allowed pierce delay, in seconds. A shorter delay is a code-generation error. The job-stated minimum is written as a G-code comment, and the dwell is recorded in the golden. Bevel waits for the tilt step. Several torches wait for a cited channel-wait code.

## 0.13.0 — 2026-11-13

Mach4 posts omit explicit zero-length dwells and refuse a positive delay that would round to `G4 P0` (#171). A LinuxCNC-style `waterjet` post writes jet and abrasive events for straight cuts (#174). This output has not been proven on a machine.

### Added

- A built-in `waterjet` post, beside `plasma`, for LinuxCNC-style straight waterjet cuts. The jet is a Torch process and uses the LinuxCNC spindle-control words `M3 S1` / `M5`. Named `Other` process `abrasive` is an immediate digital output `M64 Pn` / `M65 Pn`. `digital_out.abrasive_pin` is a post parameter that defaults to 0; it is not a machine pin assignment. Height-control words stay empty. `process_cycle` is `per_cut`, so abrasive turns off before the jet on a rapid, and the jet turns on before abrasive on the next feed. Codes are from the LinuxCNC M-code manual. This output has not been proven on a machine.
- A kerf `profile` in a `campanion-job/1` file may set `abrasive`. When true, `campanion run` writes the abrasive auxiliary after the pierce sequence and turns it off before the jet. Omitted, no abrasive events are written. Optional `pierce_type` is `stationary`, `wiggle`, or `low_pressure` and is posted as a comment; no dialect-specific pierce codes are invented.

### Changed

- With `dwell.decimal_seconds` (the Mach4 post), an explicit zero-duration IR dwell emits no block, and a positive duration that rounds to zero at the post's dwell precision is refused. Read-back and mill audit reject literal `G4 P0` and `G4 P0.0`. Posts without this option keep their existing zero-dwell behavior (#171).
- When `process_cycle` is `per_cut` and more than one process is on, the writer turns them off in last-on-first-off order before a rapid, and back on in the original order before the next feed.
- The `plasma` post lists `auxiliaries` (none). An `Other` name such as `abrasive` is refused instead of falling back to `process.other`.

## 0.12.2 — 2026-11-13

`campanion audit` re-checks a finished G-code file, job-file tools may set a name, closed job-file profiles start at the same documented point as the profile-document route, and the README describes CAMpanion as a standalone application (#172). This output has not been proven on a machine.

### Added

- `campanion audit FILE.nc --post ID|FILE.json` re-audits a finished G-code file against that post's rules. `run` and `post` already audit the text they write; this command is how a check such as refusing any `S` above 0 in a file that records that power was not set can be applied to an existing file. The status is 1 when the file is refused.
- A `campanion-job/1` tool may set optional `name`, the same short string a profile document already accepted. The name is stored on the IR tool. An empty name is rejected. Existing jobs that omit the field are unchanged.

### Changed

- Closed profiles in a `campanion-job/1` file start at the same point as `campanion ir --job` and `campanion ngc --job`: the midpoint of the longest straight edge of the compensated, travel-oriented path (ties prefer the smaller rounded midpoint, x then y, then the earlier segment), or the sharpest corner when there is no such edge. This includes `lead_in`/`lead_out` `none`, so `tabs.count` lands in the same places on both routes. The compensated loop, depths and feeds are otherwise unchanged. Diameter-tool jobs that omitted leads previously started at the first imported vertex. See docs/job-file.md.
- CAMpanion is documented as a standalone CAM application. It can still import STEP parts through SolidCraft's `solidcraft-cli`.

## 0.12.1 — 2026-11-12

Mach4 post and pocket start depth from DarkBiscuits (#156, #157), omitted laser power defaults to S0 instead of full scale (#168), and profile retract lifts off the cut before an XY rapid so tabs and lead-in/out none work on non-square shapes (#169). This output has not been proven on a machine.

### Added

- A built-in `mach4` three-axis mill/router post writes metric output with incremental IJK (`G91.1`) and `M9`/`M30` at the end. The opt-in `dwell.decimal_seconds` setting makes read-back treat an integer `G4 P` as milliseconds and a decimal `G4 P` as seconds, matching Mach4, and the writer always emits a decimal P so Mach4 reads seconds. Existing posts keep their dwell behavior and golden output. This output has not been proven on a machine.
- Pocket operations may set `start_depth`, a length downward from the original stock surface. Depth passes start below that Z and still end at `depth`. Omitted or 0 leaves existing output unchanged. Other operation kinds reject the field. This output has not been proven on a machine.
- Kerf-tool (laser or torch) operations in a `campanion-job/1` file may set `power`, an IR fraction in `0..=1`. `grbl_laser` scales that onto `S0`..`S1000`. When a vector program omits process power, the post writes `S0` (beam off), comments the G-code, and warns on stderr; it is never posted at full scale. Audit refuses any `S` above 0 in a file that records that power was not set. A laser raster still takes power from the image. This output has not been proven on a machine.
- Profile documents retract to the clearance plane at the current XY before any later XY rapid, so full-depth tabs and `lead_in`/`lead_out` `none` on non-square shapes no longer refuse with a rapid below the safe plane. This output has not been proven on a machine.

## 0.12.0 — 2026-11-12

Plasma improvements: optional G41/G42 from IR controller compensation, job-file lead-ins and lead-outs with the small-hole rule, automatic contour side and climb or conventional direction, and a narrower-than-kerf refusal plus a warning when a rapid crosses a freed slug (#163–#166). This output has not been proven on a machine.

### Added

- Posts may set `cutter_comp` (`left`, `right`, `off`). A path whose IR compensation is `controller_left` or `controller_right` writes those words before the first feed and cancels at the end of the path. `plasma`, `linuxcnc`, `linuxcnc_router` and `mach3` write `G41`/`G42`/`G40`; `fanuc` and `haas` write `G41 D{tool}`/`G42 D{tool}`/`G40`. Posts that omit the block, including `grbl`, still refuse controller compensation. Computed programs are unchanged. Read-back and mill audit accept `G41`/`G42`, and audit requires cancellation before the program ends. This output has not been proven on a machine.
- `campanion-job/1` profile operations may set `lead_in` and `lead_out` (`none`, `line`, `perpendicular`, or `arc`). A kerf tool that omits them gets an arc of one kerf width. On a closed inside path, leads that would leave the waste are shrunk to the largest size not below a quarter of the kerf, or omitted. Leads are refused with a ramp or helix entry. Diameter tools still default to no leads, so existing mill programs are unchanged. This output has not been proven on a machine.
- Profile operations may set `direction` (`climb`, `conventional`, or `auto`; omitted is climb, and `auto` uses climb once the side is known) and `side: auto`, which treats a closed contour as inside when an odd number of other selected closed contours contain it. They may also set `compensation` (`computed`, `controller_left`, or `controller_right`). Controller compensation does not offset the path; posts with `cutter_comp` write G41/G42. Existing mill programs that omit these keys are unchanged. This output has not been proven on a machine.
- An inside kerf profile that cannot be offset is refused as a slot narrower than the kerf. A later rapid whose XY path crosses a fully cut inner profile with no tabs writes a warning to stderr. This output has not been proven on a machine.

## 0.11.0 — 2026-11-12

Laser raster: optional per-move power in the IR, posts with `power_scale` write each feed's `S` including `S0` on overscan, and `laser_raster` jobs engrave a PGM through the planner (#159–#161). This output has not been proven on a machine.

### Added

- Feed moves in the IR may carry an optional `power` (the same quantity as process-on power). Omitted, the field is absent and old IR loads unchanged. Laser raster uses one value per scan segment.
- Posts with `power_scale`, including `grbl_laser`, write each feed's `S` from that per-move power, including `S0` on a zero-power overscan. A program that uses per-move power refuses a feed that omits it, and a process-on without power writes `S0` instead of filling full scale. Vector programs without per-move power are unchanged, including the missing-power `S1000` comment. Read-back and `compare` check the `S` word against the IR. This output has not been proven on a machine.
- `laser_raster` operations engrave a PGM beside the job. Scan lines zigzag across the placed image at the stated step, with overscan at power 0 and an optional scanning offset applied along each pass so opposite passes agree on the image. Grey is mapped to power by a linear, gamma, or table map; a grey the map sends to zero is power 0. Images larger than 8192 pixels on a side, or more than 4,000,000 pixels, are refused. This output has not been proven on a machine.

## 0.10.1 — 2026-11-12

Post and IR follow-ups contributed by DarkBiscuits: G91.1 incremental arc centres in read-back and mill/five-axis audit, G53 machine retracts in mill audit, tool shapes preserved in IR for per-move mesh verification, and inch output for three-axis mill posts. This output has not been proven on a machine.

### Added

- Optional flat, ball, bull and V-bit cutter geometry in IR tools. Run jobs preserve their shapes and resolve chamfer geometry per tool ID, rejecting conflicting definitions before output (#146).
- `verify --mesh` uses each cutting move's tool geometry when `--tool` is omitted, including tool changes within a path. Missing shapes and unsupported V-bit verification fail explicitly; `--tool` remains a global override (#146).
- Three-axis mill and router posts may set `"units": "inch"`. The IR and physical tolerances stay in millimetres. The writer emits `G20` and converts linear words (`X` `Y` `Z`, `I` `J` `K`, `R`) and units-per-minute feeds; read-back and mill audit convert them back to millimetres. Template literals are not converted. Rotary, five-axis, and lathe inch configurations are refused. Built-in posts stay metric. This output has not been proven on a machine (#88).

### Fixed

- Post read-back, mill audit and five-axis audit accept `G91.1` as an explicit declaration of incremental IJK arc centres. `G90.1` is refused with an explanation that absolute arc centres are not supported. Custom post headers can now declare `G91.1` without failing their own read-back (#144).
- Mill modal audit accepts `G53` machine-coordinate retracts without adding a part-frame motion or changing its position, motion mode or plane, matching read-back (#145).

## 0.10.0 — 2026-11-09

Router gaps from the processes plan: cutter sense on diameter tools, onion-skin depth passes, a deterministic sheet packer with nesting checks, and a LinuxCNC router dialect with a cited probe cycle and vacuum/dust auxiliaries. This output has not been proven on a machine.

### Added

- A diameter tool may set `cutter_sense` (`upcut`, `downcut`, or `compression`) and, with compression, `upcut_length` (millimetres at the tip). Omitted, compensation stays the flat diameter offset. Sense is stored on the job and the IR for later checks; it does not change the 2D offset. Posted G-code is unchanged when the field is omitted. This output has not been proven on a machine.
- A profile, pocket, face, engrave, drill, wrap or live mill may set `onion_skin`, a positive length strictly less than `depth`. Earlier depth passes stop that far short of the floor. The last pass cuts the skin with the same entry as the other passes. Omitting the field leaves the depth plan unchanged. `campanion run` checks that no earlier pass enters the skin and that the last pass reaches the floor. This output has not been proven on a machine.
- `linuxcnc_router` is a millimetre LinuxCNC gantry post: the same RS274 motion as `linuxcnc`, with no rotary axis. A Probe event with a contact pose and a feed is `G38.2` (LinuxCNC straight probe; <https://linuxcnc.org/docs/stable/html/gcode/g-code.html#gcode:g38>). `vacuum` and `dust` are immediate digital outputs `M64`/`M65` (<https://linuxcnc.org/docs/stable/html/gcode/m-code.html#mcode:m62-m65>); pin numbers default to 0 and 1. Any other Other name is refused. Existing posts still fall back to `process.other`. This output has not been proven on a machine.
- Mill jobs may set `sheet` (width and height in the XY plane, origin at (0, 0)) and `nest` (gap, margin, clamp keep-outs and parts). When both are set, `campanion run` packs each part's axis-aligned bounds onto the sheet before building toolpaths. Parts are placed in input order. The first feasible pose wins: ascending Y, then ascending X, then rotation index (0°, then 90° when the step is 90°). The same parts always pack the same way. The packer is not a yield optimiser. It packs rectangles; contour packing can follow. A part lies inside the sheet inset by the margin, clears other parts by the gap, and clears each keep-out by the tool radius plus the gap. A part that does not fit, or that fails a check, exits 1 and nothing is written. Placements are printed on stderr. `--nest-out FILE.json` writes `campanion-nest/1` after the program is accepted. The IR stays ordinary toolpaths in the sheet frame. This output has not been proven on a machine.

## 0.9.3 — 2026-11-03

Code-generation hardening and in-process stock. A modal replay checker and property tests now cover every built-in post (mill, plasma, laser, Grbl, lathe and mill-turn, five-axis with and without TCP, and 3+1 rotary). The audit found five bugs, fixed below: three in posted output and two in the `compare` checker. Mill jobs may model the in-process stock as a Z-dexel and check rapids and the tool assembly against it, with removal rate and engagement per move. This output has not been proven on a machine.

### Fixed

- A continuous move inside the singular cone was refused on `linuxcnc_5ax` and `haas_umc` (`toolpath {i} move {j}: rotary-only move needs a feed`). Subdivision compared the joint midpoint with the requested tool axis, which that cone does not achieve, and split the move until a block was too small to feed. The midpoint is now compared with the forward axes of the solved joints. TCP posts already measured the forward axis.
- A positive feed that rounded to zero at the post's F precision was written as `F0` or `F0.0000`. The move is now rejected. Every built-in post that writes an `F` word was affected (mill, lathe, and five-axis).
- A full circle after an arc of the same sense was treated as the rest of that arc, so a correct program failed `compare`. The full circle is kept as its own move.
- A short arc that ends near the previous arc was treated as another block of that arc, so a correct program failed `compare`. It stays its own move unless it shares that arc's centre.
- A ZX or YZ arc on `grbl_laser` was written with the Z word left out, so the curve was not the programmed arc. That arc is now rejected. XY moves still omit Z.

### Added

- Mill jobs may set `stock` (a box in the part frame) and `stock_model` (`cell`, `enabled`). When the model is on, `campanion run` replays the toolpaths through a Z-dexel of the remaining stock. A rapid that enters the stock, or a shank, holder or head that meets it, fails the run and nothing is written. After an STL program the run prints the leftover and the model-gouge count. A sphere and a finite cylinder are exact on each dexel; a straight cut with a constant axis also subtracts the exact swept cylinder. A rotating axis, an arc and the ball nose are sampled. Steep walls are only as sharp as the cell. This output has not been proven on a machine.
- `audit_five` replays posted five-axis G-code and reports the work frame, TCP, tool length, inverse time, rotary words, and `G53` retracts. Property tests check random programs on `linuxcnc_5ax`, `linuxcnc_5ax_tcp`, `haas_umc`, `haas_umc_tcpc`, and the 3+1 rotary block on `linuxcnc`, `haas`, `fanuc`, and `mach3`. Posted G-code is unchanged.
- `audit` replays posted mill G-code and reports the modal state at each motion. Property tests check random programs on the mill posts (linuxcnc, grbl, mach3, fanuc, haas, plasma, grbl_laser). Posted G-code is unchanged.
- When the stock model is on, each feed move records the removed volume (mm³), the material-removal rate at the IR feed (mm³/min; rapids are skipped; a thread has no mm/min feed), the radial engagement (degrees of cutter circumference in contact, from the dexels at the flute's lowest active level) and the axial depth of cut. The run prints each operation's peak removal rate and peak engagement on stderr. `--stock-report FILE.csv` writes one row per feed move. `--stock-out FILE.json` writes the final height map (`campanion-stock/1`: origin, cell, counts, top Z, and columns with more than one interval). `--stock-snapshots N` also stores a map at the start and after every Nth motion. `campanion view --stock FILE.json` shades that top in plan and draws it as a wireframe in iso; S toggles it, and the scrub picks the latest snapshot at or before the playhead. A dexel can sit about one cell off a wall. A slot engages 180 degrees and a side cut engages `acos(1 - 2s/D)`, within about one cell. A straight slot's removal rate is within about one cell of width. This output has not been proven on a machine.
- `audit_lathe` replays posted lathe and mill-turn G-code and reports diameter or radius X, constant surface speed and its cap, feed per minute or per revolution or inverse time, the turret tool and offset, nose compensation, threading, C-axis engage, the spindle brake, the live tool, face and cylinder interpolation, Y-axis planes, sub-spindle select, part transfer, the tailstock, the steady rest, the parts catcher, bar feed, and two-channel wait codes. Property tests check random programs on the lathe posts (linuxcnc_lathe, fanuc_lathe, haas_lathe, grbl_lathe, generic_lathe_2ch). Posted G-code is unchanged.

## 0.9.2 — 2026-11-02

Collision checks and machine simulation (five-axis stages 5G–5H). This completes the staged continuous five-axis plan (5A–5H). The checks cover the tool assembly against the finished part, fixtures and work-holding; in-process stock is not modelled. This output has not been proven on a machine.

### Added

- Mill jobs may set a tool `assembly` (stickout, flute, shank, holder stack, optional head) and job-level `fixtures` and `collision`. After the gouge check, `campanion run` tests the shank, holder and head — and the flute on a rapid — against the finished part mesh and the fixtures. The first hit names the operation, toolpath, move, body, obstacle and part-frame point. In-process stock is not modelled. The check samples the IR poses; a non-TCP control interpolates joints, so the real path can differ between samples. This output has not been proven on a machine.
- Lathe jobs may set the same `assembly` on a live tool, measured along the live-tool axis, plus optional `chuck` and `sub_chuck` cylinders and the mill `collision` object. After the gouge check, `campanion lathe` tests the shank, holder and head — and the flute on a rapid — against the finished profile revolved about the spindle. No body may touch the chuck, and a holder may not touch a clamped steady rest. An insert holder is tested against the chuck and that steady rest, and the insert against the chuck, in the half-section. The first hit names the operation, toolpath, move, body, obstacle and point. The tailstock quill is not a solid in this check. In-process stock is not modelled. This output has not been proven on a machine.
- The viewer sketches a five-axis machine from an optional kinematics `model`: boxes and cylinders on `base`, `table`, `head` or a rotary letter. `--machine` draws them (a model shows on open; M toggles). The scrub uses the posted joint values. Colliding solids turn red, and the status line shows the joints and the first hit. The solids are not machine CAD. The posted output has not been proven on a machine. `campanion run` stores a tool `assembly` and program `fixtures` when the job has them, and omits both when it does not. An STL fixture is a path and a hash.

## 0.9.1 — 2026-11-02

TCP posts and tool-axis strategies (five-axis stages 5E–5F). This release fixes wrong output from 0.9.0: repost any `haas_umc` or `linuxcnc_5ax` program from 0.9.0 that has an indexed (3+2) toolpath after a continuous toolpath with the same tool axis.

### Fixed

- An indexed toolpath after a continuous five-axis toolpath on the same tool axis now reindexes and turns the work frame back on. In 0.9.0 the frame stayed off, so on `haas_umc` (no G254) and `linuxcnc_5ax` (no machine transform) the cut was written as raw part-frame XYZ while the rotaries remained at the continuous pose.

### Added

- A surface operation may set `tool_axis` (`lead_tilt`, `toward_point`, `away_from_point`, `toward_curve`) on a ball tool when the job has kinematics. The ball centre stays on the 3-axis drop-cutter centre, so the tilted tip is that centre minus the radius times the tool axis and the surface contact is unchanged. The cutting moves are one continuous toolpath. The axis is clamped to `max_tilt_deg` from +Z, and the raster is densified to the program axis step. A rapid that changes a rotary, and a rapid that follows a reorientation, starts at a safe retract: the tip is lifted along the tool axis until the posted machine Z is at least 0. Holder and shank collisions are not checked until the collision stage. This output has not been proven on a machine.
- `five_axis.continuous.tcp` writes a continuous toolpath in TCP mode. XYZ is the part-frame tool tip. Rotary angles still come from `solve_path` (branch continuity, singular cone, and the same reachability and limit errors). Subdivision uses the same chord and axis tolerances: the control is assumed to interpolate the tip linearly and the rotary words linearly, and the tool axis is the forward kinematics of those angles. Inverse time is unchanged.
- Post `haas_umc_tcpc` commands Haas G234 TCPC (`G234 H{tool}` after the rotaries are at zero, `G49` then `G43 H{tool}` after the path). A continuous toolpath with no tool is refused, because `G234 H0` would run TCPC without a length offset. A rapid that changes a rotary is `G1` in `G93` at 5000 mm/min. This output has not been proven on a machine.
- Post `linuxcnc_5ax_tcp` programs the tool tip with rotary words and empty TCP on/off hooks. The machine must run TCP kinematics. The header says `(TCP kinematics required)`. This output has not been proven on a machine.

## 0.9.0 — 2026-11-02

First continuous five-axis release (posts without TCP). Check any program that has a G2/G3 shorter than the output resolution: it now posts as a line.

### Fixed

- An arc shorter than the output resolution, whose rounded ends share an angle about the rounded IJK centre, is posted as a line. It was posted as a G2/G3 that a controller cuts as a full circle.

### Added

- Posts `linuxcnc_5ax` and `haas_umc` write continuous five-axis output without TCP. `five_axis.continuous` selects inverse-time feed (`G93`/`G94`), chord and axis tolerances, and linear `G0`/`G1` blocks with XYZ plus rotary words. The post runs `solve_path` and `subdivide_path`. Arcs and helices are linearised. On `haas_umc` G255 is active and XYZ are G54 coordinates with pivots measured from G54, the same rule as `linuxcnc_5ax`. This output has not been proven on a machine.
- A toolpath may set `singular_cone_deg` (default 1°, range `(0, 10]`, omitted from JSON at the default). Inside that cone of the singular direction, `solve_path` holds the primary rotary at its previous angle and lets the secondary rotary take the tilt. The tool axis stays within the cone of the requested axis. A step that enters or leaves the cone changes the primary by at most `90° + 2 × singular_cone_deg`.
- `subdivide_path` inserts joint-space samples until each segment's midpoint stays within a chord tolerance and a tool-axis tolerance. More than 10000 inserted poses is an error that names the toolpath.
- A toolpath may set `continuous` (default false, omitted from JSON). On a continuous toolpath the verifier rejects a feed whose tool axis changes by more than the program setting `max_axis_step_deg` (default 5°, range `(0, 90]`). The error names the toolpath index, the move index and the angle.
- `solve_path` turns a list of tool poses into joint positions. It keeps the rotary branch, unwinds continuous rotaries so a joint does not jump by 360°, and reports the first pose that leaves a travel limit or that no solution can reach.
- Posts without `five_axis.continuous` reject a continuous toolpath with `post `{id}` has no continuous five-axis output`.

### Changed

- The Haas ST-15Y, ST-20Y and DS-30Y profiles cap live-tool rpm at 6000 instead of 4000. `machine.live_tool_upgrade` is still accepted and no longer changes anything, including on the DS-30Y.

## 0.8.7 — 2026-10-29

### Added

- Lathe `machine` block with cited limit profiles for the Haas ST-15Y, ST-20Y and DS-30Y (travel extents, Y travel, spindle, sync and live-tool rpm).
- Lathe `orient` and `sub_brake` operations. `haas_lathe` writes `M19 R` / `M119 R` for spindle orient (two decimal places) and `M114`/`M115` for the secondary spindle brake. M119 is not written while G14 is active (Haas NGC lathe operator's manual, 2025, §8.1.10, §8.1.37, §8.1.38, §7.1.8).

## 0.8.6 — 2026-10-29

### Added

- Lathe `steady_rest` operation (clamp/unclamp) with a band check; `haas_lathe` writes M146/M147.
- Lathe `bar_feed` operation at program end; `haas_lathe` homes and writes G105 alone on its line, with optional J/K overrides.

## 0.8.5 — 2026-10-29

Second safety patch. Check tabbed jobs: tab `width` is now the bridge left on the part.

### Fixed

- A lathe STEP section keeps a radial end face when a seam pulls it off Z, so `examples/shaft_fillet.lathe.json` runs with solidcraft-cli. It failed with "the two halves of the section differ".
- A ramp or helix entry stays at or below `angle_deg` on every posted descent. The first pass is sized from the retract height, so a ramp that starts above the stock is not the stock step over a length meant for a shorter drop (#91).
- Pocket rings stay at most one stepover apart, so the band between an outer wall and an island is cut when it is narrower than two stepovers, and split and leftover regions always get a pass (#90).
- Pocket area passes honour `entry`: a ramp or helix from the retract height, or an error when that entry does not fit, and a feed between rings at the same depth when the link stays in the pocket (#89).
- A spindle stays on through a tool's depth passes and operations, and retracts above the stock before it stops. Plasma and laser posts keep a per-cut cycle (#93).

### Changed

- Tab `width` is the bridge left on the part, measured along the part edge. On a straight edge the tool-centre gap is that width plus the tool diameter. Profile-document tab gaps are wider by the tool diameter than in 0.8.4.
- Rough toolpaths no longer depend on the platform maths library: candidates within 1e-9 relative are tied and broken by position, then index. Some rough start points and goldens changed.

### Added

- Run jobs accept `tabs` on a profile operation. Bridges match a profile document: a pass below the tab top feeds along the compensated contour, and a full-depth tab rapids at the retract height (#95).

## 0.8.4 — 2026-10-28

Safety patch. Do not run tabbed profile-document output, or multi-tool `campanion run` output, from v0.8.3 or earlier; regenerate it with 0.8.4.

### Added

- Lathe `part` option `catch` with a `parts_catcher` size check; `haas_lathe` writes M36 before the part-off plunge and M37 after the retract.
- Mill jobs accept optional `tools[].speed` and `operations[].speed` (rpm). The operation value wins. `campanion run` copies the resolved speed onto process-on so posts write `M3 S{speed}`.

### Fixed

- Profile-document tabs are crossed by feed moves along the compensated contour at `z + height` (lines, arcs and corners), never as a rapid or a chord (fixes #95). A full-depth tab feeds up to the retract height, rapids there, and feeds back down. Profiles rapid to the pierce point at the clearance height and down to the retract height before feeding to depth; the profile document accepts optional `heights`. The verifier rejects an XY rapid below the retract height.
- `campanion run` writes a tool-change event at the start of the first toolpath and whenever the tool id changes, so mill posts emit `T{tool} M6` (fixes #94). Consecutive toolpaths that share a tool get one change. A spindle operation with no speed fails `run --post` when that post's spindle-on template uses `{speed}`.
- Full circles post on every mill post at any coordinates: a closed arc whose end lies within 1e-9 of a radius of its start is one full turn in the toolpath, the writer, and read-back (fixes #92). `examples/step.job.json` now posts on every mill post.

## 0.8.3 — 2026-10-24

### Added

- Lathe `tailstock` operation (advance/retract) with a tailstock zone check; `haas_lathe` writes M21/M22. Hold force and travel stay machine settings.

### Fixed

- `haas_lathe` writes G99 before G32 thread passes and G98 after them. Haas requires feed per revolution for G32; earlier versions wrote the thread passes under G98.

### Changed

- Docs and error messages call the tilting milling head a "tilting B head", so it is not confused with the linear B axis of positioned Haas ST tailstocks and of DS secondary spindles.

## 0.8.2 — 2026-10-24

### Fixed

- Posting `examples/dome_rough.job.json` (and other programs with very short fitted arcs) no longer fails read-back with "point is off the arc". The read-back comparator ignored the travel of arcs shorter than the tolerance and used angle limits tighter than endpoint rounding.
- A post no longer writes an arc whose end rounds onto its start (a controller cuts that as a full circle). A short one is written as a feed line within the arc tolerance when an axis still moves, and omitted when the rounded end is already the current position. Otherwise posting fails with "arc end rounds onto its start". The read-back comparator now rejects an arc block with equal endpoints unless the program arc is a full circle.
- A split arc no longer emits a feed that repeats the current position, and read-back finishes the arc only after its last block. A short final piece is not left over as the next move.

## 0.8.1 — 2026-10-24

Safety patch. Do not run mill drill output from v0.1.0–v0.8.0, or surface output from v0.3.0–v0.8.0 whose job clearance is below the top of the STL model; regenerate it with 0.8.1.

### Fixed

- Mill `drill` no longer rapids to the hole bottom. Each hole is now a rapid to clearance and to the R plane (job retract height), a plunge feed to depth (pecking when `step_down` is less than `depth`), an optional `dwell`, and a rapid out. Every release from v0.1.0 to v0.8.0 rapided to depth; do not run mill drill output from those versions.
- `campanion run` now rejects any mill toolpath with a rapid that ends below the R plane (job retract height) or below the cut surface inside the part, or that traverses below it; the IR verifier's rapid-height findings were computed but never enforced.
- `surface` rapids no longer traverse at the job clearance when that is below the top of the STL model; they now stay at or above the model top. Every release from v0.3.0 to v0.8.0 could rapid across the part when the clearance was below the model top (for example a multi-operation surface job with default heights); regenerate that output.
- `rough` ramp and helix entries no longer rapid down below the R plane to the previous level; they start on the safe plane and feed down along the entry. `waterline` rapids stay at or above the model top when the retract height is below it.

### Changed

- `examples/tilted.job.json` drills the side plane again, now that mill drill feeds to depth.

## 0.8.0 — 2026-10-24

Milestone M11 Part C, items 8–10: rotary kinematics as data, indexed 3+2 tilted work planes with Haas and LinuxCNC posts, and angled turning with a B head.

### Added

- Indexed 3+2 posts: `haas_umc` writes Haas G254/G255 dynamic work offsets, and `linuxcnc_5ax` writes machine coordinates from the kinematics inverse.
- Indexed 3+2: a job can name a kinematics file, a solution policy and a tilted work plane. Profile, pocket, drill, engrave, face and chamfer are planned in that plane and mapped into the part frame, and the IR program stores the five-axis setup.
- Angled turning and boring with a B head: a lathe job can set `head.b_axis` and `b_deg` on face, rough, finish, groove and part, and a lathe post can index B.
- Rotary kinematics as data: joint definitions, validation, forward kinematics from joint angles to a tool pose, inverse kinematics, and solution choice.

## 0.7.1 — 2026-10-24

Milestone M11 Part B: sub-spindle, part transfer and two-channel lathe programs, plus the LinuxCNC mill-turn output and `live_mill`.

### Added

- LinuxCNC mill-turn: `linuxcnc_lathe` runs the live tool as spindle 1 (`M3 $1`), and `lathe.c_feed` can be `inverse_time` (`G93`) for C moves. (#66)
- `live_mill`: front-face and OD-wrap milling from a drawing, through face or cylinder interpolation, or on the Y axis. (#68)
- Sub-spindle setups: a lathe post can select and deselect a second spindle (Haas G55/G14, then G15/G54), and a lathe job can name a sub block and bind operations to main or sub.
- Part transfer and eject on a lathe. Chuck clamp, spindle sync, a run of either spindle, and a move of the sub-spindle housing. Haas writes G199/G198, M10/M11, M110/M111, M143/M144/M145 and B-axis moves. A job `transfer` hands the part across, with an optional part-off, and `eject` opens the sub chuck.
- Two-channel lathe programs: a post can split one file into channel sections with sync waits, a job can put an operation on channel 0 or 1 and insert a wait, and posting a multichannel program prints a per-segment balance on stderr. `generic_lathe_2ch` is a template.
- Viewer: a two-lane spindle timeline under the playback slider for lathe programs with a sub spindle (chuck, rotation and sync per spindle, a cursor and a one-line state label), and a `sub` tick at the sub housing Z on the section view.
