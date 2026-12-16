# Planar FFF (FDM) slicing: `campanion fff`

**NOT yet printed.** The FFF output has been checked by the deposited-strand verify rules, by
reading the written G-code back and comparing it with the program, by golden files and tests,
and against PrusaSlicer output on one part (see [fff-benchmark.md](fff-benchmark.md)). Nothing
has been printed on a real printer. Read the G-code before the first print, watch the first
layer, and keep a hand near the power switch. CAMpanion is primarily command-line driven; the GUI
FDM workspace is a work-in-progress front end to the same code.

```sh
campanion fff examples/fff/example.fff.json -o part.gcode [--ir part.ir.json]
campanion run examples/fff/example.fff.json -o part.gcode     # same: run detects the format
```

Without `-o` the G-code goes to standard output and the report to standard error. Every value in
`examples/fff/` is an **example value for tests only**, not a recommendation for any printer or
filament.

Nothing has a default. A missing value is listed with every other missing value and the job is
refused. When the checks fail, no G-code is written.

## Job file (`campanion-fff/1`)

| Key | Meaning |
| --- | --- |
| `format` | `"campanion-fff/1"` |
| `name`, `note` | optional text; `name` goes into the program |
| `model` | STL, or STEP (`.step`/`.stp`) converted through SolidCraft's `solidcraft-cli` (`file.export_stl`, quality `fine`) |
| `machine` | a machine profile reference, as in `campanion-job/1` (`"name"`, or `{ "path": …, "head": … }`); the head needs an `fff` block |
| `filament` | path to a `campanion-filament/1` file |
| `post` | optional extruder post id or `.json` file; otherwise the head's or machine's post |
| `placement` | `{ "bed_center": true }` or `{ "x": mm, "y": mm }`: where the centre of the model's XY bounds goes. The model's lowest point sits on the bed. |
| `process` | the values below |

`process` keys (millimetres and mm/s):

- `extrusion_types`: optional. When it is absent the keys below keep their existing meaning and
  nothing is copied onto a per-type card. When it is present, each extrusion type has the same
  card and no card inherits from another. See [Per-type extrusion settings](#per-type-extrusion-settings).
- `layer_height`, `first_layer_height`
- `line_width`: `external_perimeter`, `perimeter`, `infill`, `solid`, `top`, `first_layer` (the
  first layer, skirt and brim use `first_layer`)
- `perimeters`, `top_layers`, `bottom_layers`: whole numbers
- `infill`: `density_percent` (0 for none, 100 for solid), `angle_deg`, and `pattern`:
  - `lines`: parallel lines at `angle_deg`, odd layers add 90°
  - `grid`: lines at `angle_deg` and `angle_deg + 90°` on every layer, each set at twice the line
    spacing, so the material per layer is the same as `lines`
  - `gyroid`: the cross-section of the gyroid surface `sin x·cos y + sin y·cos z + sin z·cos x = 0`
    at each layer's height, scaled so the curve length per area matches `lines` at the same
    density (the unit gyroid's length per area is measured numerically, not taken from a table).
    `angle_deg` does not turn it. Curves are clipped to the infill area inset by half a line width.
  - `anchor_length`: optional, millimetres (more than 0). Each sparse line end (lines, grid or
    gyroid) carries on along the infill area's edge, inset by half an infill width, for at most this
    far. It goes the way with more free edge, and stops half a bead spacing short of the midpoint
    to the next line end on that edge, so neighbouring anchors stay a bead spacing apart. Anchors
    stay where the area is sparse (they never run under skin), and an end whose short link to the
    edge would leave the area is left free. Omit it for free line ends.
- `speeds`: `perimeter`, `external_perimeter`, `infill`, `solid`, `top`, `first_layer`, `travel`, `z`
- `retract_min_travel`: travel longer than this is retracted; equal or shorter is not
- `seam`: where each closed loop starts
  - `aligned`: sharpest concave corner, else nearest the previous layer's seam
  - `rear`: largest Y
  - `nearest`: the loop vertex nearest the nozzle (shortest travel)
  - `random`: a vertex picked from your `seam_seed` (a whole number, required); the same job and
    seed always give the same G-code
  - `hint`: the loop vertex nearest your `seam_point` (`[x, y]` in bed millimetres, required)
- `top_fill`: `zigzag` (lines joined into zigzags like the other skins) or `monotonic` (every line
  of one row is laid before the next row, so each line goes down against lines on one side only;
  direction alternates, with short connectors only where they stay inside)
- `skirt`: optional `{ "loops", "distance" }` (distance from the part)
- `brim`: optional `{ "loops" }`
- `zhop`: optional lift on retracted travel
- `approach_height`: optional absolute Z, millimetres, for the first XY travel. When
  omitted, first-layer height plus `zhop` is used. Required when `zhop` is not set.
  Must be at least the first-layer height; it is never invented.
- `end_lift`: optional relative Z lift, millimetres, after the last extrusion. When
  omitted, `zhop` is used. The nozzle is lifted to at least `approach_height`, and never
  lowered. Required (or `zhop` or a higher `approach_height`) so the program itself lifts
  before the end G-code.
- `wipe`: optional `{ "distance" }`, millimetres (more than 0). On a retracted travel right after
  printing, the nozzle moves back over the path it just printed (a loop carries on round itself,
  an open path goes back the way it came) for up to `distance` while the whole retraction is
  pulled. The wipe feed is the travel speed, or slower so the filament is pulled no faster than
  the filament's retract speed. Omit it to retract in place.
- `bridge`: optional `{ "internal", "flow_percent", "speed", "fan_percent" }`, every key required
  when the block is given. Without it, skin over nothing is printed as bottom skin and reported.
  - Skin with nothing under it is printed as bridge lines. Of 180 directions 1° apart, the one
    with the least run over nothing that lacks support at both ends wins (within 1 % of the run
    over nothing); among those, the one whose longest run is shortest. So lines go from support to
    support, the short way across. The layer below counts as support only one solid bead spacing
    in from its edge, so each line runs that far onto the support at both ends.
  - `internal` (`true`/`false`): also print the first solid layer over sparse infill as an
    internal bridge (at the layer's angle).
  - `flow_percent`: bridge extrusion as a percentage of the solid bead. `speed`: mm/s; bridges are
    not slowed for layer cooling. `fan_percent`: part fan while bridging; it is switched after the
    travel to a bridge and set back before the next non-bridge path.

- `gap_fill`: optional `{ "min_width", "speed" }`, both required when given. Inside each wall,
  the area the next wall (or, inside the last wall, solid fill) cannot reach is a gap: the area
  minus its opening by half the next bead spacing. Gaps get one bead down their middle with a
  width that follows the gap: the bead is as wide as the gap's bead spacing needs
  (`gap + h·(1 − π/4)`), at most the solid width. Gaps narrower than `min_width` stay empty. The
  middle is found on scan rows at 0° and 90° half a solid bead spacing apart; at each place the
  row more across the gap is used, and the width is `a·b/√(a² + b²)` from the two cross-sections
  `a` and `b` (exact for a straight gap). Near the end of a gap the bead stays inside it but can
  sit off its middle.
- `support`: optional; every key required when given:
  - `overhang_angle_deg` (between 0 and 90, from vertical): part of a layer needs support where it
    reaches further than `layer height · tan(angle)` beyond the layer below
  - `pattern`: `lines` (at `angle_deg`) or `grid` (also at 90° to it, each at `spacing`)
  - `spacing`, `angle_deg`, `line_width` (layer 0 uses the first-layer width)
  - `z_gap`: gap above and below the part, millimetres, a whole number of layers (0 allowed)
  - `xy_gap`: line centres stay this plus half a support width from the part
  - `interface_layers` (0 for none) and `interface_spacing`: dense layers right under the part,
    at 90° to the support lines
  - `speed`, `interface_speed`

  Support is worked out from the top down: what needs support is carried down until it meets the
  part (grown by the XY gap), where it stops; it rests on the part below with the same Z gap. Each
  layer's support is printed before the part. Lines on one layer are joined into zigzags whose
  links cross neither the part grown by the XY gap nor the part inside the Z gaps; the rest are
  separate lines. Skin printed over support is still treated as over nothing (bridge or bottom
  skin), as without supports.
- `overhang_speeds`: optional list of `{ "overlap_percent", "speed" }`, overlap in increasing
  order. Each wall segment records how much of its bead rests on the layer below (from the signed
  distance to the layer below's outline: `clamp(d + w/2, 0, w) / w`), split into pieces no longer
  than one bead width where it is not fully supported. A segment prints at no more than the speed
  of the first row whose `overlap_percent` is at or above its own. There is no built-in table.
- `wave`: optional wave overhangs; every key required when given (no defaults; a missing key is
  refused, all missing keys listed at once):
  - `supported_width` (mm, 0 or more): how far past the layer below a bead may reach and still
    count as supported
  - `line_spacing` (mm, more than 0, at most `line_width`): centre-line distance between fronts
  - `line_width` (mm): wave bead width
  - `outer_perimeters` (whole number, capped at `perimeters`): walls kept round the overhang;
    walls further in give way to the waves
  - `perimeter_overlap` (mm, 0 or more, less than half of `line_width`): fronts stay
    `line_width/2 − perimeter_overlap` inside the kept walls' material
  - `min_area` (mm²): overhang pieces smaller than this are left to the normal paths
  - `min_new_area` (mm²): propagation stops when a front adds less than this
  - `max_fronts` (1 to 100000): most fronts per overhang
  - `flow_mm3_per_mm` (mm³ of plastic per mm of front, independent of layer height; times the
    filament's `flow_multiplier`), `speed`, `travel_speed` (between fronts), `fan_percent`,
    `nozzle_temp` (°C)
  - `park_retract` (mm of filament; required): retracted at the filament's retract speed before
    the nozzle lifts for a wave temperature wait, held through the `M109 R` wait, and recovered
    only after lowering, just before printing resumes
  - `park_lift` (mm, optional, more than 0 when set): how far above the layer to lift while
    waiting. When unset, `zhop` is used; if that is also unset and `approach_height` is above
    the layer, the nozzle parks at the approach height. The job is refused when none of those
    would raise the nozzle.

    The nozzle parks — retract by `park_retract`, then lift — and waits with `M109 R` until the
    temperature is reached, including cooling, at the start of each run of fronts, and parks
    and waits the same way to restore the normal temperature after. `M109 R` is used because
    Marlin waits for cooling only with the R form
    (<https://marlinfw.org/docs/gcode/M109.html>); Prusa-Firmware treats S and R the same and
    always waits for both cool-down and heat-up
    (<https://prusa3d.github.io/Prusa-Firmware-Doc/Prusa-Firmware/group__GCodes.html>).

  How it works (clean room, from the published method; see [fdm-plan.md](fdm-plan.md)): on every
  layer above the first, each island's overhang is the area inside the kept walls minus the layer
  below grown by `supported_width`. Fronts start at the supported edge: the first lies half a
  spacing past it, and each next one is the previous covered area grown by `line_spacing` and
  clipped to the overhang (the union of circles of that radius on it, so fronts bend round
  corners and part round holes and join behind them). Fronts print strictly in order, each piece
  starting at its best-supported point (the point nearest the front before, or the layer below
  for the first front); a piece whose best point is in its middle is printed as two halves
  outward from that point. A piece with no point within one wave width of the front before is
  dropped (and reported). Skin, infill, gap fill and the walls further in than the kept ones keep
  out of the area the waves cover; the island prints as clipped inner walls, skin and infill,
  then the fronts, then the kept walls (innermost first), which lie against the wave's outer edge.
  An overhang piece with no supported edge gets no waves and is reported as needing support;
  with `support` on, supports print under it as before (and not under the waves or the walls
  laid against them). Each run of fronts is wrapped in `; WAVE_OVERHANG_START` /
  `; WAVE_OVERHANG_END` comments, and each piece follows a `; WAVE_FRONT region=R index=K`
  comment. The report gives the wave regions, fronts and covered area.

## Per-type extrusion settings

`process.extrusion_types` is optional. A job that omits it is a legacy job: the shared
`layer_height`, `line_width`, `speeds`, the filament fan schedule, the filament retraction and
the filament `flow_multiplier` are used exactly as written. No per-type value is invented.

The types are `outer_wall`, `inner_wall`, `infill`, `top`, `bottom`, `bridge`, `overhang`,
`support`, `support_interface`, `first_layer`, `gap_fill`, `internal_solid_infill` and
`skirt_brim`. Each card has the same fields, all optional in the file and all blank until set:

| Field | Meaning |
| --- | --- |
| `layer_height_mm` | bead height, millimetres |
| `flow_percent` | extrusion multiplier, percent of the nominal bead (100 is nominal). The filament `flow_multiplier` still scales it |
| `speed_mm_s` | print speed |
| `line_width_mm` | bead width |
| `fan_percent` | part fan, 0 to 100 |
| `retraction.length_mm`, `retraction.speed_mm_s` | retraction used when a path of this type ends and the next travel is long enough |

A blank field is refused when that type prints. The message names the type and the field. A blank
is never stored as 0 or any other number.

`top_thickness_mm` and `bottom_thickness_mm` are required when the block is present (0 is allowed
and prints no skin of that kind). The layer count is `thickness / that type's layer_height_mm`
and must be a whole number within 0.0001 mm. `infill_wall_overlap_mm` is **millimetres** of extra
overlap of the infill area into the inner wall. It is required when a printing wall line width
differs from the infill line width, and optional when they match.

Layer heights must be an integer multiple of the finest layer height in the job, within 0.0001 mm,
and at most the head's `max_layer_height` when that is set. A height above the finest combines
layers. If `max_layer_height` is blank, combining is refused. Infill may be N times the finest
height: it is then printed every N fine layers at N times the height, and the E value uses that
taller bead. Skirt and brim are one pass on layer 0, so a taller skirt bead is emitted at the
skirt card's height. Combining any other type except the first layer (which is already one layer
of its own height) is refused before G-code (`not supported yet`), so a taller wall, skin or
support is not written as a fine bead.

Bridge and overhang expose `layer_height_mm` because every card has the same fields. The value
must equal the host layer height, the finest height of the other types. A different height is
refused. They are printed on that host layer. Their flow, speed, fan and line width are independent.

`first_layer` is the part's own extrusions on layer 0 (walls, skins, infill, support). Skirt and
brim use `skirt_brim`, including their E, F and fan. From layer 1 up, each path uses its own
card: `internal_solid_infill` for solid infill that is not a top or bottom skin, `gap_fill` for
gap fill, `support` for support lines and `support_interface` for the dense interface. A type
that prints and has no card is refused by name. Nothing is filled from another card or from a
legacy speed. `copy_from` is how one card reuses another.

Wave fronts are not one of these cards. The `wave` block is a separate feature: each front has a
volume of plastic per millimetre of path (independent of layer height), its own nozzle
temperature with a park-and-wait, and a travel speed between fronts. Those values are not fields
of the shared card, so wave G-code keeps coming from the `wave` block.

An overhang card, when the object is present, applies to wall segments that are not fully
supported: that segment's E uses the overhang width, height and flow, and its F and fan use the
overhang card. The centre line stays the wall centre line. Retraction is taken when the path
ends. A wall that contains overhang segments is still one wall path, so that retraction uses the
wall card, not the overhang card. The overhang speed table and the overhang card cannot both be set.

`copy_from` names another type in the same block and copies every field; keys on the same card
replace the copied value. `copy_from_preset` is a path, relative to the job file, of a
`campanion-fff-type/1` file you saved. Omitted keys in that file stay blank. CAMpanion ships no
preset file and no process number. A copy cycle is refused.

`migrate_from_legacy: true` copies each legacy value the job and filament files actually contain
onto the card that used it. `line_width.solid` and `speeds.solid` go to both `bottom` and
`internal_solid_infill`, because the legacy file had one width and one speed for both.
`support.interface_speed` goes to `support_interface`, and the support line width goes there too
because the file applied that width to the interface. Skirt and brim receive the first-layer
width, speed, height and fan, which is what those jobs printed them with, and only when the job
has a skirt or a brim. Gap fill receives its own `speed` and the shared layer height; its width
stays blank, because the legacy bead width follows the gap and the solid width belongs to
another feature. Bridge flow, speed and fan are copied when the bridge block is present. No card
receives a `flow_percent` invented from the filament multiplier, and an overhang speed table is
not collapsed into one speed. Fields with no source stay blank, and a printing type with a blank
is refused. The filament `from_layer` schedule is not a per-type value and is not copied.

With the block set, G-code uses, per type: E from that type's width, height and `flow_percent`
(times the filament `flow_multiplier`); F from `speed_mm_s`; M106/M107 when `fan_percent`
changes; retraction length and speed from the type just printed. The filament fan schedule and
the filament retraction are not used for those moves.

This has not been printed. Read the G-code before the first print.

## Filament file (`campanion-filament/1`)

| Key | Meaning |
| --- | --- |
| `name`, `note` | text |
| `diameter` | mm; must equal the head's `filament_diameter` |
| `temp_unit` | `C` or `F` (°F is converted to °C exactly) |
| `nozzle_temp`, `nozzle_temp_first_layer`, `bed_temp`, `bed_temp_first_layer` | temperatures in `temp_unit`; 0 is allowed for an unheated bed |
| `flow_multiplier` | scales filament per mm |
| `retract` | `{ "length", "speed" }`; a length of 0 turns retraction off |
| `fan` | `{ "first_layer_percent", "from_layer", "normal_percent" }`; layers with index below `from_layer` (counted from 0) use the first-layer level |
| `cooling` | optional `{ "min_layer_time", "min_speed" }`: extruding moves slow down so a layer takes at least `min_layer_time` seconds, never below `min_speed` |
| `density` | optional g/cm³, for the mass in the report |

## Machine profile: the head's `fff` block

See [machine-profile.md](machine-profile.md#fff-block-fff). An FFF job needs `work_area` X and Y
limits and `z_max`.

## What the program does

1. Heater set (no wait) for bed and nozzle at the first-layer values, then the waits, then the
   user's `start_gcode` (placeholders filled), then the mode words and `G92 E0`.
2. Per layer: a `;LAYER n Z z` comment, `G92 E0` in absolute E mode, normal temperatures on
   layer index 1, the fan level when it changes, then skirt/brim, perimeters (inner to outer),
   then solid/top/bottom and sparse infill per island. Support is printed first on each layer.
3. First approach: because the start G-code leaves the nozzle at an unknown Z, the program
   raises Z to `approach_height` (or first-layer height plus `zhop`), travels in XY at that
   height, then lowers Z to the first layer. Later travel: retract (or wipe) when the routed
   travel is longer than `retract_min_travel`, optional z-hop, rapid, lower, recover.
   Travel inside one island is routed so it never crosses that island's external perimeter: the
   route stays inside the external perimeter's centre line, passing its inside corners half an
   external width in. Travel between islands goes round any island in the way that holds neither
   end: each island is an obstacle shaped as the convex hull of its external perimeter's centre
   line grown by one external width (to the bead's outer edge and as far again), and the travel
   takes the shortest path round those obstacles' corners. When there is no such path it stays
   straight. Supports are not obstacles.
4. End: retract, a Z lift from the user's `end_lift` / `zhop` / `approach_height`, fan off,
   nozzle and bed heaters off (`M104 S0`, `M140 S0`), then the user's `end_gcode`.

The bead is a rectangle with semicircular sides: `A = (w − h)·h + π·h²/4`; filament per mm of path
is `A · flow_multiplier / (π·d²/4)`. A width below the layer height is refused.

Checks before writing (`verify_fff`): extrusion matches path length × filament per mm (bridges
scaled by `flow_percent`; gap fill anywhere between the narrowest gap's bead and the solid bead;
wave fronts at `flow_mm3_per_mm`); with waves, every front point stays at least
`supported_width` from the layer below's extrusions (inside the overhang), each front keeps at
least the spacing from the one before (and at most the spacing, away from its ends), each front
starts next to earlier material (the front before, or the layer below for the first front), and
fronts print in order with a front comment before each; travel over the threshold is retracted and shorter travel is not; a
retraction while moving is refused unless a wipe distance is set, and then it must stay at one
height and within that distance; E never goes below the retracted state and
every retraction is recovered; the volumetric rate stays under `max_volumetric_speed` when given;
every move stays inside the bed and `z_max`; temperatures are waited on before the first
extrusion. The written G-code is then read back and compared with the program.

Warnings: a line width narrower than the nozzle, a layer height over the nozzle, a start G-code
without `G28`, an open mesh, areas too thin for one bead, and layers whose fill would hang over air.

## Posts

- `marlin_fff`: Marlin words (`G0`/`G1 X Y Z E F`, `M82`/`M83`, `G92 E0`, `M104`/`M109`,
  `M140`/`M190`, `M106`/`M107`). References: the public Marlin G-code pages.
- `prusa_fff`: the same, plus `M73` progress at each layer and, when the head names them,
  `M862.3 P"model"` and `M862.1 P<nozzle>`.

Start and end G-code placeholders: `{nozzle_temp}`, `{nozzle_temp_first_layer}`, `{bed_temp}`,
`{bed_temp_first_layer}`, `{nozzle_diameter}`, `{filament_diameter}`, `{layer_height}`,
`{first_layer_height}`, `{max_layer_z}`. `{{` and `}}` write literal braces. An unknown name is
refused.

`examples/fff/example_wave.fff.json` slices `examples/fff/wave_ledge.stl`, a test part for a
physical wave check: a post (x 0..20, y 6..30, z 0..5 mm) under a 2 mm slab (x 0..32, y 0..30)
whose overhang runs along a straight edge, wraps the post's corner, has a notch (two inside
corners) and a 5 mm hole (example values for tests only).

`examples/fff/example_gyroid.fff.json` is the same example job with gyroid infill, monotonic
tops and the nearest seam. `examples/fff/example_support.fff.json` slices a post under an
overhanging slab and a thin fin, with supports and interface, gap fill, infill anchors and an
overhang speed table (example values for tests only).

Placeholder calibration models are in [`examples/cal/`](../examples/cal/README.md). None has been
printed or measured on a real machine. The sizes in that README are CAD nominals, checked on the
STEP and STL. A physical print is still required before any of them is treated as proven. They
are not tested, recommended, or calibrated, and they do not add printer, filament, or process
values. `examples/cal/wave_ledge.stl` is the SolidCraft rebuild to print for the physical wave
check: one fused solid, with a true Ø5 hole. It is a different mesh from
`examples/fff/wave_ledge.stl`. `example_wave.fff.json` still slices the older file in
`examples/fff/`, so that example and its golden G-code stay as they are. `cal_wave_angles` has
0°, 30°, 45°, and 60° undersides. Angled-wave generation is not in CAMpanion, so those sloped
bays slice as ordinary walls.

## Sending to a printer

`campanion send FILE.gcode --link NAME` uploads to PrusaLink (upload only unless `--start`). See
[prusalink.md](prusalink.md).

## Not yet

Tree or organic supports, support blockers and enforcers, bridged perimeters (walls over a gap
print as ordinary walls), variable-width walls, ironing, arcs, multi-material, 3MF, thumbnails. Wave overhangs: no neck
splitting, no floor layers over a wave region, no corner tightening (F3b), no arc mode, no wave
on the first layer, no per-front dwell or end-of-line retract, and no angled-wave generation
(`examples/cal/cal_wave_angles` sloped bays slice as ordinary walls). See [fdm-plan.md](fdm-plan.md).

## Safety notes

- The first approach raises Z to your `approach_height` (or first-layer height plus `zhop`)
  before travelling in XY, then lowers Z separately. It never moves X, Y and Z together, and
  it never invents a height. Choose an `approach_height` that clears clips and purge lines.
  The example uses 5 mm, matching its start G-code lift; that is an example value for tests only.
- Heaters are switched on before the start G-code runs. If your start G-code heats and homes in a
  different order, edit it accordingly.
- The program lifts Z after the last extrusion from your `end_lift`, `zhop`, or `approach_height`.
  Put any extra lift and the motor-off lines in your `end_gcode`.
- Travel inside an island does not cross its external perimeter, and travel between islands goes
  round islands in the way. It can still cross supports, and when no way round is found it is
  straight; it is retracted and lifted by `zhop` like any travel over `retract_min_travel`.
- Supports have not been printed. Check the Z gap and XY gap in the preview before printing:
  support that is too close welds to the part; too far and the overhang sags. Support line ends
  reach the overhang's outline, so their beads stick out half a support width beyond it. Support
  that meets the part stops for good, even where the part narrows again lower down.
- The overhang slowdown is not counted in the layer time used for minimum layer time, so slowed
  layers take longer than the estimate.
- Wipe moves retract while moving. Check that your printer's firmware accepts `G1 X Y E-`
  moves (Marlin and Prusa firmware do); the read-back check compares them with the program.
- The time estimate uses programmed feeds only, with no acceleration, so the real print is longer.
- Wave overhangs have not been printed. Fronts print slowly by design (the published method used
  about 2 mm/s), so a wave layer can take many minutes; waiting for the (usually lower) wave
  temperature, and for the restore after, holds the nozzle at park height with the wave
  `park_retract` held, for as long as the firmware needs to reach the target. The kept walls are laid after the
  fronts, against the wave's outer edge, and are themselves over air there. A front piece that
  would not touch the one before is left out, which can leave a gap; an overhang without a
  supported edge gets no waves (it is reported). Strict front order means the nozzle travels
  between pieces of one front on either side of a hole before moving on, so such layers have
  many retracted travels.
