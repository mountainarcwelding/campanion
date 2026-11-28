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
   then solid/top/bottom and sparse infill per island.
3. First approach: because the start G-code leaves the nozzle at an unknown Z, the program
   raises Z to `approach_height` (or first-layer height plus `zhop`), travels in XY at that
   height, then lowers Z to the first layer. Later travel: retract (or wipe) when the routed
   travel is longer than `retract_min_travel`, optional z-hop, rapid, lower, recover.
   Travel inside one island is routed so it never crosses that island's external perimeter: the
   route stays inside the external perimeter's centre line, passing its inside corners half an
   external width in. Travel between islands is a straight line (retracted and lifted as usual).
4. End: retract, a Z lift from the user's `end_lift` / `zhop` / `approach_height`, fan off,
   nozzle and bed heaters off (`M104 S0`, `M140 S0`), then the user's `end_gcode`.

The bead is a rectangle with semicircular sides: `A = (w − h)·h + π·h²/4`; filament per mm of path
is `A · flow_multiplier / (π·d²/4)`. A width below the layer height is refused.

Checks before writing (`verify_fff`): extrusion matches path length × filament per mm (bridges
scaled by `flow_percent`); travel over the threshold is retracted and shorter travel is not; a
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

`examples/fff/example_gyroid.fff.json` is the same example job with gyroid infill, monotonic
tops and the nearest seam (example values for tests only).

## Sending to a printer

`campanion send FILE.gcode --link NAME` uploads to PrusaLink (upload only unless `--start`). See
[prusalink.md](prusalink.md).

## Not yet

Supports, overhang slowdown, gap fill, infill anchors (planned for 0.36), bridged perimeters
(walls over a gap print as ordinary walls), variable width, ironing, arcs, multi-material, 3MF, thumbnails,
and wave overhangs (F3). See [fdm-plan.md](fdm-plan.md).

## Safety notes

- The first approach raises Z to your `approach_height` (or first-layer height plus `zhop`)
  before travelling in XY, then lowers Z separately. It never moves X, Y and Z together, and
  it never invents a height. Choose an `approach_height` that clears clips and purge lines.
  The example uses 5 mm, matching its start G-code lift; that is an example value for tests only.
- Heaters are switched on before the start G-code runs. If your start G-code heats and homes in a
  different order, edit it accordingly.
- The program lifts Z after the last extrusion from your `end_lift`, `zhop`, or `approach_height`.
  Put any extra lift and the motor-off lines in your `end_gcode`.
- Travel inside an island no longer crosses its external perimeter. Travel between islands is
  still straight and can pass over other islands' perimeters; it is retracted and lifted by
  `zhop` like any travel over `retract_min_travel`.
- Wipe moves retract while moving. Check that your printer's firmware accepts `G1 X Y E-`
  moves (Marlin and Prusa firmware do); the read-back check compares them with the program.
- The time estimate uses programmed feeds only, with no acceleration, so the real print is longer.
