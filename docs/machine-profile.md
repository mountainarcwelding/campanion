# User machine profiles

A machine profile is a `campanion-machine/3` JSON file that describes a machine the user owns.
`campanion-machine/1` and `campanion-machine/2` files are still loaded and are migrated in
memory (and rewritten as v3 when saved). A v2 file loads as the same machine: v3 only adds
optional keys (typed cribs, T numbers, a reference head and shared axes), so posted G-code from
a v2 profile is unchanged.

Every numeric value is entered by the user. CAMpanion does not ship machine limits, posts, or
material feeds, kerfs, or power values.

CAMpanion is primarily command-line driven. The GUI Machines manager is the editor for these
files; `campanion run` honours a job that names a profile.

## Location

Profiles are stored in the user config directory, one file per machine:

- `CAMPANION_CONFIG_DIR/machines/<id>.json` when that environment variable is set
- otherwise `$XDG_CONFIG_HOME/campanion/machines/<id>.json`
- otherwise `$HOME/.config/campanion/machines/<id>.json`

`<id>` is the file stem. It must start with a letter or digit and may contain letters, digits,
`.`, `_`, or `-`. Import and export copy these files.

This format is not the lathe job `machine.model` block (`haas_st15y` and similar). That block
stays a cited Haas lathe check and is not a user profile.

## File format

`type` is `gantry` or `resin`.

A gantry has a user-entered bed size and one or more heads. Heads may be mixed: `laser`,
`plasma`, `spindle`, `extruder`, or another kind (the field is extensible). Each head has a
process, an optional post, a material/tool library, and, when entered, per-head XYZ offsets
and a safe-Z. None of those numbers are defaulted.

A resin machine has no heads. `screen` and `bed` are optional and only stored when the user
enters them. `bed.z` is the vat/build height when entered.

```json
{
  "format": "campanion-machine/3",
  "name": "Shop laser",
  "units": "mm",
  "type": "gantry",
  "bed": { "x": 600, "y": 400 },
  "work_area": { "x_min": 0, "x_max": 600, "y_min": 0, "y_max": 400, "z_min": 0, "z_max": 80 },
  "controller": "grbl",
  "post": "grbl_laser",
  "heads": [
    {
      "id": "laser",
      "name": "CO2",
      "kind": "laser",
      "process": "laser",
      "post": "grbl_laser",
      "offset": { "x": 0, "y": 0, "z": 0 },
      "safe_z": 15,
      "max_power": { "unit": "w", "value": 40 },
      "materials": [
        {
          "name": "3 mm acrylic",
          "kerf": 0.15,
          "cut_feed": 300,
          "power": { "unit": "percent", "value": 80 },
          "passes": 1,
          "depth": 3
        }
      ]
    }
  ]
}
```

A resin example:

```json
{
  "format": "campanion-machine/3",
  "name": "Mars Pro",
  "units": "mm",
  "type": "resin",
  "bed": { "x": 130, "y": 80, "z": 160 },
  "screen": { "x": 130, "y": 80 }
}
```

`format`, `name`, `units`, and `type` are required. `units` is `mm` or `inch`; lengths in the
file are in those units and are stored internally as millimetres. `work_area`, `controller`,
`post`, `bed`, `screen`, `kinematics`, and `rx_buffer` may be omitted. An omitted work area means no travel check is run
from that block. A work area must include at least one of `x_min`, `x_max`, `y_min`, `y_max`,
`z_min`, `z_max`. Only the limits that are present are checked. A value equal to a limit
passes; a value outside it is a code-generation error.

`kinematics` is an optional path to a user-supplied kinematics file, stored as written. The
profile parser does not load or validate that file. The field is omitted when unset and is
never invented. Job files may still name their own `kinematics` path as before.

`rx_buffer` is an optional positive integer: the serial receive buffer size in characters, used
by character-counting streaming on the Run tab and by `campanion stream`. It is omitted when
unset and is never invented. If it is unset, character-counting is refused and send-response
safe mode can be used instead. Grbl's public interface document describes a 128-character
buffer, but that value is not assumed.

A gantry needs at least one head. A resin machine must not have a `heads` array (or must leave
it empty) and must not be used as the selected head on a cutting job.

Each gantry head has a unique `id` and a `process` of `milling`, `routing`, `turning`, `laser`,
`plasma`, `waterjet`, `oxyfuel`, `wire_edm`, `sla`, or `fdm`. `kind` defaults to a value
derived from `process` when omitted (`laser`, `plasma`, `spindle` for milling/routing,
`extruder` for FDM, otherwise the process id). `name`, `post`, `offset`, `safe_z`,
`max_power`, `materials`, `changer`, and `tool_change` may be omitted. A head post, when set, overrides the
machine-level post. `offset` is all three of `x`, `y`, and `z` together; there is no implied
zero for a missing axis. `safe_z` and `max_power` are stored only when entered.

`changer` is a head's tool crib: `{ "crib"?, "tools": [ { "id", "name"?, "offset"?,
"sequence"?, "t"?, "cutter"? | "nozzle"? }, ... ] }`. See [Heads and typed cribs](#heads-and-typed-cribs-v3).
Each child tool needs an `id` that is unique on the machine. `offset` is all three of `x`, `y`,
and `z` together when present. `sequence` is an optional change-sequence id from the user's
machine definition; CAMpanion does not invent change codes. A changer with no `crib` (every v2
changer) is a legacy untyped changer: it loads and round-trips, but no job can link to its
tools until its crib type is set. An empty untyped tool list is refused. Tool changes from a
crib are not posted yet; the job's own tool numbers are still what the post writes.

### Tool change (`tool_change`)

`tool_change` sets how a mill or router head changes tools on a post with a safe tool-change
sequence (`linuxcnc`, `linuxcnc_router`, `mach3`, `mach4`). Every number in it is entered by
you; nothing is defaulted, and a missing probe value is refused.

```json
"tool_change": {
  "length": "probe",
  "retract_z": -2,
  "spin_up_dwell": 1.5,
  "probe": { "x": -10, "y": -20, "setter_z": -150, "clearance": 10, "overtravel": 15, "feed": 100 }
}
```

- `length` (required) is `controller` or `probe`.
  - `controller`: the controller's M6 macro (or the operator) measures the tool and stores its
    length in the tool table. CAMpanion writes `G43 H{tool}` after the change to apply it.
  - `probe`: CAMpanion writes a tool-setter probe cycle after the change, stores the measured
    length in the tool table, then writes `G43 H{tool}`. This needs `probe` and an
    `approx_length` on every job tool (see the job file docs). Only the LinuxCNC posts have a
    probe cycle; on a post without one, `probe` is refused, so use `controller` there.
- `retract_z` (optional) is the machine-coordinate Z for the retract before the change, written
  as `G53 G0 Z{retract_z}`. **Convention:** when omitted, CAMpanion writes `G53 G0 Z0`, the top
  of Z travel on a machine whose Z home is at the top (machine Z0 at the top and negative Z
  downward, as on most LinuxCNC and Mach mills and routers). If your machine homes Z
  elsewhere, or Z0 is not a safe height, set `retract_z`. It is a length in profile units.
- `spin_up_dwell` (optional) is seconds to wait after the spindle restarts following a change.
  Omitted, no dwell is written.
- `probe` (required with `length` `probe`, refused with `controller`): `x`, `y` are the setter
  position in machine coordinates. `setter_z` is the machine Z of a tool whose gauge line
  (zero length) touches the setter. `clearance` is how far above the expected trip point the
  probe move starts. `overtravel` is how far past the expected trip point the probe may go
  before the move fails. `feed` is the probe feed. All six are required; lengths and feed are
  in profile units (feed per minute). `clearance`, `overtravel` and `feed` must be greater
  than zero.

The LinuxCNC probe cycle, for each change:

```
G53 G0 Z{retract_z}            (retract)
T{tool} M6
G49                             (cancel length offset)
G53 G0 X{x} Y{y}
G53 G0 Z{setter_z + approx_length + clearance}
G38.2 Z[#5422-{clearance + overtravel}] F{feed}
G10 L1 P{tool} Z[#5063+#5023-#5422-[{setter_z}]]
G53 G0 Z{retract_z}
G43 H{tool}
```

`G38.2` alarms if the probe does not trip within the travel. `#5063` is the probed Z,
`#5023` and `#5422` are the current machine and work Z, so the stored length is the machine Z
at the trip point minus `setter_z`. References: LinuxCNC G-code (G38.2, G10 L1, G43, G53) and
parameters (#5061-#5069, #5021-#5029, #5420-#5428) documentation. The start height is refused
when it would be above the retract height.

After the change and `G43`, the first move is a rapid in X and Y at the retract height, then a
separate move down in Z. The spindle and coolant are turned off before the retract and back on
(with the same speed) after `G43`. Without a machine profile, a safe post uses `controller`
length and `G53 G0 Z0`.

This output has not been proven on a machine. Dry-run the first program with the spindle off
and a hand on feed hold.

A material entry must have a `name`. Optional fields are `kerf`, `diameter`, `wire`, `depth`,
`step_down`, `cut_feed`, `plunge_feed`, `power`, `passes`, `pierce_delay`, and `post_delay`.
Lengths use the profile units. Feeds and delays are not scaled. `passes` is a whole number in
1..=1000. `power` is an object `{ "unit": "percent"|"w", "value": ... }`, never a raw 0..=1
fraction. Percent is 0..=100. Watts need a user-entered `max_power` on the head before they
can be mapped to the planner's internal 0..=1 fraction. Omitted fields stay unset; they are
not filled with defaults.

Unknown keys are rejected.

## Heads and typed cribs (v3)

A gantry's heads are peers on one machine, for example a plasma torch and a laser, or a spindle
and an extruder. Each head has a `kind` (read from the profile; unknown kinds are kept as
written). Only two kinds take a crib, and each crib takes one kind of tool:

| Head kind | `changer.crib` | Tool block |
| --- | --- | --- |
| `spindle` | `spindle` | `cutter`: `diameter`?, `length`?, `h`? |
| `extruder` | `extruder` | `nozzle`: `nozzle_diameter`?, `hotend`?, `material`?, `temp`?, `standby`? |
| `plasma`, `laser`, every other kind | none | none |

`t` is the tool number for a crib tool and `h` its length-offset register. Both are whole
numbers of at least 1. A machine has one tool-number space and one offset table, so a `t` (or
`h`) may appear only once on the whole machine. Lengths use the profile units. A temperature is
`{ "unit": "C" | "F", "value": ... }`; it is never converted. Every number is entered by the
user; a crib tool may be saved part-filled, and a job refuses a tool that is missing what it
needs (rule J6).

```json
"changer": {
  "crib": "spindle",
  "tools": [ { "id": "em6", "name": "6 mm end mill", "t": 1, "cutter": { "diameter": 6, "length": 40, "h": 1 } } ]
}
```

`reference_head` (machine level) names the head the other heads' `offset`s are measured from.
That head has no `offset`. `shared_axes` (per head) flags the axes a head shares with another
head, for example `["x", "y"]` on both heads of a gantry that carries a torch and a laser. Each
flagged axis must be flagged on at least one other head. Neither is required on a single-head
machine.

A plasma and laser machine with the two heads as peers. It needs no crib, and no number is
assumed: the bed, offsets and power are left for you to enter.

```json
{
  "format": "campanion-machine/3",
  "name": "Plasma and laser",
  "units": "mm",
  "type": "gantry",
  "reference_head": "plasma",
  "heads": [
    { "id": "plasma", "kind": "plasma", "process": "plasma", "shared_axes": ["x", "y"] },
    { "id": "laser", "kind": "laser", "process": "laser", "shared_axes": ["x", "y"] }
  ]
}
```

### FFF block (`fff`)

An extruder head that prints with `campanion fff` has an `fff` block (allowed in v2 and v3
profiles). It is separate from the nozzle crib, which FFF slicing does not read. Every number is
yours; none is shipped. See [fff.md](fff.md). Not yet printed.

| Key | Meaning |
| --- | --- |
| `nozzle_diameter` | required, profile units; drives the width and layer-height warnings and `M862.1` |
| `filament_diameter` | required, profile units; a filament file of another diameter is refused |
| `e_mode` | required, `absolute` or `relative`, matching your firmware |
| `start_gcode`, `end_gcode` | required arrays, one G-code line per entry, written verbatim with `{placeholders}` filled; the start lines must home the printer and should leave the nozzle raised |
| `max_volumetric_speed` | optional, mm³/s (profile units cubed); checked, never used to pick speeds |
| `printer_model` | optional; `prusa_fff` writes `M862.3 P"model"` when it is set |
| `max_layer_height` | optional, profile units. Tallest layer height for per-type extrusion cards. Blank refuses any card whose layer height is above the finest in the job |

An FFF job also needs `work_area` `x_min`, `x_max`, `y_min`, `y_max` and `z_max`.

```json
"fff": {
  "nozzle_diameter": 0.4,
  "filament_diameter": 1.75,
  "e_mode": "absolute",
  "start_gcode": ["G28", "G1 Z5 F600"],
  "end_gcode": ["G91", "G1 Z5 F600", "G90", "M84"]
}
```

The numbers above are example values for illustration only.

### Head change (`head_change`)

On a machine with more than one head, each head may have a `head_change` block. A job that runs
on more than one head needs it on every head it uses (rules J12 and J13 in
[job-file.md](job-file.md#heads-and-crib-links)); a single-head job ignores it. Every line is
written to the G-code exactly as entered; CAMpanion does not write offset values of its own.

```json
{ "id": "laser", "kind": "laser", "process": "laser", "offset": {"x": 50, "y": 0, "z": 0},
  "shared_axes": ["x", "y"],
  "head_change": {
    "retract_z": -7.25,
    "park": ["M65 P0"],
    "activate": ["M64 P1"],
    "offset": ["G55"]
  } }
```

| Key | Meaning |
| --- | --- |
| `retract_z` | Machine Z (`G53`, profile units) to retract to when this head hands over. Omitted: machine Z0, the top of travel on a controller whose Z homes at the top. |
| `corridor` | Machine X Y points (`[{"x": .., "y": ..}]`, profile units) written in order at the retract height when the job changes to this head. Required when this head does not share X and Y with another head of the job. |
| `park` | Lines written when this head is put away. |
| `activate` | Lines written when this head takes over. |
| `offset` | Lines that apply this head's offset on your controller, for example the work offset it uses. Required. On the reference head, the lines that restore its own offset. |

The values above are an example of the format, not a recommendation for any machine. A line
must not be empty, longer than 200 characters, contain a control character, be `%`, or contain
the text `HEAD CHANGE`. See [head-change.md](head-change.md) for the sequence and what is
refused.

### Setup rules (checked on load)

A profile that breaks a rule is refused when it loads, and the GUI will not save it. Every
problem is listed, one per line, with the rule id at the end. `campanion machine FILE` prints
the heads and cribs and runs the same check.

| Rule | Refused when | Example message |
| --- | --- | --- |
| P1 | A head with no crib type (plasma, laser, …) has a `changer`, typed or untyped | Head `plasma` is a plasma head and can't have a tool crib. Remove the crib or change the head kind. |
| P2 | `changer.crib` doesn't match the head kind | Head `indx` is an extruder head. Its crib must be `extruder`, not `spindle`. |
| P3 | A tool block doesn't match the crib, or a block sits in an untyped changer | Head `spindle`, tool `n1`: a nozzle can't go in a spindle crib. |
| P4 | Two tools on one head share a `t` | Head `spindle`: T5 is used by both `em6` and `drill3`. |
| P5 | Two heads share a `t` | T5 is used on heads `spindle` and `indx`. This machine uses one tool-number space. |
| P6 | Two tools share an `h` (anywhere on the machine) | Head `spindle`: H5 is used by both `em6` and `drill3`. |
| P7 | A tool id repeats in a crib or on the machine | Head `spindle`: tool id `em6` appears twice. |
| P8 | A diameter, length or nozzle diameter is not a positive number | Head `spindle`, tool `em6`: diameter must be a positive number. |
| P9 | A temperature has no unit | Head `indx`, tool `n1`: temp needs a unit, C or F. |
| P10 | A typed crib has no tools | Head `spindle`: the crib is empty. Add a tool or remove the crib. |
| P11 | `reference_head` names no head | Reference head `torch` isn't on this machine. Pick one of: plasma, laser. |
| P12 | The reference head has an `offset` | Head `laser` is the reference head, so it can't have an offset. Other heads' offsets are measured from it. |
| P13 | A shared axis is not an axis, repeats, or no other head shares it | Head `laser` shares axis `z`, but no other head does. Mark it on every head that rides that axis, or remove it. |

The job-side rules (J1 to J13: each operation's head, crib links, cut-order blocks, head-change setup) are in
[job-file.md](job-file.md#heads-and-crib-links).

### Migrating `campanion-machine/2`

A v2 file loads with no crib types, no `t` numbers, no reference head and no shared axes. An
untyped changer on a spindle or extruder head is kept as a legacy changer. An untyped changer on
a plasma, laser or other crib-less head is refused (P1). Saving writes `campanion-machine/3`.
The v3-only keys are refused inside a v2 file.

### Migrating `campanion-machine/1`

On load, a v1 file becomes a gantry. If the work area names both X and Y extents, `bed` is
`x_max - x_min` by `y_max - y_min` (and `z` the same way when both Z ends are present). An
incomplete work area does not invent a bed. Head `kind` is inferred from `process`. A v1
material `power` in 0..=1 is stored as percent (`0.8` becomes `{ "unit": "percent", "value": 80 }`).
Offsets, `safe_z`, and `max_power` stay unset. Saving writes `campanion-machine/3`.

## Jobs

A `campanion-job/1` file may name a profile:

```json
"machine": { "profile": "shop-laser", "head": "laser" }
```

or an explicit file:

```json
"machine": { "path": "/path/to/shop-laser.json", "head": "laser" }
```

`profile` is the file stem in the machines directory. `head` may be omitted; the head every
pinned operation names is then used (see `operations[].head` in job-file.md), or the first head
when no operation names one. `profile` and `path` cannot both be set. `machine.model` is not valid here; it belongs
to a lathe job.

When a job names a profile that has a work area, `campanion run` (and the GUI generate/export
path) checks the planned toolpath against those limits and refuses an overtravel. A missing
profile is a refusal. The selected head's process and post can be used by the GUI to filter
properties and to suggest a post. Applying a material copies only the fields that entry
contains into the selected operation (and the tool size when `kerf`, `diameter`, or `wire` is
set).
