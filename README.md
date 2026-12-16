# CAMpanion

An open, machine-neutral CAM (toolpath) engine in Rust. CAMpanion is a standalone application.
It can import STEP parts through [SolidCraft](https://github.com/tangency-labs/solidcraft)'s
`solidcraft-cli`, but it is not part of SolidCraft.

CAMpanion is primarily command-line driven. The graphical workspace (`campanion-gui`) can start
a job, import and lay out parts, add operations, simulate posted G-code, and export a file the
CLI would also produce, but it is still in development and does not talk to a machine.

Status: early. Start with 2D path processing, then work up to multi-axis machines
(the toolpath format is designed for up to 13 axes from the start).

- Plan and milestones: [docs/plan.md](docs/plan.md)
- Rules for contributors and agents: [AGENTS.md](AGENTS.md)

CAMpanion (repo and crates: `campanion`). This project is not affiliated with SolidCraft or
Tangency Labs.

## Quick start

Build and run the sample job, which turns a DXF drawing into G-code
(`examples/sample_svg.job.json` does the same from an SVG, and `examples/step.job.json` from a
STEP part through SolidCraft's `solidcraft-cli`; `--up-axis` defaults to `z`. `auto` is opt-in
and trusts the exporter header and turns Y-up exports such as SolidWorks onto Z. SolidCraft
itself now asks which axis is up rather than guessing, so CAMpanion does not guess by default;
see docs/job-file.md):

```sh
cargo run -p campanion-cli -- run examples/sample.job.json -o out.ngc --ir out.json
```

- `examples/sample.job.json` describes the source drawing (`examples/sample.dxf`), tools,
  heights and operations (inside/outside profiles by layer).
- `examples/nest.job.json` packs two 20 mm squares from `examples/nest.dxf` onto a 50 by 30 mm sheet. `nest.shape` `contour` packs closed outlines on that same sheet. See [Sheet nesting](docs/job-file.md#sheet-nesting).
- `-o out.ngc` writes reference G-code; `--ir out.json` writes the machine-neutral toolpath.
  Pass `--post` to write a controller dialect instead of the test sink. See [Posts](#posts).
- The toolpath is verified before anything is written; errors stop the run.
- `examples/sample_delays.job.json` shows pierce height and pierce/post delays.
- `examples/indexed.job.json` finishes `examples/dome.stl` at two rotary indexes. See [Indexed 3+1](docs/job-file.md#indexed-31) in the job-file docs.
- `examples/wrap.job.json` wraps `examples/wrap.svg` onto a 40 mm cylinder about A. Drawing X is the distance along the axis and drawing Y is the arc length around the surface. See [Wrapping](docs/job-file.md#wrapping).
- `examples/rotary.job.json` finishes `examples/rotary.stl` with a 3 mm ball, zigzag. The mesh is a vase revolved about X. See [Rotary finishing](docs/job-file.md#rotary-finishing).
- `examples/shaft.lathe.json` faces, roughs and finishes the stepped shaft in `examples/shaft.dxf`. See [Lathe jobs](docs/job-file.md#lathe-jobs).
- `examples/millturn.lathe.json` indexes C for a front live drill and an OD live slot on that shaft (no Y, no interpolation).
- `examples/millturn_holder.lathe.json` is that job plus a chuck and live-tool assemblies. The shank, holder and head are checked against the revolved profile and the chuck.
- `examples/millturn_flat.lathe.json` mills one indexed flat on that shaft with the Y axis (Haas `G19`; no interpolation).
- `examples/subspindle.lathe.json` faces and finishes a short bar on the main spindle, hands it to the sub, then faces and finishes the same half-profile on the sub (Haas `G55` `G14`, then `G15` `G54`).
- `examples/millturn_face.lathe.json` mills a front-face pocket from a drawing (Haas `G112`); `live_mill` also wraps an OD profile with cylinder interpolation (`G107`).
- `examples/transfer.lathe.json` faces and finishes that bar, transfers it with a phased sync and a part-off, faces the sub, then ejects.

```sh
cargo run -p campanion-cli -- lathe examples/shaft.lathe.json -o out.ngc --ir out.json --post linuxcnc_lathe
```

`campanion lathe` loads a `campanion-lathe/1` file. Without `--post`, `-o` is the RS274/NGC test sink and ZX arcs are `G18`. `--post linuxcnc_lathe` writes diameter mode (`G7`), the ZX plane (`G18`) and constant surface speed (`G96`). Posted text is read back at the job chord tolerance. A mismatch exits 1 and writes nothing. Verify errors are printed and the status is 1. A face, rough or finish gouge is printed and the status is 1.

A `.step` or `.stp` lathe source is sectioned through the spindle by `solidcraft-cli` (`--up-axis`, default `z`); `examples/shaft_fillet.lathe.json` reads `examples/shaft_fillet.step` that way.

### Graphical workspace

`campanion-gui` is a preview of the same planning and posting path as the CLI. The Run tab can
stream to a Grbl-class controller over USB serial. **That path is NOT hardware-tested. First
run: low power, hand on the power switch.** From an empty config directory:

1. Open **Machines…**, click **New**, and enter the bed, head, post, and material values you
   have measured. CAMpanion does not ship machine defaults.
2. Start a **New job**, select that profile, and import an SVG or DXF on **Setup**.
3. On **Operations**, add a profile (or other) operation and apply a material, or type a cut
   feed yourself. Toolpaths regenerate automatically.
4. On **Simulate**, play or scrub the path. The G-code listing highlights the current line;
   clicking a line jumps the playhead. The run-time estimate uses only feeds you entered.
   Rapids with no entered rate are omitted from the total, not invented.
5. On **Export**, pick a post valid for the selected head (for a laser, `grbl_laser`). Pre-flight
   checks block on errors such as a part off the bed or an empty operation, and warn on
   unused contours or a part off the sheet. Export writes the same G-code as
   `campanion run JOB.json -o OUT.nc --post POST`.
6. On **Run**, select a serial port and baud rate (Grbl documents 115200 8-N-1; nothing is
   assumed). Character-counting streaming needs a serial RX buffer size entered on the machine
   profile; send-response safe mode does not. Connect, then Frame or Start. Pause uses `!`,
   resume uses `~`, and STOP sends a soft-reset (`0x18`) and then verifies `M5`. `$X` unlock
   requires confirm. On Linux, the account that opens the port typically needs to be in the
   `dialout` group (`sudo usermod -aG dialout $USER`, then sign in again).

```sh
cargo run -p campanion-gui
```

`campanion stream FILE.nc --port /dev/ttyUSB0 --baud 115200 --rx-buffer 128` sends posted G-code
with the same protocols. Use `--send-response` instead of `--rx-buffer` for safe mode, or
`--machine FILE.json` to read `rx_buffer` from a profile. `--list` prints ports. **NOT
hardware-tested. First run: low power, hand on the power switch.**

## Usage

`campanion verify FILE` checks an IR file and prints a report. The status is 1 when the report
has errors.

Check cutting moves against an STL mesh using the IR's tool geometry:

```sh
campanion verify out.json --mesh examples/dome.stl
```

Each path's tool ID establishes its initial cutter; tool-change events select the cutter for
subsequent moves. A path without a tool ID inherits the active tool from the preceding path.
Flat, ball and bull cutters are supported. A cutting move with no tool or missing shape metadata
fails explicitly; older IR still loads but needs `--tool` for mesh verification. V-bit metadata
is preserved, but mesh verification of a V-bit cut is not supported yet. Unused tools and
non-cutting moves do not require a supported cutter shape.

`--tool ball:3`, `--tool flat:3`, or `--tool bull:3,1` overrides geometry for **all** cutting moves
and is identified on stderr. These numbers are radii in millimetres; the number after the comma
is the bull corner radius. An override checks the supplied geometry, not the actual V-bit or
unknown cutter. Verification without `--mesh` is unchanged.

Tolerance is 0.01 mm, the job file's default chord tolerance. Samples are `min(0.25, tolerance*10)`
mm apart. A gouge is printed like any other verify error and names the operation, the position and
the depth. `campanion run` on an STL job does the same check with each operation's cutter and the
job's chord tolerance. XY arcs are sampled with Z interpolated from start to end. An arc in another
plane is an error. Surface operations emit lines. An indexed mesh operation is checked in that
indexed view: the mesh is turned by the same angle, and the path is mapped back to machine XY
before it is sampled. A rotary finish is checked on the mesh turned to each cutting angle.

## Posts

Without `--post`, `campanion run -o` writes the test-sink NGC. With `--post`, `-o` is G-code from
that post. The G-code is read back and compared to the toolpath at the job chord tolerance
(0.01 mm when the job omits `tolerance.chord`). A mismatch exits 1 and writes nothing.

`campanion posts` lists the built-in posts:

| id | name | Rotary | description |
| --- | --- | --- | --- |
| `linuxcnc` | LinuxCNC | A, inverse time | Millimetre RS274 dialect for LinuxCNC. Absolute moves, cutter compensation cancelled, IJK arcs and helices. A axis with inverse-time feed (G93, cancelled by G94) when the angle changes. G53 retract and G43 H at each tool change, optional G38.2 tool-setter cycle. |
| `linuxcnc_router` | LinuxCNC router | - | Millimetre LinuxCNC gantry router. G53 retract and G43 H at each tool change, optional G38.2 tool-setter cycle, vacuum and dust as M64/M65. No rotary axis. |
| `grbl` | Grbl | - | Millimetre dialect for Grbl. Absolute moves, IJK arcs and helices, no line numbers, tool changes as comments. No rotary axis. |
| `mach3` | Mach3 | A, degrees per minute | Millimetre dialect for Mach3. Incremental IJK arcs and helices, dwell P in seconds, no line numbers. A axis with degrees-per-minute feed when the angle changes. G53 retract and G43 H at each tool change. |
| `mach4` | Mach4 | - | Metric three-axis mill/router. Explicit G91.1, IJK arcs and helices, decimal P dwell seconds, no line numbers. Tool change retracts with G53 and applies G43 H. |
| `fanuc` | Fanuc | A, inverse time | Millimetre Fanuc mill dialect. Program O0001, sequence numbers, R arcs, helices as lines, dwell P in milliseconds. A axis with inverse-time feed (G93, cancelled by G94) when the angle changes. |
| `haas` | Haas | A, inverse time | Millimetre Haas mill dialect. Program O00001, sequence numbers, IJK arcs and helices, dwell P in milliseconds. A axis with inverse-time feed (G93, cancelled by G94) when the angle changes. |
| `plasma` | LinuxCNC plasma | - | Millimetre plasma. Torch on M3 S1 / off M5, pierce dwell from the path, optional THC codes, helices as lines. `process_cycle` `per_cut` keeps every process, including spindle, off during G0. No rotary axis. |
| `waterjet` | LinuxCNC waterjet | A, B, inverse time | Millimetre waterjet. Jet on M3 S1 / off M5, abrasive as M64/M65 with post-parameter pin, pierce dwell from the path, empty height-control words, helices as lines. `process_cycle` `per_cut` keeps jet and abrasive off during G0. Optional continuous five-axis A/B (G93/G94) when the program has kinematics; retract is empty because no machine retract is cited. |
| `oxyfuel` | LinuxCNC oxy-fuel | A, B, inverse time | Millimetre oxy-fuel. Torch on M3 S1 / off M5, preheat and cutting oxygen as M64/M65 with post-parameter pins, preheat dwell from the path, empty height-control words, helices as lines. `process_cycle` `per_cut` keeps torch, preheat and cutting oxygen off during G0. Optional continuous five-axis A/B (G93/G94) when the program has kinematics; retract is empty because no machine retract is cited. |
| `wire_edm` | LinuxCNC 2-axis wire | - | Millimetre 2-axis wire EDM. Wire on M3 S{power} / off M5, flush as flood coolant M8 / M9, named program stop `wire_stop` as M0, helices as lines. `process_cycle` `per_cut` keeps the wire off during G0. No upper guide and no rotary axis. |
| `grbl_laser` | Grbl laser | - | Grbl laser mode. Dynamic power M4 S{power} (0..1 scaled to S0..S1000), Z words and Z-only rapids omitted. `process_cycle` `per_cut` keeps the beam off during G0. No rotary axis. |
| `linuxcnc_lathe` | LinuxCNC lathe | - | Millimetre LinuxCNC lathe. Diameter mode (G7), ZX plane (G18), constant surface speed (G96) and direct rpm (G97). No rotary axis. |
| `fanuc_lathe` | Fanuc lathe | - | Millimetre Fanuc lathe. Diameter mode by default, ZX plane (G18), feed per minute (G98), G50 spindle cap then G96. Home is G28 U0 W0. No rotary axis. |
| `haas_lathe` | Haas lathe | - | Millimetre Haas lathe. Program O00001, safety block G21 G18 G40 G80, feed per minute (G98), G53 home. Sub-spindle select is G55 then G14. No rotary axis. |
| `grbl_lathe` | grblHAL lathe | - | Millimetre grblHAL lathe. Diameter mode (G7), ZX plane (G18), feed per minute (G94). Tool change is T and M6; a manual tool change is expected. No rotary axis. |
| `generic_lathe_2ch` | Two-channel lathe | - | Template for two channel sections. Fanuc-style words, a per-channel comment, and a sync wait of M100 plus the sync id. Two-path controls need their own wait codes and layout. |

```sh
campanion run examples/sample.job.json -o out.ngc --post linuxcnc
campanion run examples/nest.job.json -o out.ngc --nest-out placements.json
campanion run examples/sample.job.json -o out.ngc --ir out.json --post path/to/my-post.json
campanion post out.json --post grbl -o out.nc
campanion post out.json --post grbl
campanion posts
```

`--post FILE.json` loads that file (the value has to end in `.json`). Any other value is a built-in
id. An unknown id exits 1 and lists the ids above. `campanion post` prints the G-code when `-o` is
omitted, and compares the read-back at the default job chord tolerance, 0.01 mm.

A custom post is one JSON object. Unknown fields are rejected, and so are date or time
placeholders, so the same program and post always produce the same bytes. Start from
`crates/post/posts/linuxcnc.json` or `crates/post/posts/grbl.json`.

- `id`, `name`, `description` — short id, display name, and what the dialect is for.
- `units` — `mm`.
- `line_numbers` — `enabled`, `start`, `step`, and a one-letter `prefix`.
- `decimals` — digits for `linear`, `feed`, and `dwell` moves (0 through 8).
- `trailing_zeros` — keep trailing zeros when true.
- `decimal_point` — when true, dimensional words always include a decimal point (`52.`, `0.`). Fanuc and Haas read a missing point as least-input increments (`X52` is 0.052 mm). Feed, spindle, dwell, line numbers, and tool and program numbers are unchanged.
- `header`, `footer` — lines around the toolpaths. Placeholders: `{program_name}` and `{date-free!}` (expands to nothing).
- `modal_motion` — when true, a repeated `G0` or `G1` is left off the next line.
- `arcs` — `mode` is `ijk` (centre offsets `I` `J` `K`), `r` (signed radius), or `lines` (chords within the chord tolerance). `max_sweep_deg` splits a longer arc (greater than 0, at most 360). `helix` writes a helix as arcs when true, and as chords when false.
- `planes` — when true, the post can change plane. When false, an arc has to stay in the header plane.
- `dwell` — `word` (one letter) and `unit` (`s` or `ms`). Optional `decimal_seconds: true` requires `P` and `s`: writes positive decimal seconds, omits explicit zero IR delays, rejects positive delays that round to zero, and reads integer P as milliseconds (Mach4). See [Mach4 setup and dwell rules](crates/post/README.md#mach4).
- `process` — map from a process name (`spindle`, `torch`, `laser`, `extruder`, `knife`, `other`) to `{ "on": [lines], "off": [lines] }`. Placeholders: `{speed}`, `{power}`, `{program_name}`, `{date-free!}`.
- `tool_change` — lines for a tool change. Placeholder: `{tool}`.
- `tool_change_sequence` — optional safe tool change: a G53 retract before, `G43 H{tool}` after, and an optional probe cycle. See [Tool-change sequence](crates/post/README.md#tool-change-sequence-tool_change_sequence) and the machine profile [`tool_change`](docs/machine-profile.md#tool-change-tool_change) block.
- `coolant` — `flood`, `mist`, and `off`, each a list of lines.
- `comments` — `style` is `paren`, `semicolon`, or `none`.
- `program_end` — at least one line, such as `M2` or `M30`.
- `max_line_length` — optional limit from 1 to 4096 characters.
- `axis_letters` — optional three distinct letters. The default is `XYZ`.
- `rotary` — optional. `axes` is `a`, `b`, or both. `decimals` is the degree word. `feed_mode` is `inverse_time`, `degrees_per_minute`, or `surface`. Inverse time also needs `inverse_time_on` and `inverse_time_off` (`G93` and `G94` on LinuxCNC, Fanuc and Haas). Mach3 uses `degrees_per_minute`. The feed length rule is in `crates/post/README.md`.

Check the posted program on the machine before cutting: dry run, then a single block. Read-back
only checks that the motion matches the toolpath.

## FDM (FFF) output

**NOT yet printed.** Planar FFF slicing (F1 in [docs/fdm-plan.md](docs/fdm-plan.md)) has been
checked by verify rules, G-code read-back, golden files and a side-by-side comparison with
PrusaSlicer output on one part ([docs/fff-benchmark.md](docs/fff-benchmark.md)), but nothing has
been printed. Read the G-code and watch the first layer. CAMpanion is primarily command-line
driven; the GUI FDM workspace is a work-in-progress front end to the same code.

```sh
campanion fff examples/fff/example.fff.json -o part.gcode    # or: campanion run …
```

A `campanion-fff/1` job names an STL (or a STEP part, converted through SolidCraft's
`solidcraft-cli`), a machine profile whose extruder head has an `fff` block (nozzle and filament
diameters, E mode, your start and end G-code), a `campanion-filament/1` file, an extruder post
(`marlin_fff` or `prusa_fff`) and the process values. Nothing has a default: every missing value
is listed and the job is refused. Optional `process.extrusion_types` gives each extrusion type
its own layer height, flow, speed, line width, fan and retraction; a blank stays blank. See
[docs/fff.md](docs/fff.md). It prints perimeters, top and bottom skins (zigzag or monotonic
tops), lines, grid or gyroid sparse infill, skirt and brim, with aligned, rear, nearest, seeded
random or hinted seams, retraction with optional wipe, optional z-hop, fan by layer and minimum
layer time, travel routed inside each island and round other islands, optional bridges (with your
bridge flow, speed and fan) and internal bridges, optional normal supports (lines or grid, with
interface layers and Z and XY gaps), gap fill, infill anchors and overhang slowdown from your own
table, and optional wave overhangs (fronts grown from the supported edge, printed in order with
your wave flow, speed, fan and temperature; not yet printed). `campanion send` uploads the G-code to PrusaLink over its
documented local API, upload only unless you add `--start` ([docs/prusalink.md](docs/prusalink.md);
not yet tried on a real printer). The files in `examples/fff/` hold **example values for
tests only**. See [docs/fff.md](docs/fff.md).

## Resin output (Anycubic Photon Mono M7 Max)

**Not printer-tested.** The resin output and the supports it can add have been checked against one
exported sample file, by reading output back, and by geometry tests, but nothing has been printed
or physically tested yet. Treat the first print as a test. CAMpanion is primarily command-line
driven; the GUI Resin workspace is a work-in-progress front end to the same resin and support code.

```
campanion supports part.stl -o part_supported.stl --support-params supports.json --preview preview.png
campanion resin part_supported.stl -o part.pm7m --params-from sample.pm7m
campanion resin part.stl -o part.pm7m --params-from sample.pm7m --supports --support-params supports.json
campanion resin-info part.pm7m
```

`campanion supports` writes a watertight STL with a chamfered raft and pillar supports. The raft is
wider on the part side and narrower on the bed (`thickness / tan(angle)`, angle from the plate), so
it forms an undercut a scraper can get under. Every support value is required: pass each flag, or
`--support-params FILE.json` (flags override it). `--part-lift` is the gap from the raft top to the
part; it is not the same as resin's `--lift-height` (the printer's peel move).

`campanion resin` slices an STL into one bitmap per layer and writes a `.pm7m` with the machine name
`Anycubic Photon Mono M7 Max`. No exposure, lift or layer value has a default: pass each flag, or
take them from an existing `.pm7m` with `--params-from` (flags override it). `--supports` generates
the raft and pillars before slicing. There is no anti-aliasing yet. See [docs/resin.md](docs/resin.md)
for the flags, format notes, assumptions and open gaps. Painted support and no-support zones,
saved tip presets with a per-role mix, tip penetration, cross-bracing, and slice island warnings are
described there too; all of them are off until you give their values.

## Preview

`campanion-view` shows a toolpath IR file (the `--ir` output of `campanion run`):

```sh
cargo run -p campanion-cli -- run examples/curves.job.json -o out.ngc --ir out.json
cargo run -p campanion-view -- out.json      # or: campanion view out.json
```

Cutting moves are solid, rapids dashed (toggle), pierces are dots, and numbers give the cut order.
Wheel zooms at the cursor, drag pans, F or double-click fits. Space plays or pauses; the sliders set
the playback speed and position. A rotary program draws its A or B axis across the toolpath and
lists the index angles (`Index: 0°, 90°`) or the continuous angle range. `--angle` colours cuts by
that angle instead of height (A toggles it); a program with no rotary axis ignores the option.
`--machine` draws a five-axis kinematic sketch: boxes and cylinders from the kinematics `model`,
not a CAD model of the machine. A program that includes a model shows the sketch on open. M
toggles it. The scrub uses the posted joint values. A colliding solid turns red, and the status
line shows the joints and the first hit. The posted output has not been proven on a machine.
A turning program is an XZ half-section: radius upward, Z to the right. The view fills the removed
material, outlines the stock in grey, and fills the finished section in steel blue, then draws the
spindle centre line and the toolpath. It stays in that flat view, so the isometric control and the
rotary legend are hidden. There is no screenshot of the half-section; the window is the preview.
Labels need a system font (DejaVu, Liberation or Noto are found
automatically; otherwise set `CAMPANION_VIEW_FONT` to a .ttf file).

## Graphical workspace

CAMpanion is primarily command-line driven. `campanion-gui` is still in development: a preview
of the workspace that can already run a 2D cutting job through the existing backend, not a
finished CAM interface. The Run tab can stream posted G-code to a Grbl-class controller over
USB serial. **That path is NOT hardware-tested. First run: low power, hand on the power
switch.** On Linux, membership in the `dialout` group is typically required to open a USB
serial device. The FDM workspace opens a `campanion-fff/1` job, slices it with the CLI's code, previews it layer by layer with feature colours, and exports the same G-code (not yet printed); the Resin tabs are a work in progress. The machine selector sits at the
top-left of the ribbon (machine name and type, a profile dropdown, and Manage…), the CAM stage
tabs are beside it, and tool and operation actions are grouped under the selected tab. The
process comes from the selected machine head. You can define machine profiles (`campanion-machine/3`; older files are migrated) in the
user config directory, each with one or more heads, a process, an optional post, and a
user-entered material library. Heads are peers on one machine (for example a plasma torch and a
laser); a spindle or extruder head may have a typed tool crib, and the Machines window shows each
head's crib, mount (reference head and offset) and shared axes, with a setup check that refuses
invalid combinations. `campanion machine PROFILE.json [--job JOB.json]` prints and checks the same
setup from the command line. A job on plasma and laser peers posts a head change built from the
lines you enter per head (park, activate, offset, optional corridor); see
[docs/head-change.md](docs/head-change.md). A job can name a profile; planning checks toolpaths against
limits you entered. No machine limits or material values are shipped. A job with **no** machine
profile is generic: its G-code starts with a `GENERIC OUTPUT: no machine profile` comment block,
and the CLI and GUI warn that it was not checked against any machine and is used at the
operator's discretion.

On a cutting workspace you can import a DXF, SVG, STEP or STL part, open and save
`campanion-job/1` files, place a 2D part (drag or typed offset and rotation), edit profile
operations, generate toolpaths, choose a post, preview G-code and export `.ngc` / `.gcode`.
Open, Import, Save As and Export use a system file chooser when one is available, or a typed
path (relative paths and `~` are accepted). Properties show only fields for the selected
process. Backend warnings and refusals (for example an omitted laser power posting as S0, a
slot narrower than the kerf, or an SVG whose page units are ambiguous) are shown in the UI.
Feeds, power and sizes stay empty until you enter them; the program does not invent machine
limits or material defaults.

The CLI remains the primary way to run CAMpanion (`campanion run`, `campanion post`, and the
other commands above).

```sh
cargo run -p campanion-gui
cargo run -p campanion-gui -- examples/laser_rect.job.json
# or, with both programs on PATH or in the same directory:
campanion gui examples/laser_rect.job.json
```

## Roadmap and contributing

See [docs/plan.md](docs/plan.md) for the engine roadmap, [docs/gui-plan.md](docs/gui-plan.md) for the graphical workspace plan, and [CONTRIBUTING.md](CONTRIBUTING.md) for how to help.

## Licence

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option. Unless you explicitly state otherwise, any
contribution intentionally submitted for inclusion in this work, as defined in the
Apache-2.0 license, shall be dual licensed as above, without any additional terms or conditions.
