# CAMpanion plan

## Goal
An open, machine-neutral CAM engine in Rust that turns geometry into good toolpaths, starting with
2D and working up to complex machines. CAMpanion is a standalone application. It can import STEP
parts through SolidCraft's `solidcraft-cli`.

Direction (2026-10-21):
- Rust, following SolidCraft's source rules (see `AGENTS.md`).
- Not tied to one machine or process yet. Mill, router, plasma, laser, waterjet, drag knife and
  additive are all "processes" on the same engine.
- Get path processing right first. Start with 2D, then 2.5D, 3-axis, 4/5-axis, turning and
  multi-channel machines.
- The toolpath format must support up to **13 axes** by the end. The format's hard cap is 16 axes per machine, matching common
  controller joint limits, so 13 fits with room to spare.

## Design principles
1. **Machine-neutral core.** Operations produce toolpaths in a neutral format (the IR). Machine
   definitions and posts come last and only consume the IR. No operation assumes a controller.
2. **Exact geometry where possible.** Keep lines and true arcs through offsetting and output, so
   G2/G3 come out as arcs, not chord soup. Splines are approximated within a stated tolerance.
3. **One tolerance model.** Every operation takes explicit tolerances (linear, angular, chord
   error) with sane defaults; results say what tolerance they met.
4. **Never crash, always explain.** Bad geometry returns an error that names the problem
   (open contour at x,y; self-intersection; tool too big for feature).
5. **Everything is callable headless.** Library API first, CLI second, UI last. That matches
   SolidCraft's "everything is a command" rule and makes integration easy.
6. **Verifiable.** Each milestone lands with analytic tests, property tests and a simple
   verifier (gouge/limit checks), not only golden files.
7. **Code-generation errors come first.** Any code-generation error (wrong G-code or a wrong
   toolpath, reported by anyone) is fixed, with a regression test that reproduces the report,
   before work moves on to new features or the next milestone. A solid base comes before reach.

## Milestones

### M0: Scaffold (in progress)
Cargo workspace, crates `campanion-geom`, `campanion-path`, `campanion-ir` and `campanion-cli` (binary `campanion`),
SolidCraft's lint and format settings, CI workflow, `cargo-deny` licence check, local
`scripts/check.sh`.
Done when: a clean checkout passes fmt, clippy, tests, the wasm check and cargo-deny.

### M1: 2D geometry core
- Primitives: points, vectors, lines, arcs (centre/radius/sweep and bulge form), closed and open
  contours made of lines and arcs, bounding boxes, orientation, area, length, point-in-contour.
- Tolerance model and robust predicates (near-zero lengths, near-tangent joins, almost-closed
  contours).
- Cleanup: join loose segments into contours, remove duplicates and zero-length pieces, merge
  collinear lines and co-circular arcs, fix direction (outer counter-clockwise, holes clockwise).
- Offsetting with true arcs (inward and outward, round corners), including self-intersection
  removal and split results.
- Region booleans (union, difference, intersection) on line/arc contours.
- Library choice is an ADR in M1: candidates are our own implementation or permissive crates such as
  `cavalier_contours` (MIT OR Apache-2.0, line/arc offsets) and `i_overlay` (MIT OR Apache-2.0,
  booleans). They are wrapped behind our own types so they can be swapped.
Done when: offsets match analytic results (circles, rectangles, slots) to 1e-6 mm, property tests
(offset out then in returns the shape; area relations; no self-intersections) pass on random
inputs, and hostile input never panics.

### M2: 2D path processing
- Profile/contour: inside, outside or on the line; climb or conventional; tool radius or kerf
  compensation, done in the CAM (computed path) or left to the controller (G41/G42 flag in the IR).
- Pockets: offset rings and zigzag/raster, islands, corner clean-up, stepover control.
- Drilling points from circles and points (positions only; cycles are expanded or marked in IR).
- Engraving/on-line following, with optional V-carve later.
- Lead-in/lead-out (line, arc, perpendicular), overcut, pierce points, tabs/bridges.
- Start-point selection, cut ordering (inside features before outside, nearest-neighbour then
  improved), linking moves and rapid minimisation.
- Depth passes and ramp/helix entry for 2.5D-ready output.
- Per-operation process timing, as generic events and dwells: pierce delay (dwell at process
  start) and post/end delay (dwell at process stop, before the next rapid), each with a toggle
  for whether the process stays on during the dwell (defaults: pierce on, post off), plus
  optional pierce height and cut height on the process axis. Applied at every start and stop,
  including around tabs and after lead-ins/lead-outs.
Done when: a test plate (outer profile, holes, slots, a pocket with an island) produces correct,
ordered toolpaths for both a router-style tool and a kerf-only process, checked by the verifier.

### M3: Machine-neutral toolpath IR
Two levels, both serde JSON with a published JSON Schema and a format tag (`campanion-ir/N`):
- **Tool-space (CL) level:** what the operations produce. Tool tip position plus tool axis
  direction in the part frame, so 2D, 3-axis and 5-axis paths share one model.
- **Axis-space level:** what a machine runs, produced later by kinematics for a specific machine.
  Up to 16 axes per machine (target 13), each with an id, a letter or index (X Y Z A B C U V W,
  then indexed extras), linear or rotary, limits, and its place in a kinematic chain
  (parent link, direction, offset). Channels group axes for machines with several heads or
  spindles; sync points coordinate channels.
- Motion: rapid, linear, arc (with plane), helix, and later splines; feed rate per move.
- Process timing from M2 appears as process on/off events plus dwells in the order chosen by
  the toggles; posts never re-derive it.
- Process events are generic, not machine-specific: process on/off with a process type
  (spindle, torch, laser, extruder, knife, …) and parameters (speed, power, pierce delay),
  dwell, tool change, coolant/air/assist, probe, comments, and named custom events for later.
- A simple simulator/verifier: total length and time estimate, bounds, rapids into material,
  axis limit checks.
- A generic RS274/NGC writer used only as a **test sink** to inspect output. It is not a post for a
  real machine.
Done when: the IR round-trips through JSON unchanged, the schema validates sample files, and a
13-axis sample with two channels loads and checks.

### M4: Inputs and job files
- DXF and SVG import of 2D geometry (layers, blocks, arcs, polylines with bulges, splines).
- STEP parts through `solidcraft-cli` (sections and planar faces to 2D contours).
- A job file that links to the source part by path and content hash, so a changed part
  regenerates its toolpaths instead of going stale.
Status: DXF (LINE, ARC, CIRCLE, LWPOLYLINE) and SVG (paths, basic shapes, transforms, units,
layers) are in. Good first contributions: DXF POLYLINE (old-style, with VERTEX), ELLIPSE
(`crates/import/src/ellipse.rs` has the maths), SPLINE, and SVG curves fitted as arcs
instead of flattened to lines.
Done when: the test plate imports from DXF, SVG and a SolidCraft STEP export with identical results.

### M5: Viewer and preview
An egui viewer (same toolkit as SolidCraft) for 2D/3D toolpath preview: cutting moves, rapids,
lead-ins, pierces, order numbers and a simple playback. It only reads the IR.

### M6: 2.5D (done)
Multi-depth pockets and profiles with stock to leave (wall and floor) and a finishing pass,
pocket stepover, facing (zigzag with overrun), and chamfer/deburr with V-bits along closed
contours. Thread milling and adaptive clearing are still to come.

### M7: 3-axis surfacing (done)
Started after the 2.5D milestone (multi-depth pockets and profiles with stock to leave and a
finishing pass, facing, chamfer and deburr).
- **Input:** triangle meshes (binary and ASCII STL, and tessellated STEP through
  `solidcraft-cli`), with a stated chord tolerance. The mesh is checked for watertightness and
  degenerate triangles, and the result names the problem.
- **Tools:** flat, ball and bull-nose end mills described by a radial profile (radius, corner
  radius, flute length), so contact and gouge maths are shared by every operation.
- **Drop-cutter core:** for a tool at (x, y), the lowest Z where it touches the mesh, exact for
  vertices, edges and facets per tool shape. Clean-room from the published geometry. No
  OpenCAMLib code.
- **Roughing:** Z-level (waterline-based) roughing with step-down and stock to leave, reusing the
  2D offset and pocket code on each slice of the part.
- **Finishing:** parallel (raster) finishing along drop-cutter lines and waterline finishing for
  steep walls, with a slope split between them. Scallop height drives stepover for ball tools.
- **Safety:** every 3D path is checked against the mesh. No point is below the drop-cutter Z
  within tolerance (gouge-free), and rapids stay above the stock.
- **Output:** the same CL-level IR (tool tip plus axis), so posts and the viewer need no changes.
  The viewer gains a mesh and stock preview.
Done when: analytic tests pass (a ball on a plane, a sphere and a cylinder at known Z), and
property tests on random meshes show no gouge and stay within the scallop height.

### M8: Machine and manufacturer posts (done)
Get the basics solid on real controllers before adding axes. Posts consume only the
machine-neutral IR and cover everything built so far (2D, 2.5D, 3-axis):
- LinuxCNC, GRBL, Mach3 and Fanuc/Haas-style mill posts, plus one plasma/laser controller
  (process on/off, pierce delay, torch height and kerf from the IR's generic process events).
- A post is a data file (dialect, codes, number formats, header and footer templates, supported
  cycles, arc rules, limits) with a small documented hook interface for what data cannot
  express. A contributor adds a controller by writing one post file plus golden tests, without
  touching operations. Machine files (axes, limits, kinematics, process heads) pair with posts.
- Written from public controller manuals only.
Done when: every example job posts to each controller, read-back of each program matches the
IR within tolerance, and golden files cover each post.
4th axis and beyond start only after this milestone.

### M9: 4th axis: indexing, wrapping and rotary finishing (done)
One rotary axis (A about X, or B about Y). Simultaneous 5-axis, tool tilt and a machine
kinematics model are out of scope.
1. **Machine and setup data:** an optional rotary axis in the setup (axis, centre, direction,
   travel limits). Posts state which rotary axes they support and how A/B words are written.
2. **Indexed 3+1:** each operation may set an index angle. Existing 2.5D and 3D operations run
   in the rotated frame; the post writes the A move and safe retracts between indexes, with
   clearance checked against the stock's swept radius.
3. **Wrapped toolpaths:** a flat 2D/2.5D path wrapped onto a cylinder of given diameter as
   A-axis moves (lettering, flutes, cams), with feed handled as inverse time or degrees per
   minute, chosen per post.
4. **Posts:** A-axis output for the LinuxCNC, Mach3, Fanuc and Haas posts with golden files;
   Grbl only when its post opts in. Read-back compares rotary moves within angle and
   surface-length tolerance. The IR carries rotary motion as an axis value, not a new move
   kind; posts without that axis reject the program cleanly.
5. **Continuous rotary finishing:** drop-cutter passes around the part axis (rotary raster),
   gouge-checked in the rotated frame.
6. **Viewer:** shows the rotary axis and index angles.
Done when: property tests show indexing round-trips and unwrapping a wrap gives back the flat
path, rotary finishing passes the gouge check, and every 4-axis post has golden files.
Releases: v0.5.0, including continuous rotary finishing and the viewer.

### M10: Turning (done except item 2's STEP section, carried into v0.7.0)
Lathe work on the main spindle with one turret, X and Z only. The setup model is built so live
tooling, Y, B and a sub-spindle (M11) slot in without a rewrite.
- **Machine model:** a lathe machine has named spindles (`main`, later `sub`), each with its own
  C axis and work zero, and turrets/heads that carry X and Z and optionally Y and B. Every
  operation names its spindle and head. Multiple channels use the IR's existing channels and
  sync points (up to 13 axes). XZ toolpaths are stored as part-frame poses in radius; diameter
  mode is applied only in the post.
1. **Turning setup and IR:** X in diameter or radius (post setting), Z, constant surface speed
   (G96) with a spindle limit and fixed RPM (G97); bar and tube stock; insert shape, nose
   radius and orientation as data.
2. **Profile input:** a 2D half-profile from DXF/SVG; a revolved section from STEP (through
   `solidcraft-cli`) or STL.
3. **Facing and OD/ID turning:** facing, OD and ID roughing with stock to leave, finishing with
   computed nose-radius compensation (the path is the compensated tool-centre or tip path, not
   G41/G42 by default).
4. **Threading, grooving, parting, drilling:** single-point threading as explicit passes
   (infeed angle, spring passes; canned G76 as a post option), grooving, parting off, and
   centreline drilling.
5. **Checks:** insert-versus-profile gouge and holder collision checks, with property tests.
6. **Lathe posts as data files:** LinuxCNC lathe, Fanuc/Haas lathe and a Grbl-style lathe,
   with golden files and read-back.
7. **Viewer:** an XZ half-section showing stock, the part and the removed region.
Releases: v0.6.0 after 1, 2, 3 and 6; v0.6.1 after 4, 5 and 7.
Status: done in v0.6.1 except the revolved section from STEP in item 2 (DXF, SVG and STL
profiles are in). That item moves to M11 Part A, first in v0.7.0.

### M11: 5-axis and advanced turning (in progress)
Aimed at mill-turn machines in the class of the Haas ST and DS lines: live tooling with C and
Y, sub-spindle work and part transfer, synchronised channels, and tilting B heads. Simultaneous
5-axis milling (indexed 3+2 first, then continuous with tool-axis control and collision checks)
belongs here too.

Post order: **Haas first, then LinuxCNC.** Each part lands with a Haas mill-turn post (ST/DS
class: M154/M155 C-axis, M133/M134/M135 live tool, G112, G107, Y axis, sub-spindle sync), with
every code checked against Haas's public operator's manual and G/M-code reference pages and cited
in the post data or docs. The LinuxCNC equivalent follows in the same release where it fits, or
in the next.

Part A: live tooling on the main spindle (the IR already has C per spindle and optional Y per head)
0. **STEP section for turning (from M10.2):** `campanion lathe` reads a revolved half-profile
   from a STEP part through `solidcraft-cli`, reusing the STEP path and `--up-axis` of
   `campanion run`.
1. **Spindle modes in the IR and posts:** spindle-as-C (C-axis mode on/off, Haas M154/M155;
   LinuxCNC as a rotary axis), live-tool spindle speed and direction (Haas M133/M134/M135) as
   post data, C clamp/unclamp.
2. **Face and OD milling/drilling at indexed C:** face drill patterns, cross holes, flats and hex
   at a fixed C, polar coordinates. Reuses the 2.5D ops; the post maps the part frame to X
   (diameter), C and Z.
3. **Polar and cylindrical interpolation:** G112 (XC) and G107 (ZC) as post options, each with
   an explicit XC or ZC fallback through the M9 wrap path.
4. **Y-axis milling on the turret (ST-Y and DS class):** off-centre pockets and flats with real Y;
   head reach and travel limits come from the machine model.

Part B: sub-spindle and channels
5. **Sub-spindle setups:** a second work zero, the Z direction flipped, the sub's C axis;
   operations bound to `sub`.
6. **Part transfer as an operation:** spindle sync (M-code data), sub approach and clamp,
   part-off with the sub holding, pull and eject. Simulated as a two-spindle timeline in the
   viewer.
7. **Two-channel programs (upper/lower turret):** channel assignment per operation, sync points
   (wait codes as post data), and a balance/timing report. Single-channel posts reject
   multichannel programs.

Part C: Tilting B heads and 5-axis milling
8. **Kinematics as data:** a tilting B head on a mill-turn and table-table/head-table 5-axis mills:
   pivot lengths, axis limits, solution choice. Forward/inverse kinematics with property tests.
9. **Indexed 3+2:** tilted work planes (G68.2 or the LinuxCNC equivalent, or explicit rotated
   coordinates), any 2.5D/3-axis op on a tilted plane, with a reachability and limit check.
10. **Angled turning and boring with a tilting B head** (insert orientation follows B).

Haas ST/DS lathe completion (ahead of items 11–13; checked against the Haas NGC lathe operator's manual):
- **H1. Threading feed mode and tailstock:** `haas_lathe` writes G99 around G32 thread passes (Haas
  requires feed per revolution for G32) and G98 after; a tailstock operation advances with M21 and
  retracts with M22. The tailstock type depends on the model: the optional ST-15Y tailstock is a
  hydraulic quill on a manually positioned body (locked before M21), the optional ST-20Y tailstock
  is hydraulically positioned, and the ST-40 tailstock is a servo. Hold force and advance
  distances are machine settings, not program words. A tailstock zone check keeps the turret clear
  while it is engaged. Programmed B positioning of the ST tailstock is not written. The DS-30Y has
  a secondary spindle on the B axis and no tailstock, and Haas lists the ST-20Y sub-spindle option
  as not compatible with the tailstock, so a job cannot have both.
- **H2. Part handling:** parts catcher M36/M37 (and M35) with part-off, bar feeder G105, steady
  rest M146/M147.
- **H3. Machine limit profiles:** cited limit profiles for the Haas ST-15Y, ST-20Y and DS-30Y
  (X, Y and Z travel; main, secondary and synchronized spindle rpm; live-tool rpm; C-axis rpm),
  taken from the Haas model spec pages, that a lathe job can name. Y travel (±51 mm about the
  spindle centreline on all three) and the rpm limits are checked directly. X and Z travel are
  checked as the extent of the program, because the work offset is not known. Then secondary
  spindle brake and orient (M114/M115, M119), and live tooling on the sub-spindle once its C-axis
  addressing is confirmed. (Not confirmed as of 2026-10-29: sub-spindle live tooling
  stays rejected.)
- **H4. Optional threading and cycles:** multi-start and taper threads, canned G76 and G71/G70
  output.

11. **Continuous 5-axis:** tool-axis control (lead/tilt, toward point/curve, swarf on ruled
    surfaces), axis smoothing and singularity handling near B=0.
12. **TCP and non-TCP posts:** G43.4/TCPC and LinuxCNC TCP kinematics, or the post doing the
    inverse kinematics; inverse-time feed where the control needs it.
13. **Collision checks** for holder/head against stock, fixture and part for 5-axis and
    mill-turn, plus a viewer machine simulation (kinematic model, not a full machine CAD).
Items 11–13 staging (one small spec and PR each; every stage ships with randomized property tests
for its geometry and kinematics, and byte-exact goldens for each post it touches):
- **5A. Continuous toolpaths in the IR:** poses already carry a tool axis; a toolpath can be
  marked continuous so the axis may change inside it (3+2 still rejects that). The verifier checks
  the largest axis change per move. Three-axis and 3+2 output stays byte-identical.
- **5B. Continuous kinematics:** per-point inverse kinematics along a path with solution
  continuity (no branch flips mid-cut), rotary unwinding within limits, and a reachability error
  naming the first unreachable point. Tests compare forward(inverse(pose)) with the pose on random
  poses for each kinematics type.
- **5C. Singularity and smoothing:** detect the near-B=0 (or A=0) cone where the primary rotary
  swings wildly; hold the primary rotary or bound its rate within a tolerance angle; subdivide moves
  so the chord and tool-axis deviation stay within tolerance.
- **5D. Non-TCP posts:** the post solves the inverse kinematics and writes machine XYZ plus rotary
  words with inverse-time feed (G93) for `linuxcnc_5ax` and `haas_umc`. The pivot offsets come from
  the kinematics file.
- **5E. TCP posts:** Haas G234 (TCPC) and G43.4-style output on `haas_umc`. On LinuxCNC this means
  the TCP kinematics module (switchkins/`xyzbca-trsrn` class) and part-frame XYZ. Every code is
  cited against the control's public documentation.
- **5F. Tool-axis strategies:** lead/tilt relative to the surface normal on mesh finishing; toward
  a point and toward a curve; swarf on ruled surfaces between two curves.
- **5G. Collision checks:** tool, holder and head envelopes (capsules and cylinders) against stock,
  fixture and part meshes along the swept path, for 5-axis and mill-turn; the error names the
  first colliding move.
- **5H. Machine simulation in the viewer:** a kinematic model (links as simple solids) driven by
  the posted joint values, with scrub and collision highlighting. This is not full machine CAD.

Releases: v0.9.0 after 5A–5D (continuous 5-axis, non-TCP), v0.9.1 after 5E–5F, v0.9.2 after
5G–5H. A code-gen bug found along the way ships first as a patch release.

14. **Mesh ops on tilted planes (follow-up):** surface, rough and waterline on a 3+2 plane;
    v0.8.0 supports 2D ops only.

Also open from M10: canned `G76` threading as a post option.

Releases: v0.7.0 after 0–4 (Haas post; LinuxCNC as soon as it is ready), v0.7.1 after 5–7,
v0.8.0 after 8–10, v0.8.1 for the mill drill and rapid safety fix, v0.8.2 for the arc read-back
fix, then H1–H4 in patch releases from v0.8.3, then 11–13 in the release after them.

### M12: Additive and non-planar slicing
See the additive entry under Later; it becomes M12 after M11.

Proposed order for further processes: docs/processes-plan.md (approved 2026-11-03).

### Later (each its own milestone when we get there)
- **2.5D extras:** thread milling, adaptive clearing.
- **3-axis extras:** scallop finishing, rest machining, stock simulation.
- **Multi-channel up to 13 axes:** multi-head machines beyond M11, sync between channels.
- **Additive and non-planar slicing (M12):** extrusion as one more process
  in the IR: an extrusion axis `E`, with flow, temperature and fan as process parameters. Planar
  slicing comes first as a baseline (perimeters, infill, supports and retraction). Then
  non-planar layers follow the part surface, reusing the mesh, drop-cutter and surface code.
  Nozzle and carriage collision checks run against the part as printed so far. Until then the
  IR must not assume a subtractive process: process kinds, axes and verify rules stay generic.
  Adaptive / variable layer height is on the roadmap and is not started. It stays the F4 line
  in [docs/fdm-plan.md](fdm-plan.md).

## Graphical workspace (v0.4)

The GUI implementation plan is [docs/gui-plan.md](gui-plan.md). It keeps the existing
theme and layout (workspace selector at the top-left of the ribbon, stage tabs, grouped
actions, pinned STOP) and sequences Setup, Operations, Simulate/Export, resin, Run
streaming, tool changing, FDM, nesting, and a later 5-axis GUI. CAMpanion remains
primarily command-line driven; the GUI is still in development and has not been
machine-tested.

## SolidCraft integration path
1. **Now: companion over files and the CLI.** SolidCraft exports STEP; we read it (and DXF/SVG),
   and we can call `solidcraft-cli` for sections and faces. Our CLI and, later, an MCP server
   let SolidCraft's in-app agent or the user drive CAM jobs.
2. **When SolidCraft plugins exist (issue #1221, WebAssembly with a WIT interface):** the
   libraries already build for wasm, so `campanion-geom`/`campanion-path`/`campanion-ir` can sit behind a plugin
   interface. Their current plugin design has no custom UI or preview, so the viewer stays
   separate until it does.
3. **Upstream:** offer the crates (renamed to their conventions) as SolidCraft crates. Their
   tracking issue #2652 sets the boundary as "STEP + manufacturing settings in, path segments
   (plus an optional post) out; the design never stores toolpaths". Our IR maps onto that
   path-segment idea, and we track their open CAM PRs (#2612 document core with `PathSegment`,
   #2819 2D contour/pocket crate, #4158 2.5D core) so we align types rather than compete.

Watch items: SolidCraft's kernel decision (#3992), plugin system (#1221), and which CAM PR lands
first. If upstream lands a CAM core, we contribute to it and keep only what it lacks here.

## Testing approach
- Analytic tests (exact offsets of circles, rectangles, slots).
- Property tests for geometry invariants.
- Hostile-input tests: NaN, huge counts, degenerate contours, never a panic.
- Verifier checks on generated toolpaths (gouges against the 2D target, rapids through material).
- Reference values only from analytic math or open tools, never from commercial CAM.

## Decision log
- 2026-10-21: Project started. Rust, MIT OR Apache-2.0, SolidCraft source rules. Name:
  **CAMpanion** (repo `campanion`, crates `campanion-*`, binary `campanion`). We avoid
  `solidcraft-*` names: SolidCraft reserves them, and its own open PR #2819 already proposes a
  crate called `solidcraft-cam`.
- 2026-10-21: Machine-neutral first; 2D path processing first; IR designed for up to 13 axes
  (hard cap 16).
- 2026-10-22: 2.5D milestone done; 3-axis surfacing (M7) started on triangle meshes in a new
  `campanion-mesh` crate.
- 2026-10-22: Order after M7: controller posts (M8) for everything built so far, then 4th axis
  and beyond.
- 2026-10-22: M8 done (v0.4.0). M9 is the 4th axis: indexing, wrapping, rotary posts, then
  continuous rotary finishing and viewer support.
- 2026-10-22: M9 done (v0.5.1). Indexing, wrapping, rotary posts, continuous rotary finishing and the
  viewer are in. `examples/rotary.job.json` is the rotary finish. Order from here: M10 turning,
  then M11 5-axis and advanced turning (mill-turn, live tooling, sub-spindle, B-axis), then M12
  additive and non-planar slicing.
- 2026-10-23: M10 done (v0.6.1) except the STEP section, which moves to M11 v0.7.0. M11 broken
  down into Parts A–C. Mill-turn posts: Haas first, then LinuxCNC. 5-axis milling stays in M11.
- 2026-10-24: M11 Part C items 8–10 released as v0.8.0 (kinematics, indexed 3+2 with Haas G254
  and LinuxCNC machine-coordinate posts, B-head turning). Deferred mesh ops on tilted planes to a
  follow-up to keep v0.8.0 small.
- 2026-10-24: v0.8.1 is a safety patch: mill drill feeds to depth from the R plane instead of
  rapiding (v0.1.0–v0.8.0), surface rapids stay above the model top (v0.3.0–v0.8.0), and a rapid
  safety rule blocks low rapids. Continuous 5-axis (items 11–13) moves to v0.8.2.
- 2026-10-24: v0.8.2 is the arc read-back and short-arc posting fix alone. Haas ST/DS lathe
  completion (H1–H4) moves ahead of continuous 5-axis and ships in patch releases from v0.8.3;
  items 11–13 follow it.
- 2026-10-24: The Haas lathe work targets the ST-15Y, ST-20Y and DS-30Y. H3 becomes cited machine
  limit profiles for these three models, and H1 records which tailstock each ST model offers.
- 2026-10-24: v0.8.3 is the Haas lathe G99 thread feed mode fix, the tailstock operation (H1,
  M21/M22 only) and the tilting B head rename. Parts catcher, bar feeder and steady rest follow in
  v0.8.4; machine limit profiles and sub-spindle brake/orient in v0.8.5.
- 2026-10-28: New policy (design principle 7): code-generation errors are fixed before new
  features. The open G-code reports (#89–#95) come before the rest of v0.8.4, safety first (#95
  tabs, #94 tool change and spindle speed in run jobs).
- 2026-10-28: v0.8.4 is a safety patch: profile tabs (#95), tool changes and spindle speed in run
  jobs (#94), full circles off the millimetre grid (#92), and the parts catcher. Bar feeder and
  steady rest move to v0.8.5; machine limit profiles and sub-spindle brake/orient to v0.8.6.
- 2026-10-29: v0.8.5 is a second safety patch: tab width as the bridge left on the part and run-job
  tabs (#95), the spindle held through a tool's passes and stopped above the stock (#93), pocket
  entry and linking (#89), pocket ring spacing and coverage (#90), and ramp angle (#91). Bar feeder
  and steady rest move to v0.8.6; machine limit profiles and sub-spindle brake/orient to v0.8.7.
- 2026-10-29: v0.8.6 is the Haas lathe bar feeder (G105 at program end) and steady rest
  (M146/M147 with a jaw band check). Machine limit profiles and sub-spindle brake/orient follow in
  v0.8.7.
- 2026-10-29: v0.8.7 is the lathe machine limit profiles (Haas ST-15Y with tailstock, ST-20Y with
  sub-spindle, DS-30Y) with an ST-20Y sub-spindle transfer golden, and spindle orient plus
  secondary spindle brake on haas_lathe.
- 2026-10-29: Live-tool cap on the Haas ST/DS profiles is 6000 rpm. Sub-spindle C-axis
  addressing under G14 is not confirmed, so sub-spindle live tooling stays rejected. Keeping the
  main chuck clamped through the ST-20Y transfer is accepted. M11 items 11–13 (continuous 5-axis,
  TCP posts, collision checks, machine sim) start now, staged 5A–5H for v0.9.0–v0.9.2.
- 2026-11-02: v0.9.0 is continuous five-axis stages 5A–5D (continuous toolpaths, path kinematics,
  singular cone and subdivision, posts without TCP on `linuxcnc_5ax` and `haas_umc`), plus the
  sub-resolution arc fix (#120). Next: 5E–5F (TCP posts, tool-axis strategies) for v0.9.1.
- 2026-11-02: v0.9.1 is stages 5E–5F (TCP posts `haas_umc_tcpc` and `linuxcnc_5ax_tcp`,
  surface tool-axis strategies), plus the reindex fix (#124) to 0.9.0 continuous-then-indexed
  output. Next: 5G–5H (collision checks, machine sim) for v0.9.2.
- 2026-11-02: 5H draws link solids from a kinematics `model` in the viewer and highlights
  collisions from the posted joints. The sketch is boxes and cylinders, not machine CAD.
- 2026-11-02: v0.9.2 is stages 5G–5H (mill and mill-turn tool-assembly collision checks against
  the part, fixtures and chuck; machine simulation in the viewer). In-process stock is not modelled.
- 2026-11-03: v0.9.3 is the code-generation audit (modal replay and property tests on every post,
  five fixes) and the in-process Z-dexel stock with rapid, holder and removal-rate checks.
- 2026-11-09: v0.10.0 is router gaps (cutter sense, onion-skin, deterministic sheet packer,
  linuxcnc_router with G38.2 probe and vacuum/dust). Processes plan approved; laser raster is next.
- 2026-11-12: v0.10.1 is G91.1 incremental IJK, G53 mill-audit retracts, IR tool shapes for per-move verify, and inch output for three-axis mill posts (#152-#155). Laser raster is next.
- 2026-11-12: v0.11.0 is laser raster: per-move IR power, post S words including S0 overscan, and laser_raster jobs (#159-#161). Plasma improvements are next.
- 2026-11-12: v0.12.0 is plasma improvements: optional G41/G42, job-file leads and the small-hole rule, automatic contour side and direction, and a narrower-than-kerf refusal plus a freed-slug rapid warning (#163-#166).
- 2026-11-12: v0.12.1 is a Mach4 post and pocket start depth from DarkBiscuits (#156, #157), omitted laser power defaulting to S0 instead of full scale (#168), and a profile retract lift so tabs and lead-in/out none work on non-square shapes (#169).
- 2026-11-13: v0.12.2 is `campanion audit` for finished G-code, optional job-file tool names, a shared closed-profile start on both job-file and profile-document routes (#172), and docs that treat CAMpanion as a standalone application. Waterjet straight cuts are next.
- 2026-11-13: v0.13.0 is a LinuxCNC-style `waterjet` post for straight cuts, a job-file `abrasive` auxiliary, and a `pierce_type` comment (#174), plus Mach4 skipping of zero-length dwells (#171). Oxy-fuel is next.
- 2026-11-13: v0.14.0 is a LinuxCNC-style `oxyfuel` post for a single vertical torch, with job-file `preheat` and `min_preheat`, a golden that records the preheat dwell, and cutting oxygen off on rapids (#176). Bevel waits for the tilt step. Several torches wait for a cited channel-wait code. Wire EDM is next.
- 2026-11-13: v0.15.0 is a LinuxCNC-style `wire_edm` post for 2-axis wire EDM, with job-file `wire`, `spark_gap`, `start_hole`, tabs, skim passes, and wire off on rapids (#178). 4-axis UV / an upper guide, and a second-control dialect, are later. Tilting kerf heads are next.
- 2026-11-13: v0.16.0 is tilting kerf heads: one tool-axis path for waterjet lead and taper and oxy-fuel bevel, a user-supplied head kinematics file, and an optional cited taper chart (#180). Sinker EDM is next.
- 2026-11-15: v0.17.0 is an early GUI layout preview (`campanion-gui` / `campanion gui`): menus, workspaces, mode tabs and viewports, with no machine I/O (#183). Resin slicing is next.
- 2026-11-15: The GUI can open a part or `campanion-job/1` file, edit profile operations, generate toolpaths and export G-code through the existing backend. CAMpanion remains primarily command-line driven; the GUI is still in development and does not talk to a machine.
- 2026-11-15: v0.18.0 wires the graphical workspace to the existing backend so a 2D cutting job can be opened, planned, and exported (#185). CAMpanion remains primarily command-line driven; the GUI is still in development and has not been machine-tested. Resin slicing is next.
- 2026-11-15: The GUI opens files through a native chooser (with a typed-path fallback), imports typical SVG files with a unit warning instead of a silent scale change, stores part placement in the job file, and filters properties to the active process. Tools and operations can be copied, pasted, duplicated, deleted, and undone. CAMpanion remains primarily command-line driven; the GUI is still in development and has not been machine-tested.
- 2026-11-15: v0.18.1 is a native file chooser (typed-path fallback), more robust SVG import with a unit warning instead of a silent scale change, job-file part placement, process-filtered properties, and copy/paste/delete/undo for tools, operations, and the imported part (#188, #190). CAMpanion remains primarily command-line driven; the GUI is still in development and has not been machine-tested.
- 2026-11-15: v0.18.2 moves the workspace selector to the top-left of the ribbon, places the CAM stage tabs beside it, and groups tool and operation actions under the selected tab, so the chrome sits in the same corners as SolidCraft (#191). The pinned STOP button, CLI-first banner, lockout rules, and v0.18.1 features are unchanged. CAMpanion remains primarily command-line driven; the GUI is still in development and has not been machine-tested.
- 2026-11-15: v0.19.1 accepts an absolute source path in a `campanion-job/1` (and lathe) file so Generate works on an unsaved job or when the part lives in a different folder. On Save the GUI stores a relative path when one can be formed. CAMpanion remains primarily command-line driven; the GUI is still in development and has not been machine-tested.
- 2026-11-15: v0.19.0 adds user machine profiles (`campanion-machine/1` in the config directory) with heads, per-head material libraries, job binding, work-area validation, and a GUI Machines manager (#192). Values are user-entered only. CAMpanion remains primarily command-line driven; the GUI is still in development and has not been machine-tested.
- 2026-11-15: v0.20.0 is the GUI v0.4 data model on the backend and CLI: `campanion-machine/2` (gantry or resin, user-entered bed and heads), `campanion-job/2` (parts, linked instances, selectors, real-unit power), a cancellable planner that runs every instance and checks bed, unused contours, and crossing lead-ins, plus a multi-part laser G-code golden. `campanion-job/1` and `campanion-machine/1` migrate on load. The current GUI keeps compiling; Setup, Operations, and Simulate/Export UIs come later. CAMpanion remains primarily command-line driven; the GUI is still in development and has not been machine-tested.
- 2026-12-01: Adaptive / variable layer height is on the roadmap. It stays the F4 item in
  `docs/fdm-plan.md`, is not started, and does not change the current order (laser fill, dithering
  and true-shape nesting; FDM `process.compensation`; resin hollowing and anti-aliasing; plasma;
  router; milling adaptive clearing, rest, thread mill and canned drills; lathe stock model).
  Other new FDM features besides compensation stay later. Wave overhang extras stay held. GUI work
  stays held.
