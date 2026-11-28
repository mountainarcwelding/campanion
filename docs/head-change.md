# Head change (multi-head Layer 2)

A job on a machine with more than one head (for example a plasma torch and a laser) changes
heads between operations. This page is the design of the G-code CAMpanion writes for that
change, and of what it refuses. **None of this has been run on a machine.**

## What is written

Planning puts a `head_change` event (IR `campanion-ir/2`) before the first toolpath of a
multi-head job and before every toolpath whose head differs from the one before. Each
`tool_change` in such a job also names its head. A single-head job gets neither, so its IR is
still tagged `campanion-ir/1` and its G-code is byte-identical to 0.31.

A post with a `head_change` block writes each change in this order:

1. **Process off.** Cutter compensation ends; every running process (torch, laser, spindle) and
   coolant is turned off with the post's own off lines (`M5`, `M9` on the LinuxCNC posts).
2. **Retract.** `G53 G0 Z{retract_z}`: a machine-coordinate Z move to the outgoing head's
   `head_change.retract_z`. Unset, it is machine Z0, the top of travel on a controller whose Z
   homes at the top (the same default as the 0.30 tool change). A machine whose Z home is not at
   the top must enter `retract_z`.
3. **Corridor.** One `G53 G0 X{x} Y{y}` per point in the incoming head's
   `head_change.corridor`, in order, at the retract height.
4. **Park** lines of the outgoing head, then **activate** lines of the incoming head.
5. **Offset** lines of the incoming head.
6. After the block, the next move is a rapid in X and Y at the retract height, then a separate
   rapid that lowers Z.

Steps 2 to 5 sit between a `(HEAD CHANGE plasma TO laser)` comment and an `(END HEAD CHANGE)`
comment. At the start of the program the first comment is `(HEAD CHANGE TO plasma)` and there
are no park lines, so every multi-head program sets its own head state instead of trusting what
the controller had.

Example on the `plasma` post (profile values as in the machine-profile example):

```
N270 M5
N280 G0 X59.9000 Y29.9000 Z5.0000
N290 (toolpath cut)
N300 (HEAD CHANGE laser TO plasma)
N310 G53 G0 Z-7.2500
N320 M65 P0
N330 M64 P0
N340 G54
N350 (END HEAD CHANGE)
N360 T1 M6
N370 G0 X61.5000 Y7.7500
N380 X61.5000 Y7.7500 Z5.0000
```

## Every value comes from the machine profile

The park, activate and offset lines are written exactly as the user entered them in the
machine profile (`heads[].head_change`, see [machine-profile.md](machine-profile.md#head-change-head_change)).
CAMpanion never computes an offset and never writes a `G10`, work offset or I/O line of its
own. The numeric `offset` a head has in the profile (rule J11) is kept for the setup check and
future simulation; it is not turned into G-code. Toolpath coordinates stay in the part frame;
the user's offset line (for example a work offset the controller holds for that head) is what
moves the head onto the part.

A missing value is a refusal, not a default:

| Rule | Refused when |
| --- | --- |
| J11 | No `reference_head`, or a used head has no `offset` from it. |
| J12 | A used head has no `head_change.offset` lines. The reference head needs them too, so changing back to it restores its offset. |
| J13 | Two used heads do not both flag X and Y in `shared_axes` (they move separately) and a head has no `head_change.corridor`. |

The post also refuses a head change when the incoming head has no setup or no offset lines,
in case an IR is posted some other way.

## Corridor

- **Heads on one carriage** (plasma and laser bolted to the same gantry carriage, sharing X and
  Y, differing only by offset): **no corridor is needed.** Nothing moves separately, so the
  change is retract, the user's lines, then X Y and Z. Flag `"shared_axes": ["x", "y"]` on both
  heads to say so.
- **Heads that move separately** (any pair that does not both share X and Y): a missing swap
  corridor refuses the job (J13). The corridor is the user's machine X Y points, written in
  order at the retract height before the park and activate lines. CAMpanion does not plan a
  path between the heads.

## Posts

Only posts with a `head_change` block can post a multi-head job: `linuxcnc`,
`linuxcnc_router`, `plasma` and `grbl`. Every other post refuses with
`post `fanuc` has no head-change sequence, so a job on more than one head cannot be posted
with it`. `grbl_laser` is not one of them: it drops Z words, so it cannot retract a torch.
`campanion run` without `--post` refuses a multi-head job too, because the plain NGC output has
no head-change sequence.

Read-back and the audit skip the lines between the two comments (they are the user's, written as
entered) and then expect the X Y rapid and the Z rapid. Comments must be on (`comments.style`
`paren` or `semicolon`) for a post to define `head_change`.

## Scope in this release

- Head-change G-code is written only when every head of the job is a plasma or laser head.
  Other multi-head jobs (a spindle with a plasma peer, extruders) are still refused as "not
  supported yet".
- On posts whose process templates use the same code for torch and laser (the `plasma` post
  writes `M3` for both), the user's activate lines are what route that code to the right
  head. CAMpanion does not know the wiring.
- The plasma post's `tool_change` line (`T{tool} M6`) is still written after the head change,
  as on any plasma job.

## Simulate

The GUI timeline marks each head change with a tick and the two head names. Drawing the parked
head and an **envelope sweep** collision check (the outgoing and incoming head and tool swept
along the retract and corridor and checked against stock, fixtures and the work area) are
**deferred**; nothing checks the corridor for collisions yet. Prove it on the machine with the
process off first.
