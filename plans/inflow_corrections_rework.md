# Inflow corrections as a standalone 3D velocity-field correction

Status legend: `[x]` done, `[~]` in progress, `[ ]` not started.

Branch: `v0.15.0_inflow_corrections` (from `v0.15.0_induced_velocity`). Order of the work: the
Rust core library first, then the interfaces (stormbird_setup, pystormbird, cstormbird, FMUs).
Book changes are **not** made here; they are listed in `book_v0.15.0_updates.md`.

**Status: done** (2026-12-28), apart from the book (see `book_v0.15.0_updates.md`). All questions are decided (see [Decisions](#decisions)); the
[open questions](#open-questions) are kept for the record. Where the implementation differs from
the proposal in [Design](#design-proposal), the decisions and the steps are the source of truth.

## Goal

1. **Smooth correction in 3D space.** The correction can be evaluated at any point, not only at
   the control points. At the control points it gives the same values as now. Away from the wings
   it goes smoothly to no correction (the freestream), so that a dynamic wake does not see a jump
   between the corrected control points and the uncorrected wake points.
2. **Motion.** The "up direction" (the heights and the axis of the angle corrections) can be
   rotated, with a clear interface to set the pose of the corrections, e.g., copied from the line
   force model, so that the corrections can follow a ship in waves.
3. **Standalone structure.** The inflow corrections get their own module (not in `wind/`), can be
   used without the wind environment, the line force model or the simulation, and are removed from
   `LineForceModel` (added there by accident in 0.15.0) and from `WindEnvironment`. They are still
   part of a complete sail model, as a separate member.

## Current behaviour

### 0.14.0 (released)

- `wind::inflow_corrections::InflowCorrections { apparent_wind_directions, corrections }`, owned
  by `WindEnvironment::inflow_corrections`.
- Applied by the wind environment to the freestream at the control points
  (`apparent_wind_velocity_vectors_at_ctrl_points_with_corrections_applied` /
  `apply_inflow_corrections`), before the simulation. Height = world control point along the world
  `up_direction`; the angle correction rotates around the world `up_direction`.
- One apparent wind direction for all wings, from the **steady** condition and the ship velocity at
  the average control point height, relative to the **world** axes.
- Wake points were never corrected.
- Bugs (fixed in 0.15.0): the result depended on how the ship velocity was given (ship speed or
  motion), and the corrections changed with the heading.

### 0.15.0 so far (motion rework, step 8)

- Same data structure, plus `reference_direction`, `rotation_axis` (up = `-rotation_axis`) and
  `apparent_wind_reference_height`, all in **body** axes.
- Copied by `CompleteSailModelBuilder::build` from `wind_environment.inflow_corrections` into
  the new `LineForceModel::inflow_corrections`, and applied in
  `LineForceModel::felt_ctrl_points_freestream_velocity` on the felt translational velocity:

  ```text
  u_felt_B = C(Rᵀ u_air_W − v_B) − ω_B × x_B − ω_k a_k × (x_B − p_k)
  ```

- Heights from the **reference** control points (body frame, before wing angles), i.e., constant
  in time; the up direction is fixed in body axes. In effect, the corrections already follow the
  body completely (heave, roll, pitch, heading), but only implicitly, and only at the control
  points.
- Apparent wind direction **per wing**, from the felt translational velocity at the control points,
  interpolated linearly in body height to `apparent_wind_reference_height`.
- Direction interpolation is done on the **corrected vectors**, not on the parameters
  (`linear_interpolation(θ, dirs, corrected_velocities)`), as in 0.14.0.
- Not applied at the span points or the wake points (`felt_span_points_freestream_velocity`, the
  dynamic wake convection), so the jump at the wings is still there.
- Interfaces: `Simulation{Steady,Dynamic}.set_inflow_corrections` in pystormbird (used by the force
  tuning in stormbird_setup); JSON through `wind_environment.inflow_corrections` elsewhere
  (cstormbird, FMUs). stormbird_setup: `wind/inflow_corrections.py`, `wind/force_tuning.py`,
  `WindEnvironment.inflow_corrections`, and an "not supported" check in the OpenFOAM builder.

## Design (proposal)

### The correction field

For each wing `k`, the tabulated data give a magnitude factor `m_k(h, θ)` and an angle `α_k(h, θ)`
as functions of the height `h` and the apparent wind direction `θ`, as now. They are extended to
any point `x` with a spatial weight `w_k(x)`:

```text
d_k(x)  = distance from x to the reference span line of wing k (the polyline through its span
          points, in the correction frame)
w_k(x)  = exp(−d_k² / (2σ²))                        (Gaussian, σ = the width)
h(x)    = x · up                                    (height of the point itself)
m(x)    = 1 + Σ_k w_k(x) (m_k(h(x), θ_k) − 1)
α(x)    = Σ_k w_k(x) α_k(h(x), θ_k)
C(x)    = m(x) · Rot(up, α(x))                      (a scale and a rotation: a linear map)
```

- The control points are the midpoints of the span lines, so `d_k = 0` and `w_k = 1` there: the
  same values as now, apart from the tails of the other wings (see the
  [open question on the weight](#open-questions)).
- Above the tip and below the root, `d_k` grows, so the correction goes to zero there too; the
  height lookup is clamped to the data (as now), which is fine as `w_k` takes over.
- Downstream, in the wake, `d_k` grows with the distance behind the wing, so the wake sees a
  correction that fades out smoothly, over a length of a few `σ`.
- The reference span lines are used (before the local wing angles), as for the heights now, so the
  field does not change when the wings are rotated.
- The parameters `(m, α)` are blended, not the corrected vectors, so that the correction is always
  a scale times a rotation (the blend of vectors shrinks the magnitude when the angles differ).

### The velocity that is corrected, and the frame

The corrections model the disturbance from the ship, so they act on the velocity relative to the
**linear motion** of the ship (decision 1): the air velocity minus the **total** linear velocity of
the body origin relative to the ground, independent of how that velocity is given (the reference
frame velocity or ship speed, a changing translation of the pose with finite differences, or an
explicit body velocity in the motion input). The velocity from the **rotation** of the body and of
the wings is not corrected. With the pose `(R, t)` of the correction frame (body to world) and the
linear velocity `V = R v_B` of its origin relative to the ground (world axes):

```text
u_corrected_W(x) = V + R C(Rᵀ(x − t)) Rᵀ (u_air_W(x) − V)
```

At a control point, with the correction frame equal to the body frame and `V = R v_B`, the felt
velocity from the corrected air velocity is exactly today's formula:
`Rᵀ u_corrected − v_B − ω × x − … = C(Rᵀ u_air − v_B) − ω × x − …`. So the corrections no longer
need to be inside the felt-velocity function: they can be applied to the air velocity field.

The split into a linear and a rotational part depends on where the body origin is (a roll about an
origin far below the sails puts part of the velocity at the sails into the linear part). This is
the same as now, and small in practice, as the sails are set up with the body origin of the ship;
it is only documented.

The apparent wind direction `θ_k` of each wing is part of the state of the structure, updated from
the uncorrected air velocity at the control points of the wing (same interpolation in height as
now), so that no extra freestream points are needed (as decided in the motion rework).

### Structure and interface (Rust)

New top-level module `stormbird/src/inflow_corrections/` (`mod.rs`, `builder.rs`, `data.rs` for
the tables, `tests.rs`):

```rust
/// JSON input: today's fields, plus the width. Same names as now where possible.
pub struct InflowCorrectionsBuilder {
    pub apparent_wind_directions: Vec<Float>,
    pub corrections: Vec<InflowCorrectionsSingleDirection>,
    pub reference_direction: SpatialVector,          // default (1, 0, 0)
    pub rotation_axis: SpatialVector,                // default (0, 0, -1)
    pub apparent_wind_reference_height: Float,       // default 10 m
    pub width: Float,                                // σ, see open question 3
}

impl InflowCorrectionsBuilder {
    /// Copies the reference span lines and the wing indices of the line force model. The result
    /// does not keep a reference to the line force model.
    pub fn build(&self, line_force_model: &LineForceModel) -> Result<InflowCorrections, Error>;
}

pub struct InflowCorrections {
    // the data, as in the builder, and the reference span points of each wing (body frame)
    // state:
    pose: Pose,                                // correction frame -> world
    linear_velocity: FrameVector<World>,       // V = R v_B, the total linear velocity of the
                                               // body origin relative to the ground
    apparent_wind_directions_of_wings: Vec<Float>,
}

impl InflowCorrections {
    pub fn set_pose(&mut self, pose: Pose);                       // e.g. line_force_model.pose
    pub fn set_linear_velocity(&mut self, velocity: FrameVector<World>);
    /// θ_k from the uncorrected air velocity at the control points, world axes
    pub fn update_apparent_wind_directions(&mut self, ctrl_points_air_velocity: &[FrameVector<World>]);
    /// The magnitude factor and angle at a point (for inspection, plots, tests)
    pub fn correction_at(&self, point: FramePoint<World>) -> (Float, Float);
    pub fn corrected_velocity(&self, point: FramePoint<World>, air_velocity: FrameVector<World>)
        -> FrameVector<World>;
    /// In place, for all freestream points
    pub fn correct_velocity(&self, points: &[FramePoint<World>], air_velocity: &mut [FrameVector<World>]);
}
```

Removed: `wind::inflow_corrections`, `WindEnvironment::inflow_corrections`,
`LineForceModel::inflow_corrections` and the correction branch in
`felt_ctrl_points_freestream_velocity` (which becomes the plain felt velocity at the control
points).

### Complete sail model

- New member `inflow_corrections: Option<InflowCorrections>`, and a new top-level JSON field
  `inflow_corrections` in `CompleteSailModelBuilder` (moved from `wind_environment`; the old
  location gives an unknown-field error, as the wind environment denies unknown fields).
- The corrections are applied to **all** freestream points (control points and wake points), see
  [where they are applied](#open-questions). The freestream given to the simulation is then the
  disturbed air velocity, and the simulation itself knows nothing about the corrections.
- The pose and the velocity of the corrections are those of the step that the freestream is for:
  - dynamic mode: the pose and the total linear body velocity of
    `Simulation::motion_preview_with_reference_frame_velocity(time_step, reference_frame_velocity)`,
    which already exists, is used for the controller input and the FMU input checks, and gives the
    same motion as the following `do_step`. `freestream_velocity(wind_condition, time)` therefore
    gets the time step and the ship speed: `freestream_velocity(wind_condition, time, time_step,
    ship_speed)`. The same change in pystormbird, cstormbird and the FMU.
  - steady mode: the current pose, and `V` = the reference frame velocity from the ship speed (the
    body is at rest relative to the reference frame), so `freestream_velocity` gets the ship speed.
- A setter for an external pose, see open question 2.
- The controller input and the flow measurements get the corrections through the corrected
  freestream, as now through the felt velocity.

## Exploration: motion

Some points to discuss, in addition to the open questions below:

- **What "follows the body" means.** With the full pose, the up direction rolls and pitches with
  the ship, and heave does not change the heights. This is what 0.15.0 does now, implicitly. It is
  the natural choice for the flow over the deck, which mostly moves with the ship. A world-fixed up
  direction (0.14.0) is closer to the incoming boundary layer, but that part is in the wind
  environment, not in the corrections. A heading-only pose (yaw, but no roll and pitch) is a
  middle ground. With a `set_pose` interface, all of these are possible from the outside.
- **Location versus orientation.** In the design above, the pose both places the correction
  region around the wings and orients the up direction. If an external pose differs from the
  body pose (e.g., heading-only while the ship rolls 10°), the region around a 30 m tall wing moves
  about 5 m sideways relative to the actual wing, and the control points see less correction.
  Alternative: the weights `w_k` always use the actual wing positions (from the body pose), and
  only the up direction (heights and angle axis) uses the pose of the corrections. More flexible,
  but two poses to keep track of. Proposal: a single pose, and document that it should be the body
  pose unless there is a good reason.
- **The velocity `V`** (decided, see [Decisions](#decisions)). All linear motion of the body
  origin, not the rotation. Discussed alternative: only the reference frame velocity (the steady
  ship speed), arguing that the corrections are tabulated for a steady relative flow, that the
  separated flow over the deck does not follow the wave motion instantly (reduced frequency
  `ωL/U` of about 0.5–1.5), and that the tables only describe the horizontal flow (heave is
  vertical). Rejected: all linear motion is corrected, so that the corrections do not depend on how
  the velocity of the ship is given, and the difference is small in practice (about 1–2 % of the
  felt velocity). The rotation is not corrected, as a correction for a uniform relative flow says
  nothing about the flow from a rotating hull.
- **The apparent wind direction in waves.** `θ_k` is from the instantaneous felt translational
  velocity, so it oscillates with the surge/sway velocity of the ship in waves (but not with the
  roll rate). This is the same as now. Filtering it is possible later, but not proposed.
- **Time derivatives.** The corrected freestream changes with the pose, so the flow acceleration
  (added mass) also sees the change of the correction. This is consistent with a disturbed air
  field, and is not treated specially.

## Open questions

1. **Where the corrections are applied** (the main question; what is corrected is decided).
   - **(A, proposed)** On the freestream, in the complete sail model: the corrections are a
     velocity-field model, like the wind environment, and the simulation gets the disturbed air
     velocity at all freestream points. Cleanest separation, the simulation and the line force
     model are unaware of the corrections, and a bare simulation can use the same structure from
     the outside (e.g., the force tuning in Python). Cost: the complete sail model must know the
     motion of the step when it builds the freestream, so
     `CompleteSailModel::freestream_velocity(wind_condition, time)` gets the time step and the
     ship speed in the dynamic mode (and the ship speed in the steady mode), i.e., an API change
     in Rust, pystormbird, cstormbird and the FMUs, and a bare simulation needs the motion
     preview in pystormbird and cstormbird (not exposed today). The motion is then "previewed" in two places
     (this was option (c) in the motion rework, rejected then, because the corrections were only
     at the control points and had to match the felt velocity exactly; here they match by
     construction, see the formula above).
   - **(B)** The complete sail model owns the corrections and gives them to the simulation as an
     optional argument of `do_step`/`solve`, where they are applied after the motion of the step is
     known. Exact motion without a preview, but the simulation API knows about the corrections.
2. **Following the body versus an external pose.** As for the symmetry plane: a frame setting in
   the JSON (`Body`: the complete sail model copies the pose of the line force model every step;
   `World`: the pose is set from the outside, identity by default), plus
   `set_inflow_corrections_pose` on the complete sail model. Or simpler: always follow the body in
   the complete sail model, and an external pose only for the standalone structure. Also: a
   single pose (proposed) or separate location and orientation, see
   [Exploration: motion](#exploration-motion).
3. **The weight and the width.**
   - Gaussian (proposed, as suggested): smooth everywhere, but the tails of the other wings give a
     tiny change at the control points (`exp(−s²/2σ²)` for wing spacing `s`; `σ = 3 m`,
     `s = 20 m`: 2·10⁻¹⁰, i.e., nothing). Not exactly the same values, but well below the
     solver tolerance for any reasonable width. A check could warn when the tail at another
     wing's control points is above, e.g., 10⁻⁶.
   - Alternative: a compactly supported smooth weight (e.g., the Wendland C² function
     `(1 − r)⁴(4r + 1)` for `r = d/R < 1`), which is exact at the control points when the wings
     are further apart than `R`, and cheaper (no work far away).
   - The width: in meters, or relative to the mean chord of each wing (e.g., `width = 1.0` chord)?
     Default value? A wider field is closer to the real disturbance (on the scale of the ship),
     while a narrower one changes the wake less. The default goes in Rust (source of truth).
4. **Interpolation of the parameters versus the vectors** in the apparent wind direction. The
   proposal is to interpolate `(m, α)` in both height and direction, and apply one scale and
   rotation. This changes the results slightly between the tabulated directions, compared with
   0.14.0 and 0.15.0 so far (second order in the difference of the angles). Or keep the vector
   interpolation for the direction, to keep the results.
5. **The apparent wind direction `θ_k`.** Proposed: as now, interpolated from the uncorrected air
   velocity at the control points (no extra points, works for a bare simulation). Alternative: the
   complete sail model evaluates the wind at the exact reference point of each wing with the wind
   environment (more exact with a logarithmic profile, but then the structure needs a velocity at
   points that are not freestream points).
6. **Names.** `inflow_corrections` module and JSON field, `InflowCorrectionsBuilder`,
   `InflowCorrections`, `width`; keep `InflowCorrectionsSingleDirection` and the JSON of the tables
   unchanged.
7. **The interfaces.**
   - pystormbird: a new `InflowCorrections` class (from JSON and a `LineForceModel`, with
     `set_pose`, `set_linear_velocity`, `update_apparent_wind_directions`, `correct_velocity`,
     `correction_at`), and `Simulation*.set_inflow_corrections` removed. `motion_preview(time_step)`
     exposed on `SimulationDynamic` (the pose and the body velocity of the coming step), so that a
     bare simulation can set the pose and the velocity of the corrections. The complete sail model
     `freestream_velocity` with the new arguments.
   - cstormbird: `motion_preview` and the new `freestream_velocity` arguments, as in pystormbird.
   - cstormbird, the structure itself: the same as an opaque handle (pystormbird and cstormbird are meant to have the
     same API, as decided for the symmetry plane), or only the complete sail model through JSON?
   - FMUs: only through the JSON of the complete sail model; the input checks use the corrected
     freestream.
   - stormbird_setup: a new `stormbird_setup.inflow_corrections` package with the tables, the
     `from_simulation_result` tool and the force tuning (moved from `wind`), the new `width`, the
     field moved from `WindEnvironment` to the complete sail model builder, and the OpenFOAM check
     moved with it. The force tuning applies the corrections to its own freestream with the
     pystormbird class.
8. **Results.** Export the correction field (e.g., `m` and `α` at the wake points in the dynamic
   wake VTK output), or leave it for later?

## Decisions

Settled with the user (2026-12-28):

1. **The corrections apply to all linear motion of the ship, not to the rotation**: `V` is the
   total linear velocity of the body origin relative to the ground, whether it is given as the
   reference frame velocity (ship speed), as a changing translation of the pose, or as a body
   velocity in the motion input. The velocity from the rotation of the body and the wings is not
   corrected. This is the same split as in 0.15.0 so far, so the tests that ship speed,
   finite-difference translation and apparent wind give the same corrected forces stay valid. The
   dependence on the body origin is small in practice (the sails are set up with the body origin
   of the ship), and is only documented.

2. **The parts communicate through the velocity**, and do not know about each other unless
   necessary (question 1: option A). The corrections are applied to the freestream by the complete
   sail model; the simulation and the line force model know nothing about them. Following this,
   the builder does **not** take a `LineForceModel`: `InflowCorrectionsBuilder::build` takes the
   span lines of each sail (`&[Vec<[SpatialVector; 2]>]`), and the complete sail model gives the
   reference span lines of its line force model.
3. **The pose** (question 2): the structure has its own pose, with a generic setter
   (`set_pose`, plus `update(pose, linear_velocity, ctrl_points_air_velocity)`), so that it can be
   used from custom scripts, where the user keeps the poses in sync. The complete sail model always
   syncs it with the line force model (the pose of the motion of the step); no frame setting and
   no external pose there. One pose.
4. **The weight** (question 3): ~~both the Gaussian (default) and the compactly supported Wendland
   C² function, as `weight_function: Gaussian | Wendland`.~~ **Revised** (2026-12-28): only the
   Wendland C² function, as the Gaussian never becomes zero, so the other sails change the values
   at the control points. stormbird_setup defaults the width to two mean chord lengths, capped at
   the smallest distance between the sails, and gives an error for a larger width
   (`default_width`, `check_width`). Original text: The `width` is in meters in the
   structure (σ for the Gaussian, the support radius for Wendland), and is a **required** field in
   Rust, so there is no Rust default to conflict with. stormbird_setup gives a default of one chord
   length when it sets up the corrections.
5. **Interpolation** (question 4): the magnitude factor and the angle are interpolated, not the
   vectors.
6. **The apparent wind direction** (question 5): interpolated from the uncorrected air velocity at
   the control points, as before.
7. **Names** (question 6): as proposed. The tables are in `inflow_corrections::tables`, the
   weight in `inflow_corrections::weight`.
8. **Interfaces** (question 7): no standalone handle in cstormbird and no changes in the FMUs
   beyond what the complete sail model needs; pystormbird gets direct access to the structure; a
   dedicated part in stormbird_setup.
9. **Results** (question 8): no export of the correction field for now.

## Implementation notes

- Complete sail model API: `true_wind_velocity(wind_condition, time)` (generic, the true wind);
  `apply_inflow_corrections(&mut freestream, &motion)` (generic, with the pose and the total
  linear body velocity of the motion); dynamic `freestream_velocity(wind_condition, time,
  time_step, ship_speed)` (true wind + corrections with the motion preview); steady
  `freestream_velocity(wind_condition, ship_speed)` and
  `freestream_velocity_with_reference_frame_velocity` (steady wind + corrections at rest).
- Verification: with the old vector interpolation (temporary switch, not committed), the three
  quasi-steady reference cases of the motion rework with corrections reproduce the old reference
  within the harness tolerance (Wendland, width 3 m, sails 16 m apart), so the field is exact at
  the control points and the pose and linear velocity are handled as before. Only the dynamic-wake
  case differs in addition, as its wake points are corrected now. The four references are
  regenerated with the parameter interpolation, recorded in `manifest.json`.

## Steps

### Step 1: the standalone structure `[x]`

- New module `inflow_corrections/` with the builder, the tables, the field and the state, moved
  from `wind/inflow_corrections.rs`.
- Unit tests: same values as the current implementation at the control points; smooth decay away
  from the wings; a rotated pose gives the rotated field; `V` is respected (an air velocity equal
  to the ship velocity is not changed); direction lookup as now; checks of the input.

### Step 2: the complete sail model, and removal from the line force model and wind environment `[x]`

- Member and JSON field in the complete sail model, application on all freestream points with
  the pose and velocity of the step (per the answer to question 1), the pose setter (question 2).
- Remove `LineForceModel::inflow_corrections`, `WindEnvironment::inflow_corrections`, the
  correction branch in the felt velocity.
- Tests: move `lifting_line/tests/inflow_corrections.rs` (ship speed, finite differences and
  apparent wind give the same forces; heading and translation invariance); new: dynamic wake with
  corrections is smooth at the wings; following the pose in waves; a heaving and swaying ship
  (translation of the pose) gives the same corrected felt velocity at the control points as the
  same velocity given as the reference frame velocity; a rolling ship does not correct the
  velocity from the roll rate. Reference data in
  `motion_rework/generate_cases.py`: move the JSON field (the reference values should be unchanged
  at the control points, apart from question 4).
- Change log (0.15.0, unreleased): breaking changes and features.

### Step 3: Python interfaces `[x]`

- pystormbird and stormbird_setup as in question 7, including `motion_preview` and the new
  `freestream_velocity` arguments, with change logs.
- Done: `pystormbird.inflow_corrections.InflowCorrections` (from span lines or a line force
  model; `set_pose`, `set_linear_velocity`, `update_from_motion`, `correct_velocity`,
  `correction_at`), `SimulationDynamic.motion_preview`, and `true_wind_velocity` /
  mode-specific `freestream_velocity` on the complete sail models. In stormbird_setup, the new
  package `stormbird_setup.inflow_corrections` (models, force tuning), with `width: float |
  None`, filled with `default_width` by a field validator in `CompleteSailModelBuilder` (and by
  the force tuner) when not set, and checked against the sail spacing with `check_width`. The force tuning
  applies the corrections to its own freestream with pystormbird (identity pose, `V` = ship
  velocity). Tested in a temporary venv: exact values at the control points through the complete
  sail model, the dynamic path, and the tuner recovering known corrections.

### Step 4: C interface and FMUs `[x]`

- Only what the complete sail model changes need (decision 8): the new `freestream_velocity`
  arguments in cstormbird, the FMUs applying the corrections to their freestream, and the JSON
  location in the FMU reference data (`generate_fmu_cases.py`), with change logs.
- Done. None of the FMU reference cases use inflow corrections, so their data is unchanged.

### Step 5: clean-up `[x]`

- Remove the old references in the docs and plans, add the note to `book_v0.15.0_updates.md`
  (done when the plan was written), and update `plans/README.md`.
- Done. The finished plans (`motion_rework.md`, `simulation_mode.md`) keep their old references
  as a record. The book is left for `book_v0.15.0_updates.md`.
