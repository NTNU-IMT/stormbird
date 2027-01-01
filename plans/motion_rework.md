# Rework of the motion functionality

> **Status (2026-12-23): in principle done.** Steps 0–11 are implemented, committed and tested,
> and step 12 is done apart from its last item (last commit `9a8dad9`, with all tests passing).
> There are no open decisions. The work of this plan is finished, apart from:
>
> 1. **The book**, which is tracked in `plans/book_v0.15.0_updates.md` and is updated last, for
>    all of 0.15.0.
> 2. **A review by the user of the design decisions** made during the implementation, if wanted.
>    They are implemented and tested, so the review is a confirmation.
> 3. **The removal of the reference harness** (step 12, last item), which is done deliberately
>    last, when the user is happy with the rest of 0.15.0: until then, it shows whether later
>    changes, e.g. from the review, change the results.
>
> Issues found during the work that are deferred to later versions are in
> `plans/known_missing_features_and_minor_bugs.md`. The rest of this document is the history of
> the work: the design, the decisions and the progress of each step.

Status legend: `[x]` done, `[~]` in progress, `[ ]` not started.

**Current state:** plan written and all open decisions settled (2026-12-07), reviewed for unclear
points and clarified (2026-12-08). Step 0 done (2026-12-08): reference data and tests from the
current code, tagged `motion-rework-reference`, see [Step 0 progress](#step-0-progress). Step 1
done (2026-12-08): rotations and typed frames in stormath, see
[Step 1 progress](#step-1-progress). Steps 2 and 3 done (2026-12-08): frames in stormbird, stored
wing rotation axes, body geometry and world snapshot, see
[Step 2 and 3 progress](#step-2-and-3-progress). The details of step 4 were settled with the user
(2026-12-08), see [Step 4 decisions](#step-4-decisions), with refinements (items 13–17) settled
at the start of step 4. Step 4 done (2026-12-08): motion input, tracker, felt velocity, results
and all interfaces, and bug fixes 1 and 2, see [Step 4 progress](#step-4-progress). Step 5 done
(2026-12-08): solvers and force calculations in the body frame, frozen wake rotated to body axes,
`SimulationResult::to_world`, and bug fixes 3 and 4, see [Step 5 decisions](#step-5-decisions) and
[Step 5 progress](#step-5-progress). Step 6 done (2026-12-08): removal of
`output_coordinate_system`, results always in the body frame, see
[Step 6 decisions](#step-6-decisions) and [Step 6 progress](#step-6-progress). **The remaining
steps are done in the order 8 → 7 → 9** (decided 2026-12-08, see
[Order of steps 7–9](#order-of-steps-79)). The open decisions of step 8 were
listed in [Step 8 hand-over](#step-8-hand-over), and settled in
[Step 8 decisions](#step-8-decisions). Step 8 done (2026-12-08): ship velocity as the reference frame
velocity of the complete sail model, inflow corrections and controller in the body frame, and bug
fixes 6, 11, 7, 8 and 9, see [Step 8 progress](#step-8-progress). Step 7 done (2026-12-08): the
wing angle rotates the whole wing around the stored axis (bug fix 5), and the wing angle rate is
in the felt velocity, see [Step 7 progress](#step-7-progress). Step 9 done (2026-12-08): the old
stormath rotation helpers (`RigidBodyMotion`, `spatial_vector::transformations`) removed, so that
the `rotation` and `frame` modules are the one way to rotate, see
[Step 9 progress](#step-9-progress). Step 10 done (2026-12-08): the actuator line boundary checked
(fixed pose from the builder, no motion), and the test of bug fix 10, see
[Step 10 decisions](#step-10-decisions) and [Step 10 progress](#step-10-progress). **The next step
is step 11.**
**The FMU part of step 11 is moved to `plans/simulation_mode.md`, step 1g** (decided with the
user, 2026-12-13, see its Step 1 decisions, item 23), with a simplified design that replaces the
FMU item under [Interfaces, stormflow and docs](#interfaces-stormflow-and-docs): only body-fixed
motion inputs and outputs, no translation inputs, and the linear velocity always as the reference
frame velocity. The FMU is also split into a steady and a dynamic FMU there. **That FMU part is done**
(2026-12-13, commits `cc60f50`, `8dce8ce`, `ef789bd` and `a6bdddc`): body-frame outputs,
body-fixed motion inputs, the angular consistency residual output and the quaternion averaging.
The FMU reference harness now exists in both FMU crates, with adapters from the old case inputs,
and the references regenerated in 1g are listed with their reasons in each manifest. Step 11
starts after `plans/simulation_mode.md` is done (its step 5 is left), with the other parts of
step 11.
**Update 2026-12-23:** both plans were reviewed against the code (all tests pass at `b38c897`). The
"What changes" checkboxes are brought up to date (the items of step 8 and the FMU were done, but
not ticked), and what is left of steps 11 and 12 is listed in the steps, with the findings of the
review. **The book is no longer part of step 12**: all book updates of 0.15.0 are tracked in
`plans/book_v0.15.0_updates.md`, and are done last, after both plans and the other changes of the
version. The symmetry plane checks that were added in steps 4 and 8 are removed again (commit
`e95df23`, 2026-12-18, see [Reference frame velocity](#reference-frame-velocity)).
**Later the same day,** the parts of steps 11 and 12 that need no decision were done: the
stormflow and OpenFOAM check, the missing permanent test, the known-bugs list and the change log
review. The three decisions that were left were then settled with the user: the `motion` field
of the result is exposed in pystormbird and cstormbird, the stormbird_setup result-classes item
is closed (there are none), and the step 7 point about the wing angle term in the result helpers
is added to the known-bugs list, to be fixed later. **What is left:** the removal of the
reference harness, which is done last, when the user is happy with the rest of 0.15.0.
New open decisions found during the implementation are listed at the end,
and should be settled before the affected steps are started.

## Before starting a step

Anyone (person or agent) who starts on a step reads, in this order:

1. This plan, in full, including the decisions and the bug table.
2. The book (`book/src/`, table of contents in `book/src/SUMMARY.md`): the common chapters, the
   chapters listed for the step below, and the chapter of each interface (under
   `different_versions/`) that the step has to update (see the rules after [Steps](#steps)).
3. `plans/known_missing_features_and_minor_bugs.md`, for the items that the step touches.

**The book describes the current behaviour, before this rework.** It explains the concepts and
conventions that the code is built on, but several of the things it documents are changed by this
plan (e.g., `output_coordinate_system`, the motion setters, the global geometry, and
`use_motion_velocity_linear_as_freestream`). Where the book and the plan disagree, **the plan
wins**: the new code must not be changed back to match the book. The book is updated last, after
this plan and `plans/simulation_mode.md` (moved out of step 12, 2026-12-23); differences that are
found during a step are added to `plans/book_v0.15.0_updates.md`.

**Update the change logs while working.** The versions are already bumped (stormbird and its
interfaces 0.15.0, stormath, stormflow and pystormflow 0.6.0), and every crate and package has a
`## <version> - unreleased` entry at the top of its `CHANGELOG.md`. Each step adds its user-visible
changes (breaking changes, features, bug fixes with the bug number) to these entries in the same
commit as the code, for every crate and interface it changes. Do not bump the versions again, and
do not leave the change logs for the end: the change log item in step 12 is only a final review.

Common chapters, for every step:

- `introduction.md`, `different_versions/io_overview.md`
- `line_model/line_model_intro.md`, `line_model/move_line_models.md`
- `lifting_line/simulation_overview.md`, `lifting_line/velocity_input.md`

Additional chapters per step:

| Step | Chapters |
|---|---|
| 0 | `line_model/force_calculations.md`, `lifting_line/complete_sail_model.md`, `different_versions/python_interface.md`, `different_versions/c_interface.md`, `different_versions/fmu_version.md` |
| 1–2 | (common chapters only) |
| 3 | `line_model/building_line_model.md` |
| 4 | `line_model/force_calculations.md` (added mass) |
| 5 | `lifting_line/solver.md`, `lifting_line/wake.md`, `line_model/force_calculations.md` |
| 6 | `line_model/force_calculations.md`, `line_model/building_line_model.md` |
| 7 | `line_model/building_line_model.md`, `utils/control_system.md` |
| 8 | `lifting_line/complete_sail_model.md`, `utils/wind_environment.md`, `utils/control_system.md` |
| 9 | (common chapters only) |
| 10 | all chapters under `actuator_line/`, `different_versions/cfd_solvers.md` |
| 11 | all chapters under `different_versions/`, `actuator_line/stormflow.md`, `actuator_line/openfoam_interface.md` |
| 12 | all chapters listed in [Interfaces, stormflow and docs](#interfaces-stormflow-and-docs) |

## Goal

The point of this update is **not** to add new simulation capabilities, but to:

1. **Simplify the code** that handles motion, coordinate systems and time history, so that it is
   easier to reason about and harder to get wrong when developing the library further.
2. **Make the library robust against user errors** when motion is applied: there should be one
   obvious way to give motion, the order of calls should not matter, and the coordinate system of
   every input and output should be explicit and, where possible, enforced by types.

It is extremely important that the rework does not introduce new errors in simulations with
motion. The work is therefore ordered so that behaviour-preserving refactoring and deliberate
changes in results (bug fixes) are done in separate steps, and checked against reference results
from the current version (see [Verification](#verification)).

Two new features are included, as they touch the same code and are needed to get the motion right
for wings that are not straight (see [Wing rotation axis and wing angle motion](#wing-rotation-axis-and-wing-angle-motion)):

1. **Explicit rotation axis for the local wing angles.** Each wing stores a rotation point and axis,
   which defaults to today's behaviour but can be set through the builder.
2. **Motion from changing wing angles.** A changing local wing angle gives a motion velocity on the
   wing, which is non-zero for wings that are not straight or not rotated around their own span.

## Problems with the current implementation

- `RigidBodyMotion` (stormath) is public state with many partial setters on `LineForceModel` and in
  the interfaces (`set_translation_only`, `set_rotation_only`, the finite difference variants,
  `set_velocity_linear/angular` with `in_body_fixed_frame`). The order of calls matters, e.g., the
  rotation must be set before a body-fixed velocity, and the finite differences rely on the previous
  values stored in the same structure.
- The global geometry is a mutable cache that must be updated with
  `update_global_data_representations` after every change. `do_step` calls it again to be safe.
- Frames are a convention only: global, body and wing-rotated vectors are all `SpatialVector`. The
  `CoordinateSystem` switch is checked again in each force function, and the forces are computed
  with body or global geometry depending on the *output* setting, so the output choice leaks into
  the physics. This is the source of the actuator line and `thrust_direction` issues.
- The ship velocity can be given in two ways that are not equivalent: as part of the freestream
  (`ship_velocity_vector`, `use_motion_velocity_linear_as_freestream`), or as motion of the sails.
  Code that needs the felt velocity (inflow corrections, controller, FMU input checks) works it out
  separately each time, and not in the same way.
- Rotations are stored as Euler angles and a `RotationType`, and the angular velocity is
  reconstructed from rotation matrices (with the sign bug close to π).
- The time history is spread out: previous pose in `RigidBodyMotion`, flow velocity history in
  `FlowDerivatives` (constant time step assumed, not reset in steady-state calls), and wake
  velocities that refer to the old geometry.

## Agreed design

### Frames

There are exactly two frames, and one way to go between them:

- **World frame** (`World`): a frame that never rotates, and is either
  - *fixed to the ground* (reference frame velocity zero), where the wings move through the frame
    with the full motion, or
  - *translating* with a *reference frame velocity* `U_ref` relative to the ground, which may vary
    in time, see [Reference frame velocity](#reference-frame-velocity). This is the common case,
    e.g., a frame that follows the mean forward motion of the ship, so that the pose only contains
    the motion relative to it (or nothing, for a ship with constant velocity).

  Both cases use the same `World` type, as the axes are the same (no rotation) and the code that
  works in the world frame does not depend on which case is used. **Positions** in the world frame
  are always relative to this (possibly moving) frame: the pose, the wakes, the symmetry plane, the
  freestream points, the wind-field sampling points (including height above the water plane), and
  the positions given to and from CFD solvers. **Velocities** used in the felt velocity are always
  relative to the ground (see below), and only differ from velocities relative to the frame by
  `U_ref`. The frame is only inertial when `U_ref` is constant; this is not a problem, as the felt
  velocity and its time derivative are the same in all non-rotating frames.
- **Body frame** (`Body`): fixed to the ship/body. **The core of the sail model works in the body
  frame**: the wing geometry, the felt velocities, angles of attack, the solver, all force
  calculations, controller inputs, inflow corrections, and all results.
- The **pose** of the body, `x_world = R x_body + t`, is the only bridge between the two.

Wing angles are a child transform below the body: each wing is rotated around its own stored
rotation axis, given in the body frame (see
[Wing rotation axis and wing angle motion](#wing-rotation-axis-and-wing-angle-motion)).

Results are always in the body frame, with moments about the body origin. Conversion to the world
frame is done *outside* the core: with helper functions on the results (Rust and Python), and as
the last step before force projection in the actuator line. The FMU always gives body-frame
outputs, without an option for world-frame outputs.

### Felt velocity: one definition

There are two levels of felt velocity, and the plan uses these names for them:

- **Felt freestream velocity** (`u_felt_B`): the air velocity felt by a point on the sails from
  the freestream and the motion, *without* the induced velocities. This is the quantity with one
  definition. All code that needs it (solvers, wakes, controller, inflow corrections, FMU checks)
  calls one function. It replaces today's `felt_ctrl_points_velocity` and
  `felt_span_points_velocity`, which return the same quantity.
- **Total felt velocity** (`u_felt_B + u_ind_B`): the felt freestream velocity plus the induced
  velocities from the wakes, in body axes. This is the velocity at the control points that is used
  for both the circulatory forces and the added-mass forces. It is formed in one place, by the
  solver, as today, as the induced velocities are only known there. It is stored in the results
  together with the felt freestream velocity.

For a point `x_B` on wing `k`, in body axes:

```
u_felt_B = Rᵀ u_air_W(x_W) − v_B − ω_B × x_B − ω_k a_k × (x_B − p_k)
```

where `u_air_W` is the air velocity relative to the ground (i.e., the true wind, in world axes),
`v_B` and `ω_B` are the *total* linear velocity of the body origin (relative to the ground) and the
angular velocity of the body, both in body axes, and `ω_k`, `a_k` and `p_k` are the rate, axis and
point of the wing rotation axis. The felt velocity does not depend on how the ship velocity is
split between the reference frame velocity and the pose (see below), which removes the root of the
inflow-correction and controller issues. The induced velocities are computed from the wakes in the
world frame and rotated to body axes, see [Wake boundary](#wake-boundary); they are relative to
the air, so no motion terms are added to them.

Inflow corrections model the disturbance from the ship, so they are applied to the translational
part of the felt velocity, i.e., `C(Rᵀ u_air_W − v_B)`, before the rotational terms are subtracted.
The apparent wind direction used to look up the corrections is measured in the body frame, i.e.,
relative to the ship.

### Reference frame velocity

> **Revised (2026-12-28):** the reference frame velocity is no longer state, but a required
> argument of every `do_step`. See
> [Revision: reference frame velocity as an argument to `do_step`](#revision-reference-frame-velocity-as-an-argument-to-do_step).

The wake must be convected with the air, relative to the frame where the pose is given. If the ship
velocity is given as a body velocity while the translation is kept fixed (the typical case when
the pose comes from a seakeeping model without the forward motion), the world-frame wake would pile
up at the sails. Today this is handled by giving the ship velocity as part of the freestream.

In the new design this is made explicit: the motion input contains a `reference_frame_velocity`
(world axes, the part of the ship velocity that is *not* represented by changes in the pose). The
pose is relative to this moving frame, the wake is convected with `u_air_W − U_ref`, and the felt
velocity is computed from the total body velocity, so the split only affects the wake and the
range of the translation, not the forces. This also keeps the translation bounded in long
simulations, which matters with `single_precision`.

**Definitions,** so that every motion input gives a well-defined total body velocity:

- The *reference frame* is the world frame from [Frames](#frames); the two names refer to the same
  frame. `U_ref` is its velocity relative to the ground, in world axes. `U_ref = 0` gives a
  ground-fixed world frame.
- The pose is relative to the reference frame.
- The wind field is sampled at world-frame positions, i.e., relative to the reference frame, and
  returns the air velocity relative to the ground.
- `v_B` in the felt velocity is always the *total* velocity of the body origin relative to the
  ground, in body axes. It follows from the `body_velocity` of the motion input as:
  - `Static`: no motion relative to the reference frame, i.e., `v_B = Rᵀ U_ref`, `ω_B = 0`,
  - `FiniteDifference`: first-order backward difference of the pose, with `n` the current time
    step, `t_n` and `R_n` the translation and rotation of the pose, and `h_n` the time step
    (current time minus the time of the previous step):

    ```
    v_B = R_nᵀ ((t_n − t_{n−1}) / h_n + U_ref)
    ω_B = log(R_{n−1}ᵀ R_n) / h_n        (body axes, log map of the relative rotation)
    ```

    In the **first time step**, the previous pose is the **initial pose from the builder**, as
    today: the builder defines where the body is at the start. A first pose far from the builder
    pose therefore gives a large velocity in the first step. To move the wings into place without
    this, either give the pose in the builder, or use one `Static` step first, which sets the pose
    with no motion and stores it as the previous pose. This must be documented. After `reset()` of
    the tracker, the previous pose is the current pose at the time of the reset.
  - `Given`: the given velocities are the total velocities, as from a ship motion model.
- The freestream input is the air velocity relative to the ground (the true wind) at the
  freestream points. Giving the apparent wind for a ship with constant velocity instead, with
  `U_ref = 0` and a fixed pose, is still valid (it is the same as choosing an inertial frame that
  moves with the ship), and gives the same forces, but then the ship velocity must not also be given
  as motion.
- The wakes are convected with `u_air_W − U_ref` (plus the induced velocities), relative to the
  reference frame. Positions given to and returned from the simulation (freestream points, wake
  points) are in the reference frame, as today when the ship velocity is given in the freestream.
- ~~With a symmetry plane, `U_ref` must have no component normal to the plane, as the plane would
  otherwise move relative to the reference frame. This is checked, and gives an error.~~
  **Removed with the user (2026-12-18):** the symmetry plane is only a setting of the wake again,
  as before the rework. The plane is fixed in the reference frame, and the motion and `U_ref` are
  not checked against it; correct use is up to the user until the symmetry plane gets its own
  update (see the item about the symmetry plane in `known_missing_features_and_minor_bugs.md`). The check in the
  complete sail model builder (plane normal to the wind `up_direction`, from step 8) was removed
  at the same time.

Decisions:

- **Always explicit, never estimated.** An estimate from the pose and the velocities would be noisy
  for oscillating motion (the finite difference of the translation lags the given velocity by
  O(Δt)), has no history in the first step, interacts with input filters, and gives errors that only
  show up in the wake geometry, with no setting for the user to point at.
- **Default zero**, i.e., the pose describes all the motion. This is correct for static cases and
  for fully integrated trajectories.
- **It is state, and persists.** The reference frame velocity describes how the world frame moves,
  in the same way as the pose describes where the body is, so it keeps its value until it is set
  again. Its initial value is set in the simulation builder (default zero), and it is changed
  through the motion input (see [Motion input](#motion-input)). A step without `set_motion` keeps
  it, so that the body then moves with the reference frame.
- **Constant ship velocity** is therefore defined without any motion input: the ship velocity in
  world axes as the initial reference frame velocity in the builder, the heading in the initial
  pose, and the true wind as the freestream. The wake is convected correctly, the translation
  stays bounded, and the felt velocity includes the ship velocity through `v_B = Rᵀ U_ref`.
- **It may vary in time.** The reference frame must not rotate, but it may accelerate: the felt
  velocity and its time derivative are the same in all non-rotating frames, so a time-varying value
  is exact, not an approximation. A user can, e.g., give the current ship velocity in world axes in
  every time step, with the heading in the pose.
- **It only affects the dynamic wake** (and the range of the translation). The quasi-steady wake
  follows the felt velocity and is rebuilt every time step, so it is not affected.
- **Consistency residual in the result.** Each `SimulationResult` contains a
  `motion_consistency_residual`, which checks that the change in pose and the given velocities
  describe the same motion. It does not stop or warn, but can be checked by users, tests and the
  FMU. It catches the most likely errors: ship velocity given as body velocity without a reference
  frame velocity, and motion that is counted twice (e.g., heave both in the pose and in the
  reference frame velocity).

  *Definition.* With `w = R v_B − U_ref` the linear velocity of the body origin relative to the
  reference frame (world axes), and the notation from the `FiniteDifference` definition above:

  ```
  r_linear  = R_nᵀ [ (t_n − t_{n−1}) / h_n − ½ (w_n + w_{n−1}) ]      (body axes, m/s)
  r_angular = log(R_{n−1}ᵀ R_n) / h_n − ½ (ω_B,n + ω_B,n−1)           (body axes, rad/s)
  ```

  - **Two dimensional vectors, not a normalized value.** No single normalization fits all cases
    (the ship speed may be zero, oscillation amplitudes may be small), so the residual is reported
    in physical units, and each test or user judges it against the scale that is relevant for the
    case. The FMU outputs the magnitudes of both.
  - **Average of the given velocities at both ends of the time step** (trapezoidal rule). The
    change in pose over a time step is the *average* velocity over the step, so comparing with the
    current velocity only would give a first-order error (`≈ h/2 · |acceleration|`), which for
    oscillating motion can be of the same order as the errors to be caught. With the average, the
    error for consistent input is of second order (`≈ h²/12 · |jerk|`), and exactly zero for a
    constant linear velocity and for a constant body angular velocity (log map).
  - **Only computed for `Given` input.** `FiniteDifference` input is consistent by definition, and
    `Static` input explicitly sets the pose without motion, also when the pose changes (e.g., to
    move the wings into place), so the residual is reported as zero for both.
  - **Velocities at the previous step** are the total velocities that were used in that step,
    whatever the input (`Given`, `FiniteDifference`, `Static`, or no motion set). In the first time
    step, the previous pose is the builder pose, and there is no previous velocity, so only the
    current velocity is used (first-order, documented).

  *How it is used in tests (no fixed limit):*

  - *Exact cases:* constant linear velocity, constant angular velocity (also close to π, and about
    several axes), and a time-varying `U_ref` with consistent pose input must give a residual of
    zero to round-off.
  - *Oscillating cases:* consistent input from an analytical motion must show second-order
    convergence: halving the time step reduces the residual by about a factor 4. This checks the
    implementation without choosing a threshold.
  - *Error cases:* a known error is injected (missing `U_ref`, heave counted twice, angular
    velocity given in the wrong frame), and the residual must recover the injected error to
    leading order.
  - Other tests that use the residual choose the tolerance for each case from the analytical error
    estimate above, and state the estimate next to the tolerance.

### Motion input

> **Revised (2026-12-28):** the reference frame velocity was later moved out of the motion input,
> to a required argument of `do_step`. See
> [Revision: reference frame velocity as an argument to `do_step`](#revision-reference-frame-velocity-as-an-argument-to-do_step).

Motion is given once per time step as a complete value, instead of through partial setters, e.g.:

```rust
pub struct MotionInput {
    /// The pose of the body, relative to the reference frame
    pub pose: PoseInput,
    /// How the velocity of the body is found
    pub body_velocity: BodyVelocityInput,
    /// New velocity of the reference frame relative to the ground, in world axes. `None` keeps the
    /// current value (initially the value from the builder, default zero).
    pub reference_frame_velocity: Option<FrameVector<World>>,
}

pub enum BodyVelocityInput {
    /// No motion relative to the reference frame, e.g., steady-state simulations
    Static,
    /// Velocities computed from the change in pose since the previous time step
    FiniteDifference,
    /// Total velocities given directly, e.g., from a ship motion model
    Given(VelocityInput),
}
```

- The pose and the reference frame velocity are needed in all cases, so they are fields of the
  struct. Only the way the body velocity is found differs between the cases, so only that is an
  enum. There is no separate setter for the reference frame velocity, so the motion of a time step
  is always given as one complete value (see below).
- The reference frame velocity is an `Option`, as it persists (see
  [Reference frame velocity](#reference-frame-velocity)): `None` keeps the current value, and
  `Some` sets a new value that is kept until it is set again. A plain field with a default of zero
  would silently reset it in every `set_motion` call that does not mention it.
- `PoseInput` takes the translation and the Euler angles together with the `RotationType` (or a
  rotation directly). Euler angles are only used here, at the edge of the API.
- `VelocityInput` takes the total linear and angular velocity, tagged with the frame they are given
  in. The default is the body frame, i.e., (u, v, w) and (p, q, r). World-frame velocities are
  converted with the *new* pose, so there is no order dependency.
- How the total body velocity follows from each `BodyVelocityInput` variant is defined in
  [Reference frame velocity](#reference-frame-velocity).
- Convenience constructors cover the common cases, e.g., `MotionInput::static_pose(pose)`, with
  `with_reference_frame_velocity(...)` to set a new value.
- Wing angles and internal states are set as today, and are not part of the motion input. The wing
  angle rates are **only** computed by the tracker, as the finite difference of the wing angles
  between time steps (unwrapped across ±π, see
  [Where challenges are expected](#where-challenges-are-expected)). There is no input for given
  wing angle rates: the wing angles are typically set by a controller, so there is no other source
  for the rate. In steady mode the rate is zero.

**The motion is set with a separate call before `do_step`**, e.g., `simulation.set_motion(motion)`.
The motion applies to the next time step only, and is consumed by `do_step`:

- If `set_motion` is not called before a time step, **no motion relative to the reference frame is
  assumed in that time step**, i.e., the same as `Static` with the current pose and reference
  frame velocity: the state is kept and the relative velocities are zero. The pose stays as it was
  after the previous time step (or the initial pose from the builder), and does not jump back to
  the initial pose. The reference frame velocity keeps its current value (or the initial value
  from the builder), so the body moves with the reference frame, e.g., a ship with constant
  velocity.
- A later `FiniteDifference` input uses the pose from the last time step as the previous pose,
  also if the steps in between had no motion set.
- Calling `set_motion` more than once before a time step replaces the earlier value, it does not
  add to it. All conversions (e.g., body-fixed velocities) are done when the time step is run, with
  the pose of that step, so there is no order dependency within the call.
- The motion of the last time step is available in the result, so that the motion that was used
  can always be checked.
- The same applies to the wing angle rates: if the wing angles are not changed, the rate is zero.
  In the first time step the wing angle rates are taken against the initial wing angles from the
  builder, in the same way as the pose.

Challenge: a user that sets motion in some steps but forgets it in others gets steps with zero
motion velocity relative to the reference frame, without any error. This must be documented clearly, and the result of each step
contains the motion that was used. In the FMU, the motion is set in every step, so this can not
happen there.

### One owner of time history

A `KinematicsTracker` (name open) on `Simulation` owns all history: the previous pose and wing
angles (for finite differences), the time-step history, and the history of the total felt velocity
(including induced velocities) for the flow acceleration. It has an explicit `reset()`.
This replaces `FlowDerivatives` and the history in `RigidBodyMotion`, fixes the constant-time-step
assumption, and makes steady-state calls explicit.

The tracker is part of the simulation, and is never moved between models. **FMU model switching**
keeps today's behaviour (`activate_sail_model` in the FMU): the new model is a fresh copy, so its
tracker starts empty, together with the wake, the dynamic stall models and the controller. The
only state that crosses the switch is the motion of the ship, i.e., the previous body pose (and
the current reference frame velocity), so that the finite-difference velocities stay continuous.
This is given to the new model through a small method on the simulation (e.g.,
`continue_motion_from(&previous_simulation)` or setting the previous pose of the tracker), instead
of copying `RigidBodyMotion`. As today, this is only done when both models use the same
`RotationType`, as the Euler angle inputs of the FMU otherwise give a different pose; if not, the
next time step sets the pose with zero velocity (`Static`), as in the first time step of the FMU.

**Steady mode is a setting, not a switch.** Whether a simulation uses history is chosen once, in
the simulation builder, and can not be changed on the same model. It is a separate setting from
the wake type, as a quasi-steady wake is also used in time-domain simulations with added mass. In
steady mode, the tracker never stores or reads history: all velocities from finite differences,
the wing angle rates and the flow acceleration are zero, and `FiniteDifference` input behaves as
`Static`.

**Steady-state calls in the complete sail model** (`simulate_steady_state_condition*`) are
available on all models, also those built for time-domain use. They **bypass the tracker**: they
neither read nor write the history (zero velocities from history, zero flow acceleration), and the
tracker is left exactly as it was. A later `do_step` continues from the history as if the
steady-state call had not been made. This is how bug fix 9 (steady-state simulations retain
added-mass history) is done, and it keeps the documented promise that a steady-state call is
independent of earlier calls.

### Flow acceleration for added mass

**Today:** the added-mass force on each line element is `F = m_ref (C_n a_n + C_c a_c)`, with
`m_ref = ρ π c² / 4 Δs`. The acceleration `a` is the backward finite difference of the *total*
felt velocity at each control point (freestream + induced − motion), stored as *global* vectors in
`FlowDerivatives`. As the same index always refers to the same control point, this is the rate of
change of the relative flow velocity *following the moving section, measured in an inertial
frame*. It is then projected onto the section plane and split along and normal to the current
chord. Call this **definition A**.

**Decided: definition A is kept, and reproduced exactly in the new design.**

*Clarification (2027-01-01, from `astra_bug_search.md` item 1):* the differentiated velocity is
the solver output, where the spanwise component is already removed, i.e., `P u` with
`P = I − s sᵀ`, and not the full `u`. This was also the case before the rework, and is kept on
purpose: `P d(Pu)/dt = P du/dt − (u · s) ds/dt` is the in-plane rate of change of the
added-mass momentum of a slender section (`m P u`), so a span that tilts in a flow with a
spanwise component gives a force. Covered by the test `added_mass_span_tilt`.

- The tracker stores the history of the total felt velocity at the control points (including the
  induced velocities, as today) as **world-axis** vectors (`R u_B`), differentiates them with the
  second-order backward difference for non-uniform time steps, and rotates the result to body axes with the current pose. The force is then
  computed in the body frame as today.
- This is equal to definition A by construction, needs no finite difference of the angular
  velocity, includes the wing angle rate automatically (the history follows the moving control
  point), and can be compared directly with the reference results. The results only change through
  the bug fixes that are already listed (non-uniform time steps, history in steady-state calls,
  chord projected into the section plane).

**Warning: the naive body-frame derivative (definition B) must not be used.** Differentiating the
body-frame components `u_B` directly is not the same as A, as the body axes rotate:

```
Rᵀ d(u_W)/dt = d(u_B)/dt + ω × u_B
```

where `ω` is the angular velocity of the section (body rotation plus wing angle rate). B misses
`ω × u_B`, which is of the same order as the translational accelerations from the motion (e.g., a
roll rate of 0.1 rad/s with 10 m/s apparent wind gives about 1 m/s²). B is wrong even in the
simplest case: a rotor sail on a ship in a steady turn in calm air has a constant felt velocity in
the body frame, so B gives zero, while the rotor has a centripetal acceleration and must feel an
added-mass force, which A gives correctly. This case is a required test, specified below.

**Steady-turn test (required).** From the code (`added_mass.rs`, `force_calculations.rs`): the
force is `F = m_ref (C_n a_n + C_c a_c)`, where `a` is the time derivative of the *total* felt
velocity at the control point (`output_ctrl_points_velocity`, including induced velocities),
following the control point and in inertial axes, projected onto the section plane. The sign is
such that a section that accelerates in still air feels `a = −dV/dt`, i.e., the force opposes the
acceleration of the section.

Setup: a rotor sail with a vertical span and `C_n = C_c = C`, on a body that yaws with a constant
rate `Ω` about a vertical axis through the body origin, with a constant forward velocity `U` (e.g.,
through `U_ref`, with the heading in the pose), in calm air. The section velocity relative to the
ground, in body axes, is `V_B = v_B + Ω × x_B`, which is constant in body axes, so the total felt
velocity `u_B` is also constant in body axes, while `R u_B` rotates with `Ω`. Definition A
therefore gives, in body axes:

```
a = Ω × u_B,        F = C m_ref (Ω × u_B)
```

`Ω × u_B` lies in the section plane (vertical span, vertical `Ω`), so the projection removes
nothing, and `C_n = C_c` makes the chord direction irrelevant. Two variants:

- *(a) Non-lifting:* zero spin, so zero circulation and zero induced velocity, `u_B = −V_B`. The
  force must equal the purely analytical value `F = −C m_ref (Ω × V_B)`.
- *(b) Lifting:* with spin, so `u_B` includes the induced velocity. The force must equal
  `C m_ref (Ω × u_B)`, with `u_B` the total felt velocity from the result.

Tolerance: the second-order backward difference of a vector that rotates uniformly has a relative
error of about `(Ω h)²/3`, so `Ω h` is chosen small (about `10⁻³`), and the tolerance is set from
this estimate. Only the time steps after the history is filled (and, for (b), after the wake has
reached a steady state in the body frame) are checked. The naive body-frame derivative (B) gives
exactly zero, against a correct force of order `C m_ref Ω U`, so the test separates the two
clearly.

**Physical accuracy of definition A** (limitations, not frame errors; not changed in this update):

- A is exact compared with the Kirchhoff equations for a 2D body in potential flow,
  `F = −(M dV/dt + Ω × (M V))`, when the added mass is equal in all directions (`C_n = C_c`, e.g.,
  rotor sails), for any motion, and for all sections in pure translation.
- For foils (`C_c ≈ 0`) that rotate, A misses the coupling terms between rotation and velocity. The
  best known example is a foil pitching in a steady flow, where classical theory (Theodorsen) gives
  a non-circulatory normal force `≈ π ρ b² U α̇` (b = half chord), while A gives zero.
- The felt acceleration also includes changes in the freestream (gusts) and induced velocities.
  For an accelerating fluid, there is also a Froude–Krylov term (`ρ · volume · a_fluid`), which is
  not modeled. It is negligible for thin foils, but of the same size as the added mass for
  cylinders.
- Strip theory does not give a unique answer for rotation components that are not around the span
  (e.g., a roll axis that is not parallel to the span); A handles these through the felt
  acceleration of the control point.

These are added to `known_missing_features_and_minor_bugs.md` as a later model improvement (a full
Kirchhoff strip form with the rotation around the span, the Froude–Krylov term for fluid
acceleration, and possibly the Munk moment), which needs its own decisions on reference points and
validation, e.g., against Theodorsen. It is new physics, so it is outside the goal of this update.
In air, the added-mass forces are small in most cases (rough estimate: `m_ref ≈ 700 kg` for a wing
with 5 m chord and 30 m span, i.e., about 0.7 kN per m/s², against lift forces of the order of
10–50 kN), and the model is off by default, but they can matter for rotor sails and large motions,
e.g., in hybrid tests.

### Typed frames

Decided: the **mechanism** for typed frames is general math and lives in **stormath**, while the
**specific frames** (`Body` and `World`) are declared in **stormbird**, as their meaning (the wind
defines the world frame, the motion input defines the body frame) belongs to the lifting line
domain.

**stormath (new module, e.g., `frame`):**

```rust
/// Marker trait for coordinate frames. Implemented by zero-sized marker structs.
pub trait Frame: Copy + Clone + Debug + PartialEq {}

/// A free vector (direction, velocity, force, ...) with components in frame F
#[repr(transparent)]
pub struct FrameVector<F: Frame>(SpatialVector, PhantomData<F>);

/// A position in frame F
#[repr(transparent)]
pub struct FramePoint<F: Frame>(SpatialVector, PhantomData<F>);

/// A rigid transform (unit quaternion rotation + translation) from frame From to frame To
pub struct RigidTransform<From: Frame, To: Frame> { /* rotation, translation, PhantomData */ }

/// Linear and angular velocity, with components in frame F
pub struct RigidBodyVelocity<F: Frame> { pub linear: FrameVector<F>, pub angular: FrameVector<F> }
```

- **Points and vectors are separate types.** A transform applies the translation to points, and
  only the rotation to vectors. Arithmetic follows: point − point = vector, point + vector = point,
  vector ± vector = vector, and dot and cross products only between vectors in the same frame. This
  removes the class of errors where the translation is applied to a velocity, or forgotten for a
  position (today `transform_point` and `transform_vector` both take a `SpatialVector`).
- **Transforms are typed with both frames.** `apply` maps `FramePoint<From>`/`FrameVector<From>` to
  `To`; `inverse()` returns `RigidTransform<To, From>`; composition (`then` or similar) only compiles
  when the frame in the middle matches. Transforms are applied with explicit methods, not with
  operators.
- **Constructors are explicit and named**, e.g., `from_euler_angles(translation, angles,
  RotationType)` and `from_quaternion(translation, rotation)`. No `unsafe` is used as a marker.
- **`#[repr(transparent)]`** on the wrappers guarantees the same memory layout as `SpatialVector`.
  This costs nothing, and allows a small, well-tested helper in stormath to convert slices between
  `&[FrameVector<F>]` and `&[SpatialVector]` without copying, e.g., for large slices of control
  points and the frozen wake. It is the only place with `unsafe` code. The `padded_spatial_vectors`
  feature is unaffected.
- **Escape hatch:** `.raw()` and an explicitly named constructor (e.g., `from_raw`) let internal
  code keep plain `SpatialVector` where typing only adds noise.
- The `Frame` trait requires `Copy + Clone + Debug + PartialEq`, so that the wrappers can derive the
  same traits through `PhantomData<F>`.
- **Serialization (decided):** `FrameVector<F>` and `FramePoint<F>` use `#[serde(transparent)]`
  (with `#[serde(bound = "")]`, so that the marker types do not need to implement serde traits),
  and serialize exactly as a `SpatialVector` today. Setup files and other JSON with vectors are
  therefore unchanged by the typing. The frame is not stored in the JSON; it follows from the field.
  `RigidTransform` serializes as a quaternion and a translation. The only intended changes in the
  JSON formats are in the results (the pose as a quaternion with the Euler angles next to it, the
  body velocities, the reference frame velocity and the consistency residual, and the removed
  coordinate system), and in the builders that lose `output_coordinate_system` or get new fields.

**stormbird:**

```rust
#[derive(Copy, Clone, Debug, PartialEq)] pub struct Body;
#[derive(Copy, Clone, Debug, PartialEq)] pub struct World;
impl Frame for Body {}
impl Frame for World {}

pub type Pose = RigidTransform<Body, World>;
```

- The domain alias `Pose` keeps the stormbird code readable in ship terms, while stormath stays
  general.
- **`Pose` is the only alias (decided 2026-12-08, before step 2).** No shorthand aliases such as
  `BodyVector = FrameVector<Body>` or `WorldPoint = FramePoint<World>` are added: writing the
  generic type in full keeps the frame visible at every use, which is the purpose of the typing.
- The wing angle is **not** a separate frame type: the reference geometry of the wings is already
  given in body axes, so the wing rotation is a transform within `Body` around the stored axis.
  A frame type per wing would also not work well, as the number of wings is only known at runtime.

**How far the typing goes into the internals (decided, can be revisited).** The goal is a good
balance: catch the frame errors that actually occur, without introducing unnecessary noise. Three
levels were considered:

1. *Public API only:* only the functions that users call are typed (`set_motion`, the freestream
   input, `SimulationResult`, `induced_velocities`), and everything is converted to raw values
   immediately inside. Catches user errors, but not errors inside the library.
2. *Data structures and interfaces between modules:* the struct fields and the function signatures
   between modules are typed as well, while the numerical kernels are not.
3. *Everything typed:* also the kernels and the geometry helpers in stormath. Little extra safety,
   as kernels work within one frame, but the most noise.

**The target is level 2:**

- Typed: the fields of the data structures that hold geometry, velocities and forces, e.g., the
  body geometry of the line force model (`FrameVector<Body>`/`FramePoint<Body>`), the world
  snapshot (`FramePoint<World>`), the dynamic wake points, the felt velocities, the frozen wake
  after the conversion to the body frame, the forces and the results; and the signatures of the
  functions between modules, e.g., the felt-velocity function, the solver input, the wake update
  and the conversion of the frozen wake.
- Not typed: the numerical kernels (induced velocity from vortex lines and panels, the sectional
  models, linear algebra, the general geometry helpers in stormath). They always work within a
  single frame, so typing them gives little. They keep plain `SpatialVector`, and the typed callers
  use `.raw()`/`from_raw` at the call, or the kernel gets a thin generic wrapper
  (`fn f<F: Frame>(...) -> FrameVector<F>`) where that is simpler.
- The errors that this level is meant to catch are the kind that have actually occurred, where a
  value from one frame was passed to code that expected another: e.g., body-frame forces projected
  onto the world-frame CFD grid in the actuator line, and the dot product of a global velocity with
  a body-frame force in the loading optimization.
- Edge cases, e.g., whether `SpanLine` should be generic over the frame, or whether the world
  snapshot only stores typed points, are decided during the implementation.

**This decision can be revisited.** If the typing gives more noise than safety in some part of the
code (e.g., many `.raw()`/`from_raw` calls in a hot loop or in code that only works in one frame),
the line can be moved towards level 1 there. If a frame error is found in code that is not typed,
the line can be moved towards level 3 there. Such changes should be noted in this plan, with the
reason.

**Naming (decided):** `SpatialVector` is kept unchanged as the raw, untyped storage type: its broad
meaning (anything spatial, no frame) is the right description of the layer below the typed
wrappers. Renaming it (e.g., to `Vec3`) would touch more than 2000 uses across the workspace, with
no relation to the goal of this update, and would make the comparison against the reference
results harder to review. The typed names are prefixed with `Frame` so that they show the relation
to `SpatialVector` and do not clash with other names (a bare `Vector` would clash with glob imports
and be easy to confuse with `Vec` or the vectors in the matrix and solver code):

| Layer | Type | Meaning |
|---|---|---|
| Raw storage | `SpatialVector` | three components, no frame, point or vector |
| Typed | `FrameVector<F>`, `FramePoint<F>` | a vector or point in frame `F` |
| Between frames | `RigidTransform<From, To>` | the only way to convert between frames |
| Velocities | `RigidBodyVelocity<F>` | linear and angular velocity, with components in `F` |
| stormbird alias | `Pose = RigidTransform<Body, World>` | the pose of the body |

**Limitation of frame typing:** the types protect which *axes* a vector is expressed in, not what
a motion is measured *relative to*. Converting a velocity between frames that move relative to
each other needs `v + ω × r`, not only a rotation, which the types can not enforce. The single
felt-velocity function and `RigidBodyVelocity` are therefore still needed, and `RigidTransform`
should only offer the pure rotation for vectors, with documentation that this is not a velocity
transformation between moving frames.

**Inspiration from sguaba.** The crate [sguaba](https://github.com/helsing-ai/sguaba) (type-safe
coordinate systems in Rust, version 0.10 when this plan was written) has a similar but broader
scope, and can be used as inspiration during the implementation. It is **not** to be used as a
dependency. Ideas taken from it:

- separate types for points (`Coordinate<In>`) and vectors (`Vector<In>`), each tagged with the
  coordinate system,
- transforms typed with both systems (`RigidBodyTransform<From, To>`, `Rotation<From, To>`), where
  `inverse()` swaps the type parameters and composition checks the frame in the middle at compile
  time,
- a unit quaternion as the internal representation of rotations,
- builders for Euler/Tait-Bryan angles that make the order of the rotations explicit, which
  corresponds to the `RotationType` handling at the edge of our API.

Ideas from sguaba that are deliberately **not** taken:

- `unsafe` constructors as a marker for frame assertions (its documentation calls this a slight
  abuse of `unsafe`); we use explicitly named constructors and documentation instead,
- units through `uom`, the NED/ENU/FRD conventions, and the `system!` macro; our world frame is
  arbitrary and defined by the wind environment, so plain marker structs and one trait are enough,
- the non-standard operand order of `*` for transforms; we use explicit methods,
- the dependencies on nalgebra and uom; stormath stays free of them.

### Wake boundary

Both wake types stay in the world frame (symmetry plane, convection with the air, no numerical
drift from rotating-frame convection). The boundary is the frozen wake:

- A world-frame snapshot of the wing geometry (span points, control points, chord vectors) is built
  from the body geometry and the pose once per time step, in one place. It is used by the wakes,
  the freestream points and the exports.
- The frozen wake is built in the world frame as today, and its induced-velocity matrix and fixed
  induced velocities are rotated to the body frame once per time step. The solver then works only
  in the body frame.
- The shedding direction of the first wake panels uses the felt velocity rotated to the world frame.
- `induced_velocities` on the simulation keeps taking and returning world-frame values.

### Wing rotation axis and wing angle motion

**Today:** the axis of the local wing angle is computed on the fly from the direction of the first
span line (`LineForceModel::wing_rotation_axis`), and the wing angle only rotates the chord vectors
around this direction. There is no rotation point, and the span lines are not moved. This is only
correct for straight wings rotated around their own span.

**New: explicit, stored rotation axis.**

- The line force model stores a rotation axis per wing, e.g., a `WingRotationAxis { point,
  direction }` in the body frame (before any wing angle is applied), with a normalized direction.
- `WingBuilder` gets an optional field for it (e.g., `rotation_axis: Option<WingRotationAxisBuilder>`
  with `point` and `direction`). When it is not given, the default is the start point of the first
  span line and the direction of the first span line, including the sign, so that existing setups
  with straight wings give identical results and the positive direction of the wing angles is
  unchanged.
- The builder validates the input: a direction of zero length is an error. A rotation axis that is
  far from the wing is allowed, but documented.
- `wing_rotation_axis` and `wing_rotation_data` return the stored axis instead of computing it.
- The axis is only set through the builder, and can not be changed after the model is built. No
  setter is added to the line force model or the interfaces (Python, C, FMU).
- The same field is added to the wing builder in stormbird_setup, and documented in the book
  (`building_line_model.md` and `move_line_models.md`).

**New: the wing angle rotates the whole wing.**

- The wing angle rotates the span lines, control points and chord vectors around the stored axis,
  i.e., the body geometry of the wing is the reference geometry rotated by the wing angle. For the
  default axis and a straight wing, the span lines lie on the axis and do not move, so the results
  are identical to today.
- **Deliberate change for non-straight wings (bug fix).** Today, a wing that is not straight
  (e.g., kinked or curved) with a non-zero wing angle only gets its chords rotated, while the span
  lines stay in place. This is physically inconsistent, as a real wing that is turned moves its
  whole span. With the new design, the same input also rotates the span lines, so the results
  change. This is treated as a bug fix (see [Known bugs](#known-bugs-addressed-by-this-update)),
  done in its own commit with a test that shows the expected change. Only straight wings are
  tested and used today, so no existing tested setup is affected.
- The wing angle rate (only from the finite difference in the tracker, see
  [Motion input](#motion-input)) adds `ω_k a_k × (x_B − p_k)` to
  the motion velocity, and is included in the acceleration for added mass. For a straight wing with
  the default axis, the contribution is zero at the control points.

**Other code that uses the first span line as the axis of the wing** (decided):

- The apparent wind direction measured for the controller
  (`apparent_wind_direction_from_velocity_and_line_force_model` in `wind/environment.rs`) is
  measured **around the stored wing rotation axis**, relative to the non-rotated chord of the first
  line element, with both the chord and the velocity projected onto the plane normal to the axis.
  Today it is measured around the first span line, so the default axis gives identical results,
  including the sign convention (the separate known issue with the sign of the apparent wind
  direction is not changed by this). The measurement is done in the body frame, so the chord is no
  longer transformed with the rigid body motion.
- The gyroscopic moments keep using the **span direction** as the spin axis of the rotor, as the
  spin axis is a property of the rotor and not of how the wing is turned. The angular velocity in
  the gyroscopic moments is the body angular velocity `ω_B` only, **without** the wing angle rate
  `ω_k a_k`: the gyroscopic moment is a rotor sail feature, and wing angles are not relevant for
  rotor sails.
- The angle of attack keeps using the span direction of each line element.

### Results and outputs

- `SimulationResult` is always in the body frame and contains the pose, the body velocities and
  the reference frame velocity, so that it can be converted. The pose is stored as a quaternion,
  and the Euler angles (with the `rotation_type` of the model) are given next to it for
  readability.
- `SimulationResult::to_world()` (and the same in Python) converts forces `R F`, moments
  `R M + t × R F` (about the world origin, matching the current `Global` output), control points
  and velocities.
- `output_coordinate_system` is removed from the line force model builder, together with
  `CoordinateSystem` in `SectionalForcesInput` and `SectionalForces`.
- The FMU always outputs forces and moments in the body frame, with moments about the body origin.
  There is no option for world-frame outputs, as the intended use cases of the FMU always need
  body-frame forces. FMU setups that currently use the default `Global` output will get different
  outputs when there is rotation, which must be stated clearly in the change log and the FMU
  chapter of the book.
- VTK exports of the wakes stay in the world (reference) frame, as today. stormbird has no export
  of the sail geometry; if stormflow or the interfaces export it, they use the world snapshot.

### Wind and ship directions

Decided:

- `zero_direction_vector` (together with `wind_rotation_axis` and `up_direction`) defines the
  direction of the wind, and is a **world-frame** axis.
- `thrust_direction` in the complete sail model is a **body-frame** axis, as the thrust direction
  follows the heading of the ship. The thrust is computed from the body-frame forces directly, and
  the ship velocity along the thrust direction from the body-frame velocity, which fixes the frame
  mix in the loading optimization.

Today `zero_direction_vector` also has two roles that are really ship directions, and that are
only the same as the wind reference while the pose is the identity:

1. The direction of the scalar ship velocity in the complete sail model:
   `ship_velocity_vector = −ship_velocity · zero_direction_vector`.
2. The reference of the apparent wind direction used to look up the inflow corrections
   (`apparent_wind_direction_from_condition_and_linear_velocity` and
   `apparent_wind_direction_from_velocity_based_on_rotation_axis` in `wind/environment.rs`).
   The corrections describe the disturbance from the ship, so the direction must be measured
   relative to the ship, i.e., in the body frame.

Decided: these two roles get explicit body-frame definitions, with defaults that give identical
results to today for the identity pose:

- the scalar ship velocity is along the body-frame `thrust_direction` (default `(−1, 0, 0)`, which
  is today's `−zero_direction_vector`), and becomes a reference frame velocity through the pose,
  `U_ref = R (U_ship · thrust_direction)` with `thrust_direction` normalized. This gives the same
  ship velocity vector as today (`−U_ship · zero_direction_vector`) for the identity pose and the
  default values,
- the inflow corrections get their own body-frame reference direction and rotation axis (defaults
  `(1, 0, 0)` and `(0, 0, −1)`, i.e., today's defaults of the wind environment), and the apparent
  wind direction for the lookup is measured from the body-frame felt velocity.

Using the same field for a world and a body axis would hide errors whenever the pose is the
identity, which is the case for all current tests, so the roles should not share a field.

### Actuator line

Moving wings in a static CFD mesh is **not** implemented in this update, and moving meshes are out
of scope. The actuator line has no `set_motion` (or other motion input): the sails are at rest at
the fixed pose from the builder, which places them in the CFD domain (revised in
[Step 10 decisions](#step-10-decisions): a pose from the builder that is not the identity is
allowed). The code is still structured so
that moving wings later only need the motion input and an update of the affected cells:

- the sampled CFD velocities are converted from world to body (identity for now) before use,
- the forces to project are converted from body to world as the last step, which also removes the
  issue with body-fixed output in the actuator line.

## What changes

### stormath

- [x] New `Quaternion` (unit quaternion) rotation type, the canonical representation of rotations:
  conversion from and to Euler angles for all `RotationType` variants, composition, inverse,
  renormalization, and conversion to and from rotation vectors (exp/log map). The log map uses the
  sign convention with a non-negative scalar part, so that `q` and `−q` give the same rotation
  vector, and is robust for all angles up to π. Comparisons and tests must account for `q` and `−q`
  being the same rotation.
- [x] New fixed-size 3×3 rotation matrix type (the existing `Matrix<T>` is dynamically sized), used
  for fast transformation of many vectors. Computed from the quaternion, not stored as state.
- [x] (Step 11; done in `plans/simulation_mode.md`, step 1g part 4, as `Quaternion::average`.) Averaging of rotations with
  quaternions, for the moving average filter of the FMU (replaces the averaging of unwrapped Euler
  angles, see the FMU item below).
- [x] New `frame` module with the `Frame` trait, `FrameVector<F>`, `FramePoint<F>` (with
  `#[repr(transparent)]`), their arithmetic, `.raw()`/`from_raw`, and zero-copy slice conversion,
  see [Typed frames](#typed-frames).
- [x] New `RigidTransform<From, To>` (unit quaternion + translation), with a method that returns
  the rotation matrix. The hot loops (world snapshot, rotation of the frozen wake) compute the
  matrix once per time step and use it for all vectors. Typed `apply`, `inverse` and composition,
  and named constructors from Euler angles and quaternions.
- [x] New `RigidBodyVelocity<F>` type (linear + angular), with the velocity at a point.
- [x] Angular velocity from two poses via the log map of the relative rotation, giving the body
  angular velocity directly. Fixes the sign bug close to π, tested with signed axes.
- [x] Non-uniform second-order backward difference in `finite_difference.rs`.
- [x] Remove `RigidBodyMotion` and the Euler-angle-specific helpers that are no longer needed
  (`rigid_body_motion.rs`, `spatial_vector/transformations.rs`). Breaking change; add to the
  unreleased change log entry. The end state is listed in [Step 9 end state](#step-9-end-state).
  (Done in step 1: `translate`, `rotate_xyz`, `rotate_around_point` removed,
  `rotated_system_axes` made private, `RotationType` moved to `stormath::rotation` with a
  temporary re-export. Step 9: the rest, see [Step 9 progress](#step-9-progress).)

### stormbird

- `common_utils`
  - [x] New frames module: the `Body` and `World` marker types and the `Pose` alias, using the
    stormath `frame` module.
  - [x] `forces_and_moments.rs`: remove `CoordinateSystem`, moments always about the body origin.
  - [x] `flow_derivatives.rs`: replaced by the kinematics tracker, which stores the history of the
    total felt velocity (including induced velocities) as world-axis vectors (definition A).
  - [x] `results/simulation.rs`: body-frame results, `to_world()`, simplified
    `felt_velocity_minus_rotational_motion` helpers (used by the controller measurements).
    (Step 5: body-frame results and `to_world()`; step 6: the helpers only take body-frame
    results.)
- `line_force_model`
  - [x] `mod.rs`, `data_update.rs`, `data_access.rs`: body geometry (reference geometry rotated by
    the wing angles around the stored axes) replaces `*_local`/`*_global`; the world snapshot is
    built by one function; remove the motion setters and `update_global_data_representations`.
    (Step 3: body geometry and world snapshot done. The motion setters and
    `update_global_data_representations` are removed in step 4, and the span lines are rotated by
    the wing angle in step 7.)
  - [x] `mod.rs`, `data_access.rs`: stored rotation axis per wing; `wing_rotation_axis` and
    `wing_rotation_data` return the stored value.
  - [x] `builder/single_wing.rs`: optional rotation axis (point and direction) with the default from
    the first span line, and validation.
  - [x] `builder/mod.rs`: remove `output_coordinate_system`; the initial pose (translation,
    rotation and `rotation_type`) stays in the builder, and is the pose used until motion is set.
  - [x] `force_calculations.rs`: one felt-velocity function; remove all `match
    output_coordinate_system` blocks; added-mass force from the acceleration of definition A,
    rotated to the body frame (see [Flow acceleration for added mass](#flow-acceleration-for-added-mass)).
  - [x] `added_mass.rs`: use the chord projected into the section plane (known bug, same code).
- `lifting_line`
  - [x] `simulation.rs`: motion input, tracker, world snapshot, explicit step ordering; current
    reference frame velocity as persistent state, with the initial value in the simulation builder.
  - [x] `solvers/iterative.rs`, `solvers/linearized.rs`: body frame only, remove the
    `CoordinateSystem::Global` arguments.
  - [x] `wake/*`, `frozen_wake`: world snapshot as input, frozen wake rotated to the body frame;
    align freestream samples with the points they advance (known bug).
  - [x] `complete_sail_model`: ship velocity through the reference frame velocity; corrections on
    the felt velocity; steady-state calls bypass the tracker; `thrust_direction` in the body frame.
    (Step 8; the steady-state calls are the steady mode of `plans/simulation_mode.md` since then.)
- `wind/environment.rs`
  - [x] Wind field stays world frame. `zero_direction_vector`, `wind_rotation_axis`,
    `up_direction` and the water plane height are world-frame quantities that define the wind
    (decided).
  - [x] (Step 8.) Separate the two ship-related roles of `zero_direction_vector`: the scalar ship velocity
    along the body-frame `thrust_direction`, and a body-frame reference direction and rotation
    axis for the inflow corrections, see [Wind and ship directions](#wind-and-ship-directions).
- `controller`
  - [x] (Step 8.) Inputs from the body-frame felt velocity; the freestream-based path uses the same felt
    velocity function as the solver.
- `actuator_line`
  - [x] Identity pose built in (step 10: a fixed pose from the builder, see
    [Step 10 decisions](#step-10-decisions)) (no motion input on the actuator line), explicit world-to-body and
    body-to-world conversions at the boundaries.

### Interfaces, stormflow and docs

- [x] pystormbird: replace the motion setters with the motion input; results conversion helpers.
  (Done: `set_motion`, `to_world()`, and, 2026-12-23, `SimulationResult.motion` as a new
  `AppliedMotion` class and `SimulationResult.time`, see step 11.)
- [x] cstormbird (and `cstormbird.h`): same, replacing the seven motion functions. (The `motion`
  field of the result has the `simulation_result_motion_*` functions, 2026-12-23, see step 11.)
- [x] FMU: **moved to `plans/simulation_mode.md`, step 1g, with a simplified design** (done,
  2026-12-18; 1g part 5 brought back the heave and removed `use_motion_velocity`, see its item 25) (2026-12-13,
  see its Step 1 decisions, item 23): body-fixed inputs only, no translation inputs, the linear
  velocity always as the reference frame velocity (its horizontal part), `use_motion_velocity`
  kept, body-frame outputs, the angular consistency residual, and the quaternion averaging. The
  text below is the original plan, kept for reference.
  Original: map inputs to the motion input. The motion velocity inputs are in the body frame by
  default, i.e., (u, v, w) and (p, q, r): the default of `motion_velocity_in_body_fixed_frame`
  changes from `false` to `true` (also in stormbird_setup), and the change of default is stated
  clearly in the change log and the FMU chapter, as setups that rely on the old default change
  meaning without an error.
  - Mapping of the FMU motion inputs to `MotionInput` in every time step (`update_motion` in the
    FMU), keeping today's logic:

    | FMU state / parameters | `body_velocity` |
    |---|---|
    | first time step (motion not initialized, also after a model switch without carried-over motion), or `steady_state` | `Static` |
    | `use_motion_velocity = false` | `FiniteDifference` |
    | `use_motion_velocity = true` | `Given`, with the frame from `motion_velocity_in_body_fixed_frame` |

    The pose is always the translation and rotation inputs, with the `RotationType` of the model.
    The first-step `Static` is FMU behaviour, as today (a ship far from the origin or with a heading
    would otherwise get a large velocity), and is independent of the builder-pose rule of the
    simulation. With `steady_state`, the complete sail model's steady-state calls are used, which
    bypass the tracker, as today.
  - Replace `use_motion_velocity_linear_as_freestream` with a clearly named parameter for how the
    reference frame velocity is set, e.g., zero (default) or equal to the linear motion velocity
    input (converted to world axes with the current pose when given in the body frame), in which
    case the documentation must state that the translation input must not contain the same motion.
    This reproduces today's behaviour, which is only valid with zero translation (as documented
    today): with `use_motion_velocity = true`, the given linear velocity is the total velocity and
    equals the reference frame velocity; with `false`, the finite difference of the (zero)
    translation plus `U_ref` gives the same. A non-zero translation in this mode shows up in the
    motion consistency residual.
  - Output the motion consistency residual.
  - Outputs always in the body frame (no output-frame option).
  - Model switch: carry over only the previous body pose and the reference frame velocity to the
    fresh model (same `RotationType` only, as today), see
    [One owner of time history](#one-owner-of-time-history). The existing test
    `switching_gives_the_same_result_as_a_fresh_start` must still pass.
  - Moving average filter on the new inputs, with the rotations averaged as quaternions.
  - Check the FMU tests that depend on the output coordinate system.
- [x] (Step 8, see [Step 8 decisions](#step-8-decisions).) stormbird_setup: the inflow-correction
  tools (`InflowCorrectionsSingleDirection
  .from_simulation_result` and the tuning from measured forces) must use the body-frame reference
  direction of the corrections and the ship velocity along `thrust_direction`, instead of
  `zero_direction_vector`; add the new reference direction and axis to the corrections setup.
- [x] stormbird_setup: remove `output_coordinate_system` (done in step 6), add the optional wing
  rotation axis to the wing builder (done in step 3, decided with the user as it is small), update
  FMU setup (done in `plans/simulation_mode.md`, 1e–1g), and update the result classes to the new
  `SimulationResult` format (pose as quaternion and Euler angles, body velocities, reference frame
  velocity, consistency residual, no coordinate system), with the `to_world()` helper. **Found in
  the review of 2026-12-23:** stormbird_setup has no result classes (results are read with
  pystormbird's `SimulationResult`, which has `to_world()`), so there is nothing to update. Closed
  with the user, 2026-12-23 (see step 11).
- [x] stormflow and the OpenFOAM interface: check that nothing changes with the identity pose.
  Done 2026-12-23: identical results with the identity pose, round-off with a rotated builder
  pose; see step 11.
- [ ] Book: **moved to `plans/book_v0.15.0_updates.md`** (2026-12-23), which tracks all book
  updates of 0.15.0, including the notes from the steps of this plan. Done after the other work.
- [x] Change logs (stormath, stormbird, interfaces): final review of the unreleased entries, which
  are filled in during each step (see [Before starting a step](#before-starting-a-step)). Done
  2026-12-23, see step 12; read them again if more changes are made before the release.
- [x] `known_missing_features_and_minor_bugs.md` (2026-12-23, see step 12): remove the items that are fixed, and add the
  limitations of the added-mass model (rotation coupling terms for foils, Froude–Krylov term for
  fluid acceleration, rotation components not around the span), see
  [Flow acceleration for added mass](#flow-acceleration-for-added-mass).

## Where the code should become simpler

- `force_calculations.rs` and `forces_and_moments.rs`: all `match CoordinateSystem` blocks go
  away, together with the transformation of the force input to the output frame.
- The solvers and the controller: no coordinate system arguments.
- The body geometry only changes when the wing angles change, so the force path no longer depends
  on a cache that must be updated after every motion change.
- One felt-velocity function replaces the separate versions in the solver, the wakes, the
  complete sail model, the controller and the FMU checks.
- The motion setter variants disappear from `LineForceModel`, pystormbird, cstormbird and the FMU,
  and the order of calls no longer matters.
- The complete sail model: the `_with_ship_velocity_vector` variants and the special handling of
  sail motion in `freestream_velocity_internal` collapse into the reference frame velocity.
- Apparent wind direction and inflow corrections: measured relative to the ship directly, without
  transforming the chord with the rigid body motion.
- FMU model switching: carry over the previous pose with one method, instead of copying
  `RigidBodyMotion` and calling `update_global_data_representations`.

## Where challenges are expected

1. **The world/body boundary in the wakes.** The world snapshot, the frozen wake rotation, the
   shedding direction and the symmetry plane must all refer to the pose at the same instant. Errors
   here only show up with rotation, so they must be tested with rotating cases.
2. **Reference frame velocity and consistency of the input.** If the pose and the velocities do not
   describe the same motion (e.g., surge given as velocity, fixed translation, and no reference frame
   velocity), the forces are right but the wake is wrong. This is the most likely user error left,
   and needs clear documentation. The motion consistency residual in the result makes it visible.
   It is reported in physical units without a fixed limit, so tests and users must judge it
   against the scale of each case (see the definition in
   [Reference frame velocity](#reference-frame-velocity)).
3. **Added-mass acceleration in a rotating frame.** Decided to keep the current definition (A),
   see [Flow acceleration for added mass](#flow-acceleration-for-added-mass). The challenge is to
   implement it without falling into the naive body-frame derivative (B), which misses `ω × u`
   and looks natural in a body-frame code base. Covered by the steady-turn test.
4. **Wing angle rates from the controller.** The controller changes the wing angles in steps, which
   gives large rates in a single time step for wings that are not straight (or rotated around an
   axis away from the span), and therefore spikes in velocity and added mass. Decided: the rate
   limiting stays in the controller (`max_local_wing_angle_change_rate`), and no extra smoothing
   is added in the motion code. Without a rate limit, spikes are accepted, as the effect is small
   in practice (most wings are straight, and most controllers use a rate limit). To be documented
   in the book (controller and motion chapters):
   - the spikes only occur for wings that are not straight or have an offset rotation axis,
   - the rate limit uses the time since the last controller update, so with
     `time_steps_between_updates = N > 1`, the change allowed over N time steps is applied in one
     time step. The finite-difference rate is then up to N times the limit in that step, and zero
     in the next N − 1 steps. The motion is right on average, but applied in bursts. With the
     default of one time step between updates, the rate never exceeds the limit.

   The finite difference of the wing angles in the tracker must use the unwrapped difference
   across ±π, consistent with `limit_angle` in the controller: a change from 179° to −179° is
   +2°, not −358°. This needs a test.
5. **Moment reference point.** Body moments are about the body origin, while the current global
   moments are about the world origin. The world conversion must include `t × F`, and users of the
   current global output must be told.
6. **Euler angles and angular velocity conventions.** Body vs world angular velocity, the
   conversion of Euler angles for all `RotationType` variants, and the FMU moving-average filter on
   angles must all be consistent with the new rotation type.
7. **Separating refactoring from bug fixes.** Several known bugs are in the same code. Changes in
   results must be attributable to a specific fix, so the order of the steps matters.
8. **Wind environment conventions.** `zero_direction_vector`, `up_direction` and the water plane are
   world quantities, while the ship direction is a body quantity. With the identity pose they are the
   same, which hides mistakes; tests must use rotated poses.
9. **Breaking changes in all interfaces.** Python, C, FMU, stormbird_setup and the book must all be
   updated together, and existing setup files with `output_coordinate_system` must give an
   error (a normal serde error is enough, see [Step 6 decisions](#step-6-decisions)).

## Known bugs addressed by this update

Each bug fix that changes results is done in its own commit, in the step where the affected code
is rewritten (see [Steps](#steps)), with a test that shows the expected change. The rest of the
step must still reproduce the reference results.

| # | Bug (from `known_missing_features_and_minor_bugs.md`, unless noted) | Fixed by | Step | Test that shows the change |
|---|---|---|---|---|
| 1 | Angular-velocity sign close to a half turn | log map of the relative rotation | 4 | constant rotation close to π, with signed axes, gives the exact angular velocity |
| 2 | Flow acceleration assumes a constant time step | tracker with time-step history | 4 | non-uniform time steps against an analytical acceleration |
| 3 | Dynamic-wake freestream samples refer to the old geometry (and, found in step 5, to the freestream of the previous time step, which matters with a time-varying `U_ref` or ship velocity in the freestream) | step ordering, world snapshot; freestream and induced parts of the wake velocity stored separately | 5 | height-varying wind with heave: wake points move with the wind at their own positions; a time-varying `U_ref` gives the same forces as the same motion given as translation |
| 4 | Added-mass decomposition for nonorthogonal chord and span | chord projected into the section plane | 5 | chord not orthogonal to the span, against an analytical force |
| 5 | Wing angle only rotates the chords, not the span lines (found during planning) | whole wing rotated around the stored axis | 7 | kinked wing with a wing angle, against analytical geometry |
| 6 | Inflow corrections depend on how ship motion is supplied | single felt velocity, corrections on the felt velocity | 8 | ship speed as apparent wind, as `U_ref`, and as pose change give the same forces |
| 7 | Controller freestream-based updates omit rigid-body sail motion | single felt velocity | 8 | freestream-based and result-based controller inputs agree with motion |
| 8 | Loading optimization mixes global velocity and body-fixed force | body frame only, `thrust_direction` in body frame | 8 | rotated pose and wind give the same optimal loading as the identity pose |
| 9 | Steady-state simulations retain added-mass history | steady-state calls bypass the tracker | 8 | repeated steady-state calls with added mass give the same result as a fresh model, and the tracker history is unchanged by a steady-state call |
| 10 | Actuator line body-fixed output | conversion to world as the last step | 10 | projected forces equal the world-frame forces |
| 11 | Inflow corrections looked up with the apparent wind direction relative to the world axes, not the ship, and the scalar ship velocity of the complete sail model along the world `−zero_direction_vector`, not the body `thrust_direction` (found in step 0: the decided design in [Wind and ship directions](#wind-and-ship-directions) changes the results whenever the pose is rotated) | body-frame reference direction for the corrections, ship velocity along the body `thrust_direction` | 8 | rotated pose and wind give the same corrected forces as the identity pose; reference case `bug11_corrections_with_heading_and_roll` |

Not a change in results, but also addressed: awkward motion definitions (this plan, steps 4 and
11).

## Verification

- **Reference results before any change (step 0).** Record results from the current code
  (forces, moments, circulation, angles of attack, felt velocity magnitudes) for a fixed set of
  cases, in both output coordinate systems:
  - finite difference motion, explicit global velocities and explicit body velocities,
  - ship velocity as freestream vs as translation,
  - roll with heading, pitch, yaw rate, and combined rotations for several `RotationType`s,
  - quasi-steady and dynamic wake, with and without symmetry plane,
  - added mass and gyroscopic moments turned on,
  - complete sail model with inflow corrections and controller, and the FMU.
- **Refactoring steps must reproduce the reference** (body output compared directly, global output
  through `to_world()`), to round-off. Every deviation must be traced to a listed bug fix, which is
  done in its own commit with a test that shows the expected change.
- **Reference harness (set up in step 0).** Designed so that the reference data does not depend on
  the API that is replaced:
  - *Cases as data.* Each case is a JSON file with the builder setup and a motion script per time
    step (time, translation, Euler angles and `RotationType`, velocities and the frame they are
    given in, reference frame velocity / ship velocity in the freestream, wing angles, wind). A small
    test adapter turns a case into API calls: the old setters in step 0, `set_motion` from step 4.
    Only the adapter is rewritten when the API changes; the case files and reference data are not
    touched.
  - *Neutral output format.* The reference outputs are stored in a small dedicated format (plain
    arrays per time step: forces, moments, circulation, angles of attack, felt velocities, in both
    the body and the global output), not as `SimulationResult` JSON, as that format changes in
    this update. The files are committed to the repository (e.g.,
    `stormbird/src/lifting_line/tests/reference_data/motion_rework/`).
  - *Generation.* An `#[ignore]` test generates the files. The commit it is run on is tagged (e.g.,
    `motion-rework-reference`), so the reference can always be regenerated from the old code.
  - *Tolerances* (starting values, settled in step 0): relative `1e-9` of the magnitude of each
    series in `f64`, with the solvers run to tight convergence in the reference cases, as the
    quaternion-based transforms change the order of the operations and the results will not be
    identical to the last bit. With `single_precision`, the comparison against the `f64` reference
    is a sanity check only, with a relative tolerance of about `1e-4`.
  - *Bug-fix commits* regenerate only the reference files that the fix affects, and record this in
    a small manifest (file → bug number in the table in
    [Known bugs](#known-bugs-addressed-by-this-update)), so that every change in results is visible
    in the diff.
  - *Size.* The cases are kept small (few sections, about 20–50 time steps), so that they run as
    part of `cargo test --release`.
  - *FMU and Python.* Reference outputs are made with the interfaces built from the tagged commit,
    stored in the same neutral format, and compared in step 11.
  - *Temporary.* The harness only checks that the rework preserves the results of the old code,
    and is removed (case files, adapter, reference data and manifest) in the last step. Kept as
    permanent snapshot tests, it would freeze today's numbers and have to be regenerated for every
    later deliberate change in results. The permanent protection comes from the analytical and
    invariance tests below. Before the harness is removed, it is checked that each kind of
    reference case is covered by at least one permanent test, and missing tests are added. The
    tagged commit keeps the harness available if it is needed again.
- **New invariance tests:**
  - the motion consistency residual, linear and angular: zero to round-off for the exact cases,
    second-order convergence for consistent oscillating input, and recovery of injected errors
    (missing reference frame velocity, motion counted twice, angular velocity in the wrong frame),
    see the test list in [Reference frame velocity](#reference-frame-velocity),
  - the same physical motion split differently between reference frame velocity and pose gives the
    same forces, for all three `BodyVelocityInput` variants (`Static` with `U_ref` gives the same
    felt velocity as the corresponding `Given` input),
  - ~~a reference frame velocity with a component normal to a symmetry plane gives an error~~
    (check removed 2026-12-18, see [Reference frame velocity](#reference-frame-velocity)),
  - rotating the whole setup (pose and wind) gives the same body-frame results, also with inflow
    corrections and the complete sail model (the ship velocity follows `thrust_direction` and the
    corrections are looked up relative to the ship),
  - finite-difference motion vs the corresponding explicit velocities,
  - a ship with constant velocity given only through the initial reference frame velocity in the
    builder (no `set_motion`, true wind as freestream) gives the same forces as the same case
    given as apparent wind with `U_ref = 0`, and the same dynamic wake relative to the ship,
  - a reference frame velocity set once with `Some` is kept in later steps with `None` and in steps
    without `set_motion`,
  - a time step without `set_motion` keeps the previous pose with zero motion velocity, and a
    following finite-difference step uses the last pose; repeated `set_motion` calls replace each
    other,
  - body vs world velocity input,
  - the default rotation axis gives identical geometry and results to today for straight wings,
    also for raked (straight but inclined) wings and multi-wing setups,
  - a kinked wing with a non-zero wing angle has its span lines rotated around the default axis
    (analytical geometry), which is the deliberate change from today,
  - an explicit rotation axis equal to the default gives identical results to leaving it out,
  - the first time step with `FiniteDifference` input is taken against the builder pose and the
    initial wing angles (as today), and a `Static` first step followed by `FiniteDifference` gives
    zero velocity in the first step and a finite difference against the `Static` pose in the second,
  - the wing angle rate from finite differences is correct across ±π (e.g., 179° to −179°
    gives +2°), and a controller with a rate limit and one time step between updates never gives
    a rate above the limit,
  - the controller's apparent wind direction is measured around the stored rotation axis (checked
    with an axis that differs from the span direction), while the gyroscopic moments follow the
    span,
  - an explicit axis away from the wing moves the span lines as expected (analytical geometry),
  - straight wing with a changing wing angle gives zero motion velocity at the control points; a
    curved wing, or a wing with an offset axis, rotating in still air matches the analytical
    velocity,
  - analytical added-mass and gyroscopic cases with rotation, including a rotor sail (`C_n = C_c`)
    in a steady turn in calm air (non-lifting: `F = −C m_ref (Ω × V_B)` with `V_B` the section
    velocity relative to the ground; lifting: `F = C m_ref (Ω × u_B)` with `u_B` the total felt
    velocity), as specified in
    [Flow acceleration for added mass](#flow-acceleration-for-added-mass) (this fails for the
    naive body-frame derivative), and a wing with a changing wing angle around an offset axis,
  - exact angular velocity for constant rotation, including close to π, with signed axes,
  - non-uniform time steps for the flow acceleration.
- Run the tests with `cargo test --release` in stormath and stormbird, also with
  `--features parallel` and `--features single_precision`, plus the interface tests.

## Steps

0. [x] Reference results and tests from the current code: case files, test adapter for the
   current API, neutral output format, generated reference data, tagged commit, and the
   tolerances (see the reference harness in [Verification](#verification)). Before the reference
   is generated, switch the interfaces to the local crates (see [Local dependencies](#local-dependencies)).
   Also add the steady-turn added-mass test (see
   [Flow acceleration for added mass](#flow-acceleration-for-added-mass)) against the current
   code: today's code uses definition A, so it should pass; if it does not, the problem is
   reported before the rework starts.
1. [x] stormath: quaternion, `frame` module (`FrameVector`, `FramePoint`, `RigidTransform`,
   `RigidBodyVelocity`), log-map angular velocity, non-uniform finite difference (the old types
   kept until step 9).
2. [x] stormbird frames module: `Body`, `World` and the `Pose` alias.
3. [x] Line force model: stored wing rotation axes with builder support (default identical to
   today, checked against the reference), body geometry, world snapshot.
4. [x] Motion input (including the reference frame velocity and the motion consistency
   residual), kinematics tracker, single felt-velocity function. Bug fixes 1 and 2.
5. [x] Solvers and force calculations in the body frame; frozen wake rotated; wakes on the world
   snapshot; body-frame results and `to_world()`, so that both the body and the global reference
   outputs can be checked from this step on. Check against the reference. Bug fixes 3 and 4.
6. [x] Removal of `output_coordinate_system` (builder, `CoordinateSystem` in the force input and
   output, and the remaining code paths), with an error for setup files that still contain it
   (a normal serde error is enough, see [Step 6 decisions](#step-6-decisions)). Check against the
   reference.
7. [x] Wing angle motion (new feature): the wing angle rotates the whole wing around the stored
   axis (bug fix 5, for non-straight wings), and the wing angle rate in the motion
   velocity. Until this step, the body geometry keeps today's behaviour (only chords rotated), so
   steps 3–6 and 8 can be checked against the reference. Done after step 8 (see
   [Order of steps 7–9](#order-of-steps-79)): the wing angle rate is then added in the single
   felt-velocity function, which the controller and the inflow corrections already use, and the
   wing rotation around the stored point and axis replaces the last production use of
   `rotate_around_axis` in `data_update.rs`.
8. [x] Complete sail model (ship velocity through the reference frame velocity), wind
   environment, inflow corrections, controller. Bug fixes 6–9.
9. [x] Remove the old stormath types (`RigidBodyMotion` and the Euler-angle helpers), so that
   there is one way to rotate, see [Step 9 end state](#step-9-end-state).
10. [x] Actuator line boundaries (identity pose). Bug fix 10.
11. [x] Interfaces: the remaining interface work that is not forced by an earlier API change,
    and the stormflow and OpenFOAM checks. (The FMU parts, including the FMU reference comparison
    and the FMU classes of stormbird_setup, moved to `plans/simulation_mode.md`, step 1g, and are
    done. The Python reference comparison has been run in every step since step 4, and needs no
    separate work.) Left, as found in the review of 2026-12-23:
    - [x] The `motion` field of `SimulationResult` in pystormbird and cstormbird (decided with the
      user and done 2026-12-23). pystormbird: a new `AppliedMotion` class, from
      `SimulationResult.motion`, with read-only properties `translation`, `rotation` (quaternion
      `[w, x, y, z]`), `euler_angles`, `rotation_type` (e.g. `"XYZ"`), `velocity_linear` and
      `velocity_angular` (body axes), `reference_frame_velocity` (world axes),
      `consistency_residual_linear` and `consistency_residual_angular` (body axes) and
      `wing_angle_rates`, and the methods `velocity_linear_world()` and `velocity_angular_world()`;
      also the new `SimulationResult.time`; with `.pyi` stubs. cstormbird: the
      `simulation_result_motion_*` functions for the same values (no rotation type; the rotation as
      4 doubles, w, x, y, z), with the test `result_contains_the_applied_motion`. Checked: the
      cstormbird tests, the Python reference (22 cases match), a Python check of all the values
      against the input to `set_motion`, and `stubtest` (no errors for the new stubs; the run needs
      `disable_error_code = override` with mypy 2.4, because of the existing `__dict__` stubs, and
      reports `@final`/`@disjoint_base` for every pyclass).
    - [x] stormbird_setup result classes: none exist (results are read with pystormbird's
      `SimulationResult`, or as raw dicts with the unchanged keys `time`, `wing_indices`,
      `ctrl_points` and `force_input`), so the item is closed (decided with the user, 2026-12-23).
    - [x] The stormflow and OpenFOAM check (done 2026-12-23): stormflow at HEAD (`0bff72d`) and at
      the tag `motion-rework-reference` (in a separate worktree) was run on
      `examples/single_wing_lift_test/single_wing_positive_cl.json` for 3 s of simulated time, with a
      small program that records the world-frame forces, moments and circulation of the actuator line
      in each time step. With the identity pose, all 68 time steps are bit-identical. With a rotated
      and translated builder pose (yaw 0.3 rad, translation (5, −3, 0)), the first step differs by
      `5e-8` of the force scale, i.e., the round-off of single precision (stormflow always uses
      `single_precision`), from the pose computed with a quaternion instead of the Euler angles (step
      3), and the difference grows to `1.4e-4` over 74 steps, as the CFD solution amplifies it. The
      OpenFOAM interface (`cpp_actuator_line`) can not be run here, but its only changes since the
      tag are the renames `span_lines_global` → `world_geometry.span_lines` and
      `update_global_data_representations` → `update_body_geometry`, with the same meaning, and the
      rest goes through the same `ActuatorLine` functions as stormflow.
12. [ ] Change logs, known-bugs list, and the removal of the reference harness. (The book was part
    of this step until 2026-12-23; it is now tracked in `plans/book_v0.15.0_updates.md`.)
    - [x] Change logs: final review of the unreleased entries (see
      [Interfaces, stormflow and docs](#interfaces-stormflow-and-docs)), 2026-12-23. Fixed: the
      "Main goal" heading of the stormbird entry (`##` → `###`); the bug 9 entry (a steady-state call
      can no longer change a time-domain simulation, as it only exists in the steady mode) and the
      description of its test; the new test of a constant ship velocity; the dynamic FMU entries
      that described `use_motion_velocity_linear_as_freestream`, the steady state mode and finite
      differences of the motion, which are removed in the same version (the two bug fixes of the old
      steady state mode moved to the change log of the steady FMU, which replaces it); the solver
      defaults per mode in pystormbird and cstormbird, which change the results of setups that rely
      on them (only the FMU log had it); and two formatting slips (pystormbird had both "Changes"
      and "Other changes", stormbird_setup a blank line in a list). The other entries were checked
      against the code, and are consistent. Read them again if more changes are made before the
      release.
    - [x] `known_missing_features_and_minor_bugs.md` (2026-12-23): the fixed items are removed (bugs
      1–4 and 6–10 of the [bug table](#known-bugs-addressed-by-this-update), "Awkward motion
      definitions", and, for `plans/simulation_mode.md`, "No explicit separation between steady and
      dynamic simulations"; the "Actuator line" section is gone with bug 10), the limitations of the
      added-mass model are added (see
      [Flow acceleration for added mass](#flow-acceleration-for-added-mass)), and the item about the
      sign of the apparent wind direction is updated (the controller measures around the stored
      wing rotation axis, the corrections around their own `rotation_axis`). The open point from
      step 7, that the result helpers `felt_*_velocity_minus_rotational_motion` do not remove the
      wing angle term, is added to the list ("Controller measurements from the result include the
      wing's own rotation velocity"), decided with the user: to be fixed later.
    - [x] Check that each kind of reference case is covered by a permanent test (see
      [Verification](#verification)), and add the missing tests. Done 2026-12-23: the missing test
      is `constant_ship_velocity_from_the_builder_equals_the_apparent_wind` in
      `lifting_line/tests/wake_convection.rs` (forces, circulation and dynamic wake points to
      `1e-9`; checked to fail when the apparent wind uses 90 % of the ship velocity). Found in the
      review: no permanent test for a ship with constant velocity given only through the
      initial reference frame velocity in the builder (no `set_motion`, true wind as the
      freestream), against the same case as apparent wind with `U_ref = 0` (same forces, and the
      same dynamic wake relative to the ship); today only the reference case
      `dyn_ship_velocity_as_reference_frame` covers it. The other verification items have
      permanent tests (`lifting_line/tests/motion_input.rs`, `wake_convection.rs`,
      `body_frame_results.rs`, `inflow_corrections.rs`, `wing_angle_motion.rs`,
      `added_mass_steady_turn.rs`, `line_force_model/tests/motion.rs` and the tracker tests).
    - [ ] Remove the reference harness (the last item, when the user is happy with the rest of
      0.15.0, as the harness checks that later changes do not change the results): the stormbird harness (`stormbird/src/lifting_line/tests/motion_rework_reference/`
      and `stormbird/src/lifting_line/tests/reference_data/motion_rework/`), the two FMU copies (`src/motion_rework_reference.rs`
      and `reference_data/motion_rework/` in `stormbird_lifting_line_steady` and
      `stormbird_lifting_line_dynamic`), and the Python reference
      (`interfaces/pystormbird/reference_data/motion_rework/`). The tag
      `motion-rework-reference` keeps them available.

#### Order of steps 7–9

Decided with the user (2026-12-08, after step 6): the steps keep their numbers (they are referred to
by number in the bug table, the harness READMEs, the manifests, `NOTE`s in the code and the change
logs), but are **done in the order 8 → 7 → 9**. Reasons:

- Steps 7 and 8 are independent for the reference: step 7 only changes results for wings that are
  not straight or have an offset axis (`bug5_kinked_wing_with_wing_angle`), and the cases of step 8
  all have straight wings with the default axis, where the wing angle rate is zero at the control
  points.
- Step 8 completes the core design (ship velocity as `U_ref`, corrections and controller on the
  single felt velocity, `thrust_direction` in the body frame) and removes the temporary code from
  steps 4–6 (`time_step` argument of item 18, the `ShipVelocityInFreestream` adapter mapping, the
  `NOTE`s in the loading optimization and `ControllerInput::new_from_velocity`). It is the larger
  and more user-visible step.
- After step 8, step 7 adds the wing angle rate in one place (the felt-velocity function), and all
  users get it.
- Step 9 stays last: two of the three remaining production uses of `rotate_around_axis` are in code
  that step 8 rewrites (`wind/environment.rs`, `wind/inflow_corrections.rs`), and the third in code
  that step 7 rewrites (`line_force_model/data_update.rs`). The old Euler angle functions are also
  still useful as independent references in the tests while steps 7 and 8 change results.

Rules for all steps:

- **Results:** a change in results compared with the reference is only allowed as a bug fix from
  the table in [Known bugs addressed by this update](#known-bugs-addressed-by-this-update), in its
  own commit within the step given there, with a test that shows the expected change. The
  restructuring in the rest of the step must reproduce the reference. A new change in results that
  is found during the implementation is added to the table before it is fixed.
- **Everything compiles after every step.** A step that changes or removes a public API (e.g., the
  motion setters in step 4, `CoordinateSystem` in steps 5–6, `RigidBodyMotion` in step 9) also
  updates the interfaces that use it (pystormbird, cstormbird and `cstormbird.h`, the FMU and its
  utilities, `cpp_actuator_line`, stormflow), so that all crates compile and their tests pass at
  the end of the step. There are no deprecated shims and no period where the interfaces are
  broken. Step 11 only contains the interface work that is not forced by an earlier change.
- **Finishing a step:** run the tests listed in [Verification](#verification) for all affected
  crates, update the checkboxes in this plan (`[x]` for the step and the items in
  [What changes](#what-changes) that are done) and the *Current state* line at the top, and note
  any decision that was made or revisited during the step, with the reason.

### Step 0 progress

Task list for step 0, updated as the work is done, so that a new session can continue from here.

- [x] Local path dependencies in the interface crates (see [Local dependencies](#local-dependencies)).
  `pystormflow` also got a path to the local `stormflow`, as it otherwise pulls in the published
  stormbird next to the local one and does not compile. All interface crates pass `cargo check
  --tests`.
- [x] Case format, case generator and case files: 26 cases in
  `stormbird/src/lifting_line/tests/reference_data/motion_rework/cases/`, generated by
  `generate_cases.py` in the same folder (plain Python, no packages). The case files use the
  semantics of the new `MotionInput` (pose, `Static`/`FiniteDifference`/`Given`, persistent
  reference frame velocity, steps without motion), so they do not change with the API.
- [x] Test adapter for the current API, neutral output format, comparison with tolerances:
  `stormbird/src/lifting_line/tests/motion_rework_reference/` (`case.rs`, `adapter.rs`,
  `output.rs`, `mod.rs`). Only `adapter.rs` is rewritten when the API changes.
- [x] Generated reference data (stormbird) and manifest.
- [x] Steady-turn added-mass test against the current code:
  `stormbird/src/lifting_line/tests/added_mass_steady_turn.rs` (permanent test; uses the old motion
  API and must be moved to the new motion input in step 4). **Passes**: the current code uses
  definition A, and the relative error is exactly the predicted `(Ω h)² / 3 = 3.3e-7`, both
  non-lifting and lifting, in both output coordinate systems. The tolerance is twice this estimate.
- [x] FMU reference outputs: 8 cases in
  `interfaces/fmus/stormbird_lifting_line/reference_data/motion_rework/` (cases, reference,
  manifest, README, generator), harness in `interfaces/fmus/stormbird_lifting_line/src/motion_rework_reference.rs`
  (drives the FMU struct directly, as the other FMU tests). Checked to be well-conditioned with
  an ignored perturbation test.
- [x] Python (pystormbird) reference outputs: `interfaces/pystormbird/reference_data/motion_rework/`
  (`run_reference.py` with modes `generate`/`compare`, reference, manifest, README). It reads the
  stormbird case files and runs the 22 cases that pystormbird supports (all `Simulation` cases, and
  the complete sail model cases without motion, as the Python `CompleteSailModel` has no motion
  setters). At generation, the outputs agreed with the stormbird reference within `1e-9` relative
  on every common series. pystormbird must be built from the local crates and run with
  `python -I` (see the README there).
- [x] Tests run (2026-12-08), all pass: stormbird `cargo test --release` (237 passed), also with
  `--features parallel` and `--features single_precision`; stormath (35); the FMU (38); cstormbird;
  tabulated_motion; cpp_actuator_line; pystormbird and pystormflow (no Rust tests, they only
  build). The pyo3 crates need `PYO3_PYTHON` set to a regular CPython on this machine, otherwise
  they link against the msys `python3.14.lib` and fail.
- [x] Version bump to the unreleased 0.15.0 (stormbird and its interfaces; stormath, stormflow and
  pystormflow 0.6.0), with new unreleased change log entries in all crates and packages, in a
  separate commit before the reference commit (approved by the user).
- [x] Commit and tag `motion-rework-reference` (approved by the user). The tag is on the commit
  with the reference data; the code at the tag behaves as 0.14.0.

Notes from step 0 for the later steps:

- **Settled tolerances** (replace the starting values in [Verification](#verification)):
  - `f64`: relative `1e-9` of the scale of each group of series (the largest magnitude in the same
    group, case and output coordinate system), with lower limits on the scale of derived groups
    (acceleration, angular velocity) that can be pure round-off. Instead of "tight convergence",
    all iterative solvers in the cases run a **fixed number of iterations** (zero convergence
    tolerances), so that round-off cannot change the number of iterations. The cases are tuned
    away from stall for the same reason.
  - `single_precision` (sanity check only): `1e-4` for the series that only depend on the motion
    and geometry, `1e-2` for the solver results; `bug1_rotation_close_to_half_turn` is skipped, as
    it is ill-conditioned in `f32`.
  - FMU and Python: relative `1e-9` in `f64`, as for stormbird.
  - Details in the README of the stormbird harness.
- **Harness layout.** The case files and reference data are in
  `stormbird/src/lifting_line/tests/reference_data/motion_rework/` (see the README there for the
  format, the tolerances and the table of cases that are expected to change). Run with
  `cargo test --release motion_rework_reference` in `stormbird`, also with `--features
  single_precision`, where the tolerances are looser and `bug1_rotation_close_to_half_turn` is
  skipped (ill-conditioned in f32). `MOTION_REWORK_CASES=<name,...>` restricts the cases and
  `MOTION_REWORK_OUTPUT_DIR=<dir>` writes the new outputs, for inspection.
- **Adapter mapping to the old API** (to be replaced in step 4 by direct use of `MotionInput`):
  the reference frame velocity `U_ref` is subtracted from the freestream; `Given` body velocities
  are set as `R v_B − U_ref` (or `v_W − U_ref`) in world axes; `Static` and steps without motion set
  both velocities to zero; the complete sail model gets `U_ref` as the ship velocity vector. In
  step 4 the adapter is rewritten so that the case semantics are passed through unchanged; the
  reference must then still match (except the cases listed for step 4).
- **Dynamic wake initialization.** The dynamic wake is initialized from the averaged freestream,
  which in the old API includes `−U_ref`. The new code must initialize it from the same total
  felt velocity, otherwise the dynamic cases with a reference frame velocity change in the first
  steps.
- **Spikes in the first step.** Most cases set the builder pose to the pose one time step before
  the start (`at_pose` in the generator), so that the finite difference does not see a jump from
  the identity pose. `qs_raked_and_straight_wings_roll_finite_difference` keeps the jump on purpose,
  to cover the first-step behaviour.
- **bug8** (`bug8_optimal_loading_with_rotated_pose`, listed for step 8) may also change in
  step 5, if the thrust used by the optimizer is projected in body axes instead of the
  `Global` output. Check which of the two changes it, and note it in the manifest.
- **Steady-turn test.** `added_mass_steady_turn.rs` uses the old setters; in step 4 it is moved to
  `MotionInput` with a `Given` body velocity. The expected values and tolerance do not change.

### Step 1 decisions

Settled with the user before step 1 (2026-12-08):

- **Guiding rule:** implement the rotation and frame functionality in the most standard way
  (sguaba is one reference, other crates such as nalgebra/glam/Eigen can be too). Correctness
  first, then simplicity: the code must be easy to understand and reason about, for agents and
  humans.
- **Scope:** everything stormath needs for the new types is in step 1, including the fixed 3×3
  `RotationMatrix`. The quaternion averaging for the FMU input filter waits until step 11.
- **Conventions:** `RigidTransform<From, To>` maps `x_To = R x_From + t`, where `t` is the origin
  of `From` in `To` coordinates. The quaternion from Euler angles reproduces
  `SpatialVector::rotate` (extrinsic, `R = R_k3 R_k2 R_k1` in `axis_order()`) to round-off for all
  six `RotationType`s.
- **Euler angles from a quaternion:** the middle angle in [−π/2, π/2], the other two in (−π, π];
  at gimbal lock the *third* angle is set to zero. Angles outside these ranges therefore come back
  in another, equivalent form (e.g., a heading of 270° as −90°). *Revised during step 1:* the
  first proposal set the first angle to zero, but the standard (scipy, Shoemake) sets the third,
  so that is used. The conversion uses the direct quaternion method of Bernardes and Viollet
  (2022), as scipy, as the classic extraction from the rotation matrix loses accuracy in the
  rotation close to gimbal lock.
- **Quaternion:** named `Quaternion`, documented as a unit quaternion only. JSON as
  `{"w", "x", "y", "z"}` with `deny_unknown_fields`; on input, a norm far from one is an error,
  otherwise it is normalized. Stored quaternions are not canonicalized; only the log map uses
  `w ≥ 0`. `PartialEq` is exact (derived), and a separate method compares rotations with a
  tolerance, accounting for `q` and `−q`.
- **Old function kept:** `angular_velocity_from_rotation_change` is left unchanged (with bug 1)
  until step 9, so the reference still holds. The log-map function is a feature in the stormath
  change log; bug 1 is recorded as fixed in step 4, when it is used.
- **No separate typed `Rotation<From, To>`** for now; a `RigidTransform` with zero translation is
  used where a pure rotation is needed.
- **Hot loops:** an untyped `RotationMatrix` in stormath, plus typed batch methods on
  `RigidTransform` (e.g., `apply_points(&[FramePoint<From>]) -> Vec<FramePoint<To>>`) that build
  the matrix once.
- **Points:** `FramePoint::origin()`, `point.vector_from_origin()` and `FramePoint::lerp(a, b, s)`;
  point + point stays forbidden.
- **Non-uniform finite difference:**
  `first_derivative_second_order_backward_non_uniform(data: &[T; 3], step_sizes: [Float; 2])`,
  with the step sizes ordered (older, newer). The uniform version stays.
- Everything must also work with `single_precision` (stormflow always uses it), with tolerances
  for both precisions in the tests.

### Step 1 progress

Done (2026-12-08), committed in `a196b78`:

- stormath `rotation` module: `Quaternion` (`quaternion.rs`: components with validation, exp/log
  maps, composition, inverse, `rotate_vector`, `same_rotation`, `body_angular_velocity`, serde),
  Euler angle conversion (`euler_angles.rs`), `RotationMatrix` (`rotation_matrix.rs`).
- stormath `frame` module: `Frame`, `FrameVector`, `FramePoint` (`vector_and_point.rs`), zero-copy
  slice conversion (`slices.rs`, the only `unsafe` code), `RigidTransform` (`rigid_transform.rs`,
  with `apply_point`/`apply_vector`, batch versions, `inverse`, `then`, `same_as`,
  `angular_velocity`, `origin`, `euler_angles`), `RigidBodyVelocity` (`rigid_body_velocity.rs`,
  with `velocity_at_point` and `rotated`). Doc tests with `compile_fail` show that frames can not
  be mixed, points can not be added, and composition checks the middle frame.
- `first_derivative_second_order_backward_non_uniform` in `finite_difference.rs`.
- Shared test helpers in `stormath/src/test_utils.rs` (`tolerance`, `ROTATION_TYPES`,
  `test_rotation_vectors`).
- Tests: stormath (68 unit + 4 doc tests) pass with default features, `single_precision` and
  `padded_spatial_vectors`; no clippy warnings. stormbird and stormflow still compile, and the
  stormbird tests pass (nothing in stormbird uses the new code yet).
- Stormath change log updated.

Notes for step 2 and later:

- The frames in stormbird implement `stormath::frame::Frame`; `Pose = RigidTransform<Body, World>`.
- `RigidTransform::angular_velocity(previous, current, h)` gives the body angular velocity
  (`log(R_prevᵀ R_curr)/h`, components in `From`), which is the `FiniteDifference` angular
  velocity of the plan. The world-axes angular velocity is `pose.apply_vector(ω_B)`.
- `RigidBodyVelocity::rotated` only rotates the components; the `ω × r` terms of a velocity
  relative to a moving frame are the caller's responsibility, as documented.

### Step 2 and 3 progress

Done (2026-12-08). Decided with the user before the start:

- **Scope against step 4.** `RigidBodyMotion` and all motion setters stay until step 4. The world
  snapshot is built in one function from a `Pose` that `LineForceModel::pose` makes from the Euler
  angles in `rigid_body_motion`, and `update_global_data_representations` is kept (it updates the
  body geometry and the snapshot), so the interfaces that call it are unchanged until step 4. The
  felt velocities still use `rigid_body_motion.velocity_at_point` on the world points.
- **The snapshot lives on `LineForceModel`** for now, as the pose does; it may move to the
  simulation or the tracker in step 4 or 5.
- **Typing at level 2 from step 3** (option a): the geometry fields are typed, and `SpanLine<F>` is
  generic over the frame. The `CoordinateSystem` match blocks, which stay until step 6, dispatch
  to small generic per-frame functions.
- **`rotation_axis: Option<WingRotationAxis>`** in the `WingBuilder`, one serde struct for the
  input and the stored value (both fields required, `deny_unknown_fields`), normalized at build,
  and validated (finite, non-zero direction).
- **stormbird_setup** got the `rotation_axis` field in this step (moved from step 11).

What was done:

- `common_utils/frames.rs`: `Body`, `World`, `Pose`, exported in the `common_utils` prelude.
- `line_force_model/geometry.rs`: `LineGeometry<F>` (span lines, chord vectors, control points,
  span points, chord vectors at the span points), built only by `LineGeometry::new`, and
  `transformed(&pose)` for the snapshot (the rotation matrix is computed once). One generic struct
  is used for both levels, so the fields are `body_geometry: LineGeometry<Body>` and
  `world_geometry: LineGeometry<World>`, instead of separate `BodyGeometry`/`WorldGeometry` types.
  `WingRotationAxis` is in the same file. `span_point_values_from_ctrl_point_values` is a free
  function there, and the `LineForceModel` method delegates to it.
- `LineForceModel`: `reference_span_lines`, `reference_chord_vectors`, `wing_rotation_axes`,
  `body_geometry`, `world_geometry` replace the `*_local`/`*_global` fields.
  `update_body_geometry` (after wing angle changes, also updates the snapshot) and
  `update_world_geometry` (after pose changes). Until step 7, the body span lines are the
  reference span lines, and the wing angle only rotates the chords around the stored direction
  (still with `rotate_around_axis`, replaced in step 9).
- Temporary per-frame functions until `CoordinateSystem` is removed in step 6:
  `angles_of_attack_in_frame`, `sectional_added_mass_force_in_frame`, `span_line_relative_vectors`
  (`force_calculations.rs`) and `remove_span_velocity_in_frame` (`mod.rs`).
- Typing boundary: the wakes, the horseshoe vortices, the frozen wake helpers for single wings,
  the actuator line projection and the span flow damper take `SpanLine<World>`; the numerical
  kernels keep `SpatialVector` and use `.raw()`/`slice_as_raw` at the call.
- `wind/environment.rs` (controller apparent wind direction) only uses the new field names, with
  the same math (first world span line as the axis, reference chord transformed with the rigid
  body motion). The change to the stored axis in the body frame is done in step 8.
- New tests in `line_force_model/tests/geometry.rs`: default axis equals the first span line;
  default axis gives the same body geometry as before for straight, raked and kinked wings in
  one model; an explicit axis equal to the default (not normalized) gives the same geometry and
  dynamic simulation results (to round-off, as the normalization path differs); the world
  snapshot equals the body geometry transformed with `SpatialVector::rotate` (independent
  reference); a pose change only changes the snapshot; the chords rotate with the right-hand rule
  around the stored direction (and the opposite way for the opposite direction); invalid axes give
  errors; JSON input of the axis. Plus a test of the `Pose` alias in `frames.rs`.
- Tests run (2026-12-08), all pass: stormbird `cargo test --release` (246 passed, including the
  reference harness), also with `--features parallel`, `--features single_precision` and
  `--features padded_spatial_vectors`; the FMU (38, including its reference harness); cstormbird;
  tabulated_motion; cpp_actuator_line; stormflow; pystormbird and pystormflow build. No new clippy
  warnings. The stormbird_setup field was checked by hand (serialization, default left out of
  the JSON, zero direction rejected).
- Change logs: stormbird (breaking changes and features) and stormbird_setup (feature).

Notes for the later steps:

- **Step 4:** `LineForceModel::pose` builds the pose from `rigid_body_motion`; when the motion input
  replaces it, the snapshot should be built from the pose of the motion input in the same single
  function (`update_world_geometry`/`LineGeometry::transformed`).
- **Step 6:** remove the temporary per-frame functions listed above together with
  `CoordinateSystem`.
- **Step 7:** `update_body_geometry` is the one place where the wing angle is applied; rotate the
  span lines and chords around the stored axis (point and direction) there.
- **Book (step 12):** `move_line_models.md` still describes `chord_vectors_local`/`_global` and
  the axis of the first span line, and `building_line_model.md` needs the `rotation_axis` field of
  the wing builder.

### Step 4 decisions

Settled with the user after step 3 (2026-12-08), from a review of the code that step 4 replaces
(`Simulation::do_step`, `FlowDerivatives`, `LineForceModel` motion setters, the complete sail
model, the FMU `update_motion`, `SimulationResult`). These refine the design above for step 4;
where they move work between steps, they take precedence over the step list.

**Scope against later steps**

1. **Reference frame velocity in the wakes already in step 4.** The adapter is rewritten in step 4
   to pass the case semantics through unchanged (true wind as freestream, `U_ref` in the motion
   input), and the reference must still match. Step 4 therefore already: convects the dynamic
   wake with `u_air − U_ref` (the freestream at the wake points minus `U_ref`), initializes the
   dynamic wake from the same felt velocity as the old API did (see the *Dynamic wake
   initialization* note in [Step 0 progress](#step-0-progress)), uses the felt velocity for the
   quasi-steady wake direction, and checks that `U_ref` has no component normal to a symmetry
   plane (error). The world snapshot as the wake input, the frozen wake rotated to the body frame
   and the shedding direction stay in step 5.
2. **The single felt-velocity function returns body axes** (`FrameVector<Body>`, `u_felt_B` from
   [Felt velocity](#felt-velocity-one-definition)). As the solver and the wakes still work in world
   axes until step 5, `do_step` rotates the result to world axes (`R u_B`) before the solver, as a
   temporary conversion that step 5 removes. It replaces `felt_ctrl_points_velocity` and
   `felt_span_points_velocity`. The wing angle term `ω_k a_k × (x_B − p_k)` is added in step 7.
3. **Where the motion state lives.** `LineForceModel` keeps the current `pose: Pose` (the world
   snapshot is built from it, see `update_world_geometry`) and the `rotation_type` (for the Euler
   angle input and output). `RigidBodyMotion` and all motion setters are removed from it.
   `Simulation` owns the pending `MotionInput` (consumed by `do_step`), the current reference
   frame velocity, and the kinematics tracker (history and the current body velocity). The
   `LineForceModel` functions that need velocities (the felt velocity, the gyroscopic
   `rotation_velocity` in `sectional_force_input`, `calculate_simulation_result`) take them as
   arguments. The actuator line passes zero motion (identity pose) until step 10.
4. **Complete sail model until step 8.** It keeps the ship velocity in the freestream (the old way,
   i.e., `U_ref = 0`, which is still valid). Its inflow-correction direction uses the linear motion
   velocity of the sails *before* `do_step` (today `rigid_body_motion.velocity_linear` in
   `freestream_velocity_internal`). As the motion is only resolved in `do_step`, `Simulation` gets a
   read-only method that computes the velocity that the pending motion will give in the next
   step, without consuming it or changing the tracker, so that the complete sail model results are
   unchanged until the fixes in step 8. The complete sail model gets no `set_motion` of its own;
   users call `lifting_line_simulation.set_motion`. The steady-state calls keep using the history
   until step 8 (bug 9).
5. **Wing angle rates.** The tracker stores the wing angle history and computes the
   finite-difference rate, unwrapped across ±π, in step 4, with the test from
   [Verification](#verification) (179° to −179° gives +2°). The rate is only used in the felt
   velocity and the added mass from step 7.

**Definitions**

6. **Time step.** `do_step(time, time_step)`: the `time_step` argument is `h_n` in the finite
   differences of the pose and the wing angles and in the non-uniform second-order flow
   acceleration, as today. The tracker stores the time steps in its history; it does not derive
   them from `time`. (For consistent input this is the same as "current time minus the time of
   the previous step".) In the first step, `h_1` is the given `time_step`.
7. **Settings in the `SimulationBuilder`.** `steady_mode: bool`, default `false` (today's
   behaviour, history is used), see [One owner of time history](#one-owner-of-time-history), and
   the initial `reference_frame_velocity` (world axes), default zero. The steady-state calls of
   the complete sail model bypassing the tracker are done in step 8 (bug 9).
8. **`SimulationResult` in step 4.** The `rigid_body_motion` field is replaced by a `motion` field
   with the motion that was used in the step: the pose as a quaternion with the Euler angles
   (with the `rotation_type`) next to it, the total linear and angular body velocity in body axes,
   the reference frame velocity, and the motion consistency residual (linear and angular, see
   [Reference frame velocity](#reference-frame-velocity)). The helpers that use
   `rigid_body_motion` today (`felt_velocity_minus_rotational_motion` and
   `felt_input_velocity_minus_rotational_motion`, used by the controller measurements) use the
   new field, with the same results. The body-frame forces and `to_world()` stay in step 5.

**Interfaces (forced by the removal of the setters)**

9. **pystormbird:** one method replaces the seven motion setters:
   `Simulation.set_motion(translation, rotation, body_velocity="static" | "finite_difference" |
   "given", velocity_linear=None, velocity_angular=None, velocity_in_body_frame=True,
   reference_frame_velocity=None)`. `velocity_linear`/`velocity_angular` are required for
   `"given"` and not allowed otherwise; `reference_frame_velocity=None` keeps the current value.
   The Python reference (`interfaces/pystormbird/reference_data/motion_rework/run_reference.py`)
   gets the same adapter change as the stormbird harness.
10. **cstormbird:** one function, `simulation_set_motion`, with the translation, the rotation, an
    integer for the `BodyVelocityInput` variant, the linear and angular velocity, a frame flag,
    and an optional reference frame velocity (a flag plus three values), replaces the seven
    motion functions; `cstormbird.h` is updated.
11. **FMU:** `update_motion` maps the inputs to `MotionInput` as in the table in
    [Interfaces, stormflow and docs](#interfaces-stormflow-and-docs); model switching carries over
    the previous pose and the reference frame velocity with one method (e.g.,
    `continue_motion_from`) instead of copying `RigidBodyMotion`. The existing
    `use_motion_velocity_linear_as_freestream` parameter is kept in step 4 (renamed in step 11),
    and mapped to `U_ref` equal to the given linear velocity (in world axes) together with the
    `Given` body velocity, as described for step 11. Today the finite difference of the
    translation is *added* on top in this mode, so the mapping only reproduces the old results for
    a fixed translation. The only FMU reference case with this mode,
    `fmu_given_body_velocity_as_freestream_degrees`, has zero translation (according to its
    description), so it should still match; check this when the FMU reference is run. If a case
    changes, add it to the bug table before changing it. The default of
    `motion_velocity_in_body_fixed_frame` is not changed until step 11, and the
    `calculated_motion_velocity_*` outputs keep their meaning (world axes).
12. **Bug fixes 1 and 2** in their own commits, each regenerating only its reference case
    (`bug1_rotation_close_to_half_turn`, `bug2_added_mass_non_uniform_time_steps`), with the tests
    from the bug table. `added_mass_steady_turn.rs` moves to `MotionInput` with a `Given` body
    velocity; the expected values and the tolerance do not change.

**Refinements settled with the user at the start of step 4 (2026-12-08)**

13. **Motion updates without `do_step`.** The FMU updates the motion in every step, also in the
    waiting iterations (`number_of_iterations_before_building_model`) and in the early return when
    the felt velocity is zero, where no `do_step` is run (test `motion_is_tracked_while_waiting`).
    `Simulation` gets `advance_motion(time_step)`, which consumes the pending motion and updates the
    pose and velocity history of the tracker without solving, and without touching the flow
    acceleration history. The FMU calls it in the steps without `do_step`.
14. **`use_motion_velocity_linear_as_freestream` stays in the freestream until step 8** (replaces
    the mapping in item 11). Mapping it to `U_ref` in step 4 would apply the inflow corrections as
    `C(W) − V` instead of `C(W − V)`, i.e., bug 6, which belongs to step 8. In step 4 the FMU keeps
    the ship velocity in the freestream (`U_ref = 0`) and gives a `Given` body velocity with the old
    linear velocity (the finite difference of the translation relative to the reference frame,
    from a read-only method on `Simulation`) and the given angular velocity. The move to `U_ref`
    (item 11 and [Interfaces, stormflow and docs](#interfaces-stormflow-and-docs)) is done in step
    8; the end state of the design is unchanged.
15. **FMU mapping table, corrected.** Today the given velocities are used in every step when
    `use_motion_velocity = true`, also in the first one. The mapping is therefore: `steady_state` →
    `Static`; `use_motion_velocity = true` → `Given` in all steps; otherwise `Static` in the first
    step (motion not initialized) and `FiniteDifference` after. The table in
    [Interfaces, stormflow and docs](#interfaces-stormflow-and-docs) is read with this correction.
16. **Euler angles in the reference adapter.** The pose is stored as a quaternion, so the Euler
    angles in the result come back in the standard ranges. The adapter wraps the reported angles to
    the value closest to the case input (only the representation changes, not the rotation). Only
    `bug1_rotation_close_to_half_turn` has angles outside the standard ranges.
17. **Smaller points:**
    - the dynamic wake is initialized from the average of `u_air − U_ref` at the control points,
      without the motion velocity, as the old freestream was,
    - the complete sail model cases in the adapter keep the old mapping until step 8 (`U_ref` as
      the ship velocity vector, `Given` linear velocity as `R v_B − U_ref` in world axes),
    - the read-only method for the complete sail model (item 4) returns the total linear velocity
      in world axes, `R v_B`, which equals the old `velocity_linear` when `U_ref = 0`,
    - the FMU outputs `calculated_motion_velocity_*` keep their meaning: the finite-difference
      velocity relative to the reference frame, in world axes, from the same read-only method.
18. **`time_step` argument on the complete sail model freestream functions** (settled during the
    implementation). `CompleteSailModel::freestream_velocity` and
    `freestream_velocity_with_ship_velocity_vector` (and the same functions in pystormbird and
    cstormbird) take the time step of the next `do_step`, as the preview of a pending
    `FiniteDifference` motion needs it for the velocity of the sails in the apparent wind direction.
    It is only used for that, and is removed again in step 8, when the ship velocity moves to
    `U_ref`.

**Suggested commit order** (each commit compiles and passes the tests, including the reference
harness and the interfaces): (1) motion input, tracker, felt-velocity function, results and all
interfaces, behaviour-preserving (bug 1 and bug 2 cases kept at their old values, e.g., by keeping
the old angular-velocity function and the uniform difference in this commit); (2) bug fix 1; (3)
bug fix 2. If (1) becomes too large, it may be split further, as long as every commit compiles
and the interfaces are never broken.

**Reference cases affected.** `bug1_rotation_close_to_half_turn` (fix 1) and
`bug2_added_mass_non_uniform_time_steps` (fix 2) change in step 4. All other cases, the FMU
reference and the Python reference must still match, also with
`dyn_static_first_step_and_steps_without_motion` and `dyn_ship_velocity_as_reference_frame`,
which now go through the real `MotionInput` semantics instead of the old-API mapping.

### Step 4 progress

- [x] Commit 1, behaviour-preserving (2026-12-08):
  - New `common_utils::motion` (`PoseInput`, `VelocityInput`, `BodyVelocityInput`, `MotionInput`,
    `AppliedMotion`, `MotionConsistencyResidual`) and `lifting_line::kinematics`
    (`KinematicsTracker`, replacing `flow_derivatives`). `RigidBodyMotion` is no longer used in
    stormbird outside the tracker, which still calls the old
    `angular_velocity_from_rotation_change` (replaced in bug fix 1). The flow acceleration still
    uses the uniform backward difference with the current time step (replaced in bug fix 2; for
    the non-uniform formula, `h1` is the time step stored with the newer history entry and `h2`
    the current one).
  - `LineForceModel`: `pose` and `rotation_type` fields, `set_pose`; the motion setters and
    `update_global_data_representations` are removed (`update_body_geometry` also updates the
    world snapshot). One felt-velocity function in body axes
    (`felt_ctrl_points_freestream_velocity`, `felt_span_points_freestream_velocity`).
  - `Simulation`: `set_motion` (pose applied at once, velocities pending until the next step),
    `reference_frame_velocity`, `motion_preview`, `finite_difference_motion_preview(pose,
    time_step)`, `advance_motion`, `continue_motion_from`; `initialize` is private. The builder has
    `reference_frame_velocity` and `steady_mode`, and checks `U_ref` against the symmetry plane.
    The `SimulationResult` has `motion: AppliedMotion` instead of `rigid_body_motion`.
  - Interfaces: FMU (`update_motion` with the mapping of items 14–15, `advance_motion` in the
    waiting iterations and zero-velocity returns, `continue_motion_from` on model switch),
    cstormbird (`lifting_line_simulation_set_motion` with the `STORMBIRD_BODY_VELOCITY_*`
    constants), pystormbird (`Simulation.set_motion`, `reference_frame_velocity` property), the
    `time_step` arguments of item 18, `cpp_actuator_line` (`update_body_geometry`), and the three
    pystormbird examples that used the old setters. The stormbird and Python reference adapters
    use `set_motion`.
  - New tests: `lifting_line/tests/motion_input.rs` (15 tests: persistence of the pose and `U_ref`,
    freestream points at the pending pose, symmetry plane errors, `Static` with `U_ref` equals
    `Given`, preview, `continue_motion_from`, steady mode, and the consistency residual: zero for
    consistent motion, second-order convergence, injected errors), two tracker tests (wing angle
    rate across ±π, steady mode), and cstormbird tests of the new function (null pointers, invalid
    input, `U_ref` felt as a given velocity).
  - Tests run (2026-12-08), all pass: stormbird `cargo test --release` (262 passed, including the
    reference harness with all 26 cases), also with `--features parallel`,
    `--features single_precision` and `--features padded_spatial_vectors`; stormath; the FMU (38,
    including its reference harness, all 8 cases match); cstormbird; tabulated_motion;
    cpp_actuator_line; stormflow; pystormbird and pystormflow build. No new clippy warnings. The
    Python reference (`run_reference.py compare`, pystormbird built with maturin and installed in
    a separate virtual environment) matches in all 22 cases, and the errors of
    `Simulation.set_motion` were checked by hand.
  - Change logs: stormbird, cstormbird, pystormbird and the FMU.
- [x] Commit 2: bug fix 1 (2026-12-08). `KinematicsTracker::finite_difference_velocity` uses
  `Pose::angular_velocity` (log map of the relative rotation, in body axes); the old
  `angular_velocity_from_rotation_change` is no longer used in stormbird (removed in step 9). New
  tests in `lifting_line::kinematics`: constant rotation of π − 5e-7 around signed axes (also
  from a rotated start pose) and from unwrapped Euler angles, giving the exact angular velocity
  (not run in single precision). The old function gives the wrong sign in this test.
  - **Finding:** `bug1_rotation_close_to_half_turn` did **not** change, and was not regenerated
    (manifest unchanged). Its rotation per step is π − 1e-3, but the old function only goes wrong
    within about 1e-6 of π (its `sin_angle > 1e-6` branch). The case is kept as it is; the fix is
    covered by the unit tests. Noted in the harness README.
  - Tests run, all pass: stormbird (264, also `parallel`, `single_precision`,
    `padded_spatial_vectors`), the FMU (38, all reference cases match), and the Python reference
    (22 cases match).
- [x] Commit 3: bug fix 2 (2026-12-08). `KinematicsTracker::flow_acceleration` uses
  `first_derivative_second_order_backward_non_uniform` with `[newer.time_step, time_step]`. New
  test in `lifting_line::kinematics`: a velocity that is quadratic in time with non-uniform time
  steps gives the analytical acceleration.
  - Regenerated, and recorded in the manifests (bug 2, step 4): the stormbird reference
    `bug2_added_mass_non_uniform_time_steps` (only the acceleration, added mass, total force,
    total moment and sectional force series changed; the added mass force changed by about its
    own size), the FMU reference `fmu_added_mass_variable_time_steps`, and the Python reference
    `bug2_added_mass_non_uniform_time_steps` (checked against the new stormbird reference within
    `1e-9`). All other cases match.
  - Tests run, all pass: stormbird (265, also `parallel`, `single_precision`,
    `padded_spatial_vectors`), the FMU (38), the Python reference (22).
  - Change logs: stormbird and the FMU.

Notes for the later steps:

- **Book (step 12):** `move_line_models.md` still shows the removed setters
  (`set_translation_and_rotation_with_finite_difference_for_the_velocity`, `set_translation_only`,
  `set_rotation_only`, `set_velocity_linear`/`_angular` with `in_body_fixed_frame`) and describes
  `RigidBodyMotion` as part of the line force model.
- **Step 8:** remove the `time_step` argument of item 18, and the `ShipVelocityInFreestream`
  mapping in the stormbird adapter.
- **Reference cases:** the user decided (2026-12-08) to leave `bug1_rotation_close_to_half_turn`
  as it is (not moved closer to π), even though it does not exercise bug 1.
- **Step 5, temporary conversions to remove** (done in step 5: `body_vectors_in_world_axes` is
  removed, the wakes get the felt velocity rotated with `pose.apply_vectors`, and the force input
  is always in the body frame; the `CoordinateSystem` tag itself goes in step 6) (the felt velocity is computed in body axes, but the
  solvers and wakes still work in world axes):
  - `Simulation::do_step` (`simulation.rs`, the `NOTE` before the solver) and `initialize` rotate
    the felt control-point velocity to world axes with
    `LineForceModel::body_vectors_in_world_axes`;
  - `first_free_wake_points_direction_actual_velocity` in `dynamic_wake/update_data.rs` does the
    same for the span points;
  - `sectional_force_input` (`force_calculations.rs`) still has the `Global`/`Body` branch, which
    goes in step 6 together with `CoordinateSystem`;
  - `body_vectors_in_world_axes` itself can be removed when it has no users.

  The flow history in the `KinematicsTracker` is stored in world axes (definition A); keep this
  in mind when the force input moves to the body frame.
- **Working practices from step 4:**
  - Running the ignored FMU test `generate_fmu_motion_rework_reference` rewrites *all* FMU
    reference files (with round-off changes), unless `MOTION_REWORK_CASES` is set (used for bug 3
    in step 5, where only the named file changed). Never run `cargo test -- --ignored` in the FMU
    crate for checking; for a bug-fix regeneration, restore every file except the affected case
    with `git checkout`. The stormbird generator respects `MOTION_REWORK_CASES`; the Python
    `generate` mode writes all cases, so regenerate single cases with a small script that calls
    `run_case` (as done for bug 2).
  - The Python reference is run in a virtual environment outside the repository
    (`C:/tmp/sb_venv_work/venv`, with maturin): build with `maturin build --release -i <venv
    python> -o <wheel dir>` and `PYO3_PYTHON=<venv python>` in `interfaces/pystormbird`, install
    with `pip install --force-reinstall --no-deps <wheel>`, then `python -I run_reference.py
    compare`. Rebuild after every Rust change.
  - Editing files with Python on Windows: write with `newline=''`, otherwise the files get CRLF
    line endings.

### Step 5 decisions

Settled with the user at the start of step 5 (2026-12-08):

1. **`output_coordinate_system` until step 6.** The core (solvers, force calculations, moments)
   always works in the body frame, and `calculate_simulation_result` always computes a body-frame
   result. With the `Global` setting, the result is converted with the new
   `SimulationResult::to_world()` before it is returned, so the FMU, the interfaces and both outputs
   of the reference harness keep their values. With the `Body` setting, `ctrl_points` and
   `solver_input_ctrl_points_velocity` in the result become body-frame (today they are world-frame
   in both outputs); this is a breaking change for the change logs, and the harness adapter and the
   controller helpers are adjusted.
2. **Results stay untyped.** `SimulationResult`, `SectionalForces` and `SectionalForcesInput` keep
   `SpatialVector` fields (same JSON), documented as body-frame. `to_world()` returns a
   `SimulationResult` as well. Until step 6, the existing `coordinate_system` tags show which frame
   a result is in. (A deliberate exception to level 2 typing, to keep the interfaces simple.)
3. **Bug fix 3: split storage of the wake convection velocity.** The freestream part is taken from
   the samples given to `do_step` and stored *before* the wake points are moved, so that each
   sample advances the point it was taken at. The induced part is computed at the end of the step,
   as today. Uniform wind gives identical results, so only the bug 3 case should change.
4. **Bug fix 4: reference mass from the full chord length.** The chord is projected into the
   section plane only for the split of the acceleration into normal and chordwise parts. The
   reference mass keeps `chord_lengths` (the length of the full chord vector), as the lift and drag
   areas do.
5. **Commit order** (as in step 4): (1) restructuring, behaviour-preserving; (2) bug fix 3; (3) bug
   fix 4.

### Step 5 progress

- [x] Commit 1, behaviour-preserving (2026-12-08):
  - Solvers (`Iterative`, `Linearized`) take the felt freestream velocity as `&[FrameVector<Body>]`
    and work with the body geometry (`CoordinateSystem::Body` in the remaining calls of
    `angles_of_attack` and `remove_span_velocity`); the `SolverResult` is in body axes.
  - `FrozenWake::rotate_to_body_axes`: the frozen wake is built in the world frame from the world
    snapshot, and its fixed velocities and velocity factors are rotated to body axes once per time
    step in `do_step`.
  - Force calculations always in the body frame (the `match output_coordinate_system` blocks in
    `force_calculations.rs` are gone, as is `sectional_added_mass_force_in_frame`);
    `section_models_internal_state` and `lift_coefficient_from_circulation` use the body geometry.
    `calculate_simulation_result` builds the body result and converts it with
    `SimulationResult::to_world` for the `Global` setting (decision 1).
  - The flow history stays in world axes (definition A): `Simulation::flow_acceleration` rotates the
    total felt velocity to world axes, and the acceleration back to body axes. The tracker API is
    typed (`FrameVector<World>`).
  - The wakes take the felt velocity as `&[FrameVector<World>]` (the body felt velocity rotated with
    the pose, which is also the shedding direction); `body_vectors_in_world_axes` is removed. The
    wakes still get the `LineForceModel` and read its `world_geometry` (the snapshot), which was
    judged enough for "world snapshot as input".
  - **Actuator line, ahead of step 10:** as the force functions are now body-only, `ActuatorLine::
    solve` rotates the sampled world velocities to body axes before the circulation and forces,
    and `update_sectional_forces_to_project` computes the projected circulatory forces in the body
    frame and rotates them to the frame of the result. This keeps the results unchanged for any
    builder pose. The projection itself (bug 10) is not changed.
  - `SimulationResult::to_world`, `frame`, `IntegratedValues::map`; the controller helpers
    (`felt_velocity_minus_rotational_motion`, `felt_input_velocity_minus_rotational_motion`) work
    for both frames and return world axes, as before. pystormbird: `SimulationResult.to_world()` and
    `frame`. cstormbird: documentation of `simulation_result_ctrl_points`.
  - Harness adapters (stormbird and Python): `ctrl_points_world` and `solver_input_velocity_world`
    come from `to_world()`. All 26 stormbird cases, the 8 FMU cases and the 22 Python cases match.
    `bug8_optimal_loading_with_rotated_pose` did **not** change in step 5 (the `Global` output is
    unchanged), so it stays with step 8.
  - New tests in `lifting_line/tests/body_frame_results.rs`: `Global` output equals the body result
    converted with `to_world` (both wake types, added mass), moments about the body and the world
    origin, and rotating the whole setup (pose and wind) gives the same body-frame results.
- [x] Commit 2, bug fix 3 (2026-12-08):
  - `DynamicWake` stores the velocity of the wake points in two parts (decision 3):
    `freestream_velocity_at_points`, set with `set_freestream_velocity_at_points` before
    `update_before_solving`, and `induced_velocity_at_points`, computed in `update_after_solving`
    (which no longer takes the freestream). `do_step` samples the freestream at the current wake
    points (minus `U_ref` of the same step) after the motion is advanced and before the wake is
    moved, so the points move with the wind at their own positions. The actuator line correction
    sets the freestream from its own samples.
  - Found while doing this: the old code also used the freestream (and `U_ref`) of the previous
    time step, so a time-varying `U_ref` or ship velocity in the freestream lagged one step. This is
    part of the same fix (added to the bug 3 row). Shown by
    `time_varying_reference_frame_velocity_is_equivalent_to_translation`.
  - Regenerated: stormbird and Python `bug3_height_varying_wind_heave_dynamic` (up to 5e-5 of the
    force scale) and `dyn_yaw_rate_zyx_given_body` (up to 7e-4, U_ref rotates with the heading); FMU
    `fmu_given_body_velocity_as_freestream_degrees` (a few 1e-6). All others match.
  - New tests in `lifting_line/tests/wake_convection.rs` (both fail on the old code).
- [x] Commit 3, bug fix 4 (2026-12-08):
  - `AddedMass::force` takes the span direction, removes the spanwise part of the acceleration and
    of the chord, and splits the acceleration along the chord projected into the section plane.
    The reference mass uses the length of the full chord vector (decision 4), equal to
    `chord_lengths`. A chord along the span line gives only a normal part.
  - Regenerated: stormbird and Python `bug4_added_mass_chord_not_orthogonal_to_span`. The added
    mass force lost a false spanwise component of up to about 100 N (about the size of the force),
    the in-plane part changed slightly. The FMU cases are unchanged.
  - New test `added_mass_force_with_chord_not_orthogonal_to_span` in
    `line_force_model/tests/force_models.rs` (fails on the old code).
- Book differences found in step 5, for step 12:
  - `lifting_line/wake.md`, the update of the wake points: the formula is now what the code does.
    State that the freestream part of `u_{i-1}^n` is sampled at `p_{i-1}^n` with the freestream and
    `U_ref` of the new time step, and the induced part is from the end of the previous time step.
    The `ActualVelocity` option uses the same mix.
  - `line_model/force_calculations.md`, added mass: the split uses the chord projected into the
    section plane, and the chord length is the length of the full chord vector.
  - `lifting_line/solver.md`, `line_model/force_calculations.md`: the solvers and the forces work in
    the body frame; the `Global` output is the body result converted with `to_world` (moments
    about the world origin). With `Body` output, the control points and the solver input velocity
    are in the body frame.

### Step 6 decisions

Settled with the user after step 5 (2026-12-08):

1. **FMU outputs stay as they are until step 11.** The FMU keeps its current outputs, including
   world-frame outputs where the sail model asks for `Global` today. In step 6 this is done by
   converting the body-frame result with `SimulationResult::to_world()` inside the FMU, so the
   FMU results and the FMU reference do not change. The switch to body-frame-only outputs (the
   FMU item under [Interfaces, stormflow and docs](#interfaces-stormflow-and-docs)) is still done
   in step 11, with the change log entry and the FMU chapter.
2. **Actuator line:** the explicit conversion to the world frame is done in step 6 where the forces
   are handed to the CFD solver (projection and outputs), instead of through `CoordinateSystem`.
   No change in results. The identity pose and the rest of the boundary work stay in step 10.
3. **stormbird_setup and the stormflow examples are updated in step 6**, as they would otherwise
   fail: `output_coordinate_system` is removed from `stormbird_setup` (moved forward from step 11),
   and from the stormflow example JSON files (`stormflow/examples/rotor_sail/*.json`). The rest of
   the stormbird_setup work stays in step 11.
4. **The error for an old `output_coordinate_system` field is the normal serde error**
   (`deny_unknown_fields`). Breaking changes are normal for this crate, so no message specific to
   this update is needed, as long as an error is produced and it is clear that it comes from the
   input. This replaces "a clear error" in risk 9 and in the step list.
5. **The result JSON may change.** The `coordinate_system` tag is removed from `SectionalForces`
   and `SectionalForcesInput` (and so from the `SimulationResult` JSON). This overrides "same JSON"
   in [Step 5 decisions](#step-5-decisions), item 2. The reference comparisons are about the
   values, not the removed fields: the harness adapters and the comparison must not depend on the
   tag, and the change is stated in the change logs (stormbird, pystormbird, cstormbird if
   affected), so it is known when results are compared.

### Step 6 progress

- [x] Done in one commit (2026-12-08), behaviour-preserving: no reference file changed.
  - Settled with the user at the start of the step: between step 6 and step 11, the FMU **always**
    gives world-frame outputs (the old default, `Global`), by converting the result with
    `to_world()`. Sail models with `output_coordinate_system` give the normal serde error. A
    temporary FMU parameter for the output frame was rejected.
  - `CoordinateSystem`, `output_coordinate_system` (builder and model), the `coordinate_system`
    fields of `SectionalForcesInput` and `SectionalForces`, and `SimulationResult::frame` are
    removed. `calculate_simulation_result` returns the body result. `to_world()` no longer checks
    the frame, and is documented as only valid on a body-frame result; a converted result is only
    for output (the controller helpers and the other methods expect the body frame).
  - The temporary per-frame functions from step 3 are removed (`angles_of_attack_in_frame`,
    `remove_span_velocity_in_frame`; `sectional_added_mass_force_in_frame` and
    `span_line_relative_vectors` were already gone in step 5). `LineForceModel::angles_of_attack`
    and `remove_span_velocity` are body-only (raw `SpatialVector`, as the solver internals are
    untyped). The world-frame users get a typed, frame-generic
    `LineGeometry<F>::remove_span_velocity(&[FrameVector<F>])` on the world snapshot (dynamic wake
    shedding direction, actuator line sampling), so the frame of the velocity and the geometry
    must match at compile time.
  - `ControllerInput::new_from_velocity` keeps taking world axes, and rotates to body axes for the
    angles of attack (moved to the body felt velocity in step 8).
  - The loading optimization of the complete sail model computes the thrust from the integrated
    force rotated to world axes (the old `Global` default), with a `NOTE` for bug 8 in step 8. The
    `bug8_optimal_loading_with_rotated_pose` reference was checked first: its `Body` and `Global`
    references have the same optimal loading, so this choice does not affect the references.
  - Actuator line (decision 2): `simulation_result` is stored in the body frame (it feeds the
    controller and the dynamic stall). The new `ActuatorLine::world_simulation_result` is used by
    `write_results` and by pystormflow `get_stormbird_simulation_result`, so these outputs are
    unchanged. `update_sectional_forces_to_project` computes the circulatory forces from the body
    velocity and rotates them, and the sectional drag, to the world frame with the pose. This also
    removes the cause of bug 10 (the projected forces can no longer be body-frame vectors); the
    test of bug 10 and the rest of the boundary work stay in step 10.
  - Interfaces: FMU (`set_force_output(&result.to_world())`); pystormbird (`frame` removed,
    `LineForceModel.angles_of_attack` and `circulation_strength` take world axes and rotate with the
    model pose; before, `circulation_strength` mixed world velocity and body geometry for a builder
    pose that is not the identity); cstormbird (new `simulation_result_to_world`, as C users lose
    the `Global` default and otherwise had no way to convert; README and test); pystormflow;
    stormbird_setup (`CoordinateSystem` and the field removed); stormflow example JSON files.
  - Harnesses: the stormbird, Python and FMU adapters run each case **once** and record `Body`
    from the result and `Global` from `to_world()` (FMU: `Global` directly from the outputs, and
    `Body` converted back with the pose of the active sail model, `F_B = Rᵀ F_W`,
    `M_B = Rᵀ (M_W − t × F_W)`). All 26 stormbird cases, the 8 FMU cases and the 22 Python cases
    match in both outputs.
  - Tests: the tests that compared the two outputs (`coordinate_systems.rs`, `motion.rs`,
    `body_frame_results.rs`, `added_mass_steady_turn.rs`) now compare the body result with
    `to_world()` (and, in `coordinate_systems.rs`, with the independent Euler angle functions of
    `SpatialVector`). The residual test that compared the two outputs is removed, as it is
    trivially true with one output. New: `world_result_has_the_control_points_of_the_world_snapshot`
    (replaces the `Global` = `to_world` test) and the cstormbird test
    `results_are_converted_to_the_world_frame`. `a_pitched_wing_gives_the_same_angles_of_attack_with_both_solvers`
    compared the result velocity with the world span lines (it relied on the old default); it now
    uses the body span lines.
  - Change logs: stormbird, pystormbird, cstormbird, the FMU, stormbird_setup, stormflow and
    pystormflow. The step 5 entries about the two outputs and `SimulationResult::frame` were
    rewritten to the end state.
  - Tests run (2026-12-08), all pass: stormbird `cargo test --release` (270 passed, including the
    reference harness), also with `--features parallel`, `--features single_precision` and
    `--features padded_spatial_vectors`; the FMU (38, including its reference harness); cstormbird
    (including the new test); tabulated_motion; cpp_actuator_line; stormflow; pystormbird and
    pystormflow build; the Python reference (`run_reference.py compare`, 22 cases match). No new
    clippy warnings in stormbird, cstormbird and the FMU.

Notes for the later steps:

- **Book (step 12):** `building_line_model.md` (the builder still lists `output_coordinate_system`
  and describes `Global`/`Body`), `line_model_intro.md` (the struct listing),
  `force_calculations.md` (the `coordinate_system` field of `SectionalForces`), and the FMU, Python
  and C chapters: results are always in the body frame, `to_world()` /
  `simulation_result_to_world` for the world frame, and the FMU outputs are world-frame until step
  11.
- **Step 8:** the `NOTE` in `simulate_optimal_steady_state_condition_with_ship_velocity_vector`
  (thrust from world forces) is where bug 8 is fixed; `ControllerInput::new_from_velocity` should
  take the body felt velocity.
- **Step 10:** bug 10 can no longer occur (see above); add its test (projected forces equal the
  world-frame forces, with a rotated builder pose) and the identity pose.
- **Step 11:** the FMU switches to body-frame outputs; remove the `to_world()` in the FMU
  `step` and swap the conversion in the FMU harness (`Global` converted from the body outputs).
- **Working practice:** Python on Windows opens files as cp1252 by default; always pass
  `encoding='utf-8'` (and `newline=''`) when editing files with Python. A failed write truncates
  the file (happened once in this step, restored from git).

### Step 8 hand-over

Readiness check after step 6 (2026-12-08), for a new session that starts on step 8.

**State.** Step 6 is committed, the working tree is clean, and all tests pass (see
[Step 6 progress](#step-6-progress)): all reference cases (stormbird 26, FMU 8, Python 22) match the
reference in both outputs. Read in this order: this plan in full (in particular
[Wind and ship directions](#wind-and-ship-directions), [Felt velocity](#felt-velocity-one-definition),
[Reference frame velocity](#reference-frame-velocity), [One owner of time history](#one-owner-of-time-history),
the bug table, and [Step 4 decisions](#step-4-decisions) items 4, 11, 14, 17 and 18, which describe
the temporary mappings that step 8 removes), the book chapters for step 8
(`lifting_line/complete_sail_model.md`, `utils/wind_environment.md`, `utils/control_system.md`),
the FMU chapter (`different_versions/fmu_version.md`), and the items about the inflow corrections,
the controller and the steady-state calls in `known_missing_features_and_minor_bugs.md`.

**Code that step 8 changes** (found in the readiness check):

- `lifting_line/complete_sail_model/mod.rs`: `freestream_velocity_internal` (corrections applied
  to the apparent wind before `do_step`, apparent wind direction from the true wind at a fixed
  10 m reference height plus `−ship_velocity_vector − motion_preview(...)`, with the `NOTE` about
  the water plane height), `ship_velocity_vector` (along `−zero_direction_vector`), the
  `_with_ship_velocity_vector` variants, `simulate_steady_state_condition_with_ship_velocity_vector`
  (calls the real `do_step` in a loop), and the thrust in the loading optimization (`NOTE`, bug 8).
- `wind/environment.rs`: `apply_inflow_corrections` (height = world control point along
  `up_direction`, correction angle around the world `up_direction`),
  `apparent_wind_direction_from_condition_and_linear_velocity`,
  `apparent_wind_direction_from_velocity_based_on_rotation_axis`, and
  `apparent_wind_direction_from_velocity_and_line_force_model` (controller; first world span line
  as the axis, reference chord transformed with the pose). `wind/inflow_corrections.rs`
  (`correct_velocity_single_sail`, `rotate_around_axis`).
- `controller/input.rs` (`new_from_velocity`, `NOTE` from step 6) and `controller/measurements.rs`
  (`measure_apparent_wind_direction` uses `felt_*_velocity_minus_rotational_motion`, world axes).
- The FMU: `ship_velocity_vector` (the linear motion velocity in world axes with
  `use_motion_velocity_linear_as_freestream` or `steady_state`), the freestream and the
  steady-state calls with `_with_ship_velocity_vector`, and `update_motion` (item 14: the ship
  velocity moves from the freestream to `U_ref` in step 8).
- pystormbird and cstormbird: the complete sail model functions with `ship_velocity_vector` and
  the `time_step` argument of item 18. The Python `CompleteSailModel` has no access to the motion
  input of its simulation (the Python reference only runs complete sail model cases without
  motion).
- stormbird_setup (Python, mirrors the Rust conventions): `wind/wind_environment.py` (ship
  velocity along `zero_direction_vector`, apparent wind direction), `wind/force_tuning.py` (tuning
  of the corrections from measured forces, uses
  `apparent_wind_direction_from_condition_and_linear_velocity`), `wind/inflow_corrections.py`, and
  `lifting_line/complete_sail_model.py` (`thrust_direction` and the chord direction derived from
  `zero_direction_vector`).

**Open decisions to settle with the user before step 8** (proposals in parentheses are only a
starting point):

1. **Where the inflow corrections are applied.** The design applies them to the translational part
   of the felt velocity, `C(Rᵀ u_air − v_B)`, but today the complete sail model applies them to the
   freestream before `do_step`, with the `WindEnvironment` that it owns, and the `Simulation` knows
   nothing about them. Options: (a) the simulation (or the line force model) owns the corrections,
   and the felt-velocity function applies them; (b) `do_step` takes the corrections as an optional
   argument; (c) they stay in the complete sail model, which gives the simulation the freestream
   `C(W − V) + V` with `V` the translational velocity from the motion preview (exact, as `C` is a
   linear map: a scale and a rotation). (c) is the smallest change, but keeps the preview and
   splits the felt velocity over two places; (a) is closest to the design.
2. **The corrections in the body frame.** Which axis the correction angle is applied around (today
   the world `up_direction`), and whether the height used for the lookup is measured in the body
   frame (relative to the ship, not changed by heave and roll) or above the water plane. Also the
   sign conventions of the new body-frame reference direction and axis (defaults `(1, 0, 0)` and
   `(0, 0, −1)`), and where the new fields live (the corrections or the wind environment), with the
   JSON of existing setups unchanged.
3. **The apparent wind direction for the lookup.** From which velocity and point: today the steady
   true wind (no gusts) at a fixed 10 m reference height plus the ship velocity, the same for all
   sails, without induced velocities. Options: keep a reference height (and fix the water plane
   `NOTE`), or use the felt translational velocity at the control points of each sail.
4. **Complete sail model API.** How the scalar ship velocity becomes `U_ref = R (U_ship ·
   thrust_direction)`: does each `do_step` / steady-state call set the reference frame velocity of
   the simulation (and what if the user also sets it with `set_motion`)? What happens to the
   `_with_ship_velocity_vector` variants (removed, or kept with a world-axes `U_ref`), to
   `ship_velocity_vector`, and to `freestream_velocity` (the true wind only?). The `time_step`
   argument of item 18 is removed. The same questions for pystormbird and cstormbird, and whether
   the Python `CompleteSailModel` gets access to `set_motion` of its simulation.
5. **Steady-state calls bypass the tracker (bug 9).** The motion they use (current pose and `U_ref`,
   `Static`?), and how the simulation solves without reading or writing the history (a separate
   method on `Simulation`?). Also the scope: today the steady-state calls also step the wake
   (dynamic wake included), reset the dynamic stall models, and leave the controller output (wing
   angles and internal states) in the model. The plan only promises that the *tracker* is left
   unchanged; decide whether the wake, the dynamic stall state and the wing angles should also be
   restored, or only documented.
6. **Controller (bug 7).** The freestream-based path computes the felt velocity with the single
   function (with which motion: the pending motion through the preview?), and
   `ControllerInput::new_from_velocity` takes body axes. The measurements from the result use the
   body felt velocity directly; the `felt_*_velocity_minus_rotational_motion` helpers (world axes)
   are then only kept if something else needs them.
7. **The FMU in step 8.** `use_motion_velocity_linear_as_freestream` moves to `U_ref` (item 14);
   the steady-state mode then also uses `U_ref`. Confirm that the parameter itself is only renamed
   in step 11, and how the FMU harness maps the cases.
8. **stormbird_setup.** The inflow-correction tools and the conventions in
   `wind_environment.py` and `complete_sail_model.py` follow the Rust code, and would give wrong
   directions (silently) after step 8. The plan lists them for step 11; decide whether they move to
   step 8.
9. **Commit order.** Proposal: (1) restructuring, behaviour-preserving for all cases that are not
   listed; then one commit per bug fix. Bugs 6 and 11 both change the corrections and may be hard
   to separate; decide whether they can share a commit (with both rows of the bug table).

**Reference cases.** The expected-change tables list `bug6`, `bug7`, `bug8`, `bug9` and `bug11`
(and the FMU `fmu_steady_state_optimize_loading_rotated_pose`). The readiness check found more
cases that combine a rotated pose with a controller or the ship velocity, and may also change in
step 8: `csm_time_domain_controller_roll_heading`, and the FMU cases
`fmu_finite_difference_ship_translation_controller`, `fmu_given_body_velocity_as_freestream_degrees`
(ship velocity in the freestream, item 14), `fmu_given_world_velocity`, `fmu_model_switch`,
`fmu_moving_average_heading_across_pi` and `fmu_steady_state_rotated_pose`. At the start of step 8,
predict for each of these whether and why it changes (and by which bug), and add the cases to the
tables and the bug table *before* regenerating, as the rules require. A case that changes without a
listed reason is a regression.

**Not part of step 8:** the wing angle rate (step 7), the removal of the old stormath types (step
9), the actuator line boundary (step 10), the FMU body-frame outputs and the renamed parameter
(step 11).

### Step 8 decisions

Settled with the user (2026-12-08), for the open decisions in [Step 8 hand-over](#step-8-hand-over):

1. **The inflow corrections are applied on the felt velocity**, as in the design:
   `C(Rᵀ u_air − v_B)`, before the rotational terms are subtracted, in the single felt-velocity
   function. The simulation therefore knows the corrections (the complete sail model gives them
   from its wind environment; the JSON location of the corrections is not changed).
2. **The height for the lookup is measured in the body frame, before any rotation** (the height of
   the reference geometry above the body origin, along the body up direction), so that it is
   independent of the motion (heave, roll, pitch) and of the wing angles. For the identity pose this
   is the same as today (world height along `up_direction`).
3. **The height where the apparent wind direction for the lookup is defined is a setting of the
   corrections** (e.g., `apparent_wind_reference_height`, default 10 m, today's value), as the
   corrections are tuned from CFD data at a chosen height. **No extra freestream point** (decided:
   it would break the structure of the freestream points). The felt translational velocity
   `Rᵀ u_air − v_B` at the reference height is **interpolated from the existing freestream points**
   (the control points, always available along the span), linearly in their body-frame height
   (item 2). Proposed details, to check during the implementation: interpolate per wing along its
   own control points, and use the nearest end point (constant extrapolation) when the reference
   height is outside the span. For a uniform wind and no rotation, all wings then get the same
   direction, as today. The lookup now sees the actual wind at the points, including gusts, while
   today only the steady part of the wind is used.
4. **Complete sail model API: confirmed.** The user wants a clean, simple
   API; the complete sail model does not need to support all cases of the raw `Simulation`.
   The complete sail model owns the reference frame velocity, which always follows a
   scalar `ship_speed` argument of every call (`do_step`, steady state, optimal steady state):
   `U_ref = R (U · thrust_direction)`, with the pose of the call (the ship moves *along*
   `thrust_direction`, default `(−1, 0, 0)`, as today). The rest of the motion (heading, heel,
   seakeeping motion relative to the frame that moves with the ship) is given with
   `CompleteSailModel::set_motion`, which forwards to the simulation and gives an error if the
   motion contains a `reference_frame_velocity`. The `_with_ship_velocity_vector` variants,
   `ship_velocity_vector` and the `time_step` argument of item 18 are removed;
   `freestream_velocity(wind_condition, time)` only gives the true wind at the freestream points.
   Cases that need a general `U_ref` (drift, current) use the `Simulation` directly, as the FMU
   does.
5. **Steady-state calls are without dynamic effects.** A steady-state call on the complete sail
   model can assume a model without dynamics (dynamic wake, added mass, dynamic stall, etc.): it
   bypasses the tracker (zero velocities from history and zero flow acceleration, bug 9), and uses
   only the current pose. An explicit separation between steady and dynamic simulations (what a
   steady-state call does on a model with dynamics, and the wake, dynamic stall and controller
   state it leaves behind) is **not** part of this rework: the user will come back to it in a
   separate update. Noted in `known_missing_features_and_minor_bugs.md`.
6. **Controller in the body frame.** The result-based measurements use the body-frame felt
   velocity, and the apparent wind direction is measured around the stored wing rotation axis.
   Confirmed: the freestream-based update (before `do_step`) uses the single
   felt-velocity function with the pending motion (`motion_preview`), including the inflow
   corrections and without induced velocities.
7. **FMU:** confirmed. `use_motion_velocity_linear_as_freestream` moves to `U_ref` in step 8
   (item 14), and the parameter is only renamed in step 11.
8. **stormbird_setup moves to step 8:** the inflow-correction tools (`force_tuning.py`,
   `inflow_corrections.py`) and the conventions in `wind_environment.py` and
   `complete_sail_model.py` are updated together with the Rust code (the rest of the
   stormbird_setup work stays in step 11).
9. **Commit order:** restructuring first, then one commit per bug fix; bugs 6 and 11 may share a
   commit (with both rows of the bug table).

Settled with the user at the start of step 8 (2026-12-08):

10. **The ship velocity does not follow roll and pitch.** `U_ref` of the complete sail model is the
    ship speed along the *horizontal* part of the body-frame `thrust_direction`: `R thrust_direction`
    is projected onto the plane normal to the world `up_direction` of the wind environment and
    normalized, so `U_ref = U · normalize(proj(R thrust_direction))`, with magnitude `U` along the
    heading. This replaces `U_ref = R (U · thrust_direction)` in item 4 and in
    [Wind and ship directions](#wind-and-ship-directions). With the full rotation, the ship velocity
    would get a vertical part that oscillates with pitch and roll, and a symmetry plane would give an
    error. The same for the identity pose. A thrust direction that is vertical in the current pose
    gives an error.
11. **Defaults of the new body-frame fields of the corrections are fixed**, as in the plan
    (`(1, 0, 0)` and `(0, 0, −1)`), also for wind environments with other directions. Setups with a
    non-default `zero_direction_vector` or `wind_rotation_axis` and inflow corrections must set the
    new fields; stated in the change log.
12. **`apply_controller_based_on_freestream` gets a `ship_speed` argument** (as
    `apply_controller_based_on_wind_condition`), so that the felt velocity of the freestream path
    uses the reference frame velocity of the next step.
13. Implementation choices (decided by the agent, can be revisited): the corrections are stored on
    the `LineForceModel` (set from the wind environment by the complete sail model builder), as the
    felt-velocity function lives there; they are applied at the control points only, in
    `felt_ctrl_points_freestream_velocity` (as before step 8: the span points, which only feed the
    dynamic wake, are not corrected, and the corrections are defined at the control points); the
    angle correction rotates around the body up direction of the corrections; a steady-state call
    leaves a pending motion input untouched.
14. **Commit order in practice** (deviation from item 9, decided by the agent): bugs 6 and 11 can
    not be separated from the restructuring (the corrections on the felt velocity in the body
    frame *is* the fix of both), so the first commit is the restructuring together with bugs 6
    and 11. Bugs 7, 8 and 9 follow in separate commits; until then, their code paths keep the old
    behaviour with a `NOTE`, and their reference cases are unchanged.

### Step 8 progress

- [x] Commit 1 (2026-12-08): restructuring, and bugs 6 and 11 (see item 14 of
  [Step 8 decisions](#step-8-decisions)).
  - Inflow corrections in the body frame: new fields `reference_direction`, `rotation_axis` and
    `apparent_wind_reference_height` (serde defaults), `check()`, the apparent wind direction per
    wing interpolated in body height from the control points, and the angle correction with a
    quaternion around the up direction of the corrections. They are stored on
    `LineForceModel::inflow_corrections` (set by the complete sail model builder) and applied in
    `felt_ctrl_points_freestream_velocity`.
  - Complete sail model: the API of item 4 and item 10 (`set_motion`, `ship_direction`,
    `reference_frame_velocity_from_ship_speed`, the steady and optimal versions
    `_with_reference_frame_velocity`, `freestream_velocity(wind_condition, time)` with the true
    wind only, `apply_controller_based_on_freestream` with `ship_speed`). The builder checks the
    corrections, and that a symmetry plane is normal to the wind `up_direction`.
  - `Simulation::do_steady_state_step` (no history, pending motion untouched) is added, but only
    used by the bug 9 commit.
  - Controller in the body frame: `measure_apparent_wind_direction` and
    `ControllerInput::new_from_velocity` take body felt velocities, and the apparent wind direction
    is measured around the stored wing rotation axis. The result helpers
    `felt_*_velocity_minus_rotational_motion` return body axes.
  - Wind environment: the functions for the corrections and the controller are removed;
    `apparent_wind_direction_from_condition_and_linear_velocity` uses the height above the water
    plane (fixes the `NOTE` about the water plane height; no reference case uses a water plane
    height).
  - Interfaces: FMU (`U_ref` from the linear motion velocity in the as-freestream and steady
    modes, item 14 of step 4); cstormbird (new `complete_sail_model_set_motion`,
    `..._reference_frame_velocity_from_ship_speed`, the `_with_reference_frame_velocity` steady
    functions; `ship_velocity` on `apply_controller_based_on_freestream`; the
    `_with_ship_velocity_vector` functions removed); pystormbird (the same for the complete sail
    model, plus `Simulation.set_inflow_corrections`, needed by the force tuning in
    stormbird_setup, and the removed
    `WindEnvironment.apparent_wind_velocity_vectors_at_ctrl_points_with_corrections_applied`);
    stormbird_setup (decision 8: the new correction fields, `InflowCorrections.apparent_wind_direction`,
    `linear_velocity_from_ship_velocity` along the horizontal part of a required
    `thrust_direction`, `from_simulation_result` in body axes with a check of the identity
    rotation, the force tuning through `set_motion` with `U_ref` and `set_inflow_corrections`, and
    the water-plane height fix of the apparent wind direction).
  - Tests: new `lifting_line/tests/inflow_corrections.rs` (bug 6: ship speed, finite-difference
    translation and apparent wind give the same corrected forces; bug 11: heading with the wind
    rotated by the same angle and a translation gives the same corrected forces; the corrections
    change the forces), complete sail model tests (ship speed is `U_ref`, ship velocity is
    horizontal along the heading, an error for a motion with `U_ref`, an error for a symmetry plane
    that is not normal to the up direction), unit tests of the corrections, cstormbird tests
    (`reference_frame_velocity_gives_the_same_results_as_ship_speed`, `motion_can_be_set`). The
    force tuning was checked by hand (tuned corrections recovered, and the same forces from the
    Rust complete sail model with the tuned corrections), as stormbird_setup has no test suite.
  - Tests run (2026-12-08), all pass: stormbird `cargo test --release` (279 passed, including the
    reference harness), also with `--features parallel`, `--features single_precision` and
    `--features padded_spatial_vectors`; the FMU (38, including its reference harness);
    cstormbird; tabulated_motion and cpp_actuator_line build; pystormbird and pystormflow build;
    the Python reference (22 cases match); mypy on stormbird_setup (only the 4 errors in
    `velocity_corrections.py` that were there before).
  - Reference: only `bug6_corrections_with_ship_velocity_as_translation` and
    `bug11_corrections_with_heading_and_roll` changed, and were regenerated (manifest entries). The
    FMU cases (8) and the Python cases (22, none of them has motion, so bug 6 and 11 are not run
    there) are unchanged. The other cases from the readiness check
    (`csm_time_domain_controller_roll_heading` and the FMU cases with a rotated pose, a controller
    or the ship velocity in the freestream) are unchanged in this commit: they have no inflow
    corrections, and the controller measurements and `U_ref` give the same felt velocity as before.
    Some of them may still change with bugs 7–9.
- [x] Bug 7 (2026-12-08): the freestream controller path uses
  `motion_preview_with_reference_frame_velocity(time_step, U_ref)`, i.e., the pending motion with
  the reference frame velocity from the ship speed. The input is computed in the new public
  `CompleteSailModel::controller_inputs_from_freestream`, so that it can be tested.
  - Predicted before the run: only `bug7_controller_from_freestream_with_motion` changes, as it is
    the only case with a freestream-based controller and motion relative to the ship (the Python
    cases with a freestream controller have no motion, and the FMU uses the result-based
    controller). Confirmed: only this case changed (forces by up to about 6 % of their scale), and
    it was regenerated (manifest entry). The Python reference (22) and cstormbird are unchanged.
  - Test: `controller_inputs_from_freestream_and_from_the_result_agree_with_motion` (translation
    and rotation with finite differences and a ship speed; the freestream input is the same as the
    input measured on `solver_input_ctrl_points_velocity` of the result). It fails with the old
    at-rest motion (an angle of attack error of about 15 degrees).
  - Tests run: stormbird (280, also with `single_precision`), cstormbird, the Python reference.
- [x] Bug 8 (2026-12-08): the thrust in the loading optimization is the body force along the
  body `thrust_direction` (the result is in the body frame).
  - Predicted before the run: `bug8_optimal_loading_with_rotated_pose` and the FMU
    `fmu_steady_state_optimize_loading_rotated_pose` change only if the chosen loading changes;
    the identity-pose cases (`csm_steady_state_identity_pose`, the Python cases) can not change.
    Result: **no reference case changed**. With headings of 40 and 20 degrees, both thrust
    definitions choose the same loading among the tested ones. Noted in both harness READMEs.
  - Test: `optimal_steady_state_is_independent_of_the_heading` (headings 40, 120 and −150
    degrees, with the wind rotated by the same angle and a translation; same body forces as the
    identity pose). It fails with the old world-frame thrust (at −150 degrees, the old code
    chooses the neutral loading).
  - Tests run: stormbird (281, also with `single_precision`), the FMU (38, reference harness
    unchanged), the Python reference (22 cases match).
- [x] Bug 9 (2026-12-08): the steady-state loop of the complete sail model uses
  `Simulation::do_steady_state_step(iteration, STEADY_STATE_TIME_STEP, freestream, U_ref)`: the
  body at rest at the current pose, no flow acceleration, the tracker neither read nor changed,
  and a pending motion input kept. The check of `U_ref` against the symmetry plane (a panic, as
  before) is kept with the new `Simulation::check_reference_frame_velocity`. The documentation of
  `simulate_steady_state_condition` states what is still not restored (the wake, the dynamic stall
  models and the wing angles, see decision 5).
  - Predicted before the run: `bug9_repeated_steady_state_with_added_mass` changes (false
    added-mass force), and the other steady-state cases do not, as they have no added mass.
    Result: bug 9 changed as expected (the false added-mass force was up to about 6 % of the scale
    of the forces), but **the prediction missed** that the recorded `acceleration` of the other
    steady-state cases, `bug8_optimal_loading_with_rotated_pose` and
    `csm_steady_state_identity_pose`, also changes: it is now zero (only this series changed,
    checked against the old files). All three were regenerated, in stormbird and in the Python
    reference, with bug 9 in both manifests, and explained in both harness READMEs. The FMU
    steady-state cases do not record the acceleration and are unchanged.
  - Test: `steady_state_calls_do_not_use_or_change_the_time_history` (added mass, a time history
    of heave and pitch with finite differences, then a pending motion and steady-state calls at
    three wind speeds: the same results as fresh models at the same pose, zero added-mass force,
    the tracker unchanged, and the next time step the same as for a model without the steady-state
    calls). It fails with the old loop (the tracker changes).
- [x] Finishing (2026-12-08): stormbird `cargo test --release` (282 passed, including the
  reference harness), also with `--features parallel`, `--features single_precision` and
  `--features padded_spatial_vectors`; the FMU (38, reference harness unchanged); cstormbird;
  cpp_actuator_line, tabulated_motion, stormflow and pystormflow build; the Python reference
  (22 cases match). No clippy warnings in the files changed in step 8.

Notes for the later steps:

- **Step 7:** a steady-state call of the complete sail model changes the local wing angles (the
  steady-state controller output) without the tracker, so the previous wing angles in the tracker
  are those of the last time step. A time step after a steady-state call therefore sees a wing
  angle rate from the change. This is part of the separation between steady and dynamic
  simulations that is left for later (decision 5), but the wing angle rate of step 7 should be
  checked with this sequence in mind.
- **Book (step 12):** `lifting_line/complete_sail_model.md` (the `_with_ship_velocity_vector`
  methods, the freestream with the apparent wind and corrections, the FMU description with
  `freestream_velocity_with_ship_velocity_vector`), `utils/wind_environment.md` (the corrections
  in the body frame, the new fields, the per-wing apparent wind direction at the reference
  height), `utils/control_system.md` (body-frame measurements, rotation axis), and the Python and C
  chapters (`set_motion` on the complete sail model, `Simulation.set_inflow_corrections`).

### Step 7 progress

Decisions made during the step (by the agent, can be revisited):

- **The wing angle rates are part of `AppliedMotion`** (`wing_angle_rates: Vec<Float>`, one per
  wing), so the motion that was used in a step, including the wing angles, is in the result, and
  the felt-velocity functions take the whole motion (`&AppliedMotion`) instead of the body velocity
  only. `AppliedMotion` is therefore `Clone`, not `Copy`, and `AppliedMotion::at_rest` takes the
  number of wings. The felt-velocity function asserts one rate per wing, so a motion built for
  another model can not be used by mistake.
- **The rates are computed in `KinematicsTracker::resolve`** (with the current local wing angles as
  a new argument), not in `commit_motion`, so that the previews (`motion_preview`, used by the
  controller and the FMU input checks) and the time step use the same rates. The tracker no longer
  stores the rates separately (`wing_angle_rates()` is removed); they are in `previous_motion`.
  The rates are computed for every `BodyVelocityInput`, also `Static` and no motion set, as the
  plan defines them only from the change of the wing angles. `continue_motion_from` carries over
  the body motion only, with zero wing angle rates of the new model.
- **One place for the rotational terms:** `LineForceModel::rotational_motion_velocity(point,
  wing_index, motion)` gives `ω_B × x_B + ω_k a_k × (x_B − p_k)`, used by the felt velocity at the
  control points (after the inflow corrections, as for the body rotation) and at the span points.
- **The wing rotation uses a `RigidTransform<Body, Body>`** from
  `WingRotationAxis::wing_angle_transform` (quaternion around the axis direction, translation
  `p − R p`), applied per wing in `update_body_geometry`. This replaces `rotate_around_axis` in
  `data_update.rs` (round-off only for the chords, see the test change below).
- **Not changed (open point for the user):** the result helpers
  `felt_*_velocity_minus_rotational_motion` (controller measurements from the result) only remove
  the body rotation, not the wing angle term, as the result does not contain the rotation axes.
  The term is zero at the control points of straight wings with the default axis; for other wings
  the measured apparent wind direction includes the velocity of the wing's own rotation in the
  previous step. Documented on the helper. The freestream controller path (preview) uses the
  current wing angles, so the controller's own change is not part of its input (documented on
  `controller_inputs_from_freestream`).
- **Steady-state calls followed by a time step** (note from step 8): the steady-state call leaves
  the wing angles at the steady-state controller output without changing the tracker, so the next
  time step sees the change as a wing angle rate. This follows from decision 5 of step 8 and is
  documented on `simulate_steady_state_condition`; no code change.

- [x] Commit 1, bug fix 5 (2026-12-08, `320473e`): the local wing angle rotates the span lines,
  control points and chord vectors around the stored axis.
  - Predicted before the run: only `bug5_kinked_wing_with_wing_angle` changes (the only case with a
    wing that is not straight; its wing angle is constant, so the rate of commit 2 is zero there).
    Confirmed: only this case changed in the stormbird reference (forces by about 5 % of their
    scale) and in the Python reference; regenerated in both, with manifest entries and README
    notes. The Python file agrees with the new stormbird reference within `1e-9`. The FMU
    reference (8 cases) is unchanged.
  - Tests: `kinked_wing_is_rotated_as_a_whole_around_the_default_axis` (bug 5, against the
    rotation written out; fails on the old code), `wing_is_rotated_around_an_offset_axis`, and
    `default_rotation_axis_does_not_move_straight_wings` (replaces the step 3 test that expected
    unmoved span lines for all wings, including the kinked one). `test_wing_angles` compared the
    chords with `assert_eq!` against `rotate_around_axis`; it now uses a round-off tolerance.
- [x] Commit 2, wing angle rate in the felt velocity (feature, behaviour-preserving for all
  reference cases): the decisions above.
  - Predicted before the run: no reference case changes, as all cases with a changing wing angle
    (`dyn_foil_added_mass_changing_wing_angle_given_body`, the controller cases) have straight wings
    with the default axis. Confirmed: stormbird (26), FMU (8) and Python (22) references match.
  - Tests, new `lifting_line/tests/wing_angle_motion.rs`: the felt velocity at the control points
    and span points of three wings (straight with the default axis, kinked, and straight with an
    offset axis) with a heading, against the velocity written out, with zero velocity at the
    control points of the straight wing; zero rates for unchanged wing angles; the added mass on a
    rotor without spin rotated by the wing angle around an offset axis in calm air, against
    `F = −C m_ref (Ω ẑ × V)` (relative error `(Ω h)²/3`, as in the steady turn); and a controller with
    a rate limit and one time step between updates never gives a rate above the limit (and reaches
    it). Also `controller_uses_the_stored_axis_and_gyroscopic_moments_use_the_span`, for the
    verification item of the same name (an axis that differs from the span: the measured apparent
    wind direction turns the chord into the velocity around the axis, and the gyroscopic moment
    uses the span direction), which had no test yet. New tracker test
    `wing_angle_rates_from_the_previous_step` (first step against the initial
    angles, preview equals the step, unchanged angles give zero).
  - Interfaces: the FMU (felt velocity of the input check takes the motion; a test helper clones
    the motion). cstormbird, pystormbird, pystormflow, cpp_actuator_line, tabulated_motion and
    stormflow needed no changes.
  - Change logs: stormbird (bug fix 5, the feature, the `AppliedMotion` and felt-velocity API, the
    tests) and the FMU.
- [x] Tests run (2026-12-08), all pass: stormbird `cargo test --release` (290 passed, including the
  reference harness), also with `--features parallel`, `--features single_precision` and
  `--features padded_spatial_vectors`; the FMU (38, reference harness unchanged); cstormbird;
  tabulated_motion; cpp_actuator_line; stormflow; pystormbird and pystormflow build; the Python
  reference (22 cases match). No new clippy warnings in stormbird.

Notes for the later steps:

- **Step 9:** `rotate_around_axis` is no longer used in `line_force_model/data_update.rs`. The
  remaining production use in stormbird is `wind/environment.rs` (the wind direction from
  `zero_direction_vector`); the others are in stormath (`rigid_body_motion.rs`,
  `transformations.rs`, which step 9 removes) and in tests.
- **Book (step 12):** `move_line_models.md` (the wing angle rotates the whole wing around the stored
  axis, not only the chords around the first span line; the wing angle rate and its velocity in
  the felt velocity; the spikes from controllers without a rate limit for wings that are not
  straight, see risk 4 in [Where challenges are expected](#where-challenges-are-expected)),
  `building_line_model.md` (the `rotation_axis` of the wing builder),
  `utils/control_system.md` (rate limit and wing angle rates, the bursts with
  `time_steps_between_updates > 1`), and the result format (`motion.wing_angle_rates`).

### Step 9 end state

Decided with the user after step 1 (2026-12-08). Goal: one way to define and apply a rotation,
the `rotation` and `frame` modules. The removal is done in step 9, and not earlier, because the
old helpers are still used by the code that steps 4–8 replace (`RigidBodyMotion`, the FMU, the
old coordinate-system tests), and `SpatialVector::rotate` is the independent reference that the
quaternion is tested against while the rework is checked against the old results.

Already done in step 1 (safe, nothing used them): `SpatialVector::translate`, `rotate_xyz` and
`rotate_around_point` removed, `rotated_system_axes` made private, and `RotationType` moved to
`stormath::rotation` (`rotation/rotation_type.rs`), with a temporary re-export from
`spatial_vector::transformations`.

End state after step 9:

- `rigid_body_motion.rs` is removed (`RigidBodyMotion`, `angular_velocity_from_rotation_change`).
- `spatial_vector/transformations.rs` is removed, with all its remaining `SpatialVector`
  functions: `rotate`, `rotate_around_coordinate_axis`, `from_rotated_to_global_system`,
  `in_rotated_coordinate_system`, `moment_in_new_coordinate_system`, and the private
  `rotated_system_axes`.
- `rotate_around_axis` (Rodrigues) is also removed. Its remaining uses (today in
  `line_force_model/data_update.rs`, `wind/environment.rs`, `wind/inflow_corrections.rs` and some
  tests) become `Quaternion::from_axis_angle(axis, angle).rotate_vector(v)` (or a
  `RigidTransform`), which only changes the results at round-off level. Note: an axis of zero
  length gives no rotation in both.
- The `RotationType` re-export in `spatial_vector::transformations` is removed; all imports use
  `stormath::rotation::RotationType` (stormbird, the FMU and the tests still use the old path
  until then).
- The quaternion tests that use `SpatialVector::rotate` as the reference
  (`from_euler_angles_agrees_with_spatial_vector_rotate`, and the comparisons with the old
  `RigidBodyMotion` and `angular_velocity_from_rotation_change`) are changed to an independent
  reference that stays: explicit `Rz Ry Rx` matrices or chained single-axis rotations, so that the
  Euler-angle convention is still checked against something other than the quaternion code. The
  tests in `transformations.rs` that are still meaningful (Blender values, intrinsic yaw-pitch-roll
  equals extrinsic `XYZ`, all rotation types follow the axis order, negative axis and angle) are
  moved to `rotation/` against the quaternion.
- The `SpatialVector` module documentation and the book no longer mention the Euler-angle
  rotation functions.

### Step 9 progress

Done (2026-12-08), as listed in [Step 9 end state](#step-9-end-state). No decisions were needed;
choices made by the agent (can be revisited):

- **Independent test references are test helpers, not library code.** The tests that compared
  with `SpatialVector::rotate`, `rotate_around_axis`, `RigidBodyMotion` and
  `angular_velocity_from_rotation_change` now compare with small helpers in the `test_utils` of
  stormath and of stormbird (`cfg(test)`, so the code is in both crates):
  `rotate_around_coordinate_axis_reference` (the single-axis matrices written out),
  `rotate_with_euler_angles_reference` (the matrices in the order of the rotation type) and
  `rotate_around_axis_reference` (Rodrigues). The Euler-angle convention is therefore still checked
  against something other than the quaternion code.
- **stormath tests.** Removed with the modules: the tests of `RigidBodyMotion` (the
  finite-difference comparisons, the exactness for constant angular velocity and close to π) and of
  `transformations.rs`. Kept by moving them, against the quaternion: all rotation types follow the
  axis order, intrinsic yaw-pitch-roll equals extrinsic `XYZ` (both in `euler_angles.rs`); negative
  axis and angle, the angular velocity from Euler angles with all three angles varying and a large
  heading against a finite difference of the positions (all rotation types), and the angular
  velocity when the heading passes ±π (in `quaternion.rs`). Blender was already tested against the
  quaternion; constant angular velocity and close to π are covered by
  `body_angular_velocity_is_exact_for_constant_angular_velocity`. Renamed:
  `from_euler_angles_agrees_with_explicit_matrices`, `agrees_with_explicit_euler_matrices`
  (`rigid_transform.rs`, point, vector and inverse). Dropped: `moment_transformation` (the
  function is gone; `SimulationResult::to_world` is tested in stormbird).
- **Production code.** `WindEnvironment::true_wind_direction_vector` uses
  `Quaternion::from_axis_angle`, and the FMU (`motion_velocity_to_global`) uses
  `Quaternion::from_euler_angles(..).rotate_vector` instead of `from_rotated_to_global_system`.
  Both only change at round-off level; all references match.
- **stormbird tests.** `coordinate_systems.rs` converts the world result back with `Rxᵀ` written
  out (the rotation is around x only) and the moment as `Rᵀ(M_W − t × F_W)`, instead of
  `in_rotated_coordinate_system` and `moment_in_new_coordinate_system`; `vortex_panel.rs`,
  `linearized_solver.rs` and `test_setup.rs` use the quaternion (the rotation is only a setup);
  `geometry.rs` and `motion.rs` use the reference helpers.
- **Change log:** stormath (breaking changes, with the replacement of each removed function). No
  user-visible change in stormbird or the interfaces.
- **Tests run (2026-12-08), all pass:** stormath `cargo test --release` (60 unit + 4 doc tests;
  was 68, minus the 13 removed tests, plus 5 new or moved), also with
  `single_precision` and `padded_spatial_vectors`, no clippy warnings; stormbird (290, including
  the reference harness), also with `parallel`, `single_precision` (288) and
  `padded_spatial_vectors`; the FMU (38, reference harness unchanged); cstormbird;
  tabulated_motion; cpp_actuator_line; stormflow; pystormflow builds; pystormbird built into the
  test venv, and the Python reference (22 cases match).

Notes for the later steps:

- **Book (step 12):** `line_model/move_line_models.md`, `line_model/line_model_intro.md` and
  `line_model/force_calculations.md` still show the `RigidBodyMotion` struct and the
  `rigid_body_motion` field, which no longer exist (part of the planned rewrite of
  `move_line_models.md`).
- **Known bugs (step 12):** the item about `angular_velocity_from_rotation_change` in
  `known_missing_features_and_minor_bugs.md` (bug 1) refers to the removed function.
- stormbird_setup has its own Python `SpatialVector.rotate_around_axis`, used by
  `wind_environment.py` and two examples; it is not part of the Rust API, and is not changed.

### Step 10 decisions

Settled with the user at the start of step 10 (2026-12-08). Readiness check: most of the boundary
work was already done in steps 5 and 6 (sampled velocities rotated to body axes in
`ActuatorLine::solve`, projected forces rotated to world axes in
`update_sectional_forces_to_project`, `world_simulation_result` for the outputs), so bug 10 can no
longer occur, but had no test. The actuator line gets its own rewrite soon, so step 10 only checks
that the basics are correct, without new features.

1. **A fixed pose from the builder is allowed** (replaces "identity pose built in" in
   [Actuator line](#actuator-line)). The `translation` and `rotation` of the line force model
   builder place the sails in the CFD domain; the pose is constant during the simulation, so body
   and world differ but there is no motion. This is how the code already works (change log of step 5).
2. **"No motion" is not enforced strictly.** The only requirement is that the actuator line has no
   motion: no `set_motion`, and the body is at rest at the builder pose in every time step.
   `ActuatorLine::line_force_model` stays public (the CFD interfaces use it), even though
   `LineForceModel::set_pose` could change the pose. Motion in the actuator line is a later
   feature, and a strict rule would be outdated then.
3. **The CFD-facing fields and functions stay untyped** (`ctrl_points_velocity`,
   `sectional_*_forces_to_project`, the cell and point functions), documented as world frame. A
   deliberate exception to level 2 typing at the CFD boundary, to avoid changes in stormflow,
   `cpp_actuator_line` and pystormflow before the rewrite of the actuator line.

### Step 10 progress

Done (2026-12-08), behaviour-preserving (the actuator line has no reference cases; no result
changed):

- `actuator_line::motion_at_rest(&LineForceModel)` is the one place where the motion of the
  actuator line is made (the body at rest at the builder pose), used by `ActuatorLine::do_step` and
  the dynamic wake of the lifting line correction (before, the same `AppliedMotion::at_rest` call
  was written out in both).
- Documentation: `ActuatorLine` states that the sails are fixed at the builder pose, and which
  values are in the world frame (sampled velocities, points, forces to project) and which in the
  body frame (the simulation result).
- Test of bug 10, `projected_forces_are_in_the_world_frame` (`actuator_line/tests.rs`): with a
  rotated and translated builder pose, the projected forces equal the circulatory and drag forces of
  `world_simulation_result` (without realignment), and with and without realignment the circulation
  is the same as for the identity pose and the projected forces are the identity-pose forces
  rotated with the pose. Checked to fail when the body-frame forces are projected.
- Change log: stormbird (bug fix 10 and the test). No interface changed.
- Tests run (2026-12-08), all pass: stormbird `cargo test --release` (291 passed), also with
  `--features parallel`, `--features single_precision` (289) and `--features padded_spatial_vectors`;
  stormflow; `cpp_actuator_line` builds; pystormflow checks. No clippy warnings in `actuator_line`.

Notes for the later steps:

- **Book (step 12):** `actuator_line/simulation_overview.md` (the sails are fixed at the pose of the
  line force model builder, which can place them in the CFD domain; the simulation result is in the
  body frame, and the written results and pystormflow's `get_stormbird_simulation_result` are in the
  world frame, with `world_simulation_result`), `actuator_line/force_projection.md` (the projected
  forces are in the world frame), `actuator_line/stormflow.md` (the limitation about moving wings:
  motion is not supported in the actuator line at all).
- **Known bugs (step 12):** remove the actuator line item "Body-fixed output coordinate system".

### Revision: reference frame velocity as an argument to `do_step`

Decided with the user (2026-12-28), after all the steps were done. The reference frame velocity is
no longer part of the motion input, and no longer state of the simulation. It is a **required
argument to every `do_step`**, next to the freestream velocity, in the same way as for `solve` in
the steady mode:

- *Why:* the motion input is set before the time step because the pose moves the freestream
  points. The reference frame velocity does not affect any points (the wake points are only moved
  with `u_air − U_ref` inside the time step), and it belongs with the freestream velocity, as the
  two together describe the air relative to the frame. It also makes the dynamic mode match the
  steady `solve(freestream, U_ref)` and the complete sail model, which already took the ship speed
  in every call.
- *What goes away:* `MotionInput::reference_frame_velocity` and `with_reference_frame_velocity`,
  the "`None` keeps the current value" rule, the persistent value in `DynamicState`, the
  `reference_frame_velocity` field of `SimulationBuilder`, `set_reference_frame_velocity_of_next_step`,
  `motion_preview_with_reference_frame_velocity`, and the error in `CompleteSailModel::set_motion`.
- *What takes it as an argument instead:* `do_step`, `advance_motion`, `motion_preview` and
  `finite_difference_motion_preview`, i.e., everything that resolves the motion of a time step. The
  consistency residual still uses the reference frame velocity of the previous step, stored in the
  previous `AppliedMotion` in the tracker, and `AppliedMotion` still contains the value that was
  used.
- *Python:* `do_step` takes `reference_frame_velocity`, with a default of zero, as `solve` in the
  steady mode. C: an extra argument to the dynamic `do_step` function.
- Behaviour-preserving: the reference results only change in how the input is given.

This replaces the parts of [Reference frame velocity](#reference-frame-velocity) ("It is state, and
persists", the initial value in the builder, constant ship velocity without any motion input) and
[Motion input](#motion-input) (the `reference_frame_velocity` field) that say otherwise.

### Local dependencies

Nothing is published while this work is in progress. The new versions of stormath and stormbird
are only published when the rework is complete and verified, and the publishing is done by the
user, not as part of the steps.

All interface code and tests use the local crates. In step 0, every crate that depends on
stormbird or stormath gets a `path` next to the existing `version`, as `stormflow/Cargo.toml`
already does:

- `interfaces/pystormbird`, `interfaces/pystormflow`, `interfaces/cstormbird`,
- `interfaces/fmus/stormbird_lifting_line`, `interfaces/fmus/utils/tabulated_motion`,
- `interfaces/cfd_interfaces/cpp_actuator_line`.

The `version` field is kept, so that publishing later works unchanged (`cargo publish` replaces the
path dependency with the version). This is done before the reference is generated, so that the
interface reference outputs at the tagged commit are also built from the local code. Python tests
(stormbird_setup) use pystormbird built from the local crates.

## Open decisions

None at the moment. All decisions from the planning discussion (2026-12-07) are written into the
sections above. Decisions that are revisited during the implementation (e.g., how far the typed
frames go into the internals) are noted where they are made, with the reason.
