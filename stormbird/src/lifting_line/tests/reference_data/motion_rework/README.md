# Reference data for the motion rework

**Temporary.** This folder, together with the test module
`stormbird/src/lifting_line/tests/motion_rework_reference/`, is the reference harness of the
motion rework (see `plans/motion_rework.md`, step 0 and "Verification"). It checks that the rework
reproduces the results of the code from before the rework, and is removed in the last step of the
rework. The commit that the reference is generated from is tagged `motion-rework-reference`.

## Contents

- `cases/`: one JSON file per case, with the setup of the model and the input of each time step.
  The case files are the source of truth, and are not changed when the API changes.
- `generate_cases.py`: the script that made the case files (plain Python 3, no packages). Only
  documentation of how the cases were made; it is not needed to run the tests.
- `reference/`: the reference output of each case, in the neutral output format, for both output
  coordinate systems (`Body` and `Global`). The output coordinate system was removed from the line
  force model in step 6 of the rework; since then, the adapter records `Body` from the result,
  which is always in the body frame, and `Global` from the result converted with `to_world`.
- `manifest.json`: records every reference file that is regenerated in a bug-fix commit, with the
  bug number from the table in the plan. Changes from the simulation mode plan
  (`plans/simulation_mode.md`) are recorded with `"plan": "simulation_mode"`, the step and the
  reason, instead of a bug number.

## Running

```
cargo test --release motion_rework
```

runs the comparison of all cases (`motion_rework_reference_matches`), and a consistency check of
the files. Useful environment variables:

- `MOTION_REWORK_CASES=name1,name2`: only run these cases.
- `MOTION_REWORK_OUTPUT_DIR=<folder>`: write the new outputs to this folder, in the same format as
  the reference, e.g., to look at the differences in Python.

The reference is generated with the ignored test

```
cargo test --release generate_motion_rework_reference -- --ignored
```

It is only run for all cases at the tagged commit. In a bug-fix commit, only the cases that the fix
affects are regenerated, with `MOTION_REWORK_CASES`, and each regenerated file is added to
`regenerated` in `manifest.json`, e.g., `{"file": "bug2_added_mass_non_uniform_time_steps.json",
"bug": 2, "step": 4}`. The changes are then visible in the diff of the commit.

## Case format

The format only uses plain numbers and JSON values, see `case.rs` for the definitions. The motion
is given with the semantics of the new motion input in the plan, and the test adapter
(`adapter.rs`) translates it into calls to the current API:

- `kind`: `Simulation` (a lifting line `Simulation`, with the freestream from `freestream`) or
  `CompleteSailModel` (with the freestream from the wind environment, and an `action` per step).
- `rotation_type`: the `RotationType` of the Euler angles in the poses. It is set in the line force
  model builder by the adapter. The `setup` must therefore not contain `rotation_type`. (Before
  step 6 of the rework, the adapter also set the output coordinate system.)
- `setup`: the JSON of the `SimulationBuilder` or the `CompleteSailModelBuilder`. The initial pose
  of the builder is the pose before the first step. In most cases with finite difference velocities,
  it is the pose one time step before the first step, so that the first step has no velocity spike.
- `initial_reference_frame_velocity`: `U_ref` before the first step, in world axes.
- `freestream`: the true wind (air velocity relative to the ground), `Uniform` or `PowerLaw` (the
  velocity times `(z / reference_height)^exponent`, zero for `z <= 0`), as a function of the world
  position.
- `steps`: per step, `time`, `time_step`, and
  - `motion`: `null` (no motion set: the pose and `U_ref` are kept, no motion relative to the
    reference frame), or the pose (`translation`, `rotation` as Euler angles), the
    `body_velocity` (`"Static"`, `"FiniteDifference"` or `{"Given": {"linear", "angular",
    "frame"}}`, with total velocities relative to the ground), and `reference_frame_velocity`
    (`null` keeps the current value),
  - optional `local_wing_angles` and `internal_states`, set before the step,
  - for `CompleteSailModel` cases: `action` (`DoStep` with an optional controller update from the
    `Freestream`, before the step, or from the `SimulationResult`, after the step; `SteadyState`;
    `OptimalSteadyState`), and an optional `wind_condition` that overrides the one of the case.
    The ship velocity of the complete sail model is `U_ref`.
- `expected_changes`: the bug fixes (number and step in the table of the plan) that are expected to
  change the results of the case. Documentation only.
- `single_precision_check`: false for cases that are ill-conditioned in single precision by
  design (default true).

Mapping to the current API (adapter from step 4): for `Simulation` cases, the initial `U_ref` is
given to the simulation builder, the freestream is the true wind, and the motion of a step is given
directly to `Simulation::set_motion` (a step without motion makes no call). For the complete sail
model, `U_ref` is given as the ship velocity vector, as the model has no reference frame velocity
until step 8; `Given` velocities are converted to world axes with the new pose, minus `U_ref`, and
given to `set_motion` of the lifting line simulation without a reference frame velocity.

Mapping in the step 0 adapter: `U_ref` was subtracted from the freestream, so the motion velocities
of the `RigidBodyMotion` were relative to the reference frame. `Static` set the pose with zero
velocities, `FiniteDifference` used
`set_translation_and_rotation_with_finite_difference_for_the_velocity`, `Given` set the pose and
converted the velocities to world axes with the new pose, minus `U_ref`, and a step without motion
set the velocities to zero.

## Neutral output format

Each reference file has the case name, a format version, and for each output coordinate system a
list of time steps. Each time step has the `time` and a map from the name of a series to a list of
entries (three numbers for vectors, one for scalars). The series are listed in `output.rs`
(`group_of`). Vectors are in the output coordinate system, except the series that end in `_world`
and the pose, which are in world axes in both outputs.

## Tolerances

For each series, the largest difference over all entries and time steps must be below the relative
tolerance times the scale of the group of the series, i.e., the largest magnitude of any series in
the same group, case and output coordinate system (`output.rs`). Derived groups have a lower limit
on the scale (acceleration: velocity scale / smallest time step; angular velocity: velocity scale /
position scale), as they can be pure round-off in the reference.

- Double precision: relative `1e-9` for all series. All iterative solvers run a fixed number of
  iterations (zero convergence tolerances), so round-off can not change the number of iterations.
- Single precision (sanity check only): `1e-4` for the series that only depend on the motion and
  the geometry, `1e-2` for the results of the solvers.

The cases were checked to be well-conditioned when the reference was made: running them in single
precision, i.e., with a perturbation of about `1e-7`, changes the forces, circulation and felt
velocities by at most about `3e-4` relative (except `bug1_rotation_close_to_half_turn`, which is
excluded from the single precision check). A change in the order of the operations in double
precision is therefore expected to change the results by far less than `1e-9`. Cases with angles
of attack close to stall, where the solvers can jump between solutions, were changed to avoid this.

Checks of the cases and the adapter that were done when the reference was made:

- `dyn_ship_velocity_as_reference_frame` and `dyn_ship_velocity_as_translation` give the same
  forces and circulation to about `1e-14` relative.
- `qs_roll_heading_given_body` and `qs_roll_heading_given_world` give the same results to round-off.
- The finite difference velocities in `qs_roll_heading_finite_difference` agree with the
  trapezoidal average of the analytical velocities in `qs_roll_heading_given_world` to about `1%`,
  which is the expected second-order error for this time step, so the Euler angle conventions of
  `generate_cases.py` and stormath agree.

## Cases that are expected to change

| Case | Bug | Step |
|---|---|---|
| `bug1_rotation_close_to_half_turn` | 1 | 4 |
| `bug2_added_mass_non_uniform_time_steps` | 2 | 4 |
| `bug3_height_varying_wind_heave_dynamic` | 3 | 5 |
| `dyn_yaw_rate_zyx_given_body` | 3 | 5 |
| `bug4_added_mass_chord_not_orthogonal_to_span` | 4 | 5 |
| `bug5_kinked_wing_with_wing_angle` | 5 | 7 |
| `bug6_corrections_with_ship_velocity_as_translation` | 6 | 8 |
| `bug7_controller_from_freestream_with_motion` | 7 | 8 |
| `bug8_optimal_loading_with_rotated_pose` | 8 | 8 |
| `bug9_repeated_steady_state_with_added_mass` | 9 | 8 |
| `bug8_optimal_loading_with_rotated_pose` (only `acceleration`) | 9 | 8 |
| `csm_steady_state_identity_pose` (only `acceleration`) | 9 | 8 |
| `bug11_corrections_with_heading_and_roll` | 11 | 8 |

`bug1_rotation_close_to_half_turn` did not change with bug fix 1 (step 4): the rotation in each
time step is π − 1e-3, while the old function only got the sign wrong within about 1e-6 of π. The
case still checks a rotation of almost a half turn in each step, with angles that are not wrapped.
Bug fix 1 is tested with rotations of π − 5e-7 in the unit tests of `lifting_line::kinematics`.

`bug8_optimal_loading_with_rotated_pose` did not change with bug fix 8 (step 8): with a heading of
40 degrees, the thrust along the body thrust direction and the old thrust along the world thrust
direction choose the same loading among the tested loadings in both wind conditions, so the result
is the same. Bug fix 8 is tested in `optimal_steady_state_is_independent_of_the_heading` (in
`lifting_line::tests::complete_sail_model`), where the old thrust chooses another loading for a
heading of −150 degrees. The same holds for the FMU case
`fmu_steady_state_optimize_loading_rotated_pose`.

Bug fix 9 (step 8) changed `bug9_repeated_steady_state_with_added_mass` as expected: the
steady-state calls no longer use the time history, so the false added-mass force from the change
of the flow between the calls and between the controller iterations (up to about 6 % of the scale
of the forces) is gone. It also changed the recorded `acceleration` of the other steady-state
cases, `bug8_optimal_loading_with_rotated_pose` and `csm_steady_state_identity_pose`, which was
not predicted when the cases were made: the flow acceleration of a steady-state call is now zero,
while the old steady-state iterations got an acceleration from the history. These cases have no
added mass, so the forces and all other series are unchanged. Both were regenerated with bug 9 in
the manifest. The FMU steady-state cases do not record the acceleration, and are unchanged.

`bug5_kinked_wing_with_wing_angle` changed with bug fix 5 (step 7), as expected: the local wing
angle (0.3, constant) now rotates the whole kinked wing around the default axis, so the span lines
above the kink move, while before only the chords were rotated. The forces changed by about 5 % of
their scale. The wing angle is constant, so the wing angle rate of step 7 is zero in this case. All
other cases have straight wings with the default axis, where the span lines lie on the axis, and
are unchanged.

`dyn_yaw_rate_zyx_given_body` changed with bug fix 3 (step 5), although the wind is uniform: the
reference frame velocity `U_ref` of the case varies in time (the ship speed is given in the
rotating body axes), and the old code moved the wake points with the freestream (wind − `U_ref`)
of the previous time step. The wake points are now moved with the freestream of the current time
step, which is the same time level as the finite difference velocity, so that a time-varying
`U_ref` is equivalent to the same motion given as translation (tested in
`lifting_line::tests::wake_convection`). The largest change is about `7e-4` of the scale of the
forces. The FMU case `fmu_given_body_velocity_as_freestream_degrees` changed for the same reason
(the ship velocity is in the freestream).

All other cases must reproduce the reference in all steps. Each bug-fix commit may only regenerate
the cases of its bug, unless the plan is updated with the reason.
