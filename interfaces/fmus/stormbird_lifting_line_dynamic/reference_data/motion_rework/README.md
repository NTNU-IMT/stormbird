# FMU reference data for the motion rework

**Temporary.** The FMU part of the reference harness of the motion rework (see
`plans/motion_rework.md`, step 0 and "Verification", and the README of the stormbird harness in
`stormbird/src/lifting_line/tests/reference_data/motion_rework/`). Removed in the last step of the
rework. The reference is generated from the commit tagged `motion-rework-reference`.

The cases were made for the single lifting line FMU, `stormbird_lifting_line`, before it was split
into a steady and a dynamic FMU (`plans/simulation_mode.md`, step 1). The time-domain cases are
here, in the dynamic FMU, and the two steady-state cases (`fmu_steady_state_rotated_pose` and
`fmu_steady_state_optimize_loading_rotated_pose`) moved to the steady FMU,
`stormbird_lifting_line_steady`, with their part of the case generator and the rows of the tables
below.

## Contents

- `cases/`: one JSON file per case: the FMU parameters file (`parameters`, without `rotation_type`,
  which the harness sets in every sail model), the
  `rotation_type`, and the FMU inputs that are set before each time step (`steps`; an input keeps
  its value until it is set again, as in an FMU importer). The inputs of the first step are also
  set before the initialization.
- `generate_fmu_cases.py`: the script that made the case files. It reuses the helpers of the
  stormbird case generator.
- `reference/`: the outputs of the FMU in each step, in the same neutral format as the stormbird
  reference (series: `force`, `moment`, `force_sail`, `moment_sail`, `input_power`, the
  measurements, `controller_section_models_internal_state`, the calculated motion velocities,
  `error_code` and `active_sail_model_index`), for both output coordinate systems of the sail
  models (`Body` and `Global`). The output coordinate system was removed from the sail models in
  step 6 of the rework, and the FMU then gave the world-frame (`Global`) forces and moments. Since
  step 1g of `plans/simulation_mode.md`, the FMU gives the body-frame forces and moments, which the
  harness compares with the `Body` reference directly, and converts to the world frame with the
  pose of the active sail model for the `Global` reference (`F_W = R F_B`,
  `M_W = R M_B + t × F_W`). The calculated velocities are in body axes since then, and are
  converted to world axes (`v_W = R v_B`, `ω_W = R ω_B`), as in the reference, and the calculated
  angular velocity is in the unit of the angle inputs since part 5 of step 1g, and is converted
  to radians per second. The calculated linear velocity was removed in part 2 of step 1g and is
  back since part 5, where it includes the reference frame velocity.
- `manifest.json`: reference files regenerated in bug-fix commits, as in the stormbird harness, or
  in a deliberate change of the FMU in another plan, with the plan, the step and the reason.

The cases still have the motion inputs of the old FMU (the translation, and velocities in world or
body axes, as given by `use_motion_velocity`, `motion_velocity_in_body_fixed_frame` and
`use_motion_velocity_linear_as_freestream`). Since step 1g of `plans/simulation_mode.md`, the FMU
has the rotation, the heave and body-fixed velocities, which are always used, as inputs, and the
harness maps the old inputs to them (`LegacyMotion` in the harness):

- The old linear velocity of the sails in world axes (finite differences of the translation, the
  given velocity, or the reference frame velocity plus the finite differences) is given as the
  body-fixed linear velocity, `v_B = R_nᵀ v_W`, and a given angular velocity in the same way.
- Without a given angular velocity (`use_motion_velocity` false), the angular velocity is the
  finite difference of the rotation, with the log map, as the old FMU computed it (zero in the
  first step).
- The vertical translation, `translation_z`, is the heave (since part 5 of step 1g; the cases use
  the default up direction). The horizontal translation can not be given, as the horizontal motion
  is the reference frame velocity, which is the horizontal part of the linear velocity.

The harness is `src/motion_rework_reference.rs`, which drives the FMU struct directly, as the other
tests of the FMU.

## Running

```
cargo test --release fmu_motion_rework
```

`MOTION_REWORK_CASES` and `MOTION_REWORK_OUTPUT_DIR` work as in the stormbird harness. The
reference is generated with

```
cargo test --release generate_fmu_motion_rework_reference -- --ignored
```

The tolerance is relative `1e-9` of the scale of each group, as in the stormbird harness. The cases
were checked to be well-conditioned with the ignored test `fmu_motion_rework_cases_are_well_conditioned`
(a relative perturbation of `1e-7` in the wind velocity changes the outputs by at most `1e-6`).

## When the reference is compared

The FMU changes in several steps of the rework (the motion input in step 4, body-frame outputs from
step 5/6, new parameters in step 11). The comparison must pass in every step where the FMU is not
changed deliberately. Where an FMU change is deliberate, the adapter part of the harness
(`prepare_parameters`, `set_input`, `LegacyMotion` and `record`) is updated so that the same physical case is run
and the outputs are converted to the same meaning, e.g., the body-frame outputs are converted to
world axes with the input pose for the `Global` reference, and the new parameter that replaces
`use_motion_velocity_linear_as_freestream` is set from the old one. The full comparison is done in
step 11, which for the FMU was moved to step 1g of `plans/simulation_mode.md`.

## Cases that are expected to change

| Case | Bug | Step |
|---|---|---|
| `fmu_added_mass_variable_time_steps` | 2 | 4 |
| `fmu_given_body_velocity_as_freestream_degrees` | 3 | 5 |
| `fmu_added_mass_variable_time_steps` | – | simulation_mode 1g |
| `fmu_finite_difference_ship_translation_controller` | – | simulation_mode 1g |
| `fmu_given_world_velocity` | – | simulation_mode 1g |
| `fmu_model_switch` | – | simulation_mode 1g |
| `fmu_moving_average_heading_across_pi` | – | simulation_mode 1g |
| `fmu_moving_average_heading_across_pi` | – | simulation_mode 1g, part 4 |
| `fmu_added_mass_variable_time_steps` | – | simulation_mode 1g, part 5 |
| `fmu_finite_difference_ship_translation_controller` | – | simulation_mode 1g, part 5 |
| `fmu_given_body_velocity_as_freestream_degrees` | – | simulation_mode 1g, part 5 |
| `fmu_given_world_velocity` | – | simulation_mode 1g, part 5 |
| `fmu_model_switch` | – | simulation_mode 1g, part 5 |
| `fmu_moving_average_heading_across_pi` | – | simulation_mode 1g, part 5 |

`fmu_given_body_velocity_as_freestream_degrees` changed with bug fix 3 (step 5): the ship velocity
is in the freestream and varies in time, and the wake points are now moved with the freestream of
the current time step instead of the previous one. The largest change is a few `1e-6` of the scale
of the forces.

The cases marked with simulation_mode 1g changed with the body-fixed motion inputs without
translation. In the first four, only the heave (`translation_z`, up to 0.2 m) can not be mapped,
as the vertical motion no longer moves the sails, which changes their height in the wind profile;
with `translation_z` set to zero, the old and the new FMU agree to below `1e-10` (checked with the
old FMU in a separate worktree). The largest change is a few `1e-3` of the scale of the forces in
the `Body` outputs, and larger in the `Global` moments, which no longer have a `t × F` term. In
`fmu_moving_average_heading_across_pi`, the input filter averages the body-fixed velocity instead
of the translation, which differs by up to `1.2e-1` of the scale of the forces while the heading
turns quickly; without the filter, the old and the new FMU agree to below `1e-12`. It changed
again in part 4 of step 1g, when the filter started to average the rotations as quaternions
instead of angle by angle, by up to `1e-3` of the scale of the forces and moments, as the roll and
the heading change at the same time.

In part 5 of step 1g, the heave input moves the sails vertically again, and the four cases with
`translation_z` changed back: their `Body` outputs agree with the reference from before part 2 (the
old FMU, with translation) to below `1e-12` of the scale of each series. The `Global` moments still
differ from that reference, as the horizontal translation is not part of the pose. In
`fmu_moving_average_heading_across_pi`, the filter now averages the angular velocity input (the
finite difference of the raw rotation, from the harness) instead of the FMU taking the finite
difference of the filtered rotation, which differs by up to `3e-2` of the scale of the forces;
without the filter, the FMU before and after part 5 agree to below `1e-15`. In
`fmu_given_body_velocity_as_freestream_degrees`, only the calculated linear velocity changed, as it
now includes the reference frame velocity.
