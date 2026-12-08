# FMU reference data for the motion rework

**Temporary.** The FMU part of the reference harness of the motion rework (see
`plans/motion_rework.md`, step 0 and "Verification", and the README of the stormbird harness in
`stormbird/src/lifting_line/tests/reference_data/motion_rework/`). Removed in the last step of the
rework. The reference is generated from the commit tagged `motion-rework-reference`.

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
  step 6 of the rework, and the FMU then always gives the world-frame (`Global`) forces and
  moments. The harness compares them with the `Global` reference directly, and converts them to the
  body frame with the pose of the active sail model for the `Body` reference
  (`F_B = Rᵀ F_W`, `M_B = Rᵀ (M_W − t × F_W)`).
- `manifest.json`: reference files regenerated in bug-fix commits, as in the stormbird harness.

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
(`prepare_parameters`, `set_input` and `record`) is updated so that the same physical case is run
and the outputs are converted to the same meaning, e.g., the body-frame outputs are converted to
world axes with the input pose for the `Global` reference, and the new parameter that replaces
`use_motion_velocity_linear_as_freestream` is set from the old one. The full comparison is done in
step 11.

## Cases that are expected to change

| Case | Bug | Step |
|---|---|---|
| `fmu_added_mass_variable_time_steps` | 2 | 4 |
| `fmu_given_body_velocity_as_freestream_degrees` | 3 | 5 |
| `fmu_steady_state_optimize_loading_rotated_pose` | 8 | 8 |

`fmu_given_body_velocity_as_freestream_degrees` changed with bug fix 3 (step 5): the ship velocity
is in the freestream and varies in time, and the wake points are now moved with the freestream of
the current time step instead of the previous one. The largest change is a few `1e-6` of the scale
of the forces.

`fmu_steady_state_optimize_loading_rotated_pose` did not change with bug fix 8 (step 8): with a
heading of 20 degrees, the thrust along the body thrust direction and the old thrust along the
world thrust direction choose the same loading among the tested loadings in all three wind
conditions, so the result is the same. Bug fix 8 is tested in the stormbird test
`optimal_steady_state_is_independent_of_the_heading`, where the old thrust chooses another
loading for a heading of −150 degrees.
