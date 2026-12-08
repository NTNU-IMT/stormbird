# Python reference data for the motion rework

**Temporary.** The Python (pystormbird) part of the reference harness of the motion rework (see
`plans/motion_rework.md`, step 0 and "Verification", and the README of the stormbird harness in
`stormbird/src/lifting_line/tests/reference_data/motion_rework/`). Removed in the last step of the
rework. The reference is generated from the commit tagged `motion-rework-reference`.

## Contents

- `run_reference.py`: the harness. It reads the case files of the stormbird harness (there are no
  separate Python case files), runs them through pystormbird, and writes or compares the outputs.
  The functions `apply_motion`, `run_simulation_case`, `run_complete_sail_model_case` and `record`
  are the Python test adapter, the only part that is rewritten when the Python API changes. The
  mapping is the same as in `adapter.rs` of the stormbird harness.
- `reference/`: the outputs in the same neutral format as the stormbird reference, for both output
  coordinate systems (`Body` and `Global`). Only the series that pystormbird exposes are recorded
  (`force_*` except viscous lift, `moment_total`, `moment_gyroscopic`, `sectional_force_total`,
  `circulation`, `angles_of_attack`, `felt_velocity`, `acceleration`, `ctrl_points_world`,
  `input_power`, and for the complete sail model `local_wing_angles` and `internal_state`). Since
  step 6 of the rework, `Body` is recorded from the result and `Global` from `result.to_world()`,
  as in the stormbird harness.
- `manifest.json`: reference files regenerated in bug-fix commits, as in the stormbird harness.

All `Simulation` cases are run. Only the complete sail model cases without motion and without
wing-angle inputs are run (22 of the 26 cases in total), as the mapping of the motion of the
complete sail model cases is only implemented in the stormbird adapter.

At generation, the Python outputs were checked against the stormbird (Rust) reference: all 22
cases agree within the tolerance below on every series that both record.

## Running

pystormbird must be built from the local crates (the interfaces use path dependencies during the
rework), e.g. with `maturin build --release` in `interfaces/pystormbird` and installing the wheel
in a separate environment. Run with `-I`, so that the `pystormbird` source folder is not imported
instead of the installed package:

```
python -I run_reference.py compare
python -I run_reference.py generate     # only at the tagged commit, or for a bug-fix regeneration
```

The tolerance is relative `1e-9` of the scale of each group (with the same acceleration floor as
the stormbird harness), and `1e-12` absolute for groups that are zero everywhere.

## When the reference is compared

The Python API changes in step 4 (motion input) and later steps. The comparison must pass in every
step where pystormbird is not changed deliberately; where it is, the adapter is updated so that the
same physical case is run and the outputs are converted to the same meaning (as for the stormbird
adapter). The full comparison is done in step 11.

The cases that are expected to change are the same as in the stormbird harness (the
`expected_changes` field of each case file), restricted to the cases that run in Python. As in the
stormbird harness, bug fix 9 (step 8) also changed the recorded `acceleration` of the other
steady-state cases, `bug8_optimal_loading_with_rotated_pose` and `csm_steady_state_identity_pose`
(see the README of the stormbird harness). Bug fix 5 (step 7) changed
`bug5_kinked_wing_with_wing_angle`, as expected, and the regenerated file agrees with the new
stormbird reference within `1e-9`.
