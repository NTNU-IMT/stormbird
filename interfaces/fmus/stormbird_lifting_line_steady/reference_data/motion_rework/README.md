# FMU reference data for the motion rework (steady FMU)

**Temporary.** The FMU part of the reference harness of the motion rework (see
`plans/motion_rework.md`, step 0 and "Verification", and the README of the stormbird harness in
`stormbird/src/lifting_line/tests/reference_data/motion_rework/`). Removed in the last step of the
rework. The reference is generated from the commit tagged `motion-rework-reference`.

The cases were made for the steady state mode of the single lifting line FMU,
`stormbird_lifting_line`, before it was split into a steady and a dynamic FMU
(`plans/simulation_mode.md`, step 1f). They moved here, unchanged, with their reference files and
their part of the case generator. The time-domain cases are in the dynamic FMU,
`stormbird_lifting_line_dynamic`, which also has the README of the harness as a whole.

## Contents

- `cases/`: the two steady-state cases, in the format of the old FMU (see the README of the dynamic
  FMU harness).
- `generate_fmu_cases.py`: the part of the case generator of the old FMU that made these cases. It
  reuses the helpers of the stormbird case generator.
- `reference/`: the outputs of the old FMU in each step, for both output coordinate systems
  (`Body` and `Global`).
- `manifest.json`: reference files regenerated in bug-fix commits (none so far).

## Adapter

The harness is `src/motion_rework_reference.rs`, a copy of the harness of the dynamic FMU, with an
adapter from the old FMU to the steady FMU:

- **Parameters:** `steady_state` (which must be `true`) is removed, and
  `steady_state_optimize_loading` is renamed to `optimize_loading`.
- **Inputs:** the linear motion velocity was the ship velocity in world axes. It is mapped to the
  `ship_speed` input, as its projection onto the direction of the ship at the pose of the step
  (`CompleteSailModel::ship_direction`). The mapping is checked to be exact, i.e., that the velocity
  has no other component; in both cases, the velocity is 6 m/s along the heading of 20 degrees,
  and the roll of 3 degrees does not change the direction of the ship. The translation and the
  angular motion velocity must be zero, as they were not used in the old steady state mode.
- **Outputs:** the steady FMU gives the forces and moments in the body frame, which are compared
  with the `Body` reference directly, and converted to the world frame with the pose of the sail
  model (no translation, so `F_W = R F_B` and `M_W = R M_B`) for the `Global` reference. The
  `calculated_motion_velocity_*` series are not outputs of the steady FMU; the harness checks that
  they are zero in the reference, as the old steady state mode had no motion.

## Running

```
cargo test --release fmu_motion_rework
```

`MOTION_REWORK_CASES` and `MOTION_REWORK_OUTPUT_DIR` work as in the stormbird harness. Never run the
ignored tests for checking: the generator rewrites the reference files.

## Cases that are expected to change

| Case | Bug | Step |
|---|---|---|
| `fmu_steady_state_optimize_loading_rotated_pose` | 8 | 8 |

`fmu_steady_state_optimize_loading_rotated_pose` did not change with bug fix 8 (step 8): with a
heading of 20 degrees, the thrust along the body thrust direction and the old thrust along the
world thrust direction choose the same loading among the tested loadings in all three wind
conditions, so the result is the same. Bug fix 8 is tested in the stormbird test
`optimal_steady_state_is_independent_of_the_heading`, where the old thrust chooses another
loading for a heading of −150 degrees.
