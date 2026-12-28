# Change log Stormbird lifting line FMU (steady)

This file contains an overview of the changes made to the steady Stormbird lifting line FMU, `stormbird_lifting_line_steady`. See the [Stormbird change log](../../../stormbird/CHANGELOG.md) for changes to the underlying models, and the [change log of the dynamic FMU](../stormbird_lifting_line_dynamic/CHANGELOG.md) for the history of the lifting line FMU before this FMU was split from it. The version of the FMU follows the version of Stormbird.

## 0.15.0 - unreleased
### Features
- New FMU for steady lifting line simulations, `StormbirdLiftingLineSteady`, split from the lifting line FMU, which is now the dynamic FMU, `StormbirdLiftingLineDynamic`. It replaces the steady state mode of the lifting line FMU (the `steady_state` parameter), with an interface that only contains what a steady simulation uses. Each call to `do_step` is an independent steady state simulation with the steady complete sail model of Stormbird 0.15.0, so the result only depends on the inputs of the step, not on the time or on earlier steps. Compared with the steady state mode of the lifting line FMU 0.14:
    - **Inputs:** the ship velocity is the new `ship_speed` input, the speed along the direction of the ship (the horizontal part of the `thrust_direction` of the sail model, rotated with the pose), instead of the linear motion velocity input. The pose is given by the rotation inputs only. The translation, the motion velocity and the time-domain inputs and parameters (`time_model_scale`, `use_motion_velocity`, `motion_velocity_in_body_fixed_frame`, `use_motion_velocity_linear_as_freestream`, `input_moving_average_window_size` and `number_of_iterations_before_building_model`) are not part of this FMU. The wind, the settings of the sails, `controller_loading` and `sail_model_index` are as before.
    - **Parameters file:** `steady_state` is removed, and `steady_state_optimize_loading` is renamed to `optimize_loading`.
    - **Outputs:** the forces and moments are in the body frame, i.e., in the axes of the ship, with the moments about the origin of the body. Before, they were in the world frame. The `calculated_motion_velocity_*` outputs are removed, as a steady simulation has no motion.
    - A sail model with dynamic settings for the lifting line simulation gives error code 3 from Stormbird, as a steady simulation can only use the quasi-steady wake (the same error code as the check of the lifting line FMU before).
    - A ship speed or rotation input that is not finite gives error code 15.
    - With the same inputs, the forces are the same as in the steady state mode of the lifting line FMU with the changes of 0.15.0 (see the bug fixes below, and the change log of the dynamic FMU for the changes that apply to both), apart from the frame of the outputs.
- The parameters file can be set up in Python with the new `LiftingLineSteadyFmuParameters` class in stormbird_setup 0.15.0.

### Bug fixes, compared with the steady state mode of the lifting line FMU 0.14
- The sail model no longer uses the time history of the simulation in the iterations, so a sail model with added mass gets no false added-mass forces from the change in the conditions between the communication steps. See the [Stormbird change log](../../../stormbird/CHANGELOG.md).
- With `optimize_loading`, the thrust is computed in the body frame, so it follows the heading of the ship. Before, a heading could give a different, wrong, optimal loading. See the [Stormbird change log](../../../stormbird/CHANGELOG.md).
- The inflow corrections are looked up with the apparent wind direction relative to the ship, so the corrected forces no longer change with the heading. See the [Stormbird change log](../../../stormbird/CHANGELOG.md).

### Breaking changes, compared with the steady state mode of the lifting line FMU 0.14
- The inflow corrections of a sail model are moved from `wind_environment.inflow_corrections` to the new top-level field `inflow_corrections` of the complete sail model, and need the new field `width` (in meters), the distance from a sail where its corrections become zero, which should be smaller than the distance between the sails. Sail models with the corrections in the wind environment give an error. The corrections are a smooth correction of the velocity field, which is applied at all freestream points, also in the dynamic wake. They have fields for the directions in the frame of the ship (`reference_direction`, `rotation_axis` and `apparent_wind_reference_height`); setups with a non-default `zero_direction_vector` or `wind_rotation_axis` must set them. See the [Stormbird change log](../../../stormbird/CHANGELOG.md).

### Other changes
- Depends on Stormbird 0.15.0 and Stormath 0.6.0, and on the new library crate `stormbird_fmu_common` with the code that is shared with the dynamic FMU.
