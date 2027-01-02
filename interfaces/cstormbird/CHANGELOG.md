# Change log cstormbird

This file contains an overview of the changes made to cstormbird, the C interface to the Stormbird library. The version number of cstormbird follows the version number of the Stormbird Rust library. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for changes to the underlying models.

## 0.15.0 - unreleased
### Breaking changes
- The complete sail model has one opaque type per simulation mode, following the simulation modes in Stormbird: `CompleteSailModelSteady`, with the `complete_sail_model_steady_*` functions, for steady-state conditions, and `CompleteSailModelDynamic`, with the `complete_sail_model_dynamic_*` functions, for time-domain simulations. `CompleteSailModel` and the `complete_sail_model_*` functions are removed. Both types are created from the same setup string, and passing a model of one type to a function of the other is a compile error in C.
    - Both types: `_new`, `_drop`, `_get_number_of_sails`, `_get_number_of_span_lines`, `_get_number_of_freestream_velocity_points`, `_freestream_velocity`, `_local_wing_angles`, `_set_local_wing_angles`, `_internal_state`, `_set_internal_state`, `_set_internal_state_linear`, `_set_internal_state_piecewise_constant`, `_has_controller` and `_reference_frame_velocity_from_ship_speed`.
    - Steady only, with the steady-state functions renamed without `steady_state_condition`: `complete_sail_model_steady_simulate` (was `complete_sail_model_simulate_steady_state_condition`), `_simulate_optimal` (was `_simulate_optimal_steady_state_condition`), and the same for their `_simple_output` and `_with_reference_frame_velocity` versions. The new `complete_sail_model_steady_set_pose` sets the pose of the ship (translation and rotation angles).
    - Dynamic only: `complete_sail_model_dynamic_set_motion`, `_do_step`, `_do_multiple_steps`, `_apply_controller_based_on_wind_condition`, `_apply_controller_based_on_freestream` and `_apply_controller_based_on_simulation_result`.
- The lifting line simulation also has one opaque type per simulation mode: `LiftingLineSimulationSteady`, with the `lifting_line_simulation_steady_*` functions, and `LiftingLineSimulationDynamic`, with the `lifting_line_simulation_dynamic_*` functions. `LiftingLineSimulation` and the `lifting_line_simulation_*` functions are removed. Both types are created from the same setup string, except that the steady type only accepts quasi-steady simulation settings: the dynamic wake is found by time stepping, so `lifting_line_simulation_steady_new` returns NULL, with error code 3, for dynamic simulation settings. See the Stormbird change log.
    - Both types: `_new`, `_drop`, `_get_number_of_sails`, `_get_number_of_span_lines`, `_get_number_of_freestream_velocity_points`, `_get_freestream_velocity_points`, `_local_wing_angles`, `_set_local_wing_angles`, `_internal_state`, `_set_internal_state`, `_set_internal_state_linear`, `_set_internal_state_piecewise_constant` and `_induced_velocities`.
    - Steady only: the new `lifting_line_simulation_steady_set_pose`, which sets the pose of the sails (translation and rotation angles), and `lifting_line_simulation_steady_solve`, which solves for a steady-state condition with a given reference frame velocity, without time history. The time of the result is zero.
    - Dynamic only: `lifting_line_simulation_dynamic_has_dynamic_wake`, `_set_motion`, `_do_step`, and the new `_restart`, which makes the next time step start the wake, the dynamic stall models and the flow history again.
    - `lifting_line_simulation_reset_previous_circulation_strength` is removed. Use the dynamic type, with `_restart` to start again.
- The seven motion functions of the lifting line simulation are replaced by one function, `lifting_line_simulation_dynamic_set_motion`, which sets the pose of the sails and how their velocity is found for the next time step. The removed functions are `lifting_line_simulation_set_translation_only`, `_set_rotation_only`, `_set_translation_and_rotation_with_finite_difference_for_the_velocity`, `_set_translation_with_velocity_using_finite_difference`, `_set_rotation_with_velocity_using_finite_difference`, `_set_velocity_linear` and `_set_velocity_angular`. The new function takes:
    - the translation and the rotation angles, which are applied at once,
    - the `body_velocity_type`, one of the new constants `STORMBIRD_BODY_VELOCITY_STATIC` (no velocity relative to the reference frame), `STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE` (from the change in the pose since the previous time step, over the time step of `lifting_line_simulation_dynamic_do_step`) and `STORMBIRD_BODY_VELOCITY_GIVEN`,
    - the linear and angular velocity, only for `STORMBIRD_BODY_VELOCITY_GIVEN`, and a flag for whether they are in the body fixed or the global coordinate system. Body fixed velocities are converted with the rotation of the same call, so the order of the calls no longer matters.

    The old functions changed the motion directly, and the motion was kept in the following time steps. Now, a time step without a call to `lifting_line_simulation_dynamic_set_motion` keeps the previous pose with no velocity relative to the reference frame. Calls that set the position with `_set_translation_only` or `_set_rotation_only`, and the velocity with `_set_velocity_linear` and `_set_velocity_angular`, become one call with `STORMBIRD_BODY_VELOCITY_GIVEN`. The finite difference functions become one call with `STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE`; the time step is no longer an argument.
- `lifting_line_simulation_dynamic_do_step` takes a new, required `reference_frame_velocity` argument after `nr_points`: the velocity of the reference frame relative to the ground in the time step, e.g., the velocity of a ship, as 3 doubles in world axes, in the same way as `lifting_line_simulation_steady_solve`. A null pointer is an error. The value is not kept between the time steps, and is not part of the motion input.
- The complete sail model gives the ship velocity to the simulation as the velocity of the reference frame, see the Stormbird change log. The ship sails along the horizontal part of the `thrust_direction` in the settings, rotated with the current pose, instead of along the global `-zero_direction_vector`.
    - `*_freestream_velocity` gives the freestream that the simulation uses: the true wind at the freestream points, with the inflow corrections, if any. `complete_sail_model_dynamic_freestream_velocity` takes the time, the time step and the ship speed, as the corrections depend on the motion of the next time step, and `complete_sail_model_steady_freestream_velocity` takes the ship speed instead of the time, and gives the steady part of the wind (without gusts), as the steady simulations.
    - `complete_sail_model_dynamic_apply_controller_based_on_freestream` takes a new `ship_velocity` argument, before the freestream velocity.
    - `complete_sail_model_ship_velocity_vector` and the `_with_ship_velocity_vector` functions are removed. The steady-state versions are replaced by `complete_sail_model_steady_simulate_with_reference_frame_velocity` and `complete_sail_model_steady_simulate_optimal_with_reference_frame_velocity`.
- The inflow corrections of the complete sail model are moved from `wind_environment.inflow_corrections` to the new top-level field `inflow_corrections` of the complete sail model, and need the new field `width` (in meters), the distance from a sail where its corrections become zero, which should be smaller than the distance between the sails. Sail models with the corrections in the wind environment give an error. The corrections are a smooth correction of the velocity field, which is applied at all freestream points, also in the dynamic wake. They have fields for the directions in the frame of the ship (`reference_direction`, `rotation_axis` and `apparent_wind_reference_height`); setups with a non-default `zero_direction_vector` or `wind_rotation_axis` must set them. See the [Stormbird change log](../../stormbird/CHANGELOG.md).
- The simulations get the solver defaults of their simulation mode, which changes the results of setups that rely on the defaults: without a solver in the settings, the dynamic types use the iterative solver also with quasi-steady settings (before: the linearized solver), and the iterative solver uses 20 iterations per time step and a damping factor of 0.05 in the dynamic types, and 1000 iterations, a damping factor of 0.04 and a start from the linearized solution in the steady types. Set the solver explicitly to keep the old behaviour. See the Stormbird change log.
- The `output_coordinate_system` of the line force model is removed. The results are always in the body frame, with the moments about the body origin, also the control points from `simulation_result_ctrl_points`. **The old default was `Global`**, so programs that move or rotate the sails must convert the results with the new `simulation_result_to_world` to get the same values as before. Setups with `output_coordinate_system` give an error. See the Stormbird change log.

### Features
- New `complete_sail_model_dynamic_set_motion`, with the same arguments as `lifting_line_simulation_dynamic_set_motion`. The reference frame velocity follows the ship velocity given to each call. New `*_reference_frame_velocity_from_ship_speed` for both types.
- New `simulation_result_to_world`, which returns a new result, converted to the world frame: the vectors are rotated with the pose of the sails, the control points are transformed, and the moments are moved to the world origin. The new result must be released with `simulation_result_drop`. A result that is already in the world frame is returned unchanged.
- New `simulation_result_frame`, with the frame of a result: one of the new constants `STORMBIRD_RESULT_FRAME_BODY` (all results from the simulations) and `STORMBIRD_RESULT_FRAME_WORLD` (from `simulation_result_to_world`). The frame is also read from the result files.
- New `lifting_line_simulation_steady_set_symmetry_condition` and `lifting_line_simulation_dynamic_set_symmetry_condition`, which replace the symmetry condition of the wake from a JSON string with the same format as in the wake settings (e.g., `"Z"` with the quotes, or a general plane, see the Stormbird change log), e.g., before each time step when the plane changes during a simulation. New `lifting_line_simulation_steady_symmetry_plane` and `lifting_line_simulation_dynamic_symmetry_plane`, with the current plane in the world frame, as a point and a unit normal. The same functionality as `set_symmetry_condition` and `symmetry_plane` in pystormbird. General symmetry planes, also planes that follow the body, can be used in the settings of all the simulations.
- New `simulation_result_motion_*` functions, with the motion of the sails used in the time step: `_translation`, `_rotation` (a quaternion, as w, x, y, z), `_euler_angles`, `_velocity_linear` and `_velocity_angular` (the total velocity of the sails, in body axes), `_reference_frame_velocity`, `_consistency_residual_linear`, `_consistency_residual_angular` and `_wing_angle_rates`. They correspond to the new `AppliedMotion` class in pystormbird.

### Bug fixes
- The inflow corrections of the complete sail model give the same results for every way of giving the velocity of the ship, and are looked up relative to the heading of the ship. See the Stormbird change log.
- The steady-state calls of the complete sail model no longer use or change the time history, so they give no false added-mass forces. See the Stormbird change log.
- The thrust in the loading optimization of the complete sail model is computed in the body frame, so it follows the heading of the ship. See the Stormbird change log.
- The controller input from the freestream (`complete_sail_model_dynamic_apply_controller_based_on_freestream` and `_based_on_wind_condition`) includes the motion of the sails set with `complete_sail_model_dynamic_set_motion`. See the Stormbird change log.
- The rate limits of the controller in the dynamic complete sail model are applied over the time step that the new settings are used in, and not over the time where the controller is held before its start time. The `time_step` of `complete_sail_model_dynamic_apply_controller_based_on_simulation_result` must be the length of the next time step. See the Stormbird change log.

### Other changes
- New tests: the reference frame velocity gives the same results as the ship velocity, the motion of the complete sail model can be set, and the result contains the motion given to `lifting_line_simulation_dynamic_set_motion`.
- Depends on Stormbird 0.15.0 and Stormath 0.6.0.

## 0.14.0 - 2026-11-27
### Breaking changes
- Depends on the published versions of Stormbird 0.14.0 and Stormath 0.5.1. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for details. The changes that matter most for the setup strings and the results are:
    - The `velocity_corrections` field in the solvers is replaced by `induced_velocities`. `"velocity_corrections": X` becomes `"induced_velocities": {"total_correction": X}`, which gives the same results. `neglect_self_induced_velocities` is moved from the dynamic wake to the same structure.
    - More input structures reject unknown fields, so input with misspelled or extra fields gives an error rather than being ignored.
    - Spin ratio set points for rotor sails in the controller (`InternalStateSetPointType::SectionModel`, the default) must change sign to give the same results as before, as the conversion to revolutions per second is fixed. The default sails in stormbird_setup 0.14.0 are updated.
    - Bug fixes that change the results, e.g., the angle of attack for velocities along the span (heeled or rolling sails) and for chord vectors that are not normal to the span, the direction of the viscous lift with rotation, the averaging of the apparent wind direction in the controller across ±180 degrees, and the controller rate limits with `time_steps_between_updates` larger than one.
- `lifting_line_simulation_set_velocity_linear` and `lifting_line_simulation_set_velocity_angular` take a new `bool in_body_fixed_frame` argument, which specifies the coordinate system of the input velocity. With `true`, the velocity is given in the body fixed coordinate system, e.g., (u, v, w) and (p, q, r) from a ship simulator, and converted to the global coordinate system with the current rotation, so the rotation must be set first. With `false`, the velocity is used as a global vector, which is the same as before. Before, the input was always used as a global vector, and body fixed velocities gave wrong results when the sails were rotated, e.g., with a heading. Existing calls must add `false` as the last argument to keep the same behavior. The coordinate system of the input is independent of the `output_coordinate_system` of the line force model.

### Bug fixes
- Ten functions of the `LiftingLineSimulation` returned `-1` for a null pointer, rather than `-20` as documented and as stated in the change log for 0.13.0: `lifting_line_simulation_get_number_of_sails`, `_get_number_of_span_lines`, `_get_number_of_freestream_velocity_points`, `_has_dynamic_wake`, `_set_translation_only`, `_set_rotation_only`, `_set_translation_with_velocity_using_finite_difference`, `_set_rotation_with_velocity_using_finite_difference`, `_set_velocity_linear` and `_set_velocity_angular`. They now return `-20`. The error code and message stored for `stormbird_last_error_code` and `stormbird_last_error_message` were already correct.

## 0.13.1 - 2026-11-20
### Changes
- Depends on the published version of Stormbird 0.13.1, which contains bug fixes and one small feature. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for details. The C functions and the header are unchanged. The changes that are relevant for users of the C interface are:
    - The setup strings for the line force model accept the new `internal_states` field, with one initial internal state for each wing, in the same way as `local_wing_angles`.
    - The rate limit of the local wing angles in the controller (`max_local_wing_angle_change_rate`) works correctly when the wing angle crosses pi. Before, the wings could be turned the wrong way and get stuck, typically with stalled sails.
    - Suction sails with the `PowerToInternalFlow` conversion no longer panic for very small, but non-zero, powers.

## 0.13.0 - 2026-11-14
### Breaking changes
- Depends on the published versions of Stormbird 0.13.0 and Stormath 0.5.0. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for the changes to the underlying models, which also cover the changes in Stormbird 0.12.0. The most important ones for users of the C interface are:
    - Invalid settings in the setup strings, e.g., a wing with fewer than two section points or a line force model without wings, are reported as errors when a model is created, with a description from `stormbird_last_error_message`, rather than as a panic or invalid results later.
    - The controller in the complete sail model is optional, and the steady state simulations no longer depend on earlier calls or on the settings of the controller that are only meaningful in the time domain.
    - The angular velocity computed with `lifting_line_simulation_set_translation_and_rotation_with_finite_difference_for_the_velocity` is correct also when more than one rotation angle is different from zero.
    - The default `wind_rotation_axis` in the wind environment is the negative z axis since Stormbird 0.12.0, so the wind direction is measured clockwise seen from above.

- The error codes are the same as in the rest of Stormbird, e.g., the `error_code` output of the FMU: 1 for IO errors, 2 for JSON errors, 3 for invalid input, and 4 for other errors from Stormbird, as given by `Error::code` in Stormbird. The codes 20 (null pointer) and 21 (unexpected error, i.e., a panic that was caught) are specific to the C interface. Functions that return an `int32_t` return the negative of the code on failure. The old codes are mapped as follows:
    - `-1` (null pointer) is now `-20`.
    - `-2` (wrong array length), `-4` (wrong velocity variation) and the invalid UTF-8 part of `-3` are now `-3` (invalid input).
    - Invalid JSON, which was part of `-3`, is now `-2`.
    - Functions that returned `-1` for a null pointer in place of a count or an integer value, e.g., `complete_sail_model_get_number_of_sails`, now return `-20`.
  Errors from Stormbird, e.g., when a model is created, keep the code from Stormbird, which is available through `stormbird_last_error_code`.

### Features
The C interface is aligned with pystormbird 0.13.0, with the following new functions:
- `CompleteSailModel`:
    - `complete_sail_model_has_controller`, as the controller is optional.
    - `complete_sail_model_ship_velocity_vector`, and versions of the steady state simulations, the time step and the freestream velocity where the ship velocity is given as a vector: `complete_sail_model_simulate_steady_state_condition_with_ship_velocity_vector`, `complete_sail_model_simulate_optimal_steady_state_condition_with_ship_velocity_vector`, `complete_sail_model_do_step_with_ship_velocity_vector` and `complete_sail_model_freestream_velocity_with_ship_velocity_vector`.
    - `complete_sail_model_set_internal_state_linear` and `complete_sail_model_set_internal_state_piecewise_constant`, for internal states that vary along the span of a sail.
- `LiftingLineSimulation`: `lifting_line_simulation_set_internal_state_linear` and `lifting_line_simulation_set_internal_state_piecewise_constant`.
- `SimulationResult`:
    - `simulation_result_new_from_json_file`, which reads a result from file.
    - `simulation_result_nr_of_span_lines`, `simulation_result_iterations`, `simulation_result_residual` and `simulation_result_wing_indices`.
    - `simulation_result_integrated_forces`, `simulation_result_integrated_moments` and `simulation_result_input_power`, with the values for each sail. The forces and moments are written as the new `IntegratedValues` struct, with the different contributions.
    - `simulation_result_ctrl_points` and `simulation_result_sectional_forces`, with the forces on each line element as the new `SectionalForces` struct.
    - `simulation_result_force_input_circulation_strength`, `_velocity`, `_angles_of_attack`, `_section_models_internal_state`, `_amount_of_stall`, `_acceleration` and `_rotation_velocity`, with the input used to compute the forces.
- New `stormbird_last_error_code` function, which returns the code of the last failure, and constants for the error codes in the header: `STORMBIRD_OK`, `STORMBIRD_ERROR_IO`, `STORMBIRD_ERROR_JSON`, `STORMBIRD_ERROR_INVALID_INPUT`, `STORMBIRD_ERROR_OTHER`, `STORMBIRD_ERROR_NULL_POINTER` and `STORMBIRD_ERROR_UNEXPECTED`.
- The README describes all the functions, and the parts of pystormbird that are not available in the C interface.

## 0.11.0 - 2026-10-23
### Breaking changes
- Depends on the published versions of Stormbird 0.11.0 and Stormath 0.4.0. The input format for the Stormbird models has changed in Stormbird 0.11.0, so setup strings may need to be updated. For instance, the `Foil` section model is now called `SingleElementFoil`.
- The functions for the internal state are renamed, as they set and get the internal state of each sail, rather than the internal state of the section models:
    - `lifting_line_simulation_section_models_internal_state` -> `lifting_line_simulation_internal_state`
    - `lifting_line_simulation_set_section_models_internal_state` -> `lifting_line_simulation_set_internal_state`
    - `complete_sail_model_section_models_internal_state` -> `complete_sail_model_internal_state`
    - `complete_sail_model_set_section_models_internal_state` -> `complete_sail_model_set_internal_state`
- `lifting_line_simulation_induced_velocities` now also works for simulations with a quasi-steady wake, rather than returning the error code `-5`. The error code `-5` is no longer used.

### Other changes
- The internal state that is returned for a sail with an internal state that varies along the span is the mean value over the span.
- New tests for the induced velocities with a quasi-steady wake, and for setting and getting the internal state.

## 0.1.0
The first version.
