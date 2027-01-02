# Change log pystormbird

This file contains an overview of the changes made to pystormbird, the Python interface to the Stormbird library. The version number of pystormbird follows the version number of the Stormbird Rust library. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for changes to the underlying models.

## 0.15.0 - unreleased
### Breaking changes
- The complete sail model has one class per simulation mode, following the simulation modes in Stormbird: `CompleteSailModelSteady` for steady-state conditions, and `CompleteSailModelDynamic` for time-domain simulations, both in `pystormbird.lifting_line` and created from the same setup string. `CompleteSailModel` is removed. Each class only has the methods of its mode, also in the type stubs, so static type checkers flag a call from the wrong mode.
    - Both classes: `get_number_of_sails`, `has_controller`, `true_wind_velocity`, `freestream_velocity` (with arguments that depend on the mode, see below), `inflow_corrections`, `reference_frame_velocity_from_ship_speed`, `internal_state`, `local_wing_angles`, the setters for the wing angles and internal states, and `get_wind_environment`.
    - `CompleteSailModelSteady` only, with the steady-state methods renamed without `steady_state_condition`: `simulate` (was `simulate_steady_state_condition`), `simulate_optimal` (was `simulate_optimal_steady_state_condition`), and the same for their `_simple_output` and `_with_reference_frame_velocity` versions. The new `set_pose(translation, rotation)` sets the pose of the ship.
    - `CompleteSailModelDynamic` only: `set_motion`, `do_step`, `do_multiple_steps`, `apply_controller_based_on_wind_condition`, `apply_controller_based_on_freestream` and `apply_controller_based_on_simulation_result`.

    Scripts that use both steady-state calls and time steps need one model of each class.
- The lifting line simulation also has one class per simulation mode: `SimulationSteady` and `SimulationDynamic`, in `pystormbird.lifting_line`, created from the same setup string. `Simulation` is removed. `SimulationSteady` only accepts quasi-steady simulation settings, as the dynamic wake is found by time stepping, and raises a `ValueError` for dynamic settings. See the Stormbird change log.
    - Both classes: `line_force_model`, the setters for the wing angles and internal states, `internal_state`, `get_freestream_velocity_points`, `induced_velocities`, `wake_as_vtk` and `dynamic_wake_as_vtk`.
    - `SimulationSteady` only: the new `set_pose(translation, rotation)`, and the new `solve(*, freestream_velocity, reference_frame_velocity=[0, 0, 0])`, which solves for a steady-state condition without time history.
    - `SimulationDynamic` only: `set_motion`, `do_step`, the new `motion_preview(time_step, reference_frame_velocity=[0, 0, 0])`, and the new `restart()`, which makes the next time step start the wake, the dynamic stall models and the flow history again.
    - `reset_previous_circulation_strength` is removed. A single `do_step` with a quasi-steady wake, after resetting the previous circulation, becomes `SimulationSteady.solve`.
- The motion setters of the lifting line simulation are replaced by one method, `SimulationDynamic.set_motion(translation, rotation, *, body_velocity="static", velocity_linear=None, velocity_angular=None, velocity_in_body_frame=True)`. The removed methods are `set_translation_and_rotation_with_finite_difference_for_the_velocity`, `set_translation_with_velocity_using_finite_difference`, `set_rotation_with_velocity_using_finite_difference`, `set_translation_only`, `set_rotation_only`, `set_velocity_linear` and `set_velocity_angular`.
    - The pose (translation and rotation angles) is applied at once. The velocities are applied in the next `do_step`, which also gives the time step for finite differences.
    - `body_velocity` is `"static"` (no velocity relative to the reference frame), `"finite_difference"` (from the change in the pose since the previous time step) or `"given"`, which requires `velocity_linear` and `velocity_angular`. Given velocities in the body fixed coordinate system are converted with the rotation of the same call, so the order of the calls no longer matters.
    - The velocity of the reference frame, e.g., a ship velocity, is not part of the motion, but given to every time step with the new `reference_frame_velocity` argument of `SimulationDynamic.do_step(*, time, time_step, freestream_velocity, reference_frame_velocity=[0, 0, 0])`, in the same way as for `SimulationSteady.solve`. It is not kept between the time steps. The freestream velocity given to `do_step` is the true wind, and the sails feel the true wind minus their total velocity.
    - A time step without `set_motion` keeps the previous pose, with no velocity relative to the reference frame. Before, the velocities were kept until they were changed.
- The complete sail model gives the ship velocity to the simulation as the velocity of the reference frame, see the Stormbird change log. The ship sails along the horizontal part of the `thrust_direction` in the settings, rotated with the current pose, instead of along the global `-zero_direction_vector`.
    - `freestream_velocity(wind_condition=..., time=...)` is renamed to `true_wind_velocity`, and gives the true wind at the freestream points, without the ship velocity and the inflow corrections.
    - The new `freestream_velocity` gives the freestream that the simulation uses, i.e., the true wind with the inflow corrections applied: `CompleteSailModelSteady.freestream_velocity(*, wind_condition, ship_velocity)` and `CompleteSailModelDynamic.freestream_velocity(*, wind_condition, time, time_step, ship_velocity)`, where the corrections use the motion of the next time step.
    - `CompleteSailModelDynamic.apply_controller_based_on_freestream` takes a new, required, keyword argument `ship_velocity`.
    - `ship_velocity_vector` and the `_with_ship_velocity_vector` methods are removed. The steady-state versions are replaced by `CompleteSailModelSteady.simulate_with_reference_frame_velocity` and `simulate_optimal_with_reference_frame_velocity`.
- The inflow corrections are a standalone correction of the velocity field around the sails, in the new `pystormbird.inflow_corrections` module (see Features), and are no longer a part of the wind environment. In the complete sail model, they are the new top level `inflow_corrections` of the setup, with a new, required, `width`, and are applied in the body frame, relative to the ship, with new fields (`reference_direction`, `rotation_axis` and `apparent_wind_reference_height`). Setups with inflow corrections and a non-default `zero_direction_vector` or `wind_rotation_axis` must set the new fields. `WindEnvironment.apparent_wind_velocity_vectors_at_ctrl_points_with_corrections_applied` is removed; use `InflowCorrections.correct_velocity` on the true wind instead. The lifting line simulations do not have inflow corrections. See the Stormbird change log.
- `WindEnvironment.apparent_wind_direction_from_condition_and_linear_velocity` uses the wind at the given height above the water plane, instead of above the origin.
- The `output_coordinate_system` of the line force model is removed. The results are always in the body frame, with the moments about the body origin, and `SimulationResult.to_world()` converts them to the world frame, which gives the same values as the old `Global` output. **The old default was `Global`**, so scripts that move or rotate the model must call `to_world()` to get the same values as before. Setups with `output_coordinate_system` give an error. `SimulationResult.ctrl_points` is in the body frame, like the forces. The `coordinate_system` fields are no longer in the result JSON. See the Stormbird change log.
- The simulations get the solver defaults of their simulation mode, which changes the results of setups that rely on the defaults: without a solver in the settings, the dynamic classes use the iterative solver also with quasi-steady settings (before: the linearized solver), and the iterative solver uses 20 iterations per time step and a damping factor of 0.05 in the dynamic classes, and 1000 iterations, a damping factor of 0.04 and a start from the linearized solution in the steady classes. Set the solver explicitly to keep the old behaviour. See the Stormbird change log.
- `LineForceModel.angles_of_attack` and `circulation_strength` take the velocity in world axes, and rotate it to body axes with the pose of the model. The angles of attack are unchanged. Before, `circulation_strength` used the velocity directly with the body geometry for the internal state of the section models, which differed for a model with a rotation in the builder.

### Features
- New `SimulationResult.to_world()`, which converts a body-frame result to the world frame. A result that is already in the world frame is returned unchanged.
- New `SimulationResult.frame`, `"Body"` or `"World"`, the frame of the result. The results from the simulations are in the body frame, and `to_world()` gives a result in the world frame. The frame is also read from the result files.
- New `SimulationResult.motion`, with the motion of the sails used in the time step, as a new `AppliedMotion` class: the pose (`translation`, `rotation` as a quaternion `[w, x, y, z]`, `euler_angles` and `rotation_type`), the total velocity of the sails in body axes (`velocity_linear` and `velocity_angular`, and `velocity_linear_world()` and `velocity_angular_world()` in world axes), the `reference_frame_velocity`, the motion consistency residual (`consistency_residual_linear` and `consistency_residual_angular`) and the `wing_angle_rates`. New `SimulationResult.time`.
- New `CompleteSailModelDynamic.set_motion`, with the same arguments as `SimulationDynamic.set_motion`. The reference frame velocity follows the ship velocity given to each call. New `reference_frame_velocity_from_ship_speed` in both complete sail model classes.
- New `pystormbird.inflow_corrections` module, with the `InflowCorrections` class, which corrects the velocity at any point around the sails, e.g., the freestream of a lifting line simulation in a custom script, or the correction field for plots. It is created from a JSON string and the span lines of the sails (`InflowCorrections(setup_string, wing_span_lines)`), or from a line force model (`InflowCorrections.from_line_force_model`). The pose and the linear velocity of the ship are set with `set_pose` and `set_linear_velocity`, or both from the motion of a time step with `update_from_motion(motion, ctrl_points_air_velocity)`, e.g., with `SimulationDynamic.motion_preview`, which also updates the apparent wind direction of each sail. `correct_velocity(points, air_velocity)` gives the corrected velocity, and `correction_at(point)` the magnitude factor and the angle.
- New `LineForceModel.reference_span_lines`, `pose_translation` and `pose_rotation`.
- New `set_symmetry_condition` and `symmetry_plane` in both lifting line simulation classes. `set_symmetry_condition` replaces the symmetry condition of the wake from a JSON string with the same format as in the wake settings (e.g., `'"Z"'` or a general plane, see the Stormbird change log), e.g., before each time step when the plane changes during a simulation. `symmetry_plane` gives the current plane in the world frame, as a point and a unit normal, or `None`. General symmetry planes, also planes that follow the body, can be used in the settings of all the simulations.

### Bug fixes
- The inflow corrections of the complete sail model give the same results for every way of giving the linear velocity of the ship, follow the pose of the ship, and are looked up relative to the heading of the ship. The corrections are smooth in space, so the points of a dynamic wake get the same correction as the sails close to them. See the Stormbird change log.
- The steady-state calls of the complete sail model no longer use or change the time history, so they give no false added-mass forces. See the Stormbird change log.
- The thrust in the loading optimization of the complete sail model is computed in the body frame, so it follows the heading of the ship. See the Stormbird change log.
- The controller input from the freestream (`CompleteSailModelDynamic.apply_controller_based_on_freestream` and `apply_controller_based_on_wind_condition`) includes the motion of the sails set with `set_motion`. See the Stormbird change log.
- The rate limits of the controller in `CompleteSailModelDynamic` are applied over the time step that the new settings are used in, and not over the time where the controller is held before its start time. The `time_step` of `apply_controller_based_on_simulation_result` must be the length of the next time step. See the Stormbird change log.

### Other changes
- The docstrings of the apparent wind functions of the `WindEnvironment` state that the `linear_velocity` is added to the true wind, i.e., it is *minus* the velocity of the ship.
- The `wing_sails/dynamic_wake_shape` and `wing_sails/moving_wing` examples use `set_motion`.
- The examples use the lifting line simulation class of their mode. The quasi-steady cases in `rotor_sails/deybach_wind_tunnel`, `wing_sails/single_element` and `suction_sails/turbosail` use `SimulationSteady.solve`, and the time-domain examples use `SimulationDynamic`. `wing_sails/interaction`, which has no motion, is also steady, with `set_pose` and the iterative solver set explicitly (the default of the steady mode is the linearized solver); the force coefficients agree with the earlier time steps to about 1e-4.
- The package has a `py.typed` marker, so type checkers such as mypy use the type stubs in code that imports pystormbird. `__dict__` of the section models is declared as an attribute in the stubs, as a read-only property is rejected by mypy.
- Depends on Stormbird 0.15.0 and Stormath 0.6.0.
- Updated the PyO3 dependency to version 0.30 (from 0.28), which among other things fixes a possible memory leak of Python classes defined in Rust, and the pythonize dependency to version 0.30. Building from source now requires maturin 1.17 or newer.

## 0.14.0 - 2026-12-07
### Breaking changes
- `Simulation.set_velocity_linear` and `Simulation.set_velocity_angular` in `pystormbird.lifting_line` take a new, required, keyword-only argument, `in_body_fixed_frame`, which specifies the coordinate system of the input velocity. With `in_body_fixed_frame=True`, the velocity is given in the body fixed coordinate system, e.g., (u, v, w) and (p, q, r) from a ship simulator, and converted to the global coordinate system with the current rotation, so the rotation must be set first. With `in_body_fixed_frame=False`, the velocity is used as a global vector, which is the same as before. Before, the input was always used as a global vector, without any way to see this from the call, and body fixed velocities gave wrong results when the sails were rotated, e.g., with a heading. Existing calls must add `in_body_fixed_frame=False` to keep the same behavior. The coordinate system of the input is independent of the `output_coordinate_system` of the line force model.
- `RotatingCylinder.revolutions_per_second_from_spin_ratio` in `pystormbird.section_models` returns the opposite sign, so that it is the inverse of `spin_ratio_from_revolutions_per_second`, and the same as the helper function in `stormbird_setup.utils`. See the Stormbird change log.

### Changes
- The `rotor_sails/deybach_wind_tunnel` and `wing_sails/stall_hysteresis` examples use the new `InducedVelocitySettings` in stormbird_setup 0.14.0, instead of `VelocityCorrections`. The settings of the velocity corrections in Stormbird 0.14.0 have changed, see the [Stormbird change log](../../stormbird/CHANGELOG.md). They are set through the JSON input, so there are no changes to the Python interface itself.
- Depends on the published versions of Stormbird 0.14.0 and Stormath 0.5.1, with the bug fixes listed in their change logs, e.g., the angle of attack for chord vectors that are not normal to the span, the sign of the spin ratio set points of rotor sails in the controller, and the averaging of the apparent wind direction in the controller.

## 0.13.1 - 2026-11-20
### Features
- Depends on the published version of Stormbird 0.13.1, where the line force model builder has a new, optional, `internal_states` field with the initial internal state of each wing. It is set through the JSON input, so there are no changes to the Python interface. See the [Stormbird change log](../../stormbird/CHANGELOG.md).

### Bug fixes
- From Stormbird 0.13.1: the rate limit of the local wing angles in the controller (`max_local_wing_angle_change_rate`) works correctly when the wing angle crosses pi. Before, the wings could be turned the wrong way and get stuck, typically with stalled sails.
- From Stormbird 0.13.1: suction sails with the `PowerToInternalFlow` conversion no longer panic for very small, but non-zero, powers.

## 0.13.0 - 2026-11-14
### Breaking changes
- Depends on the published version of Stormbird 0.13.0. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for all the changes to the underlying models. The most important ones for Python users are:
  - Invalid settings, e.g., a wing with fewer than two section points, a line force model without wings, or an invalid controller, raise a `ValueError` when the model is created, rather than a panic or invalid results later.
  - The controller in the complete sail model is optional.
  - The steady state methods of the complete sail model no longer depend on earlier calls or on settings in the controller that are only meaningful in the time domain, and they neglect gusts. Results with controllers that use input filters, rate limits, an update interval or a start time can therefore change, as can results for rotor sails where the internal state is set as a spin ratio.
  - The angular velocity of the sails, computed from the rotation with finite differences, is correct also when more than one rotation angle is different from zero.
  - The `YawPitchRoll` rotation type and the `GaussianSmoothing` angle of attack correction are removed.
- `WindCondition.set_parallel_gust_from_json_string`, `set_perpendicular_gust_from_json_string` and `set_vertical_gust_from_json_string` raise a `ValueError` if the string can not be parsed. Before, an invalid string caused a panic.

### Features
- New methods on the `CompleteSailModel`: `has_controller`, `ship_velocity_vector`, and versions of `do_step`, `freestream_velocity`, `simulate_steady_state_condition` and `simulate_optimal_steady_state_condition` where the ship velocity is given as a vector, with names that end with `_with_ship_velocity_vector`.

### Changes
- All errors from Stormbird are converted to Python exceptions in the same way: errors from reading files become an `OSError`, while invalid input and invalid JSON become a `ValueError`. The error messages include the error from Stormbird.

## 0.12.0 - 2026-10-31
- Depends on the published version of Stormbird 0.12.0. The main new feature is the dynamic stall model, which is set through the JSON input to the simulation, so it does not need any changes to the Python interface. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for all the changes to the underlying models, including changes to the input format and default values.
- Creating a `LineForceModel` with invalid settings, e.g., an invalid dynamic stall model, raises a `ValueError`, rather than a panic.
- New `WindCondition.from_json_string` class method, which creates a wind condition from a JSON string with the same format as in Stormbird, e.g., from the `WindCondition` class in stormbird_setup. The existing constructors are kept.
- New `amount_of_stall` property on the `SectionalForcesInput` class.

## 0.11.1
- Depends on Stormbird 0.11.1, where the default `induced_velocity_correction_method` in the linearized solver is `NoCorrection`, which avoids a jump in the lift right before stall. See the [Stormbird change log](../../stormbird/CHANGELOG.md).

## 0.11.0 - 2026-10-23
- Depends on the published versions of Stormbird 0.11.0 and Stormath 0.4.0, rather than the local versions in the repository.
- New `ActiveAirFlowFoil` class, including functions for the section internal states and the power for a whole wing, and a new `power_coefficient` function for the `RotatingCylinder` class. The `as_active_air_flow_foil` function on the `VaryingFoil` class was removed, as an active air flow foil now also needs an internal state conversion.
- New `set_internal_state_linear` and `set_internal_state_piecewise_constant` functions for the lifting line simulation and the complete sail model, for setting internal states that vary along the span. The `internal_state` functions return the mean value over the span for wings with a span varying internal state.
- The `Foil` class was updated with the new and removed fields in the foil model.
- The `RotatingCylinder` class was updated with the new lift parameters.
- The `Foil` class has getters and setters for all fields, and the `RotatingCylinder` class has getters and setters for all fields, together with `__str__` and `__dict__`.
- Invalid input when creating section models, simulations, line force models, complete sail models and wind environments now raises a `ValueError` rather than a panic. Reading simulation results from file raises an `OSError` if the file can not be read, and a `ValueError` if the content can not be parsed.
- New `wake_as_vtk` function on the lifting line simulation, which works for both quasi-steady and dynamic wakes, and `induced_velocities` now also works for quasi-steady wakes. `dynamic_wake_as_vtk` is deprecated, gives a `DeprecationWarning`, and returns the same data as `wake_as_vtk`.
- The rotor sail and dynamic wake shape examples now write the wake files from the script, with `wake_as_vtk`.
- The getters and setters for `cdi_correction_factor`, `added_mass_factor` and `moment_of_inertia_2d` were removed from the `Foil` and `RotatingCylinder` classes. The `gyroscopic` property of the `SectionalForces` class is renamed to `gyroscopic_moment`.

## 0.10.0 and earlier
Changes up to and including version 0.10.0 were mainly made to keep pystormbird in sync with the Stormbird Rust library. As models are set up with JSON strings, most changes to the input format in the Rust library also affect the Python side. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for details.
