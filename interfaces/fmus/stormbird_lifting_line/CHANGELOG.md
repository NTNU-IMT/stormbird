# Change log Stormbird lifting line FMU

This file contains an overview of the changes made to the Stormbird lifting line FMU. See the [Stormbird change log](../../../stormbird/CHANGELOG.md) for changes to the underlying models. The version of the FMU follows the version of Stormbird, except for patch versions with changes to the FMU only, such as 0.14.1, which still depends on Stormbird 0.14.0.

## 0.15.0 - unreleased
### Bug fixes
- The added mass forces, if turned on, are correct with variable communication step sizes. The flow acceleration in Stormbird now uses the length of each time step, see the [Stormbird change log](../../../stormbird/CHANGELOG.md). This completes the fix of the time step in 0.14.1, where the added mass forces were the one remaining exception.
- With the dynamic wake, the wake points are moved with the freestream velocity at their own positions in the current time step, see the [Stormbird change log](../../../stormbird/CHANGELOG.md). With `use_motion_velocity_linear_as_freestream`, where the velocity of the ship is part of the freestream, the forces change slightly (a few `1e-6` of their size in the reference case), as the wake is no longer moved with the freestream of the previous time step.

### Breaking changes
- The `output_coordinate_system` of the line force model is removed in Stormbird 0.15.0, and sail models in the parameters file that contain it give an error. The force and moment outputs are in the world frame, with the moments about the world origin, as with the old default (`Global`). The Stormbird results are converted to the world frame in the FMU.

### Other changes
- The motion input is given to the lifting line simulation with the new motion input of Stormbird 0.15.0. The parameters, inputs and outputs, and the results, are unchanged. The motion is now also stored in time steps where the simulation is not run (the waiting iterations and time steps with zero felt velocity), so that the next finite differences are taken from the last input.
- Depends on Stormbird 0.15.0 and Stormath 0.6.0.

## 0.14.1 - 2026-12-07
### Features
- Support for multiple sail models in one FMU, e.g., to switch between sail configurations for different runs in a hybrid experiment without restarting the FMU. The `sail_model` in the parameters file can be a list of complete sail models, in addition to a single model as before, so existing parameters files are unchanged. The active model is selected with the new integer input `sail_model_index`, starting at zero, and the index of the simulated model is given as the new output `active_sail_model_index`. The other settings in the parameters file are shared by all the models.
    - All the models are built and checked when the FMU is set up, so errors in any of them are reported at the start of the simulation.
    - When the index changes during a simulation, the FMU switches to a fresh copy of the selected model, which behaves as if the FMU was restarted with it: the wake, the dynamic stall models and the controller start from scratch, the time of the model starts at zero at the switch, the inputs are used as initial values for the local wing angles and internal states, and all the outputs for the sails are set to zero. The motion of the sails is kept, so that the velocities from finite differences are correct after the switch, as long as both models use the same `rotation_type`.
    - New error code 16 for an index that does not refer to one of the models.

### Changes
- The angle of attack, velocity, apparent wind direction and internal state outputs are set to zero in time steps where the velocity felt by the sails is zero, in the same way as the forces. Before, they kept the values from the last simulated time step.

### Bug fixes
- The moving average filters on the motion input (`input_moving_average_window_size`) no longer write the filtered values back into the inputs of the FMU. As FMI inputs keep their value until they are set again, an importer that did not set an unchanged input made the filter use the previous filtered value rather than the held input, e.g., 1.5 rather than 2 after a step in the translation from 0 to 2 with a window of two time steps.
- The filtered rotation angles are continuous across ±180 degrees. Before, the angles were averaged as ordinary numbers, so, e.g., headings of 179 and -179 degrees gave an average of zero, with a large false angular velocity and force transient as a result.
- The velocities from finite differences of the translation and rotation use the time since the previous call to `do_step`, rather than the communication step size of the current call, which is the time to the next call. The same time is used as the time step of the lifting line simulation, e.g., for the acceleration of the flow and for moving a dynamic wake. The results are unchanged with a constant communication step size, but are now correct with variable step sizes, except for the added mass forces: the flow acceleration in Stormbird still assumes a constant time step, so the added mass forces, if turned on (not the default), are not correct with variable step sizes. In the first time step, and if the time does not increase from one call to the next, the communication step size is used as before. The controller still uses the communication step size, as the sail settings it computes are first used in the next time step.

## 0.14.0 - 2026-11-27
### Breaking changes
- Depends on the published versions of Stormbird 0.14.0 and Stormath 0.5.1. See the [Stormbird change log](../../../stormbird/CHANGELOG.md) for details. The inputs and outputs of the FMU are unchanged. The changes that matter most for the `sail_model` in the parameters file and the results are:
    - The `velocity_corrections` field in the solvers is replaced by `induced_velocities`. `"velocity_corrections": X` becomes `"induced_velocities": {"total_correction": X}`, which gives the same results. `neglect_self_induced_velocities` is moved from the dynamic wake to the same structure.
    - More input structures reject unknown fields, so input with misspelled or extra fields gives an error rather than being ignored.
    - Spin ratio set points for rotor sails in the controller (`InternalStateSetPointType::SectionModel`, the default) must change sign to give the same results as before, as the conversion to revolutions per second is fixed. The default sails in stormbird_setup 0.14.0 are updated.
    - Bug fixes that change the results, e.g., the angle of attack for velocities along the span (heeled or rolling sails) and for chord vectors that are not normal to the span, the direction of the viscous lift with rotation, the averaging of the apparent wind direction in the controller across ±180 degrees, and the controller rate limits with `time_steps_between_updates` larger than one.

## 0.13.1 - 2026-11-20
### Changes
- Depends on the published version of Stormbird 0.13.1, which contains bug fixes and one small feature. See the [Stormbird change log](../../../stormbird/CHANGELOG.md) for details. The inputs, outputs and parameters of the FMU are unchanged. The changes that are relevant for users of the FMU are:
    - The line force model in the `sail_model` accepts the new `internal_states` field, with one initial internal state for each wing, in the same way as `local_wing_angles`. This is useful when the FMU is used without a controller.
    - The rate limit of the local wing angles in the controller (`max_local_wing_angle_change_rate`) works correctly when the wing angle crosses pi. Before, the wings could be turned the wrong way and get stuck, typically with stalled sails.
    - Suction sails with the `PowerToInternalFlow` conversion no longer panic for very small, but non-zero, powers.

## 0.13.0 - 2026-11-14
### Breaking changes
- With `motion_velocity_in_body_fixed_frame`, the angular motion velocity input is also given in the body fixed coordinate system, e.g., (p, q, r) from a ship simulator, and converted to the global coordinate system. Before, the setting only applied to the linear motion velocity, and the angular velocity input was always used as a global vector.
- The FMU is built around the `CompleteSailModel` in Stormbird, rather than separate models for the lifting line simulation, the wind environment and the controller. The model is set up from a single parameters file, where the complete sail model is given inline under the key `sail_model`, as the JSON representation of a `CompleteSailModelBuilder`. The separate setup files, and the fields `lifting_line_setup_file_path`, `wind_environment_setup_file_path` and `controller_setup_file_path` in the parameters file, are removed. The unused fields `superstructure_force_setup_path` and `non_dim_spanwise_measurement_position` are also removed. The spanwise position of the flow measurements is set with the spanwise measurement in the controller.
- Depends on the published versions of Stormbird 0.13.0, Stormath 0.5.0 and fmu_from_struct 0.3.0.
- The FMU is built and packaged with the `cargo fmu-from-struct` subcommand, which replaces the `package_fmu_after_build` tool. The FMU is written to `target/fmu/release/StormbirdLiftingLine.fmu`.

### Features
- New outputs with the power consumed by the sails, in total, `input_power`, and for each sail, `input_power_sail_1` to `input_power_sail_10`, computed with the input power model of each wing. The power is zero after an error, and a non-finite power gives error code 12.
- New steady state mode, turned on with the new `steady_state` parameter. Each time step is then an independent steady state simulation, using the steady state methods of the `CompleteSailModel`, rather than a step in a time-domain simulation. The sails are placed at the input translation and rotation without motion velocity, the ship velocity is the linear motion velocity input, and the controller, if any, is iterated until it converges. The lifting line simulation must use quasi-steady settings. With the new `steady_state_optimize_loading` parameter, the loading with the highest effective power is searched for, up to the `controller_loading` input. The default is the time-domain mode, as before, which works with both quasi-steady and dynamic lifting line settings.
- The FMU can be built for version 3 of the FMI standard, in addition to version 2, by selecting the new cargo feature `fmi3` instead of the default `fmi2`, e.g., `cargo fmu-from-struct --release --no-default-features --features fmi3`. The variables and the behavior are the same for both versions.
- New `error_code` output. The FMU no longer crashes, or returns an error status to the importer, due to errors in the input or in the simulation, including panics. Instead, the error is reported as a non-zero error code, and the error message is printed to the standard error output. After an error, the model is not simulated anymore, and all other outputs are zero, until the FMU is restarted. See the README for the meaning of each code.
- The number of sails is checked when the model is set up. More than 10 sails gives an error code, rather than a panic in the first time step.
- A freestream velocity that is not finite, e.g., due to a NaN input, gives an error code. Before, it was treated as a zero input, which gave zero forces without a warning.
- The flow measurements are given as output also without a controller, using the default spanwise measurement.

### Bug fixes
- The angular velocity from finite differences of the rotation input was the time derivative of the rotation angles, which is wrong when more than one angle is different from zero, e.g., for a roll motion with a heading. The roll rate was then applied around the global x-axis rather than the x-axis of the ship. The angular velocity is now computed from the change in the rotation matrix, which is fixed in Stormath 0.5.0. This affects the velocity felt by the sails, the gyroscopic moment of rotor sails, and the measured apparent wind direction.
- A non-zero translation or rotation in the first time step, e.g., a ship position far from the origin or a heading, gave a large velocity from the finite differences, as the previous position was zero. The velocities are now zero in the first time step. The motion is also tracked while waiting for `number_of_iterations_before_building_model`, so the velocities are correct when the simulation starts.
- The sails were not simulated when the freestream velocity was zero, even if the ship was moving. With the default settings, where the ship velocity is given as motion of the sails, a moving ship in calm wind therefore gave zero forces. The check now uses the velocity felt by the sails, i.e., the freestream minus the motion of the sails.
- The inflow corrections were looked up with the true wind direction rather than the apparent wind direction, when the ship velocity was given as motion of the sails. This is fixed in the `CompleteSailModel` in Stormbird.
- With a controller and `number_of_iterations_before_building_model` larger than zero, the local wing angles and internal states from the inputs were never used as initial values. They are now used in the first time step where the model is simulated.
