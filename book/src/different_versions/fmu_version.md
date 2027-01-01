# Functional Mockup Units

The lifting line functionality in Stormbird is available as *Functional Mockup Units* (FMUs), which means that the functionality can be executed through the [Functional Mockup Interface standard](https://fmi-standard.org/). The actual interface is generated using the [fmu_from_struct](https://github.com/jarlekramer/fmu_from_struct) library, which is made by the same developer as Stormbird.

## Two FMUs
There is one FMU for each [simulation mode](../lifting_line/simulation_overview.md#the-two-simulation-modes) of the [complete sail model](../lifting_line/complete_sail_model.md):

| FMU | Mode | Typical use |
|-----|------|-------------|
| `StormbirdLiftingLineSteady` |  Steady | Ship simulators that need the sail forces in steady conditions, e.g., steady state route simulations |
| `StormbirdLiftingLineDynamic` | Dynamic | Time-domain simulations, e.g., seakeeping, maneuvering and hybrid experiments |

In the **steady FMU**, each call to `do_step` is an independent steady-state simulation, with the ship speed and the rotation of the ship as input. The result only depends on the inputs of the step, and not on the time or on earlier steps.

In the **dynamic FMU**, each call to `do_step` is a time step of a lifting line simulation, with the rotation, heave and velocity of the ship as input. The state from the earlier time steps, such as the wake and the controller, affects the next.

The two FMUs share most of the setup and the outputs, which are described first below. The code that is shared by the two FMUs is in the library crate [`stormbird_fmu_common`](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/fmus/stormbird_fmu_common).

## How to execute simulations using the FMUs
The FMUs can be built for either version 2 or version 3 of the FMI-standard, which is chosen when the FMU is built (see [below](#building-the-fmus)). Version 2 is the default. This choice is made because the developers of Stormbird primarily use the [Open Simulation Platform](https://opensimulationplatform.com/) for executing simulations, which currently only supports version 2. Version 2 is therefore also the most tested version. The variables and the behavior of the FMUs are the same for both versions.

A simulation can be executed with any simulation platform that supports the FMI-standard. One example is the [command line interface](https://open-simulation-platform.github.io/cosim) from the Open Simulation Platform, or some Python interface to FMUs such as [FMPy](https://github.com/CATIA-Systems/FMPy) or [PyFMI](https://jmodelica.org/pyfmi/).

To actually set up a simulation, it is necessary to pass in several parameter- and input variables to the FMU. The most important ones are described below. For a full overview of the available variables, see the README and the source code of each FMU in the [FMU folder](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/fmus). To see how they can be used in practice, see the [FMU example folder](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/fmus/examples).

## Building the FMUs
The FMUs are not distributed as ready-made files, and must be built from the source code. This requires a [Rust installation](https://www.rust-lang.org/tools/install). Each FMU is built and packaged with the `cargo fmu-from-struct` subcommand from the fmu_from_struct library, in its own folder. For instance, for the dynamic FMU:

```
cargo install cargo-fmu-from-struct
cd interfaces/fmus/stormbird_lifting_line_dynamic
cargo fmu-from-struct --release
```

This gives the file `target/fmu/release/StormbirdLiftingLineDynamic.fmu`, which supports version 2 of the FMI-standard. The steady FMU is built in the same way in the `stormbird_lifting_line_steady` folder, which gives `StormbirdLiftingLineSteady.fmu`. To build an FMU for version 3 instead, select the `fmi3` feature, and turn off the default `fmi2` feature:

```
cargo fmu-from-struct --release --no-default-features --features fmi3
```

See the README of each FMU for more options.

## Setting up the model
The sails are modeled with a [complete sail model](../lifting_line/complete_sail_model.md), which combines a lifting line simulation with a wind environment, optional inflow corrections and an optional controller. The steady FMU builds the model in the steady mode, and the dynamic FMU in the dynamic mode.

Both FMUs have the parameter `parameters_path`, which is the path to a JSON file with the parameters for the model. If it is empty, the file `parameters.json` in the resources folder of the FMU is used. The dynamic FMU also has the parameter `time_model_scale`, which is described [below](#time-steps-and-model-scale).

The parameters file contains the complete sail model, under the key `sail_model`, together with a few settings that are specific to each FMU. For the steady FMU:

```json
{
    "sail_model": {
        "lifting_line_simulation": { ... },
        "wind_environment": { ... },
        "controller": { ... },
        "settings": { ... }
    },
    "angles_in_degrees": false,
    "optimize_loading": false
}
```

And for the dynamic FMU:

```json
{
    "sail_model": {
        "lifting_line_simulation": { ... },
        "wind_environment": { ... },
        "controller": { ... },
        "settings": { ... }
    },
    "angles_in_degrees": false,
    "input_moving_average_window_size": 0,
    "number_of_iterations_before_building_model": 0
}
```

Only the `sail_model`, and the `lifting_line_simulation` within it, are required. The `sail_model` is the JSON representation of a `CompleteSailModelBuilder`. In the steady FMU, the lifting line simulation must use quasi-steady settings, as a steady simulation can not use the dynamic wake, and dynamic settings give error code 3. Settings that are only used in time-domain simulations, e.g., added mass, dynamic stall and the time-domain settings of the controller, are allowed, but not used. The dynamic FMU can use both quasi-steady and dynamic settings.

The settings that are specific to the FMUs are:

- `angles_in_degrees` (both): whether the angles in the inputs and outputs are given in degrees, rather than radians.
- `optimize_loading` (steady): whether each simulation should search for the controller loading that gives the highest effective power, i.e., the thrust times the ship speed minus the input power, up to the `controller_loading` input. See [steady-state simulations](../lifting_line/complete_sail_model.md#steady-state-simulations) for more.
- `input_moving_average_window_size` (dynamic): if larger than zero, the motion inputs are filtered with a moving average over this number of time steps, see [the dynamic FMU](#the-dynamic-fmu).
- `number_of_iterations_before_building_model` (dynamic): if larger than zero, the sails are not simulated before this number of time steps are completed. This is useful if the inputs are not properly set in the first time steps. The motion is still tracked in these time steps.

The parameters file can be generated in Python with the `LiftingLineSteadyFmuParameters` and `LiftingLineDynamicFmuParameters` classes in [stormbird_setup](./io_overview.md#helper-library-to-create-the-right-json-settings), which have all the settings in the file as fields, with the same default values as the FMUs. The sail model is a `CompleteSailModelBuilder`. The classes check the same consistency of the settings as the FMUs, so inconsistent settings give an error already in Python:

```python
from stormbird_setup.fmu import LiftingLineDynamicFmuParameters
from stormbird_setup.lifting_line import CompleteSailModelBuilder

parameters = LiftingLineDynamicFmuParameters(
    sail_model = CompleteSailModelBuilder(
        # A lifting line SimulationBuilder
        lifting_line_simulation = simulation_builder,
    ),
    angles_in_degrees = True,
)

parameters.to_json_file("parameters.json")
```

### Multiple sail models
The `sail_model` can also be a list of complete sail models, which makes it possible to test several sail configurations with the same FMU, without restarting it. The models can, for instance, have a different number of sails, different sail positions or different controllers. The other settings in the parameters file are shared by all the models:

```json
{
    "sail_model": [
        { "lifting_line_simulation": { ... } },
        { "lifting_line_simulation": { ... }, "controller": { ... } }
    ],
    "angles_in_degrees": true
}
```

In Python, the list is given directly to the parameter classes, e.g., `sail_model = [builder_1, builder_2]`.

The active model is selected with the integer input `sail_model_index`, starting at zero. The default is zero, so the first model is used if the input is not connected. The index of the simulated model is given as the output `active_sail_model_index`. All the models are built and checked when the FMU is set up, so errors in any of them are reported at the start of the simulation. An index that does not refer to one of the models gives error code 16.

When the index changes, the FMU switches to a fresh copy of the new model in the next step. The local wing angle and internal state inputs are then used as initial values, and the outputs for all sails are set to zero, so that sails that are not in the new model get zero output. Switching back to an earlier model also gives a fresh copy. In the steady FMU, a switch is therefore only a change of the model. In the dynamic FMU, the switch behaves as if the FMU was restarted with the new model:

- The wake, the dynamic stall models and the controller, including its input filters and rate limits, start from scratch.
- The time of the model starts at zero at the switch, so that, e.g., the `start_time` of the controller is counted from the switch.
- The motion of the sails is continuous across the switch, so that the [debug outputs](#debug-outputs-for-the-motion) are correct also in the first time step after the switch, as long as both models use the same `rotation_type`.
- Settings that are not part of the sail model, such as the moving average filters on the motion input, are not reset.

With dynamic settings, the wake must develop again, so the forces have a transient after a switch.

## Inputs and outputs of both FMUs
The inputs that are the same for both FMUs are:

- The wind velocity, `wind_velocity`, and the direction the wind is coming from, `wind_direction_coming_from`, which are used to create the wind condition in each step. The variation of the wind velocity with height follows a power model, where the wind velocity is the velocity at the default reference height of 10 meters. The wind direction is positive around the `wind_rotation_axis` of the wind environment, which is the negative z-axis by default, i.e., clockwise seen from above.
- The rotation of the ship, `rotation_x`, `rotation_y` and `rotation_z`, i.e., the angles around the x, y and z axes, applied in the order given by the `rotation_type` of the line force model. With the default `XYZ`, this is the same as yaw, pitch and roll. See [the pose](../lifting_line/coordinate_systems_and_motion.md#the-pose) for more.
- The local wing angles, `local_wing_angle_1` to `local_wing_angle_10`, and the internal states, `section_models_internal_state_1` to `section_models_internal_state_10`, of each sail. Without a controller, these are used in every step. With a controller, they are only used as initial values in the first step, and the sails are set by the controller after that. In the dynamic FMU, the local wing angles of the first simulated step of a sail model are the initial angles of the sails, so they do not give a wing angle rate, while later changes move the sails with the rate of the change.
- The `controller_loading`, which sets the loading of the controller, from 0 (sails in neutral position) to 1 (the set points as specified). In the steady FMU with `optimize_loading`, it is the maximum loading in the search.
- The index of the active sail model, `sail_model_index`, if the parameters file contains [multiple sail models](#multiple-sail-models).

The two FMUs differ in how the velocity and the position of the ship are given, as described in the sections on the [steady FMU](#the-steady-fmu) and the [dynamic FMU](#the-dynamic-fmu) below.

The outputs of both FMUs are:

- The total forces and moments, and the forces and moments on each sail, in the **body frame**, i.e., in the axes of the ship, with the moments about the origin of the body. See [results are given in the body frame](../lifting_line/coordinate_systems_and_motion.md#results-are-given-in-the-body-frame).
- The power consumed by the sails, in total, `input_power`, and for each sail, `input_power_sail_1` to `input_power_sail_10`. The consumed power is computed with the [input power model](../line_model/input_power.md) of each wing, e.g., for the motors of rotor sails or the fans of suction sails, and is zero for sails that do not need power.
- The angle of attack, velocity and apparent wind direction measured on each sail, and the current internal state of each sail.
- The index of the active sail model, `active_sail_model_index`.
- The error code, see [error handling](#error-handling).

The FMUs support up to 10 sails, which is the number of inputs and outputs for each sail.

The sails are simulated in every step. The velocity they feel is the wind minus the velocity of the sails, so a moving ship in calm wind gives forces. If the felt velocity is zero, e.g., in calm wind with a ship at rest, the forces are usually close to zero, but the input power and internal states are still given as outputs, and in the dynamic FMU, the time history continues, so added mass and the dynamic wake can still give forces. The measured flow direction is not defined without a felt velocity, so a controller is not used in such steps, and the sail settings from the previous step are kept.

## The steady FMU
The steady FMU runs an independent [steady-state simulation](../lifting_line/complete_sail_model.md#steady-state-simulations) of the complete sail model in each step. The ship is given by two inputs, in addition to the common inputs above:

- `ship_speed`: the speed of the ship, along the direction of the ship, which is the horizontal part of the `thrust_direction` in the settings of the sail model (default: the negative x-axis of the ship), rotated with the rotation of the ship. See [ship speed and pose](../lifting_line/complete_sail_model.md#ship-speed-and-pose).
- The rotation inputs, which set the pose of the ship with `set_pose`. There is no translation input.

In each step, the model is simulated with `simulate`, or with `simulate_optimal` if `optimize_loading` is true. With a controller, the model iterates between simulations and controller updates until the controller output has converged. The time and the communication step size from the importer are not used, so the result only depends on the inputs of the step.

## The dynamic FMU
The dynamic FMU runs a time-domain simulation, where each call to `do_step` is a time step of the lifting line simulation. The FMU is made for cases where the velocity of the ship is known, e.g., from a rigid body solver in a simulation, or from measurements in an experiment. The velocity input is therefore always used as [given velocities](../lifting_line/coordinate_systems_and_motion.md#given), and the motion inputs are, in addition to the rotation inputs:

- `heave`: the vertical displacement of the origin of the body, in meters, along the `up_direction` of the wind environment, positive in the up direction. **The heave is along the up direction in world axes, not along the z-axis of the ship**, which tilts with roll and pitch. This is the vertical position given by most rigid body solvers and motion measurement systems.
- `velocity_surge`, `velocity_sway` and `velocity_heave`: the linear velocity of the origin of the body, (u, v, w), in body axes, i.e., in the axes of the ship. This is the total velocity of the ship, including the forward speed.
- `angular_velocity_roll`, `angular_velocity_pitch` and `angular_velocity_yaw`: the angular velocity of the ship, (p, q, r), in body axes. This is the angular velocity *vector*, not the time derivative of the rotation angles, which is only the same for small angles. In degrees per second with `angles_in_degrees`, and in radians per second otherwise.

All the motion inputs refer to the origin of the body, which is the origin of the sail models, and to the axes of the sail models. The axis conventions, e.g., whether z is up or down, and the reference point are the choice of the user, but the motion input must use the same as the sail models, and the `up_direction` of the wind environment must match them. The FMU can not convert between conventions, e.g., from velocities given about a center of gravity.

### How the motion is applied
The rotation and heave inputs set the pose of the sails, and the velocity inputs set their velocity. The linear velocity is split into a horizontal and a vertical part, in world axes:

- The horizontal part, i.e., the velocity rotated with the rotation input and projected onto the plane normal to the `up_direction`, is the [reference frame velocity](../lifting_line/velocity_input.md#the-reference-frame-velocity) of the lifting line simulation. The horizontal motion of the ship, e.g., in surge and sway, therefore moves the reference frame, which the wake is given relative to, and there is no horizontal translation of the sails.
- The vertical motion is the heave input, which moves the sails along the up direction, e.g., relative to the water surface for the wind profile, and relative to a symmetry plane of the wake that is fixed in the world frame.

The full linear velocity, including the vertical part, is the linear velocity of the sails, so it is part of the velocity felt by the sails. Note that `velocity_heave`, w, is not the time derivative of `heave`: for consistent input, the rate of change of the heave is the vertical part of the linear velocity in world axes, which also has a part from surge and sway when the ship has a pitch or roll angle, e.g., \\( -u \sin(\theta) \\) for a pitch angle \\( \theta \\) with the default axes.

In each time step, the FMU sets the motion of the lifting line simulation, computes the true wind from the wind inputs, applies the inflow corrections, if any, with the motion of the time step, runs the time step, and updates the controller, if any, with the flow measured on the sails. The updated sail settings are used in the next time step. See [use in the FMUs](../lifting_line/complete_sail_model.md#use-in-the-fmus) for more.

### Debug outputs for the motion
The FMU does not check that the pose and the velocity inputs describe the same motion, as it never computes the velocities from the pose. For debugging, it gives the following outputs, which are not used in the simulation:

- `calculated_motion_velocity_linear_*` and `calculated_motion_velocity_angular_*`: the velocities computed from the change in the raw heave and rotation inputs (before the moving average filter, if any) over the time step, with finite differences, in body axes, in the same units as the velocity inputs. The angular velocity is computed from the change in the rotation, so it is the angular velocity vector, correct also when several angles are different from zero, e.g., a roll motion with a heading. The linear velocity includes the reference frame velocity, so it can be compared directly with the linear velocity input. They differ only in the vertical part, in world axes.
- `motion_consistency_residual_linear` and `motion_consistency_residual_angular`: the magnitudes of the [motion consistency residual](../lifting_line/coordinate_systems_and_motion.md#the-motion-consistency-residual), i.e., the difference between the velocity from the change in the pose over the time step and the average of the velocity input at both ends of the time step, in m/s and in the unit of the angular velocity input. They are zero, to round-off, for constant velocities, and small, of second order in the time step, for other consistent input, while, e.g., velocities in world axes instead of body axes, with the wrong sign or in the wrong units, give a residual of the size of the error. The linear residual only checks the vertical motion, as the horizontal motion is the reference frame velocity, which is consistent by definition. The residuals are also computed from the raw inputs, before the moving average filter, if any.

The FMU does not act on the residuals, and it is up to the user to judge them against the velocities of the case. Large residuals at the start of a case are often the first sign of a mismatch in the axis conventions. The debug outputs are zero in the first time step, as there is no previous input.

### Filtering of the motion input
If `input_moving_average_window_size` is larger than zero, the rotation, heave and velocity inputs are filtered with a moving average over this number of time steps before they are used, all with the same window, so that they keep the same delay. The filters keep their own history, so the inputs themselves are not changed. The rotations are averaged as rotations, with quaternions, rather than angle by angle, so that, e.g., headings of 179 and -179 degrees give an average of 180 degrees, rather than zero, and the average is correct also when several angles change at the same time. The heave and the velocities are averaged component by component. A moving average over a number of samples keeps the filtered pose and velocity consistent only with a constant communication step size and a full window, so in the first steps, and with variable step sizes, they can differ slightly also for consistent inputs. Measured velocities are used directly in the forces, including the added mass forces, which depend on the rate of change of the velocity, so noise in the measurements may need to be filtered.

### Time steps and model scale
Each call to `do_step` is a time step in the lifting line simulation. The time step is the time since the previous call to `do_step`, i.e., the time between the current and the previous input, rather than the communication step size of the current call. The same time is used for the finite differences in the debug outputs, for the acceleration of the flow, and for moving a dynamic wake. Variable communication step sizes are therefore supported, also for the added mass forces. In the first time step, and if the time does not increase from one call to the next, the communication step size is used instead.

The controller, if any, is updated once per time step, using all its settings, such as input filters and rate limits, so it may need several time steps to reach the set points.

The `time_model_scale` parameter is a deliberate workaround for hybrid experiments. If it is larger than zero, the time and time step are scaled from model scale to full scale with the square root of this value. All FMUs in a system share the same real time, so it is not possible to give a scaled time to a single FMU. **Only the time is scaled**. All other inputs, such as the rotation, the motion velocities and the wind velocity, are used as they are, and the forces and moments are given as they are. The normal way to use the FMU in hybrid experiments is to do all other scaling between model scale and full scale outside the FMU, e.g., in dedicated logic between the experiment and the simulation. Note that the debug velocities and the motion consistency residuals use the scaled time between the steps.

## Error handling
A typical use case for the FMUs is that they are set up with small errors in the input. Some of the software that runs FMUs does not handle failing FMUs well, so the Stormbird FMUs are designed to not crash, or return an error status, due to errors in the input or in the simulation. Instead, errors are reported with the `error_code` output, which is zero when everything is OK. The error message is printed to the standard error output.

After an error, the sails are not simulated anymore, and all the other outputs are zero, until the FMU is restarted. An error is an indication that something is wrong with the setup, which should be looked into before the simulation is run again. The codes are the same for both FMUs:

| Code | Meaning                                                                       |
|------|-------------------------------------------------------------------------------|
| 0    | No error                                                                      |
| 1    | IO error, e.g., the parameters file could not be found                        |
| 2    | JSON error, e.g., a syntax error or an unknown field in the parameters file   |
| 3    | Invalid input, e.g., an inconsistent setup of the sail model, or dynamic settings in the steady FMU |
| 4    | Other error from Stormbird                                                    |
| 10   | Unexpected error (panic) while setting up the model                           |
| 11   | Unexpected error (panic) while simulating a step                              |
| 12   | The simulation gave forces, moments or input power that are not finite        |
| 13   | The sail model has more than 10 sails                                         |
| 14   | A step was simulated before the model was set up                              |
| 15   | The input is not finite, e.g., a NaN wind velocity, ship speed, rotation or velocity |
| 16   | The `sail_model_index` input does not refer to one of the sail models         |

Codes 10 and 11 indicate a bug in Stormbird or in the FMUs, and should be reported. The codes from 1 to 4 are the codes of the errors in Stormbird itself, and are also used by the [C interface](./c_interface.md), which uses the codes from 20 and up for its own errors.

Setups from before version 0.15.0, with a single `StormbirdLiftingLine` FMU, must be updated. The `steady_state` and `steady_state_optimize_loading` settings are replaced by the steady FMU and its `optimize_loading` setting, and the `use_motion_velocity`, `motion_velocity_in_body_fixed_frame` and `use_motion_velocity_linear_as_freestream` settings and the translation inputs are removed. The motion of the dynamic FMU is always given by the rotation, heave and velocity inputs, as described above, and the outputs are always in the body frame. Unknown settings in the parameters file give error code 2.

## What can the FMUs do?
The FMI-interface inherently comes with more limitations than a conventional API, such as the Python interface. For instance, there are limitations on what type of variables that can be passed to and from different FMUs, and there is a specific order to how functions are executed. Although there are many ways to work around these limitations, the Stormbird FMUs are, for simplicity's sake, designed to only cover the most typical use cases for running lifting line simulations. That is, **they are not intended to be a direct alternative to the Python interface**, but rather a specialized way to use *some* of the functionality.

To be more specific, there are essentially three primary use cases for the Stormbird FMUs:

1) **Coupling of Stormbird to a time-domain ship simulator**, such as [VeSim](https://www.sintef.no/en/software/vesim/), with the dynamic FMU. VeSim is a ship simulator that includes maneuvering and seakeeping models of ships. It can, for instance, simulate a ship moving in waves, including the effect of rudder action and control systems. The software is built around the FMI-standard to couple different sub-models together. Stormbird can, therefore, be one of many models in a ship-system simulation in the time-domain.
2) **Running sail simulations in hybrid experiments**, with the dynamic FMU. Hybrid experiments are experiments where part of the physics is measured experimentally, while other parts are simulated. In the specific case of wind-powered ships, the aerodynamic forces on the sails are simulated while the hydrodynamics are tested in a towing tank. [This article](https://www.sciencedirect.com/science/article/pii/S0029801821015213?via%3Dihub) explains more of how this is done at SINTEF Ocean. The Stormbird FMU was designed to fit well with the laboratory software used at SINTEF Ocean when doing hybrid tests, called [HLCC](https://www.sintef.no/programvare/hlcc/).
3) **Steady-state sail forces in ship simulators**, with the steady FMU, e.g., when a ship simulator searches for the steady speed and drift of the ship, and only needs the sail forces for each condition.

There is no direct coupling to VeSim or HLCC in the Stormbird FMUs, but the choice of input and output variables was made, in part, based on what makes sense for these external software packages. That is, the design of the Stormbird FMU interfaces is not made in isolation.
