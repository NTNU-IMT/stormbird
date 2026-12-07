# Functional Mockup Interface (FMI) to run lifting line simulations

This crate generates a Functional Mockup Unit (FMU) that can execute lifting line simulations in a
dynamic situation, possibly together with other models that support the
[FMI-standard](https://fmi-standard.org/). The FMU can be built for either version 2 or version 3 of
the standard, with version 2 as the default.

The FMU is built around the `CompleteSailModel` in Stormbird, which combines a lifting line
simulation with a wind environment and an optional controller. See the
[Stormbird book](https://jarlekramer.github.io/stormbird_book_pages/) for more information about the
model and about how to use the FMU.

## Build instructions
The interface is automatically generated using the `Fmu` derive macro from
[fmu_from_struct](https://github.com/jarlekramer/fmu_from_struct). To build and package the FMU:

- Install the cargo subcommand that builds and packages FMUs, by running
  `cargo install cargo-fmu-from-struct`
- Run `cargo fmu-from-struct --release` in this folder. This compiles the library and packages it
  as `target/fmu/release/StormbirdLiftingLine.fmu`. All arguments except `--resources` and
  `-o/--output` are passed on to `cargo build`, so features can be activated as usual, e.g.,
  `cargo fmu-from-struct --release --features parallel`
- The version of the FMI standard is selected with the cargo features `fmi2` (default) and `fmi3`.
  Exactly one of them must be active. To build an FMU for version 3, turn off the default feature:
  `cargo fmu-from-struct --release --no-default-features --features fmi3`. Both versions are
  written to the same path by default, so use `-o/--output` to keep both, e.g.,
  `-o target/fmu/release/StormbirdLiftingLine_fmi3.fmu`. Version 2 is the most tested version.
- Optional: to optimize specifically for the local CPU, first set the environment variable
  `RUSTFLAGS="-C target-cpu=native"`. The FMU will then not necessarily run on other computers.
- Optional: use `--resources <PATH>` to include a folder as the `resources` folder in the FMU, for
  instance with a `parameters.json` file (see below). By default, the `resources` folder in this
  crate is used, if it exists.
- Copy/move the resulting `StormbirdLiftingLine.fmu` to wherever you like, and load it using your
  preferred FMI simulator to execute. This can for instance be
  [FMPy](https://github.com/CATIA-Systems/FMPy) or the simulator from
  [Open Simulation Platform](https://opensimulationplatform.com/)

A plain `cargo build` compiles the library and writes the model description to
`target/fmu/stormbird_lifting_line/modelDescription.xml`, where it can be inspected, but does not
package the FMU.

## Input
The FMU has two parameters:

- `parameters_path`: path to a JSON file with the parameters for the model. If empty, the file
  `parameters.json` in the resources folder of the FMU is used.
- `time_model_scale`: if larger than zero, the time and time step are scaled from model scale to
  full scale with the square root of this value. This is a deliberate workaround for hybrid
  experiments, where all FMUs in the system share the same real time, so a scaled time can not be
  given to a single FMU. **Only the time is scaled.** All other inputs, such as the translation,
  the motion velocities and the wind velocity, are used as they are, and the forces and moments are
  given as they are. The normal way to use the FMU in hybrid experiments is to do all other
  scaling between model scale and full scale outside the FMU, e.g., in dedicated logic between the
  experiment and the simulation. Note that the velocities computed from the translation and
  rotation inputs with finite differences use the scaled time between the steps, so the
  translation must be given in full scale.

The parameters file contains the complete sail model, under `sail_model`, and settings that are
specific to the FMU. Only `sail_model` is required:

```json
{
    "sail_model": {
        "lifting_line_simulation": { ... },
        "wind_environment": { ... },
        "controller": { ... },
        "settings": { ... }
    },
    "angles_in_degrees": false,
    "use_motion_velocity": false,
    "motion_velocity_in_body_fixed_frame": false,
    "use_motion_velocity_linear_as_freestream": false,
    "input_moving_average_window_size": 0,
    "number_of_iterations_before_building_model": 0,
    "steady_state": false,
    "steady_state_optimize_loading": false
}
```

The `sail_model` is the JSON representation of a `CompleteSailModelBuilder`, which can be generated
with the `CompleteSailModelBuilder` class in the
[stormbird_setup](https://pypi.org/project/stormbird_setup/) Python package. Only the
`lifting_line_simulation` is required. The `wind_environment` is the default wind environment if
not given. The `controller` is optional. Without a controller, the local wing angles and internal
states are taken from the inputs of the FMU at every time step. With a controller, the inputs are
only used as initial values.

The whole parameters file can be set up in Python with the `LiftingLineFmuParameters` class in
[stormbird_setup](https://pypi.org/project/stormbird_setup/), which has all the settings in the file
as fields, with the same default values as the FMU, and checks that the settings are consistent:

```python
from stormbird_setup.fmu import LiftingLineFmuParameters
from stormbird_setup.lifting_line import CompleteSailModelBuilder

parameters = LiftingLineFmuParameters(
    sail_model = CompleteSailModelBuilder(
        lifting_line_simulation = simulation_builder, # A lifting line SimulationBuilder
    ),
    angles_in_degrees = True,
)

parameters.to_json_file("parameters.json")
```

See the `two_moving_wings` example in the `examples` folder for a complete setup.

The `sail_model` can also be a list of sail models, which is described in the section on
[multiple sail models](#multiple-sail-models) below.

The FMU can model up to 10 sails, which is the number of inputs and outputs for each sail.

## Multiple sail models
The `sail_model` in the parameters file can be a list of complete sail models, rather than a single
model. This is intended for cases where the sail configuration should be changed during a
simulation, without restarting the FMU, e.g., for different runs in a hybrid experiment. The models
can, for instance, have a different number of sails, different sail positions or different
controllers. All the other settings in the parameters file are shared by the models.

```json
{
    "sail_model": [
        { "lifting_line_simulation": { ... } },
        { "lifting_line_simulation": { ... }, "controller": { ... } }
    ],
    "angles_in_degrees": true
}
```

The active model is selected with the integer input `sail_model_index`, starting at zero. The
default value is zero, so the first model is used if the input is not connected. With a single sail
model, the index must be zero. The index of the model that is simulated is given as the output
`active_sail_model_index`.

All the models are built and checked when the FMU is set up, so errors in any of the models are
reported at the start of the simulation, rather than when the model is switched to. In the
`LiftingLineFmuParameters` class in stormbird_setup, `sail_model` can also be given as a list.

When the index changes during a simulation, the FMU switches to the new model at the start of the
next time step. The switch behaves as if the FMU was restarted with the new model:

- The new model is a fresh copy, so the wake, the dynamic stall models and the controller, including
  its input filters and rate limits, start from scratch. Switching back to an earlier model also
  gives a fresh copy, without the state from the earlier run.
- The time given to the new model starts at zero at the switch, so that, e.g., the `start_time` of
  the controller is counted from the switch.
- The local wing angles and internal states from the inputs are used as initial values, in the same
  way as in the first time step of the FMU.
- All the outputs for the sails are set to zero, so that sails that are not in the new model get
  zero output.
- The motion of the sails is continuous across the switch, so that the velocities from finite
  differences are correct also in the first time step after the switch. This requires that both
  models use the same `rotation_type`. Otherwise, the first time step after the switch has zero
  velocity, as the first time step of the FMU.
- Settings that are not part of the sail model are not reset. This includes the moving average
  filters on the motion input and `number_of_iterations_before_building_model`, which is only used
  at the start of the simulation.

With dynamic settings for the lifting line simulation, the wake must develop again after a switch,
so the forces have a transient in the first time steps, as at the start of a simulation. A message
is printed to the standard error output at each switch.

An index that does not refer to one of the models gives error code 16. As for other errors, the
model is then not simulated anymore until the FMU is restarted, also if the index is changed back
to a valid value.

## Output
The outputs are:
- the total forces and moments, and the forces and moments on each sail
- the power consumed by the sails, in total, `input_power`, and for each sail, `input_power_sail_1`
  to `input_power_sail_10`. The power is computed with the input power model of each wing, e.g.,
  for the motors of rotor sails or the fans of suction sails, and is zero for sails that do not
  need power.
- the angle of attack, velocity and apparent wind direction measured on each sail, and the current
  internal state of each sail
- the velocities of the motion computed from the translation and rotation inputs
- the index of the active sail model, `active_sail_model_index`
- the error code, see below

## Motion
The translation and rotation inputs set the position of the sails. The rotation inputs are the
angles around the x, y and z axes, applied in the order given by the `rotation_type` in the line
force model (default: around x, then y, then z, i.e., the same as yaw, pitch and roll). The
velocities of the motion are computed from the change in the translation and rotation with finite
differences. The angular velocity is computed from the change in the rotation matrix, so it is the
angular velocity vector, which is correct also when several angles are different from zero, e.g., a
roll motion with a heading.

In the first time step, there is no previous position, so the velocities are zero. The motion is
tracked in every time step, also while waiting for `number_of_iterations_before_building_model`.

The finite differences use the time since the previous call to `do_step`, i.e., the time between
the current and the previous input, rather than the communication step size of the current call.
The same time is used as the time step of the lifting line simulation, e.g., for the acceleration
of the flow and for moving a dynamic wake. Variable communication step sizes are therefore
supported, with one exception: the flow acceleration in Stormbird still assumes a constant time
step, so added mass forces, if turned on (not the default), are not correct with variable step
sizes. This will be fixed in a later version. In the first time step, and if the time does not
increase from one call to the next, the communication step size is used instead.

If `input_moving_average_window_size` is larger than zero, the translation, rotation and motion
velocity inputs are filtered with a moving average over this number of time steps before they are
used. The filters keep their own history, so the inputs themselves are not changed, and an input
that is not set again by the importer is filtered as the value it holds. The rotation angles are
made continuous before they are averaged, so that, e.g., headings of 179 and -179 degrees give an
average close to 180 degrees, rather than zero. This assumes that each angle changes less than 180
degrees between two time steps. Each angle is averaged independently, which is a good approximation
for the short windows that the filter is intended for.

If `use_motion_velocity` is true, the velocity inputs are used instead of the computed velocities.
The `motion_velocity_angular_*` inputs are the angular velocity *vector*, not the time derivative of
the rotation angles. With `motion_velocity_in_body_fixed_frame`, both the linear and the angular
velocity inputs are given in the body fixed coordinate system, e.g., (u, v, w) and (p, q, r) from a
ship simulator. Otherwise, they are given in the global coordinate system.

The sails are simulated as long as the velocity they feel, i.e., the wind minus the motion of the
sails, is not zero. A moving ship in calm wind therefore gives forces.

## Time-domain and steady state mode
By default, the FMU runs a time-domain simulation, where each call to `do_step` is a time step in
the lifting line simulation, with the time and time step from the importer. This works with both
quasi-steady and dynamic settings for the lifting line simulation. A controller, if any, is updated
once per time step, using all its settings, such as input filters and rate limits, so it may need
several time steps to reach the set points.

With `"steady_state": true`, each call to `do_step` is instead an independent steady state
simulation, using the steady state methods of the complete sail model:

- The lifting line simulation must use quasi-steady settings. Dynamic settings give error code 3.
- The sails are placed at the input translation and rotation, without any motion velocity.
- The ship velocity is the linear motion velocity input, in the global or body fixed coordinate
  system, depending on `motion_velocity_in_body_fixed_frame`.
- With a controller, the model iterates between simulations and controller updates until the
  controller output has converged, with `controller_loading` as the loading. The time-domain
  settings of the controller are not used. Without a controller, the local wing angles and
  internal states from the input are used.
- With `"steady_state_optimize_loading": true`, the loading that gives the highest effective power
  is searched for, up to the `controller_loading` input.

The result does not depend on the time, the time step or earlier time steps.

## Error codes
The FMU is designed to not crash, or return an error status to the importer, due to errors in the
input or in the simulation. This is because errors in the input are common when an FMU is set up,
and not all software that runs FMUs handles failing FMUs well. Instead, errors are reported with the
`error_code` output, which is zero when everything is OK. The error message is printed to the
standard error output.

After an error, the model is not simulated anymore, and all other outputs are zero, until the FMU
is restarted. An error is an indication that something is wrong with the setup, which should be
looked into before running again.

| Code | Meaning                                                                       |
|------|-------------------------------------------------------------------------------|
| 0    | No error                                                                      |
| 1    | IO error, e.g., the parameters file could not be found                        |
| 2    | JSON error, e.g., a syntax error or an unknown field in the parameters file   |
| 3    | Invalid input, e.g., an inconsistent setup of the sail model                  |
| 4    | Other error from Stormbird                                                    |
| 10   | Unexpected error (panic) while setting up the model                           |
| 11   | Unexpected error (panic) while simulating a time step                         |
| 12   | The simulation gave forces, moments or input power that are not finite        |
| 13   | The sail model has more than 10 sails                                         |
| 14   | A time step was simulated before the model was set up                         |
| 15   | The input gave a freestream velocity that is not finite, e.g., a NaN input    |
| 16   | The `sail_model_index` input does not refer to one of the sail models         |

The codes from 1 to 4 are the same as the codes from `stormbird::error::Error::code`, and the same codes are used by the C interface, cstormbird, which uses the codes from 20 and up for its own errors. Codes 10 and
11 indicate a bug in Stormbird or in the FMU, and should be reported.
