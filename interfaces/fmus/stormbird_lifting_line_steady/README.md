# Functional Mockup Interface (FMI) to run steady lifting line simulations

This crate generates a Functional Mockup Unit (FMU), `StormbirdLiftingLineSteady`, where each call
to `do_step` is an independent steady state lifting line simulation, e.g., for a ship simulator that
searches for the steady speed of a ship with sails. The FMU follows the
[FMI-standard](https://fmi-standard.org/), and can be built for either version 2 or version 3 of
the standard, with version 2 as the default.

Time-domain simulations, e.g., for hybrid experiments or seakeeping, are done with the separate
dynamic FMU in `../stormbird_lifting_line_dynamic`. The code that is shared by the two FMUs is in
the library crate `../stormbird_fmu_common`.

The FMU is built around the steady `CompleteSailModel` in Stormbird, which combines a lifting line
simulation with a wind environment and an optional controller. See the
[Stormbird book](https://jarlekramer.github.io/stormbird_book_pages/) for more information about the
model.

## Build instructions
The interface is automatically generated using the `Fmu` derive macro from
[fmu_from_struct](https://github.com/jarlekramer/fmu_from_struct). To build and package the FMU:

- Install the cargo subcommand that builds and packages FMUs, by running
  `cargo install cargo-fmu-from-struct`
- Run `cargo fmu-from-struct --release` in this folder. This compiles the library and packages it
  as `target/fmu/release/StormbirdLiftingLineSteady.fmu`. All arguments except `--resources` and
  `-o/--output` are passed on to `cargo build`, so features can be activated as usual, e.g.,
  `cargo fmu-from-struct --release --features parallel`
- The version of the FMI standard is selected with the cargo features `fmi2` (default) and `fmi3`.
  Exactly one of them must be active. To build an FMU for version 3, turn off the default feature:
  `cargo fmu-from-struct --release --no-default-features --features fmi3`. Both versions are
  written to the same path by default, so use `-o/--output` to keep both, e.g.,
  `-o target/fmu/release/StormbirdLiftingLineSteady_fmi3.fmu`. Version 2 is the most tested version.
- Optional: use `--resources <PATH>` to include a folder as the `resources` folder in the FMU, for
  instance with a `parameters.json` file (see below). By default, the `resources` folder in this
  crate is used, if it exists.

A plain `cargo build` compiles the library and writes the model description to
`target/fmu/stormbird_lifting_line_steady/modelDescription.xml`, where it can be inspected, but does
not package the FMU.

## Parameters
The FMU has one parameter, `parameters_path`: the path to a JSON file with the parameters for the
model. If empty, the file `parameters.json` in the resources folder of the FMU is used.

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
    "optimize_loading": false
}
```

The `sail_model` is the JSON representation of a `CompleteSailModelBuilder`, which is built in the
steady mode. The lifting line simulation must use quasi-steady settings, as a steady simulation can
not use the dynamic wake; dynamic settings give error code 3. Settings that are only used in
time-domain simulations, e.g., added mass, dynamic stall and the time-domain settings of the
controller, are allowed, but not used. Only the `lifting_line_simulation` is required. The
`wind_environment` is the default wind environment if not given. The `controller` is optional.

- `angles_in_degrees`: whether the angles in the inputs and outputs are given in degrees, rather
  than radians.
- `optimize_loading`: if true, each simulation searches for the controller loading that gives the
  highest effective power, i.e., the thrust times the ship speed minus the input power, up to the
  `controller_loading` input. The thrust is the force along the `thrust_direction` in the settings
  of the sail model, in the body frame.

The whole parameters file can be set up in Python with the `LiftingLineSteadyFmuParameters` class in
[stormbird_setup](https://pypi.org/project/stormbird_setup/):

```python
from stormbird_setup.fmu import LiftingLineSteadyFmuParameters
from stormbird_setup.lifting_line import CompleteSailModelBuilder

parameters = LiftingLineSteadyFmuParameters(
    sail_model = CompleteSailModelBuilder(
        lifting_line_simulation = simulation_builder, # With QuasiSteadySettings
    ),
    angles_in_degrees = True,
)

parameters.to_json_file("parameters.json")
```

The FMU can model up to 10 sails, which is the number of inputs and outputs for each sail.

## Inputs
- `wind_velocity` and `wind_direction_coming_from`: the true wind, with a power model for the
  variation of the velocity with height. The wind direction is positive around the
  `wind_rotation_axis` of the wind environment, which is the negative z-axis by default, i.e.,
  clockwise seen from above, while the heading is positive around the z-axis.
- `ship_speed`: the speed of the ship, along the direction of the ship, which is the horizontal part
  of the `thrust_direction` in the settings of the sail model (default: the negative x-axis of the
  ship), rotated with the pose. The sails feel the wind minus the velocity of the ship, so a moving
  ship in calm wind gives forces.
- `rotation_x`, `rotation_y` and `rotation_z`: the rotation of the ship (roll, pitch and heading),
  i.e., the angles around the x, y and z axes, applied in the order given by the `rotation_type` in
  the line force model. There is no translation input, as the position of the ship has no effect
  in a steady simulation.
- `local_wing_angle_1` to `local_wing_angle_10` and `section_models_internal_state_1` to
  `section_models_internal_state_10`: the settings of the sails. Without a controller, they are used
  in every step. With a controller, they are only used as initial values in the first step, as the
  controller then sets the sails in each simulation.
- `controller_loading`: the loading of the controller, from 0 (sails in neutral position) to 1
  (maximum angle of attack, spin ratio, flap angle or suction rate). With `optimize_loading`, the
  maximum loading in the search.
- `sail_model_index`: the index of the active sail model, see
  [multiple sail models](#multiple-sail-models).

The time and the communication step size from the importer are not used. With a controller, the
model iterates between simulations and controller updates until the controller output has
converged. The result therefore only depends on the inputs of the step, and not on the time or on
earlier steps.

## Multiple sail models
The `sail_model` in the parameters file can be a list of complete sail models, rather than a single
model, e.g., to compare sail configurations without restarting the FMU. All the other settings in
the parameters file are shared by the models.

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
`active_sail_model_index`. All the models are built and checked when the FMU is set up.

When the index changes, the FMU switches to a fresh copy of the new model in the next step. The
local wing angles and internal states from the inputs are then used as initial values, and the
outputs for sails that are not in the new model are zero. A message is printed to the standard
error output at each switch. An index that does not refer to one of the models gives error code
16.

## Output
The outputs are:
- the total forces and moments, and the forces and moments on each sail, in the **body frame**,
  i.e., in the axes of the ship, with the moments about the origin of the body
- the power consumed by the sails, in total, `input_power`, and for each sail, `input_power_sail_1`
  to `input_power_sail_10`. The power is computed with the input power model of each wing, e.g.,
  for the motors of rotor sails or the fans of suction sails, and is zero for sails that do not
  need power.
- the angle of attack, velocity and apparent wind direction measured on each sail, and the current
  internal state of each sail
- the index of the active sail model, `active_sail_model_index`
- the error code, see below

If the velocity felt by the sails is zero, e.g., in calm wind with zero ship speed, the forces are
zero, but the input power and the internal states are still given as outputs. The measured flow
direction is not defined in that case, so the controller and the optimization of the loading are
not used, and the sail settings from the previous step are kept.

## Error codes
The FMU is designed to not crash, or return an error status to the importer, due to errors in the
input or in the simulation. Instead, errors are reported with the `error_code` output, which is zero
when everything is OK. The error message is printed to the standard error output.

After an error, the model is not simulated anymore, and all other outputs are zero, until the FMU
is restarted.

| Code | Meaning                                                                       |
|------|-------------------------------------------------------------------------------|
| 0    | No error                                                                      |
| 1    | IO error, e.g., the parameters file could not be found                        |
| 2    | JSON error, e.g., a syntax error or an unknown field in the parameters file   |
| 3    | Invalid input, e.g., dynamic settings for the lifting line simulation         |
| 4    | Other error from Stormbird                                                    |
| 10   | Unexpected error (panic) while setting up the model                           |
| 11   | Unexpected error (panic) while simulating a step                              |
| 12   | The simulation gave forces, moments or input power that are not finite        |
| 13   | The sail model has more than 10 sails                                         |
| 14   | A step was simulated before the model was set up                              |
| 15   | The input is not finite, e.g., a NaN wind velocity, ship speed or rotation    |
| 16   | The `sail_model_index` input does not refer to one of the sail models         |

The codes are the same as in the dynamic FMU. The codes from 1 to 4 are the same as the codes from
`stormbird::error::Error::code`. Codes 10 and 11 indicate a bug in Stormbird or in the FMU, and
should be reported.
