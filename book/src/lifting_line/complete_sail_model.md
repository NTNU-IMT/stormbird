# Complete sail model

A lifting line [simulation](./simulation_overview.md) needs the freestream velocity at every relevant point, and the sail settings, such as the local wing angles and the internal states, must be set from the outside. The **complete sail model** combines a lifting line simulation with a [wind environment](../utils/wind_environment.md), optional [inflow corrections](../utils/inflow_corrections.md) and an optional [control system](../utils/control_system.md), so that the sails can be simulated as a *complete unit*. The input is then a wind condition and a ship speed, and the output is the forces and the input power for each sail, with the sails operated as the control system dictates.

The typical use case is to predict the performance of a sail system in many different conditions, for instance in power prediction or voyage simulation tools. The model can also be used in time-domain simulations, e.g., with gusts or with the motion of the ship. It is available in Rust, in [pystormbird](../different_versions/python_interface.md), and through the [C interface](../different_versions/c_interface.md). It is also the model that is used in the [FMUs](../different_versions/fmu_version.md), as explained [below](#use-in-the-fmus).

## The two simulation modes
The complete sail model has the same two [simulation modes](./simulation_overview.md#the-two-simulation-modes) as the lifting line simulation, and the mode is part of the type in the same way:

- The **steady mode**, `CompleteSailModel<Steady>` in Rust and `CompleteSailModelSteady` in Python, solves for steady-state conditions. Each simulation is independent of earlier calls. The controller, if any, is iterated until the sail settings converge, as described in [steady-state simulations](#steady-state-simulations).
- The **dynamic mode**, `CompleteSailModel<Dynamic>` in Rust and `CompleteSailModelDynamic` in Python, runs the simulation in time, with the controller updated in time, as described in [time-domain simulations](#time-domain-simulations).

The main methods of each mode are:

| Steady mode                                  | Dynamic mode                         |
|----------------------------------------------|--------------------------------------|
| `simulate`, `simulate_optimal`               | `do_step`, `do_multiple_steps`       |
| `set_pose`                                   | `set_motion`                         |
|                                              | `apply_controller_based_on_*`        |

The steady mode must use a lifting line simulation with quasi-steady settings, as a steady simulation can only use the quasi-steady wake. The dynamic mode can use both quasi-steady and dynamic settings.

## Input
Both modes are created from the same `CompleteSailModelBuilder`:

```rust,noplayground
pub struct CompleteSailModelBuilder {
    pub lifting_line_simulation: SimulationBuilder,
    // Default if not given
    pub wind_environment: WindEnvironment,
    // Optional
    pub controller: Option<ControllerBuilder>,
    // Optional
    pub inflow_corrections: Option<InflowCorrectionsBuilder>,
    // Optional
    pub settings: CompleteSailModelSettings,
}

pub struct CompleteSailModelSettings {
    // Default: 10
    pub max_controller_iterations: usize,
    // Default: 0.1 degrees, in radians
    pub allowed_angle_error: Float,
    // Default: 0.001
    pub allowed_relative_internal_state_error: Float,
    // Default: 10, at least 2
    pub nr_loadings_to_test_during_optimization: usize,
    // Default: false
    pub retractable: bool,
    // Default: (-1, 0, 0)
    pub thrust_direction: SpatialVector,
}
```

- `lifting_line_simulation`: the [simulation builder](./simulation_overview.md#creating-a-simulation) for the sails.
- `wind_environment`: the [wind environment](../utils/wind_environment.md), which defines how a wind condition is turned into the true wind at each point. The default wind environment is used if it is not given.
- `controller`: the optional [controller builder](../utils/control_system.md), with one set of set points for each sail. Without a controller, the sails are operated with the local wing angles and internal states that are set directly on the model, with `set_local_wing_angles` and `set_internal_state`, and the controller loading has no effect.
- `inflow_corrections`: optional empirical [inflow corrections](../utils/inflow_corrections.md) of the inflow to the sails, for the disturbances from the ship. The corrections follow the pose of the ship, and are applied to the true wind before it is given to the lifting line simulation.
- `settings`: settings that are specific to the complete sail model, explained in the sections below. The `thrust_direction` is given in the body frame, and also sets the direction that the ship moves in, as explained in the next section.

The model is created from a JSON string with the data for the builder, e.g., made with the `CompleteSailModelBuilder` in [stormbird_setup](#default-sail-models):

<div class="code-tabs">

```python
from pystormbird.lifting_line import (
    CompleteSailModelSteady, CompleteSailModelDynamic
)

steady_model = CompleteSailModelSteady(setup_string)
dynamic_model = CompleteSailModelDynamic(setup_string)
```

```rust,noplayground
use stormbird::common_utils::simulation_mode::{Dynamic, Steady};
use stormbird::lifting_line::complete_sail_model::{
    builder::CompleteSailModelBuilder, CompleteSailModel,
};

let builder = CompleteSailModelBuilder::new_from_string(setup_string)?;

let mut steady_model = builder.build::<Steady>()?;
let mut dynamic_model = builder.build::<Dynamic>()?;

// Or directly from the JSON string
let mut steady_model =
    CompleteSailModel::<Steady>::new_from_string(setup_string)?;
```

</div>

## Ship speed and pose
The velocity of the ship is given as a scalar **ship speed** in each call to the model. The ship moves along the **ship direction**, which is the `thrust_direction` in the settings, rotated with the current pose of the ship, and projected onto the horizontal plane, i.e., the plane normal to the `up_direction` of the wind environment. The ship velocity therefore follows the heading of the ship, but not the roll and the pitch. With the default settings and an unrotated ship, the ship sails in the negative x-direction.

The ship velocity is the [reference frame velocity](./velocity_input.md#the-reference-frame-velocity) of the lifting line simulation. That is, the pose of the ship is relative to a world frame that moves with the ship velocity, and only describes the orientation of the ship and any motion around the mean motion, e.g., the heading, the heel, and the motion in waves. The reference frame velocity that corresponds to a ship speed is returned by `reference_frame_velocity_from_ship_speed`. The pose is set with `set_pose` in the steady mode and with `set_motion` in the dynamic mode, as shown below. With the default pose, the body frame and the world frame are the same.

The wind condition is given in the world frame, with the wind direction measured from the `zero_direction_vector` of the wind environment. A heading that is different from zero therefore changes the direction of the ship relative to the wind. All results are given in the body frame, as for all simulations in Stormbird, so the force along the `thrust_direction` is the thrust, also when the ship is rotated.

In Python, the ship speed is given with the argument `ship_velocity`, which is a float. In Rust, the argument is called `ship_speed`.

For a general velocity of the ship, e.g., with a drift angle that is not part of the pose, the steady methods have versions that end with `_with_reference_frame_velocity`, which take the reference frame velocity as a vector in world axes, instead of the ship speed. In the dynamic mode, a general reference frame velocity is not supported by the complete sail model, as the reference frame velocity of each time step follows the ship speed. Such cases can use the lifting line simulation directly, which takes the reference frame velocity in each `do_step`, as described in the [coordinate systems and motion chapter](./coordinate_systems_and_motion.md).

## Steady-state simulations
There are two main methods for steady-state conditions. The signatures are[^note_signature]:

<div class="code-tabs">

```python
def simulate(
    self,
    *,
    wind_condition: WindCondition,
    ship_velocity: float,
    controller_loading: float,
) -> SimulationResult

def simulate_optimal(
    self,
    *,
    wind_condition: WindCondition,
    ship_velocity: float,
    max_loading: float,
) -> SimulationResult
```

```rust,noplayground
pub fn simulate(
    &mut self,
    wind_condition: &WindCondition,
    ship_speed: Float,
    controller_loading: Float,
) -> SimulationResult

pub fn simulate_optimal(
    &mut self,
    wind_condition: &WindCondition,
    ship_speed: Float,
    max_loading: Float,
) -> SimulationResult
```

</div>

`simulate` simulates the sails with a given controller *loading*. The loading scales all set points in the controller. A loading of 1.0 gives the set points as specified, while 0.0 gives sails in a neutral position. Values outside this range are clamped. The simulation runs in two steps:

1. The controller is first applied based on the wind condition alone, which neglects the velocities induced by the sails.
2. The model then alternates between solving the lifting line simulation and updating the controller based on the result, until the controller output is close to the settings used in the last solution, or until `max_controller_iterations` is reached. The local wing angles must change less than `allowed_angle_error`, and the internal states less than `allowed_relative_internal_state_error` relative to their magnitude. The returned result is from the last solution, so it is consistent with the final sail settings. This makes it possible to reach the set points also when they depend on the induced velocities, e.g., when the controller uses the effective angle of attack, or when the internal state of a rotor sail is given as a spin ratio, which depends on the local velocity. If the set points have damping factors, more iterations are needed to converge.

The steady-state simulations are independent of earlier calls:

- Each solution is a steady solve of the lifting line simulation, see the [steady mode](./simulation_overview.md#the-steady-mode). There is no time history, no added mass and no dynamic stall.
- The ship is at the current pose, and moves with the ship speed, without any other motion.
- The controller is used in the steady mode, where the output is computed directly from the set points. The rate limits, input filters, number of time steps between updates and start time of the controller are only used in the [dynamic mode](#time-domain-simulations).
- Only the steady part of the wind condition is used, so any gusts are neglected.
- The time of the result is zero.

With a controller, the local wing angles and internal states are left at the final output of the controller. Without a controller, the sail settings are not changed, so `simulate` runs a single solution with the current local wing angles and internal states.

`simulate_optimal` runs `simulate` for `nr_loadings_to_test_during_optimization` loadings, evenly distributed from 0.0 to `max_loading`, and returns the result with the highest *effective power*:

\\[
    P\_{effective} = \mathbf{F} \cdot \mathbf{e}\_{thrust} \\, V\_{ship} - P\_{input}
\\]

where \\( \mathbf{F} \\) is the sum of the forces on all sails, in the body frame, \\( \mathbf{e}\_{thrust} \\) is the `thrust_direction`, normalized to unit length, \\( V\_{ship} \\) is the ship speed, and \\( P\_{input} \\) is the sum of the [input power](../line_model/input_power.md) for all sails. In the version with a general reference frame velocity, \\( V\_{ship} \\) is the component of the velocity along the thrust direction, in body axes. The optimization is mainly useful for sails that need power, such as rotor sails and suction sails. For these sails, the maximum thrust does not necessarily give the best net result. It can also be used to reduce the loading in conditions where the full set points give a drag rather than thrust. If `retractable` is `true`, and the best effective power is still negative, the sails are assumed to be retracted, and the forces, moments and input power in the returned result are set to zero. Without a controller, the loading has no effect, so only a single simulation is run, while the check for retractable sails is still applied.

### Simple output
The methods above return a full [`SimulationResult`](../line_model/force_calculations.md), which contains sectional values, the input to the force calculations, and more. Usually only the total values for each sail are needed. Both methods therefore also have a `_simple_output` variant, which takes the same arguments but returns a list with one `SingleSailResult` for each sail:

```rust,noplayground
pub struct SingleSailResult {
    pub force: SpatialVector,  // Total force on the sail
    pub moment: SpatialVector, // Total moment on the sail
    pub input_power: Float,    // Input power to the sail
}
```

The force and moment are the `total` integrated values for each wing in the simulation result. They are given in the body frame, and the moments are about the origin of the body frame. In Python, `force` and `moment` are returned as lists with three elements, and `input_power` as a float.

`simulate_optimal_simple_output` is likely to be the main way to use the complete sail model. It finds the best operating point in a given condition, and returns only the values that are needed in a typical performance prediction.

### The pose in the steady mode
The pose of the ship is set with `set_pose`, and is used by all the following simulations. For instance, for a ship with a heading of 10 degrees and a heel of 5 degrees, with the default rotation type, where the x-axis is along the ship and the z-axis is up:

<div class="code-tabs">

```python
model.set_pose(
    translation = [0.0, 0.0, 0.0],
    rotation = np.radians([5.0, 0.0, 10.0]).tolist(),
)
```

```rust,noplayground
use stormath::rotation::RotationType;
use stormath::spatial_vector::SpatialVector;

use stormbird::common_utils::motion::PoseInput;

model.set_pose(PoseInput::from_euler_angles(
    SpatialVector::new(0.0, 0.0, 0.0),
    SpatialVector::new(5.0_f64.to_radians(), 0.0, 10.0_f64.to_radians()),
    RotationType::XYZ,
));
```

</div>

The heading also rotates the ship direction, so the ship velocity follows the heading, while the heel does not change it.

## Time-domain simulations
In the dynamic mode, the model is run one time step at a time with `do_step`, or from time zero to an end time with `do_multiple_steps`. The input is the time, the time step, the wind condition, and the ship speed. The true wind is computed at the given time, so gusts in the wind condition are included. The signatures are[^note_signature]:

<div class="code-tabs">

```python
def do_step(
    self,
    *,
    time: float,
    time_step: float,
    wind_condition: WindCondition,
    ship_velocity: float,
) -> SimulationResult

def do_multiple_steps(
    self,
    *,
    end_time: float,
    time_step: float,
    wind_condition: WindCondition,
    ship_velocity: float,
) -> list[SimulationResult]
```

```rust,noplayground
pub fn do_step(
    &mut self,
    current_time: Float,
    time_step: Float,
    wind_condition: &WindCondition,
    ship_speed: Float,
) -> SimulationResult

pub fn do_multiple_steps(
    &mut self,
    end_time: Float,
    time_step: Float,
    wind_condition: &WindCondition,
    ship_speed: Float,
) -> Vec<SimulationResult>
```

</div>

`do_step` runs a single time step of the lifting line simulation, with the current sail settings. **The controller is not applied by `do_step`**, so it must be updated separately, with one of these methods:

- `apply_controller_based_on_wind_condition`: from the felt velocity at the control points, without the induced velocities, for the given wind condition, ship speed and pending motion.
- `apply_controller_based_on_freestream`: the same, but from a given freestream velocity, e.g., from the `freestream_velocity` method.
- `apply_controller_based_on_simulation_result`: from the flow measured in a simulation result, i.e., with the induced velocities.

The controller is updated in time, with the rate limits, input filters, number of time steps between updates and start time from the [controller settings](../utils/control_system.md). The methods do nothing if there is no controller. The `time_step` that is given to the methods is the length of the time step that the new settings are applied over, which the rate limits use: for the updates from the wind condition and the freestream, which are called before a time step, the length of that step, and for `apply_controller_based_on_simulation_result`, which is called after a time step, the length of the *next* step, see [limits](../utils/control_system.md#limits).

`do_multiple_steps` restarts the lifting line simulation, i.e., the wake and the dynamic stall models are initialized again, and runs from time zero to `end_time` with a constant wind condition and ship speed, without applying the controller. It is mainly useful with dynamic simulation settings, e.g., to find a converged dynamic wake, or with [gusts](../utils/wind_environment.md) in the wind condition.

### Motion in the dynamic mode
The motion of the ship is set with `set_motion`, before each time step, in the same way as for the [lifting line simulation](./coordinate_systems_and_motion.md#motion-in-the-dynamic-mode). The reference frame velocity is set from the ship speed that is given to each call, in the same way as the lifting line simulation takes it in each `do_step`. The pose is therefore relative to the frame that moves with the ship velocity. Note that velocities that are given directly, i.e., with `body_velocity = "given"` in Python or `BodyVelocityInput::Given` in Rust, are still the *total* velocities of the ship relative to the ground, so they must include the ship velocity.

A typical time loop, with a roll motion, the velocity from finite differences, and the controller updated before each time step:

<div class="code-tabs">

```python
model = CompleteSailModelDynamic(setup_string)

time_step = 0.1
ship_velocity = 6.0

for time_step_index in range(nr_time_steps):
    time = time_step_index * time_step

    roll = roll_amplitude * np.sin(frequency * time)

    model.set_motion(
        translation = [0.0, 0.0, 0.0],
        rotation = [roll, 0.0, 0.0],
        body_velocity = "finite_difference",
    )

    model.apply_controller_based_on_wind_condition(
        time = time,
        time_step = time_step,
        wind_condition = wind_condition,
        ship_velocity = ship_velocity,
        controller_loading = 1.0,
    )

    result = model.do_step(
        time = time,
        time_step = time_step,
        wind_condition = wind_condition,
        ship_velocity = ship_velocity,
    )
```

```rust,noplayground
use stormath::rotation::RotationType;
use stormath::spatial_vector::SpatialVector;

use stormbird::common_utils::motion::{MotionInput, PoseInput};
use stormbird::common_utils::simulation_mode::Dynamic;
use stormbird::lifting_line::complete_sail_model::CompleteSailModel;

let mut model = CompleteSailModel::<Dynamic>::new_from_string(setup_string)?;

let time_step = 0.1;
let ship_speed = 6.0;

for time_step_index in 0..nr_time_steps {
    let time = time_step_index as f64 * time_step;

    let roll = roll_amplitude * (frequency * time).sin();

    let pose = PoseInput::from_euler_angles(
        SpatialVector::new(0.0, 0.0, 0.0),
        SpatialVector::new(roll, 0.0, 0.0),
        RotationType::XYZ,
    );

    model.set_motion(MotionInput::finite_difference(pose))?;

    model.apply_controller_based_on_wind_condition(
        time,
        time_step,
        &wind_condition,
        ship_speed,
        1.0,
    );

    let result = model.do_step(time, time_step, &wind_condition, ship_speed);
}
```

</div>

The motion is set before the controller is applied, as the controller input is computed with the motion that the next time step will use.

## Default sail models
Setting up the lifting line simulation and the controller for a complete sail model requires many choices. The [stormbird_setup](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/stormbird_setup) library therefore comes with a limited set of default sail models, which can be used to set up a complete sail model with reasonable values for all settings. The models are classified by the `DefaultSail` enum:

| Name | Sail type | Basis |
|---|---|---|
| `GenericSingleElementWingSail` | Single element wing sail | Best guess, based on the default [foil model](../sectional_models/foil_model.md) |
| `GenericTwoElementWingSail` | Wing sail with a flap. The internal state is the flap angle | Best guess |
| `RotorSailDeybach2024` | Rotor sail | Lift fitted to Deybach (2024), *Aerodynamics of the Flettner rotor at high Reynolds number* |
| `RotorSailOstman2023` | Rotor sail | Lift fitted to Ostman (2023), *Calculation of Flettner rotor forces using lifting line and CFD methods* |
| `RotorSailTillig2020` | Rotor sail | Lift fitted to the empirical model in Tillig and Ringsberg (2020), *Design, operation and analysis of wind-assisted cargo ships*, which is based on CFD corrected to full-scale measurements, and gives considerably higher lift than the other rotor sail models |
| `SuctionSailCharrier1985` | Suction sail. The internal state is the fan power | Tuned to the wind tunnel data for the original TurboSail in Charrier et al. (1985) |

The names indicate whether a model is a generic best guess, or tuned to a specific source. None of the models are intended to represent a specific commercial sail. Each model is a `SailDefinition` that contains:

- The [section model](../sectional_models/sectional_models_intro.md), which also gives the [input power](../line_model/input_power.md).
- The [controller set points](../utils/control_system.md). The angle of attack set points are *effective* angles of attack, so that multiple sails are operated close to the set points, also when they affect each other. The maximum angle of attack is 5 degrees below the angle where the 2D lift is at its maximum.
- Simulation settings, such as the [solver](./solver.md) and the [circulation correction](../line_model/circulation_strength.md), together with optional virtual extensions of the span.

A definition does not contain the size of the sail, and can be scaled to any chord length (diameter for rotor sails) and height. Limits that depend on the size, such as the maximum revolutions per second of a rotor sail, are scaled automatically.

Each model is available for both the linearized and the iterative [solver](./solver.md), selected with the `SolverType` enum. The linearized solver is the default. The two versions only differ in the stall parameters of the foils, which are set so that the maximum lift, and the angle of attack where it occurs, are about the same for both solvers.

The default sail models use quasi-steady simulation settings, so they can be used in both simulation modes.

### Setting up a model
The `CompleteSailModelBuilder.new_from_default_sail` class method sets up a complete sail model with a sail at each of the given positions:

```python
from stormbird_setup.default_sails import DefaultSail, SolverType
from stormbird_setup.lifting_line import (
    CompleteSailModelBuilder, SymmetryCondition
)
from stormbird_setup.spatial_vector import SpatialVector

builder = CompleteSailModelBuilder.new_from_default_sail(
    sail = DefaultSail.RotorSailDeybach2024,
    positions = [
        SpatialVector(x = -40.0, z = 10.0),
        SpatialVector(x = 40.0, z = 10.0)
    ],
    chord_length = 5.0, # The diameter, for rotor sails
    height = 35.0,
    symmetry_condition = SymmetryCondition.Z,
    solver_type = SolverType.Linearized, # Optional, linearized by default
)

# Input to, e.g., the complete sail model in pystormbird or cstormbird
builder.to_json_file("sail_model.json")
```

- `positions`: the bottom of each sail, in the body frame. All sails use the same model and size.
- `symmetry_condition`: the symmetry condition of the [wake](./wake.md). With `SymmetryCondition.Z`, the plane at z = 0 represents the water surface. A sail with the base on the plane continues as a mirror image below it, which is detected from the position. A sail above the plane, as on the deck of a ship, gets a gap between the base and its mirror image. A general `SymmetryPlane`, e.g., a plane that follows the deck, is checked in the same way, at the pose when the model is built, where the body frame and the world frame are the same.
- `wind_environment` and `settings`: optional, see the [coordinate system](#coordinate-system) section below.
- `inflow_corrections`: optional inflow corrections, with one set of corrections for each sail.

The `sail` can also be a custom `SailDefinition`, for instance a modified default sail. As the definition is a normal stormbird_setup class, it can be stored as a JSON file, and read again later:

```python
from stormbird_setup.default_sails import SailDefinition

definition = DefaultSail.SuctionSailCharrier1985.definition()
definition.virtual_extension_factors = (0.0, 0.5)

definition.to_json_file("my_sail.json")

definition = SailDefinition.from_json_file("my_sail.json")
```

### Coordinate system
The orientation of the sails follows the [wind environment](../utils/wind_environment.md):

- The span of each sail goes along the `up_direction`.
- The chord goes along the `zero_direction_vector`. The ship sails in the opposite direction, so a local wing angle of zero aligns the sails with a head wind.
- The `thrust_direction` in the settings is set opposite of the `zero_direction_vector`, i.e., in the sailing direction. As the thrust direction also gives the [ship direction](#ship-speed-and-pose), the ship then sails in the opposite direction of the `zero_direction_vector`, and a wind direction of zero is a head wind when the ship is not rotated.

The default wind environment has the x-axis pointing backwards and the z-axis pointing up, so that the ship sails in the negative x-direction. To use another coordinate system, give a wind environment with different directions. The `wind_rotation_axis` should then be opposite of the up direction, so that the wind direction is measured in the same way, i.e., clockwise seen from above. For instance, for a coordinate system with the x-axis pointing forward, the y-axis to starboard and the z-axis pointing down:

```python
from stormbird_setup.wind import WindEnvironment

wind_environment = WindEnvironment(
    up_direction = SpatialVector(z = -1.0),
    wind_rotation_axis = SpatialVector(z = 1.0),
    # The ship sails in the positive x-direction
    zero_direction_vector = SpatialVector(x = -1.0),
)

builder = CompleteSailModelBuilder.new_from_default_sail(
    sail = DefaultSail.RotorSailDeybach2024,
    positions = [
        SpatialVector(x = 40.0, z = -10.0),
        SpatialVector(x = -40.0, z = -10.0)
    ],
    chord_length = 5.0,
    height = 35.0,
    symmetry_condition = SymmetryCondition.Z,
    wind_environment = wind_environment,
)
```

The sails then extend in the negative z-direction from the deck, which is 10 m above the water surface, and the thrust direction is `(1, 0, 0)`. With both coordinate systems, a wind direction of 90 degrees is a wind from starboard, and the results are the same, apart from the directions of the force vectors. Note that the controller currently uses the opposite sign for the apparent wind direction, as explained in the [control system](../utils/control_system.md#sign-of-the-apparent-wind-direction) chapter.

**Note**: if the `settings` argument is given, the settings are used as they are, and the thrust direction is not set from the wind environment. It must then be set manually, if it is not the default `(-1, 0, 0)`:

```python
from stormbird_setup.lifting_line.complete_sail_model import (
    CompleteSailModelSettings
)

settings = CompleteSailModelSettings(
    retractable = True,
    thrust_direction = SpatialVector(x = 1.0),
)
```

## Example
The example below runs the rotor sail model from above in the steady mode, for a range of wind directions, using `simulate_optimal_simple_output`:

<div class="code-tabs">

```python
import numpy as np

from stormbird_setup.default_sails import DefaultSail
from stormbird_setup.lifting_line import (
    CompleteSailModelBuilder, SymmetryCondition
)
from stormbird_setup.spatial_vector import SpatialVector

from pystormbird.lifting_line import CompleteSailModelSteady
from pystormbird.wind import WindCondition

builder = CompleteSailModelBuilder.new_from_default_sail(
    sail = DefaultSail.RotorSailDeybach2024,
    positions = [
        SpatialVector(x = -40.0, z = 10.0),
        SpatialVector(x = 40.0, z = 10.0)
    ],
    chord_length = 5.0,
    height = 35.0,
    symmetry_condition = SymmetryCondition.Z,
)

model = CompleteSailModelSteady(builder.to_json_string())

ship_velocity = 12.0 * 0.5144  # 12 knots in m/s

for wind_direction_deg in range(0, 181, 30):
    wind_condition = WindCondition.new_constant(
        direction_coming_from = np.radians(wind_direction_deg),
        velocity = 8.0
    )

    results = model.simulate_optimal_simple_output(
        wind_condition = wind_condition,
        ship_velocity = ship_velocity,
        max_loading = 1.0
    )

    thrust = sum(-result.force[0] for result in results)
    input_power = sum(result.input_power for result in results)

    print(
        f"Wind direction: {wind_direction_deg:3d} deg, "
        f"thrust: {thrust / 1000:6.1f} kN, "
        f"input power: {input_power / 1000:6.1f} kW"
    )
```

```rust,noplayground
use stormbird::common_utils::simulation_mode::Steady;
use stormbird::lifting_line::complete_sail_model::CompleteSailModel;
use stormbird::wind::wind_condition::WindCondition;

// The setup from stormbird_setup, written with builder.to_json_file
let setup_string = std::fs::read_to_string("sail_model.json")?;

let mut model = CompleteSailModel::<Steady>::new_from_string(&setup_string)?;

let ship_speed = 12.0 * 0.5144; // 12 knots in m/s

for wind_direction_deg in (0..=180).step_by(30) {
    let wind_condition = WindCondition::new_constant(
        (wind_direction_deg as f64).to_radians(),
        8.0,
    );

    let results = model.simulate_optimal_simple_output(
        &wind_condition,
        ship_speed,
        1.0,
    );

    let thrust: f64 = results.iter().map(|result| -result.force[0]).sum();
    let input_power: f64 = results.iter()
        .map(|result| result.input_power)
        .sum();

    println!(
        "Wind direction: {:3} deg, thrust: {:6.1} kN, input power: {:6.1} kW",
        wind_direction_deg,
        thrust / 1000.0,
        input_power / 1000.0,
    );
}
```

</div>

The thrust is the negative x-component of the force, which matches the default `thrust_direction`. An example that compares all the default sail models can be found in the [pystormbird examples folder](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/pystormbird/examples).

## Other methods
The model also has methods for more direct control and inspection, in both modes unless stated otherwise:

- `set_local_wing_angles` and `set_internal_state`: set the sail settings manually. Any later controller update overwrites them. In Python, there are also `set_internal_state_linear` and `set_internal_state_piecewise_constant` for [internal states](../line_model/internal_states.md) that vary along the span, and in Rust `set_wing_internal_state`.
- `true_wind_velocity`: the true wind, i.e., the air velocity relative to the ground, at all the freestream points of the simulation, in world axes, without the inflow corrections.
- `freestream_velocity`: the freestream that is given to the simulation, i.e., the true wind with the inflow corrections, if any. The velocity of the ship and the motion of the sails are not part of it, as they are added by the simulation. In the steady mode, it takes the wind condition and the ship speed, and in the dynamic mode also the time and the time step, as the inflow corrections are applied with the motion of the next time step. The steady version also has a `_with_reference_frame_velocity` variant.
- `reference_frame_velocity_from_ship_speed`: the reference frame velocity, in world axes, that corresponds to a ship speed, see [ship speed and pose](#ship-speed-and-pose). In Rust, `ship_direction` gives the direction.
- `inflow_corrections` (Python property): a copy of the inflow corrections, if any, with the state of the last freestream.
- `flow_measurements_from_simulation_result` (Rust): the angle of attack, velocity and apparent wind direction measured on each sail, as used by the controller. The measurements use the spanwise measurement of the controller if there is one, and the default spanwise measurement otherwise, so they are also available without a controller. In the dynamic mode, `update_controller` updates the controller with given measurements, and `controller_inputs_from_freestream` gives the controller input from a freestream velocity.
- `local_wing_angles`, `internal_state`, `get_number_of_sails` and `get_wind_environment` (Python): query the current state of the model. `has_controller` returns true if the model has a controller.

## Use in the FMUs
The [FMUs](../different_versions/fmu_version.md) use the complete sail model, which is set up from the JSON representation of the `CompleteSailModelBuilder`, given under the key `sail_model` in the parameters file of the FMU. The key can also hold a list of models, where the active model is selected with an input to the FMU. There is one FMU for each simulation mode.

The steady FMU, `StormbirdLiftingLineSteady`, uses the steady model, and each step is an independent steady-state simulation:

1. The pose of the ship is set with `set_pose`, from the rotation inputs. Without a controller, the local wing angles and internal states are also set from the inputs.
2. The model is simulated with `simulate`, or with `simulate_optimal` if the loading should be optimized, with the wind condition from the wind inputs and the ship speed input.
3. The flow on each sail is measured with `flow_measurements_from_simulation_result`, which is given as output, together with the forces in the body frame.

The dynamic FMU, `StormbirdLiftingLineDynamic`, uses the dynamic model for time-domain simulations, with either quasi-steady or dynamic simulation settings. Here, the velocity of the ship comes from the motion inputs rather than from a ship speed, so the FMU sets the motion of the lifting line simulation directly. In each time step, the FMU:

1. Sets the motion of the sails from the inputs: a pose with the rotation inputs and a heave along the `up_direction` of the wind environment, and the given total velocities of the ship, in body axes. The reference frame velocity is the horizontal part of the linear velocity, in world axes, so that the horizontal motion is the motion of the reference frame, and the vertical motion is the heave. Without a controller, the local wing angles and internal states are also set from the inputs. With a controller, the inputs are only used in the first time step.
2. Computes the true wind from the wind velocity and direction inputs, and applies the inflow corrections, if any, with the motion of the time step.
3. Runs a single time step of the lifting line simulation.
4. Measures the flow on each sail with `flow_measurements_from_simulation_result`, which is given as output, and updates the controller, if any, with the same measurements. The updated sail settings are used in the next time step.

[^note_signature]: The Python methods are written in Rust, and the Python interface is made with PyO3. The code shown is how the methods would have looked if they were written in Python directly.
