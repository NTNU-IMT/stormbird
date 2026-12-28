# Simulation overview

Lifting line simulations in Stormbird are managed and executed through a `Simulation` structure. The responsibility of this structure is to store and update the data that is needed for a simulation: the [line force model](../line_model/line_model_intro.md), the [wake](./wake.md), the [solver](./solver.md), and, for simulations in time, the history of the earlier time steps.

A simulation is built in one of two **simulation modes**: the **steady mode**, for steady-state conditions, or the **dynamic mode**, for simulations in time. This chapter describes the two modes, how a simulation is created, and how it is run.

## The two simulation modes

### The steady mode
The steady mode solves for a steady-state condition, where the wings are at rest relative to the reference frame. There is no time, no time step and no history. Each solution is found with a single call to `solve`, and does not depend on earlier calls, so the same input always gives the same result. More specifically:

- The wake is always a quasi-steady wake, which is built again for the current input in each solution.
- The solver starts from scratch in each solution, without the solution from an earlier call. The default solver is the linearized solver, see the [solver chapter](./solver.md).
- There is no added mass, as the flow acceleration is zero, and no dynamic stall. If the line force model has [dynamic stall models](../sectional_models/dynamic_stall.md), the static values of the section models are used.
- The [pose](./coordinate_systems_and_motion.md#the-pose) of the body is set with `set_pose`, and the velocity of the body is given directly to each `solve`, as the [reference frame velocity](./velocity_input.md#the-reference-frame-velocity).

The steady mode is the natural choice when many independent conditions are computed, for instance for a polar of the forces as a function of the wind direction, or for an optimization of the wing angles.

### The dynamic mode
The dynamic mode runs the simulation in time, with one call to `do_step` for each time step. The state from the earlier time steps affects the next, in the following ways:

- With a dynamic wake, the wake is shed from the wings and moved with the flow in each time step.
- The solver starts from the solution of the previous time step. The default solver is the iterative solver, with only a few iterations per time step, as the solution continues over many time steps.
- The flow acceleration, which is used for the added mass forces, and the [velocities of the motion](./coordinate_systems_and_motion.md#three-ways-to-give-the-velocity-of-the-body), when they are not given directly, are found from the history of the earlier time steps.
- Dynamic stall models, if any, are updated in each time step.
- The motion of the body is set with `set_motion` before each time step, as described in the [coordinate systems and motion chapter](./coordinate_systems_and_motion.md#motion-in-the-dynamic-mode).

The dynamic mode can use both the quasi-steady and the dynamic wake. A dynamic simulation with a quasi-steady wake, often called a *quasi-steady* simulation, is useful when the effect of the wake history is small, but the time still matters, e.g., because of [motion](./coordinate_systems_and_motion.md), gusts, a controller or dynamic stall. A converged dynamic wake for a steady condition is also found with the dynamic mode, by running many time steps with a constant input.

### The mode and the wake model
The simulation mode and the wake model are two separate choices. The mode is chosen when the simulation is built, while the wake model is chosen in the [simulation settings](#simulation-settings). The possible combinations are:

| Simulation mode | Quasi-steady wake | Dynamic wake |
|-----------------|-------------------|--------------|
| Steady          | Yes               | No           |
| Dynamic         | Yes               | Yes          |

A steady simulation with dynamic settings gives an error when it is built, as the dynamic wake can only be found by time stepping. A setup with quasi-steady settings can therefore be used in both modes, for instance to compare a steady solution with a time-domain simulation of the same line force model.

### The mode is part of the type
The mode is part of the *type* of the simulation: `Simulation<Steady>` and `Simulation<Dynamic>` in Rust, and the `SimulationSteady` and `SimulationDynamic` classes in Python. The two types share all the methods that are the same in both modes, e.g., `get_freestream_velocity_points`, `set_local_wing_angles` and `set_internal_state`, while the methods that only make sense in one mode only exist on that type:

| Steady mode | Dynamic mode                |
|-------------|-----------------------------|
| `set_pose`  | `set_motion`                |
| `solve`     | `do_step`                   |
|             | `restart`, `motion_preview` |

In Rust, calling a method of the wrong mode is a compile error. In Python, the method does not exist on the class, so the error comes when the code is run.

### Which structures have a mode
Only the structures that run a simulation, or that change in time, have a mode:

- The lifting line simulation, `Simulation<M>`.
- The [complete sail model](./complete_sail_model.md#the-two-simulation-modes), `CompleteSailModel<M>`, which is built with a simulation of the same mode.
- The [controller](../utils/control_system.md#the-controller-in-the-two-simulation-modes), `Controller<M>`, which is built in the same mode as the complete sail model.

The other structures are the same in both modes, e.g., the line force model, the section models, the wind environment and the wind conditions, the inflow corrections, the solvers and the wake settings. The builders of the structures with a mode are also mode-free, so the same JSON input can be used in both modes. Settings that only matter in one mode, such as the rate limits of a controller in the steady mode, are allowed in the other mode, but are not used. The only exception is the dynamic wake in the steady mode, which gives an error, as explained above. The actuator line has no mode, as it is always run in time together with a CFD solver.

## Creating a simulation
A simulation is created from a `SimulationBuilder`. An overview of the fields in the builder is shown below:

```rust,noplayground
pub struct SimulationBuilder {
    pub line_force_model: LineForceModelBuilder,
    pub simulation_settings: SimulationSettings,
}
```

The only field that must be given is the [builder for the line force model](../line_model/building_line_model.md). The `simulation_settings` default to a quasi-steady wake with default settings, see [below](#simulation-settings). The [reference frame velocity](./velocity_input.md#the-reference-frame-velocity) is not part of the builder, as it is given to each solution in the steady mode, and to each time step in the dynamic mode.

The builder itself does not depend on the mode, so the same builder can be used to build simulations in both modes. In Rust, the mode is given as a type parameter to `build`. In Python, the simulation is created from a JSON string with the data for the builder, which is most easily made with the `SimulationBuilder` in the [stormbird_setup](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/stormbird_setup) library. The mode is chosen with the class that is used:

<div class="code-tabs">

```python
from stormbird_setup.lifting_line import SimulationBuilder, QuasiSteadySettings

from pystormbird.lifting_line import SimulationSteady, SimulationDynamic

# line_force_model: a LineForceModelBuilder from stormbird_setup, made
# before this
simulation_builder = SimulationBuilder(
    line_force_model = line_force_model,
    simulation_settings = QuasiSteadySettings(),
)

setup_string = simulation_builder.to_json_string()

steady = SimulationSteady(setup_string)
dynamic = SimulationDynamic(setup_string)
```

```rust,noplayground
use stormbird::common_utils::simulation_mode::{Dynamic, Steady};
use stormbird::lifting_line::simulation::Simulation;
use stormbird::lifting_line::simulation_builder::SimulationBuilder;

// setup_string: a JSON string with the data for the builder
let builder = SimulationBuilder::new_from_string(setup_string)?;

let mut steady = builder.build::<Steady>()?;
let mut dynamic = builder.build::<Dynamic>()?;

// Or directly from the JSON string
let mut dynamic = Simulation::<Dynamic>::new_from_string(setup_string)?;
```

</div>

## Simulation settings
The simulation settings are an enum that chooses the wake model, together with the settings for the wake and the solver:

```rust,noplayground
pub enum SimulationSettings {
    QuasiSteady(QuasiSteadySettings),
    Dynamic(DynamicSettings),
}
```

The `QuasiSteady` variant gives a quasi-steady wake, made of horseshoe vortices that are aligned with the felt freestream velocity in each solution, and can be used in both modes. The `Dynamic` variant gives a dynamic wake, made of vortex panels that are shed from the wings and moved with the flow in each time step, and can only be used in the dynamic mode. Note that the variant chooses the *wake*, and not the simulation mode.

Both variants have the same general fields: one for the [solver](./solver.md) and one for the [wake](./wake.md):

```rust,noplayground
pub struct QuasiSteadySettings {
    pub solver: Option<SolverBuilder>,
    pub wake: QuasiSteadyWakeSettings,
}

pub struct DynamicSettings {
    pub solver: Option<SolverBuilder>,
    pub wake: DynamicWakeBuilder,
}
```

The solver is optional. If it is not given, the default solver of the simulation mode is used: the linearized solver in the steady mode, and the iterative solver in the dynamic mode. The default settings of the iterative solver also depend on the mode, see the [solver chapter](./solver.md) for more.

In JSON, the variant is given as the name of the variant, e.g., `{"QuasiSteady": {"wake": { ... }}}` or `{"Dynamic": {"wake": { ... }}}`. With stormbird_setup, the variant is chosen with the `QuasiSteadySettings` or the `DynamicSettings` class.

## Running a simulation
Both modes take the freestream velocity at all the freestream points of the simulation as input. This is the velocity of the fluid relative to the ground, in world axes. See the [freestream velocity section](./velocity_input.md#the-freestream-velocity) for more on how this input is defined and how to generate it.

The return value in both modes is a [SimulationResult](../line_model/force_calculations.md), which contains the forces, the circulation strength and the velocities at the control points, among other things. The results are given in the body frame, as explained in the [coordinate systems and motion chapter](./coordinate_systems_and_motion.md#results-are-given-in-the-body-frame). The result structure has a Python implementation as well, with some helper methods to interpret the results.

### Running in the steady mode
In the steady mode, a solution is found with the `solve` method. The input is the freestream velocity, and the reference frame velocity, i.e., the velocity of the body relative to the ground, in world axes. In Python, the reference frame velocity is optional, with zero as the default. The signatures are[^note1]:

<div class="code-tabs">

```python
def solve(
    self,
    *,
    freestream_velocity: list[list[float]],
    reference_frame_velocity: list[float] = [0.0, 0.0, 0.0],
) -> SimulationResult
```

```rust,noplayground
pub fn solve(
    &mut self,
    freestream_velocity: &[SpatialVector],
    reference_frame_velocity: FrameVector<World>,
) -> SimulationResult
```

</div>

The time of the result is always zero. A typical use is a loop over several conditions, e.g., several wind directions, where each solution is independent of the others:

<div class="code-tabs">

```python
simulation = SimulationSteady(setup_string)

points = simulation.get_freestream_velocity_points()

results = []
for wind_direction in wind_directions:
    # wind_model: a function that gives the true wind at each point, e.g.,
    # with a boundary layer
    freestream_velocity = wind_model(points, wind_direction)

    result = simulation.solve(
        freestream_velocity = freestream_velocity,
        reference_frame_velocity = [6.0, 0.0, 0.0],
    )

    results.append(result)
```

```rust,noplayground
use stormath::frame::FrameVector;

let mut simulation = Simulation::<Steady>::new_from_string(setup_string)?;

let points = simulation.get_freestream_velocity_points();

let mut results = Vec::new();

for wind_direction in wind_directions {
    // wind_model: a function that gives the true wind at each point, e.g.,
    // with a boundary layer
    let freestream_velocity = wind_model(&points, wind_direction);

    let result = simulation.solve(
        &freestream_velocity,
        FrameVector::new(6.0, 0.0, 0.0),
    );

    results.push(result);
}
```

</div>

The freestream points only change when the [pose](./coordinate_systems_and_motion.md#the-pose) or the [local wing angles](../line_model/internal_states.md#local-wing-angles) are changed, so they can be found once in this example.

### Running in the dynamic mode
In the dynamic mode, the simulation is run one time step at a time with the `do_step` method. The input is the current time, the time step, the freestream velocity, and the reference frame velocity of the time step, in world axes, in the same way as for `solve` in the steady mode. In Python, the reference frame velocity is optional, with zero as the default. The time step is the time since the previous time step. It is used both to move the wake and for the finite differences, e.g., for the flow acceleration, so it may vary between time steps. The signatures are[^note1]:

<div class="code-tabs">

```python
def do_step(
    self,
    *,
    time: float,
    time_step: float,
    freestream_velocity: list[list[float]],
    reference_frame_velocity: list[float] = [0.0, 0.0, 0.0],
) -> SimulationResult
```

```rust,noplayground
pub fn do_step(
    &mut self,
    time: f64,
    time_step: f64,
    freestream_velocity: &[SpatialVector],
    reference_frame_velocity: FrameVector<World>,
) -> SimulationResult
```

</div>

Each call to `do_step` performs the following steps:

1. Apply the motion of the time step, from the last call to `set_motion`, if any. See [when the motion is applied](./coordinate_systems_and_motion.md#when-the-motion-is-applied).
2. In the first time step, or after a `restart`, initialize the simulation, e.g., build the first wake from the inflow of the time step.
3. Compute the felt freestream velocity at the control points, in the body frame.
4. Update the wake from the previous time step, in the world frame. With a dynamic wake, the wake points are moved with the flow, and new wake panels are shed from the wings.
5. Build a frozen version of the wake, which is used to compute the induced velocities efficiently in the solver, and rotate it to the body frame.
6. Solve for the circulation strength, starting from the solution of the previous time step, and update the wake with the new strength.
7. Calculate the flow acceleration and the forces in the body frame, and update the dynamic stall models, if any.

The freestream points of a dynamic wake move in each time step, and all the freestream points move with the motion of the body, so the freestream velocity must be computed again before each time step. Any motion must be set with `set_motion` before the points are found, as described in the [coordinate systems and motion chapter](./coordinate_systems_and_motion.md#motion-in-the-dynamic-mode):

<div class="code-tabs">

```python
simulation = SimulationDynamic(setup_string)

time = 0.0
time_step = 0.1

while time < end_time:
    # Any motion is set here, before the points are found

    points = simulation.get_freestream_velocity_points()

    freestream_velocity = wind_model(points, wind_direction)

    result = simulation.do_step(
        time = time,
        time_step = time_step,
        freestream_velocity = freestream_velocity,
        reference_frame_velocity = [6.0, 0.0, 0.0],
    )

    time += time_step
```

```rust,noplayground
let mut simulation = Simulation::<Dynamic>::new_from_string(setup_string)?;

let mut time = 0.0;
let time_step = 0.1;

while time < end_time {
    // Any motion is set here, before the points are found

    let points = simulation.get_freestream_velocity_points();

    let freestream_velocity = wind_model(&points, wind_direction);

    let result = simulation.do_step(
        time,
        time_step,
        &freestream_velocity,
        FrameVector::new(6.0, 0.0, 0.0),
    );

    time += time_step;
}
```

</div>

The `restart` method starts the simulation again from the next time step: the wake is built again from the inflow of that time step, and the dynamic stall models, the solution of the previous time step and the history of the flow velocity are reset. The motion history is kept, so that the velocities from [finite differences](./coordinate_systems_and_motion.md#finite-difference) stay continuous. This can, for instance, be used when the conditions change so much that the old wake is no longer relevant.

The dynamic mode with a quasi-steady wake and a constant input is not the same as the steady mode, even for a single time step, as the default solver in the dynamic mode only does a few iterations per time step. For steady-state conditions, the steady mode should therefore be used.

[^note1]: The Python methods are written in Rust, and the Python interface is made with PyO3. The code shown is how the methods would have looked if they were written in Python directly.
