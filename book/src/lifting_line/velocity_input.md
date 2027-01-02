# Velocity input

A lifting line simulation needs the velocity of the fluid, typically air, around the wings. This chapter explains how this velocity is given in the simplest, and most common, case: wings that are at rest relative to a frame that may move with a constant velocity. This could be, for instance, sails on a ship with a constant speed and heading, a wing on a vehicle that drives straight ahead, or a wing in a wind tunnel. This is how the velocity is defined in the [steady mode](./simulation_overview.md#the-steady-mode), and in the dynamic mode when no motion is given. The [coordinate systems and motion chapter](./coordinate_systems_and_motion.md), which comes next, builds on this, and explains how the same input works for wings with arbitrary motion.

## Where the wings are
The velocity of the fluid is given in a coordinate system called the **world frame**. In the simplest case, this frame is fixed to the ground, but it can also move with a constant velocity, as explained in the section on the [reference frame velocity](#the-reference-frame-velocity) below. The world frame never rotates.

The geometry of the wings is given in their own coordinate system, the **body frame**, e.g., fixed to the ship that carries the sails. The *pose* of the body, i.e., a translation and a rotation, places the wings in the world frame. The initial pose is set in the [line force model builder](../line_model/building_line_model.md), and is the identity by default, so that the wings are placed in the world frame exactly as they are given. In the steady mode, the pose can be changed with `set_pose` between the solutions, for instance to give a ship a new heading. All results, such as the forces on the wings, are given in the body frame. The two frames and the pose are explained in detail in the [coordinate systems and motion chapter](./coordinate_systems_and_motion.md#the-two-coordinate-systems).

## The freestream velocity
Both `solve` in the steady mode and `do_step` in the dynamic mode take the **freestream velocity** as input, together with the [reference frame velocity](#the-reference-frame-velocity). This is the velocity of the fluid relative to the ground, \\( \mathbf{u}\_{air} \\), e.g., the true wind for a sail, in world axes. It is *not* the velocity felt by the wings: the velocity of the wings is added by the simulation, as described in the section on [the felt velocity](#the-felt-velocity) below.

The freestream velocity is given as a list of vectors, one for each of the **freestream points** of the simulation. The points are in the world frame, and are found with the `get_freestream_velocity_points` method. Which points this is depends on the wake model:

- With a **quasi-steady wake**, the points are only the control points of the line force model, as the wake is built from the felt velocity at the control points in every solution.
- With a **dynamic wake**, the points are the control points, followed by the points of the wake. The wake points are moved with the freestream velocity at each point, minus the reference frame velocity, as explained in the [wake chapter](./wake.md). The dynamic wake is only used in the dynamic mode.

The points follow the pose, so the freestream velocity must be computed after the pose is set, i.e., after `set_pose` in the steady mode. For the dynamic mode, see [when the motion is applied](./coordinate_systems_and_motion.md#when-the-motion-is-applied).

### Why spatially varying input?
The freestream velocity is given at each point, rather than as a single vector, so that velocity fields that vary in space can be used in the simulations. Some examples are:

- **Atmospheric boundary layer model:** the wind speed, and possibly also the direction, varies with the height above the ground or the sea. A model of the boundary layer can be used to give a different velocity at each point.
- **Simplified models of viscous wakes:** the flow around the wings is often affected by separated flow from other parts of the structure, e.g., the superstructure and deck equipment on a ship, or from other wings. There exist simplified models to account for this, which can be connected to the lifting line simulations through the freestream velocity. In that case, the position of each point matters for how the velocity should be affected. The [inflow corrections](../utils/inflow_corrections.md) are one such model.
- **CFD data as input:** a velocity field from a CFD simulation of the surroundings without the wings, e.g., the hull and superstructure of a ship, can be used to make an interpolation model, which then gives the freestream velocity at each point.

### Code example
Generating the freestream velocity consists of two steps: get the freestream points from the simulation, and compute the velocity at each point. The example below uses the steady mode, but the dynamic mode works the same way, with the points found before each time step. See the [code examples](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/pystormbird/examples) for more.

<div class="code-tabs">

```python
from pystormbird.lifting_line import SimulationSteady

simulation = SimulationSteady(setup_string)

# Assumes a class that models the variation in wind velocity with the height
wind_model = AtmosphericBoundaryLayer(
    reference_wind_velocity = wind_velocity,
    wind_direction = wind_direction,
)

# Query the simulation for the right points, in the world frame
points = simulation.get_freestream_velocity_points()

# The velocity at each point, as a list such as [u_x, u_y, u_z]
freestream_velocity = [wind_model.get_velocity(point) for point in points]

result = simulation.solve(freestream_velocity = freestream_velocity)
```

```rust,noplayground
use stormath::frame::FrameVector;
use stormath::spatial_vector::SpatialVector;

use stormbird::common_utils::simulation_mode::Steady;
use stormbird::lifting_line::simulation::Simulation;

let mut simulation = Simulation::<Steady>::new_from_string(setup_string)?;

// Assumes a type that models the variation in wind velocity with the height
let wind_model = AtmosphericBoundaryLayer::new(wind_velocity, wind_direction);

// Query the simulation for the right points, in the world frame
let points = simulation.get_freestream_velocity_points();

// The velocity at each point
let freestream_velocity: Vec<SpatialVector> = points
    .iter()
    .map(|point| wind_model.get_velocity(*point))
    .collect();

// No reference frame velocity, i.e., the wings are at rest
let result = simulation.solve(&freestream_velocity, FrameVector::zero());
```

</div>

## The felt velocity
The forces on the wings depend on the velocity of the fluid *as felt by the wings*. When the wings are at rest relative to the world frame, and the world frame moves with the reference frame velocity, \\( \mathbf{U}\_{ref} \\), the felt freestream velocity at a point is, in body axes:

\\[
    \mathbf{u}\_{felt} = R^T \left( \mathbf{u}\_{air} - \mathbf{U}\_{ref} \right)
\\]

where \\( R \\) is the rotation of the pose. That is, the velocity of the fluid relative to the wings, rotated to the axes of the body. For a sail on a ship, this is the *apparent wind*: the true wind minus the velocity of the ship.

The velocity at the control points that is used to compute the forces is the felt freestream velocity, plus the induced velocities from the wakes. This total felt velocity is stored in the [force input](../line_model/force_calculations.md#input-to-the-force-calculations) of the result. When the wings move relative to the world frame, more terms are added, as explained in the [general definition of the felt velocity](./coordinate_systems_and_motion.md#the-felt-velocity).

## The reference frame velocity
The **reference frame velocity**, \\( \mathbf{U}\_{ref} \\), is the velocity of the world frame relative to the ground, in world axes. With wings that are at rest relative to the world frame, it is the velocity of the wings, e.g., the velocity of a ship. It is used in two ways:

- In the [felt velocity](#the-felt-velocity), as the velocity of the wings.
- When the dynamic wake is moved, as the wake points are in the world frame, and must therefore be moved with the velocity of the fluid *relative to the world frame*, i.e., \\( \mathbf{u}\_{air} - \mathbf{U}\_{ref} \\).

The world frame never rotates, so the orientation of the body, e.g., the heading of a ship, is always given by the pose, while the reference frame velocity gives the speed and the direction of the motion. For a ship, the reference frame velocity is typically along the heading, but this is not required, e.g., for a ship with a drift angle.

The reference frame velocity is given directly to each `solve` in the steady mode, and to each `do_step` in the dynamic mode, together with the freestream velocity, as the two together describe the motion of the fluid relative to the world frame. It is zero by default in Python, and must always be given in Rust. It is not kept between the calls.

### In the steady mode
In the steady mode, for a ship that sails with 6 m/s along the x-axis of the world frame, with a heading of 10 degrees relative to the x-axis:

<div class="code-tabs">

```python
import numpy as np

from pystormbird.lifting_line import SimulationSteady

simulation = SimulationSteady(setup_string)

simulation.set_pose(
    translation = [0.0, 0.0, 0.0],
    rotation = [0.0, 0.0, np.radians(10.0)]
)

# The true wind at the freestream points, after the pose is set
freestream_velocity = wind_model(simulation.get_freestream_velocity_points())

result = simulation.solve(
    freestream_velocity = freestream_velocity,
    reference_frame_velocity = [6.0, 0.0, 0.0],
)
```

```rust,noplayground
use stormath::frame::FrameVector;
use stormath::rotation::RotationType;
use stormath::spatial_vector::SpatialVector;

use stormbird::common_utils::motion::PoseInput;
use stormbird::common_utils::simulation_mode::Steady;
use stormbird::lifting_line::simulation::Simulation;

let mut simulation = Simulation::<Steady>::new_from_string(setup_string)?;

simulation.set_pose(PoseInput::from_euler_angles(
    SpatialVector::new(0.0, 0.0, 0.0),
    SpatialVector::new(0.0, 0.0, 10.0_f64.to_radians()),
    RotationType::XYZ,
));

// The true wind at the freestream points, after the pose is set
let freestream_velocity = wind_model(
    &simulation.get_freestream_velocity_points()
);

let result = simulation.solve(
    &freestream_velocity,
    FrameVector::new(6.0, 0.0, 0.0),
);
```

</div>

Each solution is independent of the earlier ones, so the reference frame velocity, the pose and the freestream velocity can all be changed between the calls, e.g., to compute the forces for many headings and speeds.

### In the dynamic mode
In the dynamic mode, the reference frame velocity is given to each time step in the same way. A body with a **constant velocity** therefore does not need any motion input at all: give the velocity of the body in world axes as the reference frame velocity in every time step, the orientation in the initial pose of the line force model, and the velocity of the fluid relative to the ground as the freestream velocity. For instance, for a ship that sails with 6 m/s along the x-axis:

<div class="code-tabs">

```python
from pystormbird.lifting_line import SimulationDynamic

simulation = SimulationDynamic(setup_string)

for time_step_index in range(nr_time_steps):
    time = time_step_index * time_step

    # The true wind at the freestream points, which include the dynamic wake
    freestream_velocity = wind_model(simulation.get_freestream_velocity_points())

    result = simulation.do_step(
        time = time,
        time_step = time_step,
        freestream_velocity = freestream_velocity,
        reference_frame_velocity = [6.0, 0.0, 0.0],
    )
```

```rust,noplayground
use stormath::frame::FrameVector;

use stormbird::common_utils::simulation_mode::Dynamic;
use stormbird::lifting_line::simulation::Simulation;

let mut simulation = Simulation::<Dynamic>::new_from_string(setup_string)?;

for time_step_index in 0..nr_time_steps {
    let time = time_step_index as f64 * time_step;

    // The true wind at the freestream points, which include the dynamic wake
    let freestream_velocity = wind_model(
        &simulation.get_freestream_velocity_points()
    );

    let result = simulation.do_step(
        time,
        time_step,
        &freestream_velocity,
        FrameVector::new(6.0, 0.0, 0.0),
    );
}
```

</div>

The reference frame velocity may change between the time steps, e.g., when a ship changes its speed. How it is used together with motion relative to the world frame is explained in the [coordinate systems and motion chapter](./coordinate_systems_and_motion.md#the-reference-frame-velocity-with-motion).

### The velocity relative to the body as input
A freestream velocity that is the velocity *relative to the body*, e.g., the apparent wind for a sail, rather than the velocity relative to the ground, is also possible. The reference frame velocity must then be zero, and the body must have no motion. This is the same as using a world frame that moves with the body, and gives the same felt velocity, and the same forces. The velocity of the body must then not also be given as the reference frame velocity, or as motion, as it would be counted twice.
