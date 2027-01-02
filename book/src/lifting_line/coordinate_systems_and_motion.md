# Coordinate systems and motion

Lifting surfaces are often simulated while they move. The wings can be mounted on a body that moves, for instance a ship, a vehicle or a test rig, or the motion can be part of the problem itself, for instance for a kite or an oscillating wing. In some cases, the motion comes from another model, such as a rigid body solver, and the forces on the wings are given back to that model. This chapter builds on the [velocity input chapter](./velocity_input.md), which explains the freestream velocity and the reference frame velocity for wings that are at rest relative to a frame that moves with a constant velocity. Here, the same input is extended to wings with arbitrary motion. The chapter describes the two coordinate systems in Stormbird, the general definition of the velocity felt by the wings, and how motion is applied to a lifting line simulation. It also covers the motion from the local wing angles, which rotate each wing relative to the body. The local wing angles themselves, and the other control variable of the wings, the internal state, are described in the [internal states chapter](../line_model/internal_states.md).

## The two coordinate systems
Stormbird uses exactly two coordinate systems, called *frames* in the code:

- The **world frame** never rotates. It is either fixed to the ground, or moves with a constant or time-varying velocity relative to the ground, called the [reference frame velocity](./velocity_input.md#the-reference-frame-velocity). A typical choice is a frame that follows the mean motion of the wings, e.g., the forward speed of a ship. The freestream velocity field (e.g., the wind), the wakes, the [symmetry plane](./wake.md#symmetry-condition), the freestream points of a simulation and the positions given to and from CFD solvers are all in the world frame.
- The **body frame** is fixed to the body that carries the wings, e.g., a ship, a vehicle or a test rig. If there is no such body, it is simply a frame that moves with the wings. **The core of the simulation works in the body frame.** This includes the geometry of the wings, the felt velocities, the angles of attack, the solver, all the force calculations, the measurements used by the [controller](../utils/control_system.md), the inflow corrections, and all results.

The only connection between the two frames is the **pose** of the body, which is a rotation, \\( R \\), and a translation, \\( \mathbf{t} \\), that map a point in the body frame to the world frame:

\\[
    \mathbf{x}\_W = R \\, \mathbf{x}\_B + \mathbf{t}
\\]

The translation is the position of the body origin in the world frame. Vectors, such as velocities and forces, are only rotated: \\( \mathbf{v}\_W = R \\, \mathbf{v}\_B \\).

The geometry from the [line force model builder](../line_model/building_line_model.md), i.e., the section points, chord vectors and rotation axes of the wings, is given in the body frame. With a pose that is the identity, which is the default, the two frames are the same, and the geometry is placed in the world frame exactly as it is given.

### The pose
The pose is given as a translation and three rotation angles. The angles are around the x, y and z axes, in that order, in radians. The `rotation_type` sets the order in which the three rotations are applied, as rotations around the *fixed* axes: `XYZ` (default), `XZY`, `YXZ`, `YZX`, `ZXY` or `ZYX`. For instance, `XYZ` first rotates around the x-axis, then around the fixed y-axis, and finally around the fixed z-axis, i.e., \\( R = R\_z R\_y R\_x \\). This is the same as the yaw, pitch and roll convention that is common for ships and aircraft: first yaw around the z-axis, then pitch around the new y-axis, and finally roll around the new x-axis.

The rotation angles are only used at the edge of the library, i.e., in the input and as readable output. Internally, the rotation is stored as a unit quaternion.

The initial pose is set with the `translation`, `rotation` and `rotation_type` fields in the [line force model builder](../line_model/building_line_model.md). The `rotation_type` is also used for all later poses that are given with rotation angles. The pose can then be changed during a simulation, as explained in the sections below.

### Results are given in the body frame
All results from a simulation, such as the forces on each line element, the integrated forces and moments, and the velocities at the control points, are given in the body frame. The moments are about the origin of the body frame. This is usually what is needed when the forces are used in a model of the motion of the body, e.g., a ship or vehicle simulator, as the forces are then given in the same axes as the equations of motion of the body.

If values in the world frame are needed, for instance for plotting the forces on wings that turn, the result can be converted with `to_world()`. This rotates all vectors with the pose, moves the control points with the full pose, and moves the moments from the body origin to the world origin, i.e., \\( \mathbf{M}\_W = R \\, \mathbf{M}\_B + \mathbf{t} \times R \\, \mathbf{F}\_B \\). The `frame` field of the result, `Body` or `World`, tells which frame it is in, also when the result is read from a file. Converting a result that is already in the world frame returns it unchanged. A converted result must not be used where a body-frame result is expected, e.g., as input to a controller. Note also that the world frame may move relative to the ground, if the reference frame velocity is not zero.

<div class="code-tabs">

```python
result = simulation.do_step(
    time = time,
    time_step = time_step,
    freestream_velocity = freestream_velocity,
    reference_frame_velocity = reference_frame_velocity,
)

force_body = result.integrated_forces[0].total             # body axes
force_world = result.to_world().integrated_forces[0].total # world axes
```

```rust,noplayground
let result = simulation.do_step(
    time, time_step, &freestream_velocity, reference_frame_velocity
);

let force_body = result.integrated_forces[0].total;             // body axes
let force_world = result.to_world().integrated_forces[0].total; // world axes
```

</div>

### Typed frames in Rust
In the Rust library, vectors, points and transforms that belong to a frame are *typed* with the frame, through the `stormath::frame` module, so that values from different frames can not be mixed by mistake:

```rust,noplayground
// A direction, velocity, force, ...
pub struct FrameVector<F: Frame>(SpatialVector, PhantomData<F>);

// A position
pub struct FramePoint<F: Frame>(SpatialVector, PhantomData<F>);

pub struct RigidTransform<From: Frame, To: Frame> {
    // A unit quaternion and a translation
}

pub struct RigidBodyVelocity<F: Frame> {
    pub linear: FrameVector<F>,
    pub angular: FrameVector<F>,
}

// The two frames, and the pose, are defined in stormbird::common_utils::frames
pub struct Body;
pub struct World;

pub type Pose = RigidTransform<Body, World>;
```

For instance, `pose.apply_vector` takes a `FrameVector<Body>` and returns a `FrameVector<World>`, and a velocity in world axes can not be given where a velocity in body axes is expected without an explicit conversion. Points and vectors are also separate types, so that the translation of a pose is only applied to points. The frame types serialize as plain vectors, so the JSON input and output are not affected by them.

In Python, all vectors are plain lists with three elements. The frame of each argument and result is instead given in the documentation, and, for the velocities in the motion input, with the `velocity_in_body_frame` argument (see [below](#given)).

Note that the types only protect which *axes* the components of a vector are given in, not what a velocity is measured *relative to*. Converting a velocity between two frames that move relative to each other needs more than a rotation, which is why the felt velocity is defined in one place, as described in the next section.

## Velocities

### The felt velocity
The forces on each line element depend on the velocity of the fluid, typically air, *as felt by the wing*. For a point \\( \mathbf{x}\_B \\) on wing \\( k \\), the felt freestream velocity, in body axes, is:

\\[
    \mathbf{u}\_{felt} = R^T \mathbf{u}\_{air}(\mathbf{x}\_W) - \mathbf{v}\_B - \boldsymbol{\omega}\_B \times \mathbf{x}\_B - \omega\_k \\, \mathbf{a}\_k \times (\mathbf{x}\_B - \mathbf{p}\_k)
\\]

where:

- \\( \mathbf{u}\_{air} \\) is the velocity of the fluid relative to the ground, e.g., the *true wind* for a sail, in world axes, at the world position of the point. This is the [freestream velocity](./velocity_input.md#the-freestream-velocity) that is given as input to the simulation.
- \\( \mathbf{v}\_B \\) is the *total* linear velocity of the body origin relative to the ground, in body axes. For a body that moves with a forward speed, e.g., a ship, this includes that speed.
- \\( \boldsymbol{\omega}\_B \\) is the angular velocity of the body, in body axes.
- \\( \omega\_k \\), \\( \mathbf{a}\_k \\) and \\( \mathbf{p}\_k \\) are the rate of change of the local wing angle, and the direction and a point on the rotation axis of the wing. See [local wing angles and motion](#local-wing-angles-and-motion) below.

The velocity at the control points that is used to compute the forces is the felt freestream velocity, plus the induced velocities from the wakes in the case of a lifting line simulation (the induced velocity will automatically be part of the freestream in an actuator line simulation). This total felt velocity is stored in the force input of the result.

For wings that are at rest relative to the world frame, the body velocity is \\( \mathbf{v}\_B = R^T \mathbf{U}\_{ref} \\), and there is no rotation, so the definition reduces to the [felt velocity in the velocity input chapter](./velocity_input.md#the-felt-velocity), \\( R^T (\mathbf{u}\_{air} - \mathbf{U}\_{ref}) \\).

### The reference frame velocity with motion
The [reference frame velocity](./velocity_input.md#the-reference-frame-velocity), \\( \mathbf{U}\_{ref} \\), is the velocity of the world frame relative to the ground. The felt velocity above only depends on the *total* velocity of the body relative to the ground. The wakes, on the other hand, are in the world frame, and are moved with the fluid velocity relative to the world frame, \\( \mathbf{u}\_{air} - \mathbf{U}\_{ref} \\).

When the body moves relative to the world frame, the reference frame velocity is the part of the velocity of the body that is *not* represented by changes in the pose. Two typical cases:

- **The pose describes all the motion**, e.g., a fully integrated trajectory. The reference frame velocity is then zero, and the translation of the pose grows with the distance that the body has traveled.
- **The pose only describes the motion relative to a frame that follows the mean motion of the body**. The mean velocity of the body, e.g., the forward speed of a ship, is then the reference frame velocity, and the translation of the pose stays small. This is a common way to describe oscillations around a mean motion.

Both give the same felt velocity, and therefore the same forces. The difference is only in where the wakes and the wings are in the world frame. The second case also keeps the numbers in the translation small in long simulations.

The reference frame velocity is not part of the [motion input](#the-motion-input), but given to each time step together with the freestream velocity, as described in the [velocity input chapter](./velocity_input.md#the-reference-frame-velocity). It may vary in time, e.g., to follow the current mean velocity of the body, but the world frame never rotates, so the orientation of the body, e.g., the heading, is always part of the pose.

## Simulation modes and motion
A lifting line simulation is built either in the steady mode or in the dynamic mode, and the mode decides how the motion is given:

- In the **steady mode**, there is no time and no time history. The wings are at rest relative to the reference frame, at a pose that is set with `set_pose`, and the reference frame velocity is given directly to each `solve`. The same input always gives the same result.
- In the **dynamic mode**, the simulation runs in time, with `do_step`, which takes the reference frame velocity of each time step. The motion is set with `set_motion` before each time step, as described in the [next section](#motion-in-the-dynamic-mode).

The mode is part of the *type* of the simulation: `Simulation<Steady>` and `Simulation<Dynamic>` in Rust, and `SimulationSteady` and `SimulationDynamic` in Python. The two types share all the methods that are the same in both modes, such as setting the local wing angles, but the methods that only make sense in one mode only exist on that type. In Rust, calling `set_motion` on a steady simulation is a compile error. In Python, the steady class has no `set_motion` method.

<div class="code-tabs">

```python
from pystormbird.lifting_line import SimulationSteady, SimulationDynamic

# The same setup can be used for both modes, as long as it uses quasi-steady
# settings
steady = SimulationSteady(setup_string)
dynamic = SimulationDynamic(setup_string)

# Steady mode: a pose, and a solution with the velocity of the reference frame
steady.set_pose(
    translation = [0.0, 0.0, 0.0],
    rotation = [0.0, 0.0, np.radians(10.0)]
)

result = steady.solve(
    freestream_velocity = freestream_velocity,
    reference_frame_velocity = [6.0, 0.0, 0.0],
)

# Dynamic mode: a motion input, and a time step with the velocity of the
# reference frame
dynamic.set_motion(
    translation = [0.0, 0.0, 0.0],
    rotation = [0.0, 0.0, np.radians(10.0)],
    body_velocity = "finite_difference",
)

result = dynamic.do_step(
    time = time,
    time_step = time_step,
    freestream_velocity = freestream_velocity,
    reference_frame_velocity = [6.0, 0.0, 0.0],
)
```

```rust,noplayground
use stormath::frame::FrameVector;
use stormath::rotation::RotationType;
use stormath::spatial_vector::SpatialVector;

use stormbird::common_utils::motion::{MotionInput, PoseInput};
use stormbird::common_utils::simulation_mode::{Dynamic, Steady};
use stormbird::lifting_line::simulation::Simulation;
use stormbird::lifting_line::simulation_builder::SimulationBuilder;

let builder = SimulationBuilder::new_from_string(setup_string)?;

// The same builder can be used for both modes, as long as it uses quasi-steady
// settings
let mut steady = builder.build::<Steady>()?;
let mut dynamic = builder.build::<Dynamic>()?;

let pose = PoseInput::from_euler_angles(
    SpatialVector::new(0.0, 0.0, 0.0),
    SpatialVector::new(0.0, 0.0, 10.0_f64.to_radians()),
    RotationType::XYZ,
);

// Steady mode: a pose, and a solution with the velocity of the reference frame
steady.set_pose(pose);

let result = steady.solve(
    &freestream_velocity,
    FrameVector::new(6.0, 0.0, 0.0),
);

// Dynamic mode: a motion input, and a time step with the velocity of the
// reference frame
dynamic.set_motion(MotionInput::finite_difference(pose))?;

let result = dynamic.do_step(
    time,
    time_step,
    &freestream_velocity,
    FrameVector::new(6.0, 0.0, 0.0),
);

// Does not compile: set_motion only exists in the dynamic mode
// steady.set_motion(MotionInput::finite_difference(pose))?;
```

</div>

The rest of this chapter is mostly about the dynamic mode. The [complete sail model](./complete_sail_model.md) has the same two modes, and its dynamic version has a `set_motion` method with the same input. Actuator line simulations do not support motion: the wings are fixed at the initial pose from the line force model builder, which places them in the CFD domain.

## Motion in the dynamic mode

### The motion input
In the dynamic mode, the motion of the body is given once per time step, as one complete value. In Rust, this is a `MotionInput`:

```rust,noplayground
pub struct MotionInput {
    // Relative to the reference frame
    pub pose: PoseInput,
    // How the velocity of the body is found
    pub body_velocity: BodyVelocityInput,
}

pub enum PoseInput {
    EulerAngles {
        translation: FrameVector<World>,
        rotation: SpatialVector,
        rotation_type: RotationType,
    },
    Pose(Pose),
}

pub enum BodyVelocityInput {
    Static,
    FiniteDifference,
    Given(VelocityInput),
}

pub enum VelocityInput {
    // E.g., (u, v, w) and (p, q, r) from a rigid body motion model
    Body(RigidBodyVelocity<Body>),
    World(RigidBodyVelocity<World>),
}
```

The pose is needed in all cases, so it is a field of the struct, while the way the body velocity is found is an enum with three variants, explained below. The constructors `MotionInput::static_pose`, `MotionInput::finite_difference` and `MotionInput::given` cover the three variants. The reference frame velocity is not part of the motion input, as it does not change where the wings are. It is given to each `do_step`, together with the freestream velocity.

In Python, the same input is given as arguments to `set_motion`:

```python
def set_motion(
    self,
    translation: list[float],
    rotation: list[float],
    *,
    # "static", "finite_difference" or "given"
    body_velocity: str = "static",
    # Only for "given"
    velocity_linear: list[float] | None = None,
    velocity_angular: list[float] | None = None,
    velocity_in_body_frame: bool = True,
) -> None
```

The rotation angles are applied with the `rotation_type` of the line force model.

### Three ways to give the velocity of the body
The velocity of the body, \\( \mathbf{v}\_B \\) and \\( \boldsymbol{\omega}\_B \\) in the felt velocity, can be found in three ways.

#### Static
The body has no motion relative to the reference frame:

\\[
    \mathbf{v}\_B = R^T \mathbf{U}\_{ref}, \quad \boldsymbol{\omega}\_B = 0
\\]

This is used to set a pose without any velocity from the change in pose, for instance to move the wings into place before a simulation starts, or for a body that only moves with the reference frame.

<div class="code-tabs">

```python
simulation.set_motion(
    translation = [0.0, 0.0, 0.0],
    rotation = np.radians([0.0, 0.0, 90.0]).tolist(),
    body_velocity = "static",
)
```

```rust,noplayground
let pose = PoseInput::from_euler_angles(
    SpatialVector::new(0.0, 0.0, 0.0),
    SpatialVector::new(0.0, 0.0, 90.0_f64.to_radians()),
    RotationType::XYZ,
);

simulation.set_motion(MotionInput::static_pose(pose))?;
```

</div>

#### Finite difference
The velocities are computed from the change in the pose since the previous time step, with a first-order backward difference. With \\( n \\) the current time step, \\( h\_n \\) the time step given to `do_step`, and \\( \mathbf{t}\_n \\) and \\( R\_n \\) the translation and rotation of the pose:

\\[
    \mathbf{v}\_B = R\_n^T \left( \frac{\mathbf{t}\_n - \mathbf{t}\_{n-1}}{h\_n} + \mathbf{U}\_{ref} \right), \quad \boldsymbol{\omega}\_B = \frac{\log(R\_{n-1}^T R\_n)}{h\_n}
\\]

The angular velocity is computed from the change in the rotation, rather than from the change in the angles. That is, it finds the single rotation around an axis that takes the body from the old to the new rotation, and divides the rotation angle by the time step. This gives the correct angular velocity for all rotation types, also when the angles jump between -π and π. The time step can vary between the time steps.

This is the easiest option when only the position of the body is known, for instance from a prescribed motion.

<div class="code-tabs">

```python
time_step = 0.1

for time_step_index in range(nr_time_steps):
    time = time_step_index * time_step

    roll_angle = np.radians(5.0) * np.sin(0.5 * time)

    simulation.set_motion(
        translation = [0.0, 0.0, 0.0],
        rotation = [roll_angle, 0.0, 0.0],
        body_velocity = "finite_difference",
    )

    result = simulation.do_step(
        time = time,
        time_step = time_step,
        freestream_velocity = freestream_velocity
    )
```

```rust,noplayground
let time_step = 0.1;

for time_step_index in 0..nr_time_steps {
    let time = time_step_index as f64 * time_step;

    let roll_angle = 5.0_f64.to_radians() * (0.5 * time).sin();

    let pose = PoseInput::from_euler_angles(
        SpatialVector::new(0.0, 0.0, 0.0),
        SpatialVector::new(roll_angle, 0.0, 0.0),
        RotationType::XYZ,
    );

    simulation.set_motion(MotionInput::finite_difference(pose))?;

    // No reference frame velocity, i.e., the world frame is fixed to the ground
    let result = simulation.do_step(
        time, time_step, &freestream_velocity, FrameVector::zero()
    );
}
```

</div>

**Note on the first time step:** the previous pose in the first time step is the initial pose from the line force model builder. A first pose that is far from the builder pose therefore gives a large velocity in the first time step. To avoid this, either give the starting pose in the builder, or use one `Static` step first, which moves the wings into place without any velocity.

#### Given
The velocities are given directly, for instance from a rigid body motion solver, such as a ship or vehicle simulator. They are the *total* velocities of the body, i.e., the linear velocity of the body origin relative to the ground, including any mean velocity, and the angular velocity of the body.

By default, the velocities are given in body axes, i.e., as (u, v, w) and (p, q, r), which is common in rigid body dynamics. They can also be given in world axes, in which case they are converted to body axes with the pose of the same motion input. The order of the arguments therefore does not matter.

The angular velocity is the angular velocity *vector* of the body. This is not the same as the time derivative of the rotation angles, except when the body only rotates around a single axis. For instance, for a body with a heading of 90 degrees that rolls, the roll motion is a rotation around the x-axis of the body, which points along the world y-axis. In body axes, the angular velocity is then along the x-axis, and in world axes along the y-axis, while only the time derivative of the angle around the x-axis is non-zero.

<div class="code-tabs">

```python
simulation.set_motion(
    translation = translation,
    rotation = rotation,
    body_velocity = "given",
    velocity_linear = [6.0, 0.0, 0.1],    # (u, v, w)
    velocity_angular = [0.02, 0.0, 0.0],  # (p, q, r)
    velocity_in_body_frame = True,        # The default
)
```

```rust,noplayground
use stormath::frame::{FrameVector, RigidBodyVelocity};
use stormbird::common_utils::frames::Body;
use stormbird::common_utils::motion::VelocityInput;

let velocity = VelocityInput::Body(RigidBodyVelocity {
    linear: FrameVector::<Body>::new(6.0, 0.0, 0.1),   // (u, v, w)
    angular: FrameVector::<Body>::new(0.02, 0.0, 0.0), // (p, q, r)
});

simulation.set_motion(MotionInput::given(pose, velocity))?;
```

</div>

The pose and the given velocities should describe the same motion. This is not required, as the forces only depend on the velocities, but the wakes follow the pose. See the [motion consistency residual](#the-motion-consistency-residual) below.

### When the motion is applied
The motion input applies to the **next time step only**, and is consumed by `do_step`:

- The pose is applied at once, so that `get_freestream_velocity_points` returns the points at the new pose. The freestream velocity for the time step can therefore be computed after `set_motion`. The velocities are found when the time step is run.
- **If `set_motion` is not called before a time step, no motion relative to the reference frame is assumed in that time step**, i.e., the same as `Static` with the current pose. The pose stays as it was after the previous time step, so the body moves with the reference frame. A simulation that sets the motion in some time steps, but forgets it in others, therefore gets time steps without any motion relative to the reference frame, without any error. The motion that was used in each time step is stored in the result, so that it can always be checked.
- Calling `set_motion` more than once before a time step replaces the earlier value. It does not add to it.
- A `FiniteDifference` input always uses the pose from the last time step as the previous pose, also if the time steps in between had no motion input.
- The reference frame velocity is not part of the motion input. It is given to each `do_step`, and is only used in that time step.

The `restart` method starts the simulation again at the next time step: the wake is built again from the inflow of that time step, and the dynamic stall models, the solution from the previous time step, and the history of the flow velocity for the added mass are reset. The motion history is kept, so that the velocities from finite differences stay continuous.

### The motion in the result
The motion that was used in a time step is given in the `motion` field of the result, as an `AppliedMotion`:

```rust,noplayground
pub struct AppliedMotion {
    // Relative to the reference frame
    pub pose: Pose,
    // The rotation of the pose, for readability
    pub euler_angles: SpatialVector,
    pub rotation_type: RotationType,
    // The total velocity, in body axes
    pub body_velocity: RigidBodyVelocity<Body>,
    pub reference_frame_velocity: FrameVector<World>,
    pub consistency_residual: MotionConsistencyResidual,
    // One value per wing, in rad/s
    pub wing_angle_rates: Vec<Float>,
}
```

In JSON, the pose is stored as a unit quaternion and a translation. The Euler angles are computed from the quaternion, so angles outside the standard ranges come back in an equivalent form. In Python, the same values are available as properties on `result.motion`, e.g., `translation`, `rotation` (the quaternion, as `[w, x, y, z]`), `euler_angles`, `velocity_linear`, `velocity_angular`, `reference_frame_velocity` and `wing_angle_rates`.

### The motion consistency residual
When the velocities are given directly, there is nothing that forces the given velocities to match the change in the pose. The *motion consistency residual* checks this. With \\( \mathbf{w} = R \\, \mathbf{v}\_B - \mathbf{U}\_{ref} \\), the velocity of the body origin relative to the reference frame, it is defined as:

\\[
    \mathbf{r}\_{linear} = R\_n^T \left[ \frac{\mathbf{t}\_n - \mathbf{t}\_{n-1}}{h\_n} - \frac{1}{2} \left( \mathbf{w}\_n + \mathbf{w}\_{n-1} \right) \right]
\\]

\\[
    \mathbf{r}\_{angular} = \frac{\log(R\_{n-1}^T R\_n)}{h\_n} - \frac{1}{2} \left( \boldsymbol{\omega}\_{B,n} + \boldsymbol{\omega}\_{B,n-1} \right)
\\]

That is, the change in the pose over a time step is compared with the average of the given velocities at both ends of the time step. Both parts are in body axes, and in physical units: m/s and rad/s. Some properties:

- It is only computed for `Given` velocities. A `FiniteDifference` input is consistent by definition, and a `Static` input explicitly sets the pose without any velocity, so the residual is zero for both.
- For consistent input, the residual is of second order in the time step, and zero for a constant linear velocity and a constant angular velocity. In the first time step, there is no previous velocity, so only the current velocity is used, which gives a first-order error.
- The simulation does not stop or warn based on the residual. There is no single limit that fits all cases, as the mean velocity of the body may be zero and the motion amplitudes small, so the residual must be judged against the velocities that are relevant for each case.

The residual is useful to find the typical errors in the motion input. For instance, a mean velocity of the body that is given as a body velocity, with a fixed translation and no reference frame velocity, gives a linear residual that is about the mean velocity. A vertical motion that is given both in the pose and in the reference frame velocity gives a residual of about the vertical velocity.

<div class="code-tabs">

```python
motion = result.motion

residual_linear = np.linalg.norm(motion.consistency_residual_linear)    # m/s
residual_angular = np.linalg.norm(motion.consistency_residual_angular)  # rad/s
```

```rust,noplayground
let residual = result.motion.consistency_residual;

let residual_linear = residual.linear.length();   // m/s
let residual_angular = residual.angular.length(); // rad/s
```

</div>

### Example: motion from an external model
The example below shows a typical case: a body that moves with a constant forward speed, and oscillates around this mean motion, with a rotation around the x-axis (roll) and a vertical translation (heave). This could, for instance, be a ship that rolls and heaves in waves, where the motion comes from a seakeeping model. The x-axis points forward and the z-axis up, in both frames. The forward speed is the reference frame velocity, so the pose only contains the motion relative to the mean motion. The given velocities are the total velocities of the body, in body axes, so they include the forward speed. Here, an analytical motion is used to represent the output from the external model:

<div class="code-tabs">

```python
import numpy as np

from pystormbird.lifting_line import SimulationDynamic

simulation = SimulationDynamic(setup_string)

forward_speed = 6.0
roll_amplitude = np.radians(5.0)
heave_amplitude = 0.5
frequency = 0.6

time_step = 0.1

for time_step_index in range(nr_time_steps):
    time = time_step_index * time_step

    roll = roll_amplitude * np.sin(frequency * time)
    roll_rate = roll_amplitude * frequency * np.cos(frequency * time)

    heave = heave_amplitude * np.sin(frequency * time)
    heave_rate = heave_amplitude * frequency * np.cos(frequency * time)

    # The total velocity in body axes: the forward speed and the heave
    # velocity, rotated with the roll angle
    velocity_linear = [
        forward_speed,
        heave_rate * np.sin(roll),
        heave_rate * np.cos(roll),
    ]
    velocity_angular = [roll_rate, 0.0, 0.0]

    simulation.set_motion(
        translation = [0.0, 0.0, heave],
        rotation = [roll, 0.0, 0.0],
        body_velocity = "given",
        velocity_linear = velocity_linear,
        velocity_angular = velocity_angular,
    )

    # wind_model: a function that gives the true wind at each point, e.g.,
    # with a boundary layer
    freestream_velocity = wind_model(
        simulation.get_freestream_velocity_points()
    )

    # The forward speed is the velocity of the reference frame
    result = simulation.do_step(
        time = time,
        time_step = time_step,
        freestream_velocity = freestream_velocity,
        reference_frame_velocity = [forward_speed, 0.0, 0.0],
    )

    force = result.integrated_forces[0].total # In body axes
```

```rust,noplayground
use stormath::frame::{FrameVector, RigidBodyVelocity};
use stormath::rotation::RotationType;
use stormath::spatial_vector::SpatialVector;

use stormbird::common_utils::frames::{Body, World};
use stormbird::common_utils::motion::{MotionInput, PoseInput, VelocityInput};
use stormbird::common_utils::simulation_mode::Dynamic;
use stormbird::lifting_line::simulation::Simulation;

let mut simulation = Simulation::<Dynamic>::new_from_string(setup_string)?;

let forward_speed = 6.0;
let roll_amplitude = 5.0_f64.to_radians();
let heave_amplitude = 0.5;
let frequency = 0.6;

let time_step = 0.1;

for time_step_index in 0..nr_time_steps {
    let time = time_step_index as f64 * time_step;

    let roll = roll_amplitude * (frequency * time).sin();
    let roll_rate = roll_amplitude * frequency * (frequency * time).cos();

    let heave = heave_amplitude * (frequency * time).sin();
    let heave_rate = heave_amplitude * frequency * (frequency * time).cos();

    let pose = PoseInput::from_euler_angles(
        SpatialVector::new(0.0, 0.0, heave),
        SpatialVector::new(roll, 0.0, 0.0),
        RotationType::XYZ,
    );

    // The total velocity in body axes: the forward speed and the heave
    // velocity, rotated with the roll angle
    let velocity = VelocityInput::Body(RigidBodyVelocity {
        linear: FrameVector::<Body>::new(
            forward_speed,
            heave_rate * roll.sin(),
            heave_rate * roll.cos(),
        ),
        angular: FrameVector::<Body>::new(roll_rate, 0.0, 0.0),
    });

    simulation.set_motion(MotionInput::given(pose, velocity))?;

    // wind_model: a function that gives the true wind at each point, e.g.,
    // with a boundary layer
    let freestream_velocity = wind_model(
        &simulation.get_freestream_velocity_points()
    );

    // The forward speed is the velocity of the reference frame
    let result = simulation.do_step(
        time,
        time_step,
        &freestream_velocity,
        FrameVector::<World>::new(forward_speed, 0.0, 0.0),
    );

    let force = result.integrated_forces[0].total; // In body axes
}
```

</div>

As the pose and the velocities describe the same motion, the consistency residual is small, except in the first time step, where there is no previous velocity.

> **Warning: the most likely error.** The most common error in the motion input is to give the mean velocity of the body only as part of the given body velocity, while the translation of the pose is kept fixed and the reference frame velocity is zero. In the example above, this is the same as leaving out the reference frame velocity. The pose and the velocity then do not describe the same motion. The forces are still correct, as they only depend on the felt velocity, but the dynamic wake is not moved away from the wings by the mean motion, which gives wrong induced velocities. The [motion consistency residual](#the-motion-consistency-residual) shows this type of error: in the example above, the linear residual would be about 6 m/s. To avoid it, give the mean velocity either as the reference frame velocity or as a growing translation in the pose, but not as a body velocity alone.

### Other interfaces
The motion input is the same in all interfaces that support motion:

- The [C interface](../different_versions/c_interface.md) has `lifting_line_simulation_dynamic_set_motion` and `complete_sail_model_dynamic_set_motion`, where the way the velocity is found is given with the `STORMBIRD_BODY_VELOCITY_STATIC`, `STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE` and `STORMBIRD_BODY_VELOCITY_GIVEN` constants. The reference frame velocity is given to each `lifting_line_simulation_dynamic_do_step`, as 3 doubles.
- The dynamic [FMU](../different_versions/fmu_version.md) sets the motion in every time step from its inputs. The velocity inputs are always the total velocities in body axes, i.e., (u, v, w) and (p, q, r).

## Local wing angles and motion
The [local wing angles](../line_model/internal_states.md#local-wing-angles) rotate each wing around its own rotation axis, relative to the body. As the angles change the geometry of the wings, a change in an angle is also a motion of the wing, which is added to the motion of the body. This is the last term in the [felt velocity](#the-felt-velocity), \\( \omega\_k \\, \mathbf{a}\_k \times (\mathbf{x}\_B - \mathbf{p}\_k) \\), and also enters the flow acceleration used for the added mass. The new geometry is applied at once when the angles are set, so the freestream points follow it, in the same way as for the pose.

### The wing angle rate
In the dynamic mode, the rate of change of each wing angle, \\( \omega\_k \\), is computed with a finite difference of the wing angles since the previous time step. Some details:

- The difference is taken across ±π, so that a change from 179 to -179 degrees is a change of 2 degrees, not -358 degrees.
- In the first time step, the rate is taken against the initial wing angles from the line force model builder, in the same way as the pose.
- There is no input for the wing angle rate, as the wing angles are typically set by a controller, which has no other source for it. In the steady mode, the rate is always zero.
- For a straight wing with the default rotation axis, the control points are on the axis, so the rate does not change the felt velocity at the control points.
- The rates that were used in a time step are stored in the `wing_angle_rates` of the [motion in the result](#the-motion-in-the-result).

For wings that are not straight, or that have a rotation axis away from the span, the wing angle rate does give a velocity at the control points. A controller changes the wing angles in steps, which can then give spikes in the velocity and the added mass forces when the wing angle changes a lot in a single time step. This is limited with the `max_local_wing_angle_change_rate` in the [controller](../utils/control_system.md). Note that the rate limit is applied over the time since the last output of the controller, so with `time_steps_between_updates` larger than one, the change that is allowed over several time steps is applied in a single time step. The motion is then correct on average, but applied in bursts.
