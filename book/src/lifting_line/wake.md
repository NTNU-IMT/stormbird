# Lifting line wake

The vortex wakes from the wings are the most important part of a lifting line simulation. They are responsible for modeling how the velocity is affected by the wings themselves, i.e., the lift-induced velocities. How the induced velocities are calculated depends on several settings. Setting up a wake model is therefore done using settings structures, which contain both settings used directly by the final wake structures and settings used when initializing the wake structures. This section explains the two wake models, and what the available settings mean.

## Quasi-steady and dynamic wakes
Inside a simulation structure, the wake is represented as a `WakeData` structure that looks like this:

```rust
pub enum WakeData {
    Dynamic(DynamicWake),
    QuasiSteady(QuasiSteadyWake),
}
```

That is, the exact nature of the data depends on whether the wake is quasi-steady or dynamic:

- In the **quasi-steady** case, the wake is a set of horseshoe vortices, one for each line element, where the trailing vortices follow the velocity felt by the wings. The wake is rebuilt from scratch for every time step, so it has no memory of previous time steps, but the wake from the last time step is kept for [post-processing](#wake-export-and-induced-velocities). The quasi-steady wake is fast, but cannot model the dynamic variations in the lift-induced velocities, or a deformed wake shape.
- In the **dynamic** case, the wake consists of many vortex panels behind each line element, where both the strength and position of the panels evolve over time. This allows for modeling of the history of the wing motion, deformed wake shapes and viscous cores that change along the wake, but is more computationally expensive.

The wake settings are given as part of the [simulation settings](./simulation_overview.md), as a `QuasiSteadyWakeSettings` structure for the quasi-steady wake and a `DynamicWakeBuilder` structure for the dynamic wake. The quasi-steady wake can be used in both [simulation modes](./simulation_overview.md#the-mode-and-the-wake-model), while the dynamic wake can only be used in the dynamic mode.

### The frozen wake used by the solver
In both cases, the [solver](./solver.md) does not work with the wake directly. Instead, the wake is converted to a *frozen wake* at the beginning of every time step, where the shape of the wake is fixed. The induced velocity at each control point is then computed as:

\\[
    \mathbf{u}\_{i, j} = \mathbf{u}\_{fixed, j} + \sum\_k \mathbf{A}\_{j, k} \Gamma\_k
\\]

where \\( \Gamma\_k \\) is the unknown circulation strength on line element \\( k \\), \\( \mathbf{A}\_{j, k} \\) is the induced velocity at control point \\( j \\) from the vortices with unknown strength on line element \\( k \\), assuming unit strength, and \\( \mathbf{u}\_{fixed, j} \\) is the induced velocity from the parts of the wake where the strength is already known. For the quasi-steady wake, the whole horseshoe vortex has the unknown strength, so the fixed part is zero. For the dynamic wake, only the first panels behind the wings have unknown strength by default, while the rest of the panels have known strengths from previous time steps.

## Settings shared by both wake models

### Symmetry condition
The symmetry condition specifies if a symmetry plane should be assumed when calculating the lift-induced velocities:

```rust
pub enum SymmetryCondition {
    NoSymmetry,
    X,
    Y,
    Z,
    Plane {
        point: SpatialVector,
        normal: SpatialVector,
        frame: SymmetryPlaneFrame, // Default: World
    },
}

pub enum SymmetryPlaneFrame {
    World,
    Body,
}
```

The default is `NoSymmetry`. The variants `X`, `Y` and `Z` place a symmetry plane through the origin of the world frame, normal to the given axis. For instance, `Z` gives a symmetry plane at \\( z = 0 \\), which is typically used to model the sea surface, the ground, or a deck below the wings, so that the wings must be placed above or below this plane.

The `Plane` variant is a general plane, given by a point on the plane and a normal. The normal does not need to be of unit length, but can not be zero, and either direction gives the same plane. The `frame` decides how the plane moves:

- `World`: the plane is fixed in the [world frame](./coordinate_systems_and_motion.md#the-two-coordinate-systems), like the planes normal to the axes. This is the default.
- `Body`: the plane is fixed in the body frame, i.e., it moves with the pose of the body, exactly like the wings. This can, for instance, be used for the deck of a ship that moves in waves.

As an example, a plane 2.5 meters below the origin of the body frame, that follows the body, can be given like this in a JSON input:

```json
{
    "Plane": {
        "point": {"x": 0.0, "y": 0.0, "z": -2.5},
        "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
        "frame": "Body"
    }
}
```

In the Python setup library, the same plane is made with the `SymmetryPlane` class, which can be used everywhere a `SymmetryCondition` can be used:

<div class="code-tabs">

```python
from stormbird_setup.spatial_vector import SpatialVector
from stormbird_setup.lifting_line.wake import (
    SymmetryPlane, SymmetryPlaneFrame
)

symmetry_condition = SymmetryPlane(
    point = SpatialVector(z = -2.5),
    normal = SpatialVector(z = 1.0),
    frame = SymmetryPlaneFrame.Body
)
```

```rust,noplayground
use stormbird::lifting_line::singularity_elements::symmetry_condition::{
    SymmetryCondition, SymmetryPlaneFrame
};

let symmetry_condition = SymmetryCondition::Plane {
    point: SpatialVector::new(0.0, 0.0, -2.5),
    normal: SpatialVector::new(0.0, 0.0, 1.0),
    frame: SymmetryPlaneFrame::Body,
};
```

</div>

The symmetry plane can also be changed during a simulation, with the `set_symmetry_condition` method on the simulation. This is useful when the plane moves in another way than the body, e.g., the ground under a body that moves over a terrain, where the height and the slope of the ground change over time. The new condition replaces the old one completely, and is used from the next solution or time step. The current plane, in the world frame, is returned by `symmetry_plane`:

<div class="code-tabs">

```python
new_condition = SymmetryPlane(
    point = SpatialVector(z = ground_height),
    normal = ground_normal
)

simulation.set_symmetry_condition(new_condition.to_json_string())

# A tuple with a point and the unit normal, or None if there is no symmetry
point, normal = simulation.symmetry_plane()
```

```rust,noplayground
let new_condition = SymmetryCondition::Plane {
    point: SpatialVector::new(0.0, 0.0, ground_height),
    normal: ground_normal,
    frame: SymmetryPlaneFrame::World,
};

simulation.set_symmetry_condition(new_condition)?;

// Some(SymmetryPlane), or None if there is no symmetry
if let Some(plane) = simulation.symmetry_plane() {
    println!("{:?}, {:?}", plane.point(), plane.normal());
}
```

</div>

The symmetry is modeled with the method of images. For a plane through the point \\( \mathbf{o} \\), with the unit normal \\( \mathbf{n} \\), the point \\( \mathbf{p} \\) is mirrored in the plane as:

\\[
    \mathbf{p}\_m = \mathbf{p} - 2 \left( (\mathbf{p} - \mathbf{o}) \cdot \mathbf{n} \right) \mathbf{n}
\\]

The induced velocity is computed both at the actual point and at the mirrored point. The velocity at the mirrored point is then reflected in the plane, i.e., the sign of the component normal to the plane is flipped, before the two are added:

\\[
    \mathbf{u} = \mathbf{u}(\mathbf{p}) + \mathbf{u}(\mathbf{p}\_m) - 2 \left( \mathbf{u}(\mathbf{p}\_m) \cdot \mathbf{n} \right) \mathbf{n}
\\]

This gives zero velocity through the symmetry plane.

**Warning:** the motion of the wings is not checked against the symmetry plane. It is up to the user to make sure that the wings and the wake stay on one side of the plane.

### Viscous core length
The value of the lift-induced velocity will go to infinity, according to potential theory, if one tries to evaluate it too close to a vortex line. This may cause problems when the vortex lines from one wing pass close to another wing, or close to the wake points of a dynamic wake. To handle this, Stormbird uses a viscous core model for all vortex lines. The induced velocity from a vortex line is multiplied by the factor:

\\[
    f\_{core} = \frac{d^2}{\sqrt{d^4 + r\_c^4}}
\\]

where \\( d \\) is the shortest distance from the point to the vortex line and \\( r\_c \\) is the viscous core length. The factor is close to 1 when the distance is much larger than the core length, and goes to zero when the distance goes to zero. The expression is taken from [Reid (2020)](https://digitalcommons.usu.edu/cgi/viewcontent.cgi?article=8982&context=etd).

The core length is given by the `ViscousCoreLength` enum:

```rust
pub enum ViscousCoreLength {
    Relative(f64),
    Absolute(f64),
    NoViscousCore,
}
```

- `Relative`: the core length is the given factor times the length of the bound vortex, i.e., the span length of the line element. For the quasi-steady wake, the average bound vortex length over all line elements is used. For the dynamic wake, the length of the line element the panel belongs to is used.
- `Absolute`: the core length is given directly, in meters.
- `NoViscousCore`: no viscous core is used. **Tip: turning it off may significantly speed up a simulation**, but may also cause instabilities if multiple sails are present.

The default value is `Relative(0.1)`, which means that the viscous core length is 10% of the bound vortex length.

## Quasi-steady wake

The quasi-steady wake is constructed on the fly for every time step with the following settings:

```rust
pub struct QuasiSteadyWakeSettings {
    pub wake_length_factor: f64,          // Default: 100.0
    pub symmetry_condition: SymmetryCondition,
    pub viscous_core_length: ViscousCoreLength,
}
```

Each line element gets one horseshoe vortex, which consists of five vortex lines with the same strength:

1) The bound vortex, along the line element itself.
2) Two short *elbow vortices*, one at each end of the bound vortex, going in the direction of the wake but normal to the bound vortex. Their length is 0.15 times the local chord length.
3) Two trailing vortices, going from the end of the elbow vortices in the direction of the wake.

The direction of the trailing vortices is the velocity felt by the wing at each end of the line element, i.e., the freestream velocity plus the velocity due to the motion of the wing. The induced velocities are not included, so the wake is straight. The length of the trailing vortices is given by the `wake_length_factor`, as a factor times the mean chord length of all line elements, i.e., their total area divided by their total length. The default value is 100.0, which approximates a wake that extends infinitely far downstream.

The `symmetry_condition` and `viscous_core_length` are explained [above](#settings-shared-by-both-wake-models).

## Dynamic wake

### Structure of the wake
The dynamic wake consists of a structured grid of points behind each wing. For each point at the ends of the line elements (the *span points*), there is a row of wake points going downstream. The first point in each row is always at the span point on the wing itself, and the number of panels in each row is given by `nr_panels_per_line_element`. Each panel is a quadrilateral vortex ring, i.e., four vortex lines with the same strength, which is equivalent to a doublet panel with constant strength. The first panel behind each line element has the circulation strength of that line element.

### What happens in a time step
For each time step, the following happens with the wake:

1) The first points in the wake are moved to the current position of the wings, which may have moved since the last time step.
2) The rest of the wake points are moved downstream. Each point is moved to the previous position of the point in front of it, integrated with the velocity at that point over the time step: \\( \mathbf{p}\_{i}^{n+1} = \mathbf{p}\_{i-1}^{n} + \Delta t \\\, \mathbf{u}\_{i-1}^{n} \\). The velocity is the freestream velocity at the wake points, given as [input](./velocity_input.md#the-freestream-velocity) to the simulation, minus the [reference frame velocity](./velocity_input.md#the-reference-frame-velocity), as the wake is in the world frame. The induced velocities are optionally added. The two parts come from different times: the freestream part is the input of the new time step, sampled at the positions of the wake points before they are moved, and with the reference frame velocity of the new time step, while the induced part is computed at the end of the previous time step, after the solver is done. The induced velocities are first included after the first four time steps, as the wake is still short and close to its initial shape before that.
3) The first free points behind the wings are placed at a fixed distance from the wings, in a direction given by the `first_wake_points_direction`. The last points in the wake are placed at a fixed distance from the second to last points, in the same direction as the previous panel. See the explanation of the parameters below.
4) The strength of the panels is shifted one panel downstream, so that the strengths follow the wake points.
5) The solver finds the new circulation strength on the wings, using the frozen wake.
6) The new circulation strength is applied to the first panels, and the velocity at the wake points is computed, to be used when moving the points in the next time step.

Since the points move one row per time step, and the first and last panels have fixed lengths, the length of the wake is approximately \\( (N - 2) \\\, U \\\, \Delta t \\) plus the lengths of the first and last panels, where \\( N \\) is the number of panels per line element, \\( U \\) is the velocity and \\( \Delta t \\) is the time step. The time step and the number of panels must therefore be chosen together, so that the wake becomes long enough.

At the first time step, the wake is initialized as a straight wake, with the average felt velocity at the control points, i.e., the freestream velocity minus the velocity of the wing from the motion, and the time step, so that it has the full length from the start. A simulation can therefore start with a wing that is already moving, whether the motion is given by the pose or by the reference frame velocity. However, the strength of the panels starts at zero, and the strength from the wings is shifted downstream one panel per time step. It therefore takes about as many time steps as there are panels before the strength is established along the whole wake, unless the `steady_state_strength_update` is used.

### Available parameters
The settings for building a dynamic wake are shown below, with default values in the comments:

```rust
pub struct DynamicWakeBuilder {
    pub nr_panels_per_line_element: usize,                    // Default: 100
    pub viscous_core_length: ViscousCoreLength,               // Default: Relative(0.1)
    pub viscous_core_length_evolution: ViscousCoreLengthEvolution, // Default: Constant
    pub first_panel_relative_length: f64,                     // Default: 0.75
    pub last_panel_relative_length: f64,                      // Default: 1.0
    pub first_wake_points_direction: FirstWakePointsDirection, // Default: Freestream
    pub symmetry_condition: SymmetryCondition,                // Default: NoSymmetry
    pub ratio_of_wake_affected_by_induced_velocities: f64,    // Default: 0.0
    pub far_field_ratio: f64,                                 // Default: 5.0
    pub shape_damping_factor: f64,                            // Default: 0.0
    pub steady_state_strength_update: bool,                   // Default: false
    pub initial_relative_wake_length: f64,                    // Default: 50.0
}
```

Several of the lengths are given relative to a *representative chord length*, which is the mean chord length of all line elements in the line force model, i.e., their total area divided by their total length.

#### Resolution and geometry
- `nr_panels_per_line_element`: The number of panels in the streamwise direction behind each line element. Must be at least 2. Together with the time step and the velocity, this determines the length of the wake, as explained above. The computational cost increases with the number of panels.
- `first_panel_relative_length`: The length of the first panel behind the wings, relative to the representative chord length. The first panel is treated separately from the rest of the wake, as its strength is unknown when solving for the circulation, and it is placed at a fixed distance from the wing, rather than being integrated in time.
- `last_panel_relative_length`: The length of the last panel in the wake, relative to the representative chord length. The last panel continues in the same direction as the previous panel.
- `first_wake_points_direction`: The direction of the first panels behind the wings. For the options based on velocity, the velocity component along the line elements is removed.
    - `Chord`: the panels follow the direction of the chord.
    - `Freestream`: the panels follow the velocity felt by the wings, i.e., the freestream velocity plus the motion of the wings, without induced velocities. This is the default.
    - `ActualVelocity`: the panels follow the velocity felt by the wings, averaged between the wing and the first free wake points, including the induced velocities. The velocity at these points is the same as the one used to move the wake points, described above: the freestream part is the input of the new time step, sampled at the points before they are moved, and the induced part is from the end of the previous time step. The velocity of the wings from the motion of the new time step is subtracted, to get the felt velocity. The induced velocities at these points are always computed with this option, but they are only used for the direction of the first panels, and only move the rest of the wake as given by the `ratio_of_wake_affected_by_induced_velocities`. The freestream direction at the control points is used in the first three time steps, and the induced velocities are included from the fifth time step, as for the rest of the wake.
- `initial_relative_wake_length`: The length of the wake when the wake is built, relative to the representative chord length. This is only the shape of the wake before the first time step, as the wake is initialized again with the actual freestream velocity and time step at the first time step, as explained above.

#### Shape of the wake
- `ratio_of_wake_affected_by_induced_velocities`: The fraction of the wake, counted from the wings, where the induced velocities are included in the velocity used to move the wake points. The rest of the wake points only move with the freestream velocity. A value of 0.0 gives a wake that only follows the freestream, while 1.0 gives a fully deformable wake where all points are affected by the induced velocities. Calculating the induced velocities at the wake points is often the most expensive part of a dynamic simulation, as there are many wake points. The default is therefore 0.0. Including the induced velocities is mostly important when the lift coefficient is very high, such as for rotor sails, or when the wake from one sail passes close to another sail. The induced velocities on the wake points are first computed at the end of the fourth time step, so they move the wake points from the fifth time step. They are only computed at the points where they are used: the fraction is counted over the rows of points that are moved with the stored velocity, and with the `ActualVelocity` option for the `first_wake_points_direction`, the induced velocities are always computed at the wings and the first free row of points, which that option uses for the direction of the first panels. With a ratio of 0.0, they do not move any other wake points.
- `shape_damping_factor`: Damping of the movement of the wake points from the induced velocities. The induced velocity that is stored at each wake point, and used to move it in the next time step, is a weighted average of the stored value from the previous time step and the new induced velocity: \\( \mathbf{u}\_{i} = d \\\, \mathbf{u}\_{i, old} + (1 - d) \\\, \mathbf{u}\_{i, new} \\), where \\( d \\) is the damping factor. The old value is the one at the same point index, i.e., at the same distance behind the wing. The freestream velocity and the motion of the wing are not damped. The value must be between 0.0 and 1.0. A value of 0.0 means no damping, while a value of 1.0 means that the induced velocities never move the wake points. Damping can be used to stabilize a deformable wake, as it limits how quickly the wake shape reacts to changes in the induced velocities. It does not change a converged wake shape.

#### Viscous core
- `viscous_core_length`: The viscous core length for the panels, as explained [above](#viscous-core-length).
- `viscous_core_length_evolution`: How the viscous core length changes along the wake. This is used to model that real vortices have a viscous core that grows when moving away from the wing. This can be very important when a sail stands directly in the wake of another sail. The options are:

```rust
pub enum ViscousCoreLengthEvolution {
    Constant,
    SinIncrease(SinIncreasedViscousCoreLength),
}

pub struct SinIncreasedViscousCoreLength {
    pub last_panel_value: ViscousCoreLength,  // Default: Relative(0.1)
    pub evolution_length_factor: f64,       // Default: 1.0
}
```

With `Constant`, which is the default, all panels use the `viscous_core_length`. With `SinIncrease`, the core length increases from the `viscous_core_length` at the first panel to the `last_panel_value` further downstream, following a quarter of a sine period:

\\[
    r\_c(i) = r\_{c, first} (1 - s\_i) + r\_{c, last} \\\, s\_i, \quad s\_i = \sin \left( \frac{\pi}{2} \min \left( \frac{i}{f (N - 1)}, 1 \right) \right)
\\]

where \\( i \\) is the streamwise index of the panel, \\( N \\) is the number of panels per line element and \\( f \\) is the `evolution_length_factor`. The evolution length factor therefore sets how far into the wake the last value is reached, as a fraction of the wake length. With the default value of 1.0, the last value is only reached at the end of the wake, while a value of 0.3 means that it is reached after 30% of the wake, and kept constant after that. A lower value therefore gives a faster growth of the viscous core. Note that the core length is set per panel index, so the physical distance where the last value is reached depends on the time step and the velocity, in the same way as the wake length. See the rotor sail [example](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/pystormbird/examples) with two rotors for a demonstration of the effect of this parameter.

#### Computational settings
- `symmetry_condition`: Symmetry plane, as explained [above](#symmetry-condition).
- `far_field_ratio`: Determines when the induced velocity from a panel is calculated with a simplified far field model. If the distance from the center of the panel to the point is larger than the ratio times the largest side length of the panel, or the viscous core length if that is larger, the panel is treated as a point doublet, which is faster to compute than the four vortex lines. The far field model does not include the viscous core, which is why the far field also starts outside the core. The default value is 5.0.
- `steady_state_strength_update`: If true, all panels in a streamwise row get the same strength as the first panel, rather than having the strength shifted downstream one panel per time step. The whole row is then treated as unknown by the solver, in the same way as a horseshoe vortex in the quasi-steady wake. This gives a steady state solution for the current wake shape, without having to wait for the strength to be convected down the wake. It is useful for steady cases where the dynamic wake is used for its other features, such as a deformed wake shape or a viscous core that grows along the wake, but should not be used for cases where the dynamic variations in the wake strength are of interest.

The option to neglect the self-induced velocities was earlier part of the dynamic wake settings. It is now part of the [solver settings](solver.md#induced-velocities-and-velocity-corrections), so that it works for both quasi-steady and dynamic wakes.

## Wake export and induced velocities

After a time step, the wake can be used for post-processing, both for the quasi-steady and the dynamic wake. The wake always represents the state at the last completed time step. A quasi-steady wake is empty before the first time step.

### Induced velocities at arbitrary points
The `induced_velocities` function on the simulation calculates the velocity induced by the wake at any set of points, for instance to visualize the flow field around the sails, or to estimate the effect of the sails on other objects:

```python
points = [[50.0, 0.0, 10.0], [100.0, 0.0, 10.0]]

induced_velocities = simulation.induced_velocities(points)
```

The induced velocities are computed with the same vortex elements and viscous core as in the simulation, including the symmetry condition. Note that the freestream velocity is not included.

### Export of the wake geometry
The `wake_as_vtk` function on the simulation returns the wake as a legacy VTK PolyData object, as raw bytes. The data contains the geometry of the wake, together with the `strength` and the `viscous_core_length` of each vortex element as cell data:

- For a **dynamic wake**, each panel is exported as a quadrilateral.
- For a **quasi-steady wake**, each horseshoe vortex is exported as a polygon with six corners, going along the trailing vortices and the bound vortex, and closed with a line between the far ends of the two trailing vortices. That is, the polygon represents the surface spanned by the horseshoe vortex.

The `binary` argument selects between the binary and ASCII variants of the VTK format. The bytes can be read directly into a mesh, for instance with [pyvista](https://pyvista.org/), or written to files that can be opened in, for instance, [ParaView](https://www.paraview.org/). There is no automatic export of the wake during a simulation, so writing files for each time step must be done in the script that runs the simulation:

```python
from pathlib import Path

output_folder = Path("wake_files")
output_folder.mkdir(exist_ok=True)

for time_step_index in range(nr_time_steps):
    result = simulation.do_step(
        time = time_step_index * time_step,
        time_step = time_step,
        freestream_velocity = freestream_velocity
    )

    with open(output_folder / f"wake_{time_step_index}.vtk", "wb") as wake_file:
        wake_file.write(simulation.wake_as_vtk(binary=True))
```

For more details on the implementation, see the [code documentation](https://docs.rs/stormbird/latest/stormbird/).
