# Inflow corrections

The inflow corrections are empirical corrections of the velocity field around a set of sails. They are mainly meant for the disturbances from the ship itself, e.g., from the deck and the superstructure, which change both the magnitude and the direction of the wind that reaches the sails. The corrections can't be computed by Stormbird. They must come from an external source, typically CFD simulations of the ship, see [tuning the inflow corrections](#tuning-the-inflow-corrections) below.

The corrections are a standalone structure, `InflowCorrections`, in the `inflow_corrections` module. They don't depend on the wind environment, the line force model or the simulation, and can be used to correct any velocity field. In the [complete sail model](../lifting_line/complete_sail_model.md), they are given as the optional `inflow_corrections` field in the builder. There, they are applied to the true wind at all the freestream points before the velocity is given to the lifting line simulation, so the simulation itself knows nothing about them.

## The correction factors
For each sail, the corrections consist of two parts:

- A **magnitude factor**, \\( m \\), that scales the local velocity.
- An **angle correction**, \\( \alpha \\), in radians, that rotates the local velocity around the up direction of the corrections.

Both are tabulated as functions of the height along the sail and the apparent wind direction. The input is given as an `InflowCorrectionsBuilder`, with default values in the comments:

```rust
pub struct InflowCorrectionsBuilder {
    pub apparent_wind_directions: Vec<f64>,
    pub corrections: Vec<InflowCorrectionsSingleDirection>,
    pub width: f64,
    pub reference_direction: SpatialVector,     // Default: (1, 0, 0)
    pub rotation_axis: SpatialVector,           // Default: (0, 0, -1)
    pub apparent_wind_reference_height: f64,    // Default: 10.0
}

pub struct InflowCorrectionsSingleDirection {
    pub height_values: Vec<f64>,
    pub magnitude_corrections: Vec<f64>,
    pub angle_corrections: Vec<f64>,
    pub wing_indices: Vec<Range<usize>>,
}
```

The fields are used as follows:

- **One table for each apparent wind direction.** There is one `InflowCorrectionsSingleDirection` for each value in `apparent_wind_directions`, which must be in increasing order. The corrections are interpolated linearly between the directions. Outside the range of the given directions, the closest corrections are used. There is no wrap-around at ±180 degrees, so the corrections must cover the full range of directions that are relevant.
- **Each sail has its own corrections.** The `wing_indices` give the range of values in the vectors that belong to each sail, and there must be one range for each sail. The corrections for a sail are interpolated linearly between the `height_values`, which are measured along the up direction of the corrections, from the origin of the body frame. A single value for a sail gives a correction that is constant along the span.
- **The width.** The `width` is the distance from the span lines of a sail where its corrections become zero, in meters. See [the correction away from the sails](#the-correction-away-from-the-sails) below.
- **The directions.** The apparent wind direction is measured from the `reference_direction` around the `rotation_axis`, and the up direction of the corrections is the opposite of the `rotation_axis`. The defaults give an apparent wind direction of zero for a head wind on a ship that sails in the negative x-direction, measured clockwise seen from above, with the z-axis as the up direction. These are the same defaults as for the [wind environment](./wind_environment.md), but the corrections are given in the body frame, as explained below. The directions are not copied from the wind environment, so a setup where the wind environment has a non-default `zero_direction_vector` or `wind_rotation_axis` must also set the `reference_direction` and `rotation_axis` of the corrections, if the two should match.

## Frame and motion
The corrections describe the disturbance from the ship, so they are defined in a frame that follows the ship. In the complete sail model, this is always the [body frame](../lifting_line/coordinate_systems_and_motion.md#the-two-coordinate-systems), i.e., the corrections follow the pose of the line force model. The heights, the axis of the angle corrections and the apparent wind direction are all measured in this frame. A ship that rolls in waves therefore keeps the same corrections relative to the deck, and a ship with a different heading has the same corrections for the same apparent wind direction relative to the ship.

The disturbance is caused by the flow relative to the ship. The corrections therefore act on the air velocity relative to the **linear** motion of the ship, i.e., the air velocity minus the linear velocity of the origin of the body frame, relative to the ground. It doesn't matter how the linear velocity is given: as the [reference frame velocity](../lifting_line/velocity_input.md#the-reference-frame-velocity) from the ship speed, as a translation of the pose that changes over time, or as a velocity in the motion input. The velocity from the **rotation** of the ship and of the wings is not corrected.

With the rotation \\( \mathbf{R} \\) and the translation \\( \mathbf{t} \\) of the pose, and the linear velocity \\( \mathbf{V} \\) of the ship in world axes, the corrected velocity at a point \\( \mathbf{x}\_W \\) in the world frame is:

\\[
    \mathbf{u}\_{corrected}(\mathbf{x}\_W) = \mathbf{V} + \mathbf{R} \\, \mathbf{C}(\mathbf{x}) \\, \mathbf{R}^T \left( \mathbf{u}\_{air}(\mathbf{x}\_W) - \mathbf{V} \right)
\\]

where \\( \mathbf{x} = \mathbf{R}^T (\mathbf{x}\_W - \mathbf{t}) \\) is the point in the body frame, and \\( \mathbf{C}(\mathbf{x}) \\) is the correction at the point, i.e., a scaling with the magnitude factor and a rotation with the angle correction around the up direction.

Because the split is made at the origin of the body frame, part of the velocity from a rotation counts as linear velocity at the sails if the origin is far from them. This is usually small in practice, as the sails are set up with the origin of the ship.

## The apparent wind direction of each sail
Each sail has its own apparent wind direction, which is used to look up its corrections. It is computed from the *uncorrected* air velocity at the control points of the sail, relative to the linear motion of the ship, and in the body frame. The velocity is interpolated linearly in height to the `apparent_wind_reference_height`. If the reference height is outside the control points, the closest control point is used. The direction is measured around the `rotation_axis`, i.e., in the plane normal to it, so the velocity along the axis, e.g., from heel, pitch, heave or vertical gusts, does not change it.

Note that this direction is relative to the ship, while the apparent wind direction computed by the [wind environment](./wind_environment.md) is relative to the world axes. The two are the same for a ship that is not rotated, when the directions in the corrections and in the wind environment are the same, as they are by default.

## The correction away from the sails
The tabulated values are given at the sails, but the corrections can be evaluated at any point in space. This is needed for the [dynamic wake](../lifting_line/wake.md#dynamic-wake), where the freestream velocity is also used at the wake points. Away from the sails, the corrections go smoothly to no correction, so that the wake doesn't see a jump between the corrected control points and the wake points.

For each sail \\( k \\), the tabulated values, \\( m\_k \\) and \\( \alpha\_k \\), are weighted with a weight, \\( w\_k \\), that depends on the distance, \\( d\_k \\), from the point to the span lines of the sail:

\\[
\begin{aligned}
    m(\mathbf{x}) &= 1 + \sum\_k w\_k(\mathbf{x}) \left( m\_k(h(\mathbf{x}), \theta\_k) - 1 \right) \\\\
    \alpha(\mathbf{x}) &= \sum\_k w\_k(\mathbf{x}) \\, \alpha\_k(h(\mathbf{x}), \theta\_k)
\end{aligned}
\\]

where \\( h(\mathbf{x}) \\) is the height of the point and \\( \theta\_k \\) is the apparent wind direction of sail \\( k \\). The magnitude factor and the angle are blended, not the corrected velocity vectors, so that the correction is always a scaling and a rotation. The span lines are the reference span lines, i.e., before the local wing angles are applied, so the field doesn't change when the sails are rotated.

The weight is the Wendland C² function:

\\[
    w(r) = (1 - r)^4 (4 r + 1), \quad r = d / \text{width} < 1
\\]

and zero for \\( r \geq 1 \\). The weight is one at the span lines, and goes smoothly to exactly zero at the distance `width` from them. The corrections are therefore exactly the tabulated values at the control points of a sail, as long as the other sails are at least the width away.

The width has no default value in Rust, as a good value depends on the size of the sails. The `stormbird_setup` library sets it to two mean chord lengths when it isn't given, but not more than the smallest distance between the sails. It also gives an error if the width is larger than the smallest distance between the sails, as the corrections of a sail would then change the velocity at the control points of the sails close to it. The same functions are available directly as `default_width` and `check_width` in `stormbird_setup.inflow_corrections`.

## Setting up the corrections
In Python, the corrections are set up with the classes in `stormbird_setup.inflow_corrections`, and added to the complete sail model builder. The example below gives two sails a constant correction along the span, for two apparent wind directions:

<div class="code-tabs">

```python
import numpy as np

from stormbird_setup.range import Range
from stormbird_setup.spatial_vector import SpatialVector
from stormbird_setup.default_sails import DefaultSail
from stormbird_setup.lifting_line import CompleteSailModelBuilder
from stormbird_setup.inflow_corrections import (
    InflowCorrections, InflowCorrectionsSingleDirection
)

# One value for each sail, so the corrections are constant along the span
wing_indices = [Range(start = 0, end = 1), Range(start = 1, end = 2)]

corrections_for_direction = [
    InflowCorrectionsSingleDirection(
        height_values = [10.0, 10.0],
        magnitude_corrections = [magnitude, magnitude],
        angle_corrections = [angle, angle],
        wing_indices = wing_indices
    )
    for magnitude, angle in [(0.9, np.radians(2.0)), (1.05, 0.0)]
]

inflow_corrections = InflowCorrections(
    apparent_wind_directions = [np.radians(30.0), np.radians(90.0)],
    corrections = corrections_for_direction,
    # The width is set from the sails by the builder when it is not given
)

# Added to the complete sail model, e.g., with the default sails
builder = CompleteSailModelBuilder.new_from_default_sail(
    sail = DefaultSail.RotorSailDeybach2024,
    positions = [
        SpatialVector(x = -40.0, z = 10.0),
        SpatialVector(x = 40.0, z = 10.0)
    ],
    chord_length = 5.0,
    height = 35.0,
    inflow_corrections = inflow_corrections
)
```

```rust,noplayground
use stormbird::inflow_corrections::builder::InflowCorrectionsBuilder;
use stormbird::inflow_corrections::tables::InflowCorrectionsSingleDirection;

// One value for each sail, so the corrections are constant along the span
let wing_indices = vec![0..1, 1..2];

let corrections = [(0.9, 2.0_f64.to_radians()), (1.05, 0.0)]
    .iter()
    .map(|&(magnitude, angle)| InflowCorrectionsSingleDirection {
        height_values: vec![10.0, 10.0],
        magnitude_corrections: vec![magnitude, magnitude],
        angle_corrections: vec![angle, angle],
        wing_indices: wing_indices.clone(),
    })
    .collect();

let inflow_corrections = InflowCorrectionsBuilder {
    apparent_wind_directions: vec![
        30.0_f64.to_radians(),
        90.0_f64.to_radians(),
    ],
    corrections,
    width: 4.0, // Required in Rust
    reference_direction:
        InflowCorrectionsBuilder::default_reference_direction(),
    rotation_axis: InflowCorrectionsBuilder::default_rotation_axis(),
    apparent_wind_reference_height:
        InflowCorrectionsBuilder::default_apparent_wind_reference_height(),
};

// Added to the complete sail model builder:
// complete_sail_model_builder.inflow_corrections = Some(inflow_corrections);
```

</div>

In JSON, the corrections are the `inflow_corrections` field of the `CompleteSailModelBuilder`. In versions before 0.15.0, they were part of the wind environment. That location now gives an error for an unknown field.

## Use without the complete sail model
The corrections can also be used directly, e.g., together with a lifting line simulation in a custom script, or to look at the corrected velocity field. The structure keeps its own pose and linear velocity, which are not synchronized with anything automatically. In pystormbird, the class is `pystormbird.inflow_corrections.InflowCorrections`, which is created from the JSON input and the span lines of the sails. For each evaluation of the velocity field, e.g., each time step:

1. Set the pose and the linear velocity of the ship, for the time of the velocity field, and update the apparent wind direction of each sail from the uncorrected air velocity at the control points. In Python, this is done in one call with `update_from_motion(motion, ctrl_points_air_velocity)`, where the motion can be the result of `SimulationDynamic.motion_preview(time_step, reference_frame_velocity)`, with the same reference frame velocity as the following `do_step`. The separate steps are `set_pose`, `set_linear_velocity` and `update_apparent_wind_directions`.
2. Correct the air velocity at all the points of the field with `correct_velocity(points, air_velocity)`, e.g., all the freestream velocity points of a simulation, and give the result to the simulation.

The correction at a single point, as the magnitude factor and the angle, is given by `correction_at`, which can be used to plot the correction field.

## Tuning the inflow corrections
The correction factors must come from an external source, typically CFD simulations of the ship. There are two general approaches to find them.

### Approach 1: velocity measurements without sails
The first approach is to simulate the ship without any sails, and to measure the velocity at the positions where the sails will be placed. The magnitude correction is then the ratio between the measured velocity and the undisturbed apparent wind at the same location, and the angle correction is the angle between the two. This gives corrections that vary along the span, which is the main advantage of the approach. However, it does not capture any interaction between the sails and the flow around the ship, and the corrections are only as good as the assumption that the velocity without sails is the relevant inflow to the sails.

One way to do the measurements is to use an actuator line model in the CFD simulation, where the sails use the `EffectiveWindSensor` section model. The sails then give no forces, but the velocity is still sampled at the control points. The `InflowCorrectionsSingleDirection.from_simulation_result` function in `stormbird_setup` computes the corrections from the result of such a simulation:

```python
import json

from stormbird_setup.spatial_vector import SpatialVector
from stormbird_setup.wind import WindEnvironment, WindCondition, PowerModel
from stormbird_setup.inflow_corrections import InflowCorrectionsSingleDirection

wind_environment = WindEnvironment()

# Must match the inflow conditions in the CFD simulation, including any
# variation with height
wind_condition = WindCondition(
    direction_coming_from = direction,
    velocity_variation = PowerModel(reference_velocity = 10.0)
)

file_path = "postProcessing/stormbird_full_results/full_results_1000.json"

with open(file_path) as file:
    stormbird_result = json.load(file)

corrections = InflowCorrectionsSingleDirection.from_simulation_result(
    stormbird_result,
    wind_environment,
    wind_condition,
    ship_velocity = 5.0
)

# The apparent wind direction that the corrections belong to. The same as the
# direction relative to the ship, as the ship is not rotated in the simulation
linear_velocity = wind_environment.linear_velocity_from_ship_velocity(
    5.0,
    thrust_direction = SpatialVector(x = -1.0)
)

apparent_wind_direction = (
    wind_environment.apparent_wind_direction_from_condition_and_linear_velocity(
        wind_condition,
        linear_velocity
    )
)
```

The undisturbed apparent wind is computed from the wind environment, the wind condition, and the ship velocity, which is along the horizontal part of the thrust direction, as in the complete sail model. The default thrust direction is the negative x-direction. Only the part of the measured velocity that is normal to the up direction of the corrections is used. The sails do not need to be aligned with the flow. The corrections are in the body frame, so the result must be from a simulation where the sails are not rotated. The result can be in the body or the world frame, as given by its `frame` field, e.g., the world frame for the result files from the actuator line. A translation of the sails is taken into account in both cases.

### Approach 2: force tuning
The second, and generally more accurate, approach is to tune the corrections so that the forces from a lifting line simulation match force measurements, for instance from CFD simulations with the sails present. The measurements can either come from simulations with the full geometry of the sails, or from simulations with actuator lines. This includes the interaction between the sails and the flow around the ship, but gives only one magnitude correction and one angle correction for each sail and condition, which are constant along the span.

The choice of measurement affects what the corrections represent:

- **Actuator line simulations** use the same section models as the lifting line simulation. Any difference in the forces can then be attributed to the inflow, so the corrections isolate the effect of the ship.
- **Simulations with the full geometry** also include any errors in the section models, which the corrections will then compensate for as well. That can be useful, but means that the corrections are tied to the section models used in the tuning.

In both cases, the measured forces must be the total force on each sail, in the same coordinate system as the lifting line simulation, and the sails must have the same settings as in the measurements, e.g., the same local wing angles and internal states.

The tuning based on forces can be done with the `InflowCorrectionsForceTuner` class in `stormbird_setup.inflow_corrections`. It runs lifting line simulations, and therefore requires pystormbird, which is an optional dependency that can be installed with `pip install stormbird_setup[force-tuning]`. The tuner takes a builder for a quasi-steady lifting line simulation and a wind environment. Each measurement is given as a `ForceTuningCase`:

```python
from stormbird_setup.wind import WindEnvironment, WindCondition, PowerModel
from stormbird_setup.inflow_corrections import (
    InflowCorrectionsForceTuner, ForceTuningCase
)

tuner = InflowCorrectionsForceTuner(
    simulation_builder = simulation_builder, # Must use quasi-steady settings
    wind_environment = WindEnvironment()
)

cases = [
    ForceTuningCase(
        wind_condition = WindCondition(
            direction_coming_from = direction,
            velocity_variation = PowerModel(reference_velocity = 10.0)
        ),
        ship_velocity = 5.0,
        local_wing_angles = local_wing_angles, # One value for each sail
        target_forces = measured_forces,       # One SpatialVector per sail
    )
    for direction, local_wing_angles, measured_forces in measurements
]

result = tuner.tune(cases)

inflow_corrections = result.inflow_corrections
```

For each case, the magnitude and angle corrections for all sails are found together, as the sails affect each other through the induced velocities. This is done with a least squares optimization of the difference between the simulated and the measured forces, relative to the mean magnitude of the measured forces in the case. The corrections are combined into inflow corrections that are sorted by the apparent wind direction, which is computed at the `reference_height` in the settings, 10 m by default, as in the complete sail model. The cases must therefore have different apparent wind directions. To tune corrections for different ship velocities, tune the cases for each velocity separately.

The `ForceTuningSettings` control the bounds of the corrections, optional weights for the error in each force component, the reference height, the directions and the width of the corrections, the thrust direction of the ship, and the step for the finite difference approximation in the optimization. The result for each case contains the tuned corrections, the simulated forces, the remaining error, and whether the optimization converged. This should be checked, as corrections that end at the bounds indicate that the forces can not be matched with a reasonable correction of the inflow alone.
