# Wind environment

The Stormbird library contains a data structure for representing the wind environment in different situations. The main point of this structure is to be able to provide spatially varying inflow conditions at all relevant points in a simulation. This fits most naturally with the lifting line simulations, but the wind model is kept separate so that it can, potentially, also be used with other simplified models of wind propulsion devices if needed.

The basic structure for the wind environment is given below:

```rust
pub struct WindEnvironment {
    pub up_direction: SpatialVector,
    pub wind_rotation_axis: SpatialVector,
    pub zero_direction_vector: SpatialVector,
    pub water_plane_height: f64,
}
```

All the vectors are given in the [world frame](../lifting_line/coordinate_systems_and_motion.md#the-two-coordinate-systems), as the wind is defined relative to the ground and not relative to a body that moves. The fields in the structure are described below:

- `up_direction`: A vector defining the "up" direction in the simulation. This is used to determine the height above the water surface.
- `wind_rotation_axis`: A vector defining the axis where the wind direction is rotated around when changing wind direction. The default is the negative z-axis, i.e., opposite of the default up direction, so that the wind direction is measured clockwise seen from above.
- `zero_direction_vector`: A vector defining the reference direction for the wind. The wind will point along this vector when the wind direction angle is zero.
- `water_plane_height`: A scalar defining the height of the water plane in the simulation, along the `up_direction`. The height of a point above the water plane is the position of the point along the `up_direction`, minus the `water_plane_height`, and points below the water plane get a height of zero. This height is used both for the variation of the wind speed with height, and for the reference height of the apparent wind direction.

The default values are `(0, 0, 1)` for the `up_direction`, `(0, 0, -1)` for the `wind_rotation_axis`, `(1, 0, 0)` for the `zero_direction_vector`, and zero for the `water_plane_height`. That is, a wind direction of zero is a wind that comes from the negative x-direction, i.e., a head wind for a ship that sails in the negative x-direction.

As the wind environment is in the world frame, the heights are measured in world axes. For a body that heaves, rolls or pitches, the height of each point is therefore its actual height above the water plane, at the current pose. The apparent wind direction computed by the wind environment, with `apparent_wind_direction_from_condition_and_linear_velocity`, is also relative to the world axes, using the steady true wind at a given height above the water plane, 10 m by default. In this function, and in the functions for the apparent wind vector, the apparent wind is the true wind *plus* the `linear_velocity`. The `linear_velocity` is therefore *minus* the velocity of the ship, e.g., `(5, 0, 0)` for a ship with the velocity `(-5, 0, 0)`, which is the opposite of the linear velocity of the body in the [motion](../lifting_line/coordinate_systems_and_motion.md) of a simulation. The `linear_velocity_from_ship_velocity` function in the `stormbird_setup` Python package gives the value for a ship velocity.

In versions before 0.15.0, the wind environment also contained the inflow corrections. These are now a separate structure, explained in the [inflow corrections](./inflow_corrections.md) chapter.

## Height variation models
The wind environment only contains the settings that are assumed to be constant for a given model. The variables that describe the true wind at a given instance, including how the wind speed varies with height above the water surface, are instead given as input through a separate `WindCondition` structure:

```rust
pub struct WindCondition {
    pub direction_coming_from: f64,
    pub velocity_variation: VelocityVariation,
    pub parallel_gust: Option<DiscretizedSpectrum>,
    pub perpendicular_gust: Option<DiscretizedSpectrum>,
    pub vertical_gust: Option<DiscretizedSpectrum>
}
```

The height variation models can be set with the following Enum:

```rust
pub enum VelocityVariation {
    Constant(f64),
    PowerModel(PowerModel),
    LogarithmicModel(LogarithmicModel),
}
```

That is, one can choose between a constant wind speed at all heights, a power law model, and a logarithmic model for the wind speed variation with height. The input structures for the two height-dependent models are shown below:

```rust
pub struct PowerModel {
    pub reference_velocity: f64,
    pub reference_height: f64,
    pub power_factor: f64,
}

pub struct LogarithmicModel {
    pub friction_velocity: f64,
    pub surface_roughness: f64,
    pub obukhov_length: Option<f64>,
    pub von_karman_constant: f64,
    pub stable_coefficient: f64,
    pub unstable_coefficient: f64
}
```

For the power model, the `reference_height` is set to 10 m by default and the `power_factor` to 1/9. For the logarithmic model, the `friction_velocity` and `surface_roughness` must be specified. The `obukhov_length` is optional, and can be used to correct the profile for non-neutral (stable or unstable) atmospheric conditions. It can not be zero; leave it out for a neutral atmosphere. Below the surface roughness height, where the logarithmic profile is negative, the velocity is set to zero. The remaining fields have default values that should be useful in most cases.

## Gusts
The height variation models give the steady part of the wind. The three optional gust fields in the `WindCondition` add an unsteady part, which varies in time:

- `parallel_gust`: a velocity component parallel to the steady true wind, which is added to the steady wind speed.
- `perpendicular_gust`: a velocity component perpendicular to the true wind, in the horizontal plane, i.e., along the cross product of the `up_direction` and the direction of the true wind.
- `vertical_gust`: a velocity component along the `up_direction`.

Each gust is given as a `DiscretizedSpectrum`, i.e., a sum of harmonic signals:

```rust
pub struct DiscretizedSpectrum {
    pub frequencies: Vec<f64>,
    pub amplitudes: Vec<f64>,
    pub phases: Vec<f64>,
}
```

The gust velocity at the time \\( t \\) is:

\\[
    u\_{gust}(t) = \sum\_i A\_i \sin(2 \pi f\_i t + \phi\_i)
\\]

where the frequencies, \\( f\_i \\), are in Hz, the amplitudes, \\( A\_i \\), are in m/s, and the phases, \\( \phi\_i \\), are in radians. The gust is the same at all points, i.e., it only varies in time, and not in space. The gusts are only used where the unsteady wind is computed, e.g., in the [dynamic complete sail model](../lifting_line/complete_sail_model.md#time-domain-simulations), where the true wind is computed at the time of each time step with `unsteady_true_wind_velocity_vector_at_location`. In the steady mode, only the steady wind is used.

The discrete values must be set from the outside. The Python setup library has classes for some common gust spectra in `stormbird_setup.wind.gust_spectrums`: `Kaimal`, `Davenport`, `Froya` and `OchiShin`. They can be turned into a `DiscretizedSpectrum` with the `discretize` method, which gives amplitudes from the spectrum, at evenly spaced frequencies, with random phases:

<div class="code-tabs">

```python
import numpy as np

from stormbird_setup.wind import WindCondition, PowerModel
from stormbird_setup.wind.gust_spectrums import Froya

gust_spectrum = Froya(height = 10.0, reference_velocity = 10.0)

wind_condition = WindCondition(
    direction_coming_from = np.radians(45.0),
    velocity_variation = PowerModel(reference_velocity = 10.0),
    parallel_gust = gust_spectrum.discretize(
        min_freq = 0.01,
        max_freq = 0.5,
        nr_freqs = 100
    )
)
```

```rust,noplayground
use stormbird::wind::wind_condition::WindCondition;
use stormbird::wind::wind_condition::discretized_spectrum::DiscretizedSpectrum;

let mut wind_condition = WindCondition::new_constant(
    45.0_f64.to_radians(),
    10.0
);

// The discrete values, e.g., computed from a gust spectrum elsewhere
wind_condition.parallel_gust = Some(DiscretizedSpectrum {
    frequencies: vec![0.05, 0.1, 0.2],
    amplitudes: vec![0.8, 0.5, 0.2],
    phases: vec![0.0, 1.3, 2.1],
});
```

</div>

In pystormbird, a gust can also be added to an existing wind condition with the `set_parallel_gust_from_json_string`, `set_perpendicular_gust_from_json_string` and `set_vertical_gust_from_json_string` methods, which take the JSON representation of a `DiscretizedSpectrum`. In the [C interface](../different_versions/c_interface.md), the `wind_condition_set_*_gust` functions take the frequencies, amplitudes and phases as arrays.
