# Building a line model

As shown in the [intro section](./line_model_intro.md), a line model consists of many line elements. To simplify the construction of this line model, Stormbird uses a *line force model builder* that helps with at least two things:

1) **Reduce the amount of input data:** Rather than having to specify data directly for each line element, it is possible to only specify data at some chosen points along the span - such as the beginning and the end - and let the builder interpolate for every line segment between the specified points
2) **Automate the setup of multiple wings:** The line force model requires information about which line element belongs to which wing. This can be cumbersome to set up manually, and it is not really necessary to do so. The builder automatically keeps track of which line element belongs to which wing.

## Input data
The Rust definition of the builder structure looks like the following:

```rust
pub struct LineForceModelBuilder {
    pub wing_builders: Vec<WingBuilder>,
    pub nr_sections: usize,
    pub density: f64,
    pub circulation_correction: CirculationCorrectionBuilder,
    pub angle_of_attack_correction: AngleOfAttackCorrection,
    pub rotation_type: RotationType,
    pub local_wing_angles: Vec<f64>,
    pub internal_states: Vec<f64>,
    pub rotation: SpatialVector,
    pub translation: SpatialVector,
    pub force_calculation_settings: ForceCalculationSettings,
}
```

The only required input is the vector containing `WingBuilder` structures and the `nr_sections` [^nr_sections_note]. The nr sections should be tested for each project, and will affect both the accuracy and the computational speed. Typical values range between 10-50. The `density` is set to the [standard air density for 15 degrees Celsius](https://en.wikipedia.org/wiki/Density_of_air) by default (which = 1.225 kg / m^3).

The `circulation_correction` is an enum, where the default variant is `None`, and therefore not used by default. There will be more on the circulation corrections option [later](./circulation_strength.md). This is only used in special circumstances, for instance when a pure lifting line simulation might fail due to numerical issues.

The `angle_of_attack_correction` is an enum that is reserved for corrections of the angles of attack. At the moment, the only variant is `None`, which is the default, so the field can be left out of the input.

All the geometry in the builder, i.e., the section points, the chord vectors and the rotation axes of the wings, is given in the body frame. The `rotation` and `translation` specify the initial pose of the body, i.e., how the body frame is placed in the world frame, and the `local_wing_angles` specify the initial local wing angles. The `rotation_type` specifies the order of the rotations around the fixed axes, where the default is `XYZ`, i.e., first around x, then y, and then z. The other options are `XZY`, `YXZ`, `YZX`, `ZXY` and `ZYX`. All results are given in the body frame. See the [coordinate systems and motion chapter](../lifting_line/coordinate_systems_and_motion.md) for more on the two frames and the pose.

The `internal_states` specify the initial internal state of each wing, as a constant value along the span. The meaning of the internal state depends on the section model, e.g., the flap angle for a multi-element foil, the revolutions per second for a rotor sail, or the wing internal state of a foil with active air flow, such as the suction coefficient or the fan power for a suction sail. The field is optional, and all wings start with an internal state of zero if it is left out. If it is given, there must be one value for each wing. The values are kept until they are changed, e.g., by a [controller](../utils/control_system.md). See the [internal states chapter](./internal_states.md) for more.

The `force_calculation_settings` controls details in how the forces on each line element are calculated. See the [force calculations chapter](./force_calculations.md) for more.

[^nr_sections_note]: The number of sections set in the `LineForceModelBuilder` is used as default, except when another value is defined in the `WingBuilder` below.

### Wing builder
A wing builder contains data to build line segments for a single wing. When a vector (or list) of wing builders is provided, the `LineForceModelBuilder` will automatically keep track of which line segment belongs to each wing. The fields in a `WingBuilder` structure are shown as Rust code below:

```rust
pub struct WingBuilder {
    pub section_points: Vec<SpatialVector>,
    pub chord_vectors: Vec<SpatialVector>,
    pub section_model: SectionModel,
    pub line_segment_is_virtual: Option<Vec<bool>>,
    pub non_zero_circulation_at_ends: [bool; 2],
    pub nr_sections: Option<usize>,
    pub input_power_model: InputPowerModel,
    pub internal_compartment_boundaries: Option<Vec<f64>>,
    pub force_correction: ForceCorrection,
    pub added_mass: AddedMass,
    pub gyroscopic_moment: GyroscopicMoment,
    pub dynamic_stall: Option<DynamicStallModelBuilder>,
    pub rotation_axis: Option<WingRotationAxis>,
}
```

The input consists of a set of `section_points` which contain information about the span line position. The minimum number of section points is two, and the first has to start at one end of the wing, while the last must end up at the other. There can, however, also be more section points in between the ends.

For each section point, there also needs to be `chord_vectors`, which specify the local chord at the points. The `chord_vectors` give information about both chord length and orientation.

Each wing also needs a [sectional model](./../sectional_models/sectional_models_intro.md). The sectional model can differ between different wings given to the `LineForceModelBuilder`, which is useful for cases where different sail types are installed on the same ship (uncommon today, but might happen in the future).

The `line_segment_is_virtual` is an optional vector of boolean values, with one value for each segment between two consecutive section points. All line elements generated within a segment that is marked as `true` are treated as *virtual*. Virtual line elements are part of the simulation in the same way as other line elements, but they are not included in the integrated forces and moments. They can, for instance, be used to effectively increase the aspect ratio of a wing without adding more line elements to the force calculation. By default, no line elements are virtual.

The `non_zero_circulation_at_ends` consists of boolean values that specify the expected behavior of the circulation distribution at the ends of the wing. It is used when initializing the circulation distribution before a simulation, and when applying corrections to the circulation distribution. In most cases, the expected value of the circulation strength at the ends is zero, and the value of this variable should be `[false, false]`. However, if, for instance, the wing is standing directly on a symmetry plane, or is directly coupled to another wing, the circulation distribution will typically not be zero. If an end is coupled to *something* that might give a non-zero circulation, then that end should then get a `true` value. For instance, if the first end is standing on a symmetry plane, the value of this variable should be `[true, false]`.

The `nr_sections` variable is optional but can be set for each wing to override the default parameters in the `LineForceModelBuilder`. Typically, it will not be used, as the most common scenario is to have the same number of sections for each wing.

The `input_power_model` specifies an optional empirical model for the power needed to operate the wing, for instance for rotor sails or suction sails. The default is `FromSectionModelPowerCoefficient`, which computes the power from the section model, and gives zero power for section models that do not need power. See the [input power chapter](./input_power.md) for more.

The `internal_compartment_boundaries` is an optional division of the internal volume of the wing into sealed compartments, for instance for a suction sail with several fans along the span. The boundaries are given as non-dimensional span locations, running from -0.5 at one end of the wing to 0.5 at the other, including both ends. For instance, `[-0.5, 0.0, 0.5]` gives two compartments of equal length. The compartments are only used by section models with an internal flow model, and setting more than one compartment for other section models gives an error. The default is a single compartment. See the [active air flow foil chapter](../sectional_models/active_air_flow_foil.md#internal-compartments) for more.

The `force_correction`, `added_mass` and `gyroscopic_moment` are optional models that are applied to the forces on the wing, and are independent of the section model. They can be set separately for each wing, and are all turned off by default. See the [force calculations chapter](./force_calculations.md) for more:

- `force_correction`: [empirical corrections of the forces](./force_calculations.md#force-corrections), such as a correction of the lift-induced drag.
- `added_mass`: a strip theory model of the [added mass forces](./force_calculations.md#4---added-mass).
- `gyroscopic_moment`: a model of the [gyroscopic moment](./force_calculations.md#5---gyroscopic-moment) from a rotor sail. Can only be used together with the rotating cylinder section model.

The `dynamic_stall` is an optional [dynamic stall model](../sectional_models/dynamic_stall.md) for the wing, which adds time lags to the stall in the section model. The parameters for the stall can only be used together with section models that build on the foil model, while the experimental lag on the internal state can be used for all section models. The model is only used in simulations in time, i.e., in the dynamic mode of the lifting line simulation, with both the quasi-steady and the dynamic wake, and in actuator line simulations. It is allowed, but not used, in the steady mode. It is not used by default.

The `rotation_axis` is the optional axis that the wing is rotated around by the local wing angle, given as a point and a direction in the body frame, in the same coordinates as the section points, e.g., `{"point": {"x": 0.5, "y": 0.0, "z": 0.0}, "direction": {"x": 0.0, "y": 0.0, "z": 1.0}}`. The direction does not need to have unit length, but can not be zero. The default is the axis through the first section point, along the direction from the first to the second section point, i.e., the span axis of a straight wing. See the [local wing angles section](../lifting_line/coordinate_systems_and_motion.md#local-wing-angles) for more.

When building a line force model from a wing builder, the wings are divided into multiple line segments based on the data in the `WingBuilder` structure. Each point in between the specified points are linearly interpolated [^interpolation_note].

[^interpolation_note]: The interpolation method is possible to change or update to something that can handle non-linear changes between section points. This is, however, so far not prioritized as most sail types tend to use fairly simple geometrical structures. This might change in the future if there is a need to do so.

## Input to methods
In many cases, the methods in Stormbird will handle the actual building of the line force models automatically, using a builder structure as input. That is, the input to some function is often the builder and not the line force model itself. For instance, when setting up a lifting line simulation in Python, you only have to supply the builder data, and the line force model will be built automatically internally.

However, it is also possible to convert a builder into a line force model. This happens by calling the `build()` method, as usual for Rust builder structures.
