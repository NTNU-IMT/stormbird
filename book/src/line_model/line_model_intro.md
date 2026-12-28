# Line model representation of wings

The fundamental building block of all the methods in Stormbird is a simplified *line representation* of the lifting surfaces. This means that the full geometry of the wings is reduced to multiple discrete **line elements**. Each line element represents a section of a lifting surface that has the following properties:

- A **line segment geometry**, represented as a start point and an end point, defining the location and orientation of the element. The line segment also has a *control point*, defined to be in the middle of the line segment. This point is used when computing local flow properties for the element during a simulation.
- A **chord vector**, which defines both the orientation and length of the chord. The orientation is relevant for computing the angle of attack as a function of the local velocity, while the length is relevant for computing the magnitude of the forces. The angle of attack is the angle between the chord vector and the velocity in the plane normal to the line segment, so that a velocity component along the span, for instance due to a heeled wing, does not change it.
- A **sectional model** which is used to compute lift- and drag coefficients as a function of the local flow properties. The line model itself makes no assumptions about how the lift and drag is computed. However, Stormbird comes with a limited set of sectional models that are further described in [Sectional models](../sectional_models/sectional_models_intro.md). **Note**: in the actual implementation, the section model is not actually stored for each line element, because most of the time, many elements will share the same sectional model. However, when iterating over line elements in the code there is a functionality to retrieve the relevant sectional model for that line element.

## Structure overview
A view of source code that defines a line force model data structure can be seen below to illustrate what data is available. There are also multiple methods connected to this data structure not shown here. The construction of a line force model is generally not done manually, but rather by a [builder](./building_line_model.md).

```rust
pub struct LineForceModel {
    pub reference_span_lines: Vec<SpanLine<Body>>,
    pub reference_chord_vectors: Vec<FrameVector<Body>>,
    pub wing_rotation_axes: Vec<WingRotationAxis>,
    pub chord_lengths: Vec<f64>,
    pub line_segment_is_virtual: Vec<bool>,
    pub section_models: Vec<SectionModel>,
    pub wing_indices: Vec<Range<usize>>,
    pub non_zero_circulation_at_ends: Vec<[bool; 2]>,
    pub density: f64,
    pub circulation_correction: CirculationCorrection,
    pub angle_of_attack_correction: AngleOfAttackCorrection,
    pub pose: Pose,
    pub rotation_type: RotationType,
    pub internal_state: Vec<WingInternalState>,
    pub internal_compartments: Vec<InternalCompartments>,
    pub local_wing_angles: Vec<f64>,
    pub body_geometry: LineGeometry<Body>,
    pub world_geometry: LineGeometry<World>,
    pub ctrl_point_spanwise_distance: Vec<f64>,
    pub ctrl_point_spanwise_distance_non_dimensional: Vec<f64>,
    pub ctrl_point_spanwise_distance_circulation_model: Vec<f64>,
    pub input_power_models: Vec<InputPowerModel>,
    pub force_corrections: Vec<ForceCorrection>,
    pub added_mass: Vec<AddedMass>,
    pub gyroscopic_moments: Vec<GyroscopicMoment>,
    pub dynamic_stall_parameters: Vec<Option<DynamicStallParameters>>,
    pub force_calculation_settings: ForceCalculationSettings,
}
```

The geometry is stored in two versions. The `body_geometry` is the geometry in the body frame, i.e., the reference geometry from the builder with each wing rotated by its local wing angle around its rotation axis. The `world_geometry` is the same geometry transformed to the world frame with the current `pose`. See the [coordinate systems and motion chapter](../lifting_line/coordinate_systems_and_motion.md) for more on the two frames. More details on each field can be found in the code [documentation](https://docs.rs/stormbird/latest/stormbird/). The construction of a line force model is generally not done with the structure directly, but rather through a [builder](./building_line_model.md).
