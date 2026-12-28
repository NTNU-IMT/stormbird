# Internal states
Each wing in a line force model has an **internal state**: a control variable, such as a flap angle or the rotational speed of a rotor sail, that changes the forces on the wing. Each wing also has a **local wing angle**, which rotates the wing around its own axis, relative to the body. Both are control variables of the wings, and are typically set by a [controller](../utils/control_system.md), but can also be set directly. This chapter describes what they are, and how they are set and read.

The local wing angle is different from the internal state in one way: it changes the geometry of the wing, so a change in the angle also moves the wing. How this motion enters the simulation is described in the [coordinate systems and motion chapter](../lifting_line/coordinate_systems_and_motion.md#local-wing-angles-and-motion), together with the motion of the body, i.e., the position and orientation of all the wings.

## What the internal state is
The internal state of each wing can represent different things, depending on the type of lifting surface and how it is modeled. Typical values are flap angles, rotational speeds, fan power, and suction coefficients. The internal state of the wing is converted to the internal state of the section model on each line element, which can be different. For instance, the internal state of a rotor sail wing is the revolutions per second, while the section model uses the spin ratio. See the [section model chapter](../sectional_models/sectional_models_intro.md#internal-states) for more on what the internal state means for each section model, and how it varies along the span. Unlike the [local wing angles](#local-wing-angles), the internal state does not change the geometry of the wings.

The code examples below use a lifting line simulation, called `simulation`, which is described in the [lifting line part](../lifting_line/lifting_line_intro.md) of the book. In Rust, the methods are on the line force model, so they can be used in the same way with any simulation that has one. In Python, the methods are on the lifting line simulation classes and on the complete sail model. All the methods can be used in both [simulation modes](../lifting_line/simulation_overview.md#the-two-simulation-modes).

## Constant internal state
The input is a list with one value per wing, which sets an internal state that is constant along the span of each wing. This is the most common case, and is shown in the code example below for three wings with a flap angle as the internal state:

<div class="code-tabs">

```python
simulation.set_internal_state(
    np.radians([10, 12.5, 15]).tolist()
)
```

```rust,noplayground
simulation.line_force_model.set_internal_state(&[
    10.0_f64.to_radians(),
    12.5_f64.to_radians(),
    15.0_f64.to_radians(),
]);
```

</div>

## Internal state that varies along the span
An internal state that varies along the span is set for one wing at a time. There are two ways to give the variation. The locations along the span are non-dimensional, running from -0.5 at one end of the wing to 0.5 at the other:

<div class="code-tabs">

```python
# A flap angle that varies linearly from 10 degrees at one end of the first
# wing to 20 degrees at the other end
simulation.set_internal_state_linear(
    wing_index = 0,
    locations = [-0.5, 0.5],
    values = np.radians([10.0, 20.0]).tolist()
)

# A suction sail with two internal compartments, with the boundary in the
# middle of the span. Using the same boundaries as the compartments gives one
# value per compartment, which, for instance, can be the rotational speed of
# the fan in each compartment
simulation.set_internal_state_piecewise_constant(
    wing_index = 1,
    boundaries = [-0.5, 0.0, 0.5],
    values = [15.0, 20.0]
)
```

```rust,noplayground
use stormbird::line_force_model::wing_internal_state::SpanVariation;

// A flap angle that varies linearly from 10 degrees at one end of the first
// wing to 20 degrees at the other end
simulation.line_force_model.set_internal_state_span_variation(
    0,
    SpanVariation::Linear {
        locations: vec![-0.5, 0.5],
        values: vec![10.0_f64.to_radians(), 20.0_f64.to_radians()],
    },
);

// A suction sail with two internal compartments, with the boundary in the
// middle of the span. Using the same boundaries as the compartments gives one
// value per compartment, which, for instance, can be the rotational speed of
// the fan in each compartment
simulation.line_force_model.set_internal_state_span_variation(
    1,
    SpanVariation::PiecewiseConstant {
        boundaries: vec![-0.5, 0.0, 0.5],
        values: vec![15.0, 20.0],
    },
);
```

</div>

The internal compartments in the last example are part of the geometry of the wing, and are set when building the line force model, through the `internal_compartment_boundaries` in the [wing builder](./building_line_model.md). They can not be changed during a simulation. See the [active air flow foil chapter](../sectional_models/active_air_flow_foil.md#internal-compartments) for more on how the internal state is applied to each compartment.

## Read the internal state
The current internal state of each wing can be read with the `internal_state` function in Python, which returns one value per wing. For a wing with an internal state that varies along the span, the value is the mean over the span. In Rust, the internal state of a single wing can also be set as a `WingInternalState` with `set_wing_internal_state`.

**Note**: if a [controller](../utils/control_system.md) is used, it sets a constant internal state for all wings each time it updates, which overwrites internal states that are set manually, including those that vary along the span.

## Local wing angles
The local wing angle rotates a wing around its own **rotation axis**, relative to the body. The rotation axis is a point and a direction in the body frame, set with the optional `rotation_axis` field in the [wing builder](./building_line_model.md#wing-builder). The default is the axis through the first section point, along the direction from the first to the second section point, i.e., the span axis of a straight wing. The positive direction of the wing angle follows the right-hand rule around the direction of the axis. The rotation axis can not be changed after the model is built.

The wing angle rotates the whole wing around the axis, i.e., the span lines, the control points and the chord vectors. For a straight wing with the default axis, the span lines are on the axis, so only the chord vectors change. A rotation axis that is away from the wing is allowed, but then the wing angle also moves the wing. The geometry given in the wing builder is the geometry at a wing angle of zero, and the wing angles are always measured from it. That is, setting a new wing angle replaces the old one, and does not add to it.

The initial wing angles are set with the optional `local_wing_angles` field in the [line force model builder](./building_line_model.md), with one value per wing, and are zero by default. During a simulation, the local wing angles are set with one value per wing, in radians:

<div class="code-tabs">

```python
simulation.set_local_wing_angles(
    np.radians([40.0, 35.0, 30.0]).tolist()
)
```

```rust,noplayground
simulation.line_force_model.set_local_wing_angles(&[
    40.0_f64.to_radians(),
    35.0_f64.to_radians(),
    30.0_f64.to_radians(),
]);
```

</div>

The current wing angles are stored in the `local_wing_angles` field of the line force model in Rust, and can be read with the `local_wing_angles` method of the complete sail model in Python. As for the internal state, a [controller](../utils/control_system.md) sets new wing angles for all wings each time it updates.
