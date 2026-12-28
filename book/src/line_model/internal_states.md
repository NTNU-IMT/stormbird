# Internal states
Each wing in a line force model has an **internal state**: a control variable, such as a flap angle or the rotational speed of a rotor sail, that changes the forces on the wing. This chapter describes what the internal state is, and how it is set and read.

The internal state is one of the variables that typically change during a simulation. The others are the position and orientation of the wings, i.e., the motion, and the local wing angles, which rotate each wing around its own axis. These are described in the [coordinate systems and motion chapter](../lifting_line/coordinate_systems_and_motion.md), in the lifting line part of the book, as they depend on how the simulation is run in time.

## What the internal state is
The internal state of each wing can represent different things, depending on the type of lifting surface and how it is modeled. Typical values are flap angles, rotational speeds, fan power, and suction coefficients. The internal state of the wing is converted to the internal state of the section model on each line element, which can be different. For instance, the internal state of a rotor sail wing is the revolutions per second, while the section model uses the spin ratio. See the [section model chapter](../sectional_models/sectional_models_intro.md#internal-states) for more on what the internal state means for each section model, and how it varies along the span. Unlike the [local wing angles](../lifting_line/coordinate_systems_and_motion.md#local-wing-angles), the internal state does not change the geometry of the wings.

The code examples below use a lifting line simulation, called `simulation`, which is described in the [lifting line part](../lifting_line/lifting_line_intro.md) of the book. In Rust, the methods are on the line force model, so they can be used in the same way with any simulation that has one. In Python, the methods are on the lifting line simulation classes and on the complete sail model.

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
