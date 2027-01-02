# Control system

NOTE: MORE TO COME ON THIS LATER.

The library contains a control system that can be used to automatically adjust the sail settings for different wind conditions. The goal is to have a system that covers most use cases, while still being relatively simple. The controller can automatically be activated for different versions of the Stormbird library. However, it is also usually possible to run custom control systems in various ways with the different APIs.

The structures used to set up a control system are shown below:

```rust
pub struct ControllerBuilder {
    pub set_points: Vec<ControllerSetPointsBuilder>,
    pub spanwise_measurement: SpanwiseMeasurementBuilder,
    pub time_steps_between_updates: usize,
    pub start_time: Float,
    pub moving_average_window_size: Option<usize>,
    pub use_input_velocity_for_apparent_wind_direction: bool,
}

pub struct ControllerSetPointsBuilder {
    pub apparent_wind_directions_data: Vec<Float>,
    pub angle_of_attack_data: Option<Vec<Float>>,
    pub internal_state_data: Option<Vec<Float>>,
    pub internal_state_set_point_type: InternalStateSetPointType,
    pub wing_internal_state_max_value: Option<Float>,
    pub use_effective_angle_of_attack: bool,
    pub max_local_wing_angle_change_rate: Option<Float>,
    pub wing_internal_state_max_change_rate: Option<Float>,
    pub local_wing_angle_damping_factor: Option<Float>,
    pub wing_internal_state_damping_factor: Option<Float>,
}

pub enum InternalStateSetPointType {
    SectionModel,
    Wing,
}

pub struct SpanwiseMeasurementBuilder {
    pub non_dim_start_location: Float,
    pub non_dim_end_location: Float,
}
```

There is one `ControllerSetPointsBuilder` for each wing. Each time the controller is used, it measures the flow conditions on each wing, as described in the [spanwise measurement](#spanwise-measurement) section, and uses the measured values, together with the set points, to compute a new local wing angle and a new internal state for each wing.

## The controller in the two simulation modes
As the simulations, the controller has a [simulation mode](../lifting_line/simulation_overview.md#the-two-simulation-modes), which is chosen when it is built, e.g., `builder.build::<Steady>(&line_force_model)` in Rust. The builder is the same for both modes, so the same JSON input can be used in both:

- `Controller<Steady>`: the controller has no state, and the output only depends on the current input. The new sail settings are given by the method `output`. The settings that need time, i.e., the rate limits, the update frequency, the start time and the moving average, are not used.
- `Controller<Dynamic>`: the controller is updated in the time domain with the method `update`, which takes the time and the time step, and returns new sail settings only when it is time to update.

In the [complete sail model](../lifting_line/complete_sail_model.md), the controller is built in the same mode as the model, and called automatically. The set points are built in the same way, into `ControllerSetPoints<Steady>` or `ControllerSetPoints<Dynamic>`, where only the dynamic version has the rate limits.

The value given by the set points, called the *target*, is used in the following order:

1. The target is computed from the set points and the measured flow conditions, including the maximum value of the internal state.
2. Both modes: the optional [damping](#damping) moves the output only part of the way from the current value towards the target.
3. Dynamic mode: the optional rate limits, see [limits](#limits), limit the change over the time that the controller has been active since its last output.

## Set points

The set points are given as a function of the apparent wind direction, and are linearly interpolated between the data points. The `angle_of_attack_data` gives the set points for the angle of attack, while the `internal_state_data` gives the set points for the internal state of each wing. Both are optional. If the angle of attack data is not given, the controller sets the local wing angle to zero, and if the internal state data is not given, the controller sets the internal state to zero. All set points are scaled by a *loading* factor, which can be used to reduce the sail forces, for instance in strong winds. The data is not wrapped around ±180 degrees. Outside the given directions, the closest set point is used, so the data should cover the full range from -180 to 180 degrees.

### Sign of the apparent wind direction

**Note**: the apparent wind direction in the set points is currently not defined in the same way as in the [wind environment](./wind_environment.md). The controller measures the apparent wind direction for each wing as the angle from the chord to the velocity, around the **rotation axis** of the wing, in the plane normal to the axis. The chord is the reference chord of the first line element of the wing, i.e., before the local wing angle is applied, and the velocity is in body axes. The rotation axis is the `rotation_axis` from the [wing builder](../line_model/building_line_model.md), which by default is the span direction of the wing, from the first to the second section point. The wind environment measures it from the `zero_direction_vector`, around the `wind_rotation_axis`, and the [inflow corrections](./inflow_corrections.md#the-apparent-wind-direction-of-each-sail) from the `reference_direction`, around the `rotation_axis`, with the same defaults. For sails that are built from the bottom to the top, in a wind environment where the `wind_rotation_axis` is opposite of the up direction, as by default, the two have opposite signs. That is, a wind from starboard has a positive apparent wind direction in the wind environment and the inflow corrections, but a negative apparent wind direction in the controller.

This does not affect set points that are mirrored between positive and negative apparent wind directions, such as the [default sail models](../lifting_line/complete_sail_model.md#default-sail-models), as the controller is consistent with itself. However, set points that are different for the two sides of the sail must be given with the sign used by the controller. This is a known inconsistency, which may be changed in a future version, so that the controller uses the same definition as the wind environment. Set points that are not mirrored would then have to be updated.

### Angle of attack set points
The angle of attack set point is reached by rotating each wing around its span axis, i.e., by changing the local wing angle. The `use_effective_angle_of_attack` setting defines how the local wing angle is computed:

- `false` (default): The local wing angle is set from the *geometric* angle of attack. That is, the local wing angle is the measured apparent wind direction minus the angle of attack set point. This gives the right angle of attack when the measured velocity has the same direction as the apparent wind, but does not account for the induced velocities.
- `true`: The local wing angle is set from the *effective* angle of attack. That is, the difference between the measured angle of attack and the set point is added to the current local wing angle. As the measured angle of attack includes the induced velocities, the controller then adjusts the wing until the angle of attack felt by the wing matches the set point. As the induced velocities change when the wing rotates, this requires several updates of the controller to converge.

### Internal state set points
The [internal state](../sectional_models/sectional_models_intro.md) of a wing can be given in different units than the internal state of the section model on each line element. For instance, the internal state of a rotor sail wing is the revolutions per second, while the section model uses the spin ratio. The `internal_state_set_point_type` defines which units the `internal_state_data` is given in:

- `SectionModel`: The data is given in the units of the section model, and is converted to the wing internal state using the measured flow conditions. This is the default. For a rotor sail, the data is then given as the spin ratio, with the sign convention of the [rotating cylinder](../sectional_models/rotating_cylinder.md) model. For a suction sail, the data is given as the suction or power coefficient, depending on the internal state conversion in the [active air flow foil model](../sectional_models/active_air_flow_foil.md). 
- `Wing`: The data is given directly as the wing internal state, and is used without any conversion. For a rotor sail, the data is then given as the revolutions per second. For a suction sail with a power based internal state conversion, the data is given as the power, where the sign sets the direction of the suction. For a suction sail where the fans are modeled with fan curves, the data is given as the rotational speed of the fans.

For section models where the wing internal state is used directly by the section model, such as for multi-element foils, the two options give the same result.

The conversion from section model units to the wing internal state assumes that the measured flow conditions are representative for the whole wing. For suction sails, the conversion from a suction coefficient to power is therefore an open loop estimate, as the suction coefficient will vary along the span in the actual simulation.

### Limits
The `wing_internal_state_max_value` limits the absolute value of the wing internal state, while keeping the sign. The `wing_internal_state_max_change_rate` limits how fast the wing internal state can change, per unit time. Both limits are applied to the wing internal state, after any conversion from the set point data. The units therefore follow the wing internal state, which depends on the section model:

- For rotor sails, the limits are given in revolutions per second, and revolutions per second per second.
- For suction sails with a power based internal state conversion, the limits are given in power, and power per second. That is, the max value is the maximum power.
- For suction sails where the fans are modeled with fan curves, the limits are given in revolutions per second for the fans, and revolutions per second per second.
- For suction sails using the `SuctionCoefficientDirect` conversion, the limits are given as a suction coefficient.

The `max_local_wing_angle_change_rate` limits how fast the local wing angle can change, in radians per second. The rate limits are only used in the dynamic mode, as there is no time in the steady mode.

The change rates are applied over the time that the controller has been active since its last output, i.e., the sum of the time steps of the calls to the controller since then, so they do not depend on the `time_steps_between_updates`. The time step of each call is the length of the time step that the new sail settings are applied over. It therefore depends on when the controller is updated:

- Before a time step, e.g., from the freestream velocity (`apply_controller_based_on_freestream`), the new settings are used in that time step, and the time step is the length of that step.
- After a time step, from the simulation result (`apply_controller_based_on_simulation_result`, and the [dynamic FMU](../different_versions/fmu_version.md)), the new settings are first used in the next time step, and the time step must be the length of the *next* step.

Before the `start_time` (see [update frequency](#update-frequency)), the settings are held, and the time is not counted, so the first change after the start time is limited to a single time step. The same applies to time steps where the controller is not called, e.g., in calm wind in the dynamic FMU.

With `time_steps_between_updates` larger than one, the change that is allowed over several time steps is applied in a single time step. For wings that are not straight, or have a rotation axis away from the span, a large change of the wing angle in one time step gives spikes in the velocity and the added mass forces, see [the wing angle rate](../lifting_line/coordinate_systems_and_motion.md#the-wing-angle-rate). A rate limit reduces these spikes.

### Damping
The `local_wing_angle_damping_factor` and the `wing_internal_state_damping_factor` damp the change of the output. Instead of setting the output directly to the target, it is moved from the current value towards the target:

\\[
    x\_{new} = x\_{current} + d \, (x\_{target} - x\_{current})
\\]

where \\( d \\) is the damping factor, which must be larger than zero and at most one. A factor of one gives the target directly, which is the same as no damping. Both are off by default. The local wing angle is moved along the shortest way around the circle, so that a change from 179 to -179 degrees is a change of 2 degrees.

The damping is used in both modes. It can be used to stabilize the controller, for instance when the effective angle of attack is used, as the measured flow then depends on the output of the controller. In the steady mode, e.g., in the controller iterations of the steady [complete sail model](../lifting_line/complete_sail_model.md#steady-state-simulations), a damping factor means that more iterations are needed to reach the target. In the dynamic mode, the damping acts as a low-pass filter on the output, with a time constant that depends on the time step and the update frequency.

The controller always sets a constant [internal state](../sectional_models/sectional_models_intro.md#constant-and-span-varying-internal-states) for each wing, which overwrites any internal state that varies along the span. Internal states that vary along the span must therefore currently be [set manually](../line_model/internal_states.md), without the controller. When the controller needs the current internal state of a wing with a span varying internal state, the mean value over the span is used.

## Spanwise measurement

The `SpanwiseMeasurementBuilder` specifies which part of each wing that is used when measuring the flow conditions that are used as input to the controller. The values are given as non-dimensional span distances, varying from -0.5 to 0.5 along each wing. The default values are -0.25 and 0.25, which means that the central half of each wing is used.

The measured angle of attack, velocity and apparent wind direction for each wing are the mean values over the control points in the measurement range, weighted with the lengths of the line elements, so that they are averages over the span also when the line elements have different lengths. The start and end of the range are moved to the control points closest to the given locations, and both of these control points are included in the mean. A narrow range therefore always contains at least one control point. The apparent wind direction is averaged through its sine and cosine, so that the mean is correct also when the directions along the span are spread across ±180 degrees.

The measurements use the felt velocity in body axes. The angle of attack and the velocity magnitude are measured in the plane normal to the span line of each line element, i.e., without the velocity along the span, as in the section models. The measured velocity is therefore the speed that a spin ratio set point of a rotor sail is converted with. For the apparent wind direction, the velocity from the rotation of the body is removed first. By default, the apparent wind direction is measured from the velocity at the control points, including the induced velocities from the wings. If `use_input_velocity_for_apparent_wind_direction` is set to true, the input velocity to the simulation is used instead, i.e., the velocity without induced velocities. The angle of attack and the velocity magnitude are not affected by this setting.

## Update frequency
In dynamic simulations, the controller is normally called once for every time step, but only changes the sail settings every `time_steps_between_updates` time step. The default value is 1, which means that the controller updates at every time step. A larger value gives the flow time to adjust to the new sail settings before the next update, which can be useful together with the effective angle of attack, or in dynamic simulations where the wake needs time to develop.

The `start_time` gives the time when the controller starts to update the sail settings. The controller always sets the sail settings at the first time step, so that the simulation starts from a sensible state (although only by the maximum change in one time step if the change rates are limited), but keeps them fixed after this until the start time is reached. From the start time, the settings move from the held values with the limited change rates, as the held time is not counted in the [rate limits](#limits). This can be used to let the flow develop before the controller starts to act on it.

## Moving average of the input
By default, the controller uses the instantaneous values of the measured flow conditions. In dynamic simulations, for instance with gusts, waves or an unsteady wake, these values can vary rapidly, which can make the sail settings change more than necessary. The `moving_average_window_size` setting can be used to let the controller act on a smoothed version of the flow conditions instead.

When the window size is larger than zero, the measured angle of attack, velocity and apparent wind direction of each wing are averaged over the given number of the most recent inputs to the controller. A new input is added to the average each time the controller is called, i.e., at every time step, also when the controller does not change the sail settings. The window size is therefore given as a number of time steps, and the averaging time is the window size times the time step. Until the window is full, the average is taken over the inputs that are available. The apparent wind direction is averaged through its sine and cosine, so that the average is correct also when the direction passes ±π. The loading and the current sail settings are not averaged.

The filter is not used by default, i.e., when the window size is not given or is zero. A moving average makes the controller respond more slowly to real changes in the wind conditions, as the average lags behind the instantaneous value by about half the averaging time. The window size should therefore be chosen as a trade-off between smoothing out fast variations and following the slower changes in the conditions.

**Note**: the update frequency, the start time and the moving average are only used in the dynamic mode, e.g., in the dynamic complete sail model. In the steady mode, the controller has no state, and the output only depends on the current input.
