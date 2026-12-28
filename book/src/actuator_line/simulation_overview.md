# Simulation overview

The actuator line model is mostly managed through the `ActuatorLine` structure, which is a pure Rust implementation of **most** of the functionality needed for this modelling type. However, this model cannot execute a complete simulation alone; it needs to be **combined with a CFD solver**, and some of the functionality for the model is also necessary to implement directly in the direct interface to the CFD solver, rather than in the Stormbird library itself. In particular, this is the case for the [velocity sampling](velocity_sampling.md) functionality. See also the [OpenFOAM interface](openfoam_interface.md) and [Stormflow](stormflow.md) chapters for more details on how the coupling works in practice for the two supported CFD solvers.

That being said, as much functionality as possible is still kept on the Stormbird side, to make it easier to use the same library across different CFD solvers.

## Creating a simulation
The builder pattern is used to create an actuator line simulation. The main structure for this is the `ActuatorLineBuilder`, where the available fields are shown below:

```rust
pub struct ActuatorLineBuilder {
    pub line_force_model: LineForceModelBuilder,
    pub projection_settings: ProjectionSettings,
    pub solver_settings: SolverSettings,
    pub sampling_settings: SamplingSettings,
    pub write_iterations_full_result: usize,
    pub start_time: f64,
    pub controller: Option<ControllerBuilder>,
    pub lifting_line_correction: Option<LiftingLineCorrectionBuilder>,
    pub tip_loss_correction: Option<TipLossCorrection>,
    pub spanflow_damper: Option<SpanflowDamper>,
}
```

In the same way as for the rest of the library, this structure can be automatically deserialized from a JSON input file. As such, to create a setup to be used within a CFD solver, it is mostly a matter of creating the right JSON string. This can be done directly, or through the [stormbird_setup](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/stormbird_setup) Python library.

All settings have default values, so the only required field to get started is the `line_force_model`. This field specifies the sail geometry, using the exact same format as for lifting line simulations. See the [line model chapter](../line_model/line_model_intro.md) for more details on how to create a builder for the line force model.

The other settings mainly control how the velocity is sampled from the CFD domain, how the forces are projected back, and what type of corrections to use. There are some details for all of these which can be important to know about. As a **general warning**, actuator line models can be said to be affected more by details in the settings than, for instance, a lifting line simulation. As such, some care should be taken when setting up the model to ensure that the settings are appropriate for the specific case. More on this in the respective chapters for [velocity sampling](velocity_sampling.md), [force projection](force_projection.md) and [corrections](corrections.md).

## Running a simulation
The overall execution of an actuator line simulation is, necessarily, controlled from the CFD solver. That is, the duration of the simulation, the time step, what type of disturbances to include, and the general freestream velocity must all be part of the CFD setup. For each time step, the following happens internally in code:

1) The **velocity on the control point of each line segment** in the line force model is sampled from the CFD domain, using one of the available [velocity sampling methods](velocity_sampling.md).
2) **The circulation strength on each line segment is calculated** based on the sampled velocity and the sectional models, in the same way as for the [non-linear solver](../lifting_line/solver.md) in the lifting line model, but with only one iteration. That is, the new circulation is estimated directly from the velocity, but the final values can be based on the previous time step as well, using the same general damping technique as for the lifting line model. The reason for using only one iteration is that there is no way to update the velocity fields in the CFD domain outside the general solver loop. As such, the number of iterations are inherently controlled by the CFD solver directly, and not by the actuator line model.
3) **If any corrections are enabled**, these are applied to the estimated circulation strength. The corrections may be crucial for accurate results. See the [corrections chapter](corrections.md) for more details on what corrections are available and when they should be used. The tip loss correction can also be set to only apply to the circulation used for the projected forces, in which case it is applied after the damping.
4) Based on the estimated circulation strength, the forces on each line segment are calculated, and the **circulatory forces are projected back to the CFD grid** using the methods and settings specified in the [force projection chapter](force_projection.md). The projected forces are computed from the same circulation as the forces on the wings, unless the tip loss correction is only applied to the projected forces.
5) The **[result data](../line_model/force_calculations.md)** for each time step will finally be written to disk, and the actuator line model is ready for the next time step.

## Position of the wings and results
The actuator line has no motion input. The wings are fixed at the initial pose from the [line force model builder](../line_model/building_line_model.md), i.e., the `translation` and `rotation`, which places them in the CFD domain. The world frame of Stormbird is the coordinate system of the CFD solver, so the sampled velocities and the projected forces are in the world frame.

The simulation result of the actuator line is in the body frame, as for all simulations in Stormbird, see the [coordinate systems and motion chapter](../lifting_line/coordinate_systems_and_motion.md#results-are-given-in-the-body-frame). The results that are written to disk, and the result from `get_stormbird_simulation_result` in pystormflow, are instead in the world frame, i.e., the frame of the CFD solver, with the moments about the world origin.

## Sail settings
The local wing angles and the internal states of the wings can either be fixed during the simulation, or be set by a [controller](../utils/control_system.md):

- **Fixed settings:** leave out the `controller`, and set the `local_wing_angles` and the `internal_states` in the [line force model builder](../line_model/building_line_model.md). The values are then used for the whole simulation. This is, for instance, useful when comparing with lifting line simulations or experiments at fixed angles of attack. The `internal_states` were added in version 0.13.1. Before that, the internal state could only be set by a controller in actuator line simulations, and was zero otherwise.
- **Controller:** the controller sets both the local wing angles and the internal states each time it is updated, starting at the first time step. The values in the builder are then only used as starting values. Note that a controller without angle of attack set points sets the local wing angles to zero, so it can not be combined with fixed local wing angles.

## Dynamic stall
The [dynamic stall model](../sectional_models/dynamic_stall.md) can be used in actuator line simulations in the same way as in the dynamic mode of the lifting line simulation, by setting it on the wings in the line force model. The actuator line model can be called several times per time step, e.g., in each outer iteration of the CFD solver, and the state of the dynamic stall model is only updated when the time increases.

Note that the damping of the circulation, set with the `damping_factor` in the `SolverSettings`, acts as an additional numerical time lag on the circulation of about `1 / damping_factor` calls to the model. The damping is applied in every call, so with outer iterations in the CFD solver, the lag is about `1 / damping_factor` outer iterations, rather than time steps. For simulations of dynamic effects, the damping, as well as the rest of the setup, should be chosen so that this lag is small compared to the time scales of interest. A warning is given when the model has a dynamic stall model and the damping factor is below one.
