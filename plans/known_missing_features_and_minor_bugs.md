# Known missing features and potential fixes

A list of known issues and missing features that are deferred to later versions. Each item has a
short description of the problem and, where known, an idea for the fix. Remove an item when it is
fixed, and mention the fix in the change log.

## Lifting line

- **Convergence test of the `AngleOfAttack` update in the iterative solver.** With
  `variable_to_update: AngleOfAttack`, the solver never stops before
  `max_iterations_per_time_step` (`solvers/iterative.rs`, `update_angle_of_attack`): both
  convergence checks set `converged = false`. Changing them to `true` is not enough, as the residual
  in this mode is always close to zero (the circulation is computed from the same damped angles that
  the residual compares it with). Needs a real stop test, e.g., the largest difference between the
  new and the damped angle of attack. Documented in the book (`lifting_line/solver.md`).

- **Inflow corrections depend on how ship motion is supplied.** In
  `stormbird/src/lifting_line/complete_sail_model/mod.rs`,
  `freestream_velocity_internal` applies corrections to the true wind minus the explicit ship
  velocity, but the lifting line simulation subtracts rigid-body sail motion after the correction.
  The correction-table direction includes sail translation, but the velocity being corrected does
  not. Equivalent motion inputs therefore give `C(W - V)` or `C(W) - V`. Reproduced with calm wind,
  ship velocity `(-6, 0, 0)` and a magnitude correction of 0.5: the felt speeds were 3 and 6 m/s,
  with a factor of four difference in force magnitude. This affects the FMU when ship velocity is
  represented as sail motion. Fix idea: apply corrections to the same apparent velocity in both
  representations, while preserving the distinction between sail motion and wake convection.
- **Steady-state simulations retain added-mass history.** In
  `stormbird/src/lifting_line/complete_sail_model/mod.rs`,
  `simulate_steady_state_condition_with_ship_velocity_vector` resets dynamic stall, but not
  `Simulation::flow_derivatives`, before calling ordinary time stepping with a time step of one
  second. Independent wind conditions, controller iterations and loading candidates can therefore
  generate artificial accelerations and added-mass forces. Reproduced with two steady calls at
  4 m/s followed by one at 10 m/s: the last call gave 9 m/s² acceleration, while a fresh model at
  10 m/s gave zero. This also affects the steady-state mode of the FMU. Fix idea: disable flow
  acceleration in steady-state evaluations and isolate them from earlier time-domain history.
- **Stale-velocity convergence test in the circulation-strength update.** In
  `stormbird/src/lifting_line/solvers/iterative.rs`, `update_circulation_strength` updates the
  circulation before calculating the residual, but uses velocities and angles calculated from the
  old circulation. With `damping_factor = 1`, the residual can be zero by construction, and the
  solver falsely converges after one iteration. Reproduced with a reported residual of zero while
  recomputing the velocity from the returned circulation gave a residual of about 0.2124. The
  returned circulation and velocity also belong to different iteration states. Fix idea: evaluate
  convergence and final output velocities consistently with the returned circulation.
- **Dynamic-wake freestream samples refer to the old geometry.** In
  `stormbird/src/lifting_line/simulation.rs`, freestream samples are supplied for the positions from
  `get_freestream_velocity_points`, but the wake points are moved before `update_after_solving`
  stores those samples. In `wake/dynamic_wake/update_data.rs`, `update_velocity_at_points` copies
  them by index onto the new geometry, while induced velocities are evaluated at the new points.
  In spatially varying wind, the stored freestream and induced components therefore refer to
  different positions, and their sum drives the next convection. Identified by code inspection;
  uniform wind can conceal the mismatch. Fix idea: align freestream sampling, geometry updates and
  stored convection velocities so that each velocity refers to the point it advances.
- **Loading optimization mixes global velocity and body-fixed force.** In
  `stormbird/src/lifting_line/complete_sail_model/mod.rs`,
  `simulate_optimal_steady_state_condition_with_ship_velocity_vector` projects the global ship
  velocity onto `settings.thrust_direction`, while `optimal_steady_state_condition` projects the
  integrated force onto the same unchanged direction. With `output_coordinate_system: Body` and
  a rotated model, the force is body-fixed, so the two projections use inconsistent frames. This
  can change the selected loading or retraction decision, including in the optimized steady-state
  mode of the FMU. Identified by code inspection. Fix idea: define the frame of `thrust_direction`
  explicitly and transform the force and velocity into a common frame before computing power.
- **Flow acceleration assumes a constant time step.** In
  `stormbird/src/common_utils/flow_derivatives.rs`, `FlowDerivatives::acceleration` uses
  `first_derivative_second_order_backward` from stormath, with the current time step for the whole
  three-point stencil, i.e., it assumes that the two previous steps had the same length. With
  variable time steps, the acceleration, and therefore the added-mass forces, are wrong. For a
  velocity with a constant acceleration `a`, a previous step of 0.2 s followed by a step of 0.1 s
  gives `a (3 h2 - h1) / (2 h2) = 0.5 a`, i.e., a factor of two error, even though the scheme is
  exact for this case with equal steps. This affects the FMU, which supports variable communication
  step sizes and passes the time since the previous step to `Simulation::do_step`. Only relevant
  when added mass is turned on, which it is not by default. Identified by code inspection. Fix
  idea: store the time steps of the history in `FlowDerivatives`, and use the second-order backward
  difference for non-uniform steps, e.g., with step lengths `h1` (older) and `h2` (latest):
  `(v2 (2 h2 + h1) / (h2 (h1 + h2)) - v1 (h1 + h2) / (h1 h2) + v0 h2 / (h1 (h1 + h2)))`.

## FMU

- **Intermittent crash when the FMU is unloaded after using the parallel dynamic wake.** With the
  `parallel` feature, the dynamic wake (`wake/dynamic_wake/induced_velocity_calc.rs`), the panel
  wake of the actuator line and the sparse matrix operations in stormath use the global rayon
  thread pool. The pool is created the first time it is used, inside the FMU's DLL, and is never
  shut down. Importers that unload the DLL when the instance is freed, e.g., fmpy, where
  `freeInstance` also calls `freeLibrary`, can leave rayon worker threads running in, or later waking
  into, code that is no longer loaded. The process is then killed by an access violation without
  any message. Reproduced with fmpy by loading, simulating 5 steps and unloading an FMU with a
  dynamic wake 20 times per run: 2 of 10 runs crashed. The same FMU with a quasi-steady model, where
  rayon is never used, and the dynamic model without unloading the DLL had no crashes in 10 runs
  each. A script that frees the FMU before writing its results can therefore stop without any
  output. Quasi-steady models are not affected. Workarounds:
  build without the `parallel` feature, or do not unload the DLL in the importer. Fix idea: give
  each FMU instance its own rayon pool, built with `ThreadPoolBuilder::spawn_handler` so that the
  join handles of the threads are kept, run the simulation inside `pool.install(...)` so that the
  global pool is never created, and in `Drop` (called by fmu_from_struct in `fmi2FreeInstance`,
  before the importer unloads the DLL), drop the pool and join all its threads. Verify with a
  load/simulate/unload stress test with many more runs than above, and check that the time per
  step is unchanged.

## Motion and force calculations

- **Added-mass decomposition for nonorthogonal chord and span.** In
  `stormbird/src/line_force_model/added_mass.rs`, `AddedMass::force` projects the acceleration onto
  the original chord after its caller has removed the spanwise acceleration. If the chord has a
  spanwise component, this projection reintroduces one and corrupts the normal/chordwise split.
  An isolated mathematical probe reproduced a nonzero force with a spanwise component for a
  thin-foil model with zero chordwise added mass and acceleration entirely along the in-plane
  chord, where the force should be zero. Fix idea: use the chord projected into the section plane
  when decomposing acceleration.
- **Angular-velocity sign close to a half turn.** In
  `stormath/src/rigid_body_motion.rs`, `angular_velocity_from_rotation_change` reconstructs the
  axis from symmetric matrix components near π and forces its largest component positive, without
  checking its sign against the skew-symmetric part. Axis sign is ambiguous at exactly π, but not
  for the nearby increments below π that also enter this branch. An isolated mathematical probe
  with an increment of `-(π - 5e-7)` around x and a one-second time step returned positive rather
  than negative angular velocity. This can reverse point-motion velocities and gyroscopic moments.
  Fix idea: reconcile the reconstructed axis with the skew-symmetric part whenever it resolves
  the sign, and test signed axes rather than only axis parallelism.
- **Awkward motion definitions**. Although the motion logic, i.e., how motion of the sails affect the forces *should* be mostly right (except the small errors mentioned above...), the way the motion is applied, and options for changing the coordinate systems feels a bit awkward. That is, it feels like the implementation can be done more elegantly, and perhaps enforce the correct coordinate systems based on some additional types here and there. Need to make a proper plan on this. Suggested fix: go though the architecture properly, and look for inspiration on how this is handled in well established codes that deals with motion, such as game engines. 

- **No explicit separation between steady and dynamic simulations.** The steady-state calls of the
  complete sail model (`simulate_steady_state_condition*`) assume a model without dynamic effects
  (dynamic wake, added mass, dynamic stall). From step 8 of the motion rework they bypass the
  kinematics tracker, but on a model with dynamics they still step the wake, reset the dynamic
  stall models, and leave the controller output in the model. Decided (2026-12-08) to handle this
  in a separate update after the motion rework: make the separation between steady and dynamic
  simulations explicit.

- **Limited and awkward use of the symmetry plane**. Right now, a symmetry plane can be used, but in a very limited sense. It can only be applied to one of the main coordinate axis, and only in a global coordinate system. This is typically fine if the point of the symmetry plane is to model e.g. an ocean surface. However, there is also scenarios where the main effect of the symmetry plane comes from the deck of the ship, which should mean that the symmetry plane follows the motion of the wings. Planned fix: reimplement the symmetry plane logic to handle more "general planes" (arbitrary direction and location), and also add in an option to let the plane move with the wings, if the user wants this to happen. A separate plan is expected for this.

  Current behaviour (after the motion rework), to keep in mind for that plan:
  - `SymmetryCondition` (`NoSymmetry`, `X`, `Y`, `Z`, in
    `lifting_line/singularity_elements/symmetry_condition.rs`) is a setting of the wake
    (`QuasiSteadyWakeSettings` and `DynamicWakeBuilder`, also the panel wake of the actuator line
    correction). The plane goes through the origin of the world frame, normal to the given axis.
  - It is **only** used for the method of images when the induced velocities are computed (the
    quasi-steady wake, the dynamic wake and the frozen wake). Nothing else in the library knows
    about it.
  - The world frame is the reference frame, which moves with the reference frame velocity `U_ref`
    relative to the ground. The plane is therefore fixed in the reference frame, not to the ground
    and not to the body: a `U_ref` with a component normal to the plane moves the plane through
    the air, and a pose (heave, roll, pitch) moves the wings relative to the plane, so the plane
    acts as a water surface for the pose, but not as a deck that follows the ship.
  - **No checks of the motion against the plane**: a `U_ref` normal to the plane, wings that are
    moved through the plane by the pose, and dynamic wake points that are convected through it are
    all accepted silently. Correct use is up to the user. (During the motion rework, an error for
    a `U_ref` with a component normal to the plane and a check in the complete sail model builder
    that the plane is normal to the wind `up_direction` were added; both were removed again
    before the release, 2026-12-18, as they only covered one of the cases and pushed the
    restriction into other parts of the code, e.g., the panics in the complete sail model.)
  - The complete sail model moves the ship horizontally (the ship direction is the horizontal part
    of the body `thrust_direction`), which is along a `Z` plane with the default `up_direction`,
    but not along an `X` or `Y` plane in general.
  - The dynamic FMU uses only the horizontal part of `R (u, v, w)` as `U_ref`, so the world frame
    never moves vertically relative to a `Z` plane, while the `heave` input (along the
    `up_direction`, since 1g part 5 of `simulation_mode.md`, 2026-12-18) moves the wings vertically
    relative to it, and roll and pitch rotate them relative to it, as for a water surface. A
    symmetry plane at a deck that moves with the ship is not possible with the FMU.
  - Whether a wing end stands on the plane is given separately by the user, with
    `non_zero_circulation_at_ends` in the wing builder (used by the circulation corrections), and
    is not linked to the symmetry condition.

## Actuator line

- **Body-fixed output coordinate system.** The actuator line simulations are currently always run
  with the output in the global coordinate system. With `output_coordinate_system: Body` and a
  rotated model, the projected forces would be in the body-fixed frame, while the CFD grid is
  global: `ActuatorLine::update_sectional_forces_to_project` computes the circulatory forces from
  `simulation_result.force_input.velocity`, and takes the drag from
  `simulation_result.sectional_forces`, which both follow the output coordinate system. With the
  default `realign_sectional_forces = true`, only the magnitude is used, but with
  `realign_sectional_forces = false` or `project_sectional_drag = true`, body-fixed vectors are
  projected directly. Fix idea: always compute the projected forces from the global velocity and
  the global span lines, independent of the output coordinate system.

## Controller

- **A proper evaluation of the controller is needed.** The controller has grown messy with the
  motion rework (step 8 moves it to the body frame, with a freestream-based path that uses
  `motion_preview` and the inflow corrections, and a result-based path that uses the body-frame
  felt velocity; see "Step 8 decisions", item 6, in `motion_rework.md`). Decided (2026-12-08) that
  the user will go over the whole controller again in a later update: the input paths
  (freestream vs results), the conventions (the sign of the apparent wind direction, below), the
  moving average and effective angle of attack (below), and the API. Not part of the motion
  rework.

- **Freestream-based updates omit rigid-body sail motion.** In
  `stormbird/src/lifting_line/complete_sail_model/mod.rs`,
  `apply_controller_based_on_freestream` passes freestream directly to
  `ControllerInput::new_from_velocity`, without subtracting sail-motion velocity. The controller
  can therefore use different speeds and directions from those experienced by the solver, giving
  incorrect wing-angle commands and velocity-dependent internal-state conversions. For example,
  wind `(0, -8, 0)` and sail translation velocity `(-6, 0, 0)` give a measured speed of 8 m/s rather
  than the felt speed of 10 m/s. Identified by code inspection. This affects the freestream and
  wind-condition controller APIs; the normal result-based controller update in the FMU avoids
  this path. Fix idea: convert the freestream at the control points to felt velocity before
  constructing controller inputs, consistently with the solver.

- **Sign of the apparent wind direction.** The controller measures the apparent wind direction
  around the span direction of each wing, while the wind environment (and the inflow corrections)
  measure it around the `wind_rotation_axis`. With the default wind environment and sails built
  from the bottom up, the two have opposite signs: a wind from starboard is negative in the
  controller. Set points that are mirrored between the two sides are not affected. Documented in
  the book (`utils/control_system.md`, "Sign of the apparent wind direction") and in the doc
  comment of `ControllerSetPoints::apparent_wind_directions_data`. A fix changes the meaning of
  set points that are not mirrored, including the sign of the default rotor sail set points in
  stormbird_setup (`default_sails/rotor_sails.py`), which are currently given with the controller
  convention: spin ratio -3 for negative directions, i.e., wind from starboard.
- **Moving average together with the effective angle of attack.** With
  `use_effective_angle_of_attack = true`, the controller adds the full error in the angle of attack
  to the local wing angle in each update, i.e., an integrator with a gain of one. With a
  `moving_average_window_size` of 5 or more, and `time_steps_between_updates = 1`, the averaged
  input lags so much that the loop becomes unstable, even when the angle of attack responds
  directly to the wing angle (spectral radius of the closed loop above one for windows of 5 or
  more). It is stable when `time_steps_between_updates` is at least the window size, as the
  window then only contains inputs after the last change. Fix ideas: a gain below one for the
  effective angle of attack, or a warning or error for the unstable combinations.
