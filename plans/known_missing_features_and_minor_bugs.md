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

- **Stale-velocity convergence test in the circulation-strength update.** In
  `stormbird/src/lifting_line/solvers/iterative.rs`, `update_circulation_strength` updates the
  circulation before calculating the residual, but uses velocities and angles calculated from the
  old circulation. With `damping_factor = 1`, the residual can be zero by construction, and the
  solver falsely converges after one iteration. Reproduced with a reported residual of zero while
  recomputing the velocity from the returned circulation gave a residual of about 0.2124. The
  returned circulation and velocity also belong to different iteration states. Fix idea: evaluate
  convergence and final output velocities consistently with the returned circulation.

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

- **Limitations of the added-mass model.** The added-mass force on each line element is
  `F = m_ref (C_n a_n + C_c a_c)`, where `a` is the time derivative of the total felt velocity at
  the control point, following the moving section and in world axes, rotated to body axes and
  projected onto the section plane ("definition A" in `motion_rework.md`). This is exact compared
  with the Kirchhoff equations for a 2D body in potential flow when the added mass is equal in all
  directions (`C_n = C_c`, e.g., rotor sails), for any motion, and for all sections in pure
  translation. The limitations are physical, not frame errors:
  - for foils (`C_c ≈ 0`) that rotate, the coupling terms between rotation and velocity are
    missing; e.g., a foil pitching in a steady flow, where Theodorsen gives a non-circulatory
    normal force `≈ π ρ b² U α̇` (b = half chord), gets zero;
  - the felt acceleration includes gusts and changes in the induced velocities, but for an
    accelerating fluid there is no Froude–Krylov term (`ρ · volume · a_fluid`), which is negligible
    for thin foils, but of the same size as the added mass for cylinders;
  - strip theory does not give a unique answer for rotation components that are not around the
    span (e.g., a roll axis that is not parallel to the span); the model handles these through the
    felt acceleration of the control point.

  The forces are small in air in most cases (rough estimate: `m_ref ≈ 700 kg` for a wing with 5 m
  chord and 30 m span, i.e., about 0.7 kN per m/s², against lift forces of 10–50 kN), and the model
  is off by default, but they can matter for rotor sails and large motions, e.g., in hybrid tests.
  Fix idea: a full Kirchhoff strip form with the rotation around the span, the Froude–Krylov term
  for fluid acceleration, and possibly the Munk moment, which needs its own decisions on reference
  points and validation, e.g., against Theodorsen. New physics, so a separate plan.

- **Limited and awkward use of the symmetry plane**. Right now, a symmetry plane can be used, but in a very limited sense. It can only be applied to one of the main coordinate axis, and only in a global coordinate system. This is typically fine if the point of the symmetry plane is to model e.g. an ocean surface. However, there is also scenarios where the main effect of the symmetry plane comes from the deck of the ship, which should mean that the symmetry plane follows the motion of the wings. Planned fix: reimplement the symmetry plane logic to handle more "general planes" (arbitrary direction and location), and also add in an option to let the plane move with the wings, if the user wants this to happen. A separate plan is expected for this. **Planned in `symmetry_plane.md`** (2026-12-27).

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

## Controller

- **A proper evaluation of the controller is needed.** The controller has grown messy with the
  motion rework (step 8 moves it to the body frame, with a freestream-based path that uses
  `motion_preview` and the inflow corrections, and a result-based path that uses the body-frame
  felt velocity; see "Step 8 decisions", item 6, in `motion_rework.md`). Decided (2026-12-08) that
  the user will go over the whole controller again in a later update: the input paths
  (freestream vs results), the conventions (the sign of the apparent wind direction, below), the
  moving average and effective angle of attack (below), and the API. Not part of the motion
  rework.

- **Sign of the apparent wind direction.** The controller measures the apparent wind direction
  around the stored rotation axis of each wing (by default the direction of its first span line),
  while the wind environment measures it around the `wind_rotation_axis`, and the inflow
  corrections around their own `rotation_axis` (default `(0, 0, −1)`, the same as the default
  `wind_rotation_axis`). With the default wind environment and sails built
  from the bottom up, the two have opposite signs: a wind from starboard is negative in the
  controller. Set points that are mirrored between the two sides are not affected. Documented in
  the book (`utils/control_system.md`, "Sign of the apparent wind direction") and in the doc
  comment of `ControllerSetPoints::apparent_wind_directions_data`. A fix changes the meaning of
  set points that are not mirrored, including the sign of the default rotor sail set points in
  stormbird_setup (`default_sails/rotor_sails.py`), which are currently given with the controller
  convention: spin ratio -3 for negative directions, i.e., wind from starboard.
- **Controller measurements from the result include the wing's own rotation velocity.** The
  result helpers `felt_velocity_minus_rotational_motion` and
  `felt_input_velocity_minus_rotational_motion` (in `common_utils/results/simulation.rs`), used by
  the result-based controller path, remove the velocity from the rotation of the body
  (`ω × x`), but not the velocity from the rotation of each wing relative to the body
  (`ω_k a_k × (x − p_k)`, from the wing angle rates). The term is only non-zero at the control
  points when a wing is not straight, or when its rotation axis is away from the span line, and only
  in a time step after the wing angle changed. Then the measured apparent wind direction and angle
  of attack include a small error from the wing's own rotation. The freestream-based controller
  path is not affected; the result-based path is the one the FMU uses. Found in step 7 of
  `motion_rework.md`. Planned fix: remove the wing angle term in the helpers too, using
  `motion.wing_angle_rates` and the wing rotation axes, with a test with a bent wing.
- **Moving average together with the effective angle of attack.** With
  `use_effective_angle_of_attack = true`, the controller adds the full error in the angle of attack
  to the local wing angle in each update, i.e., an integrator with a gain of one. With a
  `moving_average_window_size` of 5 or more, and `time_steps_between_updates = 1`, the averaged
  input lags so much that the loop becomes unstable, even when the angle of attack responds
  directly to the wing angle (spectral radius of the closed loop above one for windows of 5 or
  more). It is stable when `time_steps_between_updates` is at least the window size, as the
  window then only contains inputs after the last change. Fix ideas: a gain below one for the
  effective angle of attack, or a warning or error for the unstable combinations.
