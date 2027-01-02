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

- **The default damping factor of the iterative solver does not depend on the discretisation.**
  The iterations only converge for a damping factor below a limit that decreases with the width of
  the strips relative to the chord. A scan in the time domain (20 iterations per time step, 200
  time steps, both wakes) gave, for damping factors 0.05 / 0.1 / 0.15 / 0.25: all converge down to
  a strip width of about 0.3 chords; 0.25 diverges at 0.16 (aspect ratio 5, 32 strips) and 0.125
  (aspect ratio 2, 16 strips); 0.1 and 0.15 diverge at 0.08 and 0.06; and all four diverge at 0.03
  (aspect ratio 2, 64 strips). The defaults (0.04 in the steady mode and 0.05 in the dynamic mode,
  since 0.15.0) are therefore chosen to be safe for fine discretisations, at the cost of more
  iterations for coarse ones. Fix idea: a default damping factor that depends on the smallest
  strip width relative to the chord, fitted to a scan like the one above. Documented in the
  change log of 0.15.0 (the note on the new solver defaults).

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
  projected onto the section plane. This is exact compared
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

- **No checks of the motion against the symmetry plane.** General symmetry planes, also planes
  that follow the body or are set from the outside during a simulation, are available since 0.15.0. The method of images assumes that the wings and the wake
  are on one side of the plane, but this is not checked: wings that are moved through the plane by
  the pose, dynamic wake points that are convected through it (e.g., by a `U_ref` with a component
  normal to a world plane), and a plane that is moved or set so that it jumps over existing wake
  points are all accepted silently. Correct use is up to the user. (During the motion rework, an
  error for a `U_ref` with a component normal to the plane and a check in the complete sail model
  builder that the plane is normal to the wind `up_direction` were added; both were removed again
  before the release, 2026-12-18, as they only covered one of the cases and pushed the restriction
  into other parts of the code.) Fix idea: an optional check (warning or error) of the signed
  distance of the control points and the wake points to the plane in each time step, which is
  cheap, as it is one dot product per point. Whether a wing end stands on the plane is still given
  separately by the user, with `non_zero_circulation_at_ends` in the wing builder (the complete
  sail model builder in stormbird_setup detects it from the position).

## Line force model

- **The circulation smoothing assumes equal line lengths.** Found when the line force model was
  checked for equal-length assumptions (0.15.0), and left for later:
  - `CubicPolynomialSmoothing` fits the polynomials over a window of element indices
    (Savitzky–Golay type), which assumes equal spacing along the span. With line elements of
    different lengths, the fit is not a least-squares fit in the spanwise coordinate. Fix idea: a
    local least-squares fit with the actual spanwise positions of the control points (the same
    result as today for equal spacing).
  - `GaussianSmoothing` is a kernel average (Nadaraya–Watson), where each control point has the
    same weight, so regions with many short line elements count more than regions with few long
    ones. Fix idea: weight each point with its line length. This also changes the results for equal
    lengths, as the points inserted at the ends use half the spacing
    (`delta_x_factor_end_insertions = 0.5`), so the end insertions need a weight too. Needs a
    decision on whether the change in results for equal lengths is acceptable.

## Actuator line

- **The projection is not updated when the controller changes the wing angles.** Both CFD
  interfaces compute the cells in the projection region, the dominating line element of each
  cell and the projection weights once, and keep them for the rest of the simulation (OpenFOAM in
  `set_projection_data`, in `interfaces/cfd_interfaces/openfoam/src/projection.C`, together with the
  velocity sampling data; Stormflow in `stormflow/src/actuator_line_interface.rs`). The weights
  depend on the chord vectors, so when the controller of the actuator line changes the local wing
  angles, the forces are still projected with the chord orientation from the start of the
  simulation. `ActuatorLine::update_controller` returns whether the settings changed, but the
  return value is not used: OpenFOAM sets `need_update` to `false` right after the call
  (`actuator_line.C`, with the comment "TODO: figure out how to use this..."), and Stormflow
  ignores it (`_need_update` in `stormflow/src/simulation/mod.rs`). Since 0.15.0, the local wing
  angle rotates the whole wing around its rotation axis, so for wings that are not straight, or
  that rotate around an axis away from the span, the wing also moves, and the cells in the
  projection region can be wrong as well. Cases without a controller, or with straight wings that
  rotate around their own span and a projection that does not depend much on the chord
  direction, are affected little or not at all. Fix idea: recompute the projection (and the
  velocity sampling data in OpenFOAM) when `update_controller` returns `true`, on all processors
  in OpenFOAM (the `reduce` is already there); if that is too expensive for frequent small
  changes, only recompute when the wing angles have changed by more than a tolerance since the
  last projection, or select the candidate cells once with a margin and only update the weights.

## Inflow corrections

- **`InflowCorrectionsSingleDirection.from_simulation_result` double counts the translation of a
  world-frame result.** The function in stormbird_setup
  (`inflow_corrections/inflow_corrections.py`) treats the control points in the result as body
  coordinates: it adds `motion.pose.translation` to each control point when it samples the
  undisturbed wind, and takes the height of each correction as `ctrl_point · up_direction`.
  However, the result files that the actuator line writes (`stormbird_full_results/*.json`, from
  `ActuatorLine::write_results`) are converted with `SimulationResult::to_world()`, which moves the
  control points to world coordinates but keeps the `motion` field unchanged. For an actuator line
  with a non-zero `translation` in the line force model builder, the translation is then added
  twice for the undisturbed wind, and the heights in the corrections are world heights instead of
  body heights. Both give wrong corrections; with zero translation, the result is correct. Found
  when the book was updated for 0.15.0 (not reproduced with a run). Fix ideas: subtract the
  translation from the control points (and rotate back, if the identity-rotation check is ever
  relaxed) when the result is in the world frame, which needs a way to tell a body-frame result
  from a world-frame one, e.g., a field in the written result, or let `write_results` also write
  the body-frame result. A test with a translated actuator line result would cover it.

## Controller

- **A proper evaluation of the controller is needed.** The controller has grown messy with
  the 0.15.0 rework of the motion: it works in the body frame, with a freestream-based path that
  uses `motion_preview` and the inflow corrections, and a result-based path that uses the
  body-frame felt velocity. Decided (2026-12-08) that
  the user will go over the whole controller again in a later update: the input paths
  (freestream vs results), the conventions (the sign of the apparent wind direction, below), the
  moving average and effective angle of attack (below), and the API.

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
  path is not affected; the result-based path is the one the FMU uses. Found during the motion
  rework of 0.15.0. Planned fix: remove the wing angle term in the helpers too, using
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
