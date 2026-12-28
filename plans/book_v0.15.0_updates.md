# Book updates for version 0.15.0

Status legend: `[x]` done, `[~]` in progress, `[ ]` not started.

**Purpose.** This document collects the updates that the book (`book/src/`) needs because of
the changes in version 0.15.0, so that none of them is forgotten. It is a **tracking list, not a
plan**: how the book is updated (structure, scope, rewrites versus small edits) is decided by the
user when the work starts, and this document is then extended with those decisions.

**Way of working (decided by the user, 2026-12-28).** The book is updated together with the user,
one page at a time: the user names the page, it is updated, and the user reads it over (and may
edit it) before the next page. Parts of the book are outdated in the meantime. Small errors that
are found on a page are fixed when that page is updated. Items are marked here when they are done,
with a short note of where they ended up.

**Code examples in Python and Rust (decided 2026-12-28, tried on `coordinate_systems_and_motion.md` first).**
Examples that exist in both languages are wrapped in `<div class="code-tabs">` (with an empty line
after the opening tag and before the closing tag), so that only one language is shown, with
buttons to switch. The script is `book/code_tabs.js` (registered as `additional-js` in
`book/book.toml`) and the style is in `book/custom.css`. The chosen language is shared by all
examples and stored in the browser. Rust examples use `rust,noplayground`, as they can not run on
the Rust playground. Whether to use the pattern on other pages is decided later.

**The book is updated last**, after the other plans (`motion_rework.md`, `simulation_mode.md`) and
the other changes of 0.15.0 are done. Until then, new items are added here whenever a change makes
the book out of date, instead of being written into the other plans. The sources of truth for the
new behaviour are the code, the change logs (`## 0.15.0 - unreleased` and `## 0.6.0 - unreleased`
entries) and the README files of the interfaces, which are kept up to date with the code.

Each item names its source: **MR** is `plans/motion_rework.md` (step number), **SM** is
`plans/simulation_mode.md` (step number), **SP** is `plans/symmetry_plane.md` (step number).

## General, across chapters

- [x] New names of the types and functions per simulation mode, in all examples and text (SM 1–2):
  Rust `CompleteSailModel<Steady>` / `<Dynamic>` and `Simulation<Steady>` / `<Dynamic>` with
  `build::<M>()`; Python `CompleteSailModelSteady` / `CompleteSailModelDynamic` and
  `SimulationSteady` / `SimulationDynamic`; C `CompleteSailModelSteady*` / `CompleteSailModelDynamic*`
  and `LiftingLineSimulationSteady*` / `LiftingLineSimulationDynamic*` with the function prefixes
  per mode. The old names (`CompleteSailModel`, `Simulation`, `simulate_steady_state_condition*`,
  `do_steady_state_step`, `steady_mode`) are gone.
  - Done 2026-12-28: a grep of the book finds no old names.
- [x] A description of the two simulation modes (SM 0–4): what `Steady` and `Dynamic` mean, which
  structures have a mode (complete sail model, simulation, controller), which stay mode-free (line
  force model, wind environment, solvers, wakes, actuator line), that settings are allowed and
  unused in a mode where they do not matter, and the one exception (a dynamic wake in the steady
  mode is an error). Where in the book this goes is to be decided.
  - Done 2026-12-28: the new section "Which structures have a mode" in `lifting_line/simulation_overview.md` (simulation, complete sail model, controller; the mode-free structures and builders; settings allowed and unused; the dynamic wake exception; the actuator line has no mode). The complete sail model and the controller pages describe their modes.
  - Started: `coordinate_systems_and_motion.md` has a short section ("Simulation modes and motion") on how the
    mode decides the motion input (`set_pose`/`solve` against `set_motion`/`do_step`) and on the
    type-state pattern, with examples in both languages. The full description is still missing.
  - 2026-12-28: `lifting_line/simulation_overview.md` now describes the two modes for the
    lifting line simulation (the dynamic wake in the steady mode is an error). Still missing: the
    other structures with a mode (complete sail model, controller), and the mode-free ones.
- [x] Frames and motion (MR, design sections): the world frame (possibly moving with the reference
  frame velocity `U_ref`) and the body frame, the pose as the only bridge, results always in the
  body frame with moments about the body origin, and `to_world()` for the world frame.
  - Done in `lifting_line/coordinate_systems_and_motion.md` "Coordinate systems and motion"
    (renamed from `line_model/move_line_models.md`, and moved to the lifting line part on
    2026-12-28, as it builds on the lifting line simulation; links from other pages updated): the two frames, the pose and the
    rotation types, results in the body frame and `to_world()`, the typed frames in Rust, the felt
    velocity, and the reference frame velocity.
- [x] Remove `output_coordinate_system`, `CoordinateSystem` and the `Global`/`Body` output choice
  everywhere (MR 6).
  - Done 2026-12-28: a grep of the book finds no uses.
- [x] Remove the `RigidBodyMotion` struct and the `rigid_body_motion` field everywhere (MR 4, 9).
  - Done 2026-12-28: a grep of the book finds no uses.
- [x] The `SpatialVector` Euler-angle rotation functions are removed from stormath; rotations use
  the `rotation` and `frame` modules (MR 9).
  - Done 2026-12-28: a grep of the book finds no uses.
- [x] The result JSON format: `motion` (pose as a quaternion with the Euler angles, body
  velocities, reference frame velocity, consistency residual, wing angle rates) instead of
  `rigid_body_motion`; no `coordinate_system` tags; `dynamic_stall_states` in the force input
  (MR 4, 6, 7; SM 4).
  - Done 2026-12-28: `force_calculations.md` shows `motion` in the result and `dynamic_stall_states` in the force input (left out of the JSON when empty), with no `coordinate_system`.

## Different versions (`different_versions/`)

- [x] `versions_intro.md` (line 7): names the single `StormbirdLiftingLine` FMU; now two FMUs
  (SM 1e–1f). Done 2026-12-28.
- [x] `io_overview.md`: check against the new motion input and the body-frame results (MR, common
  chapter). Checked 2026-12-28: nothing about motion or frames on the page; the example JSON is
  still valid.
- [x] `python_interface.md` (MR 4–8, SM 1b, 2):
  - Done 2026-12-28: a new section "Modules and classes" (a table of the modules, the classes per mode, the main methods per mode, the results in the body frame with `to_world`, `motion` and `time`, quaternions as `[w, x, y, z]`, `LineForceModel` taking world axes), and the Rust equivalent of the `stormbird_setup` VaryingFoil example in tabs (checked by compiling it). `set_inflow_corrections` does not exist in pystormbird; the corrections are a standalone `InflowCorrections` class, see the inflow corrections chapter.
  - the class names per mode (see General);
  - `SimulationDynamic.set_motion(translation, rotation, body_velocity=..., velocity_linear,
    velocity_angular, velocity_in_body_frame, reference_frame_velocity)` replaces the seven
    motion setters; `reference_frame_velocity` property; `restart()`;
  - `SimulationSteady.set_pose` and `solve(freestream, reference_frame_velocity=...)`;
  - `reset_previous_circulation_strength` is removed;
  - `SimulationResult.to_world()`; results in the body frame;
  - `SimulationResult.motion` (the new `AppliedMotion` class: pose, body velocities, reference
    frame velocity, consistency residual, wing angle rates) and `SimulationResult.time` (MR 11);
  - `set_motion` on the dynamic complete sail model, `ship_speed` arguments,
    `reference_frame_velocity_from_ship_speed`, the `_with_reference_frame_velocity` steady
    methods (replace `_with_ship_velocity_vector`), and `Simulation*.set_inflow_corrections`;
  - `LineForceModel.angles_of_attack` and `circulation_strength` take world axes.
- [x] `c_interface.md` (MR 4–8, SM 1c, 2): the same changes for C: the opaque types and prefixes
  per mode, `lifting_line_simulation_dynamic_set_motion` with the `STORMBIRD_BODY_VELOCITY_*`
  constants, `..._restart`, `..._has_dynamic_wake` (dynamic only), the steady `set_pose` and
  `solve`, `simulation_result_to_world`, the `simulation_result_motion_*` functions (MR 11),
  `complete_sail_model_dynamic_set_motion`, and the removed
  `_with_ship_velocity_vector` and `reset_previous_circulation_strength` functions. The cstormbird
  README is up to date and can be used as the source.
  - Done 2026-12-28: a list of the main functions per type (steady `set_pose`/`solve`, dynamic `set_motion` with the `STORMBIRD_BODY_VELOCITY_*` constants, `restart`, `has_dynamic_wake`, the symmetry functions, the dynamic complete sail model `set_motion`), and the results with `simulation_result_to_world` and the `simulation_result_motion_*` functions. The full list stays in the README.
  - 2026-12-28: the entry points are the four types per mode, and the example uses the steady
    complete sail model. The page links to the README for the full list of functions, so the rest
    is only needed if the page should list more.
- [x] `fmu_version.md` (MR 11, SM 1e–1g; the FMU READMEs and change logs are the source): rewrite
  for two FMUs. Done 2026-12-28: a table of the two FMUs, the shared setup, parameters and
  outputs, then a section for each FMU (the dynamic one with the motion inputs, the horizontal and
  vertical split, the debug outputs, the quaternion filter, the time steps and `time_model_scale`),
  the shared error codes, and a short note on what changed for setups from before 0.15.0. The
  SUMMARY title is now "Functional Mockup Units". The items below:
  - `stormbird_lifting_line_steady` (`StormbirdLiftingLineSteady.fmu`): `ship_speed` and
    `rotation_x/y/z` inputs, `optimize_loading`, body-frame outputs, no time-domain parameters;
  - `stormbird_lifting_line_dynamic` (`StormbirdLiftingLineDynamic.fmu`): `rotation_x/y/z`,
    `heave` (along the `up_direction` of the wind environment, in world axes, positive up),
    `velocity_surge/sway/heave` (u, v, w in body axes) and `angular_velocity_roll/pitch/yaw`
    (p, q, r in body axes, not Euler angle rates), always used as given velocities; the
    horizontal part of `R (u, v, w)` is the reference frame velocity; the debug outputs
    `calculated_motion_velocity_linear/angular_*` (finite differences, body axes) and
    `motion_consistency_residual_linear/angular`; the angular outputs follow `angles_in_degrees`;
    quaternion averaging in the input filter (also the heave); body-frame outputs; the dynamic
    solver defaults;
  - removed: `steady_state`, `steady_state_optimize_loading`, `use_motion_velocity`,
    `motion_velocity_in_body_fixed_frame`, `use_motion_velocity_linear_as_freestream`, the
    translation inputs, and the `Global` outputs (a breaking change for setups that used them);
  - the Python classes `LiftingLineSteadyFmuParameters` and `LiftingLineDynamicFmuParameters`;
  - the links to the source folders point to the new crates.
- [x] `cfd_solvers.md`: check against MR 10 (fixed pose from the builder, no motion). Checked
  2026-12-28: nothing to change; the fixed pose is described in `actuator_line/simulation_overview.md`.

## Line model (`line_model/`)

- [x] `line_model_intro.md`: the struct listing (`rigid_body_motion`, `output_coordinate_system`,
  the `*_local`/`*_global` fields; now `reference_span_lines`, `reference_chord_vectors`,
  `wing_rotation_axes`, `body_geometry`, `world_geometry`, `pose`, `rotation_type`,
  `dynamic_stall_parameters`, `inflow_corrections`) (MR 3, 4, 6, 9; SM 4). Done 2026-12-28, with a
  short note on the body and world geometry (`inflow_corrections` is no longer in the line force
  model, after the inflow corrections rework).
- [x] `building_line_model.md` (done 2026-12-28):
  - the `rotation_axis` field of the wing builder (point and direction, default from the first
    span line; an axis far from the wing is allowed) (MR 3, 7);
  - `output_coordinate_system` and `Global`/`Body` are removed (MR 6);
  - the initial pose (translation, rotation, `rotation_type`) stays in the builder;
  - dynamic stall (around line 86): allowed and unused in the steady mode, and used with both wake
    types in the dynamic mode (SM 4).
- [x] `circulation_strength.md` (around line 49, done 2026-12-28): the force coefficients after the solve take the
  evaluated dynamic stall inputs, and the state is an explicit argument (SM 4).
- [x] `move_line_models.md` — **rewrite** (MR 3, 4, 7, 9; SM 4, 1g). Done 2026-12-28, as
  "Coordinate systems and motion", in the renamed file `coordinate_systems_and_motion.md`, with all the points below. The `SectionalForcesInput` listing
  was moved out of the page (see `force_calculations.md`).
  The internal state section ("Update the internal state") was moved out on 2026-12-28 to the new
  page `line_model/internal_states.md` "Internal states", which links to the motion chapter; the
  local wing angles stay in the motion chapter. The links to `#update-the-internal-state` now go
  to the new page.
  - the removed setters (`set_translation_and_rotation_with_finite_difference_for_the_velocity`,
    `set_translation_only`, `set_rotation_only`, `set_velocity_linear/_angular` with
    `in_body_fixed_frame`) and `RigidBodyMotion`; now `MotionInput` (pose, `BodyVelocityInput`
    `Static` / `FiniteDifference` / `Given`, persistent reference frame velocity) with `set_motion`
    on the dynamic simulation, consumed by the next time step;
  - what happens without `set_motion` in a step (no motion relative to the reference frame);
    repeated calls replace each other;
  - the first `FiniteDifference` step is taken against the builder pose, so a first pose far from
    it gives a large velocity; use the builder pose or one `Static` step first;
  - the reference frame velocity: why it exists (wake convection), the definitions, constant ship
    velocity through the builder value only, and the most likely user error (ship velocity as body
    velocity without `U_ref`);
  - the motion consistency residual: definition, units, only for `Given` input, how to use it;
  - `chord_vectors_local`/`_global` and the axis of the first span line; now the stored wing
    rotation axis, and the wing angle rotates the whole wing (span lines, control points, chords)
    around it;
  - the wing angle rate (finite difference, unwrapped across ±π) and its velocity in the felt
    velocity; the spikes for wings that are not straight when the controller has no rate limit
    (MR, risk 4);
  - the FMU paragraph (around line 44): `motion_velocity_in_body_fixed_frame` is removed, the
    inputs are always body-fixed;
  - the force input also holds the evaluated dynamic stall states (around line 42).
- [x] `force_calculations.md` (MR 4–6, 9):
  - Done 2026-12-28: the new section "Input to the force calculations" (the `SectionalForcesInput` listing and each field, in body axes), the flow acceleration (world-axes history, second-order backward difference for non-uniform steps, rotated to body axes, zero in the first two steps, after a restart and in the steady mode), the chord projected into the section plane with the full chord in the reference mass, the limitations of the added mass model, the gyroscopic moment from the body angular velocity only, and the moments about the body origin.
  - 2026-12-28: the `SimulationResult` listing has `motion`, the results are said to be in the body
    frame with `to_world`, and `coordinate_system` is removed from `SectionalForces`. The rest below
    is still open.
  - the `SectionalForcesInput` listing and its explanation (velocity, acceleration,
    `section_models_internal_state`, `amount_of_stall`) were on the old `move_line_models.md`
    page, and were removed from it in the rewrite. They belong here, with the current struct
    (`dynamic_stall_states`, no `coordinate_system`), and the velocity and acceleration as the
    total felt values in body axes;
  - forces always in the body frame, moments about the body origin; `to_world()` for world-frame
    values (moments about the world origin);
  - the `coordinate_system` field of `SectionalForces` is removed;
  - added mass: the flow acceleration (definition A: the history of the total felt velocity in
    world axes, second-order backward difference for non-uniform time steps, rotated to body
    axes); the split uses the chord projected into the section plane, and the reference mass the
    length of the full chord vector;
  - the limitations of the added-mass model (rotation coupling terms for foils, Froude–Krylov
    term, rotation not around the span), if they are to be in the book;
  - gyroscopic moments use the body angular velocity only, around the span direction.

## Sectional models (`sectional_models/`)

- [x] `dynamic_stall.md` (SM 4, done 2026-12-28; also notes that the quasi-steady wake gives no lag
  in the circulatory lift):
  - "Usage": dynamic stall with quasi-steady settings is no longer an error (used in the dynamic
    mode with both wake types, allowed and unused in the steady mode);
  - "Internal state and time stepping": `DynamicStallParameters` in the line force model and one
    `DynamicStallState` per model, owned by `Simulation<Dynamic>` and the `ActuatorLine`; the
    states are evaluated once in the force input (`SectionalForcesInput::dynamic_stall_states`)
    and committed from there; no reset in the steady functions (a steady simulation has no
    state); `DynamicStallModel::deficiency_function` is now
    `DynamicStallParameters::deficiency_function`.

## Lifting line simulations (`lifting_line/`)

- [x] `simulation_overview.md` (MR 4–5, SM 2):
  - `Simulation<M>`: the steady `set_pose` and `solve` (no time, no history, the same input gives
    the same result), and the dynamic `set_motion`, `do_step`, `restart`;
  - the steady mode only has the quasi-steady wake; a converged dynamic wake is found by time
    stepping in the dynamic mode;
  - the step ordering in `do_step` (motion, world snapshot, wake, frozen wake rotated to body
    axes, solve, forces);
  - no previous circulation in the steady mode.
  - Done 2026-12-28: the two modes (what each keeps or not, the mode-and-wake table, the
    methods per mode), the builder with `reference_frame_velocity`, the settings with the
    optional solver and the defaults per mode, `solve` and `do_step` with the step ordering and
    `restart`, all examples in Python and Rust (checked by running them).
- [x] `solver.md` (MR 5, SM 2e):
  - Done 2026-12-28: a paragraph saying that the solvers work in the body frame.
  - 2026-12-28: `SolverBuilder` / `IterativeBuilder` with the defaults per mode, the damping limit
    as advice, and `use_raw_circulation_during_iterations` for both wakes. Still open: that the
    solvers work in the body frame (not mentioned on the page).
  - the solvers work in the body frame;
  - one `SolverBuilder` / `IterativeBuilder` (replace `QuasiSteadySolverBuilder`,
    `QuasiSteadyIterativeBuilder` and the serialized `Solver`), with defaults per mode: default
    solver `Linearized` (steady) / `Iterative` (dynamic); `max_iterations_per_time_step` 1000 / 20;
    `damping_factor` 0.04 / 0.05; `start_with_linearized_solution` true / false;
    `use_raw_circulation_during_iterations` also with the quasi-steady wake;
  - the convergence limit of the damping factor against the strip width relative to the chord
    (SM 2, item 38), as advice to users.
- [x] `wake.md` (MR 5):
  - Done 2026-12-28: the update of the wake points (the freestream of the new time step at the old positions, the induced part from the end of the previous step, induced velocities from the fifth time step), and the rewritten "Symmetry condition" section (the `Plane` variant with `SymmetryPlaneFrame`, JSON, Python `SymmetryPlane` and Rust in tabs, `set_symmetry_condition` and `symmetry_plane` in both languages, the method of images for a general plane, the warning that the motion is not checked). Also `complete_sail_model.md` (a general plane is checked at the build pose) and `actuator_line/corrections.md` (the `Plane` variant, the body plane at the builder pose).
  - 2026-12-28: the `WakeData` listing, the wake types per mode, and the wake points moved with the
    freestream minus `U_ref` (also in the first time step). Still open: the details of the update
    below, and the symmetry condition section.
  - the update of the wake points: the freestream part is sampled at the wake point with the
    freestream and `U_ref` of the new time step, the induced part is from the end of the previous
    time step; the `ActualVelocity` option uses the same mix;
  - the wakes stay in the world frame, convected with `u_air − U_ref`;
  - the symmetry plane is fixed in the reference frame, with no checks against the motion (see the
    symmetry plane item in `known_missing_features_and_minor_bugs.md`). **Replaced by SP**, see
    the next item.
  - the "Symmetry condition" section (SP 1–4): the general plane
    (`SymmetryCondition::Plane { point, normal, frame }`, with the axis variants unchanged), the
    plane that follows the body (`frame: Body`), `Simulation::set_symmetry_condition` /
    `symmetry_plane` for planes that change from the outside (e.g. the ground under a moving
    body), the method of images for a general plane, and the remaining lack of checks of the
    motion against the plane. Also `complete_sail_model.md` (the `Plane` variant and the base on
    the plane), `actuator_line/corrections.md` (the `Plane` variant in the correction) and
    `python_interface.md` (the setter, if added in pystormbird).
- [x] `velocity_input.md` (MR, common chapter): the freestream input is the true wind (air
  velocity relative to the ground) at the freestream points; the felt velocity definition;
  `use_motion_velocity_linear_as_freestream` and the ship velocity in the freestream are gone.
  - Done 2026-12-28: merged into `lifting_line/coordinate_systems_and_motion.md` as the section
    "The freestream velocity" (the points, why spatially varying input, a code example in both
    languages). `velocity_input.md` is deleted, and the links from `simulation_overview.md` and
    `wake.md` point to the new section.
- [x] `complete_sail_model.md` (MR 8, SM 1, 3):
  - Done 2026-12-28: rewritten for the two modes (table of methods, creation in Python and Rust),
    the new section "Ship speed and pose" (ship direction from the thrust direction and the pose,
    the ship velocity as the reference frame velocity, `_with_reference_frame_velocity`), the
    steady methods with the steady controller, `set_pose`, the time-domain methods with
    `set_motion` (no reference frame velocity; given velocities are total) and a time loop, the
    builder with `inflow_corrections`, results in the body frame, and "Use in the FMUs" for the
    two FMUs. All examples in Python and Rust, checked by running them. The inflow corrections
    are only mentioned briefly; the details belong to the inflow corrections item below.
  - the steady and dynamic complete sail model and their methods (`simulate`,
    `simulate_optimal`, the `_with_reference_frame_velocity` and `_simple_output` variants,
    `set_pose`; `do_step`, `do_multiple_steps`, `set_motion`, the controller methods);
  - the ship speed as a scalar along the horizontal part of the body `thrust_direction`, as the
    reference frame velocity; `ship_direction`, `reference_frame_velocity_from_ship_speed`;
  - `freestream_velocity(wind_condition, time)` is the true wind only; the corrections and the
    motion are applied in the simulation;
  - removed: the `_with_ship_velocity_vector` methods, `ship_velocity_vector`, the steady-state
    caveats about state that is not restored;
  - `thrust_direction` is a body-frame axis; the loading optimization uses the body force;
  - the FMU description (`freestream_velocity_with_ship_velocity_vector`).

## Actuator line simulations (`actuator_line/`)

- [x] `simulation_overview.md` (MR 10, SM 4; done 2026-12-28 in the new section "Position of the
  wings and results"): the sails are fixed at the pose of the line force
  model builder (which can place them in the CFD domain), no motion; the simulation result is in
  the body frame, the written results and pystormflow's `get_stormbird_simulation_result` are in
  the world frame (`world_simulation_result`); the dynamic stall state is owned by the actuator
  line and committed from the force input of the last result (around line 47).
- [x] `force_projection.md` (MR 10): the projected forces are in the world frame.
  - Done 2026-12-28: a paragraph saying that the projection is done in the world frame, with the forces rotated from the body frame.
- [x] `stormflow.md` (MR 10, done 2026-12-28): the limitation about moving wings: motion is not supported in the
  actuator line at all.
- [x] `openfoam_interface.md`: check (MR 11).
  - Done 2026-12-28: the only change for users is that the written csv and JSON results are in the world frame, with the moments about the case origin; a paragraph says so.

## Other functionalities (`utils/`)

- [x] `wind_environment.md` (MR 8):
  - Done 2026-12-28: the vectors are in the world frame, the defaults, the height above the water plane (clamped at zero) used for both the height variation and the apparent wind direction, the inflow corrections moved to their own chapter (with a note on the pre-0.15 location), and a new "Gusts" section (the three components, `DiscretizedSpectrum` and its formula, uniform in space, only used in the unsteady wind of the dynamic mode, the spectra in `stormbird_setup.wind.gust_spectrums` with `discretize`, the setters in pystormbird and C), with Python and Rust examples (checked by running them).
  - `zero_direction_vector`, `wind_rotation_axis`, `up_direction` and the water plane are
    world-frame quantities that define the wind;
  - the inflow corrections in the body frame: the new fields `reference_direction`,
    `rotation_axis` and `apparent_wind_reference_height` (fixed defaults; setups with a
    non-default `zero_direction_vector` or `wind_rotation_axis` must set them), the apparent wind
    direction per wing interpolated in body height from the control points, the height of the
    lookup in the body frame, and the corrections applied to the translational part of the felt
    velocity;
  - the apparent wind direction uses the height above the water plane.
- [x] `control_system.md` (MR 7, 8; SM 3):
  - Done 2026-12-28: the struct listing uses `ControllerSetPointsBuilder` with the damping factors, a new section on the two modes (`output` / `update`, the order target, damping and rate limits), a new "Damping" section, the apparent wind direction around the rotation axis from the reference chord in body axes, the measurements in body axes, and the bursts and spikes with the link to the wing angle rate section.
  - 2026-12-28: the rate limits, update frequency, start time and moving average are only used in
    the dynamic mode (replaces the old note on quasi-steady simulations). The rest is still open.
  - `Controller<M>` and `ControllerSetPoints<M>`: the steady `output` (no rate limits, filters or
    time), and the dynamic `update`;
  - the new damping factors `local_wing_angle_damping_factor` and
    `wing_internal_state_damping_factor` (both modes, off by default, in (0, 1]), the order
    target → damping → rate limits, and that damping needs more steady controller iterations;
  - the measurements in the body frame, the apparent wind direction around the stored wing
    rotation axis;
  - the rate limit and the wing angle rates: with `time_steps_between_updates = N > 1`, the change
    of N time steps is applied in one step (bursts), and the spikes for wings that are not
    straight without a rate limit (MR, risk 4).

## Found later

Items that are found after this document was written are added here, or under their chapter.

- [x] `lifting_line_intro.md`: a short paragraph on the two simulation modes, next to the two wake
  types (2026-12-28).
- [x] `actuator_line/corrections.md`: the first wake points of the lifting line correction no longer
  mention removing the motion of the wing, as the actuator line has no motion (2026-12-28).
- [x] `lifting_line/velocity_input.md` (2026-12-28): the velocity input for wings at rest relative to
  a frame with a constant velocity is a chapter of its own again, before the coordinate systems and
  motion chapter: where the wings are (a short intro to the frames and the pose), the freestream
  velocity (moved from the motion chapter), the felt velocity `Rᵀ(u_air − U_ref)`, and the
  reference frame velocity in the steady mode (an argument to `solve`, examples in both languages,
  checked by running them) and in the dynamic mode (the builder field, which is only used there),
  and the velocity relative to the body as input. The motion chapter keeps the general felt
  velocity (with a note on how it reduces to the steady case) and a section "The reference frame
  velocity with motion"; the links from other pages point to the new chapter.
- [x] Local wing angles (2026-12-28): the description (rotation axis, what is rotated, setting the
  angles, the initial angles in the line force model builder, reading them) is moved to the
  section "Local wing angles" in `line_model/internal_states.md`, as they are a control variable
  like the internal state. The motion chapter keeps a short section "Local wing angles and motion"
  (the term in the felt velocity, the geometry applied at once) with the wing angle rate details.
- [x] Reference frame velocity as an argument to `do_step` (MR, "Revision: reference frame velocity
  as an argument to `do_step`", 2026-12-28): no longer in the motion input or the simulation
  builder, and not kept between the time steps. Updated `velocity_input.md` (the dynamic mode with
  a `do_step` example in both languages, instead of the builder field), `coordinate_systems_and_motion.md`
  (the `MotionInput` struct, the Python `set_motion`, "When the motion is applied", and all
  examples), `simulation_overview.md` (the builder fields, the method table and the `do_step`
  signatures and example), `complete_sail_model.md`, `utils/inflow_corrections.md`
  (`motion_preview`), `different_versions/c_interface.md` and `python_interface.md`. Done together
  with the code, on the user's request, not reviewed page by page yet.

- [x] Inflow corrections rework (IC, `plans/inflow_corrections_rework.md`): the corrections are a
  standalone structure in their own module (no longer in the wind environment or the line force
  model), a smooth 3D correction of the velocity field that also acts on the wake points, with a
  pose that can follow the ship, and a new JSON location in the complete sail model. Replaces
  the inflow-correction part of the `wind_environment.md` item above; probably a chapter of its
  own. Check the final design in the plan and the change logs when the book is updated. Also:
  the Python classes moved to `stormbird_setup.inflow_corrections` (incl. the force tuner, whose
  example in `wind_environment.md` imports from `stormbird_setup.wind`), the Wendland weight, the
  `width` defaulting to two chords (capped at the sail spacing) and the check that it is not larger
  than the sail spacing in `CompleteSailModelBuilder`, and the new `pystormbird.inflow_corrections`.
  - Done 2026-12-28: the new chapter `utils/inflow_corrections.md` (in SUMMARY after the wind environment): the builder and tables, frame and motion with the correction formula, the apparent wind direction of each sail, the Wendland weight and the width (default and check in stormbird_setup), setup in Python and Rust (checked by running them), use without the complete sail model with pystormbird, and the two tuning approaches with the imports from `stormbird_setup.inflow_corrections`. Links from the complete sail model, the actuator line intro and the controller page.
