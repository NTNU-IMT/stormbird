# Add simulation modes to the functionality

Status legend: `[x]` done, `[~]` in progress, `[ ]` not started.

**Current state** (updated 2026-12-13, at the end of a session, after step 1 was finished with
1e–1g; the working tree is clean, nothing is pushed):

- **Plan:** written with the user (2026-12-08 and 2026-12-09): the typestate pattern, the scope,
  the builders with mode-dependent defaults, the interfaces (including the split into two FMUs)
  and the steps. Revised 2026-12-10: the builders stay mode-independent, and **no setting is
  rejected by the mode** (see [Settings and the mode](#settings-and-the-mode)). Revised
  2026-12-13: **no steady mode for the dynamic wake**; the steady mode only uses the quasi-steady
  wake (see [Step 2 decisions](#step-2-decisions), items 17–23).
- **Done:** step 0 (mode types), step 1 (the API of the complete sail model per mode, and the
  split of the lifting line FMU into a steady and a dynamic FMU, with the FMU part of motion
  rework step 11 as 1g), step 2 (`Simulation<M>`, the solver defaults per mode, and the
  Python and C `Simulation` per mode), step 3 (`Controller<M>` and the damping factors) and step 4
  (the dynamic stall model split into parameters and state, with the state only in the
  structures that step in time). See the decisions and progress sections of each step under
  [Steps](#steps).
- **Commits:** `23c64a1` (step 0), `2901732` (1a part 1), `aea0164` (1a part 2, renames and
  `set_pose` / `set_motion`), `18905e5` (1b and 1c), `f3961e0` (2a and 2b), `c6be8db` (2c),
  `b202566` (2d), `818bed9` and `2a48ed4` (2e), `7ba045f` (interfaces of step 2), `1589dab`
  (step 3), `d3f226c` (step 4), `1b8ae3d` (1e and 1f), `cc60f50`, `8dce8ce` and `ef789bd` (1g
  parts 1–3), `a6bdddc` (1g part 4). 1g part 5 (the rewrite of the motion inputs of the
  dynamic FMU, item 25) is done in the working tree, not committed yet (2026-12-18).

**What does not compile at the moment:** nothing. Since 1e and 1f, the old lifting line FMU is
split into the dynamic FMU, `stormbird_lifting_line_dynamic`, and the steady FMU,
`stormbird_lifting_line_steady`, with the shared crate `stormbird_fmu_common`; all three compile
and pass their tests. Step 1 is done.

**What is left**, in an order chosen by the user:

- **Step 5: the book, change logs and the known-bugs list.** This is the next step. The notes for
  the book collected in each step are listed under step 5 in [Steps](#steps), including the FMU
  chapters after 1e–1g. Settle the scope with the user at the start (see
  [Relation to the motion rework](#relation-to-the-motion-rework): only the chapters that this
  plan changes, or also the parts that are outdated because of the motion rework).
- **Decisions to be reviewed by the user.** Decisions made during the implementation are marked
  "to be reviewed by the user" in the decisions and progress sections. None of them blocks step 5,
  but they should be gone through with the user before the plan is closed: step 1 decisions (the
  lists after 1a part 1 and 1c, items 21 and 24, and the 1b/1c progress notes), step 2 (the lists
  of 2a, 2b and the interfaces), step 3 and step 4. The newest, from 1g, are in item 24.
- Open decisions that are not tied to a step: see [Open decisions](#open-decisions) (the default
  damping factor of the iterative solver, and other mode-dependent defaults).

After this plan, the motion rework continues with its steps 11 (apart from the FMU part, done here
as 1g) and 12 (see
[Relation to the motion rework](#relation-to-the-motion-rework)).

**How the work is done:** collaboratively with the user, one small step (or commit) at a time:
settle the open points of a step with the user before it is implemented, and update this plan as
the work goes. For each step, add a short `### Step N decisions` section (what was settled with
the user, and why) and a `### Step N progress` section (what was done, which tests were run, which
reference cases changed and why), under [Steps](#steps), and update this status and the
checkboxes. Decisions that were made during the implementation, and not by the user, are marked
"to be reviewed by the user". The user commits; commit only when asked.

## Before starting a step

Anyone (person or agent) who starts on a step reads, in this order:

1. This plan, in full, including the decisions and progress of the earlier steps and the
   [Open decisions](#open-decisions).
2. The parts of `plans/motion_rework.md` that this plan builds on (the motion rework is not
   finished, so the code is in its state, not in the state of the book):
   - [One owner of time history](motion_rework.md#one-owner-of-time-history) (the tracker, steady
     mode as a setting, steady-state calls that bypass the tracker),
   - [Step 4 decisions](motion_rework.md#step-4-decisions), item 7 (`steady_mode` in the
     `SimulationBuilder`),
   - [Step 8 decisions](motion_rework.md#step-8-decisions), items 4 and 5 (the API of the complete
     sail model, steady-state calls without dynamic effects), and
     [Step 8 progress](motion_rework.md#step-8-progress) (`do_steady_state_step`, bug 9),
   - the rules for steps, the reference harness and the bug table, as the harness is still used
     to check that this plan does not change results (see
     [Relation to the motion rework](#relation-to-the-motion-rework)).
3. The book chapters of the structures that the step changes (table of contents in
   `book/src/SUMMARY.md`), e.g., `lifting_line/simulation_overview.md`,
   `lifting_line/complete_sail_model.md`, `utils/control_system.md`,
   `sectional_models/dynamic_stall.md`, and the interface chapters under `different_versions/`.
   **The book is outdated** in several places (it describes the code before the motion rework).
   Where the book and the plans disagree, **the plans win**; differences are noted for the book
   update in step 5.
4. The relevant items in `plans/known_missing_features_and_minor_bugs.md`, in particular "No
   explicit separation between steady and dynamic simulations".

**Working practices** (from the motion rework, see "Working practices from step 4" in
[Step 4 progress](motion_rework.md#step-4-progress), and the notes of step 6):

- Never run `cargo test -- --ignored` in the FMU crate for checking: the ignored generator rewrites
  all FMU reference files. Regenerate single cases with `MOTION_REWORK_CASES`, and restore the
  other files with `git checkout`.
- The Python reference is run in a virtual environment outside the repository (see the motion
  rework plan for the commands), and pystormbird must be rebuilt after every Rust change. In step 1
  the venv is `C:/tmp/sb_venv_work/venv` (Python 3.12; recreate it if it is gone). A plain
  `cargo build` of pystormbird does not link on this machine; build the wheel with maturin from
  `interfaces/pystormbird`:
  `PYO3_PYTHON=$PY maturin build --release -i $PY -o C:/tmp/sb_venv_work/wheels`, then
  `pip install --force-reinstall --no-deps <wheel>` (with `$PY` the venv's `python.exe`).
- The `.pyi` stubs are not in the wheel: run `stubtest` with
  `MYPYPATH=<repo>/interfaces/pystormbird`. The `@final` / `__new__` remarks are expected (the
  existing `Simulation` stub has them too).
- cstormbird: `cstormbird.h` is generated by `build.rs` (git-ignored). To check it with gcc in Git
  Bash, prepend `/c/msys64/mingw64/bin:/c/msys64/usr/bin` to `PATH` (otherwise gcc exits with code
  1 and no output).
- The lifting line FMU did not compile from step 1 until 1e; since 1e, the dynamic FMU and the
  shared crate are built and tested in every step (the steady FMU from 1f). pystormbird and cstormbird do not compile from 2a until their `Simulation` is
  updated (check with `cargo check --tests` in each crate).
- The motion rework reference harness (`motion_rework_reference_matches` in the core crate) checks
  that the results do not change. The steady complete sail model cases store the controller
  iteration number as the time of each result, which is why that number is kept as the time of a
  steady result for now (see [Step 2 decisions](#step-2-decisions), item 5).
- When editing files with Python on Windows, use `encoding='utf-8'` and `newline=''`.
- Tests: `cargo test --release` in stormbird (also with `--features parallel`,
  `--features single_precision` and `--features padded_spatial_vectors`), the FMU (both FMUs and
  the shared crate after step 1f), cstormbird, and the build of the other interfaces, as listed in
  the motion rework steps. The notes above about the FMU reference apply to each FMU crate.

## Goal

The stormbird library has functionality that is often used both for steady state and dynamic cases. That is, this is the case for both the lifting line and actuator line version. A challenge right now is that "steady models" and "dynamic models" are not really separated clearly. Rather, dynamic models are the default, but with steady state as a special case that can be used if you know how to set things up correctly. In a few places, there is a few "special functions", such as in the "complete sail model", but this is also in a bit of a messy state. 

The goal with this update is to separate steady state from the dynamic cases a bit more directly. The main idea, for now, is to achieve this using generics and the typestate pattern. That is, the main idea is to introduce generic "empty" types to the different parts of the library that may behave differently in steady vs dynamic simulations, so that the difference in behaviour can be implemented separately, and that correct use of the models are better enforced by the compiler. 

**Motivation from the solver settings.** A steady case and a truly dynamic case *need* different
settings, e.g., for the iterative solver: a steady solve must reach the final solution in one call
(many iterations, low damping), while a time-domain simulation only needs a few iterations per time
step with a higher damping factor, as the solution continues over many time steps. Today, the
defaults only cover the steady case, and it is up to the user to know that a different setup is
needed for a truly dynamic case. An explicit mode makes it possible to have **dynamic defaults next
to the steady defaults**, so that both cases work well without expert knowledge of the settings
(see [Builders and mode-dependent defaults](#builders-and-mode-dependent-defaults)).

## Sketch of the typestate pattern

This section shows how the pattern can work for a generic structure, before it is connected to
concrete structures in stormbird. The code is a small, self-contained example, and has been
compiled and run (Rust 2021 edition) to check that the pattern works as described.

### The two modes

- **`Steady`**: a truly steady case. The result only depends on the current input, and there is no
  time, no time step and no history. Calling the model twice with the same input gives the same
  result.
- **`Dynamic`**: a time-domain simulation, i.e., a sequence of time steps where the state from
  earlier steps may affect the next. This also covers *quasi-steady* time-domain simulations,
  e.g., a quasi-steady wake together with added mass, a controller with rate limits, or gusts. The
  quasi-steady parts are then a choice of model *within* the dynamic mode, not a separate mode.

### The example structure

The example is a coefficient with a first-order time lag, as in the dynamic stall model:

- **Shared:** the parameters (`slope`, `time_constant`) and the static value `slope · input`.
- **Steady only:** `value(input)`, which returns the static value. It takes `&self`, so it can not
  change any state, and there is no time step argument.
- **Dynamic only:** `step(input, time_step)`, which lags the static value towards the input, and
  `reset()`. The history (the previous output) only exists in this mode.

### Building block 1: a sealed mode trait with empty marker types

```rust
mod private { pub trait Sealed {} }

/// The simulation mode. Only implemented by `Steady` and `Dynamic`.
pub trait SimulationMode: private::Sealed + Copy + Clone + Debug + Default + 'static {
    /// A value that only exists in the dynamic mode, e.g., time history. `NotUsed` (a zero-sized
    /// type) in the steady mode, and `T` in the dynamic mode.
    type DynamicOnly<T: Clone + Debug + Default>: Clone + Debug + Default;
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Steady;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Dynamic;

/// Placeholder for values that do not exist in the current mode
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct NotUsed;

impl private::Sealed for Steady {}
impl private::Sealed for Dynamic {}

impl SimulationMode for Steady  { type DynamicOnly<T: Clone + Debug + Default> = NotUsed; }
impl SimulationMode for Dynamic { type DynamicOnly<T: Clone + Debug + Default> = T; }
```

- **Changed in step 2b** (see [Step 2 decisions](#step-2-decisions), item 15): the `Default`
  bound on `DynamicOnly<T>` is removed, and the value is created with
  `M::dynamic_only(make)` instead of `Default::default()`, as some dynamic state has no meaningful
  default. The code in `common_utils::simulation_mode` is the current version.
- The markers are empty (zero-sized), so they cost nothing at runtime. The mode is known at
  compile time, and all code is monomorphized per mode.
- The trait is **sealed** (the standard Rust way to stop other crates from implementing a trait),
  so the two modes are the only ones. Code can then rely on the two cases being complete.
- The generic associated type `DynamicOnly<T>` is the one tool that lets the *data*, not only the
  methods, depend on the mode. It is defined once, and used by every structure that has
  dynamic-only state. Pure marker types without it can only control which methods exist.

### Building block 2: the generic structure, with mode-dependent state

```rust
#[derive(Debug, Clone, Default)]
pub struct LagHistory {
    previous_output: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct LaggedCoefficient<M: SimulationMode> {
    slope: f64,
    time_constant: f64,
    /// Only exists in the dynamic mode
    history: M::DynamicOnly<LagHistory>,
    _mode: PhantomData<M>,
}
```

- In `LaggedCoefficient<Steady>`, `history` is `NotUsed`, so the steady structure has no history
  at all: it can not be read or changed by mistake, and takes no memory (checked: the steady
  version contains only the two parameters, 16 bytes).
- In `LaggedCoefficient<Dynamic>`, `history` is a normal `LagHistory`.
- `PhantomData<M>` is only needed when no field uses `M`; here `history` uses it, so the marker
  could be left out. It is kept in the sketch to show the general case.

### Building block 3: shared behaviour in a generic `impl`

```rust
impl<M: SimulationMode> LaggedCoefficient<M> {
    pub fn new(slope: f64, time_constant: f64) -> Self {
        Self { slope, time_constant, history: Default::default(), _mode: PhantomData }
    }

    /// The value in steady conditions. Used by both modes.
    pub fn static_value(&self, input: f64) -> f64 {
        self.slope * input
    }
}
```

- Code here is written once and is available in both modes.
- The mode-dependent fields are opaque in the shared `impl` (the compiler only knows that
  `history` is `M::DynamicOnly<LagHistory>`), so shared code can not use the history by mistake.

### Building block 4: mode-specific behaviour in separate `impl` blocks

```rust
impl LaggedCoefficient<Steady> {
    /// No time step, no `&mut self`: a steady evaluation can not change any state
    pub fn value(&self, input: f64) -> f64 {
        self.static_value(input)
    }
}

impl LaggedCoefficient<Dynamic> {
    /// One time step of a first-order lag towards the static value
    pub fn step(&mut self, input: f64, time_step: f64) -> f64 {
        let target = self.static_value(input);

        let output = match self.history.previous_output {
            None => target,
            Some(previous) => {
                let factor = (-time_step / self.time_constant).exp();

                target + (previous - target) * factor
            }
        };

        self.history.previous_output = Some(output);

        output
    }

    pub fn reset(&mut self) {
        self.history = LagHistory::default();
    }
}
```

- The two modes can have **different method names, signatures and receivers**. The steady API has
  no time step and takes `&self`, while the dynamic API takes a time step and `&mut self`.
  Calling `step` on a steady model, or `value` on a dynamic one, is a compile error.
- Inside `impl LaggedCoefficient<Dynamic>`, the history has its concrete type, so it is used as
  a normal field.
- This is where most of the difference between the modes should go: the *public* API differs,
  and the shared numerical core is called from both.

### Building block 5: composition, where the mode propagates

```rust
#[derive(Debug, Clone)]
pub struct Model<M: SimulationMode> {
    coefficients: Vec<LaggedCoefficient<M>>,
    reference_area: f64,
}

impl<M: SimulationMode> Model<M> {
    /// Shared core, used by both modes
    pub fn force_from_coefficients(&self, coefficients: &[f64]) -> f64 {
        coefficients.iter().sum::<f64>() * self.reference_area
    }
}

impl Model<Steady> {
    pub fn solve(&self, input: f64) -> f64 {
        let coefficients: Vec<f64> = self.coefficients.iter()
            .map(|coefficient| coefficient.value(input))
            .collect();

        self.force_from_coefficients(&coefficients)
    }
}

impl Model<Dynamic> {
    pub fn do_step(&mut self, input: f64, time_step: f64) -> f64 {
        let coefficients: Vec<f64> = self.coefficients.iter_mut()
            .map(|coefficient| coefficient.step(input, time_step))
            .collect();

        self.force_from_coefficients(&coefficients)
    }
}
```

- An outer structure that contains mode-dependent parts takes the same `M` and passes it down.
  The compiler then makes sure that a steady model only contains steady parts. A dynamic part in a
  steady model can not be constructed.
- The pattern is: the mode-specific outer method (`solve` / `do_step`) gathers the values in its
  own way, and calls a shared core (`force_from_coefficients`) that does not know about the mode.

### Building block 6: choosing the mode at runtime

The mode is a compile-time property, but stormbird models are built from JSON. The builder is
therefore mode-independent, and the mode is chosen when the model is built. Where both modes must
be stored together, an enum over the two modes can be used:

```rust
/// The builder does not depend on the mode. The mode is chosen when the model is built.
pub struct ModelBuilder {
    slopes: Vec<f64>,
    time_constant: f64,
    reference_area: f64,
}

impl ModelBuilder {
    pub fn build<M: SimulationMode>(&self) -> Model<M> {
        Model {
            coefficients: self.slopes.iter()
                .map(|slope| LaggedCoefficient::new(*slope, self.time_constant))
                .collect(),
            reference_area: self.reference_area,
        }
    }
}

/// Fallback, where both modes must be stored together
pub enum AnyModel {
    Steady(Model<Steady>),
    Dynamic(Model<Dynamic>),
}
```

- In Rust, users write `builder.build::<Steady>()` or `builder.build::<Dynamic>()` (or let type
  inference pick it), and get the compile-time checks.
- The interfaces (Python, C, FMU) do **not** use the enum: they get one type per mode (see
  [Interfaces](#interfaces)), so the separation is also visible, and as far as possible checked,
  outside Rust. The enum is only a fallback, and is not used anywhere in this plan.
- The mode is not a field in the setup JSON: it is chosen in code (`build::<M>()`), by the Python
  class or C type, and by which FMU is used.
- Settings that only make sense in one mode, e.g., a time constant in a steady model, can either be
  allowed and ignored, or rejected by the mode-specific build. In stormbird, they are allowed and
  unused (see [Settings and the mode](#settings-and-the-mode)).

### Which tool for which kind of difference

| Kind of difference | Tool |
|---|---|
| A method only makes sense in one mode | Method in the mode-specific `impl` block (block 4) |
| The same operation needs different arguments | Different methods per mode, calling a shared core (blocks 3–5) |
| State only exists in one mode | `M::DynamicOnly<T>` field (block 2) |
| A part must have the same mode as its owner | Pass `M` down to the fields (block 5) |
| The mode is chosen when the model is built | Mode-independent builder + `build::<M>()` (block 6), and one type per mode in each interface |

A small difference inside an otherwise shared algorithm, e.g., whether to add one term, could also
be a method on the mode trait (e.g., `M::flow_acceleration(...)`, zero for `Steady`) or an
associated constant (`M::IS_STEADY`). Both compile to the same code as separate methods, but they
hide the difference inside shared code, so they should be used sparingly. Separate methods in the
mode-specific `impl` blocks are preferred, as the difference is then visible in the API.

### Costs and pitfalls

- **Generic noise.** Every structure that contains a mode-dependent part becomes generic, and so do
  the functions that take it. This should be limited to the structures that actually differ.
  Structures that behave the same in both modes stay non-generic, and are used by both.
- **Trait bounds on derived traits.** `#[derive(Clone, Debug)]` on a generic structure adds
  `M: Clone + Debug` bounds. This is why the mode trait requires these traits. Serde derives need
  explicit bounds (e.g., `#[serde(bound = "")]`), as for the typed frames of the motion rework, or
  the runtime state is simply not serialized (the builders are what is serialized today).
- **No mixed collections.** A `Vec` can not hold both `Model<Steady>` and `Model<Dynamic>`. The
  enum from block 6 is needed wherever both must be stored together (not needed in this plan).
- **Interfaces.** PyO3 and the C interface can not expose generics, so each interface gets one
  concrete type per mode (see [Interfaces](#interfaces)), with some repetition of the shared
  methods.
- **Code size.** Each mode is compiled separately (monomorphization). With two modes, this is at
  most a doubling of the generic code, which should not matter in practice.
- **Error messages.** A method that is called in the wrong mode gives "no method named `step`
  found for `LaggedCoefficient<Steady>`". This is clear enough, but the documentation should state
  for each structure which methods belong to which mode.

## Scope

Decided with the user (2026-12-08), as the starting point. It may be revised during the work.

**Principle: the mode belongs to the structures that own time and state.** A structure gets a mode
parameter when the mode changes both its *data* (state that only exists in the dynamic mode) and
its *API* (methods that only make sense in one mode). Structures where the mode only makes some
inputs zero stay mode-free, and get the dynamic inputs as explicit arguments from their owner.
This follows the "one owner of time history" principle of the motion rework.

### Structures that get a mode

- **`CompleteSailModel<M>`**: the methods already split cleanly by mode.

  | Steady | Dynamic | Shared |
  |---|---|---|
  | `simulate_steady_state_condition*`, `simulate_optimal_steady_state_condition*`, the `*_simple_output` variants (renamed to `simulate*` and `simulate_optimal*` in step 1, see [Step 1 decisions](#step-1-decisions), item 10) | `do_step`, `do_multiple_steps`, `apply_controller_based_on_*`, `controller_inputs_from_freestream`, `update_controller`, `set_motion` | `freestream_velocity`, `ship_direction`, `reference_frame_velocity_from_ship_speed`, `flow_measurements_from_simulation_result`, the setters for wing angles and internal states |

  - A steady model still needs a pose (heading, heel), but no motion: `set_pose(pose)` in the
    steady mode, `set_motion` only in the dynamic mode.
  - `STEADY_STATE_TIME_STEP` and the iteration counter used as "time" go away when the simulation
    has a real steady solve. (The steady `solve` exists since 2a, but the constant moved to
    `Simulation<Steady>` and the iteration counter is kept as the time of the result for now, see
    [Step 2 decisions](#step-2-decisions), items 5 and 9. The constant is removed in 2c, item 23,
    and the iteration counter in the clean-up after it.)
  - The caveat on the steady `simulate*` methods (formerly `simulate_steady_state_condition*`;
    the wake, the dynamic stall models and the
    controller state are not restored; still true until steps 2–4, as the steady model
    wraps today's `Simulation`) goes away, as a steady model has no such state. This closes
    step 8 decision 5 of the motion rework, and the item "No explicit separation between steady and
    dynamic simulations" in `known_missing_features_and_minor_bugs.md`.
- **`Simulation<M>`** (lifting line):
  - API: `do_step(time, time_step, freestream_velocity)` in the dynamic mode, and
    `solve(freestream_velocity, reference_frame_velocity)`, without time and time step, in the
    steady mode (done in 2a, see [Step 2 decisions](#step-2-decisions)).
  - State: the pending motion, the reference frame velocity and the `KinematicsTracker`
    (`M::DynamicOnly<KinematicsTracker>`) only exist in the dynamic mode (done in 2b).
  - **The wake depends on the mode** (revised with the user 2026-12-13, replacing "both wake types
    in both modes" from 2026-12-10): the steady mode only has the quasi-steady wake, and the
    dynamic mode has the current `WakeData` enum (quasi-steady or dynamic). The wake type is the
    associated type `SimulationMode::LiftingLineWake` (`QuasiSteadyWake` for `Steady`, `WakeData`
    for `Dynamic`). The dynamic wake is time-stepped in all its parts (the streaming of the wake
    points, the use of the induced velocities after a number of time steps, the shape damping,
    the initialization), also with `steady_state_strength_update`, so a true steady-state version
    would be a large new feature. A converged dynamic wake is found with a `Simulation<Dynamic>`
    at constant input instead. See [Step 2 decisions](#step-2-decisions), items 17–23.
  - Replaces `SimulationBuilder::steady_mode`, `Simulation::do_steady_state_step`, the
    `use_history` flag in `solve_time_step`, and the steady-mode branches in the tracker (all
    removed in 2a and 2b).
  - `first_time_step_completed` (and its direct use in `do_multiple_steps`) only exists in the
    dynamic mode, or is replaced by an explicit restart method (see
    [Step 2 decisions](#step-2-decisions), items 13 and 21).
- **`Controller<M>`**: `steady_state_output(&self)` in the steady mode, `update(&mut self, ..)` in
  the dynamic mode. `time_step_index`, `last_update_time`, `input_filters`, `start_time` and
  `time_steps_between_updates` are time-domain state or settings, and only exist (or are only used)
  in the dynamic mode.

### Structures that stay mode-free

- **`LineForceModel`**: it is used in about 40 files (solvers, wakes, controller measurements,
  corrections, actuator line, Python and C interfaces), and almost none of them depend on the
  mode, so a mode parameter would mostly add noise. Instead, its dynamic state is moved out:
  - The dynamic stall model is split into **parameters**, which stay in the line force model, and
    **per-segment state**, which is owned by `Simulation<Dynamic>` (next to the tracker) and by the
    actuator line. `set_dynamic_stall_time_step`, `reset_dynamic_stall` and
    `update_dynamic_stall_state` move with the state.
  - The dynamic inputs to the force calculations (flow acceleration for added mass, angular
    velocity for gyroscopic moments, the motion, the dynamic stall state) are passed explicitly.
    The steady side passes none, or the values at rest.
  - The line force model is then a mode-free shared core, and the mode is enforced by the
    structures that own time.
- **Actuator line**: stays dynamic (the CFD solver steps in time). It uses the dynamic versions of
  the parts it owns (controller, dynamic stall state), without its own mode parameter. A steady
  actuator line (e.g., with a steady-state CFD solver) may be relevant later, but it is harder to
  enforce in the CFD interfaces (e.g., OpenFOAM), and a special case, so it is out of scope: **this
  plan focuses on the lifting line.**
- **Wind environment**: the `Option` for the time (`None` gives only the steady part of the wind)
  becomes separate call sites in the steady and dynamic `impl` blocks of the complete sail model.
  No mode parameter.
- **Solvers, wakes, section models, sectional corrections**: unchanged, as they work on the inputs
  they are given.

### Settings and the mode

Revised with the user (2026-12-10). It replaces the earlier plan, where `build::<Steady>()`
rejected the settings that need time history (a dynamic wake and dynamic stall models).

**Revised again with the user (2026-12-13): one exception, the dynamic wake.** A steady
simulation can only use the quasi-steady wake, and `build::<Steady>()` with
`SimulationSettings::Dynamic` returns an error (see [Step 2 decisions](#step-2-decisions), items
17–19). The second bullet below ("Both wake types are relevant in a steady case") is superseded:
the dynamic wake is time-stepped in all its parts, and a steady-state version of it is not
planned. Apart from the wake, the principle below is unchanged.

**Every setting can be built in both modes, and no setting is rejected by the mode** (except the
dynamic wake, see above). The builders
of the simulation models (`SimulationBuilder`, `CompleteSailModelBuilder`, and the builders they
contain) are mode-independent, and `build::<M>()` accepts the same JSON in both modes. Reasons:

- **The line force model is mode-free** (see [Structures that stay mode-free](#structures-that-stay-mode-free)),
  although it has features that only matter in a dynamic case (motion, added mass, gyroscopic
  moments, dynamic stall). A steady case simply never applies motion to the wings, so these
  features are present in the model, but not used. This is how the library is already meant to
  be used.
- **Both wake types are relevant in a steady case.** The quasi-steady wake is the natural choice,
  but a dynamic wake is also useful in a truly steady case where the *shape* of the wake is of
  interest. The dynamic wake already has `steady_state_strength_update` (in
  `wake/dynamic_wake/settings.rs`) for this use. Today, this feature is a mix of solver updates and
  time stepping (the wake points are streamed with a time step, and `number_of_time_steps_completed`
  is counted), which does not fit a true steady state. It is **rewritten as part of this update**
  into a steady-state update of the dynamic wake, used by the steady mode of `Simulation<M>` (step
  2). The details are settled with the user at the start of that step (see
  [Open decisions](#open-decisions)).
  (Superseded 2026-12-13: not rewritten. `steady_state_strength_update` stays a setting of the
  dynamic wake, used in time-domain simulations, e.g., by the actuator line lifting line
  correction.)
- With this, the main difference between the modes is in the lifting line simulation (which wake
  is used, and whether there is time and history), and the only setting that is not valid in one
  mode is the dynamic wake in the steady mode.

Settings that are not relevant in a mode (e.g., added mass and dynamic stall in the steady mode,
or the time-domain settings of the controller, such as rate limits and input filters) are
**allowed and unused**: they describe a feature of the model that the mode does not use. The doc
comments of such settings state which mode uses them.

The **mode-dependent defaults** are still needed, as the best settings differ between the modes
(see [Builders and mode-dependent defaults](#builders-and-mode-dependent-defaults)). They are
planned in more detail later.

### Builders and mode-dependent defaults

Decided with the user (2026-12-08). **The details below are to be planned again later** (noted by
the user 2026-12-10); the principle of mode-independent builders with mode-dependent defaults
stays. Some building blocks are used in both modes, but with
different defaults. The first example is the iterative solver: a steady solve should reach the
final solution in one call (many iterations, low damping), while a time-domain simulation is fine
with a few iterations per time step, as the solution continues over many time steps.

**Today** the defaults are tied to the *wake type*, and are kept in two copies of the solver:

| | `QuasiSteadyIterativeBuilder` (`QuasiSteadySettings`) | `Iterative` (`DynamicSettings`) |
|---|---|---|
| `max_iterations_per_time_step` | 1000 | 40 |
| `damping_factor` | 0.04 | 0.05 |
| `use_raw_circulation_during_iterations` | always `false` (not a field) | configurable |
| Default solver variant | `Linearized` | `Iterative` |

Both sets of defaults are tuned for reaching a converged solution, i.e., the steady case. A truly
dynamic case needs a different setup (few iterations and a higher damping factor, e.g., 20 and
0.25), which the user must know about today. In addition, the fields are duplicated and can drift
apart (they already differ), and a time-domain simulation with a quasi-steady wake and the
iterative solver gets the defaults of the quasi-steady settings, although it is `Dynamic` in the
new mode concept.

**Pattern: one mode-independent builder, with the mode defaults filled in at build.**

```rust
/// Defaults of the iterative solver that depend on the mode. Implemented for both modes in the
/// solver module, so that the defaults stay next to the solver.
pub trait IterativeDefaults: SimulationMode {
    const MAX_ITERATIONS: usize;
    const DAMPING_FACTOR: Float;
}

impl IterativeDefaults for Steady  { const MAX_ITERATIONS: usize = 1000; const DAMPING_FACTOR: Float = 0.04; }
impl IterativeDefaults for Dynamic { const MAX_ITERATIONS: usize = 20;   const DAMPING_FACTOR: Float = 0.25; }

pub struct IterativeBuilder {
    /// Default depends on the mode: 1000 (steady), 20 (dynamic)
    #[serde(default)]
    pub max_iterations_per_time_step: Option<usize>,
    /// Default depends on the mode: 0.04 (steady), 0.25 (dynamic)
    #[serde(default)]
    pub damping_factor: Option<Float>,
    /// Same default in both modes: a plain field with a serde default, as today
    #[serde(default = "...")]
    pub residual_tolerance_absolute: Float,
    // ...
}

impl IterativeBuilder {
    pub fn build<M: IterativeDefaults>(&self) -> Iterative {
        Iterative {
            max_iterations_per_time_step: self.max_iterations_per_time_step.unwrap_or(M::MAX_ITERATIONS),
            damping_factor: self.damping_factor.unwrap_or(M::DAMPING_FACTOR),
            // ...
        }
    }
}
```

- The builders stay mode-independent, so the same JSON can be built in both modes, with the right
  defaults in each, and no setting is rejected by the mode (see
  [Settings and the mode](#settings-and-the-mode)). A value that the user sets explicitly is used
  in both modes.
- **The fields keep their names** (e.g., `max_iterations_per_time_step`); only the type changes to
  `Option` where the default depends on the mode.
- Only the fields where the default differs between the modes become `Option`. All other fields
  keep plain serde defaults.
- `None` is kept when the builder is serialized again, so JSON written by, e.g., stormbird_setup
  does not freeze the defaults of one mode.
- One builder per building block: `QuasiSteadyIterativeBuilder` and the serialized `Iterative`
  are merged into one `IterativeBuilder`. The built `Iterative` has plain values (no `Option`),
  and is runtime state, not input.
- ~~The defaults are given by a **local trait per building block** (e.g., `IterativeDefaults`),
  implemented for `Steady` and `Dynamic` in the module of the building block.~~ **Revised with
  the user (2026-12-13):** the defaults go directly on `SimulationMode` (e.g., associated
  constants or a small associated type for the solver defaults), as the wake type does (see
  [Step 2 decisions](#step-2-decisions), item 18). The central trait stays small, but may hold
  small mode-dependent items like these; a local trait would add a new bound to every generic
  type and function above the building block. The `IterativeDefaults` sketch above is to be read
  in this light, and is planned again with the defaults.
- The same mechanism is used for the choice of variant, e.g., `solver: Option<SolverBuilder>`,
  where `None` gives `M::default_solver()`.
- The doc comment of each `Option` field states the default of both modes. A
  `resolved::<M>()` method that returns the builder with the defaults filled in lets users and
  stormbird_setup see the values that are actually used.

Rejected alternatives: one builder struct per mode (today's approach; duplicated fields), and a
generic builder `IterativeBuilder<M>` (against mode-independent builders, a JSON could not be built
in another mode, and serde defaults with generic parameters are awkward).

**Consequences:**

- **New dynamic defaults (intended, decided with the user 2026-12-08).** This is one of the
  purposes of the update (see the motivation in [Goal](#goal)): time-domain simulations with the
  iterative solver get dynamic defaults (20 iterations per time step and a damping factor of 0.25,
  values from the user), instead of the defaults that are tuned for the steady case (1000 and 0.04
  with the quasi-steady settings, 40 and 0.05 with the dynamic settings). Simulations that set
  these values explicitly are not affected. Setups that rely on the defaults get the new
  defaults, which can change their results; this is the intention. It is done in its own commit,
  stated in the change logs (stormbird and the affected interfaces), and reference cases that rely
  on the defaults are regenerated in that commit and recorded in the manifest. A change of the
  default solver variant, if decided (see [Open decisions](#open-decisions)), is handled in the
  same way.
- **Shape of `SimulationSettings`.** The `QuasiSteady`/`Dynamic` variants couple the wake type with
  the solver defaults. With mode defaults, they would naturally become a wake builder (both wake
  types allowed in both modes) and one `SolverBuilder`. This is a breaking change of the setup
  JSON.

### Interfaces

PyO3 and the C interface can not expose generics. Decided with the user (2026-12-08): **one
separate type per mode** in Python and C, instead of one type with a runtime enum inside, so that
the separation is also visible, and as far as possible checked, outside Rust. The same applies to
the FMU (decided with the user, 2026-12-09): **two FMUs, one per mode**, see below. No interface
then needs a runtime enum over the modes (building block 6 is only kept as a fallback).

- **pystormbird: two classes per structure with a mode**: `CompleteSailModelSteady` /
  `CompleteSailModelDynamic` (settled in [Step 1 decisions](#step-1-decisions), item 12), and the
  same for `Simulation`: `SimulationSteady` / `SimulationDynamic` (step 2, item 39). Reasons:
  - pystormbird ships `.pyi` stubs, so with two classes, static checkers (mypy, pyright) and IDE
    autocompletion only show the methods of each mode, and a call from the wrong mode is flagged
    before the code runs. One class with an enum inside would show all methods, and only fail at
    runtime.
  - The Python API mirrors the Rust API, with the mode in the type name instead of a constructor
    argument, so the method names, the documentation and the book examples are the same.
  - One class with a mode flag would bring back the problem that this update removes: the user has
    to know which methods are valid for the setup.

  Implementation: each class wraps the concrete Rust type directly (`CompleteSailModel<Steady>` or
  `CompleteSailModel<Dynamic>`), with no enum and no runtime check. The shared methods are
  generated for both classes with a small Rust macro, instead of a PyO3 base class (`extends`),
  as a base class would have to hold an enum internally, which brings the runtime checks back.
  The stubs repeat the shared methods in both classes, with no `Union` or `Protocol` alias (see
  [Step 1 decisions](#step-1-decisions), item 14). In C, a macro was not possible (cbindgen), so
  the shared functions are generic Rust functions with thin explicit wrappers per type (item 13).
- **cstormbird: separate opaque types per mode**, `CompleteSailModelSteady*` / `CompleteSailModelDynamic*`,
  with function prefixes per mode (e.g., `complete_sail_model_steady_simulate(...)`,
  `complete_sail_model_dynamic_do_step(...)`, and the shared functions for both). The C compiler then checks
  the handle types, so C users also get a compile-time check instead of an error code.
- **FMU: two FMUs**, one steady and one dynamic (the dynamic one also covers quasi-steady
  time-domain simulations), instead of one FMU with the `steady_state` parameter. See
  [Two FMUs](#two-fmus).

### Two FMUs

Decided with the user (2026-12-09). The lifting line FMU (`interfaces/fmus/stormbird_lifting_line`)
is split into a steady FMU and a dynamic FMU, with the shared code in a library crate. Reasons:

- **FMU variables are fixed when the FMU is built.** The inputs and outputs are fields of the FMU
  struct (`#[derive(Fmu)]`, `fmu_from_struct`), so one FMU always exposes all of them in its
  `modelDescription.xml`, e.g., the six motion velocity inputs, which have no meaning in the steady
  mode. With two FMUs, the interface itself shows what is valid in each mode.
- **The steady parameters become much simpler.** The parameters `use_motion_velocity`,
  `motion_velocity_in_body_fixed_frame`, `use_motion_velocity_linear_as_freestream`,
  `input_moving_average_window_size` and `number_of_iterations_before_building_model` are only
  used in the time domain, and are not part of the steady FMU. `steady_state` is removed, and
  `steady_state_optimize_loading` becomes a steady-only parameter (e.g., `optimize_loading`). The
  FMU's own check that the steady mode uses quasi-steady settings (error code 3 today) is removed,
  as `build::<Steady>()` rejects a dynamic wake itself (revised 2026-12-13, see
  [Settings and the mode](#settings-and-the-mode)); the steady FMU reports that build error.
- **A clear ship speed input in the steady FMU.** The steady mode uses the linear motion velocity
  input as the ship velocity today. The steady FMU gets a plain `ship_speed` input instead, as the
  `ship_speed` argument of the steady `simulate` of the complete sail model.
- **Different users.** The steady FMU is for ship simulators and searches for the steady ship
  speed; the dynamic FMU is for hybrid tests (e.g., HLCC) and seakeeping. Each gets a smaller FMU
  and documentation that only covers its case.
- **Consistent with Python and C**, where each mode also gets its own type.
- **Smaller motion rework step 11.** The FMU work that is left in step 11 (the renamed
  `use_motion_velocity_linear_as_freestream`, the output of the consistency residual, body-frame
  outputs, the moving average of rotations) only concerns the dynamic FMU. (Since 2026-12-13:
  this work is done in this plan, as 1g, with a simplified design, see
  [Step 1 decisions](#step-1-decisions), item 23.)

**Shared code** in a small library crate (e.g., `interfaces/fmus/stormbird_fmu_common`) that both
FMU crates depend on: reading the parameters file and the `SailModels` deserialization, the angle
conversion, `wind_condition`/`wind_direction`, the wing angle and internal state inputs, the error
codes and `check_result`, and the model scaling. The main repetition is in the flat output fields
(`force_sail_1_x` … `moment_sail_10_z`, input power, measurements), which `fmu_from_struct` needs as
fields of each FMU struct. The shared crate computes a plain output structure (arrays per sail),
and a small `macro_rules!` macro copies it into the fields of each FMU struct. The field
declarations themselves stay in each FMU, as they differ between the two anyway.

This is a breaking change for current users of the steady mode of the FMU (a new FMU, other
parameters, and the `ship_speed` input), stated in the change logs and the FMU chapter of the book.
The FMU tests and reference cases are split with the crates: the steady cases (e.g.,
`fmu_steady_state_rotated_pose`, `fmu_steady_state_optimize_loading_rotated_pose`) move to the steady
FMU, with the harness adapter mapping them to the new inputs.

## Steps

Implemented **top-down**: the top layer is given a mode first, and wraps the existing lower layers.
The following steps move the mode further down (`Simulation`, `Controller`), move the remaining
dynamic state out of the mode-free line force model, and finally update the documentation. Each
step removes runtime checks and flags. Reasons:

- The user-visible separation is available from the first step.
- The API of each upper layer shows exactly what the layer below needs, so the lower APIs are not
  designed before their use is known.
- Every step compiles and removes code, with no period where a mode parameter is threaded through
  the code with only the dynamic mode in use.

If a lower layer gets its mode before its owner in some case, a default type parameter (e.g.,
`Simulation<M: SimulationMode = Dynamic>`) can keep the existing code compiling during the
transition.

Rules, as in the motion rework: everything compiles and all tests pass after every step, the
interfaces are updated in the same step as an API change, and the change logs (`0.15.0 -
unreleased` entries) are updated in the same commit as the code.

**What changes, and what does not.** The update changes *how a simulation is used* (the API, the
types per mode, the FMUs, the defaults), on purpose. It does **not** change the results of a
simulation with the same settings: a setup with explicit settings gives the same results as
before, checked against the reference harness. The only change in results is from the new dynamic
defaults (see [Builders and mode-dependent defaults](#builders-and-mode-dependent-defaults)), for
setups that rely on the defaults, done in its own commit. Any other change in results is a
regression, unless it is explained and added to this plan before it is accepted.

0. [x] **Mode types.** `SimulationMode` (sealed), `Steady`, `Dynamic`, `NotUsed` and
   `DynamicOnly<T>` in stormbird (e.g., `common_utils::simulation_mode`), with tests and
   documentation.
1. [x] **`CompleteSailModel<M>`.** Split the methods into shared, steady and dynamic `impl` blocks
   (table above), with `set_pose` in the steady mode and `set_motion` in the dynamic mode. The
   builder gets `build::<M>()`, which accepts the same settings in both modes (see
   [Settings and the mode](#settings-and-the-mode)). The steady mode still wraps today's `Simulation` and calls `do_steady_state_step`. Done in
   separate commits, each of which compiles and passes the tests:
   - [x] 1a. Rust: the generic `CompleteSailModel<M>`, the `impl` blocks and `build::<M>()`, with
     tests. Done in two parts (see [Step 1 decisions](#step-1-decisions)):
     - [x] Part 1: the mode parameter, the methods split into shared, steady and dynamic `impl`
       blocks in separate files, and `build::<M>()`, with unchanged method signatures and no
       rejected settings.
     - [x] Part 2: the signatures of the split methods, reviewed by the user first.
       - [x] Steady methods renamed without `steady_state_condition`; `set_pose` in the steady
         mode and `set_motion` in the dynamic mode.
       - [x] Any other signature changes from the user's review: none, closed (item 21).
       - Dropped (2026-12-10): the settings that `build::<Steady>()` rejects. No setting is
         rejected by the mode (see [Step 1 decisions](#step-1-decisions), item 16).
   - [x] 1b. pystormbird: two classes, the macro for the shared methods, the `.pyi` stubs, and the
     Python reference adapter.
   - [x] 1c. cstormbird: two opaque types, the functions per mode, and `cstormbird.h` (with a
     generic core and thin wrappers instead of a macro, see [Step 1 decisions](#step-1-decisions),
     item 13).
   - [ ] 1d. FMU: **replaced** (decided with the user, 2026-12-09): the FMU is not given a temporary
     internal enum; it is left as it is (not compiling) until it is split into the two FMUs in a
     dedicated step (1e and 1f), when everything else is ready. stormbird_setup only writes the
     builder JSON, which does not depend on the mode, and is not affected.
   - [x] 1e. FMU shared crate and the dynamic FMU (reordered with the user, 2026-12-13, item 17):
     the shared code is moved to the library crate `stormbird_fmu_common`, and the existing FMU
     becomes `stormbird_lifting_line_dynamic` (the steady parts removed, the API of steps 1–4
     followed), without any change in behaviour, checked against the 6 time-domain cases of the
     FMU reference. After this, the dynamic FMU compiles and its tests pass again.
   - [x] 1f. The steady FMU, `stormbird_lifting_line_steady`, with its own inputs, parameters,
     tests and reference cases (the 2 steady cases, mapped to the new inputs; see
     [Two FMUs](#two-fmus) and items 19 and 20), body-frame outputs from the start (item 22), the
     README files, stormbird_setup and the change logs.
   - [x] 1g. The FMU part of motion rework step 11, moved here (item 23), in separate commits
     after 1e and 1f, each with its deliberate change in results recorded in the manifest:
     body-frame outputs of the dynamic FMU, body-fixed motion inputs without translation (the
     linear velocity as the reference frame velocity), the angular consistency residual output,
     and the quaternion averaging of the rotation input filter.

   The FMU split (1e and 1f) is kept separate from the change of the complete sail model, so that
   any change in the FMU results can be traced to one commit.

   How the temporary state in 1a is done is settled with the user at the start of the step (see
   [Step 1 decisions](#step-1-decisions), item 2).
2. [x] **`Simulation<M>`.** Steady solve without time and time step; tracker and pending motion
   only in the dynamic mode. The wake per mode: only the quasi-steady wake in the steady mode, and
   `WakeData` (both wake types) in the dynamic mode, with `build::<Steady>()` rejecting a dynamic
   wake (revised 2026-12-13, replacing the steady-state update of the dynamic wake). Remove
   `steady_mode`, `do_steady_state_step`, `use_history` and the steady branches in the tracker.
   `CompleteSailModel<M>` holds a `Simulation<M>`, and `STEADY_STATE_TIME_STEP` is removed.
   Solver builders with mode-dependent defaults (`IterativeBuilder` replaces
   `QuasiSteadyIterativeBuilder` and the serialized `Iterative`), with the change in results for
   time-domain simulations (new dynamic defaults, both wake types) in its own commit (accepted, see
   [Builders and mode-dependent defaults](#builders-and-mode-dependent-defaults)).
   Interfaces: the Python and C `Simulation` are split in the same way (two classes, two opaque
   types).

   Done stepwise (decided with the user, 2026-12-12), in separate commits:
   - [x] 2a. Rust: the generic `Simulation<M>`, the methods split into shared, steady and dynamic
     `impl` blocks in separate files, and `do_steady_state_step` replaced by the steady `solve`,
     with light renaming only. The state, the builders (apart from `build::<M>()`) and the wakes
     are unchanged. See [Step 2 decisions](#step-2-decisions).
   - [x] 2b. The time history only in the dynamic mode: `kinematics`, `pending_motion` and
     `reference_frame_velocity` are `M::DynamicOnly<T>`, with the new
     `SimulationMode::dynamic_only` constructor, and `steady_mode` is removed from the builder and
     the tracker. No change in results.
   - [x] 2c. The wake per mode (items 17–28), and all dynamic-only state in `DynamicState`: `SimulationMode::LiftingLineWake`, the `WakeModel`
     trait with `from_settings`, the error for a dynamic wake in `build::<Steady>()`, the wake
     update moved from the shared core to the steady and dynamic methods,
     `get_freestream_velocity_points` with only the control points in the steady mode, and
     `STEADY_STATE_TIME_STEP` removed. No change in results (no steady reference case
     uses a dynamic wake).
   - [x] 2d. Clean-up of the remaining temporary items (items 29 and 31): the time of a steady
     result is zero (item 5), the dynamic stall reset in the steady controller iterations is
     removed, and the mode types are in the `common_utils` prelude. (`first_time_step_completed`
     was already done in 2c, item 27.)
   - [x] 2e. Solver builders with mode-dependent defaults (items 32–38), in two commits: the
     builders with the old defaults, then the mode defaults with the change in results.
   - [x] Interfaces of 2a–2e, after the Rust side is finished (decided with the user,
     2026-12-13), as in 1b and 1c: two Python classes and two C opaque types for
     the `Simulation` (names to be settled with the user, e.g., `SimulationSteady` /
     `SimulationDynamic` to match decision 12 of step 1), the `.pyi` stubs, the Python reference
     adapter (`interfaces/pystormbird/reference_data/motion_rework/run_reference.py`), the
     pystormbird examples that use `Simulation` (about ten, under
     `interfaces/pystormbird/examples/`; whether each is steady or dynamic is to be checked, as in
     decision 15 of step 1), the C tests and the README files. Today, the Python and C
     `Simulation` only expose the dynamic API (`set_motion`, `do_step`,
     `reference_frame_velocity`), plus shared functions (wing angles, internal states, freestream
     points, induced velocities, wake output, `reset_previous_circulation_strength`); the steady
     types get `set_pose` and `solve`. `reset_previous_circulation_strength` follows the decision
     on `previous_circulation_strength` (items 13 and 22). The steady types only get the
     quasi-steady wake (e.g., the C function that reports the wake type is dynamic only), and the
     steady constructors report the build error for a dynamic wake. Done as items 39–45.
   - ~~Steady-state update of the wake~~: dropped (2026-12-13, item 17).

   The order of the open sub-steps is decided by the user, with 2c first and the interfaces last.
   (All sub-steps are done; the step was marked done when the plan was brought up to date after
   step 4.)
3. [x] **`Controller<M>`.** Time-domain state and settings only in the dynamic mode.
   `CompleteSailModel<M>` holds a `Controller<M>`; the actuator line uses `Controller<Dynamic>`.
   Done in two parts (see [Step 3 decisions](#step-3-decisions)):
   - [x] 3a. `Controller<M>` and `ControllerSetPoints<M>` (with `ControllerSetPointsBuilder`),
     methods split by mode, no change in results.
   - [x] 3b. Damping factors in the set points, for both modes (off by default, no change in
     results).
4. [x] **Dynamic state out of the line force model.** Split the dynamic stall model into
   parameters and state, move the state to `Simulation<Dynamic>` and the actuator line, and pass
   the dynamic inputs to the force calculations explicitly. The steady side can then no longer
   reach any dynamic state. Done in one commit (decided with the user), see
   [Step 4 decisions](#step-4-decisions) and [Step 4 progress](#step-4-progress):
   - [x] 4a. `DynamicStallParameters` in the line force model and `DynamicStallState` in the
     structures that step in time, given explicitly to the force calculations, with the evaluated
     states stored in the force input. No change in results.
   - [x] 4b. The `check_settings` rule against dynamic stall with the quasi-steady wake is removed
     (Rust and stormbird_setup).
5. [ ] **Book, change logs and known-bugs list.** In particular `lifting_line/simulation_overview.md`,
   `lifting_line/complete_sail_model.md`, `utils/control_system.md`,
   `sectional_models/dynamic_stall.md` and the interface chapters, and the item about the missing
   separation in `known_missing_features_and_minor_bugs.md`.

   The change logs are already updated in each step (the `0.15.0 - unreleased` entries), so in
   this step they are only read through for consistency. Notes for the book collected so far
   (the progress sections of the earlier steps also list what was not updated):
   - From step 4 (see [Step 4 progress](#step-4-progress)):
     - `sectional_models/dynamic_stall.md`: "Usage" says that dynamic stall with quasi-steady
       settings gives an error (now allowed: used in the dynamic mode with both wake types, and
       allowed but unused in the steady mode); "Internal state and time stepping" describes the
       old `DynamicStallModel` with the state per wing in the line force model (now
       `DynamicStallParameters` in the line force model and one `DynamicStallState` per model,
       owned by `Simulation<Dynamic>` and the `ActuatorLine`), the time step "in the dynamic
       stall models", the forces "with the same state as in the solver" and the update "based on
       the angles of attack ... in the force input" (now: evaluated once in the force input,
       stored in `SectionalForcesInput::dynamic_stall_states`, and committed from there), and the
       reset in the steady functions of the complete sail model (removed in 2d; a steady
       simulation has no state); `DynamicStallModel::deficiency_function` is now
       `DynamicStallParameters::deficiency_function`.
     - `line_model/building_line_model.md` (around line 86): "only used in dynamic lifting line
       simulations" is still right, but should say that it is allowed and unused in the steady
       mode, and with both wake types in the dynamic mode.
     - `line_model/circulation_strength.md` (around line 49): the velocity is still given to the
       lift coefficients for the circulation, but the force coefficients after the solve take the
       evaluated dynamic stall inputs, and the state is an explicit argument.
     - `actuator_line/simulation_overview.md` (around line 47): the state is owned by the actuator
       line, and committed from the force input of the last result.
     - `line_model/move_line_models.md` (around line 42): the force input also holds the evaluated
       dynamic stall states (only with a dynamic stall state).
   - From steps 1e–1g (the READMEs and change logs of the two FMUs, of `stormbird_fmu_common` and
     of stormbird_setup are up to date, and are the source for the book):
     - `different_versions/fmu_version.md`: describes the single FMU `stormbird_lifting_line` /
       `StormbirdLiftingLine.fmu` with its old parameters file (`steady_state`,
       `steady_state_optimize_loading`, `motion_velocity_in_body_fixed_frame`,
       `use_motion_velocity_linear_as_freestream`). Now two FMUs: `stormbird_lifting_line_steady`
       (`StormbirdLiftingLineSteady.fmu`: `ship_speed` and rotation inputs, `optimize_loading`,
       body-frame outputs) and `stormbird_lifting_line_dynamic`
       (`StormbirdLiftingLineDynamic.fmu`: rotation, body-fixed (u, v, w) and (p, q, r), no
       translation, the horizontal part of the linear velocity as the reference frame velocity,
       body-frame outputs, `motion_consistency_residual_angular`, quaternion averaging in the input
       filter, the dynamic solver defaults), and the Python classes
       `LiftingLineSteadyFmuParameters` and `LiftingLineDynamicFmuParameters`. The links to the
       source folder must point to the new crates.
     - `different_versions/versions_intro.md` (line 7): names the `StormbirdLiftingLine` FMU.
     - `line_model/move_line_models.md` (around line 44): says the FMU converts body-fixed
       velocities with `motion_velocity_in_body_fixed_frame` (removed; the inputs are always
       body-fixed). The rest of that paragraph describes `RigidBodyMotion`, which the motion
       rework replaced (motion rework step 12, or here if the scope includes it).
   - `known_missing_features_and_minor_bugs.md`: the item "No explicit separation between steady
     and dynamic simulations" is solved by steps 1–4 and the FMU split (1e–1g), and the
     item "Steady-state simulations retain added-mass history" mentions the dynamic stall reset in
     the steady calls, which no longer exists; check both against the current code.

### Step 0 decisions

Settled with the user (2026-12-09):

1. **Gradual scope.** Step 0 only adds the mode types to the core stormbird crate, with doc
   strings and tests. They are not used by any other structure yet; that starts in step 1. The
   book and the interfaces are not touched in this step (the book is updated in step 5, the
   interfaces in the steps where an API changes).
2. **Module and names as in the plan:** `common_utils::simulation_mode`, with `SimulationMode`
   (sealed), `Steady`, `Dynamic`, `NotUsed` and the generic associated type
   `SimulationMode::DynamicOnly<T>`.
3. **`PartialEq` in the trait bounds** (a small addition to the sketch): `SimulationMode` requires
   `Copy + Clone + Debug + Default + PartialEq + 'static`, as the `Frame` trait of the typed frames
   requires `PartialEq`, so that structures with a mode parameter can derive `PartialEq` through
   the marker.
4. **Not in the `common_utils` prelude yet.** The names `Steady` and `Dynamic` are also used as
   enum variants (e.g., `SimulationSettings::Dynamic`, `WakeBuilder::Dynamic`), so whether the
   mode types are exported in the prelude is decided in step 1, when they are first used.

### Step 0 progress

- [x] 2026-12-09 (commit `23c64a1`): `stormbird/src/common_utils/simulation_mode.rs`, with the module documentation
  (the two modes, how the mode is used, and the lagged-coefficient example as a doc test), doc
  strings on all items, and unit tests (zero-sized markers, `DynamicOnly<T>` is `NotUsed` in the
  steady mode and `T` in the dynamic mode, the steady structure only contains its parameters, and
  generic construction gives the default state). Change log entry in `stormbird/CHANGELOG.md`.
  - Tests: `cargo test --release` in stormbird, also with `--features parallel`,
    `--features single_precision` and `--features padded_spatial_vectors`: all pass (295 tests,
    293 with single precision, and the doc test). `cargo doc --no-deps`: no new warnings (the one
    warning, a redundant explicit link, was there before). No reference cases changed, as the new
    types are not used yet. The interfaces were not built, as nothing they use has changed.

### Step 1 decisions

Settled with the user (2026-12-09), at the start of step 1:

1. **Only the complete sail model.** Step 1 splits the steady and the dynamic behaviour of the
   complete sail model, and nothing else (the `Simulation`, the controller and the line force
   model are unchanged until their own steps).
2. **The core crate first, the interfaces right after.** 1a is done in the core stormbird crate
   only. pystormbird, cstormbird and the lifting line FMU are not updated in the same commit, and
   **do not compile** until they are updated in 1b–1d (instead of the temporary type alias and
   path that the step originally suggested). The core crate compiles, and all its tests pass, after
   every commit. (Status: pystormbird and cstormbird compile again since 1b and 1c; the lifting
   line FMU stays broken until 1e and 1f, see 1d.)
3. **1a in two parts.** Part 1 only introduces the typestate pattern: `CompleteSailModel<M>`, the
   methods split into `impl` blocks per mode, and in separate files, **with unchanged
   signatures**. The user reviews the signatures afterwards (part 2).

Decided during part 1 of 1a (to be reviewed by the user):

4. **Files:** `complete_sail_model/mod.rs` (the structure and the shared methods),
   `complete_sail_model/steady.rs` (`impl CompleteSailModel<Steady>`) and
   `complete_sail_model/dynamic.rs` (`impl CompleteSailModel<Dynamic>`).
5. **The split of the methods** follows the table in [Structures that get a mode](#structures-that-get-a-mode),
   with three details:
   - `set_motion` stays shared for now, as the steady calls use its pose. It becomes `set_pose`
     (steady) and `set_motion` (dynamic) in part 2, as planned.
   - `apply_controller_based_on_wind_condition` and `apply_controller_based_on_simulation_result`
     (not in the table) are dynamic, as they call `Controller::update`.
   - `new_from_string`, `get_number_of_sails`, `has_controller` and `spanwise_measurement` (not in
     the table) are shared, as are the private helpers `felt_ctrl_points_velocity` and
     `freestream_velocity_internal`. `STEADY_STATE_TIME_STEP`, `optimal_steady_state_condition`,
     `representative_internal_states` and `controller_output_is_converged` are steady only.
6. **No default type parameter** (`CompleteSailModel<M: SimulationMode = Dynamic>`): every use
   names the mode, and the builder fields are unchanged. `_mode: PhantomData<M>` is a private field,
   as no field depends on the mode yet.
7. **`build::<M>()` does not reject any setting yet**: which settings `build::<Steady>()` rejects is
   a change in behaviour, and is decided in part 2.
8. **Tests that mixed the modes.** Two tests used steady-state calls and time steps on the same
   model, which is no longer possible:
   - `steady_state_result_matches_the_final_sail_settings`: the time step runs on a new dynamic
     model built from the same builder, with the wing angles and internal states of the steady
     model.
   - `steady_state_calls_do_not_use_or_change_the_time_history` (bug 9): now on a steady model,
     with finite-difference motion inputs between the steady-state calls (no added mass, unchanged
     tracker, same result as a fresh model at the same pose). The check that a following time step
     is unaffected is removed, as a steady model has no time steps.

   The reference adapter builds the model in the mode of the actions of each case (a case that
   mixes time steps and steady-state calls is an error; none of the current cases do).
9. **The prelude** (open decision from step 0): the mode types are still imported from
   `common_utils::simulation_mode`, not the prelude. To be decided with the user.

Settled with the user (2026-12-09), for part 2 of 1a:

10. **The steady methods drop `steady_state_condition` from their names**, as the mode already
    says that they are steady: `simulate`, `simulate_optimal`,
    `simulate_with_reference_frame_velocity`, `simulate_optimal_with_reference_frame_velocity`,
    `simulate_simple_output` and `simulate_optimal_simple_output`, with the same arguments. The
    exact names (`simulate` / `simulate_optimal`) were chosen in the implementation, as the
    shortest names that are left when `steady_state_condition` is removed (to be reviewed by the
    user). The private `optimal_steady_state_condition` became `simulate_optimal_for_ship_speed`.
11. **Separate `set_pose` and `set_motion`.** `set_pose(&mut self, pose: PoseInput)` in the
    steady mode, and `set_motion` (unchanged) only in the dynamic mode. Decided in the
    implementation (to be reviewed by the user):
    - `set_pose` takes a `PoseInput` (Euler angles with a rotation type, or a `Pose`), the same
      type as the pose of a `MotionInput`, and is applied at once.
    - `set_pose` returns nothing: it sets the pose on the line force model directly
      (`LineForceModel::set_pose`), which is what `Simulation::set_motion` does with the pose. The
      only error of `set_motion`, a reference frame velocity in the input, can not happen, and no
      pending motion is stored, as the steady-state iterations do not use it.
    - The bug 9 test changes the pose with `set_pose` between the steady-state calls, instead of
      finite-difference motion inputs, which a steady model no longer takes. The bug 9 reference
      case still gives finite-difference motion inputs, as the adapter sets the motion on the
      simulation of the model directly.

Settled with the user (2026-12-09), for 1b and 1c:

12. **Names per mode:** `CompleteSailModelSteady` and `CompleteSailModelDynamic` in Python, and the
    same opaque types in C, with the function prefixes `complete_sail_model_steady_*` and
    `complete_sail_model_dynamic_*`, as they match `CompleteSailModel<Steady>` /
    `CompleteSailModel<Dynamic>` on the Rust side, and the names of both modes sort together.
    (First chosen as `SteadyCompleteSailModel` / `DynamicCompleteSailModel`, and changed by the
    user before the commit.) The methods follow the Rust
    names of decisions 10 and 11 (`simulate`, `simulate_optimal`, `set_pose`, ...); the Python
    keyword arguments are unchanged (e.g., `ship_velocity`). The old `CompleteSailModel` class and
    the `complete_sail_model_*` functions are removed, without aliases.
13. **Sharing the functions of both types.**
    - pystormbird: a `macro_rules!` macro (`complete_sail_model_class!`) defines each class and
      its single `#[pymethods]` block, with the shared methods and the methods of the mode passed
      to the macro (PyO3 allows one `#[pymethods]` block per class without the
      `multiple-pymethods` feature).
    - cstormbird: **not a macro**, as cbindgen does not see functions generated by
      `macro_rules!` without macro expansion, which needs a nightly toolchain (or
      `RUSTC_BOOTSTRAP=1`) and compiles the crate a second time in `build.rs`. Instead, the shared
      logic is written once as generic functions over the mode (`complete_sail_model/shared.rs`,
      with a small `OpaqueCompleteSailModel` trait that maps each opaque type to its mode), and
      each C function is a short explicit wrapper with its own doc comment, so that cbindgen
      includes it, with the documentation, in the header. Each of `steady.rs` and `dynamic.rs` is
      the complete C API of one type.
14. **Python stubs:** the shared methods are repeated in both classes of the `.pyi` file; there
    is no base class or `Union` alias, as neither exists at runtime.
15. **The pystormbird examples are steady** (corrected by the user: both examples that use the
    complete sail model compute steady coefficients and thrust, so they use
    `CompleteSailModelSteady` only). Where the sail settings are set directly (the lift and drag
    curves, and the spin ratio sweep of `compare_tillig_empirical_model.py`), the steady model is
    built without the controller (`model_copy(update={"controller": None})` of the builder), as the
    controller of the default sails would otherwise override the settings in `simulate`. The
    internal state at the maximum set point of `compare_default_sail_models.py` comes from
    `simulate` on the model with the controller, instead of a time-domain controller update on the
    freestream alone. The Python reference adapter picks the class from the actions of each case,
    as the Rust adapter.

Settled with the user (2026-12-10), replacing the open part of 1a part 2:

16. **No setting is rejected by the mode.** `build::<M>()` of the complete sail model (and later of
    the `Simulation`) accepts the same settings in both modes, as both wake types can be used in
    both modes and the line force model is mode-free (see
    [Settings and the mode](#settings-and-the-mode)). (Revised 2026-12-13: except a dynamic wake
    in the steady mode, see [Step 2 decisions](#step-2-decisions), items 17–19.) This makes
    decision 7 permanent. The
    mode-dependent defaults are still needed, and are planned in more detail later.

Settled with the user (2026-12-13), at the start of the FMU split (this settles the FMU items of
[Open decisions](#open-decisions)):

17. **Order of 1e and 1f.** 1e as written ("the shared code moved, checked against the FMU
    reference") is not possible, as the single FMU does not compile, and 1d ruled out a
    temporary internal enum. Instead: **1e** creates the shared crate and turns the existing FMU
    into the dynamic FMU (the steady parts removed), checked against the 6 time-domain reference
    cases with no change in results; **1f** adds the steady FMU, with the 2 steady reference
    cases. Each commit compiles and is checked against the reference.
18. **Names:** the crates `stormbird_lifting_line_steady` and `stormbird_lifting_line_dynamic`
    (the existing crate is renamed, and keeps its change log), the FMU structures (and so the
    model names and the `.fmu` files) `StormbirdLiftingLineSteady` and
    `StormbirdLiftingLineDynamic`, and the shared crate `stormbird_fmu_common`. The crates stay
    separate, with path dependencies, as today (no Cargo workspace).
19. **The steady FMU:**
    - the pose is the rotation only (roll, pitch, heading), no translation inputs;
    - the ship velocity is a plain `ship_speed` input, along the direction of the ship
      (`CompleteSailModel::ship_direction`), as the `ship_speed` argument of the steady
      `simulate`; no body-fixed velocity (e.g., for drift);
    - `sail_model_index` is kept (cheap, and the parameters file format is the same in both FMUs);
    - `time_model_scale` is dropped, as the time has no meaning in a steady simulation;
    - `steady_state_optimize_loading` becomes `optimize_loading`.
20. **The reference harness is copied into each FMU** (it is temporary, and removed in motion
    rework step 12), each with its own cases, reference files and manifest.
21. **1a part 2 is closed** with no further signature changes. (Interpretation, to be reviewed by
    the user: `simulate_with_reference_frame_velocity` of the steady complete sail model still
    panics for a reference frame velocity through the symmetry plane; the steady FMU only uses
    `ship_speed`, whose velocity is horizontal, so it is not affected.) (Settled 2026-12-18: the
    symmetry plane checks are removed, so it no longer panics, see the item about the symmetry plane in `known_missing_features_and_minor_bugs.md`.)
22. **Body-frame outputs** in both FMUs: the forces and moments (in body axes, the moments about
    the body origin), and the `calculated_motion_velocity_angular_*` outputs. The steady FMU has
    body-frame outputs from the start (1f); the dynamic FMU switches in 1g. The
    `calculated_motion_velocity_linear_*` outputs are removed (1g), as there is no translation.
    (Changed in 1g part 5, item 25: they are back, as debug outputs, together with the heave.)
23. **The FMU part of motion rework step 11 is done here, as 1g**, as it changes the same code,
    and users of the FMU get one breaking change instead of two. The design is simplified (the
    user, 2026-12-13): the dynamic FMU only covers the case with body-fixed motion inputs and
    outputs, as cases with motion essentially always need them; the Python API covers other
    cases, as it can convert between frames.
    - **Motion inputs:** the rotation inputs, the body-fixed linear velocity (u, v, w) and the
      body-fixed angular velocity (p, q, r). The translation inputs,
      `motion_velocity_in_body_fixed_frame` (always body-fixed) and
      `use_motion_velocity_linear_as_freestream` (always on) are removed, which replaces the
      rename and the change of default planned in step 11.
    - **The linear velocity is always the reference frame velocity:** `U_ref` is the horizontal
      part of `R · (u, v, w)` (projected onto the plane normal to the up direction), as a
      reference frame velocity through a symmetry plane is an error, and sails on a deck
      symmetry plane with heave, or sway with roll, are typical cases. With given velocities, the
      full (u, v, w) is the total body velocity, so the forces include the vertical part, while
      the geometry does not move vertically (as there is no translation).
    - **`use_motion_velocity` is kept**, as today: given velocities, or finite differences of the
      rotation inputs, as an importer may not want to give the velocities directly. With finite
      differences, the vertical part of the linear velocity input still goes into the body
      velocity (settled with the user, 2026-12-13, at the start of 1g), so the linear velocity
      input is used in the same way in both cases.
    - **Consistency residual:** only the magnitude of the angular part is given as output (the
      linear part has no meaning without translation, apart from the vertical part that is left
      out of the geometry).
    - **Quaternion averaging** of the rotation inputs in the moving average filter is included
      (with the averaging function in stormath).
    - The FMU classes in stormbird_setup follow the two FMUs (1f) and the new inputs (1g).
    - Reference cases that use translation inputs (`fmu_finite_difference_ship_translation_controller`,
      `fmu_added_mass_variable_time_steps`, `fmu_model_switch`) can not be mapped exactly to the
      new inputs, and are regenerated in the commit of the new inputs, with the reason in the
      manifest.
    - (Changed in 1g part 5, item 25: the heave input is added, `use_motion_velocity` is removed,
      the velocity inputs are renamed and both residuals are given. The reason for the horizontal
      `U_ref` given above, the symmetry plane, no longer applies, as the symmetry plane checks are
      removed; the split into horizontal `U_ref` and vertical heave is kept as the design.)
24. **Decided during the implementation of 1g (to be reviewed by the user):**
    - `motion_consistency_residual_angular` is zero without `use_motion_velocity` and in the first
      time step (also after a model switch with another rotation type). The FMU always gives the
      motion to Stormbird as `Given`, so the residual of the solver would otherwise be
      `½ (ω_n − ω_{n−1})` for finite differences, and taken from the builder pose in the first
      step.
    - The residual is in rad/s also with `angles_in_degrees`, as `calculated_motion_velocity_angular_*`
      already was. The user may want both to follow `angles_in_degrees` (a breaking change of the
      calculated output, so best done before the release).
    - The moving average filter averages the body-fixed velocities component by component, and
      the rotations with `Quaternion::average` (Markley et al., 2007, the standard chordal mean),
      after the rotation input is converted with the rotation type of the active sail model.
    - The velocity inputs keep their names (`motion_velocity_linear_*` and
      `motion_velocity_angular_*`), with the body-fixed meaning documented, rather than new names
      such as `u`, `v`, `w`.
    - Not changed (as before 1g): after an error, `calculated_motion_velocity_angular_*` and the
      residual keep their last values, while the README says that all other outputs are zero.
    - (Items about `use_motion_velocity`, the units of the calculated angular velocity and the
      residual, and the names of the velocity inputs are replaced by item 25.)
25. **Rewrite of the motion inputs of the dynamic FMU, 1g part 5 (settled with the user,
    2026-12-18).** The FMU is made for cases where the velocity is known (a rigid body solver, or
    measurements in experiments), so the velocity input is always used, and the translation that
    was removed in part 2 is brought back as heave only:
    - **Inputs:** `rotation_x/y/z` (unchanged), `heave`, `velocity_surge/sway/heave` (u, v, w in
      body axes) and `angular_velocity_roll/pitch/yaw` (p, q, r in body axes, not Euler angle
      rates). The names avoid suggesting Euler rates, and that `heave` and `velocity_heave` are a
      derivative pair (they are not: `ḣ = up · R v`, which includes `u sin θ` with pitch).
    - **Heave is along the `up_direction` of the wind environment, in world axes**, positive up,
      not along the z-axis of the ship. The split into horizontal `U_ref` (from `R v`) and
      vertical heave is in world axes, so a body-z heave would add horizontal motion that is
      already in `U_ref`, and its rate would not be w. Solvers and measurements give a vertical
      position anyway. Clearly marked in the documentation.
    - **`use_motion_velocity` is removed:** always `Given(VelocityInput::Body)`, from the first
      step. Finite differences only for the debug outputs `calculated_motion_velocity_linear/angular_*`
      (body axes; the linear one includes `U_ref`), computed after `set_motion`, so that the
      reference frame velocity of the pending motion is used.
    - **Outputs:** both residual magnitudes, `motion_consistency_residual_linear` (only checks the
      vertical motion, as the horizontal motion is `U_ref` by definition) and
      `motion_consistency_residual_angular`. The debug outputs are zero without a previous input.
      The calculated angular velocity and the angular residual follow `angles_in_degrees`, the
      unit of the angular velocity input they are compared with (decided during the
      implementation, to be reviewed by the user; a breaking change of the calculated output, in
      the same unreleased version).
    - **Reference point and axis conventions are the user's:** the motion input refers to the
      origin and axes of the sail models, and the `up_direction` must match. No offset parameter.
    - The moving average filter filters the heave with the same window as the other inputs.

### Step 1 progress

- [x] 2026-12-09, 1a part 1 (commit `2901732`): `CompleteSailModel<M: SimulationMode>`, the shared methods in
  `mod.rs`, the steady methods in `steady.rs`, the dynamic methods in `dynamic.rs`, and the generic
  `CompleteSailModelBuilder::build::<M>()`. The doc comments of the steady-state calls no longer
  mention a later time step on the same model. Tests and the reference adapter updated (see
  decision 8). Change log entry under the breaking changes in `stormbird/CHANGELOG.md`.
  - Tests: `cargo test --release` in stormbird, also with `--features parallel`,
    `--features single_precision` and `--features padded_spatial_vectors`: all pass (295 tests,
    293 with single precision, and the doc test), including `motion_rework_reference_matches`, so
    the results are unchanged. No new compiler or `cargo doc` warnings. No reference cases changed.
  - Not built: pystormbird, cstormbird and the lifting line FMU, which use the old
    `CompleteSailModel` and are updated in 1b–1d.
- [x] 2026-12-09, 1a part 2 (first commit, `aea0164`): the steady methods renamed, and `set_pose` (steady) /
  `set_motion` (dynamic), see decisions 10 and 11. Tests, the reference adapter, the doc comments
  and the change log (the new entry, and the earlier 0.15.0 entries that named the steady-state
  calls) updated.
  - Tests: as for part 1, all pass, including `motion_rework_reference_matches`. No new compiler
    or `cargo doc` warnings. No reference cases changed.
- [x] 2026-12-09, 1b and 1c (commit `18905e5`): pystormbird and cstormbird with one type per mode (decisions 12–15).
  - pystormbird: `CompleteSailModelSteady` and `CompleteSailModelDynamic` (macro), the `.pyi`
    stubs, the Python reference adapter and the two examples (`compare_default_sail_models.py`,
    `compare_tillig_empirical_model.py`, both steady, decision 15). Compared with the plotted data
    before the change to steady models: the Tillig example is identical; in the default sails
    example, only the suction sail changes (its lift and drag curves, by up to 0.03 in a lift
    coefficient of about 7), as its internal state at the maximum set point now comes from the
    converged steady controller, which includes the induced velocities. Built with maturin in a new venv outside the repository
    (`C:/tmp/sb_venv_work/venv`, Python 3.12, as in the motion rework; the old venv was gone).
    Checked: each class has exactly the methods of its mode; mypy on the stubs; `stubtest` finds
    no signature differences (only the `@final` / `__new__` remarks that the existing `Simulation`
    stub also has); `run_reference.py compare`: all 22 cases match; both examples run.
  - cstormbird: `complete_sail_model/` with `mod.rs` (the opaque types), `shared.rs`, `steady.rs`
    and `dynamic.rs` (41 functions), `lib.rs` re-exports, the tests (both types, a new test of
    `complete_sail_model_steady_set_pose` and of the simple output), the README and its example.
    `cargo test --release`: all pass. The generated header has all 41 functions with their docs,
    and no old names; with gcc, the header and the README example compile, and a
    `CompleteSailModelDynamic*` passed to a steady function is a compile error
    (incompatible pointer types).
  - Change logs of pystormbird and cstormbird: a new breaking-change entry, and the earlier
    0.15.0 entries that named the old class or functions.
  - Not built: the lifting line FMU (see 1d).
- [x] 2026-12-13, 1e (not committed yet): the shared crate and the dynamic FMU (items 17, 18 and
  20).
  - `interfaces/fmus/stormbird_fmu_common` (new library crate, path dependencies, not published):
    `error_codes` (moved from the FMU, with the new `run_guarded` for the `catch_unwind` pattern
    and `check_result`), `sail_models` (`SailModels` with `build::<M>()`, which also checks the
    number of sails, `sail_model_template`, `parameters_path` and `read_parameters`), `inputs`
    (angles, wind, local wing angles and internal states, with the macros
    `local_wing_angle_inputs!` and `section_models_internal_state_inputs!`) and `outputs`
    (`FmuOutputs`, with arrays per sail, and the macro `write_fmu_outputs!`, which copies it into
    the output fields). 9 unit tests, including the macros on a structure with all the fields, a
    dynamic wake rejected by `build::<Steady>()`, and panics turned into error codes.
  - `interfaces/fmus/stormbird_lifting_line` renamed (`git mv`) to
    `stormbird_lifting_line_dynamic`, structure `StormbirdLiftingLineDynamic`, built with
    `build::<Dynamic>()` into `CompleteSailModel<Dynamic>`. Removed: the `steady_state` and
    `steady_state_optimize_loading` parameters, `FmuParameters::check` (only the steady checks),
    and the steady branches in `step`, `update_motion`, `reference_frame_velocity` and
    `elapsed_time_since_previous_step`. The FMU keeps a private `FmuOutputs` and writes it with
    the macro. Decided in the implementation (to be reviewed by the user): the messages on the
    standard error output say "Stormbird lifting line dynamic FMU"; the FMU README also has a
    stale sentence fixed (added mass is correct with variable step sizes since 0.15.0, bug 2).
  - Tests: the four steady tests and the steady case of
    `all_sail_models_are_checked_during_initialization` are removed (they move to the steady FMU
    in 1f); new `steady_state_parameters_give_an_error` (error code 2, unknown field); the tracker
    is reached through `dynamic_state.kinematics`. The 2 steady reference cases (case and
    reference files) are removed from this crate (they are restored from git in 1f), and the
    steady part of `generate_fmu_cases.py` is replaced by a note.
  - `cargo test --release`: all 35 tests pass, including `fmu_motion_rework_reference_matches`
    on the 6 time-domain cases, so the results are unchanged; also with `--features parallel`.
    `cargo check --tests --no-default-features --features fmi3`: compiles. No compiler warnings.
    `cargo fmu-from-struct --release` gives `StormbirdLiftingLineDynamic.fmu`, with the model
    name `StormbirdLiftingLineDynamic` and the same 163 variables as before.
  - stormbird_setup (moved forward from 1f, as the dynamic FMU rejects the steady fields):
    `LiftingLineFmuParameters` renamed to `LiftingLineDynamicFmuParameters`, without the steady
    fields and checks; the `two_moving_wings` example uses it (its parameters only contain fields
    of the dynamic FMU). mypy on the `fmu` module: no issues.
  - READMEs (the FMU, the FMU folder, the shared crate, the reference data, the example and its
    `OspSystemStructure.xml`, the link in cstormbird) and change logs (the dynamic FMU, with the
    new solver defaults of the dynamic mode, stormbird_setup, and the list in the root change
    log). The dynamic FMU README already points to the steady FMU, which follows in 1f.
  - Not updated: the book (step 5).
- [x] 2026-12-13, 1f (not committed yet): the steady FMU, `interfaces/fmus/stormbird_lifting_line_steady`
  (items 19, 20 and 22).
  - `StormbirdLiftingLineSteady`, built with `build::<Steady>()` (a dynamic wake gives error
    code 3 from Stormbird). Parameter: `parameters_path`. Inputs: the wind, `ship_speed`,
    `rotation_x/y/z`, the local wing angles and internal states, `controller_loading` and
    `sail_model_index`. Outputs: as the dynamic FMU, without the `calculated_motion_velocity_*`
    outputs, with the forces and moments in the body frame (the result of `simulate` as it is).
    Parameters file: `sail_model`, `angles_in_degrees` and `optimize_loading`. Each step sets the
    pose (rotation, no translation), sets the wing angles and internal states from the inputs
    (without a controller, or in the first step of a model), and calls `simulate` or
    `simulate_optimal` with the ship speed; the time and the step size are not used. A model
    switch activates a fresh copy (no state to carry over).
  - Decided in the implementation (to be reviewed by the user):
    - The rule for the wing angle and internal state inputs is the one of the old steady state
      mode (used without a controller in every step, and with a controller only in the first step
      of a model), so that the results are the same.
    - The check for a zero felt velocity (zero outputs, no error) is done in world axes, as the
      true wind at the control points minus the ship velocity.
    - New error code 15 for a ship speed or rotation that is not finite (the old FMU had no check
      of the rotation).
    - The messages say "Stormbird lifting line steady FMU".
  - Tests (19): the result matches `simulate` and `simulate_optimal` of the complete sail model
    with a rotated pose (forces and moments in the body frame), the result does not depend on the
    time or earlier steps, the outputs are in the body frame (a heading with the wind turned with
    it gives the same forces; the wind direction is positive around −z, the heading around +z),
    calm wind with a ship speed, input power, the error codes (1, 2 also for the parameters of the
    dynamic FMU, 3 also for a dynamic wake in a list, 13, 14, 15 for the wind, the ship speed and
    the rotation, 11 for a panic), the multiple sail models, and the errors in the sail models with
    their location.
  - Reference harness (item 20): a copy of the dynamic FMU harness, with the 2 steady cases and
    their reference files restored unchanged from git, and the steady part of the case generator
    (checked to reproduce both case files exactly). The adapter removes `steady_state`, renames
    `steady_state_optimize_loading` to `optimize_loading`, maps the linear motion velocity (the old
    ship velocity in world axes) to `ship_speed` as its projection onto `ship_direction`, with a
    check that the mapping is exact, and requires zero translation and angular velocity. The body
    outputs are compared with the `Body` reference, and converted with the pose for `Global`; the
    `calculated_motion_velocity_*` series are checked to be zero in the reference. Both cases
    match (largest difference about `1e-11` on forces of about `1e3`, in both frames), so the
    results are unchanged apart from the frame of the outputs.
  - `cargo test --release`: all pass (also with `--features parallel`); `fmi3` compiles; no
    warnings. `cargo fmu-from-struct --release` gives `StormbirdLiftingLineSteady.fmu`, with 148
    variables (the 163 of the dynamic FMU, without `time_model_scale`, the translation, the motion
    velocity and the calculated motion velocity, and with `ship_speed`). The dynamic FMU and the
    shared crate still pass.
  - stormbird_setup: new `LiftingLineSteadyFmuParameters` (no check of the lifting line settings,
    as Stormbird reports a dynamic wake). Checked end to end: a file written by it runs in the
    steady FMU (with a temporary test, removed). mypy on the `fmu` module: no issues.
  - README, change log (a new FMU, with the differences from the old steady state mode), the
    reference README, and the root change log list. Not updated: the book (step 5).
- [x] 2026-12-13, 1g (each part in its own commit; 1e and 1f committed together in `1b8ae3d`):
  - [x] Part 1, body-frame outputs of the dynamic FMU (item 22): the result is given to the
    outputs as it is (no `to_world()`), and `calculated_motion_velocity_angular_*` is the body
    angular velocity of the finite-difference motion. The harness compares the outputs with the
    `Body` reference directly and converts them for `Global` (`F_W = R F_B`,
    `M_W = R M_B + t × F_W`, and `ω_W = R ω_B` for the calculated angular velocity, which the
    reference has in world axes). All 6 cases match without any regenerated reference file, so
    the outputs are the old outputs in another frame. Checked that the comparison is sensitive to
    the conversion (dropping the `t × F` term gives 273 differences, and not rotating the forces
    621). New test `the_outputs_are_in_the_body_frame` (a heading with the wind turned with it
    gives the same outputs). README, change log (a breaking-change entry, and the entry on
    `output_coordinate_system` corrected) and the harness README updated.
  - [x] Part 2, body-fixed motion inputs without translation (item 23): the translation inputs,
    `calculated_motion_velocity_linear_*`, `motion_velocity_in_body_fixed_frame` and
    `use_motion_velocity_linear_as_freestream` are removed. The motion is always given as
    `BodyVelocityInput::Given(VelocityInput::Body)` with the linear velocity input and, with
    `use_motion_velocity`, the angular velocity input, or otherwise the finite-difference angular
    velocity (zero in the first step); `U_ref` is the horizontal part of `R (u, v, w)`
    (`project_on_plane` with the up direction, which gives an exact zero for the default up
    direction, as the symmetry check needs). The input filters drop the translation. Tests:
    the translation tests are rewritten with rotation or velocity inputs, and new tests
    `linear_velocity_input_gives_the_reference_frame_velocity` (both values of
    `use_motion_velocity`) and `vertical_velocity_with_a_symmetry_plane`. The harness maps the old
    inputs (`LegacyMotion`: the old world linear velocity of the sails, `v_B = R_nᵀ v_W`, and a given
    angular velocity in the same way) and skips the removed output. 5 of 6 reference files are
    regenerated, with the reason in the manifest: in 4, only the heave can not be mapped (with
    `translation_z` set to zero, the old FMU, run in a separate worktree, and the new agree to below
    `1e-10`; largest change a few `1e-3` of the forces in the `Body` outputs), and in
    `fmu_moving_average_heading_across_pi`, the filter averages the body-fixed velocity instead of
    the translation (up to `1.2e-1`; without the filter, below `1e-12`).
    `fmu_given_body_velocity_as_freestream_degrees` is unchanged. stormbird_setup (the two fields
    removed, mypy clean), the `two_moving_wings` example (translation connections and the flag
    removed; checked end to end with a parameters file written by stormbird_setup, with a temporary
    test, removed), README and change logs updated. 157 variables in the packaged FMU.
  - [x] Part 3, the angular consistency residual output (item 23):
    `motion_consistency_residual_angular`, the magnitude of the angular part of the residual of
    the motion that the next step uses (`motion_preview`), in rad/s as the calculated angular
    velocity. Zero without `use_motion_velocity` (finite differences are consistent by definition,
    as the motion rework plan says for `FiniteDifference` input; the FMU always gives the motion as
    `Given`, so the residual of the solver would otherwise be the first-order
    `½ (ω_n − ω_{n−1})`), and in the first time step (no previous input; the residual would be
    taken from the builder pose). New tests: a consistent yaw rate with roll gives zero to
    round-off, an angular velocity in world axes instead of body axes gives the injected error,
    and finite differences give zero. The harness does not record it (not in the reference).
    README and change log updated; 158 variables in the packaged FMU.
  - [x] Part 4, quaternion averaging of the rotation input filter (item 23): new
    `Quaternion::average` in stormath, with the method of Markley et al. (2007) (the eigenvector
    with the largest eigenvalue of `Σ q_i q_iᵀ`, with a small cyclic Jacobi solver for the
    symmetric 4×4 matrix, as stormath has no eigensolver), and tests (one rotation, both signs;
    rotations around a common axis, also across ±π and with mixed signs; headings across ±π;
    independence of the order and the minimum of the chordal cost), which also pass with
    `single_precision`. The FMU converts the rotation input to a quaternion with the rotation type
    of the active sail model, the filter averages the quaternions over the window, and the pose is
    set from the quaternion (bit-identical to the Euler-angle path without the filter: the 5
    unfiltered cases are unchanged). The angle unwrapper is removed. Only
    `fmu_moving_average_heading_across_pi` changes, by up to `1e-3` of the forces and moments (roll
    and heading change at the same time, so the two averages differ at second order), and is
    regenerated with the reason in the manifest. README and change logs (FMU and stormath)
    updated. The steady FMU and the shared crate still pass.
  - [x] 2026-12-18, part 5, rewrite of the motion inputs (item 25), not committed yet: the
    `heave` input (translation along the up direction), the renamed velocity inputs, always used,
    `use_motion_velocity` removed, the debug outputs `calculated_motion_velocity_linear_*` (back)
    and `motion_consistency_residual_linear` (new), and the heave in the input filters. Tests:
    the tests that relied on finite-difference angular velocities give consistent angular
    velocity inputs and check the residual; new tests `heave_is_along_the_up_direction` (with the
    up direction along −z, a heave with roll moves the sails along −z only),
    `consistent_heave_gives_zero_residual` (pitch, surge and w, with the heave rate `up · R v`:
    zero residual, and the debug linear velocity is the input) and
    `heave_velocity_with_the_wrong_sign_gives_a_residual` (recovers `2 w cos θ`);
    `vertical_velocity_with_a_symmetry_plane` became `heave_with_a_symmetry_plane`, and
    `finite_differences_give_zero_residual` is removed. The harness maps `translation_z` to the
    heave, and computes the finite-difference angular velocity with the log map for the cases
    without a given angular velocity. All 6 reference files are regenerated, with the reasons in
    the manifest: the 4 heave cases now agree with the reference from before part 2 (the old FMU
    with translation) to below `1e-12` in the `Body` outputs; in the filter case, the filter now
    averages the angular velocity instead of the FMU taking the finite difference of the filtered
    rotation (up to `3e-2`; without the filter, before and after agree to below `1e-15`, checked in
    a separate worktree); in the freestream case only the calculated linear velocity changes.
    stormbird_setup (`use_motion_velocity` removed), the `two_moving_wings` example (the motion
    table and the tabulated motion FMU give the angular velocity and the heave, and the tabulated
    motion FMU now gives its outputs at the end of each step and at the start time; run end to end
    with cosim: no errors, angular residual about 0.1 % of the roll rate after the first steps),
    README, change logs (FMU and stormbird_setup) and the harness README updated. The dynamic FMU
    passes with and without `parallel`, and compiles with `fmi3`; the steady FMU still passes.
    The book (`fmu_version.md`, `complete_sail_model.md`) is left for step 5.

### Step 2 decisions

Settled with the user (2026-12-12), at the start of step 2:

1. **Step 2 before the end of step 1.** Step 1 is left with its open parts (any other signature
   changes in 1a part 2, and the FMU split in 1e and 1f), and step 2 is started.
2. **2a only adds the mode, splits the methods and renames lightly**, as 1a part 1 did for the
   complete sail model. The further clean-up of the dynamic parts of the `Simulation` comes later.
   Nothing is done with the builders (apart from `build::<M>()`, which is needed to build a
   simulation in a mode) or the wake models.
3. **Rust only.** The interfaces (pystormbird, cstormbird) are updated in a later session, and do
   not compile until then (as decided for step 1, item 2).
4. **`do_steady_state_step` is replaced by `solve(freestream_velocity, reference_frame_velocity)`**
   in the steady mode, without time and time step.
5. **The time of a steady result.** `solve` gives a result with time zero. The steady
   `simulate*` methods of the complete sail model still overwrite it with the iteration number,
   as before, so that the reference harness (which stores the iteration number as the time of
   the steady cases) is unchanged. **Temporary**, marked in the code: removed with the
   steady-state update of the wake, when the reference cases are allowed to change. (Since
   2026-12-13: removed in the clean-up after 2c, as the steady-state update was dropped, item 17.)

Decided during 2a (to be reviewed by the user):

6. **Files** as for the complete sail model: `simulation/mod.rs` (the structure and the shared
   methods), `simulation/steady.rs` and `simulation/dynamic.rs`. The module path
   (`lifting_line::simulation::Simulation`) is unchanged.
7. **The split of the methods:**
   - Steady: `solve` and the new `set_pose(PoseInput)` (as in the complete sail model, as
     `set_motion` is dynamic only). `CompleteSailModel<Steady>::set_pose` calls it.
   - Dynamic: `set_motion`, `do_step`, `reference_frame_velocity`, `motion_preview`,
     `motion_preview_with_reference_frame_velocity`, `set_reference_frame_velocity_of_next_step`,
     `finite_difference_motion_preview`, `advance_motion`, `continue_motion_from` (which now takes
     a `Simulation<Dynamic>`) and the private `flow_acceleration`.
   - Shared: `new_from_string`, `from_parts`, `check_reference_frame_velocity`,
     `get_freestream_velocity_points`, `wake_as_vtk`, `dynamic_wake_as_vtk`, `induced_velocities`,
     and the private `initialize`.
8. **The shared core without `use_history`.** The private `solve_time_step` is split into two
   shared private parts, `solve_circulation` (initialization, wake update, solver) and
   `result_from_solution` (forces and the update of the dynamic stall state). The flow
   acceleration is computed between them by each mode: from the tracker in `do_step`, zero in
   `solve`. The reset of the flow history at the initialization moved from `initialize` to
   `do_step`, before the solve (the history is not used in between, so the results are the same).
   The `use_history` flag is therefore removed.
9. **The time step of the dynamic wake in the steady mode.** The constant `STEADY_STATE_TIME_STEP`
   (1.0) moved from the steady complete sail model to `Simulation<Steady>`, where it is the time
   step that `solve` gives to the wake update and the dynamic stall models. **Temporary**, until
   the steady-state update of the wake. (Since 2026-12-13: removed in 2c, item 23.)
10. **The state is unchanged** (superseded in 2b, see item 12): the kinematics tracker, the pending
    motion, the reference frame velocity and `first_time_step_completed` stay in both modes
    (documented as only used in the dynamic mode), and `_mode: PhantomData<M>` is a private field.
    `steady_mode` in the builder and the tracker is unchanged.
11. **Tests and the reference adapter.** Tests that name the type use `Simulation<Dynamic>`, and
    `build::<Dynamic>()` where the mode is not inferred. The reference adapter builds the
    `Simulation` cases in the dynamic mode; for the steady complete sail model cases, the motion
    of a step is given to the steady simulation with `set_pose` only (a small `SetMotion` trait in
    the adapter), as the steady-state calls of the reference never used the rest of the motion
    input.

Settled with the user (2026-12-12), for 2b, after a review of the fields of the `Simulation`:

12. **Dynamic only:** `kinematics` (`KinematicsTracker`), `pending_motion` and
    `reference_frame_velocity`. None of them is read by the steady mode or the shared code. They
    stay three separate fields (`kinematics` is public and used directly, e.g., by the FMU tests),
    not one combined structure. The `reference_frame_velocity` of the `SimulationBuilder` is
    allowed and unused in the steady mode (still checked against the symmetry plane), as decided
    in [Settings and the mode](#settings-and-the-mode).
13. **Not yet: `previous_circulation_strength` and `first_time_step_completed`.** Both are tied to
    the steady-state update of the wake, and are decided in that step (since 2026-12-13: decided
    in items 21 and 22, as the steady-state update was dropped):
    - `previous_circulation_strength` is the initial solution of the `Iterative` solver. In the
      steady mode, the controller iterations of the complete sail model use it as a warm start
      between the calls, and with the default dynamic settings (40 iterations, damping 0.05), one
      call does not converge, so the steady result depends on it. When a steady solve converges on
      its own, it is only a speed-up in the steady mode (which may be kept, e.g., as an initial
      guess with another name), and the time history of the solution in the dynamic mode.
    - `first_time_step_completed` controls the initialization: the dynamic wake is built from the
      current inflow, the dynamic stall models are reset, the previous circulation is set to zero,
      and the freestream at the wake points is not used in the first call. In the steady mode,
      only the wake initialization matters, and it is why a steady solve with a dynamic wake
      depends on earlier calls (a new wind condition does not rebuild the wake). A true steady
      solve has no "first step": the wake is either rebuilt in each call, or updated with its own
      steady-state update (see [Open decisions](#open-decisions)). In the dynamic mode, it may
      become an explicit restart method (as `do_multiple_steps` uses it).
14. **`steady_mode` is removed** from the `SimulationBuilder` and the `KinematicsTracker` (with its
    branches), as a steady simulation no longer has a tracker. It was added in the unreleased
    0.15.0, and was only used in the tests of the core crate, so its change log entry is removed.
    The test of the steady mode of the tracker is replaced by a test of the steady `solve`
    (`steady_solve_uses_no_history`), and the bug 9 test no longer compares the tracker of a
    steady model, which no longer exists.

Decided during 2b (to be reviewed by the user):

15. **`SimulationMode::dynamic_only(make)`**, a constructor of the `DynamicOnly` value: `make()` in
    the dynamic mode, and `NotUsed` in the steady mode, without calling `make`. The bound `Default`
    is removed from `DynamicOnly<T>` (both on `T` and on the value), as the `KinematicsTracker` has
    no meaningful default (it needs the initial pose and wing angles), so generic code creates the
    value with `dynamic_only` instead of `Default::default()` (a small change of step 0; the
    module documentation, the doc test and the unit tests are updated, with a new test that the
    value is only made in the dynamic mode). The sketch in
    [Building block 1](#building-block-1-a-sealed-mode-trait-with-empty-marker-types) still shows
    the original bound, and has a note about it.
16. **`from_parts` creates the dynamic state**: the tracker starts at the pose and the wing angles
    of the line force model, and the reference frame velocity is the value from the builder. The
    builder no longer creates the tracker. The `_mode: PhantomData<M>` field is removed, as the
    dynamic-only fields use `M`.

Settled with the user (2026-12-13), for 2c, replacing the steady-state update of the dynamic wake:

17. **No steady mode for the dynamic wake.** The plan assumed that `steady_state_strength_update`
    made a steady version of the dynamic wake straightforward. It does not: the setting only
    changes how the strength is spread along the wake (every row gets the strength of the first
    panel, and the frozen wake treats each strip as one unknown), while the shape of the wake is
    still found by time integration (`stream_free_wake_points_based_on_stored_velocity` moves the
    points with `time_step * velocity`, the induced velocities at the wake points are only used
    after `number_of_time_steps_completed > 2`, the first wake points use shape damping, and the
    initialization uses a time step). In addition, the solver iterations on a frozen wake and the
    updates of the wake between time steps are clearly separated. A true steady-state update
    would be a large new feature. Today's steady solve with a dynamic wake is not a true steady
    solve either (`STEADY_STATE_TIME_STEP = 1.0`, and the wake is only built in the first call, so
    the result depends on earlier calls). Therefore:
    - the steady mode only uses the quasi-steady wake;
    - `steady_state_strength_update` stays a setting of the dynamic wake, as a special case for
      time-domain simulations (also used by the actuator line lifting line correction,
      `StraightPanelWake`). A converged dynamic wake is found with a `Simulation<Dynamic>` at
      constant input;
    - the name `QuasiSteadyWake` is kept, as it is also used in the dynamic mode.
18. **The wake type is an associated type of `SimulationMode`** (option 1 of three that were
    discussed): `type LiftingLineWake: WakeModel + Clone + Debug`, with `QuasiSteadyWake` for
    `Steady` and `WakeData` (unchanged) for `Dynamic`. A struct field can only depend on a
    generic parameter through an associated type, so the choice was only which trait holds it.
    Rejected: a local lifting line trait (an extra bound on every generic type and function above
    the simulation, e.g., `CompleteSailModel<M>`), and a generic `SteadyOr<S, D>` type on
    `SimulationMode` (opaque in shared code, so the shared wake methods and the construction
    would be written per mode). The central trait stays small, but may hold small
    mode-dependent items like this, and the solver defaults (see
    [Builders and mode-dependent defaults](#builders-and-mode-dependent-defaults)).
19. **A build error for a steady simulation with a dynamic wake.** The builder stays
    mode-independent (the setup is JSON), so the check is at runtime, in `build::<Steady>()`.
    The `WakeModel` trait has a constructor, `from_settings(&SimulationSettings, &LineForceModel)
    -> Result<Self, Error>`; `QuasiSteadyWake::from_settings` returns the error for
    `SimulationSettings::Dynamic`, and `WakeData::from_settings` builds both wake types, as
    today. The error message points to the alternatives (quasi-steady settings, or a dynamic
    simulation). The error propagates to `CompleteSailModelBuilder::build::<Steady>()`, the steady
    Python and C constructors, and the steady FMU (which drops its own check, error code 3).
    `WakeModel` also has the shared methods `symmetry_condition`, `induced_velocities` and
    `wake_as_vtk`, so these stay shared in `Simulation<M>`. Change log: a breaking-change entry
    (a steady solve with a dynamic wake was possible in Rust before).

Proposed in the evaluation (2026-12-13), details settled at the start of 2c:

20. **The wake update moves out of the shared core.** The `match` on the wake in
    `solve_circulation` moves to the mode-specific methods: the steady `solve` rebuilds the
    quasi-steady wake, and the dynamic `do_step` keeps the full `WakeData` path (the freestream
    at the wake points, the first step). The shared core is the solve on the frozen wake, the
    strength update after the solve and `result_from_solution`. In the steady mode,
    `get_freestream_velocity_points` returns only the control points.
21. **`first_time_step_completed`**: in the steady mode, the first call only resets the dynamic
    stall models and the previous circulation, so the flag becomes dynamic only (in 2c, or in the
    clean-up after it). This settles the steady part of item 13.
22. ~~**`previous_circulation_strength` stays in both modes**~~ (superseded by item 24: it is
    dynamic only).
23. **`STEADY_STATE_TIME_STEP` is removed.** It is no longer needed for the wake. It is also the
    time step of the dynamic stall models in `solve`, but a steady simulation can not have
    dynamic stall today, as `check_settings` rejects dynamic stall with quasi-steady settings.
    If that check is removed (see [Open decisions](#open-decisions)), the steady solve must skip
    the dynamic stall update explicitly, so the two are linked (step 4 at the latest).

Settled with the user (2026-12-13), after an overview of the open questions of step 2 (items
20, 21 and 23 are confirmed, item 22 is replaced):

24. **General rule: every field of `Simulation<M>` that a truly steady case does not need is
    dynamic only**, so that it is as clear as possible which state belongs to which mode. Shared:
    `line_force_model`, the wake (`M::LiftingLineWake`), `frozen_wake` and `solver`. Dynamic only:
    `kinematics`, `pending_motion`, `reference_frame_velocity`, `first_time_step_completed` and
    `previous_circulation_strength`. (The dynamic stall state in the line force model follows in
    step 4.)
25. **The dynamic-only fields are grouped** in one structure, `M::DynamicOnly<DynamicState>`
    (name to be confirmed in the implementation), instead of separate `DynamicOnly` fields. This
    replaces the "three separate fields" part of item 12; direct users of the tracker (e.g., the
    FMU tests) go through the group.
26. **No previous circulation in the steady mode.** Each steady solve starts without the previous
    solution, so the same input gives the same result. `reset_previous_circulation_strength` is
    removed (Rust field access, Python and C): a user who wants to step a simulation forward, also
    with large time steps and a quasi-steady wake, uses the dynamic mode. The steady reference
    cases use the `Linearized` solver, so their results do not change.
27. **`first_time_step_completed` becomes a private flag** in the dynamic state, with a public
    `restart()` on `Simulation<Dynamic>` (used by `do_multiple_steps`, instead of setting the
    field).
28. **No dynamic stall in the steady mode**: the steady solve does not set the dynamic stall time
    step or update its state, and `STEADY_STATE_TIME_STEP` is removed (item 23). The
    `check_settings` rule against dynamic stall with quasi-steady settings is kept until step 4,
    when the dynamic stall state moves. (Done in step 4: the rule is removed, and a steady
    simulation has no dynamic stall state, see [Step 4 decisions](#step-4-decisions).)
29. **Clean-up after 2c:** the time of a steady result is zero (the complete sail model no longer
    writes the iteration number into it; the two steady reference cases are regenerated, in their
    own commit, and recorded in the manifest), and the reset of the dynamic stall models before
    each controller iteration of the steady complete sail model is removed.
30. **Solver defaults** (for the planning of the defaults):
    - the iterative solver: `start_with_linearized_solution` on in the steady mode, off in the
      dynamic mode; `use_raw_circulation_during_iterations` off in both; the iterations and the
      damping factor as decided 2026-12-08 (1000 and 0.04 steady, 20 and 0.25 dynamic; the
      dynamic damping factor was changed to 0.05 in item 38);
    - the default solver variant: `Linearized` in the steady mode, `Iterative` in the dynamic mode
      for both wake types (a change in results for a quasi-steady wake in the dynamic mode that
      relies on the default, in the same commit as the other new defaults);
    - the settings JSON keeps the `SimulationSettings::QuasiSteady` / `Dynamic` enum (now only the
      choice of the wake), and `QuasiSteadySolverBuilder` and the serialized `Solver` are merged
      into one `SolverBuilder` with `Option` fields where the default depends on the mode;
    - how the defaults sit on `SimulationMode` (associated constants or functions) is picked in
      the implementation.
31. **The mode types are exported in the `common_utils` prelude** (open since step 0).

Settled with the user (2026-12-13), for the solver builders with mode-dependent defaults (2e),
from a design that was reviewed first:

32. **One `SolverBuilder`** (`Iterative(IterativeBuilder)` / `Linearized(Linearized)`) replaces
    `QuasiSteadySolverBuilder` and the serialized `Solver`, and `IterativeBuilder` replaces
    `QuasiSteadyIterativeBuilder`. `QuasiSteadySettings.solver` and `DynamicSettings.solver` are
    `Option<SolverBuilder>`: `None` gives the default variant of the mode (`Linearized` steady,
    `Iterative` dynamic). The JSON keys are unchanged, so existing setup files still load.
33. **`Option` only where the default depends on the mode**: `max_iterations_per_time_step`
    (1000 / 20), `damping_factor` (0.04 / 0.05, see item 38) and `start_with_linearized_solution` (true /
    false), serialized with `skip_serializing_if = "Option::is_none"`. The other fields keep plain
    serde defaults; `use_raw_circulation_during_iterations` (false) is now also available with the
    quasi-steady wake.
34. **The defaults are on `SimulationMode`**: an associated constant with the iterative defaults
    (a small `IterativeSolverDefaults` structure in the solver module) and `default_solver()`.
    `SolverBuilder::build::<M>()` and `IterativeBuilder::build::<M>()` fill them in. The built
    `Solver` and `Iterative` are runtime values, without serde. No `resolved::<M>()`: the doc
    comments state both defaults, and `Simulation::solver` shows the values that are used.
35. **stormbird_setup follows the Rust defaults.** The Rust side is the source of truth, and
    stormbird_setup is only an interface to the Rust settings, without hard-coded defaults (its
    `Iterative` had 20 and 0.1, out of sync with Rust). The mode-dependent fields and the solver
    are optional (`None`), serialized with `exclude_none`, and
    `use_raw_circulation_during_iterations` is added. The default sails keep their explicit
    values. This changes the results for stormbird_setup users that relied on its defaults
    (stated in its change log).
36. **Two commits**: first the new builders with today's defaults (a temporary rule that depends
    on the wake type, so that nothing changes), then the mode defaults, with the change in results
    (tests that relied on the old defaults, change logs).
37. **`SimulationSettings` keeps its variants** (decision 30); the doc comments state that the
    variant chooses the wake (and that only `QuasiSteady` can be used in the steady mode), not the
    mode.

Settled with the user (2026-12-13), during the implementation of 2e:

38. **The dynamic damping factor is 0.05, not 0.25** (option A). With the mode defaults, the
    dynamic part of `compare_models::steady_lift` (64 strips, aspect ratio 5, dynamic wake) did
    not converge (lift coefficient 0.63 against 1.01 from theory, residual 0.95). A scan in the
    time domain (20 iterations per time step, 200 time steps, both wakes) showed that the
    iterations only converge for a damping factor below a limit that decreases with the width of
    the strips relative to the chord:

    | Aspect ratio, strips (strip width / chord) | 0.05 | 0.1 | 0.15 | 0.25 |
    |---|---|---|---|---|
    | 5, 8 or 16 (≥ 0.31) | ok | ok | ok | ok |
    | 5, 32 (0.16) | ok | ok | ok | diverges |
    | 5, 64 (0.08) | ok | diverges | diverges | diverges |
    | 2, 16 (0.125) | ok | ok | ok | diverges |
    | 2, 32 (0.06) | ok | diverges | diverges | diverges |
    | 2, 64 (0.03) | diverges | diverges | diverges | diverges |

    The dynamic defaults are therefore 20 iterations and a damping factor of 0.05 (the old
    damping factor of the dynamic settings, with fewer iterations). A damping factor that depends
    on the discretisation is a possible later feature, revisited by the user later (see
    [Open decisions](#open-decisions)).

Made during the implementation of the interfaces of step 2, **to be reviewed by the user**:

39. **Names**: `SimulationSteady` / `SimulationDynamic` in Python, and
    `LiftingLineSimulationSteady` / `LiftingLineSimulationDynamic` with the prefixes
    `lifting_line_simulation_steady_*` / `lifting_line_simulation_dynamic_*` in C, following
    decision 12 of step 1 (mode last in the name) and the old names.
40. **Shared functions in both modes**: construction, the counts, the freestream velocity points,
    the wing angles, the internal states (all variants), `set_inflow_corrections` (Python),
    `induced_velocities` and the wake output (Python). Steady only: `set_pose(translation,
    rotation)` and `solve`. Dynamic only: `set_motion`, `reference_frame_velocity` (Python),
    `do_step`, the new `restart`, and `has_dynamic_wake` (C; a steady simulation always has the
    quasi-steady wake). `reset_previous_circulation_strength` is removed in both interfaces
    (item 26).
41. **The steady `solve` takes the reference frame velocity**, and checks it against the symmetry
    plane first, through `Simulation::check_reference_frame_velocity`, which is now public (the
    core `solve` does not check it, as for `CompleteSailModel<Steady>`, which checks before it
    calls `solve`). In Python, it is a keyword argument with
    zero as default; in C, a required pointer to 3 doubles (no null for zero, to keep the C
    function explicit). (2026-12-18: the check, and the public
    `Simulation::check_reference_frame_velocity`, are removed, together with the other symmetry
    plane checks, see the item about the symmetry plane in `known_missing_features_and_minor_bugs.md`.)
42. **C layout as for the complete sail model**: `lifting_line/simulation/` with `mod.rs` (the
    opaque types, an `OpaqueSimulation` trait with `type Mode`, the velocity constants and the
    shared helpers), `shared.rs` (generic implementations) and `steady.rs` / `dynamic.rs` (the
    explicit wrappers). The shared wrappers of the two files are the same apart from the names.
    The local copy of `write_vectors` is replaced by the one in `ffi_utils`.
43. **Examples**: `rotor_sails/deybach_wind_tunnel` and `wing_sails/single_element` use
    `SimulationSteady.solve` in their quasi-steady branch (one `do_step` with `time_step = 1.0`
    before) and `SimulationDynamic` in their dynamic branch; `suction_sails/turbosail` is steady.
    `wing_sails/interaction` stays dynamic, although it is a steady case (a quasi-steady wake
    stepped 100 times at a fixed pose), as a change to the steady mode changes the solver (the
    steady default is `Linearized`) and therefore the results of a paper comparison; it can be
    changed later. The other examples are time-domain simulations, and use `SimulationDynamic`.
44. **The force tuning in stormbird_setup uses `SimulationSteady.solve`**, as it reset the
    previous circulation before each evaluation to get a steady result. The tuner already
    requires quasi-steady settings.
45. **The book is left for step 5** (it still uses the old names of both the complete sail model
    and the simulation).

### Step 2 progress

- [x] 2026-12-12, 2a (commit `f3961e0`, together with 2b): `Simulation<M: SimulationMode>` in
  `lifting_line/simulation/` (`mod.rs`, `steady.rs`, `dynamic.rs`),
  `SimulationBuilder::build::<M>()`, `CompleteSailModel<M>` holds a `Simulation<M>` and its steady
  `simulate*` call `solve` (decisions 4–11). Change log: a new breaking-change entry, and the
  earlier 0.15.0 entries that named `do_steady_state_step`.
  - Tests: `cargo test --release` in stormbird, also with `--features parallel`,
    `--features single_precision` and `--features padded_spatial_vectors`: all pass (295 tests,
    293 with single precision, and the doc test), including `motion_rework_reference_matches`, so
    the results are unchanged. No new compiler or `cargo doc` warnings. No reference cases
    changed.
  - Not built: pystormbird and cstormbird (their `Simulation` is updated later), and the lifting
    line FMU (see 1d).
- [x] 2026-12-12, 2b (commit `f3961e0`, together with 2a): the time history only in the dynamic
  mode (decisions 12–16): `M::DynamicOnly<T>` fields in `Simulation<M>`,
  `SimulationMode::dynamic_only`, and `steady_mode` removed from the `SimulationBuilder` and the
  `KinematicsTracker`. Change log: the `Simulation<M>` entry, the `simulation_mode` entry and the
  wing angle rate entry updated, and the `steady_mode` entry removed.
  - Tests: `cargo test --release` in stormbird, also with `--features parallel`,
    `--features single_precision` and `--features padded_spatial_vectors`: all pass (295 tests,
    293 with single precision, and the doc test), including `motion_rework_reference_matches`, so
    the results are unchanged. No new compiler or `cargo doc` warnings. No reference cases
    changed.
  - Not built: pystormbird, cstormbird and the lifting line FMU, as in 2a.
- [x] 2026-12-13, 2c (commit `c6be8db`): the wake per mode and the dynamic state (items 17–28).
  - `SimulationMode::LiftingLineWake` (`QuasiSteadyWake` / `WakeData`), and the `WakeModel` trait
    in `lifting_line::wake` (`from_settings`, `symmetry_condition`, `freestream_velocity_points`,
    `induced_velocities`, `wake_as_vtk`; exported in the wake prelude). The inherent methods of
    `WakeData` with these names moved into the trait. `QuasiSteadyWake::from_settings` gives the
    error for dynamic settings, so `build::<Steady>()` rejects a dynamic wake.
  - `DynamicState` (in `simulation/dynamic.rs`), the field `Simulation::dynamic_state`
    (`M::DynamicOnly<DynamicState>`), with `kinematics` and `previous_circulation_strength`
    public, and the pending motion, the reference frame velocity and the first-step flag private.
    New `Simulation<Dynamic>::restart`, used by `CompleteSailModel::do_multiple_steps`.
  - The shared core is `solve_with_frozen_wake` (rotation of the frozen wake to body axes, and the
    solver) and `get_freestream_velocity_points` (through `WakeModel::freestream_velocity_points`).
    `initialize`, the wake update and the dynamic stall updates moved to `dynamic.rs`; the steady
    `solve` rebuilds the quasi-steady wake, starts the solver from zero, and does not use dynamic
    stall. `result_from_solution` and `STEADY_STATE_TIME_STEP` are removed.
  - Tests: new `steady_simulation_requires_quasi_steady_wake` and `steady_solve_is_repeatable`
    (iterative solver with 5 iterations, a solve after another condition gives exactly the same
    result). The tests that read `previous_circulation_strength` use `dynamic_state`.
  - `cargo test --release` in stormbird, also with `--features parallel`,
    `--features single_precision` and `--features padded_spatial_vectors`: all pass (297 tests,
    295 with single precision, and the doc test), including `motion_rework_reference_matches`, so
    the results are unchanged. No new compiler or `cargo doc` warnings. No reference cases changed.
  - Change log: the `Simulation<M>` entry (dynamic state, wake per mode, steady solve without
    state), the `KinematicsTracker` entry and the `simulation_mode` entry.
  - Not built: pystormbird, cstormbird and the lifting line FMU (the FMU tests use
    `simulation.kinematics`, to be updated with the FMU split).
- [x] 2026-12-13, 2e part 1 (commit `818bed9`): `SolverBuilder` and `IterativeBuilder` (items
  32–34, 37), with the old defaults reproduced by a temporary rule on the wake type. All tests
  pass unchanged.
- [x] 2026-12-13, 2e part 2 (commit `2a48ed4`): the mode defaults (items 34, 35 and 38).
  - `SimulationMode::ITERATIVE_SOLVER_DEFAULTS` (1000 / 0.04 / linearized start steady, 20 / 0.05
    / no linearized start dynamic) and `SimulationMode::default_solver` (`Linearized` steady,
    `Iterative` dynamic); `SolverBuilder::build::<M>()` and `IterativeBuilder::build::<M>()`.
    The temporary rule of part 1 is removed.
  - Tests that relied on the old defaults: `compare_models::steady_lift` and
    `coordinate_systems` were steady cases run as time steps at time zero, and are now true
    steady solves (`build::<Steady>()` and `solve`); `added_mass_steady_turn`,
    `inflow_corrections` and `steady_state_result_matches_the_final_sail_settings` set the
    linearized solver they used before explicitly (they test added mass, the corrections and the
    steady result against a time step, not the solver); `no_self_induced_velocity_quasi_steady`
    sets the iterations and damping it used before (1000 and 0.04). The dynamic part of
    `steady_lift` converges with the dynamic defaults (item 38).
  - `cargo test --release` in stormbird, also with `--features parallel`,
    `--features single_precision` and `--features padded_spatial_vectors`: all pass, including
    `motion_rework_reference_matches` (all reference cases set their solver explicitly, so no
    reference case changed). No new compiler or `cargo doc` warnings.
  - stormbird_setup (item 35): all scalar fields of `Iterative` and `Linearized` are `None` by
    default (also the tolerances and the other fields with a Rust default, following the rule
    that the Rust side is the source of truth), `use_raw_circulation_during_iterations` added,
    and the `solver` of both settings classes is `None` by default, with shared
    (de)serialization helpers. Checked: the JSON of each settings class (no solver, and no unset
    fields), and round trips. Two problems that were there before this change, and are not fixed
    here: a `DynamicWakeBuilder` does not round trip (`viscous_core_length_evolution` is written
    as a string, and read as a structure), and mypy reports 4 errors in
    `lifting_line/velocity_corrections.py`.
  - Change logs: stormbird (the new defaults) and stormbird_setup.
- [x] 2026-12-13, 2d (commit `b202566`): the clean-up after 2c (items 29 and 31).
  - `CompleteSailModel<Steady>::simulate_with_reference_frame_velocity` no longer writes the
    iteration number into the time of the result (zero, from `Simulation<Steady>::solve`), and no
    longer resets the dynamic stall models before each iteration (a steady simulation has no
    dynamic stall). Its doc comment no longer has the caveat about the state that is not restored.
  - `SimulationMode`, `Steady`, `Dynamic` and `NotUsed` in the `common_utils` prelude (and so in
    the lifting line prelude). No name conflicts in the core crate.
  - Reference cases: only the time changes, in two cases with a controller,
    `csm_steady_state_identity_pose` (3, 3, 4) and `bug8_optimal_loading_with_rotated_pose`
    (2, 2), now zero (`bug9_repeated_steady_state_with_added_mass` was already zero, as it has no
    controller). The times were edited in the reference files, instead of regenerating them, so
    that the diff only shows the time, and the values from the tagged reference are kept. Recorded
    in `manifest.json` with `"plan": "simulation_mode"` and the reason (described in the
    harness README). The Python reference records the time from the case input, not from the
    result, and is unchanged.
  - Tests: as for 2c, all pass in all four configurations, including
    `motion_rework_reference_matches`. No new compiler or `cargo doc` warnings.
  - Change log: the time of a steady result in the `CompleteSailModel<M>` entry, and the prelude
    in the `simulation_mode` entry.
- [x] 2026-12-13, interfaces of 2a–2e: items 39–45.
  - pystormbird: `SimulationSteady` / `SimulationDynamic`, generated with a `simulation_class!`
    macro (one `#[pymethods]` block per class), and the `.pyi` stubs (shared methods repeated in
    both classes). The Python reference adapter uses `SimulationDynamic`, and all 22 cases match
    (`run_reference.py compare`). stubtest: only the remarks that every class gets (`@final`,
    `@disjoint_base` and `__new__`). Smoke test: a repeated steady solve gives the same result, a
    moving reference frame in still air gives the same result as the wind, a dynamic wake in the
    steady class and a velocity through the symmetry plane give a `ValueError`, and `restart`
    repeats the first time step.
  - cstormbird: `lifting_line/simulation/` as in item 42. Tests: the old tests on the dynamic type,
    a new `restart` test, and a new `lifting_line_simulation_steady.rs` (build, the error for a
    dynamic wake, repeatable solve, reference frame velocity, pose, invalid input, symmetry plane,
    induced velocities, internal states, null pointers). `cargo test --release`: all pass. The
    header has all 32 functions and compiles with gcc (`-std=c11 -Wall -Wextra`; only the
    `-pedantic` remark on the zero-size arrays of all opaque types). No `cargo doc` warnings (the
    link to the private `shared` module, also in the complete sail model, is now plain text).
  - stormbird_setup: the force tuning (item 44), checked with a tuning that recovers given
    corrections exactly. mypy: only the 4 errors that were there before.
  - Change logs: pystormbird, cstormbird (also the older 0.15.0 entries that named the old
    functions), stormbird_setup, and stormbird (`check_reference_frame_velocity` public). READMEs:
    cstormbird (pystormbird has no `Simulation` section).
  - Not updated: the lifting line FMU (step 1e/1f) and the book (step 5).

### Step 3 decisions

Settled with the user (2026-12-13), at the start of step 3:

1. **The mode is in both the controller and the set points**: `Controller<M>` and
   `ControllerSetPoints<M>`. The builders stay mode-independent (`ControllerBuilder::build::<M>`),
   and accept all settings in both modes, but the runtime structures only have the dynamic-only
   settings and state in the dynamic mode: the input filters, the update interval, the start
   time, the time step counter, the time of the last update, and the change rate limits.
2. **A damping factor for the change of the controller output**, which works in both modes, as the
   rate limits (which keep the controller from causing instabilities itself) only exist in the
   dynamic mode, and the steady mode had no such mechanism. Part of the set points, off by default,
   and only a part of the change towards the value from the set points is used. **One factor per
   variable**: `local_wing_angle_damping_factor` and `wing_internal_state_damping_factor`
   (mirroring the two rate limits), `Option<Float>` with `None` as off, larger than zero and at
   most one (an error when the controller is built). The convention is the one of the iterative
   solver, `new = current + factor · (target − current)`, with the difference of the wing angle
   wrapped to ±π. The order: the target (with the maximum value of the internal state), then the
   damping, then the rate limits (dynamic mode).
3. **All steady methods in a steady `impl` block, without `steady_state` in the names**:
   `Controller::steady_state_output` is `output`; the set point methods
   `get_*_without_rate_limit` are the steady `get_local_wing_angle(input)` and
   `get_internal_state(wing_index, line_force_model, input)`.
4. **`get_local_wing_angles` and `get_internal_states` in both modes**, without the time step in
   the steady mode.
5. **The steady controller iterations of the complete sail model**: the convergence is checked on
   the output *without* damping (`Controller::target_output`), as the damped output would loosen
   the tolerance by the damping factor; and the first settings, from the freestream, are not
   damped, as they are only an initial guess, which would otherwise depend on the settings left by
   an earlier call. The default `max_controller_iterations` (10) is unchanged; its documentation
   says that damping needs more iterations.
6. **Names**: `ControllerSetPointsBuilder` (serialized, the JSON keys are unchanged) and
   `controller::DynamicState` (the same name as the group of the `Simulation`, in another module).

Decided during the implementation (to be reviewed by the user):

7. **Files** as for the complete sail model and the simulation: `controller/mod.rs` (the structure
   and the shared `target_output`), `controller/steady.rs` and `controller/dynamic.rs` (with
   `DynamicState`). (The set points were first kept in one file; see item 14.)
8. **`DynamicState` holds both settings and state** (`time_steps_between_updates`, `start_time`,
   `time_step_index`, `last_update_time`, `input_filters`), all public as before; the rate limits
   are a separate `RateLimits` in each set point (`ControllerSetPoints::rate_limits`).
9. **New shared methods** on the set points: `target_local_wing_angle` and
   `target_internal_state` (the value from the set points, including the maximum value, without
   any limit on the change), and `damped_local_wing_angle` and `damped_internal_state`; and the
   free functions `damp_value` and `damp_angle`, next to `limit_value` and `limit_angle`. The
   private angle wrapping is a free function, as an associated function of a generic type would
   need the mode at the call site.
10. **The damping is applied whether there is set point data or not** (without data, the target
    is zero). The internal state rate limit is still only applied with internal state data, as
    before.
11. **`ControllerSetPointsBuilder::build::<M>()` returns a `Result`** (the damping factor check),
    and the `ControllerBuilder` checks are the same in both modes (e.g., zero
    `time_steps_between_updates` is also an error for a steady controller).
12. **Tests**: the assertion that the steady controller's `time_step_index` stays zero is removed
    (the field does not exist on a steady controller, which the compiler now checks).

Settled with the user (2026-12-13), after a review of 3a and 3b:

13. **The damping factors are grouped, as the rate limits, with short names in the groups**: in
    `ControllerSetPoints<M>`, `damping_factors: DampingFactors { local_wing_angle,
    wing_internal_state }` (both modes) and `rate_limits: M::DynamicOnly<RateLimits> {
    max_local_wing_angle, max_wing_internal_state }` (dynamic only), as the structure already says
    what the values are. The builder fields are unchanged (flat, with the full names), so the
    JSON is unchanged.
14. **The set points are a folder**, `controller/set_points/`: `mod.rs` (the free functions, the
    enum, the groups, the structure and the shared methods), `builder.rs`
    (`ControllerSetPointsBuilder`, re-exported from `mod.rs`), `steady.rs`, `dynamic.rs` and
    `tests.rs`.

### Step 3 progress

- [x] 2026-12-13, 3a (committed together with 3b and the review changes): `Controller<M>`, `ControllerSetPoints<M>`,
  `ControllerSetPointsBuilder`, `RateLimits` and `controller::DynamicState` (decisions 1, 3, 4, 6–9,
  11, 12). `CompleteSailModel<M>` holds `Option<Controller<M>>`, the `ActuatorLine`
  `Option<Controller<Dynamic>>`.
  - New tests: a steady controller has no dynamic state or rate limits (`NotUsed`), and the
    steady output is the first dynamic update without limits; the builder tests build both modes.
  - `cargo test --release` in stormbird: all pass (299 tests and the doc test), including
    `motion_rework_reference_matches`, so the results are unchanged. pystormbird, cstormbird and
    the C++ actuator line compile unchanged (`cargo check --tests`), as they do not use the
    controller directly. The lifting line FMU is not built (step 1e/1f).
  - Change log: a breaking-change entry for `Controller<M>`.
  - A snapshot of 3a alone was saved in `C:/tmp/stormbird_step3a/`, but it is from before the
    review changes (items 13 and 14), which touch both parts.
- [x] 2026-12-13, 3b: the damping factors (decisions 2, 5, 10).
  - The steady `simulate_with_reference_frame_velocity` of the complete sail model uses
    `target_output` for the initial guess and the convergence check, and the damped `output` for
    the next iteration (identical to before without damping).
  - New tests: `damp_angle` across ±π; the damping in both modes, and the undamped target;
    the rate limit after the damping; invalid factors (0, negative, above one, NaN) in both modes;
    and a steady complete sail model with the effective angle of attack controller, where the
    damped controller (0.5) converges to the same wing angles and forces as the undamped one
    (checked to fail when the damped model is limited to 3 iterations).
  - `cargo test --release` in stormbird: all pass (304 tests and the doc test), including
    `motion_rework_reference_matches`. Feature configurations: see below.
  - stormbird_setup: the two damping fields in `ControllerSetPoints` (`None` by default, not
    written; validated to (0, 1]).
  - Change logs: stormbird (feature entry) and stormbird_setup.
  - Not updated: the book (`utils/control_system.md`, step 5) and the FMU (step 1e/1f).
- [x] 2026-12-13, review changes (items 13 and 14): `DampingFactors`, the short names in the
  groups, and the `set_points/` folder. Tests: `cargo test --release` in stormbird, also with
  `--features parallel`, `--features single_precision` and `--features padded_spatial_vectors`:
  all pass (304 tests, 302 with single precision, and the doc test), including
  `motion_rework_reference_matches`. pystormbird, cstormbird and the C++ actuator line compile.
  No new `cargo doc` warnings. Change log updated.

### Step 4 decisions

Settled with the user (2026-12-13), after an overview of step 4:

1. **The state is given to the force calculations as an `Option`**:
   `dynamic_stall: Option<&DynamicStallState>`, as the last argument, where `None` gives the
   static values (the steady mode, and models without dynamic stall). The dynamic stall model is
   evaluated deep inside the coefficient functions, which the solvers call in every iteration, so
   the state must be an argument all the way down.
2. **One state per line force model, with flat global indices** (one `DynamicStallSegmentState`
   per line segment of the model), instead of one state per wing.
3. **The `check_settings` rule against dynamic stall with `SimulationSettings::QuasiSteady` is
   removed** (this settles the open decision). A time-domain simulation with the quasi-steady
   wake and dynamic stall is a valid dynamic case, and in the steady mode the dynamic stall
   settings are allowed but not used (no setting is rejected by the mode).
4. **The line force model field is renamed** to `dynamic_stall_parameters` (also in
   `SingleWing`).
5. **4a (the split) and 4b (the rule) in one commit**, reviewed by the user before this plan was
   updated.

Proposed and confirmed by the user before the implementation (2026-12-13):

6. The name `DynamicStallModelBuilder` and the JSON are unchanged (the `WingBuilder` field is
   still `dynamic_stall`); `build` takes no arguments and returns the parameters.
7. `deficiency_function` is an associated function of `DynamicStallParameters`.
8. The dynamic stall settings are silently unused in the steady mode (no warning).
9. pystormbird's `LineForceModel.circulation_strength` passes `None` (static values), as the line
   force model alone has no state.
10. The warning in the actuator line about damping with dynamic stall stays.
11. New tests replace `dynamic_stall_is_not_allowed_in_quasi_steady_simulations`, and the change
    logs are updated in the same commit.

Settled with the user (2026-12-13), after a review of 4a and 4b:

12. **The evaluated states are stored in the force input**:
    `SectionalForcesInput::dynamic_stall_states: Vec<Option<DynamicStallSegmentState>>` (`None`
    for wings without a dynamic stall model; empty without a state, and then not written to
    JSON). The model is evaluated once per time step, in `sectional_force_input`;
    `sectional_forces` only takes the input; and `update_dynamic_stall_state` commits the states
    from the force input, so the new state is exactly the state the forces were computed with.
    The functions used while solving keep the `Option<&DynamicStallState>` argument, as there is
    no force input yet.
13. The pystormbird and cstormbird change logs are not updated, as their API is unchanged (only
    the accepted settings change, which is in the stormbird and stormbird_setup change logs).

Decided during the implementation (to be reviewed by the user):

14. **`LineForceModel::new_dynamic_stall_state()`** creates the state (`None` without any dynamic
    stall model), instead of a `DynamicStallState::new(&LineForceModel)`, so that
    `section_models` does not depend on `line_force_model`. `DynamicStallState::new(nr_segments)`
    takes the number of line segments.
15. **`DynamicStallState`** has public `time_step`, `segment_states` and `is_initialized`, and the
    methods `set_time_step`, `reset`, `previous(index)` (`None` before the first commit, which
    gives the static values), `non_dimensional_time_step` and `commit` (panics if the number of
    states is wrong). `DynamicStallParameters::evaluate` takes the state and the global index.
16. **The state of `Simulation<Dynamic>` is `dynamic_state.dynamic_stall`**, and of the
    `ActuatorLine` the field `dynamic_stall`. `do_step` takes the state out of the dynamic state
    during the solve (`take()`), as the solve borrows the whole simulation, and puts it back after
    the commit. `initialize` resets it.
17. **The force coefficient functions that are not used while solving take
    `&[DynamicStallInput]`** instead of the state (and no longer the velocity, which was only used
    by the dynamic stall model): `amounts_of_stall`, `lift_coefficients_pre_and_post_stall`,
    `viscous_drag_coefficients`, `viscous_lift_forces` and `sectional_drag_forces`. They were
    changed rather than duplicated, as they have no other users. New:
    `dynamic_stall_segment_states` (evaluates the state on all line elements) and
    `dynamic_stall_inputs_from_segment_states`.
18. **`update_dynamic_stall_state` panics if the force input has no dynamic stall states** (it was
    computed without the state), and line elements on wings without a dynamic stall model get the
    default state, which is never used. `DynamicStallSegmentState` is serializable; no
    pystormbird or cstormbird getter for the new field.
19. **stormbird_setup**: its copy of the rule (`SimulationBuilder.check_dynamic_stall`) is removed
    (the Rust side is the source of truth), and the docstring of `dynamic_stall` in
    `sail_definition.py` is updated.

### Step 4 progress

- [x] 2026-12-13, 4a and 4b, with the review change (item 12), in commit `d3f226c`.
  - Rust: `section_models/dynamic_stall/` (`DynamicStallParameters`, `DynamicStallState`, the
    builder and the tests, with a test helper that holds parameters and state), the line force
    model (field, builder, `data_update.rs`, `force_calculations.rs`, `corrections/`), the
    solvers (`Iterative::solve` and `Linearized::solve` take the state), the simulation
    (`solve_with_frozen_wake` takes the state; the steady `solve` passes `None`), the actuator
    line, `SectionalForcesInput`, and `check_settings`.
  - New tests: `dynamic_stall_with_a_quasi_steady_wake_in_the_dynamic_mode` (accepted, with a
    state, and the max lift in a fast ramp is more than 5 % above the static one);
    `dynamic_stall_is_not_used_in_the_steady_mode` (exactly the same forces with and without
    dynamic stall at 5, 35, 10 and 25 degrees, no states in the force input and none in the
    JSON); `the_new_state_is_the_state_in_the_force_input`; `new_state_is_not_initialized`; and
    `no_dynamic_stall_state_without_dynamic_stall`.
  - Tests: `cargo test --release` in stormbird, also with `--features parallel`,
    `--features single_precision` and `--features padded_spatial_vectors`: all pass (308 tests,
    306 with single precision, and the doc test), including `motion_rework_reference_matches`,
    so the results are unchanged (no reference case uses dynamic stall). cstormbird:
    `cargo test --release` passes. pystormbird, pystormflow and the C++ actuator line compile
    (`cargo check --tests`). The Python reference matches in all 22 cases (wheel rebuilt).
    `cargo doc`: only the redundant-link warning that was there before. stormbird_setup: a
    `SimulationBuilder` with `QuasiSteadySettings` and dynamic stall is accepted; mypy reports
    only the 4 errors that were there before.
  - Change logs: stormbird (a breaking-change entry for the split, and a feature entry for
    dynamic stall with the quasi-steady wake) and stormbird_setup (feature entry).
  - Not updated: the book (step 5, see the notes under step 5) and the FMU (step 1e/1f; it does
    not use the dynamic stall API directly).

## Relation to the motion rework

The remaining steps of the motion rework are step 11 (interfaces) and step 12 (book, change logs,
removal of the reference harness). Decided with the user (2026-12-08):

- **This plan, including its book update (step 5), is done before motion rework steps 11 and
  12.** Step 11 would otherwise finalise the FMU, Python and C APIs around `steady_mode`,
  `do_steady_state_step` and the FMU `steady_state` mapping, which this plan replaces. The interface
  changes of this plan are therefore made directly, and steps 11 and 12 start from the API and the
  book that this plan leaves. The FMU work of step 11 then only concerns the dynamic FMU (see
  [Two FMUs](#two-fmus)).
- **The FMU part of step 11 is moved into this plan, as 1g** (decided with the user, 2026-12-13,
  see [Step 1 decisions](#step-1-decisions), item 23), with a simplified design: body-fixed
  motion inputs without translation, the linear velocity always as the reference frame velocity,
  and body-frame outputs. Step 11 keeps its other parts (the Python reference comparison, the
  rest of stormbird_setup, stormflow and OpenFOAM).
- Keep the motion rework reference harness until this plan is done, as it checks that the
  results do not change. Only its adapter needs to follow the API changes. It is removed in motion
  rework step 12, as planned there, including the two FMU copies
  (`interfaces/fmus/stormbird_lifting_line_steady` and `stormbird_lifting_line_dynamic`, each with
  `src/motion_rework_reference.rs` and `reference_data/motion_rework/`; their adapters map the old
  FMU inputs of the cases to the new inputs, and the manifests record the references that were
  regenerated in 1g, with the reasons).
- The book update in step 5 covers the chapters that this plan changes. Where those chapters are
  also outdated because of the motion rework, they can be updated at the same time; the rest of
  the book update of the motion rework stays in its step 12.

## Open decisions

- (Settled 2026-12-12: the steady solve of the `Simulation` is `solve`, see
  [Step 2 decisions](#step-2-decisions). The name and module of the mode types are settled, see
  [Step 0 decisions](#step-0-decisions), and the steady methods of the complete sail model in
  [Step 1 decisions](#step-1-decisions).)
- (Settled 2026-12-13: the mode types are exported in the `common_utils` prelude, see
  [Step 2 decisions](#step-2-decisions), item 31.)
- (Settled 2026-12-10: no setting is rejected by the mode, see
  [Settings and the mode](#settings-and-the-mode).)
- (Settled 2026-12-13: no steady-state update of the dynamic wake. The steady mode only uses the
  quasi-steady wake, `steady_state_strength_update` stays a setting of the dynamic wake, and
  `previous_circulation_strength` stays in both modes, see
  [Step 2 decisions](#step-2-decisions), items 17–23.)
- (Settled 2026-12-13: the check in `SimulationBuilder::check_settings` that rejected dynamic
  stall with `SimulationSettings::QuasiSteady` is removed, and a steady simulation has no dynamic
  stall state, see [Step 4 decisions](#step-4-decisions), item 3.)
- A default damping factor of the iterative solver that depends on the discretisation (the width
  of the strips relative to the chord), as a fixed default only converges below a limit (see
  [Step 2 decisions](#step-2-decisions), item 38). To be revisited by the user later.
- Mode-dependent defaults (settled 2026-12-13 for the solver, see
  [Step 2 decisions](#step-2-decisions), items 32–38; see [Builders and mode-dependent defaults](#builders-and-mode-dependent-defaults)):
  - the default solver variant per mode (today `Linearized` with a quasi-steady wake and
    `Iterative` with a dynamic wake, i.e., tied to the wake type, not the mode);
  - whether `SimulationSettings` is reshaped into a wake builder and one `SolverBuilder` (breaking
    change of the setup JSON), and in which step;
  - which other building blocks need mode-dependent defaults (to be listed when each structure gets
    its mode).
- (Settled 2026-12-13: the two FMUs, see [Step 1 decisions](#step-1-decisions), items 17–23.)
