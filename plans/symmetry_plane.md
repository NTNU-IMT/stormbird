# General and moving symmetry plane

Status legend: `[x]` done, `[~]` in progress, `[ ]` not started.

Fixes the item "Limited and awkward use of the symmetry plane" in
`known_missing_features_and_minor_bugs.md` (remove it there when this is done, and mention the fix
in the change log). Book changes are **not** made here; they are listed in
`book_v0.15.0_updates.md` and done together with the rest of the book for 0.15.0.

## Goal

1. A symmetry plane can be **any plane**, given by a point and a normal, not only the planes
   through the origin normal to a global axis.
2. The plane can **change during a time-domain simulation** (dynamic or quasi-steady wake), in two
   ways:
   - **follow the body**: the plane is given in the body frame and moves with the pose of the line
     force model, i.e., exactly the same rotation and translation as the wings, e.g., a ship deck
     in waves;
   - **set from the outside**: a new plane is given through the API between time steps, e.g., the
     ground under a glider (stormbird-glider), where the height and the slope change as the
     glider moves.
3. **Backwards compatible at the builder level**: `"symmetry_condition": "Z"` (and `X`, `Y`,
   `NoSymmetry`) in `QuasiSteadyWakeSettings`, `DynamicWakeBuilder` and the actuator-line
   correction builder give the same planes as now, with the same JSON and Python input. The rest
   of the code may change.
4. **No loss of performance** in the induced-velocity calculations.

## Current behaviour (summary)

See also the item in `known_missing_features_and_minor_bugs.md`.

- `SymmetryCondition` (`NoSymmetry`, `X`, `Y`, `Z`) in
  `lifting_line/singularity_elements/symmetry_condition.rs`, with `mirrored_point` and
  `corrected_velocity`. Method of images, done as: velocity of the real elements at the point plus
  the reflected velocity of the real elements at the mirrored point.
- Stored in the settings and read directly by the kernels: `QuasiSteadyWakeSettings`,
  `dynamic_wake::settings::WakeSettings` (copied from `DynamicWakeBuilder`) and
  `actuator_line::corrections::lifting_line::CorrectionSettings`.
- Users: `quasi_steady_wake.rs` (per vortex), `frozen_wake.rs` (per point and vortex),
  `dynamic_wake/induced_velocity_calc.rs` (on the total sum and the per-line-element sums, which
  works because the correction is linear and the same for all panels; and per panel), and
  `CorrectionSettings::unit_strength_induced_velocity`.
- `WakeModel::symmetry_condition()` exists, but is not used outside `wake/mod.rs`.

## Design

### Math

For a plane with a point `o` and a unit normal `n`:

```
mirrored point:   p_m = p − 2 ((p − o)·n) n
reflection:       R(v) = v − 2 (v·n) n
corrected:        u = u(p) + R(u(p_m))
```

This is exactly what the code does now, written for a general plane (for `Z`:
`R = diag(1, 1, −1)`). The correction is still linear and the same for all elements, so the
dynamic wake can keep applying it to the sums. The reflection is applied to `u(p_m)` *before* it
is added, so that the axis planes give **bit-identical** results to the current code
(`z − 2z = −z` and `u_z + (−u_m,z)` are exact).

### Types

In `symmetry_condition.rs`:

```rust
/// A plane, given by a point and a unit normal. Used for the method of images.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SymmetryPlane {
    pub point: SpatialVector,
    pub normal: SpatialVector,   // unit length, checked/normalized in `new`
}

impl SymmetryPlane {
    /// Normalizes the normal. Error for a zero or non-finite normal or point.
    pub fn new(point: SpatialVector, normal: SpatialVector) -> Result<Self, Error>;
    #[inline(always)] pub fn mirrored_point(&self, point: SpatialVector) -> SpatialVector;
    #[inline(always)] pub fn reflected_vector(&self, vector: SpatialVector) -> SpatialVector;
    #[inline(always)] pub fn corrected_velocity(&self, u_i: SpatialVector, u_i_m: SpatialVector) -> SpatialVector;
    /// The plane moved with a pose (body plane -> world plane)
    pub fn transformed(&self, pose: &Pose) -> Self;
}

/// The frame a general symmetry plane is given in
#[derive(Default, ...)]
pub enum SymmetryPlaneFrame {
    /// Fixed in the world frame (the reference frame), as the axis planes
    #[default]
    World,
    /// Fixed in the body frame: moves with the pose of the line force model
    Body,
}

/// The input: unchanged variants, plus one new variant
#[derive(Default, ...)]
pub enum SymmetryCondition {
    #[default]
    NoSymmetry,
    X,
    Y,
    Z,
    /// A general plane
    Plane {
        point: SpatialVector,
        normal: SpatialVector,
        #[serde(default)]
        frame: SymmetryPlaneFrame,
    },
}
```

JSON of the new variant (same `SpatialVector` format as the other vector fields):
`{"Plane": {"point": {"x": 0, "y": 0, "z": 2.5}, "normal": {"x": 0, "y": 0, "z": 1}, "frame": "Body"}}`. The old strings are
unchanged. `SymmetryCondition` stays the type of the `symmetry_condition` fields in all builders
and settings.

The runtime state, one small struct shared by all wakes (in the same file):

```rust
/// The symmetry condition of a wake, and the plane it gives at the current pose
pub struct WakeSymmetry {
    condition: SymmetryCondition,    // as given, needed to move a body plane
    plane: Option<SymmetryPlane>,    // current plane in the world frame; used by the kernels
}

impl WakeSymmetry {
    /// Validates the condition, and places the plane at the given pose
    pub fn new(condition: SymmetryCondition, pose: &Pose) -> Result<Self, Error>;
    /// Moves a body plane to the pose. Does nothing for the other conditions.
    pub fn update_pose(&mut self, pose: &Pose);
    /// Replaces the condition (the setter from the outside)
    pub fn set(&mut self, condition: SymmetryCondition, pose: &Pose) -> Result<(), Error>;
    #[inline(always)] pub fn plane(&self) -> Option<&SymmetryPlane>;
    pub fn condition(&self) -> SymmetryCondition;
}
```

The kernels only see `Option<&SymmetryPlane>` in the world frame, as now with
`mirrored_point() -> Option<_>`. Whether the plane is fixed, follows the body or is set from the
outside is only handled in `WakeSymmetry`, once per step.

### Where the plane is moved

- **Follow the body**: the wakes already get the line force model in each update
  (`QuasiSteadyWake::update_geometry`, `DynamicWake::update_before_solving`, and the
  initialization of the dynamic wake). These call `symmetry.update_pose(&line_force_model.pose)`
  first. The pose is the pose of the current time step (applied by `set_motion`/`set_pose`), so
  the plane is at the same pose as the wings in the solve, both in the steady and the dynamic
  mode. No changes in `Simulation` are needed for this.
- **Set from the outside**: `WakeModel::set_symmetry_condition(condition, pose) -> Result<(),
  Error>` (replaces the unused `WakeModel::symmetry_condition()`), and on the simulation, for both
  modes:

  ```rust
  impl<M: SimulationMode> Simulation<M> {
      /// Replaces the symmetry condition of the wake. Used from the next solution/time step.
      pub fn set_symmetry_condition(&mut self, condition: SymmetryCondition) -> Result<(), Error>;
      /// The current symmetry plane in the world frame, if any
      pub fn symmetry_plane(&self) -> Option<SymmetryPlane>;
  }
  ```

  The setter takes the full condition, so the same call can set a world plane, a body plane or no
  plane. For the glider: each step, before `do_step`, the ground plane under the glider is given
  as a `World` plane in the Stormbird world frame (which follows the center of mass, so the point
  is the ground point relative to the center of mass).
- `Simulation::induced_velocities` (called from the outside) uses the current plane, i.e., the
  plane of the last completed solution, unless the condition is set again in between.

### Actuator line correction

`CorrectionSettings` keeps `symmetry_condition: SymmetryCondition` as input, but stores a
`WakeSymmetry` built at the pose of the line force model. The actuator line has no motion, so a
body plane is just a plane at the builder pose. `CorrectionSettings::unit_strength_induced_velocity`
and the `PanelWakePair` use it in the same way as the lifting line wakes. No setter from the
outside here (not needed now).

### Performance

- The kernels (far field, panels, AVX2/FMA dispatch) are unchanged. The symmetry plane is still
  applied once per evaluation point on the sums in the dynamic wake.
- The extra cost is two dot products and a few multiply-adds per mirrored point and per
  correction, instead of sign flips. This is negligible against the loops over the panels. In the
  per-pair paths (frozen wake, quasi-steady wake, single panel), the mirrored point is computed
  once per point, outside the loop over the elements (the frozen wake currently computes it
  inside the inner loop).
- `update_pose` is one rotation of a point and a vector per time step.
- Check with `tests/induced_velocity_benchmark.rs` (has a `Z` case) before and after, with and
  without `single_precision`.

**Findings in step 2** (see also the doc comment of `WakeSymmetry::mirrored_points`):

- The test for the plane must only depend on the wake (`if let Some(plane) =
  wake.symmetry.plane()`), with the element kernel called directly at both points. Two other
  designs were tried and measured to be clearly slower for the velocity factors of the frozen
  wake (14 400 point-panel pairs, serial): a `PointWithImage` type with the mirrored point and the
  plane stored per point (228 / 392 us without / with z-symmetry, against 211 / 270 us before),
  and a helper that takes the kernel as a closure and calls it twice (231 / 392 us; the closure
  was not inlined). A test on loop-invariant data lets the compiler move it out of the loop.
- The mirrored points are made once per call (`WakeSymmetry::mirrored_points` /
  `mirrored_point`), outside the loops over the elements: 326 -> 306 us with z-symmetry.
- The general reflection `v − 2 (v·n) n` costs more latency than a sign flip, about 2.5 ns per
  pair. `SymmetryPlane` stores `2n`, which removes one multiplication from the dependency chain
  (exact, so the axis planes are still bit-identical): 306 -> 297 us.
- Result for the frozen-wake velocity factors: 196 / 297 us without / with z-symmetry, against
  211 / 270 us before, i.e., +10 % with symmetry on a part that is well below 1 % of a time step.
  All the other timings of the benchmark are unchanged within the noise, and all checksums are
  unchanged.

## Not part of this plan

- **Checks of the motion against the plane** (wings or wake points through the plane, a moving
  plane that jumps over existing wake points). Still up to the user, as now; the note in
  `known_missing_features_and_minor_bugs.md` is kept for this part.
- More than one plane (e.g., a channel). Not needed now.
- The change in stormbird-glider itself (separate repository and task).
- The book (see `book_v0.15.0_updates.md`).

## Steps

### Step 1: types and math  `[x]`

- `SymmetryPlane`, `SymmetryPlaneFrame`, the `Plane` variant and `WakeSymmetry` in
  `symmetry_condition.rs`. Remove the old `mirrored_point`/`corrected_velocity` on
  `SymmetryCondition` (they move to `SymmetryPlane`).
- Unit tests:
  - for `X`, `Y`, `Z`: the new `mirrored_point` and `corrected_velocity` are bit-identical to the
    old formulas (kept as reference in the test), for random points and velocities;
  - for a tilted, offset plane: `p_m` is on the other side at the same distance, `p_m` of `p_m`
    is `p`, and `corrected_velocity` has zero normal component for points on the plane when
    `u_i = u(p)` and `u_i_m = u(p_m)` come from the same field;
  - `new` normalizes the normal and gives an error for a zero normal;
  - JSON: the old strings parse to the same planes; the new variant parses, with the default
    `frame`; unknown fields are rejected.

### Step 2: wakes  `[x]`

- `QuasiSteadyWake`, `DynamicWake` (`WakeSettings`), `FrozenWake` builders and the actuator-line
  `CorrectionSettings` use `WakeSymmetry` / `Option<&SymmetryPlane>` instead of reading the
  enum. Builders validate the condition (`build` / `new` returns an error for a bad plane;
  `QuasiSteadyWake::new` and `WakeData::from_settings` become fallible where needed).
- `update_pose` in the wake updates (see "Where the plane is moved").
- Hoist the mirrored point out of the inner loops.
- Tests:
  - all existing tests with `Z` pass unchanged (results bit-identical);
  - zero normal velocity on a tilted, offset plane, for the quasi-steady and the dynamic wake
    (total and per-line-element paths, and the single-panel path);
  - a wing over a `Z` plane gives the same forces as over `Plane { point: 0, normal: e_z }`.

### Step 3: following the body and the setter  `[x]`

- `WakeModel::set_symmetry_condition`, `Simulation::set_symmetry_condition` and
  `Simulation::symmetry_plane`.
- Tests:
  - **body plane invariance** (steady mode, quasi-steady wake): a pose `P` with a body plane and
    the freestream rotated with `P` gives the same body-frame forces as the identity pose with the
    same plane as a world plane;
  - dynamic mode, a heaving and pitching wing with a body plane: the plane follows the pose
    (`symmetry_plane()` equals `P` applied to the body plane at every step), and the result
    equals a simulation where the same world plane is set from the outside before each step;
  - setter: a simulation where the condition is set from the outside before the first step gives
    the same result as one built with it; `NoSymmetry` can be set to turn the plane off.

### Step 4: interfaces  `[x]`

- stormbird_setup (`lifting_line/wake.py`): a `SymmetryPlane` model (`point`, `normal`,
  `frame`), allowed wherever `SymmetryCondition` is allowed, serialized as the `Plane` variant.
  Only the given fields are written (Rust defaults are the source of truth).
  `_base_on_symmetry_plane` in `complete_sail_model.py`: for a `Plane`, the base is on the plane
  when its signed distance to the plane is (close to) zero.
- pystormbird: `set_symmetry_condition` on `SimulationSteady` / `SimulationDynamic` (see open
  questions).
- Change logs: stormbird, stormbird_setup, pystormbird, cstormbird and the dynamic FMU, all
  `0.15.0 - unreleased`.
- Remove the item from `known_missing_features_and_minor_bugs.md`, except the note about the
  missing checks of the motion against the plane.

**Step 4 notes.** pystormbird and cstormbird got the same two functions:
`set_symmetry_condition` (JSON string with the format of the settings, so that all variants are
covered with one function, as the other JSON inputs) and `symmetry_plane` (point and unit normal,
or none). Tested in the C tests, and in Python with a wheel built outside the repository (the pyo3
crates can not link their Rust test binaries on this machine, as the default Python has no import
library). A Python script also checked that the JSON from stormbird_setup with a body plane is
accepted by Stormbird. Found on the way, not fixed (not part of this plan): `DynamicWakeBuilder` in
stormbird_setup can not be read back from its own JSON, as `ViscousCoreLengthEvolution` is written
as `"Constant"` but has no validator that reads it.

### Step 5: benchmark and clean-up  `[x]`

- Run `induced_velocity_benchmark` and compare with the numbers from before step 1.
- `cargo clippy`, all tests, with and without `parallel` and `single_precision`.

**Step 5 results** (2026-12-27, two runs each, times in us, the baseline is in the table below).
All checksums are unchanged.

| Case | serial | parallel |
|---|---:|---:|
| Frozen wake, fixed velocities | 2950-2980 | 400-434 |
| Frozen wake, variable factors | 196-200 | 196-197 |
| Frozen wake, fixed velocities, z-symmetry | 5830-5840 | 649-651 |
| Frozen wake, variable factors, z-symmetry | 296-302 | 302-307 |
| Wake points, induced velocities | 291 700-293 800 | 19 900 |
| Wake points, induced velocities, z-symmetry | 556 200-556 300 | 37 300-37 500 |
| Dynamic simulation, full time step | 3800-3810 | 1925-1960 |
| Quasi-steady iterative, full time step | 1702-1712 | 1715-1723 |
| Quasi-steady iterative, z-symmetry | 2448-2460 | 2496-2499 |

The only clear change is the variable factors of the frozen wake with a symmetry plane, about
12 % (30 us per time step), from the extra operations of the general reflection (see "Findings in
step 2"). The wake points with symmetry are about 3 % slower in serial. The parallel dynamic time
step varies between runs (1830 in the baseline); the serial one is unchanged.

## Decisions (2026-12-27)

1. Names as proposed: `SymmetryCondition::Plane { point, normal, frame }`,
   `SymmetryPlaneFrame::{World, Body}`, `WakeSymmetry`, `set_symmetry_condition`.
2. The setter replaces the whole condition: setting a `World` plane on a simulation with a `Body`
   plane stops the following, and vice versa.
3. The setter goes into **both** pystormbird and the C interface (cstormbird), which are meant to
   become more or less the same API, one for Python and one for the C ABI. Not in the FMUs (they
   get the new variant through the settings JSON only).
4. The `Plane` variant with `frame: Body` is enough for planes that follow the body; the axis
   variants stay world planes.

Implement all steps, with a commit after each step, all tests passing. Watch the performance:
small changes are fine, a significant drop must be explained.

## Benchmark baseline (before step 1)

`cargo test --release induced_velocity_benchmark -- --ignored --nocapture`, times in us. The
benchmark got symmetry cases for the frozen wake and the quasi-steady step before this baseline.

| Case | serial | parallel |
|---|---:|---:|
| Frozen wake, induced velocities (per iteration) | 9.0 | 9.0 |
| Frozen wake, fixed velocities | 3000 | 416 |
| Frozen wake, variable factors | 209 | 210 |
| Frozen wake, fixed velocities, z-symmetry | 5900 | 648 |
| Frozen wake, variable factors, z-symmetry | 267 | 270 |
| Wake points, induced velocities | 285 000 | 19 800 |
| Wake points, induced velocities, z-symmetry | 541 600 | 37 300 |
| Wake points, far-field ratio x 4 | 640 000 | 42 200 |
| Dynamic simulation, full time step | 3840 | 1830 |
| Quasi-steady iterative, full time step | 1736 | 1751 |
| Quasi-steady iterative, z-symmetry | 2412 | 2475 |

Checksums with z-symmetry (must be unchanged after the change):
fixed `[-2.671824978e1, +1.069323146e2, -1.435669678e-2]`,
variable `[-7.443711691e0, +2.976378960e1, +2.829403886e-6]`,
wake points `[+3.365599069e3, -1.229649936e4, -8.144908547e-1]`.

## Open questions (answered, see Decisions)

1. **Names**: `SymmetryCondition::Plane { point, normal, frame }`, `SymmetryPlaneFrame::{World,
   Body}`, `WakeSymmetry`, `set_symmetry_condition`. OK?
2. **The setter and a body plane**: the proposal is that the setter replaces the whole condition,
   so setting a `World` plane on a simulation with a `Body` plane stops the following (and
   vice versa). The alternative is an error in that case.
3. **Interfaces**: setter in pystormbird (proposed: yes), in the C interface and the FMUs
   (proposed: no, not now; the FMUs only get the new variant through the settings JSON).
4. Should the axis variants also be possible as body planes (e.g. `"Z"` with `frame: Body`), or
   is the `Plane` variant enough for that (proposed: the `Plane` variant is enough)?
