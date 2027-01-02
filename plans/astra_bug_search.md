# Astra bug search: motion, forces and the dynamic wake

**Status (2027-01-01):** source review complete. No fixes implemented. Work from the top down;
mark each item `[~]` when started and `[x]` when fixed or closed with a recorded decision.
Priority reflects the potential effect on loads and how readily the problem can occur. Some
findings only apply to optional settings. The last section lists design questions, not confirmed bugs.

The review covered Stormath, the Stormbird core motion and force paths, the lifting-line wake and
`interfaces/fmus/stormbird_lifting_line_dynamic`. It excludes the other interfaces, CFD and issues
already in [known_missing_features_and_minor_bugs.md](known_missing_features_and_minor_bugs.md).
See [motion_rework.md](motion_rework.md) for the intended frame and time conventions.

Evidence is from reading the code and working through examples, not from running the Rust or FMU
test suites. Isolated arithmetic checks were made for items 1, 15, 16 and 17. Each **Check** below
is a proposed targeted reproduction, not a passing test. Establish the failure before changing the
code. For a change to forces, verify the physical expectation before updating reference results.

Paths below are relative to the repository root. `FMU/` means
`interfaces/fmus/stormbird_lifting_line_dynamic/` and `wake/` means
`stormbird/src/lifting_line/wake/`. Line numbers refer to the reviewed version.

## High priority — loads and simulation history

### [x] 1. Differentiate the full felt velocity before removing spanwise acceleration

**Decision (2027-01-01): closed as intended behavior, no change to the force calculation.** The
arithmetic above is correct, but the current form is the physically preferred one. For a slender
section, the added-mass momentum per length is `m P u` (axial flow carries none), and the in-plane
part of its rate of change in a non-rotating frame is exactly `P d(Pu)/dt`, the current code. The
term `−(u · s) ds/dt` is the change in cross-flow when the span tilts (also found in slender-body
theory). For isotropic sections (rotor sails) this is the exact strip-theory result; for foils,
both forms miss the chord-rotation coupling already listed as a known limitation. The behavior is
unchanged from before the motion rework. Documented in `Simulation::flow_acceleration`,
`AddedMass::force`, one phrase in `book/src/line_model/force_calculations.md` and
`motion_rework.md` (definition A). Pinned by `stormbird/src/lifting_line/tests/added_mass_span_tilt.rs`
(the check case below, both solvers, with a fixed-span control; passes in double and single
precision).

**Where:** `stormbird/src/lifting_line/solvers/iterative.rs:428–444`,
`stormbird/src/lifting_line/solvers/linearized.rs:256–267`,
`stormbird/src/lifting_line/simulation/dynamic.rs:247–265,385–398` and
`stormbird/src/line_force_model/added_mass.rs`.

**Problem and reasoning.** Both solvers call `remove_span_velocity` before returning
`output_ctrl_points_velocity`. The simulation rotates that result to world axes and stores it for
finite differences. `AddedMass::force` projects the resulting acceleration again. Definition A in
`motion_rework.md` instead calls for differentiating the total felt velocity following the moving
control point in non-rotating axes, *then* projecting the acceleration.

Let `u` be the full felt velocity including induction, `s` the unit span direction in world axes and
`P = I − s sᵀ`. In the continuous-time limit:

```text
Intended:  P d(u)/dt
Current:   P d(Pu)/dt = P d(u)/dt − (u · s) ds/dt
```

The extra term survives as the time step tends to zero. A vertical rotor in a pure yaw turn does
not expose it because its span direction stays fixed. Pitch or roll with spanwise flow does.
This is separate from the missing physical coupling terms in the known added-mass limitations.

**Suggested fix.** Retain the full velocity after combining felt freestream and corrected induction,
before the solver's section-plane projection. Supply that vector to the acceleration history in
both solvers. Keep the projected velocity for circulation and sectional aerodynamics. Keep the
world-axis differentiation and the final acceleration projection in `AddedMass::force`.

**Check.** Put a control point at the pitch center, suppress induction and use a constant world
velocity `(10, 0, 5)` m/s. At the instant `s = (0, 0, 1)`, pitch at `0.2` rad/s about y. The point
has no acceleration, so an isotropic added-mass model should give zero force. The extra term is
`(−1, 0, 0)` m/s². Evaluating the current difference formula gives x-accelerations of `−1.000501`,
`−1.000005` and `−1.000000` m/s² for steps of `0.1`, `0.01` and `0.001` s. Check both solvers
and retain a fixed-span case as a control.

### [x] 2. Keep the FMU's aerodynamic history continuous through zero apparent flow

**Decision (2027-01-01): confirmed and fixed, together with item 11.** The zero-flow early return
is removed from the dynamic FMU, so every step runs `do_step`. A probe over foil and rotor,
quasi-steady and dynamic wake, both solvers, dynamic stall and added mass, with calm mid-run and at
the start, gave finite results everywhere (pinned by `stormbird/src/lifting_line/tests/zero_flow.rs`).
The probe also showed that the old branch hid real loads (added mass on entering and leaving calm,
dynamic-wake induction on a spinning rotor). Not raised by the review: with the branch removed, the
controller reacted to the undefined flow direction in calm (wing angle −90° → 0° → −90°), so the
controller is now held (not updated) when the felt freestream at all control points is zero.
A run that starts in calm now builds the dynamic wake from rest (relates to item 5). The long
elapsed interval seen by the first controller update after calm belongs to item 4 / design
question 2. FMU tests: `calm_period_keeps_the_flow_history_continuous` (matches a direct core
simulation with added mass, fails on the old code), `controller_holds_the_settings_in_calm_wind`.
Book (`fmu_version.md`), FMU READMEs and changelogs updated.

**Where:** `FMU/src/lib.rs:401–422,499–511`, `stormbird/src/lifting_line/simulation/dynamic.rs:127–148,385–398`
and `stormbird/src/lifting_line/kinematics.rs:224–259`.

**Problem and reasoning.** When all felt freestream velocities at the control points are zero,
`step` only calls `advance_motion`, clears the outputs and returns. The FMU advances the previous
sample time, but the core stores no flow sample and does not advance the wake or dynamic stall.
The next solve treats old velocities as if they belonged to the immediately preceding samples.
Zero *freestream* also does not imply zero wake induction, acceleration or gyroscopic moment.

For one-second samples `[10, 10, 0, 0, 10]` m/s with no induction, the final backward difference
uses `[10, 10, 10]` instead of `[0, 0, 10]`, giving `0` instead of `15` m/s². The load on entering
zero flow is suppressed too. This is not the deliberate initial waiting period before simulation.

**Suggested fix.** Prefer the ordinary `do_step` path for zero flow, including controller and output
updates. First check that zero velocities and degenerate wake directions are safe for both solvers.
If a special path is necessary, it must advance the same histories and evaluate loads that can
remain nonzero. Clearing the history alone would still discard the acceleration transient.
Address item 11 in the same change.

**Check.** Compare the sequence above in the FMU and a direct core simulation with added mass on.
Check entry and exit loads. Repeat with an established dynamic wake and compare shed strengths and
point positions across the skipped interval, not just the force after flow resumes.

### [x] 3. Measure apparent wind azimuth in the plane normal to the rotation axis

**Decision (2027-01-01): confirmed and fixed.** The examples are correct (the triple product is
exactly zero for `(10, 0, 5)`, which takes the negative branch). With `cos θ = cos φ cos e`, the
error is largest close to head and following wind: directions with `|φ| < e` are unreachable and
the sign jumps across zero. New `SpatialVector::signed_angle_around_axis` in Stormath
(`atan2(n·(a×b), a·b − (a·n)(b·n))`, zero for a zero axis or projection, range (−π, π]);
`signed_angle_between` is unchanged. Used in `InflowCorrections::apparent_wind_direction`,
`WindEnvironment::apparent_wind_direction_from_condition_and_linear_velocity` and (as a pure
simplification, identical results) the controller measurement. The reference direction of the
corrections only has to be non-parallel to the axis, so it is projected as well. The Python
mirrors in `stormbird_setup` (`SpatialVector.signed_angle_around_axis`, used by
`InflowCorrections.apparent_wind_direction` and the wind environment) are changed the same way, so
the force tuning stays consistent. Only the reference case `bug11_corrections_with_heading_and_roll`
changed (about 0.02 % of the forces, far from head wind); regenerated alone and recorded in the
manifest. Tests: Stormath unit tests (both precisions), axial-velocity invariance with identity
and rolled poses, small lateral velocities near head wind, and the wind environment helper. The
sign of `linear_velocity` in the environment helpers is left for item 10.

**Where:** `stormbird/src/inflow_corrections/mod.rs:190–191,242–261`,
`stormbird/src/wind/environment.rs:244–258` and `stormath/src/spatial_vector/vector_math.rs:66–95`.

**Problem and reasoning.** `signed_angle_between` measures the full 3D angle; its axis only chooses
the sign. The callers want an angle *around* the axis. With reference `+x` and axis `−z`, velocity
`(10, 0, 5)` gives `−26.57°` instead of `0°`. A tiny lateral change across zero can flip the sign
of that entire angle. Heave, heel, pitch or vertical gusts can therefore select incorrect inflow
correction tables, changing the corrected air velocity at the sails and wake points.

**Suggested fix.** Project the reference and velocity onto the plane normal to the axis before
measuring their angle, as in `stormbird/src/controller/measurements.rs:255–258`. Alternatively,
add a dedicated azimuth helper using `atan2` and a normalized axis. Define the fallback when either
projection is negligible. Do not silently change the meaning of the general 3D signed-angle API.

**Check.** Vary only the axial velocity and verify identical direction brackets and correction
factors. With `(10, −10, 10)` expect `45°`, not `54.74°`. Repeat with a rotated correction frame
and with small positive and negative lateral velocities.

### [x] 4. Apply FMU controller rate limits over the interval in which the change takes effect

**Decision (2027-01-01): confirmed and fixed, together with design question 2.** The controller no
longer uses clock differences. It sums the `time_step` of each call where it is active (the first
call, and calls from `start_time`) and limits the change of an output over that sum, then resets
it. `time_step` is defined as the length of the step that the output is applied over: the step
that ends at the call for updates before a step (freestream path, unchanged results), and the next
step for updates after a step (result path, actuator line, FMU). This gives the interval between
the steps where successive outputs take effect, also with `time_steps_between_updates > 1`, and no
signatures change (the enum considered first was not needed). Scheduling still uses `time`. The
public field `last_update_time` is replaced by `active_time_since_last_output`. Tests: controller
unit tests (steps `1, 0.01, 0.01`, increasing steps, the unchanged freestream path, held steps,
start-time hold, internal-state limit) and FMU tests (step-size change, calm period), which fail on
the old code with 100x and 13x the limit. No reference case changed. Book, FMU README, interface
docs and changelogs updated.

**Where:** `FMU/src/lib.rs:532–535`, `stormbird/src/controller/dynamic.rs:95–112` and
`stormbird/src/controller/set_points/dynamic.rs:20–51`.

**Problem and reasoning.** The result-based FMU controller computes settings for the next call.
The FMU passes the upcoming communication step, but after the first update the controller normally
uses `time − last_update_time`, the preceding interval. At a limit of `10°/s`, a change from a
`1 s` step to a `0.01 s` step permits `10°` instead of `0.1°`. The tracker then sees `1000°/s`.
This affects off-axis point velocities and internal-state limits as well as the controller output.

**Suggested fix.** Distinguish measurement time from the effective time of the commanded settings.
For the FMU, accumulate elapsed time between effective output times, using the upcoming interval
for the first command. Preserve the scheduling clock for `start_time` and the semantics of core
callers that apply changes immediately. Account for settings held across multiple controller calls.

**Check.** Use a distant target with updates every step and communication intervals `1, 0.01, 0.01 s`.
Measure the changes between settings actually used by successive solves. Repeat with increasing
steps, internal-state limits and `time_steps_between_updates > 1`.

### [x] 5. Build the initial wake without damping against uninitialized points

**Decision (2027-01-01): confirmed and fixed, together with item 7.** A probe confirmed it: with
`d = 0.9` the rows were irregular and a fresh wake in a lateral wind pointed mostly along the chord,
`d = 1` collapsed the wake at the wing, and a restart depended on the old points. The damping factor
is now an explicit argument of `update_wake_points_before_solving`: the physical steps pass the
`shape_damping_factor` (also in the actuator line correction), and the artificial steps of
`initialize_with_velocity_and_time_step` pass zero. That covers the builder (through
`initialize_based_on_chord_length`), the simulation start and restarts, and the actuator line. The
`DynamicWakeBuilder` now rejects damping outside `[0, 1]` (the actuator line correction builder
already did). Tests in `wake/dynamic_wake/tests/initialization.rs`: the initial shape is the same
for `d = 0, 0.9, 1` and matches the expected geometry, a fully damped wake stays fixed after the
initialization, a restart with a new wind direction equals a new wake (`d = 0, 0.9`), and invalid
damping gives an error. The explicit damping argument was removed again with item 6, where the
damping moved from the positions to the induced velocities; the initialization is then undamped by
construction.

**Where:** `wake/dynamic_wake/builder.rs:166–174,227–230`,
`wake/dynamic_wake/initialization.rs:32–52` and `wake/dynamic_wake/update_data.rs:185–193,320–333`.

**Problem and reasoning.** The builder places all rows on the wing. Artificial initialization steps
then use the regular damped update. At `shape_damping_factor = 1`, every free point keeps its
initial position, and the last panel has no direction to extend along. The result is a collapsed
wake, not an initialized wake held fixed. With `d = 0.9`, six updates from zero displacement toward
`0.75 m` reach only `0.75 (1 − 0.9⁶) = 0.3514 m` in that pass. On restart the old free points can
instead leave part of the old wake shape in the new one.

**Suggested fix.** Build the complete starting geometry without shape damping in both builder and
simulation initialization. Apply the configured damping only to subsequent physical updates. Make
sure a restart does not depend on old free-point positions. Coordinate with items 6 and 7.

**Check.** For nonzero uniform inflow, compare the initial first-panel length and downstream rows
for damping `0`, `0.9` and `1`. With `1`, check that the initialized free points stay fixed under
unchanged conditions. Restart after changing wind direction and compare with a fresh model.

## Medium priority — wake behavior, initialization and outputs

### [x] 6. Decide how shape damping should follow moving geometry

**Decision (2027-01-01): confirmed and fixed.** The intent of the damping is to damp the movement
from the lift-induced velocities (shape instabilities), not the response to the freestream or the
motion. The position blend is removed; instead the stored induced velocity at each wake point is
filtered in time, `u_i = d u_i,old + (1 − d) u_i,new`, per point index (same distance behind the
wing), in `update_induced_velocity_at_points`. No extra storage or induced velocity evaluations.
The freestream and the wing motion act directly, the first panel always has its specified length,
a converged shape is unchanged, and `d = 1` means that the induced velocities never move the wake
(instead of fixed world positions). The `ActualVelocity` direction uses the stored velocity, so
its induced part is damped too. Tests: `wake/dynamic_wake/tests/shape_damping.rs` (first stored
value is `(1 − d)` times the computed one, converged shape independent of `d`, `d = 1`, freestream
not damped) and in `tests/wake_convection.rs` (reference frame velocity equivalent to translation
with damping and wake induction, and the first panel length with a moving wing and damping). Found
on the way, and fixed separately: the simulation initialized the wake with
`air − reference_frame_velocity`, without the velocity of the body from the pose, so a translating
pose started with a wake built as if the body were at rest. It now uses the average felt velocity
at the control points (the wing is held fixed in the artificial steps). Tests in
`tests/wake_convection.rs`: the initialized wake behind a moving wing, and the equivalence tests
with an already moving ship from the first step.

**Where:** `wake/dynamic_wake/update_data.rs:185–193,320–333,362–375` and
`book/src/lifting_line/wake.md:243–254`.

**Problem and reasoning.** The code implements the documented blend of absolute old and new
positions. For the first free row that conflicts with the separately specified fixed first-panel
length. Start at `x = 0` with the free point at `0.75 m`, translate the wing to `1 m` and keep the
same direction. At `d = 0.5` the endpoint becomes `(0.75 + 1.75)/2 = 1.25 m`: the panel is only
`0.25 m` long. A `2 m` translation reverses it. Representing the same translation through the
reference frame can give a different relative shape. This requires a convention decision.

**Suggested fix.** For the attached panel, damp the direction relative to its attachment, normalize
with a fallback for opposing or zero directions, and enforce the target length. For downstream
rows, consider damping departures from undisturbed convection rather than absolute positions.
Specify whether `d = 1` freezes world positions or relative shape and document any exception for
the attached row before changing behavior.

**Check.** Repeat the example above and compare equivalent translating-wing and moving-reference
cases in uniform air, with no fixed external geometry. Compare points relative to the wing and
induced velocities. Confirm that `d = 0` is unchanged.

### [x] 7. Reset the dynamic wake startup counter on restart

**Decision (2027-01-01): confirmed and fixed with item 5.** `initialize_with_velocity_and_time_step`
resets `number_of_time_steps_completed` to zero before the artificial steps. Body and wing motion
history is not touched. Test: a wake restarted after 20 steps equals a new wake after the
initialization and in the next five steps (points, strengths, stored velocities, counter), with
`ratio_of_wake_affected_by_induced_velocities = 0.5` and both `Freestream` and `ActualVelocity`.
This test fails without the reset.

**Where:** `stormbird/src/lifting_line/simulation/dynamic.rs:162–168,287–309`,
`wake/dynamic_wake/initialization.rs:32–52` and `wake/dynamic_wake/update_data.rs:158–178`.

**Problem and reasoning.** `restart()` requests initialization and the wake clears strengths and
velocities, but `number_of_time_steps_completed` survives. The `> 2` gate controls both induction
at wake points and the startup fallback for `ActualVelocity`. A wake restarted after 100 steps can
compute induction after its first solve and use it on step two, rather than first computing it at
the end of step four and using it on step five. The old counter also affects artificial updates.

**Suggested fix.** Reset the counter before the artificial steps in
`initialize_with_velocity_and_time_step`. Preserve body and wing motion history as intended.

**Check.** Compare the first five steps after restart with a fresh model at identical pose, motion
and inflow. Enable wake induction and `ActualVelocity`; check the fallback, counter and velocities.

### [x] 8. Separate induction needed for `ActualVelocity` from induction used for convection

**Decision (2027-01-01): confirmed and fixed.** The ratio and the first-panel direction are kept
independent. The new `points_moved_with_induced_velocities` (stored in `WakeSettings`) gives the
streamed rows where the ratio allows induction; `points_with_induced_velocities` (where it is
computed and stored) is that range plus rows 0 and 1 for `ActualVelocity`. The streaming only adds
the stored induced velocity inside the moved range, otherwise the freestream alone. The stored
ranges are unchanged. No reference case uses `ActualVelocity`. Tests in
`wake/dynamic_wake/tests/induced_velocity_points.rs`: a table test of the moved range, and after
startup with `ActualVelocity` and no damping, row 2 is old row 1 plus `dt` times the freestream at
ratio 0 (while the first panels still follow the induced direction), and includes the induction at
ratio 0.5. The streaming test fails on the old code.

**Where:** `wake/dynamic_wake/settings.rs:99–139`, `wake/dynamic_wake/mod.rs` and
`wake/dynamic_wake/update_data.rs:232–265,362–375`.

**Problem and reasoning.** With `ActualVelocity` and `ratio_of_wake_affected_by_induced_velocities = 0`,
rows 0 and 1 still need induction for the first-panel direction. That calculation is intentional.
However, streaming row 1 into row 2 calls `velocity_at_point`, which adds the same induction to
convection. With at least three panels this affects a streamed row despite the documented zero
fraction. The existing range check only verifies where induction is computed, not how it is used.

**Suggested fix.** Track the streamed rows allowed to use induction separately from the larger
range where it must be computed. Retain both row samples for the first-panel direction. If the
coupling is intentional, document the zero-ratio exception explicitly instead.

**Check.** After startup, use nonzero induction at row 1 and no damping. At ratio zero, row 2
should move from old row 1 by freestream relative to the reference frame times `dt` only, while the
first-panel direction still includes induction. Repeat with a positive ratio covering row 1.

### [x] 9. Initialize FMU wing-angle history from the initial inputs

**Decision (2027-01-01): confirmed and fixed.** A probe gave 1.745 rad/s (10° over 0.1 s) in the
first simulated step at startup, after waiting and after a model switch. The core keeps its builder
convention; the new `Simulation::set_initial_local_wing_angles` (and the `CompleteSailModel`
wrapper) sets the angles and also the previous wing angles of the kinematics tracker
(`KinematicsTracker::set_previous_wing_angles`), without touching the body motion history. The
dynamic FMU uses it in the first simulated step of the active model (`model_steps_completed == 0`);
later input changes without a controller are real commands with a rate. Calm periods do not
re-seed (the model keeps stepping, item 2). Tests: core `initial_wing_angles_give_zero_rates`
(same result as builder angles for kinked and offset-axis wings, and a wrapped rate 179° → −179°);
FMU tests for startup, waiting and switching, the same forces as the builder angle for an
offset-axis wing, and a wrapped commanded rate. The two FMU rate-limit tests no longer skip the
first step. All new FMU tests fail on the old logic.

**Where:** `FMU/src/lib.rs:439–449,577–584`, `FMU/src/setup.rs:66–87`,
`stormbird/src/lifting_line/kinematics.rs:84–96,146–159` and
`stormbird/src/line_force_model/force_calculations.rs:124–140`.

**Problem and reasoning.** The core intentionally differences the first wing angles against the
builder angles. The FMU describes its inputs as initial settings but applies them after creating
that history. An initial `30°` instead of the builder's `0°` over `0.01 s` produces `52.36 rad/s`,
or `52.36 m/s` at a control point `1 m` off-axis. This can occur after model selection or waiting,
because the waiting branch advances motion before applying control inputs. On-axis points hide it.

**Suggested fix.** If these values are initial conditions, seed only the previous wing angles when
the initial controls are first applied to each activated model. Preserve transferred body motion.
Do not reseed on every zero-flow call or suppress real subsequent commands. Leave the core's
builder convention intact.

**Check.** Compare an off-axis wing initialized through the builder with one initialized through
FMU inputs. Check startup, waiting and model switching, then command a real angle change and verify
that the next rate is nonzero and correctly wrapped.

### [x] 10. Resolve the linear-velocity sign in the apparent-wind helpers

**Decision (2027-01-01): not a numerical bug; documented (option 1, chosen by the user).** All
callers already pass minus the ship velocity: stormbird_setup uses
`linear_velocity_from_ship_velocity` (documented there as "the apparent wind is the true wind plus
this velocity") in the inflow corrections, force tuning, sails-on-ship, report and OpenFOAM builder;
the pystormbird example passes `[ship_speed, 0, 0]` for a ship sailing in −x; stormflow's
`linear_velocity` uses the same convention. The Rust docs, the pystormbird `.pyi`, the stormflow
builder field and the book (`utils/wind_environment.md`) now state that `linear_velocity` is added to
the true wind, i.e., minus the ship velocity, the opposite of the core's body velocity. Changing the
convention (option 2) was rejected: a large migration across packages with a risk of silent sign
errors with positional arguments. Test: `apparent_wind_with_minus_the_ship_velocity_equals_the_felt_velocity`
(steady, unsteady without gusts, and the direction, with a crosswind).

**Where:** `stormbird/src/wind/environment.rs:204–258`.

**Problem and reasoning.** `steady_apparent_wind_velocity_vector_at_location`, its unsteady
counterpart and `apparent_wind_direction_from_condition_and_linear_velocity` add `linear_velocity`.
If the argument is the actual body velocity, this is opposite to the main felt-velocity convention.
Air at `(10, 0, 0)` and a ship at `(−5, 0, 0)` give `5` instead of `15 m/s`. The main lifting-line
and FMU force paths use the newer subtraction and do not depend on these helpers.

**Suggested fix.** Establish whether existing callers pass ship velocity or its negative. Prefer
subtracting actual ship velocity consistently. If preserving an additive wind contribution, name
and document it explicitly and provide a migration path. Apply the azimuth correction in item 3.

**Check.** Compare both vector helpers with the core felt freestream for pure translation, with
no gusts for the steady comparison. Include crosswind to catch direction errors as well as speed.

### [x] 11. Preserve input power and internal-state outputs at zero flow

**Decision (2027-01-01): confirmed and fixed with item 2** (the outputs now come from the normal
result). Also fixed in the steady FMU, which had the same early return: in calm it now solves the
lifting line simulation directly with the current settings, skipping the controller and the
loading optimization. Tests: `input_power_and_internal_state_in_calm_wind` (dynamic),
`input_power_and_internal_state_without_flow` and `controller_holds_the_settings_without_flow`
(steady, the latter with and without `optimize_loading`).

**Where:** `FMU/src/lib.rs:499–511`, `interfaces/fmus/stormbird_fmu_common/src/outputs.rs:43–82`
and `stormbird/src/line_force_model/input_power.rs:61–78`.

**Problem and reasoning.** The zero-flow branch clears forces and measurements, which also clears
power and reported internal state. `DirectFromInternalState` and `InterpolateFromInternalState`
can consume power independently of flow. A constant state of `5000` with the direct model should
report `5000 W`, not zero. The input was already applied before the early return.

**Suggested fix.** Prefer normal result and measurement generation as part of item 2. If an early
return remains, compute the applicable power and report the actual active states separately.

**Check.** In calm air without a controller, check per-sail power, total power and state for the
direct and interpolated models. Ensure unused sail slots still report zero.

### [x] 12. Account for moving-average timing in FMU motion diagnostics

**Decision (2027-01-01): confirmed and fixed; the diagnostics check the raw inputs.** The example
and the filling-window case are right (no effect on forces: the simulation uses the given velocity).
The diagnostics are documented as a check of the inputs, so the dynamic FMU now keeps a separate
`KinematicsTracker` for the raw motion input (`raw_input_motion_history`), which gives the
calculated velocities (finite difference) and the residual (given velocity), with the same core
math; the filtered motion still goes to the simulation. The history restarts with
`motion_is_initialized` (first step, switch to another rotation type). Without the filter, the
outputs are unchanged. The filter limitation (consistent only with a constant step and a full
window) is documented in the README and the book. Only the calculated velocities of the FMU reference
case `fmu_moving_average_heading_across_pi` changed (regenerated, in the manifest);
`filtered_heading_across_pi` now expects the raw change (2°/step). New tests: Astra's variable-step
example, a filling window with heave and yaw, and a wrong-sign heave velocity giving a residual of
twice the velocity with the filter; all fail on the old code.

**Where:** `FMU/src/input_filters.rs:109–118`, `FMU/src/lib.rs:422–432,709–720`,
`stormbird/src/lifting_line/kinematics.rs:187–206` and `stormath/src/smoothing/moving_average.rs`.

**Problem and reasoning.** Sample-based averages of poses are differenced over the latest raw
sample interval. For a two-sample window at times `[0, 1, 3] s` and constant heave speed `1 m/s`,
filtered heights are `[0, 0.5, 2] m`. The final derivative is `(2 − 0.5)/2 = 0.75 m/s` while the
filtered velocity is `1 m/s`. The residual is `0.25 m/s` for consistent inputs. A filling window
can also cause this at constant step size. The diagnostic velocity is not itself used for forces.

**Suggested fix.** Decide whether diagnostics should check raw inputs or filtered motion. For raw
inputs keep a separate unfiltered history. For filtered motion consider a time-based filter or
track effective window times and align velocities accordingly. Do not substitute filter times for
physical wake integration intervals. Document any remaining startup or rotation limitations.

**Check.** Use the example above, constant-step startup and a constant-rate rotation. Compare with
filtering disabled and verify that deliberately inconsistent inputs still produce a residual.

### [x] 13. Interpolate span-point values using the actual line-element lengths

**Decision (2027-01-01): confirmed and fixed, together with item 20 and an audit of the line force
model for equal-length assumptions (requested by the user, as varying line lengths are planned).**
Within a segment the builder makes equal elements, so before the fix the error only occurred at
segment boundaries. `geometry::span_point_values_from_ctrl_point_values` takes the element lengths
and interpolates `u1 + (u2 − u1) L1/(L1 + L2)` (exactly ½ for equal lengths); the extrapolation is
exact linear extrapolation with the same distances (item 20). Only the reference case
`bug5_kinked_wing_with_wing_angle` changed (about 5e-5 of the forces; regenerated, in the manifest).

Audit, fixed (no change with equal lengths within a wing):
- The prescribed circulation correction scaled the shape with plain per-wing means of Γ/U and of
  the shape; now length-weighted, so the span integral of Γ/U is kept.
- The controller's `SpanwiseMeasurement` took a plain mean over the control points in the range;
  now length-weighted (new field `span_line_lengths`, filled by the builder; empty = equal weights).
- Stormath `GaussianSmoothing::number_of_end_insertions` used the spacing at the start for both
  ends; now the smaller end spacing, so both ends are padded over 4σ.

Audit, checked and fine: the spanwise distances of the control points (actual distances), the
forces, added mass, input power and gyroscopic moment (per-element areas/lengths), the force
corrections, and `interpolate_values_to_spanwise_location` (actual distances).

Audit, found later:
- `LineForceModel::average_chord_length`, the dynamic wake `representative_chord_length` and the
  quasi-steady wake's average chord were plain averages over the elements. Fixed (2027-01-02, user
  decision): the mean chord is the total area divided by the total length, used by both wakes and
  the actuator line corrections; the dynamic wake built before the first step weights the chord
  vectors with the line lengths. Regenerated `qs_raked_and_straight_wings_roll_finite_difference`
  (about 4e-9 of the forces). Test `average_chord_length_is_the_area_divided_by_the_span`.
- The cubic polynomial and Gaussian circulation smoothing assume equal spacing. Moved to
  `known_missing_features_and_minor_bugs.md` (user decision, 2027-01-02).

Tests: `line_force_model/tests/unequal_line_lengths.rs` (Astra's example, extrapolation, separate
and single-element wings, `ω × x` and a linear chord on a wing with lengths 1, 3, 3, 3, the
weighted measurement, the span integral of the prescribed circulation) and the stormath end padding
test. The measurement, prescribed and padding tests fail on the old code.

**Where:** `stormbird/src/line_force_model/geometry.rs:155–199`, `wake/quasi_steady_wake.rs:83–89`
and `wake/dynamic_wake/update_data.rs:216–229`.

**Problem and reasoning.** The shared point receives the arithmetic mean of neighboring midpoint
values. This is linear interpolation to the shared endpoint only for equal spacing. For endpoints
`0, 1, 4` and `u(z) = z`, the control values are `0.5, 2.5`. The mean is `1.5` instead of `1`.
Rigid-body rotational velocity is linear in position, so this affects wake directions even in
uniform air. The same mapping is used for chord vectors at span points.

**Suggested fix.** Supply geometry or precomputed weights to the mapping. For adjacent lengths
`L1, L2`, use `(L2 u1 + L1 u2)/(L1 + L2)` for interpolation along the span. For bent wings,
consider evaluating known rigid-body velocities directly at span points. Retain the existing
nearest-value endpoint convention when extrapolation is disabled.

**Check.** Use the unequal straight elements above with a known rotational velocity and compare
against `ω × x` at the shared point. Include uniform spacing and separate adjacent wings.

### [x] 14. Clear fixed induction when switching to steady-state strength updating

**Decision (2027-01-02): not a bug, closed without changes.** The setting is copied from the
builder when the wake is built and never changed afterwards: no code, interface (pystormbird,
cstormbird, FMUs, actuator line) or serialization changes it on a wake in use. Each mode is
consistent from the start (fixed velocities recomputed in world axes each step, or zero for the
whole run), so there is no stale or doubly rotated induction. Only direct mutation of the public
fields of a running simulation could trigger it, which is not a supported use.

**Where:** `wake/frozen_wake.rs:240–260,304–327,338–347,375–382`.

**Problem and reasoning.** With `steady_state_strength_update`, the variable influence matrix
covers the entire strip. `update_fixed_velocities` returns without clearing the previous free-wake
contribution. Switching a developed dynamic wake to this setting can add old induction of `−2 m/s`
to a new whole-wake value of `−3 m/s`, yielding `−5 m/s`. Old body-axis values may also be rotated
again. A model built with this setting from the start has zero buffers and is unaffected.

**Suggested fix.** Zero both fixed self- and other-induced arrays before returning, or make the
transition explicitly rebuild the frozen wake. If runtime changes are unsupported, enforce that
rather than silently accepting the change.

**Check.** Switch after nonzero free-wake induction develops. Compare with a newly built frozen
wake for the same geometry and strengths, including a non-identity body orientation.

## Lower priority — numerical robustness and edge cases

### [x] 15. Preserve small angles near parallel and antiparallel vectors

**Decision (2027-01-02): confirmed (single precision) and fixed.** Measured: in f32, angles below
about 1e-4 rad gave zero and 1e-3 rad was 2.3 % wrong; in f64 the error was below 1e-8 rad.
`absolute_angle_between` uses `atan2(|a × b|, a · b)`, and `angles_of_attack` uses
`signed_angle_around_axis` (the same projection, with atan2). Tests in both precisions: small angles
near 0 and π, signs, parallel, antiparallel and zero vectors, and small angles of attack with a span
velocity. No reference case changed.

**Where:** `stormath/src/spatial_vector/vector_math.rs:66–95`.

**Problem and reasoning.** `acos` of the normalized dot product loses the angle when the cosine
rounds to `±1`. Against `(1, 0, 0)`, `(1, 1e−9, 0)` can give zero in double precision, as can
`(1, 1e−4, 0)` in single precision. This affects small angles of attack and measurements near zero.

**Suggested fix.** Use `atan2(|a × b|, a · b)` for the unsigned angle, preserving the zero-vector
policy and signed-angle convention. Scale inputs where necessary to avoid overflow. This does not
replace the azimuth projection in item 3.

**Check.** Compare small known angles near zero and π in both precisions. Check signs, exact
parallel and antiparallel vectors, and zero vectors.

### [x] 16. Avoid interpreting spanwise projection noise as a flow direction

**Decision (2027-01-02): not a bug in practice, closed without changes.** Confirmed that flow
exactly along a tilted span leaves a residual of about 3e-16 (f64) or 1e-7 (f32) of the velocity,
and an arbitrary angle. But the circulation and forces scale with the in-plane speed, so they are
effectively zero; zero velocity and flow along an exactly vertical span give an exact zero; and the
case needs a freestream exactly along a tilted span. The behaviour is documented on
`signed_angle_around_axis` (item 3). A tolerance would add a threshold policy for a case that does
not occur.

**Where:** `stormath/src/spatial_vector/vector_math.rs:100–110`, `stormath/src/consts.rs` and
`stormbird/src/line_force_model/force_calculations.rs:202–223`.

**Problem and reasoning.** Subtracting the projection of `(1, 0, 1)` on a parallel span can leave
components of order `2.2e−16` in double precision. `MIN_POSITIVE` is the smallest positive normal
number, not a roundoff tolerance. A residual perpendicular to a y-directed chord can yield an
angle near `±90°` rather than zero. Direct loading is usually tiny, but stall history or a
normalized wake direction can retain a large error. Repeated projections can change the residual.

**Suggested fix.** Detect negligible transverse speed relative to the original velocity scale and
machine epsilon where the original scale is still available. Define safe zero-direction behavior
for angle and wake callers. Avoid a blanket absolute cutoff that suppresses real low-speed flow.

**Check.** Use exactly spanwise flow along tilted spans and then add a small resolvable transverse
component. Check both the direct angle helper and the full solver path in both precisions.

### [x] 17. Reduce cancellation in the non-uniform backward derivative

**Decision (2027-01-02): confirmed (small) and fixed.** Measured for constant data of 10–21: about
1e-13 in f64, and 1e-5 to 7e-4 in f32 with ordinary steps (under 0.5 N with the added mass of a large
wing). The derivative uses the algebraically identical difference form
`c2 (f2 − f1) − c0 (f1 − f0)`, since `c1 = c2 + c0`. Test: constant scalars and vectors give exactly
zero for several step sizes, including the extreme ratio; the quadratic, equal-step and order tests
still pass.

**Where:** `stormath/src/finite_difference.rs:71–77` and `stormbird/src/lifting_line/kinematics.rs:224–259`.

**Problem and reasoning.** The coefficients are correct, but multiplying absolute velocities by
large coefficients before subtracting can create acceleration from constant velocity. For `f32`,
`[1, 1, 1] m/s` with intervals `[2⁻²⁴, 1] s` gives `2 m/s²` in an isolated arithmetic check.
This is an extreme step ratio, not an ordinary fixed-step error.

**Suggested fix.** Use the equivalent difference form with the current newest and oldest weights:

```rust
(data[2] - data[1]) * coefficient_newest
    - (data[1] - data[0]) * coefficient_oldest
```

**Check.** Identical samples must give zero for finite coefficients. Check a quadratic at unequal
intervals and the ordinary equal-step case to verify the signs and interval ordering.

### [x] 18. Normalize large finite rotation axes without overflowing the squared norm

**Decision (2027-01-02): not a bug in practice; one validation added.** Overflow needs components
above about 1e154 (f64) or 1.8e19 (f32), far from axes in metres. No robust norm. `WingRotationAxis::check`
rejects a direction whose computed length is not finite and positive, so a user-given axis cannot
silently become the identity rotation. Test: added to `invalid_rotation_axis_gives_an_error`.

**Where:** `stormath/src/spatial_vector/vector_math.rs:19–45`, `stormath/src/rotation/quaternion.rs:124–137`
and `stormbird/src/line_force_model/geometry.rs:243–258`.

**Problem and reasoning.** A finite axis `(1e200, 0, 0)` in `f64` has an overflowing squared norm.
Dividing by infinity produces a zero axis, which can turn a quarter turn into the identity. Finite
component and nonzero-length checks do not reject an infinite computed length. The equivalent
single-precision example is `(1e20, 0, 0)`.

**Suggested fix.** Scale by the largest absolute component before normalizing, or use a robust
norm such as chained `hypot`. Handle zero and non-finite axes explicitly at input boundaries.

**Check.** Rotating `+y` by `π/2` around each scaled x-axis must produce `+z`, as for a unit axis.
Include a very small finite axis and the documented zero-axis behavior.

### [x] 19. Clear stale FMU motion diagnostics and the active index after errors

**Decision (2027-01-02): confirmed and fixed in both FMUs.** `set_error` in the dynamic FMU also
zeroes the eight motion debug outputs (through the new `set_motion_debug_output`, used by the
normal update too) and clears the raw input motion history; both FMUs set
`active_sail_model_index = 0`, following the documented rule that all outputs apart from
`error_code` are zero (user decision: zero rather than keeping the index or −1). Test
`all_outputs_are_zero_after_an_error` in both FMUs, with the output names read from the embedded
model description, so that every output is checked; both fail on the old code.

**Where:** `FMU/src/lib.rs:357–384,709–737` and `FMU/README.md:285–295`.

**Problem and reasoning.** `set_error` removes the model and clears shared forces and measurements,
but leaves calculated linear and angular velocities, consistency residuals and the active model
index unchanged. Later calls return immediately. This contradicts the documented rule that all
outputs except `error_code` are zero after an error.

**Suggested fix.** Centralize clearing of all non-error outputs on terminal errors. Keep this
separate from normal zero-flow handling, where the model and motion remain valid.

**Check.** Produce nonzero diagnostics on a nonzero model index, select an invalid index and verify
that only `error_code` remains nonzero, including on the following call.

### [x] 20. Correct optional endpoint extrapolation and handle one-element wings

**Decision (2027-01-01): confirmed and fixed with item 13.** The extrapolation uses the actual
distances, `u1 + (u1 − u2) L1/(L1 + L2)`, at both ends; a one-element wing returns its value at both
ends and never reads another wing. No caller uses `extrapolate_ends = true`. Tested with uniform and
unequal elements, and with a single-element wing alone and between two other wings.

**Where:** `stormbird/src/line_force_model/geometry.rs:170–196` and
`stormbird/src/line_force_model/value_mapping.rs:84–101`.

**Problem and reasoning.** With `extrapolate_ends = true`, the helper adds a full midpoint-to-midpoint
difference. On a uniform grid the endpoint is only half that distance away. Values `0.5, 1.5` at
those positions give `−0.5` at zero instead of `0`. A one-element wing has no second midpoint;
neighbor indexing can read another wing or panic. The reviewed lifting-line wake calls use `false`.

**Suggested fix.** Use the actual endpoint and midpoint distances from item 13 on both ends.
For one element, return its value at both endpoints or reject extrapolation explicitly. Never
index outside the current wing range.

**Check.** Extrapolate a linear field on uniform and unequal elements. Include a single-element
wing alone and between two other wings with distinct values.

## Design and documentation questions, not additional confirmed bugs

1. **`ActualVelocity` time levels.** `wake/dynamic_wake/update_data.rs` combines current freestream
   sampled at the old points, previous induction and current body motion. This is intentional in
   [motion_rework.md](motion_rework.md) (step 5). Clarify `book/src/lifting_line/wake.md:249`
   rather than changing the algorithm to use an entirely previous-step velocity.
   **Decision (2027-01-02): documentation only.** The mix of times is intended. The book
   (`wake.md`, the `ActualVelocity` option) and the doc comment of
   `first_free_wake_points_direction_actual_velocity` now describe it: freestream of the new time
   step sampled at the points before they move, induction from the end of the previous step, and
   the motion of the new step; the freestream direction in the first three steps.
2. **[Resolved with item 4] Controller `start_time`.** The held time is not counted in the rate
   limits, so the first change after the hold (or after a calm period in the FMU) is limited to a
   single step. (Original question: the first update is unconditional by design; should the
   first update after the hold receive a rate allowance for the entire waiting period? Decided:
   no.)
3. **Controller speed convention.** `stormbird/src/controller/input.rs` measures full speed on the
   freestream path, while the result path sees section-plane speed. For a vertical sail with
   `(10, 0, 5)` and no induction this is `11.18` versus `10 m/s`. Decide which quantity each path
   should measure during the planned controller review. Do not change it accidentally in item 1.
   **Decision (2027-01-02): fixed now (user decision).** The section models use the speed in the
   section plane (the solver velocities have no span component), e.g., for the spin ratio of a
   rotor sail, and so does the result path. The freestream path (`new_from_velocity`) now measures
   the speed after removing the span velocity, so a spin ratio set point is converted to the
   intended revolutions per second. Test `measured_speed_is_in_the_section_plane`; regenerated
   `bug8_optimal_loading_with_rotated_pose` (rotor sails with 5° roll, about 1.6e-5).
4. **Gyroscopic moment for a tilted local rotation axis.** The body-only precession rate in
   `stormbird/src/line_force_model/force_calculations.rs:942–989` is appropriate for a straight
   rotor turning about its own span. If a local wing rotation can tilt the rotor axis, decide
   whether to include that precession rate or document the restriction. This extends the model.
   **Decision (2027-01-02): fixed now (user decision), with the documentation focused on rotor
   sails.** The spin axis turns with `ω_body + θ̇_k a_k`; the wing angle rates are passed to the
   force calculations in the new `SectionalForcesInput::wing_angle_rates`. Nothing changes with the
   default axis along the span. The feature is meant for straight rotor sails spinning around their
   own axis; the general form is kept in case the use changes. Test
   `gyroscopic_moment_with_wing_angle_rate` (default axis unchanged; horizontal axis gives
   `L × (ω + θ̇ a)`), and the rates reach the force input in a dynamic simulation.
