# Change log Stormath

This file contains an overview of the changes made to Stormath, the mathematical utilities used by Stormbird.

## 0.6.0 - unreleased
### Breaking changes
- There is now one way to define and apply a rotation: the new `rotation` and `frame` modules (see the features below). The old Euler-angle helpers are removed:
  - The `rigid_body_motion` module, with `RigidBodyMotion` and `angular_velocity_from_rotation_change`. Use `RigidTransform` for the pose, `RigidBodyVelocity` for the velocities, and `RigidTransform::angular_velocity` or `Quaternion::body_angular_velocity` for the angular velocity from two rotations (which also fixes the sign of the axis close to a half turn).
  - The `spatial_vector::transformations` module, with all its `SpatialVector` functions: `rotate` (use `Quaternion::from_euler_angles(angles, rotation_type).rotate_vector(v)`), `rotate_around_axis` (use `Quaternion::from_axis_angle(axis, angle).rotate_vector(v)`; as before, the axis does not need to be normalized, and an axis of zero length gives no rotation), `rotate_around_coordinate_axis`, `from_rotated_to_global_system` (use the quaternion, `R v`), `in_rotated_coordinate_system` (use the inverse quaternion, `Rᵀ v`), and `moment_in_new_coordinate_system`. The results of the replacements only differ at round-off level.
  - The unused `SpatialVector` functions `translate` (use `+`), `rotate_xyz` and `rotate_around_point`.
- `RotationType` moved to the new `rotation` module (`stormath::rotation::RotationType`). The old path, `spatial_vector::transformations::RotationType`, is removed.

### Features
- New `rotation` module, with `Quaternion` as the canonical representation of rotations. A `Quaternion` is always a unit quaternion, uses the standard (Hamilton, active rotation) convention, and composes with `*` in the same order as rotation matrices (`q2 * q1` is `q1` followed by `q2`). It can be converted to and from:
  - Euler angles, for all `RotationType` variants. `from_euler_angles` applies the rotations around the fixed axes in the order of the rotation type, e.g., `R = Rz Ry Rx` for `XYZ`, as the removed `SpatialVector::rotate`. `to_euler_angles` returns the middle angle in [−π/2, π/2] and the other angles in (−π, π], and sets the third angle to zero at gimbal lock. It uses the direct method of Bernardes and Viollet (2022), as in scipy, which reproduces the rotation accurately also close to gimbal lock.
  - Rotation vectors (`from_rotation_vector` and `to_rotation_vector`, i.e., the exponential and logarithmic maps). The log map is accurate for all angles up to π, and gives the same result for `q` and `−q`.
  - A new fixed-size `RotationMatrix`, for fast rotation of many vectors.
- `Quaternion::average` computes the average of rotations, with the method of Markley, Cheng, Crassidis and Oshman (2007): the eigenvector with the largest eigenvalue of `Σ q_i q_iᵀ`, which minimizes the sum of the squared Frobenius distances between the rotation matrices. It does not depend on the sign of each quaternion or on the order of the rotations, and gives the expected average across ±π, unlike an average of Euler angles. Used for the moving average filter of the rotation input of the dynamic lifting line FMU.
- `Quaternion::body_angular_velocity` computes the angular velocity, in body axes, from the change in rotation during a time step, as `log(R_prevᵀ R_curr) / time_step`. It is exact for a constant angular velocity, also close to a half turn, where the sign of the axis is kept (unlike the removed `angular_velocity_from_rotation_change`, which could flip the sign of the axis close to π).
- Quaternions serialize as `{"w", "x", "y", "z"}`. On input, unknown fields are rejected, a norm that differs from one by more than `NORM_TOLERANCE` (`1e-3`) is an error, and smaller deviations are normalized.
- New `frame` module with values that are tagged with the coordinate frame they are expressed in, so that values from different frames can not be mixed by mistake:
  - The `Frame` marker trait. The frames themselves are declared by the code that uses the module.
  - `FrameVector<F>` and `FramePoint<F>`, for vectors and points, with the usual arithmetic between points and vectors (e.g., point − point = vector, while point + point does not compile). They have the same memory layout as `SpatialVector` and serialize in the same way. `raw`/`from_raw` convert single values, and `slice_as_raw`/`slice_from_raw` convert slices without copying.
  - `RigidTransform<From, To>` (unit quaternion and translation). It transforms points with the translation and vectors without it, and has `inverse`, composition with `then` (which only compiles when the frame in the middle matches), batch transforms that use the rotation matrix, constructors from Euler angles and quaternions, and the angular velocity from two transforms.
  - `RigidBodyVelocity<F>`, with the linear and angular velocity and the velocity at a point.
- New `first_derivative_second_order_backward_non_uniform` in `finite_difference`: the second order backward difference for data points that are not equally spaced.
- New `fft` module with fast Fourier transforms in one and two dimensions (`fft`, `ifft`, `fft_2d`, `ifft_2d`), as a simple radix-2 algorithm for lengths that are powers of two, with the same conventions as numpy (no scaling of the forward transform, `1/N` in the inverse), and `frequencies` (as `numpy.fft.fftfreq`).
- New `complex` module with a minimal `Complex` number type, with the arithmetic needed for the Fourier transforms.
- New `SpatialVector::signed_angle_around_axis`: the signed angle between two vectors around an axis, i.e., after both are projected onto the plane normal to the axis, computed with `atan2`, so it is accurate also close to zero and π. Unlike `signed_angle_between`, which is unchanged and gives the full 3D angle with the sign from the axis, the components along the axis do not affect the result. Used for apparent wind directions in Stormbird.

### Changes
- The arithmetic and indexing operators, `From`, `Default` and the constructors of `SpatialVector` are marked with `#[inline]`. Without it, they could not be inlined in other crates unless link-time optimization was used, and every operator was a function call. In Stormbird, this made the lifting line simulations about 3.5–4 times slower in builds without link-time optimization, such as the FMUs and the C and OpenFOAM interfaces. The results are unchanged.

### Bug fixes
- `GaussianSmoothing::number_of_end_insertions` uses the smaller of the spacings at the two ends of the data, so that the inserted points cover four smoothing lengths at both ends. Before, the spacing at the start was used for both ends, so data with a smaller spacing at the end got too few inserted points there. The result is unchanged for data with the same spacing at both ends.
- `SpatialVector::absolute_angle_between`, and therefore `signed_angle_between`, computes the angle as `atan2(|a × b|, a · b)`. Before, it used the arc cosine of the normalized dot product, which loses small angles close to zero and π, where the cosine rounds to ±1: in single precision, angles below about 1e-4 rad were zero, and an angle of 1e-3 rad was about 2 % wrong. In double precision, the error was below about 1e-8 rad.
- `first_derivative_second_order_backward_non_uniform` computes the derivative from the differences of the data, `c2 (f2 − f1) − c0 (f1 − f0)`, which is the same scheme. Constant data now gives exactly zero; before, the round-off from subtracting the large products gave, e.g., up to about 7e-4 for a constant value of 20 in single precision with unequal step sizes.

## 0.5.1 - 2026-11-27
### Bug fixes
- `area_of_quadrilateral` used Brahmagupta's formula, which is only exact for quadrilaterals with all corners on a circle, e.g., rectangles. Skewed shapes got a too large area, e.g., a parallelogram with unit sides and an angle of 30 degrees got the area 1.0 instead of 0.5. The area is now half the length of the cross product of the diagonals, which is exact for all planar quadrilaterals. In Stormbird, the area is used in the far field model of the vortex panels in the dynamic wake, where skewed panels therefore induced too large velocities far from the panels, e.g., behind sails on a heeled ship.
- `cosine_transition_zero_to_one` returned NaN when the `transition_range` was zero and `x` was equal to `x_start`. It now returns one, i.e., a step.

### Changes
- `SpatialVector`, `RotationType` and `WindowSize` reject unknown fields in JSON input, e.g., a misspelled component of a vector, rather than ignoring them.

## 0.5.0 - 2026-11-14
### Breaking changes
- The `YawPitchRoll` variant of `RotationType` and the `SpatialVector::rotate_yaw_pitch_roll` function are removed. The rotation was by definition the same as `XYZ`, as yaw, pitch and roll around the rotated axes is the same as rotations around the fixed x, y and z axes, in that order. Use `XYZ` instead. JSON input with `"YawPitchRoll"` gives an error.

### Features
- New rotation types: `XZY`, `YXZ`, `YZX`, `ZXY` and `ZYX`, in addition to `XYZ`. The rotation vector always contains the angles around the x, y and z axes, while the rotation type defines the order in which the rotations around the fixed axes are applied. New `RotationType::axis_order` function, which returns this order, and new `SpatialVector::rotate_around_coordinate_axis` function, which rotates a vector around a single coordinate axis.
- New `angular_velocity_from_rotation_change` function in the `rigid_body_motion` module, which computes the angular velocity vector from the change in rotation during a time step, see the bug fix below.
- New `RigidBodyMotion::vector_from_body_fixed_to_global_coordinate_system` function, which is the inverse of `vector_in_body_fixed_coordinate_system`. It can, for instance, be used to convert an angular velocity in body fixed axes to the global angular velocity vector.

### Bug fixes
- `RigidBodyMotion::update_rotation_with_velocity_using_finite_difference` gave a wrong angular velocity when more than one rotation angle was different from zero. The angular velocity was computed as the time derivative of the rotation angles, which is only the angular velocity vector when the body rotates around a single axis. For instance, with a heading of 90 degrees, a roll rate was applied around the global x-axis rather than around the x-axis of the body, which then points along the global y-axis. The angular velocity is now computed from the rotation matrices, as the rotation around a single axis that takes the body from the old to the new rotation, divided by the time step. This is exact for a constant angular velocity during the time step, works for all rotation types, and handles angles that jump between -π and π, which was handled separately before. The results are unchanged for rotations around a single axis.

## 0.4.0 - 2026-10-23
### Highlights
- New bracketed root-finding method (Brent's method), through the `brent_solver` function. Used by Stormbird to find the operating point of fans. The solver returns an error if the function returns NaN, rather than continuing with an invalid value.

### Breaking changes
- `Matrix::linear_residual_absolute_sum` was renamed to `Matrix::linear_residual_absolute_mean`, as it returns the mean of the absolute values of the residual, not the sum. The returned value is unchanged.
- `EndCondition` and `WindowSize` in the smoothing module now implement the standard `FromStr` trait, so that they can be created with `parse`, and return an error for unknown names rather than panicking. The previous `from_str` methods, which panicked for unknown names, were removed.
- New `InvalidInput` variant in the `Error` enum, used for invalid input such as unknown names. The `Error` enum is now marked as `#[non_exhaustive]`, so that new variants can be added later without breaking changes. Matches on the enum must therefore include a wildcard arm.
- The `velocity_scale` function on the `ParticleSwarm` was removed, as it is no longer used in the velocity update.
- The minimum supported Rust version is now set to 1.85, through the `rust-version` field, as required by the `rand` dependency.

### Bug fixes
- `RigidBodyMotion::update_rotation_with_velocity_using_finite_difference` gave a wrong angular velocity when a rotation angle passed -π in the negative direction (i.e., jumped from close to -π to close to π), as `TAU` was added to the rotation difference rather than subtracted. Rotations passing π in the positive direction were handled correctly.
- The velocity update in the `ParticleSwarm` optimizer multiplied the velocity towards the local and global best positions with the range of the search domain, which made the particles overshoot and end up at the bounds when the range was larger than one. The velocity is no longer scaled.

### Other changes
- Updated the `rand` dependency to version 0.10. It is only used internally, in the `ParticleSwarm` optimizer.
- Added `repository`, `keywords` and `categories` to the crate metadata, and changed the license identifier from the deprecated `GPL-3.0` to `GPL-3.0-only`.
- Added documentation to all public modules, structures, fields and functions that were missing it.
- Fixed the documentation of `area_of_quadrilateral`, which described a different function.
- Fixed the formatting of lists in the documentation, and some typos in the documentation and README.
- Internal cleanup based on Clippy suggestions, without changes to the behavior.
- Fixed tests that failed or gave warnings with the `single_precision` feature, and added tests for the `ParticleSwarm` optimizer, for rotations that pass ±π in `RigidBodyMotion`, for NaN handling in `brent_solver` and for parsing of the smoothing settings.

## 0.3.0 and earlier
Changes up to and including version 0.3.0 were mainly made to support new functionality in the Stormbird Rust library.
