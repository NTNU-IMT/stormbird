// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Utilities shared between the tests in the library.

use stormath::type_aliases::Float;
use stormath::spatial_vector::SpatialVector;
use stormath::rotation::RotationType;

/// Returns the tolerance to use in a test, depending on whether the library is compiled with
/// double or single precision. Single precision needs larger tolerances due to round-off errors.
pub const fn tolerance(double_precision: Float, single_precision: Float) -> Float {
    if cfg!(feature = "single_precision") {
        single_precision
    } else {
        double_precision
    }
}

/// Rotates the vector around one of the coordinate axes (0 is x, 1 is y and 2 is z), with the
/// single-axis rotation matrix written out. Independent of the quaternion code in stormath, so that
/// the tests can check rotations against it.
pub fn rotate_around_coordinate_axis_reference(
    vector: SpatialVector,
    axis_index: usize,
    angle: Float
) -> SpatialVector {
    let (c, s) = (angle.cos(), angle.sin());
    let [x, y, z] = [vector[0], vector[1], vector[2]];

    match axis_index {
        // Rx = [[1, 0, 0], [0, c, −s], [0, s, c]]
        0 => SpatialVector::new(x, c * y - s * z, s * y + c * z),
        // Ry = [[c, 0, s], [0, 1, 0], [−s, 0, c]]
        1 => SpatialVector::new(c * x + s * z, y, -s * x + c * z),
        // Rz = [[c, −s, 0], [s, c, 0], [0, 0, 1]]
        2 => SpatialVector::new(c * x - s * y, s * x + c * y, z),
        _ => panic!("The axis index must be 0, 1 or 2, but is {}", axis_index),
    }
}

/// Rotates the vector with Euler angles, as the single-axis rotations around the fixed axes in the
/// order of the rotation type, e.g., `R = Rz Ry Rx` for `XYZ`. Independent reference for the
/// rotations from Euler angles in stormath.
pub fn rotate_with_euler_angles_reference(
    vector: SpatialVector,
    angles: SpatialVector,
    rotation_type: RotationType
) -> SpatialVector {
    let mut rotated = vector;

    for axis_index in rotation_type.axis_order() {
        rotated = rotate_around_coordinate_axis_reference(rotated, axis_index, angles[axis_index]);
    }

    rotated
}

/// Rotates the vector by the angle around the axis with Rodrigues' rotation formula. Independent
/// reference for the axis-angle rotations in stormath.
///
/// Source: <https://en.wikipedia.org/wiki/Rodrigues%27_rotation_formula>
pub fn rotate_around_axis_reference(
    vector: SpatialVector,
    angle: Float,
    axis: SpatialVector
) -> SpatialVector {
    let axis = axis.normalize();

    vector * angle.cos() +
        axis.cross(vector) * angle.sin() +
        axis * axis.dot(vector) * (1.0 - angle.cos())
}
