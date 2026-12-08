// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Helpers shared by the tests in the library

use crate::consts::PI;
use crate::spatial_vector::SpatialVector;
use crate::rotation::RotationType;
use crate::type_aliases::Float;

/// Returns the tolerance to use in a test, depending on whether the library is compiled with
/// double or single precision
pub fn tolerance(double_precision: Float, single_precision: Float) -> Float {
    if cfg!(feature = "single_precision") {
        single_precision
    } else {
        double_precision
    }
}

/// All rotation types, for tests that should hold for any of them
pub const ROTATION_TYPES: [RotationType; 6] = [
    RotationType::XYZ, RotationType::XZY, RotationType::YXZ,
    RotationType::YZX, RotationType::ZXY, RotationType::ZYX,
];

/// Rotation vectors that cover many axes (with both signs) and angles from zero to close to π
pub fn test_rotation_vectors() -> Vec<SpatialVector> {
    let axes = [
        SpatialVector::new(1.0, 0.0, 0.0),
        SpatialVector::new(0.0, -1.0, 0.0),
        SpatialVector::new(0.0, 0.0, 1.0),
        SpatialVector::new(1.0, 2.0, -0.5),
        SpatialVector::new(-0.3, 0.8, 1.1),
        SpatialVector::new(-2.0, -0.1, 0.4),
    ];

    let angles = [0.0, 1e-9, 0.1, 0.8, 1.6, 2.4, 3.0, PI - 1e-4];

    let mut rotation_vectors = Vec::new();

    for axis in axes {
        for angle in angles {
            rotation_vectors.push(axis.normalize() * angle);
        }
    }

    rotation_vectors
}

/// Rotates the vector around one of the coordinate axes (0 is x, 1 is y and 2 is z), with the
/// single-axis rotation matrix written out. Independent of the quaternion code, so that the
/// Euler-angle convention can be checked against it.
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
/// order of the rotation type, e.g., `R = Rz Ry Rx` for `XYZ`. Independent reference for
/// [`Quaternion::from_euler_angles`](crate::rotation::Quaternion::from_euler_angles).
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
/// reference for [`Quaternion::from_axis_angle`](crate::rotation::Quaternion::from_axis_angle).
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
