// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Helpers shared by the tests in the library

use crate::consts::PI;
use crate::spatial_vector::SpatialVector;
use crate::spatial_vector::transformations::RotationType;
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
