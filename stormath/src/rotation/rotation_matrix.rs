// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Fixed size 3×3 rotation matrix, for fast rotation of many vectors.

use crate::spatial_vector::SpatialVector;

#[derive(Debug, Clone, Copy, PartialEq)]
/// A 3×3 rotation matrix, stored in row-major order, i.e., `self.0[row][column]`.
///
/// The matrix is not meant to be stored as the state of a rotation; the
/// [`Quaternion`](super::Quaternion) is the canonical representation. The matrix is computed from
/// the quaternion with [`Quaternion::to_rotation_matrix`](super::Quaternion::to_rotation_matrix)
/// when the same rotation is applied to many vectors, as a matrix-vector product is cheaper than a
/// quaternion rotation.
pub struct RotationMatrix(pub [[crate::type_aliases::Float; 3]; 3]);

impl Default for RotationMatrix {
    /// The identity matrix
    fn default() -> Self {
        Self::identity()
    }
}

impl RotationMatrix {
    /// The identity matrix
    pub fn identity() -> Self {
        Self([
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ])
    }

    #[inline(always)]
    /// Rotates the vector, `R v`
    pub fn apply(&self, vector: SpatialVector) -> SpatialVector {
        let m = &self.0;

        SpatialVector::new(
            m[0][0] * vector[0] + m[0][1] * vector[1] + m[0][2] * vector[2],
            m[1][0] * vector[0] + m[1][1] * vector[1] + m[1][2] * vector[2],
            m[2][0] * vector[0] + m[2][1] * vector[1] + m[2][2] * vector[2],
        )
    }

    /// The transpose, which is the inverse rotation
    pub fn transpose(&self) -> Self {
        Self(std::array::from_fn(|row| std::array::from_fn(|column| self.0[column][row])))
    }

    /// The matrix product `self * rhs`, i.e., the rotation `rhs` followed by `self`
    pub fn multiply(&self, rhs: &Self) -> Self {
        Self(std::array::from_fn(|row| std::array::from_fn(|column| {
            (0..3).map(|k| self.0[row][k] * rhs.0[k][column]).sum()
        })))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::rotation::Quaternion;
    use crate::test_utils::{tolerance, test_rotation_vectors};

    #[test]
    /// The matrix from a quaternion should be orthonormal with determinant one, and the transpose
    /// should be the inverse rotation
    fn matrix_is_a_rotation() {
        for rotation_vector in test_rotation_vectors() {
            let matrix = Quaternion::from_rotation_vector(rotation_vector).to_rotation_matrix();

            let product = matrix.multiply(&matrix.transpose());

            for row in 0..3 {
                for column in 0..3 {
                    let expected = if row == column { 1.0 } else { 0.0 };

                    assert!((product.0[row][column] - expected).abs() < tolerance(1e-14, 1e-6));
                }
            }

            let columns: [SpatialVector; 3] = std::array::from_fn(|column| {
                SpatialVector::new(matrix.0[0][column], matrix.0[1][column], matrix.0[2][column])
            });

            let determinant = columns[0].dot(columns[1].cross(columns[2]));

            assert!((determinant - 1.0).abs() < tolerance(1e-14, 1e-6));
        }
    }
}
