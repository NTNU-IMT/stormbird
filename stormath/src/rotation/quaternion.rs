// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Unit quaternions, used as the canonical representation of rotations. See the
//! [module documentation](super) for the conventions.

use std::ops;

use serde::{Deserialize, Serialize};

use crate::error::Error;
use crate::spatial_vector::SpatialVector;
use crate::type_aliases::Float;

use super::rotation_matrix::RotationMatrix;

/// The largest allowed deviation of the norm from one, for quaternions given as components, e.g.,
/// from a JSON file. Quaternions within this limit are normalized, while quaternions outside it are
/// rejected, as they are most likely not meant as rotations.
pub const NORM_TOLERANCE: Float = 1e-3;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "QuaternionComponents", into = "QuaternionComponents")]
/// A unit quaternion that represents a rotation in three dimensions.
///
/// The quaternion is `w + x i + y j + z k`, where `w` is the scalar part and `(x, y, z)` is the
/// vector part. For a rotation by the angle θ around the unit axis n, `w = cos(θ/2)` and
/// `(x, y, z) = sin(θ/2) n`.
///
/// The quaternions `q` and `−q` represent the same rotation. The stored sign is not changed, so the
/// derived `PartialEq` compares the components exactly, and is therefore *not* a comparison of
/// rotations. Use [`same_rotation`](Self::same_rotation) to compare rotations.
///
/// The constructors always give a unit quaternion. Composing many rotations can make the norm drift
/// slowly away from one because of round-off, which can be corrected with
/// [`normalized`](Self::normalized).
pub struct Quaternion {
    w: Float,
    x: Float,
    y: Float,
    z: Float,
}

impl Default for Quaternion {
    /// The identity rotation
    fn default() -> Self {
        Self::identity()
    }
}

impl Quaternion {
    /// The rotation that does nothing
    pub fn identity() -> Self {
        Self { w: 1.0, x: 0.0, y: 0.0, z: 0.0 }
    }

    /// Creates a quaternion from its components, `w + x i + y j + z k`.
    ///
    /// The components are normalized, so that the result is a unit quaternion. An error is returned
    /// if a component is not finite, or if the norm differs from one by more than
    /// [`NORM_TOLERANCE`], as the input is then most likely not a rotation.
    pub fn from_components(w: Float, x: Float, y: Float, z: Float) -> Result<Self, Error> {
        let quaternion = Self { w, x, y, z };

        let norm = quaternion.norm();

        if !norm.is_finite() {
            return Err(Error::InvalidInput(format!(
                "The quaternion components must be finite, but are [w, x, y, z] = [{}, {}, {}, {}]",
                w, x, y, z
            )));
        }

        if (norm - 1.0).abs() > NORM_TOLERANCE {
            return Err(Error::InvalidInput(format!(
                "A rotation quaternion must have a norm of one, but [w, x, y, z] = [{}, {}, {}, {}] \
                has the norm {}",
                w, x, y, z, norm
            )));
        }

        Ok(quaternion.normalized())
    }

    /// Returns the components as `[w, x, y, z]`, i.e., with the scalar part first
    pub fn components(&self) -> [Float; 4] {
        [self.w, self.x, self.y, self.z]
    }

    /// The scalar part of the quaternion
    pub fn w(&self) -> Float {
        self.w
    }

    /// The vector part of the quaternion, `(x, y, z)`
    pub fn vector_part(&self) -> SpatialVector {
        SpatialVector::new(self.x, self.y, self.z)
    }

    /// The norm of the quaternion, which is one for a rotation, up to round-off
    pub fn norm(&self) -> Float {
        (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    /// Returns the quaternion divided by its norm. Used to remove the drift in the norm after many
    /// compositions.
    pub fn normalized(&self) -> Self {
        let norm = self.norm();

        Self {
            w: self.w / norm,
            x: self.x / norm,
            y: self.y / norm,
            z: self.z / norm,
        }
    }

    /// The inverse rotation. For a unit quaternion, this is the conjugate, `w − x i − y j − z k`.
    pub fn inverse(&self) -> Self {
        Self { w: self.w, x: -self.x, y: -self.y, z: -self.z }
    }

    /// Creates the rotation by the angle (in radians, following the right-hand rule) around the
    /// axis. The axis does not need to be normalized. An axis of zero length gives the identity.
    pub fn from_axis_angle(axis: SpatialVector, angle: Float) -> Self {
        Self::from_rotation_vector(axis.normalize() * angle)
    }

    /// Creates the rotation from a rotation vector, i.e., the rotation axis times the rotation angle
    /// in radians. This is the exponential map.
    pub fn from_rotation_vector(rotation_vector: SpatialVector) -> Self {
        let angle = rotation_vector.length();

        if angle == 0.0 {
            return Self::identity();
        }

        let half_angle = 0.5 * angle;

        // sin(θ/2) / θ is computed directly, as both the sine and the division keep their relative
        // accuracy also for very small angles
        let vector_part = rotation_vector * (half_angle.sin() / angle);

        Self {
            w: half_angle.cos(),
            x: vector_part[0],
            y: vector_part[1],
            z: vector_part[2],
        }
    }

    /// Returns the rotation vector, i.e., the rotation axis times the rotation angle in radians.
    /// This is the logarithmic map, the inverse of
    /// [`from_rotation_vector`](Self::from_rotation_vector).
    ///
    /// The angle is in the range [0, π]. As `q` and `−q` are the same rotation, the quaternion is
    /// first given a non-negative scalar part, so that both give the same rotation vector. The
    /// angle is computed as `2 atan2(|v|, w)`, where v is the vector part, which is accurate for all
    /// angles, also close to zero and close to π. For a rotation of exactly π, the sign of the
    /// axis follows the sign of the stored vector part, as both signs are the same rotation.
    pub fn to_rotation_vector(&self) -> SpatialVector {
        let (w, vector_part) = if self.w < 0.0 {
            (-self.w, -self.vector_part())
        } else {
            (self.w, self.vector_part())
        };

        let sin_half_angle = vector_part.length();

        if sin_half_angle == 0.0 {
            return SpatialVector::default();
        }

        let angle = 2.0 * sin_half_angle.atan2(w);

        vector_part * (angle / sin_half_angle)
    }

    /// The rotation angle in radians, in the range [0, π]
    pub fn angle(&self) -> Float {
        self.to_rotation_vector().length()
    }

    /// Rotates the vector, `v' = q v q*`
    pub fn rotate_vector(&self, vector: SpatialVector) -> SpatialVector {
        // Standard form of q v q* for a unit quaternion, which avoids the full quaternion products:
        // t = 2 u × v, v' = v + w t + u × t, where u is the vector part.
        let u = self.vector_part();
        let t = 2.0 * u.cross(vector);

        vector + self.w * t + u.cross(t)
    }

    /// Returns the rotation matrix of the rotation, for fast rotation of many vectors
    pub fn to_rotation_matrix(&self) -> RotationMatrix {
        let Self { w, x, y, z } = *self;

        RotationMatrix([
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z),       2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y),       2.0 * (y * z + w * x),       1.0 - 2.0 * (x * x + y * y)],
        ])
    }

    /// Returns true if the two quaternions represent the same rotation, within the tolerance on the
    /// angle (in radians) of the rotation between them. `q` and `−q` are the same rotation.
    pub fn same_rotation(&self, other: &Self, angle_tolerance: Float) -> bool {
        (self.inverse() * *other).angle() <= angle_tolerance
    }

    /// Returns the angular velocity of a body that rotates from the previous to the current
    /// rotation during the time step, with *components in the body axes* (e.g., (p, q, r) for a
    /// ship).
    ///
    /// The rotations map vectors from the body axes to the reference axes, `x_ref = R x_body`. The
    /// relative rotation during the time step, in body axes, is `ΔR = R_prevᵀ R_curr`, and the
    /// angular velocity is its rotation vector divided by the time step:
    ///
    /// ```text
    /// ω_body = log(R_prevᵀ R_curr) / time_step
    /// ```
    ///
    /// This is exact for a constant angular velocity during the time step, as long as the body
    /// rotates less than π during the step. The angular velocity in the reference axes is
    /// `R ω_body`, where R can be the previous or the current rotation, as they give the same
    /// result for a constant angular velocity.
    pub fn body_angular_velocity(previous: &Self, current: &Self, time_step: Float) -> SpatialVector {
        (previous.inverse() * *current).to_rotation_vector() / time_step
    }

    /// Returns the average of the rotations, with the method of Markley, Cheng, Crassidis and
    /// Oshman (2007), "Averaging Quaternions", Journal of Guidance, Control, and Dynamics, 30(4).
    ///
    /// The average is the unit eigenvector, with the largest eigenvalue, of the 4×4 matrix
    /// `M = Σ q_i q_iᵀ`, where `q_i` are the components of the quaternions. This is the rotation
    /// that minimizes the sum of the squared Frobenius norms of the differences between its
    /// rotation matrix and the rotation matrices of the given rotations. It does not depend on the
    /// sign of each quaternion, as `q` and `−q` give the same `q qᵀ`, nor on the order of the
    /// rotations, and it gives the expected average for rotations around a common axis that are
    /// spread symmetrically around an angle, also across ±π, unlike an average of Euler angles.
    ///
    /// The returned quaternion has a non-negative scalar part. If the largest eigenvalue is not
    /// unique, e.g., for two rotations that differ by a half turn, the average is not well defined,
    /// and one of the rotations that minimize the sum is returned.
    ///
    /// # Panics
    /// If there are no rotations.
    pub fn average(rotations: &[Self]) -> Self {
        assert!(!rotations.is_empty(), "The average of zero rotations is not defined");

        let mut matrix = [[0.0; 4]; 4];

        for rotation in rotations {
            let components = rotation.components();

            for (i, row) in matrix.iter_mut().enumerate() {
                for (j, value) in row.iter_mut().enumerate() {
                    *value += components[i] * components[j];
                }
            }
        }

        let [w, x, y, z] = largest_eigenvector_symmetric_4x4(matrix);

        let average = Self { w, x, y, z }.normalized();

        if average.w < 0.0 {
            Self { w: -average.w, x: -average.x, y: -average.y, z: -average.z }
        } else {
            average
        }
    }
}

/// Returns the unit eigenvector with the largest eigenvalue of a symmetric 4×4 matrix, with the
/// cyclic Jacobi eigenvalue method, which is accurate also when eigenvalues are close.
fn largest_eigenvector_symmetric_4x4(mut matrix: [[Float; 4]; 4]) -> [Float; 4] {
    const MAX_SWEEPS: usize = 50;

    let mut eigenvectors = [[0.0; 4]; 4];

    for (i, row) in eigenvectors.iter_mut().enumerate() {
        row[i] = 1.0;
    }

    let total_size: Float = matrix.iter().flatten().map(|value| value * value).sum();

    for _ in 0..MAX_SWEEPS {
        let off_diagonal_size: Float = (0..4)
            .flat_map(|p| ((p + 1)..4).map(move |q| (p, q)))
            .map(|(p, q)| matrix[p][q] * matrix[p][q])
            .sum();

        if off_diagonal_size <= Float::EPSILON * Float::EPSILON * total_size {
            break;
        }

        for p in 0..4 {
            for q in (p + 1)..4 {
                if matrix[p][q] == 0.0 {
                    continue;
                }

                // The rotation in the (p, q) plane that sets the element (p, q) to zero, with
                // the smaller of the two possible angles
                let theta = (matrix[q][q] - matrix[p][p]) / (2.0 * matrix[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;

                for row in matrix.iter_mut() {
                    let (kp, kq) = (row[p], row[q]);

                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }

                let (row_p, row_q) = (matrix[p], matrix[q]);

                matrix[p] = std::array::from_fn(|k| c * row_p[k] - s * row_q[k]);
                matrix[q] = std::array::from_fn(|k| s * row_p[k] + c * row_q[k]);

                for row in eigenvectors.iter_mut() {
                    let (kp, kq) = (row[p], row[q]);

                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }
            }
        }
    }

    // The eigenvalues are on the diagonal, and the eigenvectors are the columns
    let largest = (0..4)
        .fold(0, |largest, i| if matrix[i][i] > matrix[largest][largest] { i } else { largest });

    std::array::from_fn(|i| eigenvectors[i][largest])
}

impl ops::Mul for Quaternion {
    type Output = Self;

    /// The Hamilton product. `q2 * q1` is the rotation `q1` followed by `q2`.
    fn mul(self, rhs: Self) -> Self {
        Self {
            w: self.w * rhs.w - self.x * rhs.x - self.y * rhs.y - self.z * rhs.z,
            x: self.w * rhs.x + self.x * rhs.w + self.y * rhs.z - self.z * rhs.y,
            y: self.w * rhs.y - self.x * rhs.z + self.y * rhs.w + self.z * rhs.x,
            z: self.w * rhs.z + self.x * rhs.y - self.y * rhs.x + self.z * rhs.w,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The serialized form of a quaternion
struct QuaternionComponents {
    w: Float,
    x: Float,
    y: Float,
    z: Float,
}

impl TryFrom<QuaternionComponents> for Quaternion {
    type Error = Error;

    fn try_from(components: QuaternionComponents) -> Result<Self, Self::Error> {
        Self::from_components(components.w, components.x, components.y, components.z)
    }
}

impl From<Quaternion> for QuaternionComponents {
    fn from(quaternion: Quaternion) -> Self {
        Self {
            w: quaternion.w,
            x: quaternion.x,
            y: quaternion.y,
            z: quaternion.z,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::consts::PI;
    use crate::test_utils::{
        tolerance,
        test_rotation_vectors,
        ROTATION_TYPES,
        rotate_around_axis_reference,
        rotate_with_euler_angles_reference,
    };
    use crate::rotation::RotationType;

    #[test]
    /// The average of one rotation is the rotation itself, for all test rotations, also with the
    /// opposite sign of the quaternion
    fn average_of_one_rotation() {
        for rotation_vector in test_rotation_vectors() {
            let rotation = Quaternion::from_rotation_vector(rotation_vector);
            let negated = rotation * Quaternion { w: -1.0, x: 0.0, y: 0.0, z: 0.0 };

            for input in [rotation, negated] {
                let average = Quaternion::average(&[input]);

                assert!(average.w >= 0.0);
                assert!(
                    average.same_rotation(&rotation, tolerance(1e-12, 1e-5)),
                    "rotation vector: {:?}, average: {:?}", rotation_vector, average
                );
            }
        }
    }

    #[test]
    /// Rotations around a common axis, spread symmetrically around an angle, have that angle as
    /// their average, also across ±π, and independently of the sign of each quaternion
    fn average_around_a_common_axis() {
        let axis = SpatialVector::new(0.3, -0.5, 0.8).normalize();

        for center in [0.0, 0.4, -2.0, PI, 0.999 * PI] {
            for spread in [1e-6, 0.01, 0.3, 1.0] {
                let rotations = [
                    Quaternion::from_axis_angle(axis, center - spread),
                    Quaternion::from_axis_angle(axis, center),
                    // The opposite sign of the same rotation
                    Quaternion::from_axis_angle(axis, center + spread + 2.0 * PI),
                ];

                let expected = Quaternion::from_axis_angle(axis, center);

                let average = Quaternion::average(&rotations);

                assert!(
                    average.same_rotation(&expected, tolerance(1e-12, 1e-5)),
                    "center: {}, spread: {}, angle error: {}",
                    center, spread, (average.inverse() * expected).angle()
                );
            }
        }
    }

    #[test]
    /// Headings of 179 and −179 degrees have the average 180 degrees, not zero, as an average of
    /// the angles would give
    fn average_heading_across_pi() {
        let heading = |degrees: Float| Quaternion::from_euler_angles(
            SpatialVector::new(0.0, 0.0, degrees.to_radians()), RotationType::XYZ
        );

        let average = Quaternion::average(&[heading(179.0), heading(-179.0)]);

        assert!(average.same_rotation(&heading(180.0), tolerance(1e-12, 1e-5)), "average: {:?}", average);
    }

    #[test]
    /// The average does not depend on the order of the rotations, and minimizes the sum of the
    /// squared Frobenius distances to the rotation matrices: small rotations of the average in any
    /// direction increase the sum
    fn average_minimizes_the_chordal_distance() {
        let rotations: Vec<Quaternion> = test_rotation_vectors().iter()
            .take(5)
            .map(|rotation_vector| Quaternion::from_rotation_vector(0.3 * *rotation_vector))
            .collect();

        let cost = |candidate: &Quaternion| -> Float {
            let matrix = candidate.to_rotation_matrix();

            rotations.iter().map(|rotation| {
                let other = rotation.to_rotation_matrix();

                (0..3).flat_map(|i| (0..3).map(move |j| (i, j)))
                    .map(|(i, j)| (matrix.0[i][j] - other.0[i][j]).powi(2))
                    .sum::<Float>()
            }).sum()
        };

        let average = Quaternion::average(&rotations);

        let mut reversed = rotations.clone();
        reversed.reverse();

        assert!(Quaternion::average(&reversed).same_rotation(&average, tolerance(1e-12, 1e-5)));

        let minimum = cost(&average);

        for direction in [
            SpatialVector::new(1.0, 0.0, 0.0),
            SpatialVector::new(0.0, 1.0, 0.0),
            SpatialVector::new(0.0, 0.0, 1.0),
            SpatialVector::new(1.0, -1.0, 1.0).normalize(),
        ] {
            for sign in [-1.0, 1.0] {
                let perturbed = Quaternion::from_rotation_vector(sign * 1e-4 * direction) * average;

                assert!(
                    cost(&perturbed) > minimum,
                    "cost: {}, perturbed: {}", minimum, cost(&perturbed)
                );
            }
        }
    }

    #[test]
    #[should_panic]
    fn average_of_no_rotations_panics() {
        Quaternion::average(&[]);
    }

    #[test]
    /// Rotating a vector with the quaternion should give the same result as Rodrigues' rotation
    /// formula, and as the rotation matrix
    fn rotation_agrees_with_rodrigues_and_the_matrix() {
        let vector = SpatialVector::new(1.3, -0.4, 2.2);

        for rotation_vector in test_rotation_vectors() {
            let quaternion = Quaternion::from_rotation_vector(rotation_vector);

            let expected = rotate_around_axis_reference(vector, rotation_vector.length(), rotation_vector);

            let from_quaternion = quaternion.rotate_vector(vector);
            let from_matrix = quaternion.to_rotation_matrix().apply(vector);

            assert!((from_quaternion - expected).length() < tolerance(1e-12, 1e-5));
            assert!((from_matrix - expected).length() < tolerance(1e-12, 1e-5));
        }
    }

    #[test]
    /// A rotation of 90 degrees around the z-axis takes the x-axis to the y-axis
    fn known_rotation() {
        let quaternion = Quaternion::from_axis_angle(SpatialVector::unit_z(), 0.5 * PI);

        let rotated = quaternion.rotate_vector(SpatialVector::unit_x());

        assert!((rotated - SpatialVector::unit_y()).length() < tolerance(1e-15, 1e-7));

        let expected = 0.5 * Float::sqrt(2.0);
        let components = quaternion.components();

        assert!((components[0] - expected).abs() < tolerance(1e-15, 1e-7));
        assert!((components[3] - expected).abs() < tolerance(1e-15, 1e-7));
    }

    #[test]
    /// The composition `q2 * q1` should be the rotation q1 followed by q2
    fn composition_order() {
        let q1 = Quaternion::from_rotation_vector(SpatialVector::new(0.3, -1.2, 0.5));
        let q2 = Quaternion::from_rotation_vector(SpatialVector::new(-2.0, 0.1, 1.4));

        let vector = SpatialVector::new(0.2, 1.5, -0.7);

        let composed = (q2 * q1).rotate_vector(vector);
        let sequential = q2.rotate_vector(q1.rotate_vector(vector));

        assert!((composed - sequential).length() < tolerance(1e-14, 1e-6));

        // Matrices compose in the same order
        let matrix_composed = q2.to_rotation_matrix().multiply(&q1.to_rotation_matrix());

        assert!((matrix_composed.apply(vector) - sequential).length() < tolerance(1e-14, 1e-6));
    }

    #[test]
    fn inverse_undoes_the_rotation() {
        let vector = SpatialVector::new(0.2, 1.5, -0.7);

        for rotation_vector in test_rotation_vectors() {
            let quaternion = Quaternion::from_rotation_vector(rotation_vector);

            let back = quaternion.inverse().rotate_vector(quaternion.rotate_vector(vector));

            assert!((back - vector).length() < tolerance(1e-14, 1e-6));
            assert!((quaternion * quaternion.inverse()).same_rotation(&Quaternion::identity(), tolerance(1e-14, 1e-6)));
        }
    }

    #[test]
    /// The log map should invert the exponential map for all angles up to π, including very small
    /// angles and angles close to π, with the sign of the axis kept
    fn rotation_vector_round_trip() {
        let axes = [
            SpatialVector::new(1.0, 2.0, -0.5).normalize(),
            SpatialVector::new(-1.0, 2.0, -0.5).normalize(),
            SpatialVector::new(0.0, 0.0, -1.0),
        ];

        let angles = [
            0.0, 1e-12, 1e-6, 0.3, 1.0, 2.5, PI - 1e-3, PI - 1e-5, PI - tolerance(1e-7, 1e-3),
        ];

        for axis in axes {
            for angle in angles {
                let rotation_vector = axis * angle;

                let round_trip = Quaternion::from_rotation_vector(rotation_vector).to_rotation_vector();

                // Relative to the angle for small angles, absolute for larger angles
                let allowed = tolerance(1e-14, 1e-6) * angle.max(1.0);

                assert!(
                    (round_trip - rotation_vector).length() <= allowed,
                    "axis {:?}, angle {}: {:?}", axis, angle, round_trip
                );
            }
        }
    }

    #[test]
    /// q and −q are the same rotation, and must give the same rotation vector
    fn negated_quaternion_gives_the_same_rotation_vector() {
        for rotation_vector in test_rotation_vectors() {
            let quaternion = Quaternion::from_rotation_vector(rotation_vector);

            let [w, x, y, z] = quaternion.components();
            let negated = Quaternion::from_components(-w, -x, -y, -z).unwrap();

            assert!(
                (negated.to_rotation_vector() - quaternion.to_rotation_vector()).length() <
                    tolerance(1e-14, 1e-6)
            );

            assert!(negated.same_rotation(&quaternion, tolerance(1e-14, 1e-6)));
            assert_ne!(negated, quaternion);
        }
    }

    #[test]
    /// The angular velocity should be exact for a constant angular velocity, for any previous
    /// rotation, also for large rotations during the time step, and close to a half turn with
    /// signed axes (the sign bug in the old function close to π)
    fn body_angular_velocity_is_exact_for_constant_angular_velocity() {
        let time_step = 0.5;

        let previous = Quaternion::from_rotation_vector(SpatialVector::new(0.2, -0.4, 2.0));

        let axes = [
            SpatialVector::new(0.3, -0.8, 1.1).normalize(),
            SpatialVector::new(-0.3, 0.8, -1.1).normalize(),
            SpatialVector::new(1.0, 0.0, 0.0),
            SpatialVector::new(-1.0, 0.0, 0.0),
        ];

        let angles = [1e-8, 0.01, 1.0, 3.0, PI - 1e-4, PI - tolerance(1e-7, 1e-3)];

        for axis in axes {
            for angle in angles {
                let body_angular_velocity = axis * (angle / time_step);

                // Constant body angular velocity: R_curr = R_prev exp(ω_body h)
                let current = previous * Quaternion::from_rotation_vector(body_angular_velocity * time_step);

                let calculated = Quaternion::body_angular_velocity(&previous, &current, time_step);

                let allowed = tolerance(1e-12, 1e-5) * (angle / time_step).max(1.0);

                assert!(
                    (calculated - body_angular_velocity).length() <= allowed,
                    "axis {:?}, angle {}: calculated {:?}, expected {:?}",
                    axis, angle, calculated, body_angular_velocity
                );
            }
        }
    }

    #[test]
    /// A negative axis with a negative angle is the same rotation as the positive axis with a
    /// positive angle
    fn negative_axis_and_angle() {
        let vector = SpatialVector::new(-1.0, 0.0, 0.0);
        let angle = 0.5 * PI;

        let negative = Quaternion::from_axis_angle(SpatialVector::new(0.0, 0.0, -1.0), -angle);
        let positive = Quaternion::from_axis_angle(SpatialVector::unit_z(), angle);

        assert!(negative.same_rotation(&positive, tolerance(1e-14, 1e-6)));
        assert!(
            (negative.rotate_vector(vector) - SpatialVector::new(0.0, -1.0, 0.0)).length() <
                tolerance(1e-14, 1e-6)
        );
    }

    #[test]
    /// The angular velocity from Euler angles that vary in time, with a large heading, should give
    /// the velocity of a point that agrees with a central finite difference of its position, for
    /// all rotation types. The positions are computed with the single-axis rotation matrices, so
    /// that the reference is independent of the quaternion code.
    fn angular_velocity_from_euler_angles_agrees_with_finite_difference() {
        // A larger step is used in single precision, where round-off errors would otherwise
        // dominate the reference
        let time_step = tolerance(1e-4, 1e-2);
        let point_in_body = SpatialVector::new(3.0, -2.0, 30.0);

        let angles = |t: Float| SpatialVector::new(
            Float::to_radians(10.0) * (1.3 * t).sin(),
            Float::to_radians(5.0) * (0.7 * t).cos(),
            Float::to_radians(135.0) + Float::to_radians(8.0) * (0.4 * t).sin(),
        );

        for rotation_type in ROTATION_TYPES {
            for t in [0.0, 0.8, 2.1, 3.7] {
                let previous = Quaternion::from_euler_angles(angles(t - time_step), rotation_type);
                let current = Quaternion::from_euler_angles(angles(t + time_step), rotation_type);

                let body_angular_velocity = Quaternion::body_angular_velocity(
                    &previous, &current, 2.0 * time_step
                );

                let position = |t: Float| rotate_with_euler_angles_reference(
                    point_in_body, angles(t), rotation_type
                );

                let finite_difference = (position(t + time_step) - position(t - time_step)) /
                    (2.0 * time_step);

                let rotation_at_t = Quaternion::from_euler_angles(angles(t), rotation_type);

                let velocity = rotation_at_t.rotate_vector(body_angular_velocity).cross(position(t));

                assert!(
                    (velocity - finite_difference).length() <
                        tolerance(1e-6, 1e-3) * (1.0 + finite_difference.length()),
                    "{:?} at t = {}: velocity {:?}, finite difference {:?}",
                    rotation_type, t, velocity, finite_difference
                );
            }
        }
    }

    #[test]
    /// The angular velocity should be correct when the heading passes ±π, in both directions
    fn angular_velocity_across_a_half_turn_of_the_heading() {
        let time_step = 0.1;
        let angle_change = 0.2;

        let start_angles = [PI - 0.5 * angle_change, -PI + 0.5 * angle_change];
        let end_angles = [-PI + 0.5 * angle_change, PI - 0.5 * angle_change];
        let expected_rates = [angle_change / time_step, -angle_change / time_step];

        for i in 0..2 {
            let previous = Quaternion::from_euler_angles(
                SpatialVector::new(0.0, 0.0, start_angles[i]), RotationType::XYZ
            );
            let current = Quaternion::from_euler_angles(
                SpatialVector::new(0.0, 0.0, end_angles[i]), RotationType::XYZ
            );

            let calculated = Quaternion::body_angular_velocity(&previous, &current, time_step);

            assert!(
                (calculated - SpatialVector::new(0.0, 0.0, expected_rates[i])).length() <
                    tolerance(1e-12, 1e-4),
                "calculated: {:?}, expected rate: {}", calculated, expected_rates[i]
            );
        }
    }

    #[test]
    fn from_components_validates_and_normalizes() {
        let almost_unit = Quaternion::from_components(1.0 + 1e-4, 0.0, 0.0, 0.0).unwrap();

        assert!((almost_unit.norm() - 1.0).abs() < tolerance(1e-15, 1e-7));

        assert!(Quaternion::from_components(2.0, 0.0, 0.0, 0.0).is_err());
        assert!(Quaternion::from_components(0.0, 0.0, 0.0, 0.0).is_err());
        assert!(Quaternion::from_components(Float::NAN, 0.0, 0.0, 0.0).is_err());
        assert!(Quaternion::from_components(Float::INFINITY, 0.0, 0.0, 0.0).is_err());
    }

    #[test]
    fn serde_round_trip_and_validation() {
        let quaternion = Quaternion::from_rotation_vector(SpatialVector::new(0.3, -1.2, 0.5));

        let json = serde_json::to_string(&quaternion).unwrap();

        assert!(json.starts_with("{\"w\":"));

        let read_back: Quaternion = serde_json::from_str(&json).unwrap();

        assert!(read_back.same_rotation(&quaternion, tolerance(1e-15, 1e-7)));

        let identity: Quaternion = serde_json::from_str(r#"{"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}"#).unwrap();

        assert_eq!(identity, Quaternion::identity());

        // Not a unit quaternion
        assert!(serde_json::from_str::<Quaternion>(r#"{"w": 2.0, "x": 0.0, "y": 0.0, "z": 0.0}"#).is_err());
        // Unknown field
        assert!(serde_json::from_str::<Quaternion>(r#"{"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0, "v": 0.0}"#).is_err());
        // Missing field
        assert!(serde_json::from_str::<Quaternion>(r#"{"w": 1.0, "x": 0.0, "y": 0.0}"#).is_err());
    }
}
