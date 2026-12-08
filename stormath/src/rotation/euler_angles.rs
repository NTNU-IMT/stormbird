// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Conversion between quaternions and Euler angles, for all [`RotationType`] variants.

use crate::consts::{PI, TAU};
use crate::spatial_vector::SpatialVector;
use crate::type_aliases::Float;

use super::{Quaternion, RotationType};

/// Limit used to detect gimbal lock in [`Quaternion::to_euler_angles`]. When the quantity that is
/// proportional to the cosine of the middle angle is below this value, the third angle is set to
/// zero. The error in the rotation from this is of the same order as the limit.
const GIMBAL_LOCK_LIMIT: Float = 10.0 * Float::EPSILON;

impl Quaternion {
    /// Creates the rotation from Euler angles.
    ///
    /// The `angles` are the angles around the x, y and z axes, in radians, and the rotation type
    /// gives the order in which they are applied, as rotations around the *fixed* axes. For
    /// instance, `XYZ` gives `R = Rz Ry Rx`.
    pub fn from_euler_angles(angles: SpatialVector, rotation_type: RotationType) -> Self {
        let mut quaternion = Self::identity();

        for axis_index in rotation_type.axis_order() {
            let mut axis = SpatialVector::default();
            axis[axis_index] = 1.0;

            quaternion = Self::from_axis_angle(axis, angles[axis_index]) * quaternion;
        }

        quaternion
    }

    /// Returns the Euler angles of the rotation, as the angles around the x, y and z axes, in
    /// radians, for the given rotation type. The inverse of
    /// [`from_euler_angles`](Self::from_euler_angles).
    ///
    /// The Euler angles of a rotation are not unique, so the angles are returned in a standard
    /// range:
    /// - the second (middle) angle in the rotation order is in [−π/2, π/2],
    /// - the first and third angles in the rotation order are in (−π, π].
    ///
    /// Angles given to [`from_euler_angles`](Self::from_euler_angles) outside these ranges therefore
    /// come back as another, equivalent set of angles, e.g., an angle of 270 degrees around z for
    /// `XYZ` comes back as −90 degrees.
    ///
    /// When the middle angle is ±π/2 (gimbal lock), only the sum or the difference of the first and
    /// third angles is defined. The third angle is then set to zero, as in, e.g., scipy.
    ///
    /// # Method
    /// The direct method from Bernardes and Viollet (2022), "Quaternion to Euler angles conversion:
    /// A direct, general and computationally efficient method", PLoS ONE 17(11), which is also used
    /// by scipy. It computes the half sum and half difference of the first and third angles from
    /// combinations of the quaternion components. Close to gimbal lock, one of them is ill
    /// conditioned, but the error cancels in the rotation, as the angles only enter through the
    /// other combination there. The method is therefore accurate in terms of the rotation for all
    /// angles, which the standard extraction from the rotation matrix is not close to gimbal lock.
    ///
    /// For the extrinsic order (i, j, k), with `R = R_k(γ) R_j(β) R_i(α)` and `ε = ±1` the sign of
    /// the permutation (i, j, k), the half angles satisfy
    ///
    /// ```text
    /// w − q_j     = √2 cos((β + π/2)/2) cos((α + εγ)/2)
    /// q_i + ε q_k = √2 cos((β + π/2)/2) sin((α + εγ)/2)
    /// w + q_j     = √2 sin((β + π/2)/2) cos((εγ − α)/2)
    /// ε q_k − q_i = √2 sin((β + π/2)/2) sin((εγ − α)/2)
    /// ```
    ///
    /// The case `ε = −1` follows from `ε = 1` by flipping the sign of axis k, which makes
    /// (i, j, k) a right-handed set of axes and changes the sign of `q_k` and γ.
    pub fn to_euler_angles(&self, rotation_type: RotationType) -> SpatialVector {
        let [i, j, k] = rotation_type.axis_order();

        // Sign of the permutation: +1 for (x, y, z), (y, z, x) and (z, x, y), and −1 otherwise
        let epsilon: Float = if j == (i + 1) % 3 { 1.0 } else { -1.0 };

        let [w, x, y, z] = self.components();
        let q = [x, y, z];

        let a = w - q[j];
        let b = q[i] + epsilon * q[k];
        let c = w + q[j];
        let d = epsilon * q[k] - q[i];

        let cos_part = a.hypot(b);
        let sin_part = c.hypot(d);

        let middle_angle = 2.0 * sin_part.atan2(cos_part) - 0.5 * PI;

        let half_sum = b.atan2(a);
        let half_difference = d.atan2(c);

        let (first_angle, third_angle) = if sin_part <= GIMBAL_LOCK_LIMIT {
            // Middle angle −π/2: only the half sum is defined
            (2.0 * half_sum, 0.0)
        } else if cos_part <= GIMBAL_LOCK_LIMIT {
            // Middle angle π/2: only the half difference is defined
            (-2.0 * half_difference, 0.0)
        } else {
            (half_sum - half_difference, epsilon * (half_sum + half_difference))
        };

        let mut angles = SpatialVector::default();

        angles[i] = wrap_angle(first_angle);
        angles[j] = middle_angle;
        angles[k] = wrap_angle(third_angle);

        angles
    }
}

/// Wraps the angle to the range (−π, π]
fn wrap_angle(angle: Float) -> Float {
    let wrapped = PI - (PI - angle).rem_euclid(TAU);

    // `rem_euclid` can round up to exactly TAU for tiny negative input, i.e., for angles slightly
    // above π, which gives −π
    if wrapped <= -PI { PI } else { wrapped }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::test_utils::{
        tolerance,
        ROTATION_TYPES,
        test_rotation_vectors,
        rotate_with_euler_angles_reference,
        rotate_around_axis_reference,
    };

    /// Angles used to build grids of Euler angles, including angles outside the standard ranges
    const GRID_ANGLES: [Float; 9] = [-3.1, -2.0, -1.4, -0.3, 0.0, 0.2, 1.1, 2.9, 4.0];

    #[test]
    /// The quaternion from Euler angles should rotate vectors exactly as the single-axis rotation
    /// matrices, applied around the fixed axes in the order of the rotation type
    fn from_euler_angles_agrees_with_explicit_matrices() {
        let vector = SpatialVector::new(1.3, 1.2, 1.5);

        for rotation_type in ROTATION_TYPES {
            for ax in GRID_ANGLES {
                for ay in GRID_ANGLES {
                    for az in GRID_ANGLES {
                        let angles = SpatialVector::new(ax, ay, az);

                        let expected = rotate_with_euler_angles_reference(vector, angles, rotation_type);

                        let quaternion = Quaternion::from_euler_angles(angles, rotation_type);

                        assert!(
                            (quaternion.rotate_vector(vector) - expected).length() < tolerance(1e-13, 1e-5),
                            "{:?}, {:?}", rotation_type, angles
                        );
                    }
                }
            }
        }
    }

    #[test]
    /// Compared against values from Blender
    fn xyz_compared_against_blender() {
        let angles = SpatialVector::new(
            Float::to_radians(30.0),
            Float::to_radians(21.2),
            Float::to_radians(-16.1),
        );

        let rotated = Quaternion::from_euler_angles(angles, RotationType::XYZ)
            .rotate_vector(SpatialVector::new(1.0, 1.0, 1.0));

        let expected = SpatialVector::new(1.47188, -0.043868, 0.91195);

        assert!((rotated - expected).length() < 1e-5);
    }

    #[test]
    /// All rotation types should follow the axis order, compared against rotations around each
    /// fixed axis with Rodrigues' formula. The rotation types should give different rotations for a
    /// general set of angles.
    fn all_rotation_types_follow_the_axis_order() {
        let angles = SpatialVector::new(
            Float::to_radians(30.0),
            Float::to_radians(21.2),
            Float::to_radians(-16.1),
        );

        let axes = [SpatialVector::unit_x(), SpatialVector::unit_y(), SpatialVector::unit_z()];

        let vector = SpatialVector::new(1.3, 1.2, 1.5);

        let mut results: Vec<SpatialVector> = Vec::new();

        for rotation_type in ROTATION_TYPES {
            let mut expected = vector;

            for axis_index in rotation_type.axis_order() {
                expected = rotate_around_axis_reference(expected, angles[axis_index], axes[axis_index]);
            }

            let calculated = Quaternion::from_euler_angles(angles, rotation_type).rotate_vector(vector);

            assert!(
                (calculated - expected).length() < tolerance(1e-13, 1e-5),
                "{:?}: calculated {:?}, expected {:?}", rotation_type, calculated, expected
            );

            results.push(calculated);
        }

        for i in 0..results.len() {
            for j in (i + 1)..results.len() {
                assert!((results[i] - results[j]).length() > 1e-3);
            }
        }
    }

    #[test]
    /// The XYZ rotation around the fixed axes should be the same as yaw, pitch and roll around the
    /// rotated axes
    fn xyz_rotation_equals_intrinsic_yaw_pitch_roll() {
        let vector = SpatialVector::new(1.2, 4.0, 2.0);

        let roll_angle = Float::to_radians(-16.1);
        let pitch_angle = Float::to_radians(21.2);
        let yaw_angle = Float::to_radians(30.0);

        let yaw_axis = SpatialVector::unit_z();
        let pitch_axis = rotate_around_axis_reference(SpatialVector::unit_y(), yaw_angle, yaw_axis);
        let roll_axis = rotate_around_axis_reference(
            rotate_around_axis_reference(SpatialVector::unit_x(), yaw_angle, yaw_axis),
            pitch_angle,
            pitch_axis
        );

        let intrinsic = rotate_around_axis_reference(
            rotate_around_axis_reference(
                rotate_around_axis_reference(vector, yaw_angle, yaw_axis),
                pitch_angle,
                pitch_axis
            ),
            roll_angle,
            roll_axis
        );

        let extrinsic = Quaternion::from_euler_angles(
            SpatialVector::new(roll_angle, pitch_angle, yaw_angle),
            RotationType::XYZ
        ).rotate_vector(vector);

        assert!((intrinsic - extrinsic).length() < tolerance(1e-13, 1e-5));
    }

    #[test]
    /// Angles inside the standard ranges should come back unchanged. Angles outside the ranges
    /// should come back inside the ranges, and give the same rotation.
    fn euler_angles_round_trip() {
        for rotation_type in ROTATION_TYPES {
            let [_, j, _] = rotation_type.axis_order();

            for ax in GRID_ANGLES {
                for ay in GRID_ANGLES {
                    for az in GRID_ANGLES {
                        let angles = SpatialVector::new(ax, ay, az);

                        let quaternion = Quaternion::from_euler_angles(angles, rotation_type);

                        let calculated = quaternion.to_euler_angles(rotation_type);

                        let in_range = (0..3).all(|index| {
                            if index == j {
                                angles[index].abs() < 0.5 * PI
                            } else {
                                angles[index].abs() < PI
                            }
                        });

                        if in_range {
                            assert!(
                                (calculated - angles).length() < tolerance(1e-13, 1e-5),
                                "{:?}: {:?} gave {:?}", rotation_type, angles, calculated
                            );
                        }

                        assert!(calculated[j].abs() <= 0.5 * PI);

                        for index in 0..3 {
                            assert!(calculated[index] > -PI && calculated[index] <= PI);
                        }

                        let back = Quaternion::from_euler_angles(calculated, rotation_type);

                        assert!(
                            back.same_rotation(&quaternion, tolerance(1e-13, 1e-5)),
                            "{:?}: {:?} gave {:?}", rotation_type, angles, calculated
                        );
                    }
                }
            }
        }
    }

    #[test]
    /// General rotations (from rotation vectors) should give Euler angles that reproduce the
    /// rotation, for all rotation types
    fn general_rotations_are_reproduced() {
        for rotation_type in ROTATION_TYPES {
            for rotation_vector in test_rotation_vectors() {
                let quaternion = Quaternion::from_rotation_vector(rotation_vector);

                let angles = quaternion.to_euler_angles(rotation_type);

                let back = Quaternion::from_euler_angles(angles, rotation_type);

                assert!(back.same_rotation(&quaternion, tolerance(1e-13, 1e-5)));
            }
        }
    }

    #[test]
    /// At gimbal lock, the third angle is set to zero and the rotation is reproduced. Close to
    /// gimbal lock, the individual angles are ill conditioned, but the rotation must still be
    /// reproduced accurately.
    fn gimbal_lock() {
        for rotation_type in ROTATION_TYPES {
            let [i, j, k] = rotation_type.axis_order();

            for middle_sign in [-1.0, 1.0] {
                for offset in [0.0, 1e-12, 1e-9, 1e-6, 1e-3] {
                    let mut angles = SpatialVector::default();

                    angles[i] = 0.7;
                    angles[j] = middle_sign * (0.5 * PI - offset);
                    angles[k] = -0.4;

                    let quaternion = Quaternion::from_euler_angles(angles, rotation_type);

                    let calculated = quaternion.to_euler_angles(rotation_type);

                    let back = Quaternion::from_euler_angles(calculated, rotation_type);

                    assert!(
                        back.same_rotation(&quaternion, tolerance(1e-13, 1e-5)),
                        "{:?}, offset {}: {:?} gave {:?}", rotation_type, offset, angles, calculated
                    );

                    if offset == 0.0 {
                        assert_eq!(calculated[k], 0.0, "{:?}: {:?}", rotation_type, calculated);
                        assert!((calculated[j] - angles[j]).abs() < tolerance(1e-14, 1e-6));
                    }
                }
            }
        }
    }

    #[test]
    fn angles_are_wrapped() {
        assert_eq!(wrap_angle(PI), PI);
        assert_eq!(wrap_angle(-PI), PI);
        assert_eq!(wrap_angle(0.0), 0.0);

        // Just above π, where rounding in `rem_euclid` can give −π
        for ulps in 1..10 {
            let wrapped = wrap_angle(PI + ulps as Float * Float::EPSILON);

            assert!(wrapped > -PI && wrapped <= PI, "{}", wrapped);
        }

        assert!((wrap_angle(1.5 * PI) + 0.5 * PI).abs() < tolerance(1e-15, 1e-6));
        assert!((wrap_angle(-1.5 * PI) - 0.5 * PI).abs() < tolerance(1e-15, 1e-6));
    }
}
