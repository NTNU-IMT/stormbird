// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Vector math for spatial vectors, such as dot and cross products.

use super::*;

impl SpatialVector {
    #[inline(always)]
    /// Returns the dot product of two vectors
    pub fn dot(self, rhs: Self) -> Float {
        self[0] * rhs[0] + self[1] * rhs[1] + self[2] * rhs[2]
    }

    #[inline(always)]
    /// Returns the length of the vector squared, which is equal to the dot product of the vector 
    /// with itself
    pub fn length_squared(self) -> Float {
        self[0] * self[0] + self[1] * self[1] + self[2] * self[2]
    }

    #[inline(always)]
    /// Returns the length of the vector
    pub fn length(self) -> Float {
        self.length_squared().sqrt()
    }

    #[inline(always)]
    /// Returns a normalized version of the vector
    pub fn normalize(&self) -> Self {
        let length: Float = self.length();

        if length > 0.0 {
            let mut result = [0.0; DATA_SIZE];

            for i in 0..VECTOR_LENGTH {
                result[i] = self[i] / length;
            }

            Self(result)
        }
        else {
            Self::default()
        }
    }

    #[inline(always)]
    /// Returns the distance between two vectors
    pub fn distance(self, rhs: Self) -> Float {
        (self - rhs).length()
    }

    #[inline(always)]
    /// Returns the cross product of two vectors
    pub fn cross(self, rhs: Self) -> Self {
        let x = self[1] * rhs[2] - self[2] * rhs[1];
        let y = self[2] * rhs[0] - self[0] * rhs[2];
        let z = self[0] * rhs[1] - self[1] * rhs[0];
        
        Self::new(x, y, z)
    }

    #[inline(always)]
    /// Returns the absolute value of the angle between two vectors, in [0, π]. Zero if one of the
    /// vectors is zero.
    ///
    /// Computed as `atan2(|a × b|, a · b)`, which is accurate for all angles. The arc cosine of
    /// the normalized dot product loses small angles close to zero and π, where the cosine rounds
    /// to ±1, e.g., angles below about 1e-4 rad become zero in single precision.
    pub fn absolute_angle_between(self, rhs: Self) -> Float {
        if self.length_squared() == 0.0 || rhs.length_squared() == 0.0 {
            return 0.0;
        }

        self.cross(rhs).length().atan2(self.dot(rhs))
    }

    #[inline(always)]
    /// Returns the signed angle between two vectors, with the sign determined by the axis.
    /// 
    /// The sign is determined by the right-hand rule where the rotation is from self to rhs.
    pub fn signed_angle_between(self, rhs: Self, axis: Self) -> Float {
        let triple_product = self.dot(rhs.cross(axis));

        let absolute_angle = self.absolute_angle_between(rhs);

        if triple_product > 0.0 {
            absolute_angle
        } else {
            -absolute_angle
        }
    }

    #[inline(always)]
    /// Returns the signed angle from self to rhs *around* the axis, i.e., the angle between the
    /// two vectors after both are projected onto the plane normal to the axis. The components
    /// along the axis do not affect the result, in contrast to
    /// [`signed_angle_between`](Self::signed_angle_between), which measures the full angle between
    /// the vectors and only uses the axis for the sign.
    ///
    /// The sign follows the right-hand rule around the axis, for the rotation from self to rhs, and
    /// the result is in (−π, π]. The axis does not need to be normalized.
    ///
    /// If the axis or one of the projected vectors is zero, the angle is not defined, and zero is
    /// returned. A vector that is along the axis only up to round-off has a projection that is
    /// round-off noise, and then gives an arbitrary angle, as any measurement of a direction in
    /// the plane would.
    ///
    /// Computed as `atan2(n · (a × b), a · b − (a · n)(b · n))`, with `n` the normalized axis,
    /// which is accurate also for angles close to zero and π.
    pub fn signed_angle_around_axis(self, rhs: Self, axis: Self) -> Float {
        if axis.length_squared() == 0.0 {
            return 0.0;
        }

        let axis = axis.normalize();

        let sine_part = axis.dot(self.cross(rhs));
        let cosine_part = self.dot(rhs) - self.dot(axis) * rhs.dot(axis);

        // Both parts are zero for a zero projection. Checked explicitly, as atan2 of signed zeros
        // can give ±π
        if sine_part == 0.0 && cosine_part == 0.0 {
            return 0.0;
        }

        sine_part.atan2(cosine_part)
    }

    #[inline(always)]
    /// Vector projection, as described in <https://en.wikipedia.org/wiki/Vector_projection>
    pub fn project(self, rhs: Self) -> Self {
        let rhs_normalized = rhs.normalize();

        rhs_normalized * self.dot(rhs_normalized)
    }

    #[inline(always)]
    /// Projects the vector onto a plane defined by the normal vector
    pub fn project_on_plane(self, plane_normal: Self) -> Self {
        self - self.project(plane_normal)
    }

}
#[cfg(test)]
mod tests {
    use super::*;

    use crate::consts::PI;

    /// Tolerance for angles computed from vectors with components of order ten
    const TOLERANCE: Float = 100.0 * Float::EPSILON;

    fn assert_angle(angle: Float, expected: Float) {
        assert!(
            (angle - expected).abs() < TOLERANCE,
            "angle {} (degrees: {}), expected {} (degrees: {})",
            angle, angle.to_degrees(), expected, expected.to_degrees()
        );
    }

    fn x() -> SpatialVector { SpatialVector::new(1.0, 0.0, 0.0) }
    fn minus_z() -> SpatialVector { SpatialVector::new(0.0, 0.0, -1.0) }

    #[test]
    /// The component along the axis does not change the angle, unlike the full 3D angle
    fn signed_angle_around_axis_ignores_the_axial_component() {
        let velocity = SpatialVector::new(10.0, 0.0, 5.0);

        assert_angle(x().signed_angle_around_axis(velocity, minus_z()), 0.0);
        assert!((x().signed_angle_between(velocity, minus_z()).abs() - 0.5_f64.atan() as Float).abs() < TOLERANCE);

        // 45 degrees around the axis, while the full angle is 54.74 degrees
        let velocity = SpatialVector::new(10.0, -10.0, 10.0);

        assert_angle(x().signed_angle_around_axis(velocity, minus_z()), 0.25 * PI);

        for axial in [-20.0, -1.0, 0.0, 3.0, 50.0] {
            assert_angle(
                x().signed_angle_around_axis(SpatialVector::new(10.0, -10.0, axial), minus_z()),
                0.25 * PI
            );
        }
    }

    #[test]
    /// Right-hand rule around the axis, from self to rhs
    fn signed_angle_around_axis_sign() {
        let axis = SpatialVector::new(0.0, 0.0, 1.0);

        assert_angle(x().signed_angle_around_axis(SpatialVector::new(0.0, 1.0, 0.0), axis), 0.5 * PI);
        assert_angle(x().signed_angle_around_axis(SpatialVector::new(0.0, -1.0, 0.0), axis), -0.5 * PI);
        assert_angle(x().signed_angle_around_axis(SpatialVector::new(0.0, 1.0, 0.0), -axis), -0.5 * PI);

        // A small lateral component of either sign gives a small angle of the same sign, also with
        // an axial component, where the full 3D angle would jump between ±26.6 degrees
        let small = 1e-3;

        let positive = x().signed_angle_around_axis(SpatialVector::new(10.0, small, 5.0), axis);
        let negative = x().signed_angle_around_axis(SpatialVector::new(10.0, -small, 5.0), axis);

        assert!(positive > 0.0 && positive < 2e-4, "positive: {}", positive);
        assert!(negative < 0.0 && negative > -2e-4, "negative: {}", negative);
    }

    #[test]
    /// The reference and the axis do not need to be normalized or orthogonal
    fn signed_angle_around_axis_with_general_reference_and_axis() {
        let reference = SpatialVector::new(3.0, 0.0, 7.0);
        let axis = SpatialVector::new(0.0, 0.0, -4.0);

        assert_angle(reference.signed_angle_around_axis(SpatialVector::new(10.0, -10.0, -2.0), axis), 0.25 * PI);

        // A tilted axis: rotating a vector around it must give the rotation angle back
        let axis = SpatialVector::new(1.0, 2.0, 3.0);
        let reference = SpatialVector::new(1.0, -1.0, 2.0);

        for angle in [-3.0, -1.0, -1e-6, 1e-6, 0.5, 2.5, 3.1] {
            let rotated = crate::rotation::Quaternion::from_axis_angle(axis, angle)
                .rotate_vector(reference);

            let tolerance = 100.0 * Float::EPSILON * angle.abs().max(1.0);

            let result = reference.signed_angle_around_axis(rotated + 2.0 * axis, axis);

            assert!((result - angle).abs() < tolerance, "angle {}, result {}", angle, result);
        }
    }

    #[test]
    /// Small angles close to zero and π are kept, in both precisions, and the absolute and the
    /// signed angles agree
    fn small_angles_close_to_zero_and_pi() {
        let axis = SpatialVector::new(0.0, 0.0, 1.0);

        for angle in [1e-9 as Float, 1e-6, 1e-4, 1e-3, 0.1] {
            // Close to π, the result can only be as accurate as π itself
            let near_zero = (angle, 1.0, 10.0 * Float::EPSILON * angle);
            let near_pi = (PI - angle, -1.0, 10.0 * Float::EPSILON * PI);

            for ((expected, x_sign, tolerance), sign) in [
                (near_zero, 1.0), (near_pi, 1.0), (near_zero, -1.0), (near_pi, -1.0)
            ] {
                let velocity = SpatialVector::new(
                    x_sign * 20.0 * angle.cos(), sign * 20.0 * angle.sin(), 0.0
                );

                let absolute = x().absolute_angle_between(velocity);
                let signed = x().signed_angle_between(velocity, axis);

                assert!((absolute - expected).abs() < tolerance, "{} vs {}", absolute, expected);
                assert!((signed - sign * expected).abs() < tolerance, "{} vs {}", signed, sign * expected);
            }
        }
    }

    #[test]
    fn absolute_angle_between_edge_cases() {
        let zero = SpatialVector::default();

        assert_eq!(x().absolute_angle_between(3.0 * x()), 0.0);
        assert_eq!(x().absolute_angle_between(-3.0 * x()), PI);
        assert_eq!(x().absolute_angle_between(zero), 0.0);
        assert_eq!(zero.absolute_angle_between(x()), 0.0);
        assert_angle(x().absolute_angle_between(SpatialVector::new(0.0, -2.0, 0.0)), 0.5 * PI);
    }

    #[test]
    fn signed_angle_around_axis_edge_cases() {
        let axis = minus_z();

        // Antiparallel in the plane
        assert_angle(x().signed_angle_around_axis(SpatialVector::new(-5.0, 0.0, 3.0), axis), PI);

        // Zero vectors, vectors along the axis and a zero axis give zero
        let zero = SpatialVector::default();

        assert_eq!(x().signed_angle_around_axis(zero, axis), 0.0);
        assert_eq!(zero.signed_angle_around_axis(x(), axis), 0.0);
        assert_eq!((-x()).signed_angle_around_axis(SpatialVector::new(0.0, 0.0, 4.0), axis), 0.0);
        assert_eq!(x().signed_angle_around_axis(SpatialVector::new(-1.0, 0.0, 0.0), zero), 0.0);
        assert_eq!(
            SpatialVector::new(-0.0, -0.0, -1.0).signed_angle_around_axis(SpatialVector::new(-1.0, -0.0, 0.0), axis),
            0.0
        );
    }
}
