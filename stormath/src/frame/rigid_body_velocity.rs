// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The velocity of a rigid body, i.e., linear and angular velocity.

use serde::{Deserialize, Serialize};

use super::{Frame, FrameVector, RigidTransform};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, bound = "")]
/// The velocity of a rigid body: the linear velocity of a reference point on the body (e.g., the
/// origin of the body frame) and the angular velocity of the body, both with components in the
/// frame `F`.
///
/// The frame only tells which axes the components are given in. What the velocity is measured
/// relative to (e.g., the ground) is defined by the code that uses it.
pub struct RigidBodyVelocity<F: Frame> {
    /// The velocity of the reference point
    pub linear: FrameVector<F>,
    /// The angular velocity of the body
    pub angular: FrameVector<F>,
}

impl<F: Frame> Default for RigidBodyVelocity<F> {
    /// No motion
    fn default() -> Self {
        Self::zero()
    }
}

impl<F: Frame> RigidBodyVelocity<F> {
    /// No motion
    pub fn zero() -> Self {
        Self {
            linear: FrameVector::zero(),
            angular: FrameVector::zero(),
        }
    }

    #[inline(always)]
    /// The velocity of a point on the body, `v + ω × r`, where `r` is the position of the point
    /// relative to the reference point, with components in `F`
    pub fn velocity_at_point(&self, relative_position: FrameVector<F>) -> FrameVector<F> {
        self.linear + self.angular.cross(relative_position)
    }

    /// The same velocity, with the components rotated to the axes of the frame `To`. Only the
    /// components change: it is not a transformation to a velocity relative to another, moving
    /// frame (see the [module documentation](super#limitation)).
    pub fn rotated<To: Frame>(&self, transform: &RigidTransform<F, To>) -> RigidBodyVelocity<To> {
        RigidBodyVelocity {
            linear: transform.apply_vector(self.linear),
            angular: transform.apply_vector(self.angular),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::consts::PI;
    use crate::frame::test_frames::{Body, World};
    use crate::spatial_vector::SpatialVector;
    use crate::spatial_vector::transformations::RotationType;
    use crate::test_utils::tolerance;

    #[test]
    /// The velocity at a point should agree with a finite difference of the position of the point
    /// for a body that rotates with a constant angular velocity
    fn velocity_at_point_agrees_with_finite_difference() {
        use crate::rotation::Quaternion;

        let angular = SpatialVector::new(0.3, -0.8, 1.1);
        let linear = SpatialVector::new(2.0, 0.5, -0.2);
        let relative_position = SpatialVector::new(3.0, -2.0, 30.0);

        let velocity: RigidBodyVelocity<World> = RigidBodyVelocity {
            linear: FrameVector::from_raw(linear),
            angular: FrameVector::from_raw(angular),
        };

        // Position of the point at time t, relative to its position at t = 0
        let position = |t: crate::type_aliases::Float| {
            linear * t + Quaternion::from_rotation_vector(angular * t).rotate_vector(relative_position)
        };

        let h = tolerance(1e-5, 1e-2);

        let finite_difference = (position(h) - position(-h)) / (2.0 * h);

        let calculated = velocity.velocity_at_point(FrameVector::from_raw(relative_position));

        assert!((calculated.raw() - finite_difference).length() < tolerance(1e-7, 1e-1));
    }

    #[test]
    fn rotated_velocity() {
        let pose: RigidTransform<Body, World> = RigidTransform::from_euler_angles(
            FrameVector::new(100.0, 0.0, 0.0),
            SpatialVector::new(0.0, 0.0, 0.5 * PI),
            RotationType::XYZ,
        );

        let in_body: RigidBodyVelocity<Body> = RigidBodyVelocity {
            linear: FrameVector::new(5.0, 0.0, 0.0),
            angular: FrameVector::new(0.1, 0.0, 0.0),
        };

        let in_world = in_body.rotated(&pose);

        // The translation is not applied to velocities
        assert!((in_world.linear - FrameVector::new(0.0, 5.0, 0.0)).length() < tolerance(1e-14, 1e-6));
        assert!((in_world.angular - FrameVector::new(0.0, 0.1, 0.0)).length() < tolerance(1e-14, 1e-6));

        let back = in_world.rotated(&pose.inverse());

        assert!((back.linear - in_body.linear).length() < tolerance(1e-14, 1e-6));
    }
}
