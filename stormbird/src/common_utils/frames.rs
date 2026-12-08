// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The coordinate frames used in Stormbird, as marker types for the typed vectors, points and
//! transforms in [`stormath::frame`].
//!
//! There are exactly two frames, and one way to go between them:
//!
//! - [`World`]: a frame that never rotates. It is either fixed to the ground, or translates with a
//!   *reference frame velocity* relative to the ground, e.g., the mean forward velocity of a ship.
//!   The wind field, the wakes, the symmetry plane and the positions given to and from CFD solvers
//!   are in this frame.
//! - [`Body`]: a frame that is fixed to the ship, or the body that carries the wings. The geometry
//!   of the wings is given in this frame.
//!
//! The [`Pose`] of the body, `x_world = R x_body + t`, is the only bridge between the two.
//!
//! The frame types only protect which *axes* the components of a value are given in, not what a
//! motion is measured relative to. See the module documentation of [`stormath::frame`].

use stormath::frame::{Frame, RigidTransform};

#[derive(Copy, Clone, Debug, PartialEq)]
/// The frame that is fixed to the body that carries the wings, e.g., a ship.
pub struct Body;

#[derive(Copy, Clone, Debug, PartialEq)]
/// The world frame, which never rotates, and is either fixed to the ground or translates with the
/// reference frame velocity.
pub struct World;

impl Frame for Body {}
impl Frame for World {}

/// The pose of the body, i.e., the transform from the body frame to the world frame:
/// `x_world = R x_body + t`, where `t` is the origin of the body in world coordinates.
pub type Pose = RigidTransform<Body, World>;

#[cfg(test)]
mod tests {
    use super::*;

    use stormath::frame::{FramePoint, FrameVector};
    use stormath::rotation::Quaternion;
    use stormath::spatial_vector::SpatialVector;
    use stormath::consts::PI;

    #[test]
    fn pose_maps_body_points_to_world_points() {
        let pose = Pose::from_quaternion(
            FrameVector::new(10.0, 0.0, 0.0),
            Quaternion::from_axis_angle(SpatialVector::unit_z(), 0.5 * PI),
        );

        let point_in_world: FramePoint<World> = pose.apply_point(FramePoint::new(1.0, 0.0, 0.0));
        let vector_in_world: FrameVector<World> = pose.apply_vector(FrameVector::new(1.0, 0.0, 0.0));

        assert!((point_in_world.raw() - SpatialVector::new(10.0, 1.0, 0.0)).length() < 1e-6);
        assert!((vector_in_world.raw() - SpatialVector::new(0.0, 1.0, 0.0)).length() < 1e-6);
    }
}
