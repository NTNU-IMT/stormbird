// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Symmetry planes, used for the method of images when the induced velocities from the wakes are
//! calculated.
//!
//! - [`SymmetryCondition`] is the input, as given in the settings of the wakes: no symmetry, a
//!   plane through the origin normal to one of the axes, or a general plane, which can be fixed in
//!   the world frame or follow the body.
//! - [`SymmetryPlane`] is the geometry of a plane, with the method of images.
//! - [`WakeSymmetry`] is the state of the symmetry condition in a wake: the condition, and the
//!   plane it gives in the world frame at the current pose, which is the one used when the induced
//!   velocities are calculated.
//!
//! # Method of images
//! For a plane with a point `o` and a unit normal `n`, the velocity at a point `p` is the velocity
//! from the real elements at `p`, plus the reflection of the velocity from the real elements at the
//! mirrored point `p_m`:
//!
//! ```text
//! p_m  = p − 2 ((p − o)·n) n
//! R(v) = v − 2 (v·n) n
//! u    = u(p) + R(u(p_m))
//! ```
//!
//! This gives zero velocity through the plane. The correction is linear and the same for all
//! elements, so it can be applied to sums of velocities from many elements.

use serde::{Serialize, Deserialize};

use stormath::spatial_vector::SpatialVector;
use stormath::frame::{FramePoint, FrameVector};

use crate::common_utils::frames::{Body, Pose};
use crate::error::Error;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(deny_unknown_fields)]
/// The frame that a general symmetry plane is given in
pub enum SymmetryPlaneFrame {
    /// The plane is fixed in the world frame (the reference frame), as the planes normal to the
    /// axes
    #[default]
    World,
    /// The plane is fixed in the body frame, i.e., it moves with the pose of the line force model,
    /// e.g., the deck of a ship that moves in waves
    Body,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(deny_unknown_fields)]
/// A symmetry condition, as given in the settings of the wakes.
///
/// To be used when calculating induced velocities in space from a potential theory velocity model.
/// See the [module documentation](self) for the method of images.
pub enum SymmetryCondition {
    /// No symmetry
    #[default]
    NoSymmetry,
    /// Symmetry plane at x = 0, fixed in the world frame
    X,
    /// Symmetry plane at y = 0, fixed in the world frame
    Y,
    /// Symmetry plane at z = 0, fixed in the world frame
    Z,
    /// A general plane through a point, with a normal. The normal does not have to be of unit
    /// length, but can not be zero.
    Plane {
        /// A point on the plane
        point: SpatialVector,
        /// The normal of the plane. Either side gives the same plane.
        normal: SpatialVector,
        /// The frame that the point and the normal are given in
        #[serde(default)]
        frame: SymmetryPlaneFrame,
    },
}

impl SymmetryCondition {
    /// The plane of the condition, in the frame it is given in, or `None` if there is no symmetry.
    ///
    /// # Errors
    /// If the plane of a `Plane` condition is not valid, see [`SymmetryPlane::new`].
    pub fn plane_in_own_frame(&self) -> Result<Option<SymmetryPlane>, Error> {
        let origin = SpatialVector::new(0.0, 0.0, 0.0);

        Ok(match self {
            Self::NoSymmetry => None,
            Self::X => Some(SymmetryPlane::new(origin, SpatialVector::new(1.0, 0.0, 0.0))?),
            Self::Y => Some(SymmetryPlane::new(origin, SpatialVector::new(0.0, 1.0, 0.0))?),
            Self::Z => Some(SymmetryPlane::new(origin, SpatialVector::new(0.0, 0.0, 1.0))?),
            Self::Plane { point, normal, .. } => Some(SymmetryPlane::new(*point, *normal)?),
        })
    }

    /// The frame that the plane of the condition is given in. The planes normal to the axes are
    /// fixed in the world frame.
    pub fn frame(&self) -> SymmetryPlaneFrame {
        match self {
            Self::Plane { frame, .. } => *frame,
            _ => SymmetryPlaneFrame::World,
        }
    }

    /// The plane of the condition in the world frame, for a body with the given pose, or `None` if
    /// there is no symmetry. A plane in the body frame is moved with the pose.
    ///
    /// # Errors
    /// If the plane of a `Plane` condition is not valid, see [`SymmetryPlane::new`].
    pub fn world_plane(&self, pose: &Pose) -> Result<Option<SymmetryPlane>, Error> {
        let plane = self.plane_in_own_frame()?;

        Ok(match self.frame() {
            SymmetryPlaneFrame::World => plane,
            SymmetryPlaneFrame::Body => plane.map(|plane| plane.transformed(pose)),
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
/// A plane, given by a point on the plane and a unit normal, with the method of images. See the
/// [module documentation](self).
pub struct SymmetryPlane {
    /// A point on the plane
    point: SpatialVector,
    /// The unit normal of the plane
    normal: SpatialVector,
    /// Two times the unit normal, stored to save a multiplication in the method of images. Exact,
    /// as the scaling with two only changes the exponent.
    two_normal: SpatialVector,
}

impl SymmetryPlane {
    /// Creates a plane through the point, with the normal scaled to unit length.
    ///
    /// # Errors
    /// If the point or the normal is not finite, or the normal is zero.
    pub fn new(point: SpatialVector, normal: SpatialVector) -> Result<Self, Error> {
        let normal_length = normal.length();

        // The length is finite when the normal is, so the comparison only fails for a zero normal
        if !is_finite(point) || !is_finite(normal) || normal_length <= 0.0 {
            return Err(Error::invalid_input(format!(
                "A symmetry plane needs a finite point and a finite, non-zero normal, but the \
                point is {:?} and the normal is {:?}",
                point, normal
            )));
        }

        Ok(Self::from_unit_normal(point, normal / normal_length))
    }

    /// The plane, where the normal is already of unit length
    fn from_unit_normal(point: SpatialVector, normal: SpatialVector) -> Self {
        Self {
            point,
            normal,
            two_normal: 2.0 * normal,
        }
    }

    /// A point on the plane
    pub fn point(&self) -> SpatialVector {
        self.point
    }

    /// The unit normal of the plane
    pub fn normal(&self) -> SpatialVector {
        self.normal
    }

    /// The signed distance from the plane to the point, positive on the side the normal points to
    #[inline(always)]
    pub fn signed_distance(&self, point: SpatialVector) -> stormath::type_aliases::Float {
        (point - self.point).dot(self.normal)
    }

    /// The point mirrored about the plane
    #[inline(always)]
    pub fn mirrored_point(&self, point: SpatialVector) -> SpatialVector {
        point - self.two_normal * self.signed_distance(point)
    }

    /// The vector reflected in the plane, i.e., with the sign of the normal component flipped
    #[inline(always)]
    pub fn reflected_vector(&self, vector: SpatialVector) -> SpatialVector {
        vector - self.two_normal * vector.dot(self.normal)
    }

    /// Combines the velocity induced at a point, `u_i`, with the velocity induced at the mirrored
    /// point, `u_i_m`, to get the velocity with the symmetry condition.
    ///
    /// The mirrored velocity is reflected before it is added, so that the planes normal to the axes
    /// give exactly the same values as flipping the sign of one component.
    #[inline(always)]
    pub fn corrected_velocity(&self, u_i: SpatialVector, u_i_m: SpatialVector) -> SpatialVector {
        u_i + self.reflected_vector(u_i_m)
    }

    /// The plane moved from the body frame to the world frame with the pose
    pub fn transformed(&self, pose: &Pose) -> Self {
        Self::from_unit_normal(
            pose.apply_point(FramePoint::<Body>::from_raw(self.point)).raw(),
            pose.apply_vector(FrameVector::<Body>::from_raw(self.normal)).raw(),
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
/// The symmetry condition of a wake: the condition as given, and the plane it gives in the world
/// frame at the current pose of the body. The plane is the one used when the induced velocities are
/// calculated.
///
/// A plane in the body frame must be moved with [`update_pose`](Self::update_pose) when the pose
/// changes. The other conditions do not depend on the pose.
pub struct WakeSymmetry {
    /// The condition, as given
    condition: SymmetryCondition,
    /// The plane in the world frame, at the current pose, or `None` if there is no symmetry
    plane: Option<SymmetryPlane>,
}

impl WakeSymmetry {
    /// Validates the condition, and places the plane at the pose.
    ///
    /// # Errors
    /// If the plane of the condition is not valid, see [`SymmetryPlane::new`].
    pub fn new(condition: SymmetryCondition, pose: &Pose) -> Result<Self, Error> {
        Ok(Self {
            condition,
            plane: condition.world_plane(pose)?,
        })
    }

    /// A fixed plane in the world frame, or no symmetry, for code that has no pose. Always valid,
    /// as the plane is already made.
    pub fn from_world_plane(plane: Option<SymmetryPlane>) -> Self {
        Self {
            condition: match plane {
                Some(plane) => SymmetryCondition::Plane {
                    point: plane.point,
                    normal: plane.normal,
                    frame: SymmetryPlaneFrame::World,
                },
                None => SymmetryCondition::NoSymmetry,
            },
            plane,
        }
    }

    /// Moves a plane in the body frame to the pose. Does nothing for the other conditions.
    pub fn update_pose(&mut self, pose: &Pose) {
        if self.condition.frame() == SymmetryPlaneFrame::Body {
            // The condition is validated when it is set, so the body plane is always valid
            self.plane = self.condition.plane_in_own_frame()
                .expect("The symmetry condition is validated when it is set")
                .map(|plane| plane.transformed(pose));
        }
    }

    /// Replaces the condition, and places the plane at the pose. The old condition is kept if the
    /// new one is not valid.
    ///
    /// # Errors
    /// If the plane of the condition is not valid, see [`SymmetryPlane::new`].
    pub fn set(&mut self, condition: SymmetryCondition, pose: &Pose) -> Result<(), Error> {
        *self = Self::new(condition, pose)?;

        Ok(())
    }

    /// The condition, as given
    pub fn condition(&self) -> SymmetryCondition {
        self.condition
    }

    /// The plane in the world frame at the current pose, or `None` if there is no symmetry
    #[inline(always)]
    pub fn plane(&self) -> Option<&SymmetryPlane> {
        self.plane.as_ref()
    }

    /// The points mirrored in the current plane, made once so that they can be reused for many
    /// elements. The points themselves if there is no symmetry, as the mirrored points are not used
    /// then.
    ///
    /// # Performance
    /// In loops over many elements, the induced velocity at the mirrored point should be computed
    /// with an explicit test on [`plane`](Self::plane), as in
    /// `if let Some(plane) = symmetry.plane() { plane.corrected_velocity(u_i, u_i_m) }`, with the
    /// element kernel called directly at both points. This keeps the test out of the inner loop,
    /// and the kernel inlined. Both a test on data stored per point and a helper that takes the
    /// kernel as a closure were measured to be clearly slower (up to 45 % for the velocity factors
    /// of the frozen wake), as the closure, which is called twice, was not inlined.
    pub fn mirrored_points(&self, points: &[SpatialVector]) -> Vec<SpatialVector> {
        points.iter().map(|&point| self.mirrored_point(point)).collect()
    }

    /// The point mirrored in the current plane, or the point itself if there is no symmetry. See
    /// [`mirrored_points`](Self::mirrored_points).
    #[inline(always)]
    pub fn mirrored_point(&self, point: SpatialVector) -> SpatialVector {
        match self.plane() {
            Some(plane) => plane.mirrored_point(point),
            None => point,
        }
    }

}

/// Whether all components of the vector are finite
fn is_finite(vector: SpatialVector) -> bool {
    (0..3).all(|i| vector[i].is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;

    use stormath::type_aliases::Float;
    use stormath::rotation::quaternion::Quaternion;

    use crate::common_utils::frames::World;

    /// Simple deterministic pseudo-random numbers in [-10, 10], so that the test has no
    /// dependencies
    fn pseudo_random_vectors(nr_vectors: usize) -> Vec<SpatialVector> {
        let mut state: u64 = 0x2545_F491_4F6C_DD1D;

        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;

            20.0 * ((state >> 11) as Float / (1u64 << 53) as Float) - 10.0
        };

        (0..nr_vectors).map(|_| SpatialVector::new(next(), next(), next())).collect()
    }

    /// The old implementation for the planes normal to the axes, as the reference
    fn old_mirrored_point(axis: usize, point: SpatialVector) -> SpatialVector {
        let mut out = point;
        out[axis] = -point[axis];

        out
    }

    fn old_corrected_velocity(axis: usize, u_i: SpatialVector, u_i_m: SpatialVector) -> SpatialVector {
        let mut out = u_i + u_i_m;
        out[axis] = u_i[axis] - u_i_m[axis];

        out
    }

    fn bitwise_equal(a: SpatialVector, b: SpatialVector) -> bool {
        (0..3).all(|i| a[i] == b[i])
    }

    #[test]
    /// The planes normal to the axes give exactly the same values as the old implementation
    fn axis_planes_are_identical_to_the_old_implementation() {
        let points = pseudo_random_vectors(200);
        let velocities = pseudo_random_vectors(400);

        for (axis, condition) in [SymmetryCondition::X, SymmetryCondition::Y, SymmetryCondition::Z].iter().enumerate() {
            let plane = condition.world_plane(&Pose::identity()).unwrap().unwrap();

            for (i, &point) in points.iter().enumerate() {
                assert!(bitwise_equal(plane.mirrored_point(point), old_mirrored_point(axis, point)));

                let u_i = velocities[2 * i];
                let u_i_m = velocities[2 * i + 1];

                assert!(bitwise_equal(
                    plane.corrected_velocity(u_i, u_i_m),
                    old_corrected_velocity(axis, u_i, u_i_m)
                ));
            }
        }
    }

    fn planes_are_close(a: &SymmetryPlane, b: &SymmetryPlane) -> bool {
        (a.point() - b.point()).length() < 1e-6 && (a.normal() - b.normal()).length() < 1e-6
    }

    fn tilted_plane() -> SymmetryPlane {
        SymmetryPlane::new(
            SpatialVector::new(1.0, -2.0, 3.0),
            SpatialVector::new(0.3, -0.5, 2.0),
        ).unwrap()
    }

    #[test]
    fn mirrored_point_of_general_plane() {
        let plane = tilted_plane();

        assert!((plane.normal().length() - 1.0).abs() < 1e-6);

        for point in pseudo_random_vectors(100) {
            let mirrored = plane.mirrored_point(point);

            // Same distance, other side
            assert!((plane.signed_distance(mirrored) + plane.signed_distance(point)).abs() < 1e-4);

            // The line between the point and the mirrored point is along the normal
            let difference = mirrored - point;
            assert!((difference - plane.normal() * difference.dot(plane.normal())).length() < 1e-4);

            // Mirrored twice is the point itself
            assert!((plane.mirrored_point(mirrored) - point).length() < 1e-4);
        }

        // A point on the plane is its own mirror
        let on_plane = plane.point();
        assert!((plane.mirrored_point(on_plane) - on_plane).length() < 1e-6);
    }

    #[test]
    /// For any field, the corrected velocity at a point on the plane has no normal component, when
    /// the velocity at the mirrored point is the velocity of the same field there
    fn no_flow_through_general_plane() {
        let plane = tilted_plane();

        // Any field, here a linear field plus a constant
        let field = |p: SpatialVector| SpatialVector::new(
            0.3 * p[0] - 1.2 * p[1] + 0.5,
            2.0 * p[2] + 0.1 * p[0] - 1.0,
            -0.7 * p[1] + 1.5 * p[2] + 2.0,
        );

        // Points on the plane: the point plus vectors normal to the normal
        for v in pseudo_random_vectors(50) {
            let along_plane = v - plane.normal() * v.dot(plane.normal());
            let point = plane.point() + along_plane;

            let u = plane.corrected_velocity(field(point), field(plane.mirrored_point(point)));

            assert!(u.dot(plane.normal()).abs() < 1e-4, "normal velocity: {}", u.dot(plane.normal()));
        }
    }

    #[test]
    fn invalid_planes_give_errors() {
        let origin = SpatialVector::new(0.0, 0.0, 0.0);

        assert!(SymmetryPlane::new(origin, origin).is_err());
        assert!(SymmetryPlane::new(origin, SpatialVector::new(Float::NAN, 0.0, 1.0)).is_err());
        assert!(SymmetryPlane::new(SpatialVector::new(Float::INFINITY, 0.0, 0.0), SpatialVector::new(0.0, 0.0, 1.0)).is_err());

        let condition = SymmetryCondition::Plane {
            point: origin,
            normal: origin,
            frame: SymmetryPlaneFrame::Body,
        };

        assert!(WakeSymmetry::new(condition, &Pose::identity()).is_err());

        // Setting an invalid condition keeps the old one
        let mut symmetry = WakeSymmetry::new(SymmetryCondition::Z, &Pose::identity()).unwrap();

        assert!(symmetry.set(condition, &Pose::identity()).is_err());
        assert_eq!(symmetry.condition(), SymmetryCondition::Z);
    }

    #[test]
    fn body_plane_follows_the_pose() {
        let body_plane = tilted_plane();

        let condition = SymmetryCondition::Plane {
            point: body_plane.point(),
            normal: body_plane.normal(),
            frame: SymmetryPlaneFrame::Body,
        };

        let pose = Pose::from_quaternion(
            FrameVector::<World>::new(0.5, -1.0, 2.0),
            Quaternion::from_rotation_vector(SpatialVector::new(0.1, -0.3, 0.2)),
        );

        let mut symmetry = WakeSymmetry::new(condition, &Pose::identity()).unwrap();

        // The normal is normalized again, so it may differ in the last bits
        assert!(planes_are_close(symmetry.plane().unwrap(), &body_plane));

        symmetry.update_pose(&pose);

        let world_plane = *symmetry.plane().unwrap();

        // The mirror of a moved point is the moved mirror of the point
        for point in pseudo_random_vectors(20) {
            let moved = pose.apply_point(FramePoint::<Body>::from_raw(point)).raw();
            let moved_mirror = pose.apply_point(
                FramePoint::<Body>::from_raw(body_plane.mirrored_point(point))
            ).raw();

            assert!((world_plane.mirrored_point(moved) - moved_mirror).length() < 1e-4);
        }

        // A world plane does not follow the pose
        let mut fixed = WakeSymmetry::new(SymmetryCondition::Z, &Pose::identity()).unwrap();
        let before = *fixed.plane().unwrap();

        fixed.update_pose(&pose);

        assert_eq!(fixed.plane(), Some(&before));

        // A plane in the world frame given as a `Plane` does not follow the pose either
        let world_condition = SymmetryCondition::Plane {
            point: body_plane.point(),
            normal: body_plane.normal(),
            frame: SymmetryPlaneFrame::World,
        };

        let mut world = WakeSymmetry::new(world_condition, &pose).unwrap();
        let before = *world.plane().unwrap();

        world.update_pose(&Pose::identity());

        assert_eq!(world.plane(), Some(&before));
        assert!(planes_are_close(&before, &body_plane));
    }

    #[test]
    fn serialization() {
        // The old input is unchanged
        for (text, condition) in [
            ("\"NoSymmetry\"", SymmetryCondition::NoSymmetry),
            ("\"X\"", SymmetryCondition::X),
            ("\"Y\"", SymmetryCondition::Y),
            ("\"Z\"", SymmetryCondition::Z),
        ] {
            let parsed: SymmetryCondition = serde_json::from_str(text).unwrap();

            assert_eq!(parsed, condition);
            assert_eq!(serde_json::to_string(&condition).unwrap(), text);
        }

        // The general plane, with the default frame
        let text = r#"{"Plane": {"point": {"x": 0.0, "y": 0.0, "z": 2.5}, "normal": {"x": 0.0, "y": 0.0, "z": 1.0}}}"#;

        let parsed: SymmetryCondition = serde_json::from_str(text).unwrap();

        assert_eq!(parsed, SymmetryCondition::Plane {
            point: SpatialVector::new(0.0, 0.0, 2.5),
            normal: SpatialVector::new(0.0, 0.0, 1.0),
            frame: SymmetryPlaneFrame::World,
        });

        let text = r#"{"Plane": {"point": {"x": 0.0, "y": 0.0, "z": 2.5}, "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "frame": "Body"}}"#;

        let parsed: SymmetryCondition = serde_json::from_str(text).unwrap();

        assert_eq!(parsed.frame(), SymmetryPlaneFrame::Body);

        // Round trip
        let round_trip: SymmetryCondition = serde_json::from_str(
            &serde_json::to_string(&parsed).unwrap()
        ).unwrap();

        assert_eq!(round_trip, parsed);

        // Unknown fields are rejected
        let text = r#"{"Plane": {"point": {"x": 0.0, "y": 0.0, "z": 0.0}, "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "offset": 1.0}}"#;

        assert!(serde_json::from_str::<SymmetryCondition>(text).is_err());
    }
}
