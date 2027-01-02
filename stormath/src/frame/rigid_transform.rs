// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Rigid transforms (rotation and translation) between two frames.

use std::marker::PhantomData;

use serde::{Deserialize, Serialize};

use crate::rotation::{Quaternion, RotationMatrix};
use crate::spatial_vector::SpatialVector;
use crate::rotation::RotationType;
use crate::type_aliases::Float;

use super::{Frame, FramePoint, FrameVector};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, bound = "")]
/// A rigid transform from the frame `From` to the frame `To`:
///
/// ```text
/// x_To = R x_From + t
/// ```
///
/// where R is the rotation, stored as a unit [`Quaternion`], and t is the translation, which is
/// the position of the origin of `From` in `To`. The rotation maps the axes of `From` to the axes
/// of `To`, i.e., the columns of R are the axes of `From` with components in `To`. For instance, a
/// `RigidTransform<Body, World>` is the pose of a body: the position and orientation of the body
/// in the world.
///
/// Points are transformed with both the rotation and the translation, while vectors are only
/// rotated. Note that rotating a vector is not a transformation of a *velocity* between frames that
/// move relative to each other, see the [module documentation](super#limitation).
///
/// It serializes as the rotation (a quaternion with the fields `w`, `x`, `y` and `z`) and the
/// translation.
pub struct RigidTransform<From: Frame, To: Frame> {
    rotation: Quaternion,
    translation: FrameVector<To>,
    #[serde(skip)]
    frames: PhantomData<From>,
}

impl<From: Frame, To: Frame> Default for RigidTransform<From, To> {
    /// The identity transform
    fn default() -> Self {
        Self::identity()
    }
}

impl<From: Frame, To: Frame> RigidTransform<From, To> {
    /// The transform with no rotation and no translation, i.e., where the two frames coincide
    pub fn identity() -> Self {
        Self::from_quaternion(FrameVector::zero(), Quaternion::identity())
    }

    /// Creates the transform from the translation (the position of the origin of `From` in `To`)
    /// and the rotation
    pub fn from_quaternion(translation: FrameVector<To>, rotation: Quaternion) -> Self {
        Self {
            rotation,
            translation,
            frames: PhantomData,
        }
    }

    /// Creates the transform from the translation and Euler angles. See
    /// [`Quaternion::from_euler_angles`] for the definition of the angles.
    pub fn from_euler_angles(
        translation: FrameVector<To>,
        angles: SpatialVector,
        rotation_type: RotationType,
    ) -> Self {
        Self::from_quaternion(translation, Quaternion::from_euler_angles(angles, rotation_type))
    }

    /// The rotation from `From` to `To`
    pub fn rotation(&self) -> Quaternion {
        self.rotation
    }

    /// The translation, i.e., the position of the origin of `From`, with components in `To`
    pub fn translation(&self) -> FrameVector<To> {
        self.translation
    }

    /// The position of the origin of `From` in `To`, as a point
    pub fn origin(&self) -> FramePoint<To> {
        FramePoint::origin() + self.translation
    }

    /// The Euler angles of the rotation, see [`Quaternion::to_euler_angles`]
    pub fn euler_angles(&self, rotation_type: RotationType) -> SpatialVector {
        self.rotation.to_euler_angles(rotation_type)
    }

    /// The rotation matrix of the rotation, for transforming many values with the same transform
    pub fn rotation_matrix(&self) -> RotationMatrix {
        self.rotation.to_rotation_matrix()
    }

    /// Transforms a point, `R x + t`
    pub fn apply_point(&self, point: FramePoint<From>) -> FramePoint<To> {
        FramePoint::from_raw(self.rotation.rotate_vector(point.raw()) + self.translation.raw())
    }

    /// Transforms a vector, i.e., only rotates it, `R v`. See the type documentation for why this
    /// is not a velocity transformation between moving frames.
    pub fn apply_vector(&self, vector: FrameVector<From>) -> FrameVector<To> {
        FrameVector::from_raw(self.rotation.rotate_vector(vector.raw()))
    }

    /// Transforms many points. The rotation matrix is computed once, and used for all points.
    pub fn apply_points(&self, points: &[FramePoint<From>]) -> Vec<FramePoint<To>> {
        let matrix = self.rotation_matrix();
        let translation = self.translation.raw();

        points.iter()
            .map(|point| FramePoint::from_raw(matrix.apply(point.raw()) + translation))
            .collect()
    }

    /// Transforms many vectors. The rotation matrix is computed once, and used for all vectors.
    pub fn apply_vectors(&self, vectors: &[FrameVector<From>]) -> Vec<FrameVector<To>> {
        let matrix = self.rotation_matrix();

        vectors.iter()
            .map(|vector| FrameVector::from_raw(matrix.apply(vector.raw())))
            .collect()
    }

    /// The inverse transform, from `To` to `From`: `x_From = Rᵀ (x_To − t)`
    pub fn inverse(&self) -> RigidTransform<To, From> {
        let inverse_rotation = self.rotation.inverse();

        RigidTransform::from_quaternion(
            FrameVector::from_raw(-inverse_rotation.rotate_vector(self.translation.raw())),
            inverse_rotation,
        )
    }

    /// The composition of this transform followed by `next`, which goes from `From` to `Next`. Only
    /// compiles when `next` starts in the frame this transform ends in.
    pub fn then<Next: Frame>(&self, next: &RigidTransform<To, Next>) -> RigidTransform<From, Next> {
        // x_Next = R_n (R x + t) + t_n = (R_n R) x + (R_n t + t_n)
        RigidTransform::from_quaternion(
            next.apply_point(self.origin()).vector_from_origin(),
            next.rotation * self.rotation,
        )
    }

    /// Returns true if the two transforms are the same, within the tolerance on the angle of the
    /// rotation between them (in radians) and on the distance between the translations
    pub fn same_as(&self, other: &Self, angle_tolerance: Float, translation_tolerance: Float) -> bool {
        self.rotation.same_rotation(&other.rotation, angle_tolerance) &&
            (self.translation - other.translation).length() <= translation_tolerance
    }

    /// The angular velocity of the frame `From` relative to the frame `To`, with components in the
    /// axes of `From`, from the change of the transform during the time step. For a pose
    /// (`RigidTransform<Body, World>`), this is the angular velocity of the body in body axes,
    /// e.g., (p, q, r) for a ship. See [`Quaternion::body_angular_velocity`].
    pub fn angular_velocity(previous: &Self, current: &Self, time_step: Float) -> FrameVector<From> {
        FrameVector::from_raw(
            Quaternion::body_angular_velocity(&previous.rotation, &current.rotation, time_step)
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::consts::PI;
    use crate::frame::test_frames::{Body, Other, World};
    use crate::test_utils::{tolerance, rotate_with_euler_angles_reference};

    fn test_pose() -> RigidTransform<Body, World> {
        RigidTransform::from_euler_angles(
            FrameVector::new(10.0, -2.0, 0.5),
            SpatialVector::new(0.1, -0.2, 2.5),
            RotationType::XYZ,
        )
    }

    #[test]
    /// The translation is applied to points, but not to vectors
    fn points_and_vectors_are_transformed_differently() {
        // Heading of 90 degrees: the body x-axis points along the world y-axis
        let pose: RigidTransform<Body, World> = RigidTransform::from_euler_angles(
            FrameVector::new(10.0, 0.0, 0.0),
            SpatialVector::new(0.0, 0.0, 0.5 * PI),
            RotationType::XYZ,
        );

        let point = pose.apply_point(FramePoint::new(1.0, 0.0, 0.0));
        let vector = pose.apply_vector(FrameVector::new(1.0, 0.0, 0.0));

        assert!((point.raw() - SpatialVector::new(10.0, 1.0, 0.0)).length() < tolerance(1e-14, 1e-6));
        assert!((vector.raw() - SpatialVector::new(0.0, 1.0, 0.0)).length() < tolerance(1e-14, 1e-6));
        assert_eq!(pose.origin(), FramePoint::new(10.0, 0.0, 0.0));
    }

    #[test]
    /// The transform from Euler angles should agree with the single-axis rotation matrices followed
    /// by the translation, and the inverse rotation with the transposed matrix, i.e., the
    /// components along the rotated axes
    fn agrees_with_explicit_euler_matrices() {
        let translation = SpatialVector::new(10.0, -2.0, 0.5);
        let angles = SpatialVector::new(0.1, -0.2, 2.5);
        let rotation_type = RotationType::ZXY;

        let pose: RigidTransform<Body, World> = RigidTransform::from_euler_angles(
            FrameVector::from_raw(translation),
            angles,
            rotation_type,
        );

        let rotate = |vector: SpatialVector| rotate_with_euler_angles_reference(
            vector, angles, rotation_type
        );

        let x = SpatialVector::new(1.3, -0.4, 22.0);

        let rotated_axes = [SpatialVector::unit_x(), SpatialVector::unit_y(), SpatialVector::unit_z()]
            .map(rotate);

        let x_in_rotated_axes = SpatialVector::new(
            x.dot(rotated_axes[0]), x.dot(rotated_axes[1]), x.dot(rotated_axes[2])
        );

        assert!((pose.apply_point(FramePoint::from_raw(x)).raw() - (rotate(x) + translation)).length() < tolerance(1e-13, 1e-4));
        assert!((pose.apply_vector(FrameVector::from_raw(x)).raw() - rotate(x)).length() < tolerance(1e-13, 1e-4));
        assert!(
            (pose.inverse().apply_vector(FrameVector::from_raw(x)).raw() - x_in_rotated_axes).length() <
                tolerance(1e-13, 1e-4)
        );
    }

    #[test]
    fn inverse_undoes_the_transform() {
        let pose = test_pose();

        let point: FramePoint<Body> = FramePoint::new(1.3, -0.4, 22.0);

        let back = pose.inverse().apply_point(pose.apply_point(point));

        assert!(back.distance(point) < tolerance(1e-13, 1e-5));

        let identity = pose.then(&pose.inverse());

        assert!(identity.same_as(&RigidTransform::identity(), tolerance(1e-14, 1e-6), tolerance(1e-13, 1e-5)));
    }

    #[test]
    /// Composition should be the same as applying the transforms one after the other
    fn composition_equals_sequential_application() {
        let first = test_pose();

        let second: RigidTransform<World, Other> = RigidTransform::from_euler_angles(
            FrameVector::new(-3.0, 1.0, 4.0),
            SpatialVector::new(-1.2, 0.4, 0.3),
            RotationType::YZX,
        );

        let composed = first.then(&second);

        let point: FramePoint<Body> = FramePoint::new(1.3, -0.4, 22.0);
        let vector: FrameVector<Body> = FrameVector::new(0.5, 2.0, -1.0);

        let sequential_point = second.apply_point(first.apply_point(point));
        let sequential_vector = second.apply_vector(first.apply_vector(vector));

        assert!(composed.apply_point(point).distance(sequential_point) < tolerance(1e-13, 1e-5));
        assert!((composed.apply_vector(vector) - sequential_vector).length() < tolerance(1e-13, 1e-5));
    }

    #[test]
    /// The batch functions, which use the rotation matrix, should give the same as the single
    /// value functions
    fn batch_transforms_agree() {
        let pose = test_pose();

        let points: Vec<FramePoint<Body>> = (0..5).map(|i| FramePoint::new(i as Float, 0.5, -0.1 * i as Float)).collect();
        let vectors: Vec<FrameVector<Body>> = points.iter().map(|point| point.vector_from_origin()).collect();

        let batch_points = pose.apply_points(&points);
        let batch_vectors = pose.apply_vectors(&vectors);

        for i in 0..points.len() {
            assert!(batch_points[i].distance(pose.apply_point(points[i])) < tolerance(1e-13, 1e-5));
            assert!((batch_vectors[i] - pose.apply_vector(vectors[i])).length() < tolerance(1e-13, 1e-5));
        }
    }

    #[test]
    /// Example from the book: a ship with a heading of 90 degrees that rolls. The roll rate is
    /// around the body x-axis, i.e., (p, q, r) = (roll rate, 0, 0), independent of the heading.
    fn angular_velocity_in_body_axes() {
        let heading = 0.5 * PI;
        let roll_rate = 0.1;
        let time_step = 0.01;

        let previous: RigidTransform<Body, World> = RigidTransform::from_euler_angles(
            FrameVector::zero(), SpatialVector::new(0.0, 0.0, heading), RotationType::XYZ
        );

        let current: RigidTransform<Body, World> = RigidTransform::from_euler_angles(
            FrameVector::zero(), SpatialVector::new(roll_rate * time_step, 0.0, heading), RotationType::XYZ
        );

        let angular_velocity = RigidTransform::angular_velocity(&previous, &current, time_step);

        assert!((angular_velocity - FrameVector::new(roll_rate, 0.0, 0.0)).length() < tolerance(1e-12, 1e-5));

        // In world axes, the roll axis points along y
        let in_world = current.apply_vector(angular_velocity);

        assert!((in_world - FrameVector::new(0.0, roll_rate, 0.0)).length() < tolerance(1e-12, 1e-5));
    }

    #[test]
    fn serde_round_trip() {
        let pose = test_pose();

        let json = serde_json::to_string(&pose).unwrap();

        assert!(json.contains("\"rotation\":{\"w\":"));
        assert!(json.contains("\"translation\":{\"x\":"));

        let read_back: RigidTransform<Body, World> = serde_json::from_str(&json).unwrap();

        assert!(read_back.same_as(&pose, tolerance(1e-15, 1e-7), tolerance(1e-14, 1e-6)));

        let identity: RigidTransform<Body, World> = serde_json::from_str(
            r#"{"rotation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}, "translation": {"x": 0.0, "y": 0.0, "z": 0.0}}"#
        ).unwrap();

        assert_eq!(identity, RigidTransform::identity());

        assert!(serde_json::from_str::<RigidTransform<Body, World>>(
            r#"{"rotation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}, "translation": {"x": 0.0, "y": 0.0, "z": 0.0}, "scale": 1.0}"#
        ).is_err());
    }
}
