// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The motion of the body that carries the wings: the input that is given once per time step
//! ([`MotionInput`]), and the motion that was used in a time step ([`AppliedMotion`]).
//!
//! # Definitions
//!
//! - The *reference frame* is the [`World`] frame. It never rotates, but may translate with the
//!   *reference frame velocity* `U_ref` relative to the ground (world axes). `U_ref = 0` gives a
//!   ground-fixed world frame. The reference frame velocity is state: it keeps its value until it
//!   is set again.
//! - The [`Pose`] of the body is relative to the reference frame.
//! - The *body velocity* `v_B` and `ω_B` is always the *total* velocity of the body origin relative
//!   to the ground, and the angular velocity of the body, both in body axes. How it follows from
//!   the input is given by [`BodyVelocityInput`].
//!
//! - The local wing angles rotate each wing around its own rotation axis (point `p_k` and unit
//!   direction `a_k` in the body frame), relative to the body. The *wing angle rate* `ω_k` is the
//!   finite difference of the wing angle since the previous time step.
//!
//! The felt freestream velocity at a point `x_B` on wing `k` is then
//!
//! ```text
//! u_felt_B = Rᵀ u_air_W(x_W) − v_B − ω_B × x_B − ω_k a_k × (x_B − p_k)
//! ```
//!
//! where `u_air_W` is the air velocity relative to the ground (the true wind), in world axes. It
//! does not depend on how the ship velocity is split between the reference frame velocity and the
//! change in the pose.

use serde::{Deserialize, Serialize};

use stormath::{
    frame::{FramePoint, FrameVector, RigidBodyVelocity},
    rotation::RotationType,
    spatial_vector::SpatialVector,
    type_aliases::Float,
};

use super::frames::{Body, Pose, World};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The pose of the body in a [`MotionInput`], relative to the reference frame
pub enum PoseInput {
    /// The translation (the position of the body origin in the world frame) and the Euler angles
    /// of the rotation, applied as given by the rotation type. See
    /// [`Quaternion::from_euler_angles`](stormath::rotation::Quaternion::from_euler_angles) for
    /// the definition of the angles.
    EulerAngles {
        translation: FrameVector<World>,
        rotation: SpatialVector,
        rotation_type: RotationType,
    },
    /// The pose directly
    Pose(Pose),
}

impl PoseInput {
    /// The pose from the translation and Euler angles
    pub fn from_euler_angles(
        translation: SpatialVector,
        rotation: SpatialVector,
        rotation_type: RotationType,
    ) -> Self {
        Self::EulerAngles {
            translation: FrameVector::from_raw(translation),
            rotation,
            rotation_type,
        }
    }

    /// The pose that the input describes
    pub fn pose(&self) -> Pose {
        match self {
            Self::EulerAngles { translation, rotation, rotation_type } => {
                Pose::from_euler_angles(*translation, *rotation, *rotation_type)
            },
            Self::Pose(pose) => *pose,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Total velocity of the body (linear velocity of the body origin relative to the ground, and the
/// angular velocity of the body), tagged with the axes it is given in.
pub enum VelocityInput {
    /// Components in body axes, e.g., (u, v, w) and (p, q, r) from a ship motion model
    Body(RigidBodyVelocity<Body>),
    /// Components in world axes. Converted to body axes with the pose of the same motion input.
    World(RigidBodyVelocity<World>),
}

impl VelocityInput {
    /// The velocity in body axes, where world-axis input is converted with the given pose
    pub fn in_body_axes(&self, pose: &Pose) -> RigidBodyVelocity<Body> {
        match self {
            Self::Body(velocity) => *velocity,
            Self::World(velocity) => velocity.rotated(&pose.inverse()),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// How the velocity of the body is found in a time step.
pub enum BodyVelocityInput {
    /// No motion relative to the reference frame, e.g., steady-state simulations, or to move the
    /// wings into place without a velocity: `v_B = Rᵀ U_ref`, `ω_B = 0`.
    Static,
    /// Velocities from the change in pose since the previous time step (first-order backward
    /// difference), with the time step `h` given to `do_step`:
    ///
    /// ```text
    /// v_B = Rᵀ ((t_n − t_{n−1}) / h + U_ref)
    /// ω_B = log(R_{n−1}ᵀ R_n) / h
    /// ```
    ///
    /// In the first time step, the previous pose is the initial pose from the builder.
    FiniteDifference,
    /// Total velocities given directly, e.g., from a ship motion model
    Given(VelocityInput),
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The motion of the body for the next time step, given as one complete value with
/// [`Simulation::set_motion`](crate::lifting_line::simulation::Simulation::set_motion).
///
/// The motion applies to the next time step only. If no motion is set before a time step, no
/// motion relative to the reference frame is assumed: the pose and the reference frame velocity
/// are kept, and the body moves with the reference frame.
pub struct MotionInput {
    /// The pose of the body, relative to the reference frame
    pub pose: PoseInput,
    /// How the velocity of the body is found
    pub body_velocity: BodyVelocityInput,
    /// New velocity of the reference frame relative to the ground, in world axes. `None` keeps the
    /// current value (initially the value from the simulation builder, default zero).
    #[serde(default)]
    pub reference_frame_velocity: Option<FrameVector<World>>,
}

impl MotionInput {
    /// A pose with no motion relative to the reference frame
    pub fn static_pose(pose: PoseInput) -> Self {
        Self {
            pose,
            body_velocity: BodyVelocityInput::Static,
            reference_frame_velocity: None,
        }
    }

    /// A pose, with the velocities from the change in pose since the previous time step
    pub fn finite_difference(pose: PoseInput) -> Self {
        Self {
            pose,
            body_velocity: BodyVelocityInput::FiniteDifference,
            reference_frame_velocity: None,
        }
    }

    /// A pose, with total velocities given directly
    pub fn given(pose: PoseInput, velocity: VelocityInput) -> Self {
        Self {
            pose,
            body_velocity: BodyVelocityInput::Given(velocity),
            reference_frame_velocity: None,
        }
    }

    /// Sets a new reference frame velocity (world axes), which is kept until it is set again
    pub fn with_reference_frame_velocity(mut self, velocity: FrameVector<World>) -> Self {
        self.reference_frame_velocity = Some(velocity);

        self
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Check that the change in pose over a time step and the given velocities describe the same
/// motion. Only computed for [`BodyVelocityInput::Given`], and zero otherwise.
///
/// With `w = R v_B − U_ref` the linear velocity of the body origin relative to the reference frame
/// (world axes):
///
/// ```text
/// linear  = R_nᵀ [ (t_n − t_{n−1}) / h_n − ½ (w_n + w_{n−1}) ]
/// angular = log(R_{n−1}ᵀ R_n) / h_n − ½ (ω_B,n + ω_B,n−1)
/// ```
///
/// Both are in body axes, and in physical units (m/s and rad/s). For consistent input, the residual
/// is of second order in the time step, and zero for a constant linear velocity and a constant
/// body angular velocity. In the first time step, there is no previous velocity, and only the
/// current one is used (first order).
pub struct MotionConsistencyResidual {
    /// Linear part, body axes
    pub linear: FrameVector<Body>,
    /// Angular part, body axes
    pub angular: FrameVector<Body>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The motion that was used in a time step: the motion of the body, and the rate of change of the
/// local wing angles
pub struct AppliedMotion {
    /// The pose of the body, relative to the reference frame
    pub pose: Pose,
    /// The Euler angles of the pose, with the rotation type of the model, for readability. They are
    /// computed from the pose, so angles outside the standard ranges come back in an equivalent
    /// form, see [`Quaternion::to_euler_angles`](stormath::rotation::Quaternion::to_euler_angles).
    pub euler_angles: SpatialVector,
    /// The rotation type of the Euler angles
    pub rotation_type: RotationType,
    /// The total velocity of the body: the linear velocity of the body origin relative to the
    /// ground, and the angular velocity of the body, in body axes
    pub body_velocity: RigidBodyVelocity<Body>,
    /// The velocity of the reference frame relative to the ground, in world axes
    pub reference_frame_velocity: FrameVector<World>,
    /// Check of the consistency between the change in pose and the given velocities
    pub consistency_residual: MotionConsistencyResidual,
    /// The rate of change of the local wing angle of each wing (rad/s), from the finite difference
    /// of the wing angles since the previous time step. It rotates each wing around its
    /// [rotation axis](crate::line_force_model::geometry::WingRotationAxis), relative to the body.
    pub wing_angle_rates: Vec<Float>,
}

impl AppliedMotion {
    /// A body at rest relative to the reference frame, with the given pose and reference frame
    /// velocity, and wing angles that do not change, for a model with `nr_wings` wings
    pub fn at_rest(
        pose: Pose,
        rotation_type: RotationType,
        reference_frame_velocity: FrameVector<World>,
        nr_wings: usize,
    ) -> Self {
        Self {
            pose,
            euler_angles: pose.euler_angles(rotation_type),
            rotation_type,
            body_velocity: RigidBodyVelocity {
                linear: pose.inverse().apply_vector(reference_frame_velocity),
                angular: FrameVector::zero(),
            },
            reference_frame_velocity,
            consistency_residual: MotionConsistencyResidual::default(),
            wing_angle_rates: vec![0.0; nr_wings],
        }
    }

    /// The angular velocity of the body in world axes
    pub fn angular_velocity_world(&self) -> FrameVector<World> {
        self.pose.apply_vector(self.body_velocity.angular)
    }

    /// The linear velocity of the body origin in world axes, relative to the ground
    pub fn linear_velocity_world(&self) -> FrameVector<World> {
        self.pose.apply_vector(self.body_velocity.linear)
    }

    /// The linear velocity of the body origin relative to the reference frame, in world axes, i.e.,
    /// `R v_B − U_ref`
    pub fn linear_velocity_relative_to_reference_frame(&self) -> FrameVector<World> {
        self.linear_velocity_world() - self.reference_frame_velocity
    }

    /// The body velocity with the components in world axes
    pub fn body_velocity_world(&self) -> RigidBodyVelocity<World> {
        self.body_velocity.rotated(&self.pose)
    }

    /// The velocity of a point on the body due to the rotation of the body only, `ω × (x − t)`, in
    /// world axes, for a point given in the world frame
    pub fn rotational_velocity_at_world_point(&self, point: FramePoint<World>) -> FrameVector<World> {
        self.angular_velocity_world().cross(point - self.pose.origin())
    }
}
