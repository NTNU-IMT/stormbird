// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The owner of all the time history of a lifting line simulation: the previous pose and wing
//! angles (for finite differences), the motion of the previous time step (for the consistency
//! residual), and the history of the total felt velocity at the control points (for the flow
//! acceleration in the added-mass forces).

use std::collections::VecDeque;

use stormath::{
    consts::PI,
    finite_difference,
    frame::{FrameVector, RigidBodyVelocity, RigidTransform},
    rigid_body_motion::angular_velocity_from_rotation_change,
    rotation::RotationType,
    spatial_vector::SpatialVector,
    type_aliases::Float,
};

use crate::common_utils::frames::{Body, Pose, World};
use crate::common_utils::motion::{AppliedMotion, BodyVelocityInput, MotionConsistencyResidual};

#[derive(Debug, Clone)]
/// The velocity at the control points in one time step, with the time step that ended there
struct FlowHistoryEntry {
    /// Total felt velocity at the control points, in world axes
    velocity: Vec<SpatialVector>,
    /// The time step that ended with this velocity
    #[allow(dead_code)]
    time_step: Float,
}

#[derive(Debug, Clone)]
/// Tracks the time history of a lifting line simulation. See the module documentation.
///
/// In *steady mode*, no history is stored or used: velocities from finite differences, the wing
/// angle rates and the flow acceleration are always zero, and `FiniteDifference` motion input
/// behaves as `Static`.
pub struct KinematicsTracker {
    steady_mode: bool,
    /// The pose at the last completed time step, or the initial pose before the first step
    previous_pose: Pose,
    /// The motion of the last completed time step. `None` before the first step.
    previous_motion: Option<AppliedMotion>,
    /// The local wing angles at the last completed time step, or the initial angles
    previous_wing_angles: Vec<Float>,
    /// The rate of change of the local wing angles in the last completed time step
    wing_angle_rates: Vec<Float>,
    /// The total felt velocity at the control points in the last time steps, oldest first
    flow_history: VecDeque<FlowHistoryEntry>,
}

impl KinematicsTracker {
    /// The number of previous time steps of the flow history that are used for the acceleration
    const FLOW_HISTORY_LENGTH: usize = 2;

    /// Creates a tracker with no history, where the previous pose and wing angles are the initial
    /// ones, i.e., from the builder
    pub fn new(initial_pose: Pose, initial_wing_angles: &[Float], steady_mode: bool) -> Self {
        Self {
            steady_mode,
            previous_pose: initial_pose,
            previous_motion: None,
            previous_wing_angles: initial_wing_angles.to_vec(),
            wing_angle_rates: vec![0.0; initial_wing_angles.len()],
            flow_history: VecDeque::with_capacity(Self::FLOW_HISTORY_LENGTH),
        }
    }

    /// Whether the tracker is in steady mode
    pub fn steady_mode(&self) -> bool {
        self.steady_mode
    }

    /// Removes all history. The current pose and wing angles become the previous ones, so that a
    /// following finite difference is taken against them.
    pub fn reset(&mut self, current_pose: Pose, current_wing_angles: &[Float]) {
        *self = Self::new(current_pose, current_wing_angles, self.steady_mode);
    }

    /// Removes the history of the flow velocity, but keeps the motion history
    pub fn reset_flow_history(&mut self) {
        self.flow_history.clear();
    }

    /// The pose at the last completed time step
    pub fn previous_pose(&self) -> Pose {
        self.previous_pose
    }

    /// The motion of the last completed time step, if any
    pub fn previous_motion(&self) -> Option<&AppliedMotion> {
        self.previous_motion.as_ref()
    }

    /// The rate of change of the local wing angles in the last completed time step
    pub fn wing_angle_rates(&self) -> &[Float] {
        &self.wing_angle_rates
    }

    /// Carries the motion history over from another tracker, e.g., when a simulation is replaced
    /// by another model of the same body. The flow history and the wing angles are not carried
    /// over, as they belong to the wings of each model.
    pub fn continue_motion_from(&mut self, other: &Self, current_pose: Pose) {
        self.previous_pose = current_pose;
        self.previous_motion = other.previous_motion;
    }

    /// Finds the motion of a time step, without changing the tracker.
    ///
    /// # Arguments
    /// * `body_velocity` - how the body velocity is found. `None` means no motion set, i.e., the
    ///   same as `Static`.
    /// * `pose` - the pose of the body in the time step
    /// * `rotation_type` - the rotation type of the Euler angles in the result
    /// * `reference_frame_velocity` - the reference frame velocity in the time step
    /// * `time_step` - the time step since the previous step
    pub fn resolve(
        &self,
        body_velocity: Option<&BodyVelocityInput>,
        pose: Pose,
        rotation_type: RotationType,
        reference_frame_velocity: FrameVector<World>,
        time_step: Float,
    ) -> AppliedMotion {
        let at_rest = AppliedMotion::at_rest(pose, rotation_type, reference_frame_velocity);

        match body_velocity {
            None | Some(BodyVelocityInput::Static) => at_rest,
            Some(BodyVelocityInput::FiniteDifference) => {
                if self.steady_mode {
                    return at_rest;
                }

                AppliedMotion {
                    body_velocity: self.finite_difference_velocity(
                        pose, rotation_type, reference_frame_velocity, time_step
                    ),
                    ..at_rest
                }
            },
            Some(BodyVelocityInput::Given(velocity)) => {
                let mut motion = AppliedMotion {
                    body_velocity: velocity.in_body_axes(&pose),
                    ..at_rest
                };

                if !self.steady_mode {
                    motion.consistency_residual = self.consistency_residual(&motion, time_step);
                }

                motion
            },
        }
    }

    /// The body velocity from the change in pose since the previous time step
    fn finite_difference_velocity(
        &self,
        pose: Pose,
        rotation_type: RotationType,
        reference_frame_velocity: FrameVector<World>,
        time_step: Float,
    ) -> RigidBodyVelocity<Body> {
        let to_body = pose.inverse();

        let linear_world = (pose.translation() - self.previous_pose.translation()) / time_step +
            reference_frame_velocity;

        // NOTE: temporary, to reproduce the results from before the motion rework. Replaced by the
        // log map of the relative rotation in a separate commit (bug fix 1).
        let angular_world = FrameVector::<World>::from_raw(angular_velocity_from_rotation_change(
            self.previous_pose.euler_angles(rotation_type),
            pose.euler_angles(rotation_type),
            time_step,
            rotation_type,
        ));

        RigidBodyVelocity {
            linear: to_body.apply_vector(linear_world),
            angular: to_body.apply_vector(angular_world),
        }
    }

    /// The consistency residual of a motion, see [`MotionConsistencyResidual`]
    fn consistency_residual(&self, motion: &AppliedMotion, time_step: Float) -> MotionConsistencyResidual {
        let previous = self.previous_motion.as_ref().unwrap_or(motion);

        let relative_velocity = 0.5 * (
            motion.linear_velocity_relative_to_reference_frame() +
            previous.linear_velocity_relative_to_reference_frame()
        );

        let translation_rate =
            (motion.pose.translation() - self.previous_pose.translation()) / time_step;

        let rotation_rate = RigidTransform::angular_velocity(
            &self.previous_pose, &motion.pose, time_step
        );

        MotionConsistencyResidual {
            linear: motion.pose.inverse().apply_vector(translation_rate - relative_velocity),
            angular: rotation_rate -
                0.5 * (motion.body_velocity.angular + previous.body_velocity.angular),
        }
    }

    /// Stores the motion of a completed time step, together with the local wing angles of the step,
    /// and computes the rate of change of the wing angles
    pub fn commit_motion(&mut self, motion: AppliedMotion, wing_angles: &[Float], time_step: Float) {
        self.wing_angle_rates = if self.steady_mode {
            vec![0.0; wing_angles.len()]
        } else {
            wing_angles.iter()
                .zip(&self.previous_wing_angles)
                .map(|(angle, previous)| wrapped_angle_difference(*angle, *previous) / time_step)
                .collect()
        };

        self.previous_wing_angles = wing_angles.to_vec();
        self.previous_pose = motion.pose;
        self.previous_motion = Some(motion);
    }

    /// The acceleration of the flow at the control points, from the history and the current total
    /// felt velocity (world axes). Zero until two previous time steps are stored, and always zero in
    /// steady mode.
    pub fn flow_acceleration(&self, velocity: &[SpatialVector], time_step: Float) -> Vec<SpatialVector> {
        if self.steady_mode || self.flow_history.len() < Self::FLOW_HISTORY_LENGTH {
            return vec![SpatialVector::default(); velocity.len()];
        }

        let older = &self.flow_history[0];
        let newer = &self.flow_history[1];

        velocity.iter().enumerate().map(|(i, &current)| {
            // NOTE: temporary, to reproduce the results from before the motion rework, which assumed
            // equal time steps. Replaced by the difference for non-uniform time steps, with the
            // stored time steps, in a separate commit (bug fix 2).
            finite_difference::first_derivative_second_order_backward(
                &[older.velocity[i], newer.velocity[i], current],
                time_step,
            )
        }).collect()
    }

    /// Stores the total felt velocity (world axes) of a completed time step. Does nothing in steady
    /// mode.
    pub fn store_flow_velocity(&mut self, velocity: &[SpatialVector], time_step: Float) {
        if self.steady_mode {
            return;
        }

        if self.flow_history.len() == Self::FLOW_HISTORY_LENGTH {
            self.flow_history.pop_front();
        }

        self.flow_history.push_back(FlowHistoryEntry {
            velocity: velocity.to_vec(),
            time_step,
        });
    }
}

/// The difference between two angles, wrapped to [−π, π), so that a change across ±π is the
/// short way around, e.g., from 179° to −179° is +2°
fn wrapped_angle_difference(angle: Float, previous: Float) -> Float {
    (angle - previous + PI).rem_euclid(2.0 * PI) - PI
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    /// A change in wing angle across ±π gives the short way around
    fn wing_angle_rate_across_half_turn() {
        let mut tracker = KinematicsTracker::new(
            Pose::identity(), &[Float::to_radians(179.0)], false
        );

        let time_step = 0.5;

        tracker.commit_motion(
            AppliedMotion::default(), &[Float::to_radians(-179.0)], time_step
        );

        let expected = Float::to_radians(2.0) / time_step;

        // The difference of two angles close to π loses precision, relative to the small rate
        let tolerance = 1e-4 * expected;

        assert!(
            (tracker.wing_angle_rates()[0] - expected).abs() < tolerance,
            "rate: {}, expected: {}", tracker.wing_angle_rates()[0], expected
        );

        tracker.commit_motion(
            AppliedMotion::default(), &[Float::to_radians(179.0)], time_step
        );

        assert!((tracker.wing_angle_rates()[0] + expected).abs() < tolerance);
    }

    #[test]
    /// The wing angle rates are always zero in steady mode
    fn wing_angle_rate_in_steady_mode() {
        let mut tracker = KinematicsTracker::new(Pose::identity(), &[0.0], true);

        tracker.commit_motion(AppliedMotion::default(), &[0.3], 0.1);

        assert_eq!(tracker.wing_angle_rates()[0], 0.0);
    }
}
