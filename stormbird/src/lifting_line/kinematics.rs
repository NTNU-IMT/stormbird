// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The owner of all the time history of a lifting line simulation: the previous pose and wing
//! angles (for the finite differences of the body velocity and the wing angle rates), the motion of the previous time step (for the consistency
//! residual), and the history of the total felt velocity at the control points (for the flow
//! acceleration in the added-mass forces).

use std::collections::VecDeque;

use stormath::{
    consts::PI,
    finite_difference,
    frame::{FrameVector, RigidBodyVelocity, RigidTransform},
    rotation::RotationType,
    type_aliases::Float,
};

use crate::common_utils::frames::{Body, Pose, World};
use crate::common_utils::motion::{AppliedMotion, BodyVelocityInput, MotionConsistencyResidual};

#[derive(Debug, Clone)]
/// The velocity at the control points in one time step, with the time step that ended there
struct FlowHistoryEntry {
    /// Total felt velocity at the control points, in world axes
    velocity: Vec<FrameVector<World>>,
    /// The time step that ended with this velocity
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

    /// Carries the motion history over from another tracker, e.g., when a simulation is replaced
    /// by another model of the same body. The flow history and the wing angles are not carried
    /// over, as they belong to the wings of each model.
    pub fn continue_motion_from(&mut self, other: &Self, current_pose: Pose) {
        self.previous_pose = current_pose;

        // Only the motion of the body is carried over. The wing angle rates belong to the wings of
        // the other model, which may be different.
        self.previous_motion = other.previous_motion.clone().map(|motion| AppliedMotion {
            wing_angle_rates: vec![0.0; self.previous_wing_angles.len()],
            ..motion
        });
    }

    /// Finds the motion of a time step, without changing the tracker.
    ///
    /// # Arguments
    /// * `body_velocity` - how the body velocity is found. `None` means no motion set, i.e., the
    ///   same as `Static`.
    /// * `pose` - the pose of the body in the time step
    /// * `rotation_type` - the rotation type of the Euler angles in the result
    /// * `reference_frame_velocity` - the reference frame velocity in the time step
    /// * `wing_angles` - the local wing angles in the time step. The wing angle rates are the finite
    ///   difference from the wing angles of the previous time step, unwrapped across ±π.
    /// * `time_step` - the time step since the previous step
    pub fn resolve(
        &self,
        body_velocity: Option<&BodyVelocityInput>,
        pose: Pose,
        rotation_type: RotationType,
        reference_frame_velocity: FrameVector<World>,
        wing_angles: &[Float],
        time_step: Float,
    ) -> AppliedMotion {
        let at_rest = AppliedMotion {
            wing_angle_rates: self.wing_angle_rates(wing_angles, time_step),
            ..AppliedMotion::at_rest(pose, rotation_type, reference_frame_velocity, wing_angles.len())
        };

        match body_velocity {
            None | Some(BodyVelocityInput::Static) => at_rest,
            Some(BodyVelocityInput::FiniteDifference) => {
                if self.steady_mode {
                    return at_rest;
                }

                AppliedMotion {
                    body_velocity: self.finite_difference_velocity(
                        pose, reference_frame_velocity, time_step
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

    /// The rate of change of the local wing angles, as the finite difference from the wing angles
    /// of the previous time step (or the initial wing angles, before the first step), unwrapped
    /// across ±π. The wing angles may be changed in steps, e.g., by a controller, so the rate is
    /// the average over the time step. Always zero in steady mode.
    fn wing_angle_rates(&self, wing_angles: &[Float], time_step: Float) -> Vec<Float> {
        assert_eq!(
            wing_angles.len(), self.previous_wing_angles.len(),
            "The number of wing angles must not change"
        );

        if self.steady_mode {
            return vec![0.0; wing_angles.len()];
        }

        wing_angles.iter()
            .zip(&self.previous_wing_angles)
            .map(|(angle, previous)| wrapped_angle_difference(*angle, *previous) / time_step)
            .collect()
    }

    /// The body velocity from the change in pose since the previous time step
    fn finite_difference_velocity(
        &self,
        pose: Pose,
        reference_frame_velocity: FrameVector<World>,
        time_step: Float,
    ) -> RigidBodyVelocity<Body> {
        let to_body = pose.inverse();

        let linear_world = (pose.translation() - self.previous_pose.translation()) / time_step +
            reference_frame_velocity;

        // The log map of the rotation from the previous to the current pose, i.e., the constant
        // angular velocity that takes the body from the previous to the current orientation over
        // the time step, along the shortest way. It is in body axes, and independent of the
        // rotation type and of how the Euler angles are wrapped.
        let angular = Pose::angular_velocity(&self.previous_pose, &pose, time_step);

        RigidBodyVelocity {
            linear: to_body.apply_vector(linear_world),
            angular,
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

    /// Stores the motion of a completed time step, from [`resolve`](KinematicsTracker::resolve),
    /// together with the local wing angles of the step
    pub fn commit_motion(&mut self, motion: AppliedMotion, wing_angles: &[Float]) {
        self.previous_wing_angles = wing_angles.to_vec();
        self.previous_pose = motion.pose;
        self.previous_motion = Some(motion);
    }

    /// The acceleration of the flow at the control points, from the history and the current total
    /// felt velocity. Zero until two previous time steps are stored, and always zero in steady mode.
    ///
    /// The velocities are in world axes, so that the acceleration is the rate of change of the
    /// felt velocity following each control point, measured in a non-rotating frame (definition A
    /// in the motion rework plan). Differentiating the body-axis components directly would miss
    /// the `ω × u` term from the rotation of the body axes.
    pub fn flow_acceleration(
        &self,
        velocity: &[FrameVector<World>],
        time_step: Float
    ) -> Vec<FrameVector<World>> {
        if self.steady_mode || self.flow_history.len() < Self::FLOW_HISTORY_LENGTH {
            return vec![FrameVector::zero(); velocity.len()];
        }

        let older = &self.flow_history[0];
        let newer = &self.flow_history[1];

        // The time from the older to the newer stored velocity is the time step that ended with the
        // newer one, and the time from the newer to the current velocity is the current time step
        let step_sizes = [newer.time_step, time_step];

        velocity.iter().enumerate().map(|(i, current)| {
            FrameVector::from_raw(
                finite_difference::first_derivative_second_order_backward_non_uniform(
                    &[older.velocity[i].raw(), newer.velocity[i].raw(), current.raw()],
                    step_sizes,
                )
            )
        }).collect()
    }

    /// Stores the total felt velocity (world axes) of a completed time step. Does nothing in steady
    /// mode.
    pub fn store_flow_velocity(&mut self, velocity: &[FrameVector<World>], time_step: Float) {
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

    use stormath::rotation::Quaternion;
    use stormath::spatial_vector::SpatialVector;

    /// Resolves and commits a time step without motion of the body, with the given wing angles,
    /// and returns the wing angle rates of the step
    fn step_with_wing_angles(
        tracker: &mut KinematicsTracker,
        wing_angles: &[Float],
        time_step: Float,
    ) -> Vec<Float> {
        let motion = tracker.resolve(
            None, Pose::identity(), RotationType::XYZ, FrameVector::zero(), wing_angles, time_step
        );

        let rates = motion.wing_angle_rates.clone();

        tracker.commit_motion(motion, wing_angles);

        rates
    }

    #[test]
    /// A change in wing angle across ±π gives the short way around
    fn wing_angle_rate_across_half_turn() {
        let mut tracker = KinematicsTracker::new(
            Pose::identity(), &[Float::to_radians(179.0)], false
        );

        let time_step = 0.5;

        let rates = step_with_wing_angles(&mut tracker, &[Float::to_radians(-179.0)], time_step);

        let expected = Float::to_radians(2.0) / time_step;

        // The difference of two angles close to π loses precision, relative to the small rate
        let tolerance = 1e-4 * expected;

        assert!(
            (rates[0] - expected).abs() < tolerance,
            "rate: {}, expected: {}", rates[0], expected
        );

        let rates = step_with_wing_angles(&mut tracker, &[Float::to_radians(179.0)], time_step);

        assert!((rates[0] + expected).abs() < tolerance);
    }

    #[test]
    /// The wing angle rates are taken against the initial wing angles in the first step and
    /// against the wing angles of the last committed step after that, also when the body is at
    /// rest, and a preview (resolve without commit) does not change the tracker
    fn wing_angle_rates_from_the_previous_step() {
        let mut tracker = KinematicsTracker::new(Pose::identity(), &[0.1, -0.2], false);

        let time_step = 0.25;

        let preview = tracker.resolve(
            Some(&BodyVelocityInput::Static), Pose::identity(), RotationType::XYZ,
            FrameVector::zero(), &[0.2, -0.2], time_step
        );

        let rates = step_with_wing_angles(&mut tracker, &[0.2, -0.2], time_step);

        assert_eq!(preview.wing_angle_rates, rates);

        let tolerance = 1e-5;

        assert!((rates[0] - 0.1 / time_step).abs() < tolerance);
        assert!(rates[1].abs() < tolerance);

        // Unchanged wing angles give zero rates
        let rates = step_with_wing_angles(&mut tracker, &[0.2, -0.2], time_step);

        assert_eq!(rates, vec![0.0, 0.0]);
    }

    /// The distance from π of the rotation in one time step in the half-turn tests. The old
    /// function, which reconstructed the axis from the rotation matrix, only got the sign wrong
    /// when the rotation was within about 1e-6 of π. The tests are not run in single precision,
    /// where a rotation this close to π cannot be represented.
    const CLOSE_TO_HALF_TURN: Float = 5e-7;

    /// Relative tolerance for the angular velocity close to a half turn
    const HALF_TURN_TOLERANCE: Float = 1e-9;

    /// The finite difference velocity of a tracker at the previous pose, for the current pose
    fn finite_difference_angular_velocity(
        previous: Pose, current: Pose, time_step: Float
    ) -> SpatialVector {
        let tracker = KinematicsTracker::new(previous, &[], false);

        tracker.resolve(
            Some(&BodyVelocityInput::FiniteDifference),
            current,
            RotationType::XYZ,
            FrameVector::zero(),
            &[],
            time_step,
        ).body_velocity.angular.raw()
    }

    fn assert_close(actual: SpatialVector, expected: SpatialVector, description: &str) {
        assert!(
            (actual - expected).length() < HALF_TURN_TOLERANCE * expected.length(),
            "{}: angular velocity {:?}, expected {:?}", description, actual, expected
        );
    }

    #[test]
    #[cfg(not(feature = "single_precision"))]
    /// Bug fix 1: a constant rotation close to a half turn in one time step gives the exact angular
    /// velocity, with the right sign, for positive and negative axes and from a rotated pose.
    /// Before, the angular velocity was computed from the Euler angles, and could get the wrong
    /// sign when the rotation in a time step was close to π.
    fn constant_rotation_close_to_half_turn() {
        let time_step = 0.5;
        let angle = PI - CLOSE_TO_HALF_TURN;

        let axes = [
            SpatialVector::new(1.0, 0.0, 0.0),
            SpatialVector::new(-1.0, 0.0, 0.0),
            SpatialVector::new(0.0, 1.0, 0.0),
            SpatialVector::new(0.0, 0.0, -1.0),
            SpatialVector::new(1.0, 1.0, 1.0).normalize(),
            SpatialVector::new(-1.0, 2.0, -0.5).normalize(),
        ];

        let start_rotations = [
            Quaternion::identity(),
            Quaternion::from_euler_angles(SpatialVector::new(0.3, -0.2, 2.9), RotationType::XYZ),
        ];

        for start in start_rotations {
            for axis in axes {
                // Rotation around the body axis, applied after the start rotation
                let previous = Pose::from_quaternion(FrameVector::zero(), start);
                let current = Pose::from_quaternion(
                    FrameVector::zero(), start * Quaternion::from_axis_angle(axis, angle)
                );

                assert_close(
                    finite_difference_angular_velocity(previous, current, time_step),
                    axis * (angle / time_step),
                    &format!("axis {:?}", axis),
                );
            }
        }
    }

    #[test]
    #[cfg(not(feature = "single_precision"))]
    /// Bug fix 1, with the pose given as Euler angles, as in the motion input: a rotation around
    /// the x-axis of almost -π in each time step, with the angles not wrapped, gives the same
    /// angular velocity in every step.
    fn constant_rotation_close_to_half_turn_from_euler_angles() {
        let time_step = 1.0;
        let angle_per_step = -(PI - CLOSE_TO_HALF_TURN);

        let pose = |step: usize| Pose::from_euler_angles(
            FrameVector::zero(),
            SpatialVector::new(step as Float * angle_per_step, 0.0, 0.0),
            RotationType::XYZ,
        );

        for step in 1..5 {
            assert_close(
                finite_difference_angular_velocity(pose(step - 1), pose(step), time_step),
                SpatialVector::new(angle_per_step / time_step, 0.0, 0.0),
                &format!("step {}", step),
            );
        }
    }

    #[test]
    /// Bug fix 2: the flow acceleration with non-uniform time steps equals the analytical
    /// acceleration of a velocity that is quadratic in time, for which the second order backward
    /// difference is exact. Before, the difference assumed that all the time steps were equal to
    /// the current one.
    fn flow_acceleration_with_non_uniform_time_steps() {
        let a = SpatialVector::new(10.0, -2.0, 0.5);
        let b = SpatialVector::new(1.5, 3.0, -0.4);
        let c = SpatialVector::new(-0.8, 0.25, 2.0);

        let velocity = |t: Float| a + b * t + c * (t * t);
        let acceleration = |t: Float| b + c * (2.0 * t);

        let mut tracker = KinematicsTracker::new(Pose::identity(), &[], false);

        let time_steps = [0.1, 0.4, 0.05, 0.3, 0.3, 0.02];
        let mut time = 1.0;

        for (step, time_step) in time_steps.iter().enumerate() {
            time += time_step;

            let current = [velocity(time), velocity(-time)].map(FrameVector::<World>::from_raw);
            let result = tracker.flow_acceleration(&current, *time_step);

            if step >= 2 {
                let expected = [acceleration(time), -acceleration(-time)];

                for (actual, expected) in result.iter().zip(expected) {
                    let tolerance = if cfg!(feature = "single_precision") { 1e-2 } else { 1e-9 };

                    assert!(
                        (actual.raw() - expected).length() < tolerance * expected.length(),
                        "step {}: acceleration {:?}, expected {:?}", step, actual, expected
                    );
                }
            } else {
                // Not enough history yet
                assert!(result.iter().all(|value| value.length() == 0.0));
            }

            tracker.store_flow_velocity(&current, *time_step);
        }
    }

    #[test]
    /// The wing angle rates are always zero in steady mode
    fn wing_angle_rate_in_steady_mode() {
        let mut tracker = KinematicsTracker::new(Pose::identity(), &[0.0], true);

        assert_eq!(step_with_wing_angles(&mut tracker, &[0.3], 0.1), vec![0.0]);
    }
}
