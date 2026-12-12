// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the lifting line simulation in the dynamic mode, i.e., for
//! `Simulation<Dynamic>`: the motion input, the time history and the time steps.

use stormath::frame::FrameVector;
use stormath::type_aliases::Float;

use crate::lifting_line::prelude::*;
use crate::common_utils::frames::{Body, World};
use crate::common_utils::simulation_mode::Dynamic;

use crate::error::Error;

use super::Simulation;

impl Simulation<Dynamic> {
    /// Sets the motion of the body for the next time step. Calling it again before the time step
    /// replaces the earlier value.
    ///
    /// The pose is applied directly, so that [`get_freestream_velocity_points`](Simulation::get_freestream_velocity_points)
    /// returns the points at the new pose. The velocities are found when the time step is run, see
    /// [`BodyVelocityInput`].
    ///
    /// # Errors
    /// If the new reference frame velocity has a component normal to the symmetry plane of the wake.
    pub fn set_motion(&mut self, motion: MotionInput) -> Result<(), Error> {
        if let Some(velocity) = motion.reference_frame_velocity {
            self.wake_data.symmetry_condition().check_reference_frame_velocity(velocity)?;
        }

        self.line_force_model.set_pose(motion.pose.pose());

        self.pending_motion = Some(motion);

        Ok(())
    }

    /// The current velocity of the reference frame relative to the ground, in world axes. A new
    /// value in a pending motion input is only used from the next time step.
    pub fn reference_frame_velocity(&self) -> FrameVector<World> {
        self.reference_frame_velocity
    }

    /// The reference frame velocity of the next time step, i.e., from the pending motion input, if
    /// it sets one, or the current value
    fn next_reference_frame_velocity(&self) -> FrameVector<World> {
        self.pending_motion
            .and_then(|motion| motion.reference_frame_velocity)
            .unwrap_or(self.reference_frame_velocity)
    }

    /// The motion that the next time step will use, from the pending motion input (or no motion,
    /// if none is set), without changing the state of the simulation.
    ///
    /// # Arguments
    /// * `time_step` - the time step of the next step, used for finite differences
    pub fn motion_preview(&self, time_step: Float) -> AppliedMotion {
        self.kinematics.resolve(
            self.pending_motion.as_ref().map(|motion| &motion.body_velocity),
            self.line_force_model.pose,
            self.line_force_model.rotation_type,
            self.next_reference_frame_velocity(),
            &self.line_force_model.local_wing_angles,
            time_step,
        )
    }

    /// The same as [`motion_preview`](Simulation::motion_preview), but with the given reference
    /// frame velocity instead of the one of the next time step
    pub fn motion_preview_with_reference_frame_velocity(
        &self,
        time_step: Float,
        reference_frame_velocity: FrameVector<World>,
    ) -> AppliedMotion {
        self.kinematics.resolve(
            self.pending_motion.as_ref().map(|motion| &motion.body_velocity),
            self.line_force_model.pose,
            self.line_force_model.rotation_type,
            reference_frame_velocity,
            &self.line_force_model.local_wing_angles,
            time_step,
        )
    }

    /// Sets the reference frame velocity of the next time step, in the pending motion input. If no
    /// motion input is pending, a `Static` input with the current pose is used, which is the same
    /// as no motion input. Used by the complete sail model, which owns the reference frame velocity.
    ///
    /// # Errors
    /// If the velocity has a component normal to the symmetry plane of the wake.
    pub(crate) fn set_reference_frame_velocity_of_next_step(
        &mut self,
        reference_frame_velocity: FrameVector<World>,
    ) -> Result<(), Error> {
        self.check_reference_frame_velocity(reference_frame_velocity)?;

        let mut motion = self.pending_motion.unwrap_or(
            MotionInput::static_pose(PoseInput::Pose(self.line_force_model.pose))
        );

        motion.reference_frame_velocity = Some(reference_frame_velocity);

        self.pending_motion = Some(motion);

        Ok(())
    }

    /// The motion that the next time step would have with the given pose and finite difference
    /// velocities from the pose of the last time step, without changing the state of the
    /// simulation. Used to compute finite difference velocities before the motion is set, e.g., to
    /// combine them with given velocities.
    pub fn finite_difference_motion_preview(&self, pose: Pose, time_step: Float) -> AppliedMotion {
        self.kinematics.resolve(
            Some(&BodyVelocityInput::FiniteDifference),
            pose,
            self.line_force_model.rotation_type,
            self.next_reference_frame_velocity(),
            &self.line_force_model.local_wing_angles,
            time_step,
        )
    }

    /// Applies the pending motion input (or no motion, if none is set) as a completed time step,
    /// without solving: the pose, the velocities, the reference frame velocity and the local wing
    /// angles are stored in the time history, so that the next finite differences are taken
    /// against them. The history of the flow velocity is not changed.
    ///
    /// Called by [`do_step`](Simulation::do_step). It can also be used to keep track of the motion
    /// in time steps where the simulation is not run, e.g., before a simulation starts.
    ///
    /// Returns the motion of the time step.
    pub fn advance_motion(&mut self, time_step: Float) -> AppliedMotion {
        let motion = self.motion_preview(time_step);

        self.pending_motion = None;
        self.reference_frame_velocity = motion.reference_frame_velocity;

        self.kinematics.commit_motion(motion.clone(), &self.line_force_model.local_wing_angles);

        motion
    }

    /// Continues the motion from another simulation of the same body, e.g., when a model is
    /// replaced by another during a simulation. The pose, the reference frame velocity and the
    /// motion history are taken from the other simulation, so that the finite differences stay
    /// continuous. The flow history, the wake and the wing angles are not changed.
    pub fn continue_motion_from(&mut self, other: &Simulation<Dynamic>) {
        self.line_force_model.set_pose(other.line_force_model.pose);
        self.reference_frame_velocity = other.reference_frame_velocity;
        self.pending_motion = None;

        self.kinematics.continue_motion_from(&other.kinematics, other.line_force_model.pose);
    }

    /// Steps the simulation forward in time by one time step.
    ///
    /// # Steps that are performed in this function:
    /// - Apply the motion of the time step, see [`advance_motion`](Simulation::advance_motion).
    /// - Compute the felt freestream velocity at the control points, in the body frame.
    /// - Update the wake from the previous time step, in the world frame, with the world snapshot
    ///   of the geometry and the felt velocity rotated to world axes.
    /// - Build the frozen wake in the world frame, and rotate it to the body frame.
    /// - Solve for new circulation strength with the updated wake structure, in the body frame.
    /// - Calculate the flow acceleration from the time history, and the forces in the body frame,
    ///   and update the state of the dynamic stall models, if any.
    ///
    /// # Arguments
    /// - `time`: The current time of the simulation.
    /// - `time_step`: The time since the previous time step, used both for the finite differences
    ///   and to move the wake.
    /// - `freestream_velocity`: The air velocity relative to the ground (the true wind), in world
    ///   axes, at the points returned by `get_freestream_velocity_points`
    pub fn do_step(
        &mut self,
        time: Float,
        time_step: Float,
        freestream_velocity: &[SpatialVector],
    ) -> SimulationResult {
        let motion = self.advance_motion(time_step);

        // The flow history starts again when the simulation is initialized
        if !self.first_time_step_completed {
            self.kinematics.reset_flow_history();
        }

        let solver_result = self.solve_circulation(time_step, freestream_velocity, &motion);

        let ctrl_point_acceleration = self.flow_acceleration(
            &solver_result.output_ctrl_points_velocity,
            time_step
        );

        self.result_from_solution(&solver_result, &ctrl_point_acceleration, time, &motion)
    }

    /// The acceleration of the flow at the control points, in body axes, from the total felt
    /// velocity of the current time step (in body axes), and stores the velocity in the history.
    ///
    /// The history is kept in world axes, so that the acceleration follows the control points in
    /// a non-rotating frame (definition A in the motion rework plan), and the result is rotated to
    /// body axes with the current pose.
    fn flow_acceleration(
        &mut self,
        ctrl_points_velocity: &[SpatialVector],
        time_step: Float,
    ) -> Vec<FrameVector<Body>> {
        let pose = self.line_force_model.pose;

        let velocity_world = pose.apply_vectors(FrameVector::<Body>::slice_from_raw(ctrl_points_velocity));

        let acceleration_world = self.kinematics.flow_acceleration(&velocity_world, time_step);

        self.kinematics.store_flow_velocity(&velocity_world, time_step);

        pose.inverse().apply_vectors(&acceleration_world)
    }
}
