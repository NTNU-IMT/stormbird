// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the lifting line simulation in the dynamic mode, i.e., for
//! `Simulation<Dynamic>`: the motion input, the time history and the time steps.

use stormath::frame::{FramePoint, FrameVector};
use stormath::type_aliases::Float;

use crate::lifting_line::prelude::*;
use crate::common_utils::frames::{Body, World};
use crate::common_utils::simulation_mode::Dynamic;

use crate::error::Error;
use crate::section_models::dynamic_stall::DynamicStallState;

use super::Simulation;
use super::super::kinematics::KinematicsTracker;

#[derive(Debug, Clone)]
/// The state of a lifting line simulation that only exists in the dynamic mode, i.e., in
/// `Simulation<Dynamic>`: the time history, the motion input of the next time step, the solution
/// of the previous time step, and the state of the dynamic stall models. A steady simulation needs
/// none of it.
pub struct DynamicState {
    /// The time history of the simulation: previous pose, wing angles and flow velocities
    pub kinematics: KinematicsTracker,
    /// The motion input for the next time step, if set. The pose is already applied to the line
    /// force model, so that the freestream velocity points are at the new pose.
    pending_motion: Option<MotionInput>,
    /// The circulation strength from the previous time step, used as the initial solution of the
    /// iterative solver in the next time step
    pub previous_circulation_strength: Vec<Float>,
    /// The state of the dynamic stall models, i.e., the memory effects for each line segment, if
    /// any of the wings have a dynamic stall model. The parameters of the models are in the line
    /// force model.
    pub dynamic_stall: Option<DynamicStallState>,
    /// Whether the first time step is completed, i.e., whether the simulation is initialized. See
    /// [`restart`](Simulation::restart).
    first_time_step_completed: bool,
}

impl DynamicState {
    /// Creates the dynamic state before the first time step: the time history starts at the pose
    /// and the local wing angles of the line force model, the previous circulation strength is
    /// zero, and the state of the dynamic stall models, if any, is not initialized.
    pub(super) fn new(line_force_model: &LineForceModel) -> Self {
        Self {
            kinematics: KinematicsTracker::new(
                line_force_model.pose,
                &line_force_model.local_wing_angles,
            ),
            pending_motion: None,
            previous_circulation_strength: vec![0.0; line_force_model.nr_span_lines()],
            dynamic_stall: line_force_model.new_dynamic_stall_state(),
            first_time_step_completed: false,
        }
    }
}

impl Simulation<Dynamic> {
    /// Sets the motion of the body for the next time step. Calling it again before the time step
    /// replaces the earlier value.
    ///
    /// The pose is applied directly, so that [`get_freestream_velocity_points`](Simulation::get_freestream_velocity_points)
    /// returns the points at the new pose. The velocities are found when the time step is run, see
    /// [`BodyVelocityInput`].
    ///
    /// The motion is not checked against the symmetry plane of the wake, if any. The symmetry
    /// plane is fixed in the world frame, so a pose or a reference frame velocity that moves the
    /// wings or the world frame relative to the plane is up to the user.
    pub fn set_motion(&mut self, motion: MotionInput) -> Result<(), Error> {
        self.line_force_model.set_pose(motion.pose.pose());

        self.dynamic_state.pending_motion = Some(motion);

        Ok(())
    }

    /// The motion that the next time step will use, from the pending motion input (or no motion,
    /// if none is set), without changing the state of the simulation.
    ///
    /// # Arguments
    /// * `time_step` - the time step of the next step, used for finite differences
    /// * `reference_frame_velocity` - the velocity of the reference frame relative to the ground
    ///   in the next time step, in world axes, as it will be given to
    ///   [`do_step`](Simulation::do_step)
    pub fn motion_preview(
        &self,
        time_step: Float,
        reference_frame_velocity: FrameVector<World>,
    ) -> AppliedMotion {
        self.dynamic_state.kinematics.resolve(
            self.dynamic_state.pending_motion.as_ref().map(|motion| &motion.body_velocity),
            self.line_force_model.pose,
            self.line_force_model.rotation_type,
            reference_frame_velocity,
            &self.line_force_model.local_wing_angles,
            time_step,
        )
    }

    /// The motion that the next time step would have with the given pose and finite difference
    /// velocities from the pose of the last time step, without changing the state of the
    /// simulation. Used to compute finite difference velocities before the motion is set, e.g., to
    /// combine them with given velocities.
    ///
    /// The arguments are the same as for [`motion_preview`](Simulation::motion_preview), with the
    /// pose of the next time step.
    pub fn finite_difference_motion_preview(
        &self,
        pose: Pose,
        time_step: Float,
        reference_frame_velocity: FrameVector<World>,
    ) -> AppliedMotion {
        self.dynamic_state.kinematics.resolve(
            Some(&BodyVelocityInput::FiniteDifference),
            pose,
            self.line_force_model.rotation_type,
            reference_frame_velocity,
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
    /// The arguments are the same as for [`motion_preview`](Simulation::motion_preview). Returns
    /// the motion of the time step.
    pub fn advance_motion(
        &mut self,
        time_step: Float,
        reference_frame_velocity: FrameVector<World>,
    ) -> AppliedMotion {
        let motion = self.motion_preview(time_step, reference_frame_velocity);

        self.dynamic_state.pending_motion = None;

        self.dynamic_state.kinematics.commit_motion(motion.clone(), &self.line_force_model.local_wing_angles);

        motion
    }

    /// Continues the motion from another simulation of the same body, e.g., when a model is
    /// replaced by another during a simulation. The pose and the motion history are taken from the
    /// other simulation, so that the finite differences stay continuous. The flow history, the
    /// wake and the wing angles are not changed.
    pub fn continue_motion_from(&mut self, other: &Simulation<Dynamic>) {
        self.line_force_model.set_pose(other.line_force_model.pose);
        self.dynamic_state.pending_motion = None;

        self.dynamic_state.kinematics.continue_motion_from(&other.dynamic_state.kinematics, other.line_force_model.pose);
    }

    /// Sets the local wing angles as initial values: the angles are set, and also used as the wing
    /// angles of the previous time step, so that the wing angle rates of the next time step are
    /// zero. This is for wing angles that are only known when the simulation starts, e.g., from the
    /// inputs of an FMU, which would otherwise be a step change from the angles of the builder,
    /// with a large wing angle rate. The motion history of the body is not changed.
    ///
    /// Use [`LineForceModel::set_local_wing_angles`](crate::line_force_model::LineForceModel::set_local_wing_angles)
    /// for changes of the angles during a simulation, which move the wings with a wing angle rate.
    pub fn set_initial_local_wing_angles(&mut self, local_wing_angles: &[Float]) {
        self.line_force_model.set_local_wing_angles(local_wing_angles);

        self.dynamic_state.kinematics.set_previous_wing_angles(&self.line_force_model.local_wing_angles);
    }

    /// Restarts the simulation at the next time step: the wake is built again from the inflow of
    /// that step, the dynamic stall models and the previous circulation strength are reset, and
    /// the history of the flow velocity starts again. The motion history is kept, so that the
    /// finite differences stay continuous.
    pub fn restart(&mut self) {
        self.dynamic_state.first_time_step_completed = false;
    }

    /// Steps the simulation forward in time by one time step.
    ///
    /// # Steps that are performed in this function:
    /// - Apply the motion of the time step, see [`advance_motion`](Simulation::advance_motion).
    /// - Initialize the simulation in the first time step (or after a
    ///   [`restart`](Simulation::restart)).
    /// - Compute the felt freestream velocity at the control points, in the body frame.
    /// - Update the wake from the previous time step, in the world frame, with the world snapshot
    ///   of the geometry and the felt velocity rotated to world axes.
    /// - Build the frozen wake in the world frame, and rotate it to the body frame.
    /// - Solve for new circulation strength with the updated wake structure, in the body frame,
    ///   starting from the solution of the previous time step, and update the wake with the new
    ///   strength.
    /// - Calculate the flow acceleration from the time history, and the forces in the body frame,
    ///   and update the state of the dynamic stall models, if any.
    ///
    /// # Arguments
    /// - `time`: The current time of the simulation.
    /// - `time_step`: The time since the previous time step, used both for the finite differences
    ///   and to move the wake.
    /// - `freestream_velocity`: The air velocity relative to the ground (the true wind), in world
    ///   axes, at the points returned by `get_freestream_velocity_points`
    /// - `reference_frame_velocity`: The velocity of the reference frame (the world frame)
    ///   relative to the ground in this time step, in world axes, e.g., the velocity of a ship.
    ///   Zero gives a world frame that is fixed to the ground. The dynamic wake is moved with the
    ///   air velocity relative to the reference frame, and the reference frame velocity is part of
    ///   the velocity of the body, see [`BodyVelocityInput`].
    pub fn do_step(
        &mut self,
        time: Float,
        time_step: Float,
        freestream_velocity: &[SpatialVector],
        reference_frame_velocity: FrameVector<World>,
    ) -> SimulationResult {
        let motion = self.advance_motion(time_step, reference_frame_velocity);

        let first_time_step = !self.dynamic_state.first_time_step_completed;

        // The flow history starts again when the simulation is initialized
        if first_time_step {
            self.dynamic_state.kinematics.reset_flow_history();
        }

        if let Some(dynamic_stall) = &mut self.dynamic_state.dynamic_stall {
            dynamic_stall.set_time_step(time_step);
        }

        let ctrl_points_air_velocity = self.ctrl_points_air_velocity(freestream_velocity);

        if first_time_step {
            self.initialize(ctrl_points_air_velocity, time_step, &motion);
        }

        let felt_ctrl_points_freestream = self.line_force_model.felt_ctrl_points_freestream_velocity(
            ctrl_points_air_velocity,
            &motion,
        );

        self.update_wake_before_solving(
            first_time_step,
            time_step,
            freestream_velocity,
            &felt_ctrl_points_freestream,
            &motion,
        );

        let initial_solution = std::mem::take(&mut self.dynamic_state.previous_circulation_strength);

        // Taken out during the solve, which borrows the whole simulation
        let mut dynamic_stall = self.dynamic_state.dynamic_stall.take();

        let solver_result = self.solve_with_frozen_wake(
            &felt_ctrl_points_freestream,
            &initial_solution,
            dynamic_stall.as_ref(),
        );

        match &mut self.wake_data {
            WakeData::Dynamic(wake) => wake.update_after_solving(&solver_result.circulation_strength),
            WakeData::QuasiSteady(wake) => wake.update_strengths(&solver_result.circulation_strength),
        }

        self.dynamic_state.previous_circulation_strength = solver_result.circulation_strength.clone();

        let ctrl_point_acceleration = self.flow_acceleration(
            &solver_result.output_ctrl_points_velocity,
            time_step
        );

        let simulation_result = self.line_force_model.calculate_simulation_result(
            &solver_result,
            &ctrl_point_acceleration,
            time,
            &motion,
            dynamic_stall.as_ref(),
        );

        // The new state is the state that was evaluated for the forces, which is stored in the
        // force input
        if let Some(dynamic_stall) = &mut dynamic_stall {
            self.line_force_model.update_dynamic_stall_state(dynamic_stall, &simulation_result.force_input);
        }

        self.dynamic_state.dynamic_stall = dynamic_stall;

        simulation_result
    }

    /// Initializes the simulation before the first time step, based on the air velocity at the
    /// control points: the dynamic wake, if any, is built from the averaged inflow, and the
    /// dynamic stall models and the previous circulation strength are reset.
    fn initialize(
        &mut self,
        ctrl_points_air_velocity: &[FrameVector<World>],
        time_step: Float,
        motion: &AppliedMotion,
    ) {
        if let WakeData::Dynamic(wake) = &mut self.wake_data {
            let averaged_air_velocity = ctrl_points_air_velocity.iter()
                .sum::<FrameVector<World>>() / ctrl_points_air_velocity.len() as Float;

            // The wake is in the world frame, so the felt velocity is rotated to world axes
            let felt_ctrl_points_velocity = self.line_force_model.pose.apply_vectors(
                &self.line_force_model.felt_ctrl_points_freestream_velocity(
                    &vec![averaged_air_velocity; ctrl_points_air_velocity.len()],
                    motion,
                )
            );

            // The wing is held fixed in the artificial time steps of the initialization, so the
            // wake is built with the velocity of the air relative to the wing, i.e., the felt
            // velocity, averaged over the control points. This is the wake of a wing that has moved
            // with the motion of the time step, whether the motion is given by the pose or by the
            // reference frame velocity.
            let wake_building_velocity = (
                felt_ctrl_points_velocity.iter().sum::<FrameVector<World>>() /
                felt_ctrl_points_velocity.len() as Float
            ).raw();

            wake.initialize_with_velocity_and_time_step(
                &self.line_force_model,
                wake_building_velocity,
                &felt_ctrl_points_velocity,
                time_step,
                motion,
            );
        }

        self.dynamic_state.first_time_step_completed = true;

        if let Some(dynamic_stall) = &mut self.dynamic_state.dynamic_stall {
            dynamic_stall.reset();
        }

        self.dynamic_state.previous_circulation_strength = vec![0.0; self.line_force_model.nr_span_lines()];
    }

    /// Updates the wake model for the time step, in the world frame, and builds the frozen wake
    /// from it (in the world frame):
    /// - a dynamic wake is moved with the freestream velocity at the wake points (sampled before
    ///   the points are moved, except in the first time step, where the wake is built by the
    ///   initialization instead) and the time step;
    /// - a quasi-steady wake is rebuilt for the current state.
    fn update_wake_before_solving(
        &mut self,
        first_time_step: bool,
        time_step: Float,
        freestream_velocity: &[SpatialVector],
        felt_ctrl_points_freestream: &[FrameVector<Body>],
        motion: &AppliedMotion,
    ) {
        let nr_ctrl_points = self.line_force_model.nr_span_lines();

        // The wakes are in the world frame
        let felt_ctrl_points_freestream_world = self.line_force_model.pose
            .apply_vectors(felt_ctrl_points_freestream);

        let world_ctrl_points = FramePoint::slice_as_raw(
            &self.line_force_model.world_geometry.ctrl_points
        );

        match &mut self.wake_data {
            WakeData::Dynamic(wake) => {
                // The freestream is sampled at the wake points as they were before the time step,
                // so it is stored before the points are moved, and each sample moves the point it
                // was taken at. In the first time step, the wake is built by the initialization
                // instead, with the velocity at the control points, as the samples belong to the
                // wake from before the initialization.
                if !first_time_step {
                    // The wake points move with the air, relative to the reference frame
                    let wake_points_freestream: Vec<SpatialVector> = freestream_velocity[nr_ctrl_points..]
                        .iter()
                        .map(|velocity| *velocity - motion.reference_frame_velocity.raw())
                        .collect();

                    wake.set_freestream_velocity_at_points(&wake_points_freestream);
                }

                wake.update_before_solving(
                    time_step,
                    &self.line_force_model,
                    &felt_ctrl_points_freestream_world,
                    motion,
                );

                self.frozen_wake.update_from_full_wake(world_ctrl_points, wake);
            },
            WakeData::QuasiSteady(wake) => {
                wake.update_geometry(&self.line_force_model, &felt_ctrl_points_freestream_world);

                self.frozen_wake.update_from_quasi_steady_wake(world_ctrl_points, wake);
            }
        }
    }

    /// The acceleration of the flow at the control points, in body axes, from the total felt
    /// velocity of the current time step (in body axes), and stores the velocity in the history.
    ///
    /// The history is kept in world axes, so that the acceleration follows the control points in
    /// a non-rotating frame (definition A in the motion rework plan), and the result is rotated to
    /// body axes with the current pose.
    ///
    /// The velocity is the output of the solvers, where the component along the span is already
    /// removed. The derivative is therefore taken of the velocity in the section plane, `P u` with
    /// `P = I - s sᵀ`, and not of the full velocity `u`. This is intended: it is the rate of change
    /// of the added-mass momentum of a slender section, `m P u`, which also changes when the span
    /// direction `s` rotates in a flow with a spanwise component (the term `-(u · s) ds/dt`), even
    /// if neither the section nor the flow accelerates. Differentiating `u` before the projection
    /// would lose this term. See the test `added_mass_span_tilt`.
    fn flow_acceleration(
        &mut self,
        ctrl_points_velocity: &[SpatialVector],
        time_step: Float,
    ) -> Vec<FrameVector<Body>> {
        let pose = self.line_force_model.pose;

        let velocity_world = pose.apply_vectors(FrameVector::<Body>::slice_from_raw(ctrl_points_velocity));

        let acceleration_world = self.dynamic_state.kinematics.flow_acceleration(&velocity_world, time_step);

        self.dynamic_state.kinematics.store_flow_velocity(&velocity_world, time_step);

        pose.inverse().apply_vectors(&acceleration_world)
    }
}
