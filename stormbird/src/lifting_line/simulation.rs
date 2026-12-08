// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! An interface for running simulations using the lifting line models.
//!
//! To support different use cases, both quasi-steady and true dynamic simulations are supported.
//! However, the interface is designed to be as unified as possible.

use stormath::frame::{FramePoint, FrameVector};
use stormath::type_aliases::Float;

use crate::lifting_line::prelude::*;
use crate::common_utils::frames::{Body, World};

use super::simulation_builder::SimulationBuilder;
use super::kinematics::KinematicsTracker;

use crate::error::Error;

#[derive(Debug, Clone)]
/// Struct that contains the data needed to run a lifting line simulation.
///
/// # Motion
/// The motion of the body that carries the wings is given once per time step, as a complete
/// [`MotionInput`], with [`set_motion`](Simulation::set_motion) before
/// [`do_step`](Simulation::do_step). The motion applies to the next time step only. If no motion is
/// set before a time step, no motion relative to the reference frame is assumed: the pose and the
/// reference frame velocity are kept. See the [motion module](crate::common_utils::motion) for the
/// definitions.
pub struct Simulation {
    /// The line force model representing the wings
    pub line_force_model: LineForceModel,
    /// The time history of the simulation: previous pose, wing angles and flow velocities
    pub kinematics: KinematicsTracker,
    /// The motion input for the next time step, if set. The pose is already applied to the line
    /// force model, so that the freestream velocity points are at the new pose.
    pending_motion: Option<MotionInput>,
    /// The current velocity of the reference frame relative to the ground, in world axes
    reference_frame_velocity: FrameVector<World>,
    /// The wake model, either quasi-steady or dynamic
    pub wake_data: WakeData,
    /// Frozen version of the wake, used to compute induced velocities efficiently in the solver
    pub frozen_wake: FrozenWake,
    /// The solver used to find the circulation strength
    pub solver: Solver,
    /// The circulation strength from the previous time step, used as initial solution in the next
    pub previous_circulation_strength: Vec<Float>,
    /// Whether the first time step is completed, i.e., whether the simulation is initialized
    pub first_time_step_completed: bool,
}

impl Simulation {
    /// Creates a new simulation from a string that describes a `SimulationBuilder` in a JSON 
    /// format.
    pub fn new_from_string(
        setup_string: &str,
    ) -> Result<Self, Error> {
        let builder = SimulationBuilder::new_from_string(setup_string)?;

        builder.build()
    }

    /// Creates the simulation from its parts. Used by the [`SimulationBuilder`].
    pub(crate) fn from_parts(
        line_force_model: LineForceModel,
        kinematics: KinematicsTracker,
        reference_frame_velocity: FrameVector<World>,
        wake_data: WakeData,
        frozen_wake: FrozenWake,
        solver: Solver,
        previous_circulation_strength: Vec<Float>,
    ) -> Self {
        Self {
            line_force_model,
            kinematics,
            pending_motion: None,
            reference_frame_velocity,
            wake_data,
            frozen_wake,
            solver,
            previous_circulation_strength,
            first_time_step_completed: false,
        }
    }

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

    /// Checks that a reference frame velocity is valid for the symmetry plane of the wake, if any
    ///
    /// # Errors
    /// If the velocity has a component normal to the symmetry plane.
    pub(crate) fn check_reference_frame_velocity(
        &self,
        reference_frame_velocity: FrameVector<World>,
    ) -> Result<(), Error> {
        self.wake_data.symmetry_condition().check_reference_frame_velocity(reference_frame_velocity)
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
    pub fn continue_motion_from(&mut self, other: &Simulation) {
        self.line_force_model.set_pose(other.line_force_model.pose);
        self.reference_frame_velocity = other.reference_frame_velocity;
        self.pending_motion = None;

        self.kinematics.continue_motion_from(&other.kinematics, other.line_force_model.pose);
    }

    /// Returns the points where the freestream velocity must be specified in order to execute a
    /// `do_step` call.
    ///
    /// The points consist of the ctrl points from the line force model, and all points in the wake,
    /// in the world frame (relative to the reference frame), at the pose of the pending motion
    /// input, if any.
    pub fn get_freestream_velocity_points(&self) -> Vec<SpatialVector> {
        let mut total_nr_points = self.line_force_model.nr_span_lines();

        if let WakeData::Dynamic(wake) = &self.wake_data {
            total_nr_points += wake.points.len();
        };

        let mut points = Vec::with_capacity(total_nr_points);

        points.extend(FramePoint::slice_as_raw(&self.line_force_model.world_geometry.ctrl_points).to_vec());

        if let WakeData::Dynamic(wake) = &self.wake_data {
            for i in 0..wake.points.len() {
                points.push(wake.points[i]);
            }
        }

        points
    }

    /// Initializes the simulation before the first time step, based on the air velocity at the
    /// control points
    fn initialize(
        &mut self,
        ctrl_points_air_velocity: &[FrameVector<World>],
        time_step: Float,
        motion: &AppliedMotion,
        use_history: bool,
    ) {
        if let WakeData::Dynamic(wake) = &mut self.wake_data {
            let averaged_air_velocity = ctrl_points_air_velocity.iter()
                .sum::<FrameVector<World>>() / ctrl_points_air_velocity.len() as Float;

            // The wake moves with the air, relative to the reference frame
            let wake_building_velocity = 
                (averaged_air_velocity - motion.reference_frame_velocity).raw();

            // The wake is in the world frame, so the felt velocity is rotated to world axes
            let felt_ctrl_points_velocity = self.line_force_model.pose.apply_vectors(
                &self.line_force_model.felt_ctrl_points_freestream_velocity(
                    &vec![averaged_air_velocity; ctrl_points_air_velocity.len()],
                    motion,
                )
            );

            wake.initialize_with_velocity_and_time_step(
                &self.line_force_model,
                wake_building_velocity,
                &felt_ctrl_points_velocity,
                time_step,
                motion,
            );
        }

        if use_history {
            self.kinematics.reset_flow_history();
        }

        self.first_time_step_completed = true;

        self.line_force_model.reset_dynamic_stall();

        self.previous_circulation_strength = vec![0.0; self.line_force_model.nr_span_lines()];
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
    /// - Calculate the forces in the body frame, and update the state of the dynamic stall models,
    ///   if any.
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

        self.solve_time_step(time, time_step, freestream_velocity, &motion, true)
    }

    /// Runs a time step without any time history, for steady-state simulations: the body is at
    /// rest relative to the reference frame, at the current pose, and moves with the given
    /// reference frame velocity, and the flow acceleration is zero.
    ///
    /// The [kinematics tracker](Simulation::kinematics) is bypassed: it is neither read nor
    /// changed, so a later [`do_step`](Simulation::do_step) continues from the history as if this
    /// call had not been made. A pending motion input is not consumed, and the reference frame
    /// velocity of the simulation is not changed. The rest of the state is updated as in a normal
    /// time step, e.g., the wake and the dynamic stall models, if any.
    ///
    /// # Arguments
    /// - `time`: the time of the step, only used in the result and for the wake
    /// - `time_step`: the time step used to move the wake, if it is dynamic
    /// - `freestream_velocity`: the air velocity relative to the ground, as in `do_step`
    /// - `reference_frame_velocity`: the velocity of the reference frame, i.e., of the body,
    ///   relative to the ground, in world axes
    pub fn do_steady_state_step(
        &mut self,
        time: Float,
        time_step: Float,
        freestream_velocity: &[SpatialVector],
        reference_frame_velocity: FrameVector<World>,
    ) -> SimulationResult {
        let motion = AppliedMotion::at_rest(
            self.line_force_model.pose,
            self.line_force_model.rotation_type,
            reference_frame_velocity,
            self.line_force_model.nr_wings(),
        );

        self.solve_time_step(time, time_step, freestream_velocity, &motion, false)
    }

    /// Solves one time step with the given motion. The flow history is only used and updated if
    /// `use_history` is true.
    fn solve_time_step(
        &mut self,
        time: Float,
        time_step: Float,
        freestream_velocity: &[SpatialVector],
        motion: &AppliedMotion,
        use_history: bool,
    ) -> SimulationResult {
        self.line_force_model.set_dynamic_stall_time_step(time_step);

        let nr_ctrl_points = self.line_force_model.nr_span_lines();

        let ctrl_points_air_velocity = FrameVector::<World>::slice_from_raw(
            &freestream_velocity[0..nr_ctrl_points]
        );

        let first_time_step = !self.first_time_step_completed;

        if first_time_step {
            self.initialize(ctrl_points_air_velocity, time_step, motion, use_history);
        }

        let pose = self.line_force_model.pose;

        let felt_ctrl_points_freestream = self.line_force_model.felt_ctrl_points_freestream_velocity(
            ctrl_points_air_velocity,
            motion,
        );

        // The wakes are in the world frame
        let felt_ctrl_points_freestream_world = pose.apply_vectors(&felt_ctrl_points_freestream);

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

                // Update the full wake model based on the current state
                wake.update_before_solving(
                    time_step, 
                    &self.line_force_model,
                    &felt_ctrl_points_freestream_world,
                    motion,
                );

                // Use the updated wake model to update the frozen wake
                self.frozen_wake.update_from_full_wake(world_ctrl_points, wake);
            },
            WakeData::QuasiSteady(wake) => {
                // Rebuild the horseshoe vortices for the current state
                wake.update_geometry(
                    &self.line_force_model,
                    &felt_ctrl_points_freestream_world
                );

                self.frozen_wake.update_from_quasi_steady_wake(world_ctrl_points, wake);
            }
        }

        // The solvers work in the body frame
        self.frozen_wake.rotate_to_body_axes(&pose.inverse().rotation_matrix());

        let solver_result = match &self.solver {
            Solver::Iterative(solver) => solver.solve(
                &self.line_force_model,
                &felt_ctrl_points_freestream,
                &mut self.frozen_wake,
                &self.previous_circulation_strength
            ),
            Solver::Linearized(solver) => {
                solver.solve(
                    &self.line_force_model,
                    &felt_ctrl_points_freestream,
                    &mut self.frozen_wake,
                )
            }
        };

        // Update the wake model after solving
        match &mut self.wake_data {
            WakeData::Dynamic(wake) => {
                wake.update_after_solving(&solver_result.circulation_strength);
            },
            WakeData::QuasiSteady(wake) => {
                wake.update_strengths(&solver_result.circulation_strength);
            }
        }

        self.previous_circulation_strength = solver_result.circulation_strength.clone();

        let ctrl_point_acceleration = if use_history {
            self.flow_acceleration(&solver_result.output_ctrl_points_velocity, time_step)
        } else {
            vec![FrameVector::zero(); nr_ctrl_points]
        };

        let simulation_result = self.line_force_model.calculate_simulation_result(
            &solver_result, 
            &ctrl_point_acceleration, 
            time,
            motion,
        );

        // The forces must be calculated before the update, so that they are based on the same
        // state of the dynamic stall models as the solver
        self.line_force_model.update_dynamic_stall_state(&simulation_result.force_input);

        simulation_result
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

    /// Serialize the current wake as a legacy VTK PolyData buffer, so the wake geometry and
    /// strengths can be obtained in memory (e.g. for visualization in pyvista) without touching the
    /// disk. The `binary` switch selects between the ASCII and BINARY variants of the VTK legacy
    /// format.
    ///
    /// Works for both dynamic and quasi-steady wakes. A dynamic wake is exported as one quad per
    /// panel, while a quasi-steady wake is exported as one polygon per horseshoe vortex. The wake
    /// represents the state at the last completed time step. A quasi-steady wake is empty before
    /// the first time step.
    pub fn wake_as_vtk(&self, binary: bool) -> Vec<u8> {
        self.wake_data.wake_as_vtk(binary)
    }

    #[deprecated(note = "Use `wake_as_vtk`, which works for both dynamic and quasi-steady wakes")]
    /// Serialize the current wake as a legacy VTK PolyData buffer. Kept for backwards
    /// compatibility, and always returns `Some`, as both dynamic and quasi-steady wakes can now be
    /// exported.
    pub fn dynamic_wake_as_vtk(&self, binary: bool) -> Option<Vec<u8>> {
        Some(self.wake_as_vtk(binary))
    }

    /// Interface function to calculate the induced velocities from the wake at the given points.
    ///
    /// Works for both dynamic and quasi-steady wakes, and uses the state of the wake at the last
    /// completed time step. A quasi-steady wake gives zero induced velocities before the first time
    /// step.
    pub fn induced_velocities(
        &self,
        points: &[SpatialVector],
    ) -> Vec<SpatialVector> {
        self.wake_data.induced_velocities(points)
    }
}
