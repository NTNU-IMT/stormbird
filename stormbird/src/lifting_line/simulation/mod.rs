// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! An interface for running simulations using the lifting line models.
//!
//! The simulation has a [simulation mode](crate::common_utils::simulation_mode), chosen when it is
//! built, e.g., `builder.build::<Steady>()`:
//!
//! - `Simulation<Steady>`: steady-state solutions, without time and time history, see the steady
//!   methods in [`steady`], e.g., [`solve`](Simulation::solve).
//! - `Simulation<Dynamic>`: time-domain simulations, see the dynamic methods in [`dynamic`], e.g.,
//!   [`do_step`](Simulation::do_step). This also covers time-domain simulations with a
//!   quasi-steady wake.
//!
//! The methods that are the same in both modes are defined for any mode in this module.

/// The methods of the simulation in the steady mode
pub mod steady;
/// The methods of the simulation in the dynamic mode
pub mod dynamic;

use stormath::frame::{FramePoint, FrameVector};
use stormath::type_aliases::Float;

use crate::lifting_line::prelude::*;
use crate::common_utils::frames::{Body, World};
use crate::common_utils::simulation_mode::SimulationMode;

use super::simulation_builder::SimulationBuilder;
use super::kinematics::KinematicsTracker;

use crate::error::Error;

#[derive(Debug, Clone)]
/// Struct that contains the data needed to run a lifting line simulation.
///
/// The type parameter is the [simulation mode](crate::common_utils::simulation_mode): the steady
/// solve is only available for `Simulation<Steady>`, and the time steps only for
/// `Simulation<Dynamic>`. See the [module documentation](self).
///
/// # Motion
/// In the dynamic mode, the motion of the body that carries the wings is given once per time
/// step, as a complete [`MotionInput`], with [`set_motion`](Simulation::set_motion) before
/// [`do_step`](Simulation::do_step). The motion applies to the next time step only. If no motion
/// is set before a time step, no motion relative to the reference frame is assumed: the pose and
/// the reference frame velocity are kept. See the [motion module](crate::common_utils::motion) for
/// the definitions.
///
/// In the steady mode, the body is at rest relative to the reference frame, at the pose set with
/// [`set_pose`](Simulation::set_pose), and the reference frame velocity is given to each
/// [`solve`](Simulation::solve).
pub struct Simulation<M: SimulationMode> {
    /// The line force model representing the wings
    pub line_force_model: LineForceModel,
    /// The time history of the simulation: previous pose, wing angles and flow velocities. Only
    /// exists in the dynamic mode.
    pub kinematics: M::DynamicOnly<KinematicsTracker>,
    /// The motion input for the next time step, if set. The pose is already applied to the line
    /// force model, so that the freestream velocity points are at the new pose. Only exists in the
    /// dynamic mode.
    pending_motion: M::DynamicOnly<Option<MotionInput>>,
    /// The current velocity of the reference frame relative to the ground, in world axes. Only
    /// exists in the dynamic mode; a steady solve takes it as an argument.
    reference_frame_velocity: M::DynamicOnly<FrameVector<World>>,
    /// The wake model, either quasi-steady or dynamic
    pub wake_data: WakeData,
    /// Frozen version of the wake, used to compute induced velocities efficiently in the solver
    pub frozen_wake: FrozenWake,
    /// The solver used to find the circulation strength
    pub solver: Solver,
    /// The circulation strength from the previous solution, used as initial solution in the next
    pub previous_circulation_strength: Vec<Float>,
    /// Whether the first solution is completed, i.e., whether the simulation is initialized
    pub first_time_step_completed: bool,
}

impl<M: SimulationMode> Simulation<M> {
    /// Creates a new simulation from a string that describes a `SimulationBuilder` in a JSON
    /// format.
    pub fn new_from_string(
        setup_string: &str,
    ) -> Result<Self, Error> {
        let builder = SimulationBuilder::new_from_string(setup_string)?;

        builder.build()
    }

    /// Creates the simulation from its parts. Used by the [`SimulationBuilder`].
    ///
    /// In the dynamic mode, the time history starts at the pose and the local wing angles of the
    /// line force model, and the reference frame velocity is the initial value. In the steady
    /// mode, these do not exist, and the reference frame velocity is not used.
    pub(crate) fn from_parts(
        line_force_model: LineForceModel,
        reference_frame_velocity: FrameVector<World>,
        wake_data: WakeData,
        frozen_wake: FrozenWake,
        solver: Solver,
        previous_circulation_strength: Vec<Float>,
    ) -> Self {
        let kinematics = M::dynamic_only(|| KinematicsTracker::new(
            line_force_model.pose,
            &line_force_model.local_wing_angles,
        ));

        Self {
            line_force_model,
            kinematics,
            pending_motion: M::dynamic_only(|| None),
            reference_frame_velocity: M::dynamic_only(|| reference_frame_velocity),
            wake_data,
            frozen_wake,
            solver,
            previous_circulation_strength,
            first_time_step_completed: false,
        }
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

    /// Returns the points where the freestream velocity must be specified in order to execute a
    /// [`do_step`](Simulation::do_step) or a [`solve`](Simulation::solve) call.
    ///
    /// The points consist of the ctrl points from the line force model, and all points in the wake,
    /// in the world frame (relative to the reference frame), at the current pose (in the dynamic
    /// mode, at the pose of the pending motion input, if any).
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

    /// Initializes the simulation before the first solution, based on the air velocity at the
    /// control points
    fn initialize(
        &mut self,
        ctrl_points_air_velocity: &[FrameVector<World>],
        time_step: Float,
        motion: &AppliedMotion,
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

        self.first_time_step_completed = true;

        self.line_force_model.reset_dynamic_stall();

        self.previous_circulation_strength = vec![0.0; self.line_force_model.nr_span_lines()];
    }

    /// Finds the circulation strength for the given motion, which is the part of a solution that
    /// is shared by both modes:
    /// - Initialize the simulation, if it is not initialized yet.
    /// - Compute the felt freestream velocity at the control points, in the body frame.
    /// - Update the wake, in the world frame, with the world snapshot of the geometry and the felt
    ///   velocity rotated to world axes.
    /// - Build the frozen wake in the world frame, and rotate it to the body frame.
    /// - Solve for new circulation strength with the updated wake structure, in the body frame,
    ///   and update the wake with the new strength.
    ///
    /// The forces are computed afterwards with [`result_from_solution`](Self::result_from_solution).
    fn solve_circulation(
        &mut self,
        time_step: Float,
        freestream_velocity: &[SpatialVector],
        motion: &AppliedMotion,
    ) -> SolverResult {
        self.line_force_model.set_dynamic_stall_time_step(time_step);

        let nr_ctrl_points = self.line_force_model.nr_span_lines();

        let ctrl_points_air_velocity = FrameVector::<World>::slice_from_raw(
            &freestream_velocity[0..nr_ctrl_points]
        );

        let first_time_step = !self.first_time_step_completed;

        if first_time_step {
            self.initialize(ctrl_points_air_velocity, time_step, motion);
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

        solver_result
    }

    /// Calculates the forces from the solution of [`solve_circulation`](Self::solve_circulation),
    /// in the body frame, with the given flow acceleration at the control points (in body axes),
    /// and updates the state of the dynamic stall models, if any.
    fn result_from_solution(
        &mut self,
        solver_result: &SolverResult,
        ctrl_point_acceleration: &[FrameVector<Body>],
        time: Float,
        motion: &AppliedMotion,
    ) -> SimulationResult {
        let simulation_result = self.line_force_model.calculate_simulation_result(
            solver_result,
            ctrl_point_acceleration,
            time,
            motion,
        );

        // The forces must be calculated before the update, so that they are based on the same
        // state of the dynamic stall models as the solver
        self.line_force_model.update_dynamic_stall_state(&simulation_result.force_input);

        simulation_result
    }

    /// Serialize the current wake as a legacy VTK PolyData buffer, so the wake geometry and
    /// strengths can be obtained in memory (e.g. for visualization in pyvista) without touching the
    /// disk. The `binary` switch selects between the ASCII and BINARY variants of the VTK legacy
    /// format.
    ///
    /// Works for both dynamic and quasi-steady wakes. A dynamic wake is exported as one quad per
    /// panel, while a quasi-steady wake is exported as one polygon per horseshoe vortex. The wake
    /// represents the state at the last completed solution. A quasi-steady wake is empty before
    /// the first solution.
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
    /// completed solution. A quasi-steady wake gives zero induced velocities before the first
    /// solution.
    pub fn induced_velocities(
        &self,
        points: &[SpatialVector],
    ) -> Vec<SpatialVector> {
        self.wake_data.induced_velocities(points)
    }
}
