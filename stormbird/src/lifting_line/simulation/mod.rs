// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! An interface for running simulations using the lifting line models.
//!
//! The simulation has a [simulation mode](crate::common_utils::simulation_mode), chosen when it is
//! built, e.g., `builder.build::<Steady>()`:
//!
//! - `Simulation<Steady>`: steady-state solutions, without time and time history, see the steady
//!   methods in [`steady`], e.g., [`solve`](Simulation::solve). Only the quasi-steady wake can be
//!   used.
//! - `Simulation<Dynamic>`: time-domain simulations, see the dynamic methods in [`dynamic`], e.g.,
//!   [`do_step`](Simulation::do_step). Both the quasi-steady and the dynamic wake can be used.
//!
//! All the state that only a time-domain simulation needs, e.g., the time history and the
//! solution of the previous time step, is in [`DynamicState`], which only exists in the dynamic
//! mode.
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

pub use dynamic::DynamicState;

use crate::error::Error;
use crate::section_models::dynamic_stall::DynamicStallState;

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
    /// The wake model: a [`QuasiSteadyWake`] in the steady mode, and a [`WakeData`] (quasi-steady
    /// or dynamic) in the dynamic mode
    pub wake_data: M::LiftingLineWake,
    /// Frozen version of the wake, used to compute induced velocities efficiently in the solver.
    /// Rebuilt from the wake model in each solution.
    pub frozen_wake: FrozenWake,
    /// The solver used to find the circulation strength
    pub solver: Solver,
    /// The state that only exists in the dynamic mode: the time history, the motion input of the
    /// next time step, and the solution of the previous time step. See [`DynamicState`].
    pub dynamic_state: M::DynamicOnly<DynamicState>,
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
    /// In the dynamic mode, the dynamic state is created from the line force model and the initial
    /// reference frame velocity, see [`DynamicState::new`]. In the steady mode, it does not exist,
    /// and the reference frame velocity is not used.
    pub(crate) fn from_parts(
        line_force_model: LineForceModel,
        reference_frame_velocity: FrameVector<World>,
        wake_data: M::LiftingLineWake,
        frozen_wake: FrozenWake,
        solver: Solver,
    ) -> Self {
        let dynamic_state = M::dynamic_only(|| DynamicState::new(
            &line_force_model,
            reference_frame_velocity,
        ));

        Self {
            line_force_model,
            wake_data,
            frozen_wake,
            solver,
            dynamic_state,
        }
    }

    /// Returns the points where the freestream velocity must be specified in order to execute a
    /// [`do_step`](Simulation::do_step) or a [`solve`](Simulation::solve) call.
    ///
    /// The points consist of the ctrl points from the line force model, and, for a dynamic wake,
    /// all points in the wake, in the world frame (relative to the reference frame), at the current
    /// pose (in the dynamic mode, at the pose of the pending motion input, if any). In the steady
    /// mode, the points are only the ctrl points.
    pub fn get_freestream_velocity_points(&self) -> Vec<SpatialVector> {
        let wake_points = self.wake_data.freestream_velocity_points();

        let mut points = Vec::with_capacity(self.line_force_model.nr_span_lines() + wake_points.len());

        points.extend(FramePoint::slice_as_raw(&self.line_force_model.world_geometry.ctrl_points).to_vec());
        points.extend_from_slice(wake_points);

        points
    }

    /// The air velocity at the control points, from the freestream velocity at the points of
    /// [`get_freestream_velocity_points`](Simulation::get_freestream_velocity_points)
    fn ctrl_points_air_velocity<'a>(
        &self,
        freestream_velocity: &'a [SpatialVector],
    ) -> &'a [FrameVector<World>] {
        FrameVector::<World>::slice_from_raw(
            &freestream_velocity[0..self.line_force_model.nr_span_lines()]
        )
    }

    /// Solves for the circulation strength with the frozen wake, which is the part of a solution
    /// that is shared by both modes. The frozen wake must be built from the wake model, in the
    /// world frame, before the call, and the wake model is updated with the new strength by the
    /// caller.
    ///
    /// The frozen wake is rotated to the body frame, as the solvers work in the body frame.
    ///
    /// # Arguments
    /// - `felt_ctrl_points_freestream`: the felt freestream velocity at the control points, in the
    ///   body frame
    /// - `initial_solution`: the initial solution of the iterative solver
    /// - `dynamic_stall`: the state of the dynamic stall models, in the dynamic mode. `None` gives
    ///   the static values, as in the steady mode.
    fn solve_with_frozen_wake(
        &mut self,
        felt_ctrl_points_freestream: &[FrameVector<Body>],
        initial_solution: &[Float],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> SolverResult {
        let pose = self.line_force_model.pose;

        self.frozen_wake.rotate_to_body_axes(&pose.inverse().rotation_matrix());

        match &self.solver {
            Solver::Iterative(solver) => solver.solve(
                &self.line_force_model,
                felt_ctrl_points_freestream,
                &mut self.frozen_wake,
                initial_solution,
                dynamic_stall,
            ),
            Solver::Linearized(solver) => solver.solve(
                &self.line_force_model,
                felt_ctrl_points_freestream,
                &mut self.frozen_wake,
                dynamic_stall,
            ),
        }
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

    /// Replaces the symmetry condition of the wake, e.g., to give a new symmetry plane before each
    /// time step when the plane changes during a simulation, such as the ground below a body that
    /// moves over changing terrain. The condition replaces the old one completely: a plane in the
    /// world frame stops a plane that followed the body, and
    /// [`NoSymmetry`](SymmetryCondition::NoSymmetry) removes the plane.
    ///
    /// The plane is placed at the current pose of the line force model (in the dynamic mode, the
    /// pose of the pending motion input, if any), and is used from the next solution or time step.
    /// It is also used by [`induced_velocities`](Simulation::induced_velocities) from now on,
    /// together with the wake from the last solution.
    ///
    /// The motion is not checked against the plane, i.e., it is up to the user that the wings and
    /// the wake are on one side of the plane.
    ///
    /// # Errors
    /// If the plane of the condition is not valid, see [`SymmetryPlane::new`]. The old condition is
    /// then kept.
    pub fn set_symmetry_condition(&mut self, condition: SymmetryCondition) -> Result<(), Error> {
        self.wake_data.set_symmetry_condition(condition, &self.line_force_model.pose)
    }

    /// The symmetry condition of the wake, as given in the settings or with
    /// [`set_symmetry_condition`](Simulation::set_symmetry_condition)
    pub fn symmetry_condition(&self) -> SymmetryCondition {
        self.wake_data.symmetry().condition()
    }

    /// The symmetry plane in the world frame, i.e., relative to the reference frame, or `None` if
    /// there is no symmetry. A plane that follows the body is at the pose of the last solution, or
    /// at the pose when the condition was set, if that is later.
    pub fn symmetry_plane(&self) -> Option<SymmetryPlane> {
        self.wake_data.symmetry().plane().copied()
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
