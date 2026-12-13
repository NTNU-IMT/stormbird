// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the lifting line simulation in the steady mode, i.e., for
//! `Simulation<Steady>`: solutions of steady-state conditions, without time and time history.

use stormath::frame::{FramePoint, FrameVector};

use crate::lifting_line::prelude::*;
use crate::common_utils::frames::World;
use crate::common_utils::simulation_mode::Steady;

use super::Simulation;

impl Simulation<Steady> {
    /// Sets the pose of the body, which is used by the following solutions. The pose is applied
    /// at once, so the freestream velocity points follow it.
    pub fn set_pose(&mut self, pose: PoseInput) {
        self.line_force_model.set_pose(pose.pose());
    }

    /// Solves for a steady-state condition: the body is at rest relative to the reference frame,
    /// at the current pose (see [`set_pose`](Simulation::set_pose)), and moves with the given
    /// reference frame velocity, and the flow acceleration is zero.
    ///
    /// A steady simulation has no time history: the quasi-steady wake is rebuilt for the current
    /// state, the solver starts without the solution of an earlier call, and dynamic stall is not
    /// used (the dynamic stall models of the line force model, if any, give the static values). The same input therefore gives the same result. The time of the result is zero.
    ///
    /// # Arguments
    /// - `freestream_velocity`: the air velocity relative to the ground (the true wind), in world
    ///   axes, at the points returned by
    ///   [`get_freestream_velocity_points`](Simulation::get_freestream_velocity_points), i.e., the
    ///   control points
    /// - `reference_frame_velocity`: the velocity of the reference frame, i.e., of the body,
    ///   relative to the ground, in world axes
    pub fn solve(
        &mut self,
        freestream_velocity: &[SpatialVector],
        reference_frame_velocity: FrameVector<World>,
    ) -> SimulationResult {
        let motion = AppliedMotion::at_rest(
            self.line_force_model.pose,
            self.line_force_model.rotation_type,
            reference_frame_velocity,
            self.line_force_model.nr_wings(),
        );

        let felt_ctrl_points_freestream = self.line_force_model.felt_ctrl_points_freestream_velocity(
            self.ctrl_points_air_velocity(freestream_velocity),
            &motion,
        );

        // The wakes are in the world frame
        let felt_ctrl_points_freestream_world = self.line_force_model.pose
            .apply_vectors(&felt_ctrl_points_freestream);

        self.wake_data.update_geometry(&self.line_force_model, &felt_ctrl_points_freestream_world);

        self.frozen_wake.update_from_quasi_steady_wake(
            FramePoint::slice_as_raw(&self.line_force_model.world_geometry.ctrl_points),
            &self.wake_data,
        );

        let initial_solution = vec![0.0; self.line_force_model.nr_span_lines()];

        // A steady simulation has no state of the dynamic stall models, so the static values are
        // used
        let solver_result = self.solve_with_frozen_wake(
            &felt_ctrl_points_freestream,
            &initial_solution,
            None,
        );

        self.wake_data.update_strengths(&solver_result.circulation_strength);

        let ctrl_point_acceleration = vec![FrameVector::zero(); self.line_force_model.nr_span_lines()];

        self.line_force_model.calculate_simulation_result(
            &solver_result,
            &ctrl_point_acceleration,
            0.0,
            &motion,
            None,
        )
    }
}
