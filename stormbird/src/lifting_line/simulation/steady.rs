// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the lifting line simulation in the steady mode, i.e., for
//! `Simulation<Steady>`: solutions of steady-state conditions, without time and time history.

use stormath::frame::FrameVector;
use stormath::type_aliases::Float;

use crate::lifting_line::prelude::*;
use crate::common_utils::frames::World;
use crate::common_utils::simulation_mode::Steady;

use super::Simulation;

impl Simulation<Steady> {
    /// The time step used to move a dynamic wake in a steady solve.
    ///
    /// **Temporary**: a steady solve does not have a time step, but the update of the dynamic
    /// wake still uses one, until the steady-state update of the dynamic wake is in place.
    const STEADY_STATE_TIME_STEP: Float = 1.0;

    /// Sets the pose of the body, which is used by the following solutions. The pose is applied
    /// at once, so the freestream velocity points follow it.
    pub fn set_pose(&mut self, pose: PoseInput) {
        self.line_force_model.set_pose(pose.pose());
    }

    /// Solves for a steady-state condition: the body is at rest relative to the reference frame,
    /// at the current pose (see [`set_pose`](Simulation::set_pose)), and moves with the given
    /// reference frame velocity, and the flow acceleration is zero.
    ///
    /// A steady simulation has no time history. The rest of the state is updated as in a time
    /// step, e.g., the wake and the dynamic stall models, if any. The time of the result is zero.
    ///
    /// # Arguments
    /// - `freestream_velocity`: the air velocity relative to the ground (the true wind), in world
    ///   axes, at the points returned by
    ///   [`get_freestream_velocity_points`](Simulation::get_freestream_velocity_points)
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

        let solver_result = self.solve_circulation(
            Self::STEADY_STATE_TIME_STEP,
            freestream_velocity,
            &motion,
        );

        let ctrl_point_acceleration = vec![FrameVector::zero(); self.line_force_model.nr_span_lines()];

        self.result_from_solution(&solver_result, &ctrl_point_acceleration, 0.0, &motion)
    }
}
