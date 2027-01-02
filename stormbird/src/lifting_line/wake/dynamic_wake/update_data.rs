// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use super::*;

use crate::line_force_model::LineForceModel;
use crate::common_utils::frames::World;
use crate::common_utils::motion::AppliedMotion;

use stormath::frame::FrameVector;

/// This code block contains the logic to update the wake structure
impl DynamicWake {
    /// Function that updates the wake data before the solver executes a new time step. The main job
    /// is to ensure that geometry of the wake and the strength behind the first panels is correct.
    ///
    /// # Steps that are performed in this function
    /// Since the last time step, the line force model might have moved, and the wake points have
    /// streamed downstream. That means that the following must happen:
    /// - Synchronize the geometry for the first points in the wake to the geometry of the line
    ///   force model.
    /// - Stream the old wake points downstream.
    /// - Shift the strength of the panels downstream.
    /// - Move a symmetry plane that follows the body to the pose of the line force model.
    ///
    /// # Arguments
    /// * `time_step` - The current value of the time step
    /// * `line_force_model` - The line force model that the wake is based on
    /// * `felt_ctrl_points_velocity` - The felt freestream velocity at the ctrl points of the line
    ///   force model in the current time step, rotated to world axes
    /// * `motion` - The motion of the body in the current time step
    pub fn update_before_solving(
        &mut self,
        time_step: Float,
        line_force_model: &LineForceModel,
        felt_ctrl_points_velocity: &[FrameVector<World>],
        motion: &AppliedMotion,
    ) {
        self.symmetry.update_pose(&line_force_model.pose);

        self.update_wake_points_before_solving(
            time_step,
            line_force_model,
            felt_ctrl_points_velocity,
            motion,
        );

        self.update_panel_data();
        self.stream_strength_values_downstream();
    }

    /// Sets the freestream part of the velocity that the wake points are moved with, i.e., the air
    /// velocity relative to the reference frame at each wake point.
    ///
    /// Must be called *before* the points are moved in
    /// [`update_before_solving`](DynamicWake::update_before_solving), with the velocity sampled at
    /// the current positions of the points (as returned by the simulation before the time step),
    /// so that each velocity moves the point it was sampled at. The induced part, from the end of
    /// the previous time step, is kept.
    ///
    /// # Argument
    /// * `wake_points_freestream` - the freestream velocity at each wake point
    pub fn set_freestream_velocity_at_points(&mut self, wake_points_freestream: &[SpatialVector]) {
        let nr_points = self.points.len();

        self.freestream_velocity_at_points[..nr_points]
            .copy_from_slice(&wake_points_freestream[..nr_points]);
    }

    /// Update the strength of the wake based on the final solution at a time step, and compute the
    /// induced velocities at the wake points, which are used to move the points in the next time
    /// step, together with the freestream velocity set with
    /// [`set_freestream_velocity_at_points`](DynamicWake::set_freestream_velocity_at_points).
    pub fn update_after_solving(
        &mut self,
        new_circulation_strength: &[Float],
    ) {
        self.update_wing_strength(new_circulation_strength);

        // With the steady state strength update, the solver treats each streamwise row as one
        // unknown, so all the panels in the row get the new strength. This keeps the stored wake
        // consistent with the solution, for the induced velocities at the wake points below, and
        // for the post-processing of the wake after the time step.
        if self.settings.steady_state_strength_update {
            self.stream_strength_values_downstream();
        }

        self.update_induced_velocity_at_points();

        self.number_of_time_steps_completed += 1;
    }

    /// Update the wake points by streaming them downstream.
    ///
    /// The first and second "rows" - meaning the wing geometries and the first row of wake points -
    /// are treated as special cases. The rest are moved based on the euler method
    ///
    /// The felt velocity at the ctrl points is in world axes. The motion is used to find the felt
    /// velocity from the stored velocities at the wake points.
    pub fn update_wake_points_before_solving(
        &mut self,
        time_step: Float,
        line_force_model: &LineForceModel,
        felt_ctrl_points_velocity: &[FrameVector<World>],
        motion: &AppliedMotion,
    ) {
        self.synchronize_first_points_to_wing_geometry(line_force_model);

        self.stream_free_wake_points_based_on_stored_velocity(time_step);

        self.move_first_free_wake_points(line_force_model, felt_ctrl_points_velocity, motion);

        self.move_last_wake_points();
    }

    /// Takes a line force model as input, that might have a different position and orientation
    /// than the previous time step, and updates the first points in the wake to match the new
    /// geometry.
    ///
    /// # Argument
    /// * `line_force_model` - The line force model that the wake is based on
    pub fn synchronize_first_points_to_wing_geometry(
        &mut self,
        line_force_model: &LineForceModel
    ) {
        let nr_span_points = line_force_model.world_geometry.span_points.len();

        for i in 0..nr_span_points {
            self.points[i] = line_force_model.world_geometry.span_points[i].raw();
        }
    }

    /// Recalculates the panel data based on the current geometry of the wake.
    pub fn update_panel_data(&mut self) {
        for i in 0..self.indices.nr_panels() {
            let panel_points = self.panel_points(i);

            self.panels_as_edges[i] = PanelEdges::new(panel_points);

            self.panels_as_point_doublets.set(
                i,
                panel_points,
                self.settings.far_field_ratio,
                self.panels_viscous_core_length[i]
            );
        }
    }

    /// Computes the induced part of the velocity at the wake points, at their current positions.
    ///
    /// The induced velocity is only computed at the points in
    /// [`WakeSettings::points_with_induced_velocities`], which are the points where the induced
    /// velocity is used, and is zero at the other points. The induced velocities are first included
    /// at the end of the fourth time step, so that they are used to move the wake points from the
    /// fifth time step.
    ///
    /// The [`shape_damping_factor`](WakeSettings::shape_damping_factor), \\( d \\), damps the
    /// changes in the stored induced velocity from one time step to the next:
    /// \\( \mathbf{u}\_{i} = d \, \mathbf{u}\_{i, old} + (1 - d) \, \mathbf{u}\_{i, new} \\),
    /// where \\( \mathbf{u}\_{i, old} \\) is the stored value at the same point index, i.e., at the
    /// same distance behind the wing. Only the movement of the wake from the induced velocities is
    /// damped; the freestream and the motion of the wing are used directly. The damping does not
    /// change a converged wake shape.
    pub fn update_induced_velocity_at_points(&mut self) {
        let range = self.settings.points_with_induced_velocities.clone();

        if range.is_empty() || !self.has_completed_initial_time_steps() {
            for velocity in self.induced_velocity_at_points.iter_mut() {
                *velocity = SpatialVector::default();
            }

            return;
        }

        let u_i_calc: Vec<SpatialVector> = self.induced_velocities(&self.points[range.clone()]);

        let damping_factor = self.settings.shape_damping_factor;

        for (stored, &new) in self.induced_velocity_at_points[range].iter_mut().zip(u_i_calc.iter()) {
            *stored = if damping_factor > 0.0 {
                damping_factor * *stored + (1.0 - damping_factor) * new
            } else {
                new
            };
        }
    }

    /// Returns true when the first three time steps are completed. Before that, the wake is still
    /// short and close to its initial shape, so the induced velocities at the wake points are not
    /// computed, and the [`ActualVelocity`](FirstWakePointsDirection::ActualVelocity) direction of
    /// the first free wake points uses the freestream instead of the velocities at the wake points.
    pub fn has_completed_initial_time_steps(&self) -> bool {
        self.number_of_time_steps_completed > 2
    }

    /// Update the strength of the wake panels closest to the wing geometry.
    ///
    /// This is the same as updating the circulation strength on the first panels in the wake.
    pub fn update_wing_strength(&mut self, new_circulation_strength: &[Float]) {
        self.strengths[..new_circulation_strength.len()].copy_from_slice(new_circulation_strength);
    }

    fn first_free_wake_points_direction_chord(
        &self,
        line_force_model: &LineForceModel,
    ) -> Vec<SpatialVector> {
        line_force_model.world_geometry.chord_vectors_at_span_points
            .iter()
            .map(|v| v.normalize().raw())
            .collect()
    }

    /// Converts velocities at the ctrl points, in world axes, to normalized directions at the span
    /// points, after removing the velocity component along the span lines.
    fn span_point_directions_from_ctrl_point_velocities(
        &self,
        line_force_model: &LineForceModel,
        ctrl_points_velocity: &[FrameVector<World>]
    ) -> Vec<SpatialVector> {
        let ctrl_points_velocity = line_force_model.world_geometry.remove_span_velocity(
            ctrl_points_velocity
        );
    
        line_force_model.span_point_values_from_ctrl_point_values(
            FrameVector::slice_as_raw(&ctrl_points_velocity),
            false
        )
            .iter()
            .map(|v| v.normalize())
            .collect()
    }

    /// Calculates the direction of the first wake points from the average velocity along the first
    /// wake panels, i.e., the stored velocity at the wings and at the first free wake points. The
    /// parts come from the same times as when the wake points are moved: the freestream part is
    /// the input of the current time step, sampled at the points before they are moved, and the
    /// induced part is from the end of the previous time step. The stored velocities are relative
    /// to the reference frame, so the reference frame velocity of the current time step is added
    /// to get the air velocity relative to the ground, and the felt velocity is found from it with
    /// the motion of the current time step.
    fn first_free_wake_points_direction_actual_velocity(
        &self,
        line_force_model: &LineForceModel,
        motion: &AppliedMotion,
    ) -> Vec<SpatialVector> {
        let nr_span_points = self.indices.nr_points_along_span;

        // Uses the average velocity of the value at the line force model itself, and the next in 
        // the wake. This is thought to be the most representative value
        let span_points_air_velocity: Vec<FrameVector<World>> = (0..nr_span_points).map(|i| {
            FrameVector::from_raw(
                0.5 * (self.velocity_at_point(i) + self.velocity_at_point(nr_span_points + i))
            ) + motion.reference_frame_velocity
        }).collect();

        // The felt velocity is computed in the body frame, and rotated to world axes, as the wake
        // is in the world frame
        let felt_span_points_velocity = line_force_model.pose.apply_vectors(
            &line_force_model.felt_span_points_freestream_velocity(
                &span_points_air_velocity,
                motion,
            )
        );

        line_force_model.remove_span_velocity_at_span_points(
            FrameVector::slice_as_raw(&felt_span_points_velocity)
        )
            .iter()
            .map(|v| v.normalize())
            .collect()
    }

    /// Calculates the direction of the first panels behind the line force models. The values 
    /// depends on the settings values for the `first_wake_points_direction`
    fn first_free_wake_points_direction(
        &self,
        line_force_model: &LineForceModel,
        felt_ctrl_points_velocity: &[FrameVector<World>],
        motion: &AppliedMotion,
    ) -> Vec<SpatialVector> {
        // Calculate the directions depending on what settings is used
        match self.settings.first_wake_points_direction {
            // Follow the chord direction
            FirstWakePointsDirection::Chord => {
                self.first_free_wake_points_direction_chord(line_force_model)
            },
            // Follow the freestream direction
            FirstWakePointsDirection::Freestream => {
                self.span_point_directions_from_ctrl_point_velocities(
                    line_force_model,
                    felt_ctrl_points_velocity
                )
            },
            // Follow the freestream + induced velocity
            FirstWakePointsDirection::ActualVelocity => {
                if self.has_completed_initial_time_steps() {
                    self.first_free_wake_points_direction_actual_velocity(line_force_model, motion)
                } else {
                    self.span_point_directions_from_ctrl_point_velocities(
                        line_force_model,
                        felt_ctrl_points_velocity
                    )
                }
            }
        }
    }

    /// Moves the first wake points after the wing geometry itself.
    ///
    /// In general, the principle is that the first free wake points are moved from the wing
    /// geometry and then *either* in the direction of the chord vector or the velocity vector.
    fn move_first_free_wake_points(
        &mut self,
        line_force_model: &LineForceModel,
        felt_ctrl_points_velocity: &[FrameVector<World>],
        motion: &AppliedMotion,
    ) {
        let direction_vectors = self.first_free_wake_points_direction(
            line_force_model, 
            felt_ctrl_points_velocity,
            motion,
        );

        let first_panel_length = self.representative_chord_length * self.settings.first_panel_relative_length;

        let nr_points_along_span = self.indices.nr_points_along_span;

        for (i, &direction) in direction_vectors.iter().enumerate().take(nr_points_along_span) {
            self.points[i + nr_points_along_span] = self.points[i] + direction * first_panel_length;
        }
    }

    /// Moves the last points in the wake.
    ///
    /// The length of the last panel is determined based on the `last_panel_relative_length`
    /// parameter in the settings, plus the representative chord length. The direction of the last 
    /// panel is taken to be the same as the direction between the previous two points in the wake.
    pub fn move_last_wake_points(&mut self) {
        let nr_points_along_span = self.indices.nr_points_along_span;

        let start_index_last = self.points.len() - nr_points_along_span;
        let start_index_previous = start_index_last - nr_points_along_span;
        let start_index_second_previous = start_index_previous - nr_points_along_span;

        let last_panel_length = self.settings.last_panel_relative_length * self.representative_chord_length;

        for i in 0..nr_points_along_span {
            let previous_point = self.points[start_index_previous + i];
            let second_previous_point = self.points[start_index_second_previous + i];

            let change_direction = (previous_point - second_previous_point).normalize();

            self.points[start_index_last + i] = previous_point + last_panel_length * change_direction;
        }
    }

    /// Stream all free wake points based on the Euler method, with the stored velocity at the
    /// points. The stored induced velocity is only included at the
    /// [`points_moved_with_induced_velocities`](WakeSettings::points_moved_with_induced_velocities),
    /// so that the induced velocities that are only computed for the
    /// [`ActualVelocity`](FirstWakePointsDirection::ActualVelocity) direction do not move the
    /// points. The shape damping is in the stored induced velocity, see
    /// [`update_induced_velocity_at_points`](DynamicWake::update_induced_velocity_at_points).
    fn stream_free_wake_points_based_on_stored_velocity(&mut self, time_step: Float) {
        let moved_with_induced_velocities = self.settings.points_moved_with_induced_velocities.clone();

        for i_stream in (2..self.indices.nr_points_per_line_element).rev() {
            for i_span in 0..self.indices.nr_points_along_span {
                let previous_flat_index = self.indices.point_index(i_stream - 1, i_span);
                let current_flat_index  = self.indices.point_index(i_stream, i_span);

                let velocity = if moved_with_induced_velocities.contains(&previous_flat_index) {
                    self.velocity_at_point(previous_flat_index)
                } else {
                    self.freestream_velocity_at_points[previous_flat_index]
                };

                self.points[current_flat_index] = self.points[previous_flat_index] +
                    time_step * velocity;
            }
        }
    }

    /// Shifts the strength of the panels downstream.
    pub fn stream_strength_values_downstream(&mut self) {
        if self.settings.steady_state_strength_update {
            for i_span in 0..self.indices.nr_panels_along_span {
                let previous_index = self.indices.panel_index(0, i_span);
                let previous_strength = self.strengths[previous_index];
                
                for i_stream in 1..self.indices.nr_panels_per_line_element {
                    let current_index  = self.indices.panel_index(i_stream, i_span);
                    
                    self.strengths[current_index] = previous_strength;
                }
            }
        } else {
            for i_stream in (1..self.indices.nr_panels_per_line_element).rev() {
                for i_span in 0..self.indices.nr_panels_along_span {
                    let current_index  = self.indices.panel_index(i_stream, i_span);
                    let previous_index = self.indices.panel_index(i_stream - 1, i_span);
    
                    self.strengths[current_index] = self.strengths[previous_index];
                }
            }
        }
        
        
    }
}
