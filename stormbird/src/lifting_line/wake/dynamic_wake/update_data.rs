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

        self.update_total_velocity_at_points();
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

        if self.settings.shape_damping_factor > 0.0 {
            self.move_first_free_wake_points_with_damping(line_force_model, felt_ctrl_points_velocity, motion);
        } else {
            self.move_first_free_wake_points_no_damping(line_force_model, felt_ctrl_points_velocity, motion);
        }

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
            let (stream_index, span_index) = self.indices.reverse_panel_index(i);

            let panel_points = self.panel_points(stream_index, span_index);

            self.panels_as_edges[i] = PanelEdges::new(panel_points);

            self.panels_as_point_doublets.set(
                i,
                panel_points,
                self.potential_theory_settings.far_field_ratio,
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
    pub fn update_induced_velocity_at_points(&mut self) {
        for velocity in self.induced_velocity_at_points.iter_mut() {
            *velocity = SpatialVector::default();
        }

        let range = self.settings.points_with_induced_velocities.clone();

        if !range.is_empty() && self.number_of_time_steps_completed > 2 {
            let u_i_calc: Vec<SpatialVector> = self.induced_velocities(&self.points[range.clone()]);

            self.induced_velocity_at_points[range].copy_from_slice(&u_i_calc);
        }

        self.update_total_velocity_at_points();
    }

    /// The velocity at the wake points is the sum of the freestream and the induced parts
    fn update_total_velocity_at_points(&mut self) {
        for ((velocity, freestream), induced) in self.velocity_at_points.iter_mut()
            .zip(&self.freestream_velocity_at_points)
            .zip(&self.induced_velocity_at_points)
        {
            *velocity = *freestream + *induced;
        }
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


    fn first_free_wake_points_direction_freestream(
        &self,
        line_force_model: &LineForceModel,
        felt_ctrl_points_velocity: &[FrameVector<World>]
    ) -> Vec<SpatialVector> {
        self.span_point_directions_from_ctrl_point_velocities(
            line_force_model, 
            felt_ctrl_points_velocity
        )
    }

    /// Calculates the direction of the first wake points from the average velocity along the first
    /// wake panels, as stored from the previous time step. The stored velocities are relative to
    /// the reference frame, so the reference frame velocity is added to get the air velocity
    /// relative to the ground, and the felt velocity is found from it.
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
                0.5 * (self.velocity_at_points[i] + self.velocity_at_points[nr_span_points + i])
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
                self.first_free_wake_points_direction_freestream(
                    line_force_model,
                    felt_ctrl_points_velocity
                )
            },
            // Follow the freestream + induced velocity
            FirstWakePointsDirection::ActualVelocity => {
                if self.number_of_time_steps_completed > 2 {
                    self.first_free_wake_points_direction_actual_velocity(line_force_model, motion)
                } else {
                    self.first_free_wake_points_direction_freestream(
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
    fn move_first_free_wake_points_no_damping(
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
            let estimated_new_wake_point = self.points[i] + direction * first_panel_length;

            self.points[i + self.indices.nr_points_along_span] = estimated_new_wake_point;
        }
    }

    /// Moves the first wake points after the wing geometry itself.
    ///
    /// In general, the principle is that the first free wake points are moved from the wing
    /// geometry and then *either* in the direction of the chord vector or the velocity vector.
    fn move_first_free_wake_points_with_damping(
        &mut self,
        line_force_model: &LineForceModel,
        felt_ctrl_points_velocity: &[FrameVector<World>],
        motion: &AppliedMotion,
    ) {
        let old_start_index = self.indices.nr_points_along_span;
        let old_end_index   = 2 * self.indices.nr_points_along_span;

        let old_wake_points = self.points[old_start_index..old_end_index].to_vec();

        let direction_vectors = self.first_free_wake_points_direction(
            line_force_model, 
            felt_ctrl_points_velocity,
            motion,
        );

        let first_panel_length = self.representative_chord_length * self.settings.first_panel_relative_length;

        let nr_points_along_span = self.indices.nr_points_along_span;

        for (i, &direction) in direction_vectors.iter().enumerate().take(nr_points_along_span) {
            let estimated_new_wake_point = self.points[i] + direction * first_panel_length;

            self.points[i + self.indices.nr_points_along_span] =
                old_wake_points[i] * self.settings.shape_damping_factor +
                estimated_new_wake_point * (1.0 - self.settings.shape_damping_factor);
        }
    }

    /// Moves the last points in the wake.
    ///
    /// The length of the last panel is determined based on the `last_panel_relative_length`
    /// parameter in the settings, plus the representative chord length. The direction of the last 
    /// panel is taken to be the same as the direction between the previous two points in the wake.
    pub fn move_last_wake_points(&mut self) {
        let nr_points = self.points.len();
        let nr_points_along_span = self.indices.nr_points_along_span;

        let start_index_last = nr_points - nr_points_along_span;
        let start_index_previous = start_index_last - nr_points_along_span;

        let change_directions: Vec<SpatialVector> = (0..self.indices.nr_points_along_span).map(|i| {
            let previous_point        = self.points[start_index_previous + i];
            let second_previous_point = self.points[start_index_previous - nr_points_along_span + i];

            (previous_point - second_previous_point).normalize()
        }).collect();

        let nr_points_along_span = self.indices.nr_points_along_span;

        for (i, &change_direction) in change_directions.iter().enumerate().take(nr_points_along_span) {
            let change_vector = self.settings.last_panel_relative_length * self.representative_chord_length * change_direction;

            self.points[start_index_last + i] = self.points[start_index_previous + i] + change_vector;
        }
    }

    /// Stream all free wake points based on the Euler method.
    fn stream_free_wake_points_based_on_stored_velocity(&mut self, time_step: Float) {
        for i_stream in (2..self.indices.nr_points_per_line_element).rev() {
            for i_span in 0..self.indices.nr_points_along_span {
                let previous_flat_index = self.indices.point_index(i_stream - 1, i_span);
                let current_flat_index  = self.indices.point_index(i_stream, i_span);

                let previous_wake_point = self.points[previous_flat_index];
                let previous_velocity = self.velocity_at_points[previous_flat_index];

                let integrated_point = previous_wake_point + time_step * previous_velocity;

                if self.settings.shape_damping_factor > 0.0 {
                    let current_wake_point = self.points[current_flat_index];

                    self.points[current_flat_index] = current_wake_point * self.settings.shape_damping_factor +
                        integrated_point * (1.0 - self.settings.shape_damping_factor);
                } else {
                    self.points[current_flat_index] = integrated_point;
                }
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
