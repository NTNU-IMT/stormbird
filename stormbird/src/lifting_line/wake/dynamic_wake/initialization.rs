// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use stormath::frame::FrameVector;
use super::*;

use crate::line_force_model::LineForceModel;
use crate::common_utils::motion::AppliedMotion;
use crate::common_utils::frames::World;

impl DynamicWake {
    /// Function to initialize shape and strength of the wake, where the length is determined based
    /// on the input velocity and time step. This can be used at the beginning of a simulation, and
    /// when it is restarted.
    ///
    /// The wake is built with artificial time steps, with the wake building velocity and no
    /// induced velocities, so that the initial shape does not depend on the shape damping or on
    /// the points from before the initialization. The strengths, the velocities at the points and
    /// the number of completed time steps are reset, so that the wake behaves as a new wake after
    /// the initialization, also when it is restarted.
    ///
    /// # Arguments
    /// * `line_force_model` - The line force model that the wake is based on
    /// * `wake_building_velocity` - The velocity that the wake points are moved with, relative to
    ///   the wing, which is held fixed in the artificial time steps. For a wing that is already
    ///   moving, this is the felt velocity, i.e., the air velocity minus the velocity of the wing.
    ///   It is only used in the initialization: the velocity at the points is replaced by the
    ///   freestream at the points in the following time steps, see
    ///   [`set_freestream_velocity_at_points`](DynamicWake::set_freestream_velocity_at_points)
    /// * `felt_ctrl_points_velocity` - The felt velocity at the ctrl points, in world axes, used for
    ///   the direction of the first wake panels
    /// * `time_step` - The time step that the wake points are moved with
    /// * `motion` - The motion of the body
    pub fn initialize_with_velocity_and_time_step(
        &mut self, 
        line_force_model: &LineForceModel, 
        wake_building_velocity: SpatialVector, 
        felt_ctrl_points_velocity: &[FrameVector<World>],
        time_step: Float,
        motion: &AppliedMotion,
    ) {
        let nr_panels = self.indices.nr_panels();
        
        self.strengths = vec![0.0; nr_panels];

        self.freestream_velocity_at_points = vec![wake_building_velocity; self.points.len()];
        self.induced_velocity_at_points = vec![SpatialVector::default(); self.points.len()];

        self.number_of_time_steps_completed = 0;

        self.synchronize_first_points_to_wing_geometry(line_force_model);

        let nr_initial_time_steps = self.indices.nr_points_per_line_element;

        for _ in 0..nr_initial_time_steps {
            self.update_wake_points_before_solving(
                time_step,
                line_force_model,
                felt_ctrl_points_velocity,
                motion,
            );
        }

        self.update_panel_data();
    }


    /// Simple initialization based only on the chord length of the line force model. This avoids 
    /// having to specify a velocity and time step to create the wake.
    pub fn initialize_based_on_chord_length(
        &mut self, 
        line_force_model: &LineForceModel, 
        relative_length_factor: Float,
    ) {
        let nr_panels_per_line_element = self.indices.nr_panels_per_line_element;

        // The mean chord direction, with the chord vectors of the line elements weighted with
        // their line lengths, the same as in LineForceModel::average_chord_length
        let mut chord_vector_sum = SpatialVector::default();
        let mut total_length = 0.0;

        for (chord_vector, span_line) in line_force_model.world_geometry.chord_vectors.iter()
            .zip(&line_force_model.world_geometry.span_lines)
        {
            let line_length = span_line.length();

            chord_vector_sum += chord_vector.raw() * line_length;
            total_length += line_length;
        }

        let average_chord_vector = chord_vector_sum / total_length;

        let wake_length = relative_length_factor * line_force_model.average_chord_length();

        let time_step = 1.0;
        // The wake is built along the chord direction, with one panel length per time step
        let wake_building_velocity = (wake_length / nr_panels_per_line_element as Float) *
            average_chord_vector.normalize();

        let felt_ctrl_points_velocity = vec![
            FrameVector::<World>::from_raw(wake_building_velocity);
            line_force_model.nr_span_lines()
        ];

        let motion = AppliedMotion::at_rest(
            line_force_model.pose,
            line_force_model.rotation_type,
            Default::default(),
            line_force_model.nr_wings(),
        );

        self.initialize_with_velocity_and_time_step(
            line_force_model, 
            wake_building_velocity, 
            &felt_ctrl_points_velocity,
            time_step,
            &motion,
        );

    }
}