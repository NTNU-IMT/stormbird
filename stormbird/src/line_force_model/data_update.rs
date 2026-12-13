// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


//! Implementation block for all the methods that update the state of the line force model


use super::*;

impl LineForceModel {
    /// Updates all values that are calculated from the input geometry. Called after the model is
    /// created.
    pub fn update_calculated_values_after_create(&mut self) {
        self.update_body_geometry();
        self.update_ctrl_point_spanwise_distance();
    }

    /// Sets the pose of the body, and updates the world snapshot
    pub fn set_pose(&mut self, pose: Pose) {
        self.pose = pose;

        self.update_world_geometry();
    }

    /// Updates the body geometry from the reference geometry and the local wing angles, and then
    /// the world snapshot, which depends on the body geometry.
    ///
    /// The local wing angle of each wing rotates the whole wing, i.e., the span lines and the chord
    /// vectors, around the [rotation axis](WingRotationAxis) of the wing (see
    /// [`WingRotationAxis::wing_angle_transform`]). For a straight wing with the default axis, the
    /// span lines lie on the axis, so only the chord vectors change.
    pub fn update_body_geometry(&mut self) {
        let mut span_lines = Vec::with_capacity(self.reference_span_lines.len());
        let mut chord_vectors = Vec::with_capacity(self.reference_chord_vectors.len());

        for (wing_index, wing_range) in self.wing_indices.iter().enumerate() {
            let (angle, axis) = self.wing_rotation_data(wing_index);

            let transform = axis.wing_angle_transform(angle);

            span_lines.extend(
                self.reference_span_lines[wing_range.clone()].iter().map(|line| SpanLine {
                    start_point: transform.apply_point(line.start_point),
                    end_point: transform.apply_point(line.end_point),
                })
            );

            chord_vectors.extend(
                transform.apply_vectors(&self.reference_chord_vectors[wing_range.clone()])
            );
        }

        self.body_geometry = LineGeometry::new(span_lines, chord_vectors, &self.wing_indices);

        self.update_world_geometry();
    }

    /// Updates the world snapshot, i.e., the body geometry transformed with the current
    /// [pose](LineForceModel::pose).
    pub fn update_world_geometry(&mut self) {
        self.world_geometry = self.body_geometry.transformed(&self.pose, &self.wing_indices);
    }

    /// Updates the distance along the span from the center of each wing to each control point, both
    /// in dimensional and non-dimensional form
    pub fn update_ctrl_point_spanwise_distance(&mut self) {
        self.ctrl_point_spanwise_distance = Vec::with_capacity(self.nr_span_lines());
        self.ctrl_point_spanwise_distance_non_dimensional = Vec::with_capacity(self.nr_span_lines());

        for wing_index in 0..self.wing_indices.len() {
            let start_point =
                self.reference_span_lines[self.wing_indices[wing_index].start].start_point;

            let mut previous_point = start_point;
            let mut previous_distance = 0.0;

            let mut current_wing_span_distance: Vec<Float> = Vec::new();

            for i in self.wing_indices[wing_index].clone() {
                let line = &self.reference_span_lines[i];

                let increase_in_distance = line.ctrl_point().distance(previous_point);
                previous_point = line.ctrl_point();

                current_wing_span_distance.push(previous_distance + increase_in_distance);

                previous_distance += increase_in_distance;
            }

            let end_point = self.reference_span_lines
                [self.wing_indices[wing_index].clone().last().unwrap()]
            .end_point;

            let total_distance =
                current_wing_span_distance.last().unwrap() + end_point.distance(previous_point);

            for &span_distance in &current_wing_span_distance {
                let relative_distance = span_distance / total_distance;

                self.ctrl_point_spanwise_distance.push(span_distance - 0.5 * total_distance);
                self.ctrl_point_spanwise_distance_non_dimensional.push(relative_distance - 0.5);
            }
        }

        self.ctrl_point_spanwise_distance_circulation_model = 
            self.ctrl_point_spanwise_distance_non_dimensional.iter().enumerate().map(
                |(index, value)| {
                    let wing_index = self.wing_index_from_global(index);
                        match self.non_zero_circulation_at_ends[wing_index] {
                            [true, true] => *value, // TODO: consider if this case should behave differently. Not clear how it should be handled....
                            [true, false] => (value + 0.5) / 2.0,
                            [false, true] => (value - 0.5) / 2.0,
                            [false, false] => *value
                        }
                }
            ).collect();
    }

    /// Sets a constant internal state for each wing
    pub fn set_internal_state(&mut self, internal_state: &[Float]) {
        for (index, value) in internal_state.iter().enumerate() {
            self.internal_state[index] = WingInternalState::Constant(*value);
        }
    }

    /// Sets the internal state of a single wing, which can be constant or vary along the span
    pub fn set_wing_internal_state(&mut self, wing_index: usize, internal_state: WingInternalState) {
        self.internal_state[wing_index] = internal_state;
    }

    /// Sets an internal state that varies along the span for a single wing
    pub fn set_internal_state_span_variation(&mut self, wing_index: usize, span_variation: SpanVariation) {
        self.internal_state[wing_index] = WingInternalState::SpanVarying(span_variation);
    }

    /// Sets the local wing angles and internal states from the output of a controller
    pub fn set_controller_output(&mut self, controller_output: &ControllerOutput) {                
        self.set_local_wing_angles(&controller_output.local_wing_angles);
        self.set_internal_state(&controller_output.internal_states);
    }

    /// Sets the local wing angles, and updates the body geometry and the world snapshot
    pub fn set_local_wing_angles(&mut self, local_wing_angles: &[Float]) {
        for (index, angle) in local_wing_angles.iter().enumerate() {
            self.local_wing_angles[index] = *angle;
        }

        self.update_body_geometry();
    }

    /// Resets the local wing angles to zero.
    pub fn reset_local_wing_angles(&mut self) {
        for angle in self.local_wing_angles.iter_mut() {
            *angle = 0.0;
        }

        self.update_body_geometry();
    }

    /// Returns true if any of the wings have a dynamic stall model
    pub fn has_dynamic_stall(&self) -> bool {
        self.dynamic_stall_parameters.iter().any(|parameters| parameters.is_some())
    }

    /// Creates the state of the dynamic stall models, before the first time step, if any of the
    /// wings have a dynamic stall model. The state is owned by the structures that step in time,
    /// and given to the force calculations.
    pub fn new_dynamic_stall_state(&self) -> Option<DynamicStallState> {
        if self.has_dynamic_stall() {
            Some(DynamicStallState::new(self.nr_span_lines()))
        } else {
            None
        }
    }

    /// Updates the state of the dynamic stall models after a completed time step. Should be called
    /// once per time step, with the force input from the final solution of the time step.
    ///
    /// The new state is the [evaluated state](SectionalForcesInput::dynamic_stall_states) in the
    /// force input, so that it is exactly the state that the forces were computed with, even if
    /// the geometry or the internal states of the model have been changed afterwards, e.g., by a
    /// controller. Line elements on wings without a dynamic stall model get the default state,
    /// which is never used.
    ///
    /// # Panics
    /// If the force input was computed without a dynamic stall state, i.e., if
    /// `force_input.dynamic_stall_states` is empty.
    pub fn update_dynamic_stall_state(
        &self,
        dynamic_stall: &mut DynamicStallState,
        force_input: &SectionalForcesInput,
    ) {
        if force_input.dynamic_stall_states.is_empty() {
            panic!(
                "The force input has no dynamic stall states. It must be computed with the dynamic \
                stall state to update it."
            );
        }

        let segment_states = force_input.dynamic_stall_states.iter()
            .map(|state| state.unwrap_or_default())
            .collect();

        dynamic_stall.commit(segment_states);
    }
}
