// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Implementation block for all the methods that access data from the line force model

use super::*;

impl LineForceModel {
    /// Short hand for querying for the number of wings in the model
    pub fn nr_wings(&self) -> usize {
        self.wing_indices.len()
    }

    /// Short hand for querying for the number of span lines in the model
    pub fn nr_span_lines(&self) -> usize {
        self.reference_span_lines.len()
    }

    /// Returns the axis that the wing at the input wing index is rotated around by its local wing
    /// angle, in the body frame. The direction has unit length.
    pub fn wing_rotation_axis(&self, wing_index: usize) -> WingRotationAxis {
        self.wing_rotation_axes[wing_index]
    }

    /// Returns both the local wing angle and the rotation axis of the wing at the input wing index.
    pub fn wing_rotation_data(&self, wing_index: usize) -> (Float, WingRotationAxis) {
        (self.local_wing_angles[wing_index], self.wing_rotation_axis(wing_index))
    }

    /// Returns a vector with the projected area of the wings in the line force model. Virtual line
    /// elements are not part of the wings, and are not included, in the same way as they are not
    /// included in the integrated forces.
    pub fn projected_areas(&self) -> Vec<Float> {
        let mut areas = vec![0.0; self.nr_wings()];

        for i in 0..self.nr_span_lines() {
            if self.line_segment_is_virtual[i] {
                continue;
            }

            let wing_index = self.wing_index_from_global(i);

            areas[wing_index] +=
                self.chord_lengths[i] * self.reference_span_lines[i].length();
        }

        areas
    }

    /// Returns a single value representing the internal state of each wing. For wings with an 
    /// internal state that varies along the span, this is the mean value over the span.
    pub fn internal_state_representative_values(&self) -> Vec<Float> {
        self.internal_state.iter().map(|state| state.representative_value()).collect()
    }

    /// Returns the span length of each wing in the model
    pub fn span_lengths(&self) -> Vec<Float> {
        let mut span_length = vec![0.0; self.nr_wings()];

        for i in 0..self.nr_span_lines() {
            let wing_index = self.wing_index_from_global(i);

            span_length[wing_index] += self.reference_span_lines[i].length();
        }

        span_length
    }

    /// Returns the *geometric* aspect ratios of each wing in the line force model. Only the real
    /// line elements are included, both in the span and in the area, so that virtual line elements
    /// do not change the aspect ratio.
    pub fn aspect_ratios(&self) -> Vec<Float> {
        let areas = self.projected_areas();

        let mut span_lengths = vec![0.0; self.nr_wings()];

        for i in 0..self.nr_span_lines() {
            if !self.line_segment_is_virtual[i] {
                span_lengths[self.wing_index_from_global(i)] += self.reference_span_lines[i].length();
            }
        }

        let mut aspect_ratios = vec![0.0; self.nr_wings()];

        for i in 0..self.nr_wings() {
            if span_lengths[i] > 0.0 && areas[i] > 0.0 {
                aspect_ratios[i] = (span_lengths[i].powi(2)) / areas[i];
            } else {
                aspect_ratios[i] = 0.0;
            }
        }

        aspect_ratios
    }

    /// Integrates the chord length along the span of all wings in the model to return the total
    /// projected area of the wings. Virtual line elements are not included, see
    /// [`projected_areas`](LineForceModel::projected_areas).
    pub fn total_projected_area(&self) -> Float {
        self.projected_areas().iter().sum()
    }    
}
