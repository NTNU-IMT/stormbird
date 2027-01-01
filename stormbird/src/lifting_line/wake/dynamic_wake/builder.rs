// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Builder for the dynamic wake.

use stormath::frame::FramePoint;
use serde::{Deserialize, Serialize};

use stormath::{
    spatial_vector::SpatialVector,
    type_aliases::Float,
    consts::{PI, MIN_POSITIVE},
};

use crate::line_force_model::LineForceModel;
use crate::error::Error;

use crate::lifting_line::singularity_elements::prelude::*;
use crate::lifting_line::wake::settings::ViscousCoreLength;

use super::{
    DynamicWake,
    settings::{
        WakeSettings,
        FirstWakePointsDirection,
        WakeIndices,
        points_with_induced_velocities,
        points_moved_with_induced_velocities,
    },
};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Settings for a viscous core length that increases along the wake, following a sine function
pub struct SinIncreasedViscousCoreLength {
    /// The viscous core length at the last panel in the wake
    #[serde(default)]
    pub last_panel_value: ViscousCoreLength,
    /// The fraction of the wake length over which the viscous core length increases. After this,
    /// the last panel value is used.
    #[serde(default="SinIncreasedViscousCoreLength::default_evolution_length_factor")]
    pub evolution_length_factor: Float,
}

impl SinIncreasedViscousCoreLength {
    fn default_evolution_length_factor() -> Float { 1.0 }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
#[derive(Default)]
/// How the viscous core length evolves along the wake
pub enum ViscousCoreLengthEvolution {
    /// The same viscous core length for all panels
    #[default]
    Constant,
    /// Viscous core length that increases along the wake
    SinIncrease(SinIncreasedViscousCoreLength)
}

impl ViscousCoreLengthEvolution {
    /// The blending factor between the first and the last viscous core length in the
    /// `SinIncrease` evolution, as a function of the relative position along the evolution length.
    /// The factor follows a quarter of a sine period, from zero at the start to one at the end of
    /// the evolution length, and is one after that.
    pub fn sin_increase_factor(relative_position: Float) -> Float {
        (0.5 * PI * relative_position.clamp(0.0, 1.0)).sin()
    }
}



#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Variables used to build a wake model.
pub struct DynamicWakeBuilder {
    #[serde(default="DynamicWakeBuilder::default_number_of_panels_per_line_element")]
    /// Number of panels in the streamwise direction behind each line element
    pub nr_panels_per_line_element: usize,
    #[serde(default)]
    /// The viscous core length used when calculating the induced velocities
    pub viscous_core_length: ViscousCoreLength,
    #[serde(default)]
    /// How the viscous core length should evolve behind the wake.
    pub viscous_core_length_evolution: ViscousCoreLengthEvolution,
    #[serde(default="DynamicWakeBuilder::default_first_panel_relative_length")]
    /// Length of the first panel in the wake, relative to the average chord length
    pub first_panel_relative_length: Float,
    #[serde(default="DynamicWakeBuilder::default_last_panel_relative_length")]
    /// Factor used to calculate the length of the final panel, relative to the average chord length.
    pub last_panel_relative_length: Float,
    #[serde(default)]
    /// Determines which direction to use for the first wake panels, right behind the wings
    pub first_wake_points_direction: FirstWakePointsDirection,
    #[serde(default)]
    /// Symmetry condition. The condition when the wake is built; it can be changed later in the
    /// wake, see [`DynamicWake::symmetry`].
    pub symmetry_condition: SymmetryCondition,
    #[serde(default)]
    /// Ratio that determines how much of the wake points that are affected by the induced
    /// velocities. The default is zero, which means no wake points are affected by the induced
    /// velocities. A value of 1.0 means that all wake points are affected by the induced
    /// velocities. With the [`ActualVelocity`](FirstWakePointsDirection::ActualVelocity) direction
    /// of the first wake points, the induced velocities are also computed at the wings and the
    /// first free wake points, but only used for the direction of the first panels.
    pub ratio_of_wake_affected_by_induced_velocities: Float,
    #[serde(default="DynamicWakeBuilder::default_far_field_ratio")]
    /// Determines how far away from a panel it is necessary to be before the far field method is
    /// used to calculate the induced velocity, rather than the full method.
    pub far_field_ratio: Float,
    #[serde(default)]
    /// Damping of the movement of the wake points from the induced velocities, between 0.0 and
    /// 1.0. The changes in the stored induced velocity at the wake points are damped from one time
    /// step to the next, while the freestream and the motion of the wing are used directly. A
    /// value of 0.0 means no damping, while a value of 1.0 means that the induced velocities never
    /// move the wake points. The damping does not change a converged wake shape. See
    /// [`DynamicWake::update_induced_velocity_at_points`].
    pub shape_damping_factor: Float,
    #[serde(default)]
    /// Switch to set the strength update to be "steady-state"
    pub steady_state_strength_update: bool,
    #[serde(default="DynamicWakeBuilder::default_initial_relative_wake_length")]
    /// Length of wake during initialization, relative to the average chord length
    pub initial_relative_wake_length: Float,
}

impl DynamicWakeBuilder {
    fn default_number_of_panels_per_line_element() -> usize {100}
    fn default_initial_relative_wake_length() -> Float {50.0}
    fn default_first_panel_relative_length() -> Float {0.75}
    fn default_last_panel_relative_length() -> Float {1.0}
    fn default_far_field_ratio() -> Float {5.0}

    /// Checks that the settings are valid for building a dynamic wake. All checks are executed, so
    /// that the returned error lists every problem with the settings, not just the first.
    pub fn settings_is_valid(&self) -> Result<(), Error> {
        let mut error_messages: Vec<String> = Vec::new();

        if self.nr_panels_per_line_element < 2 {
            error_messages.push(format!(
                "nr_panels_per_line_element must be at least 2 for a dynamic wake, but is {}. Use \
                a quasi-steady wake for single-panel wakes.",
                self.nr_panels_per_line_element
            ));
        }

        if !(0.0..=1.0).contains(&self.shape_damping_factor) {
            error_messages.push(format!(
                "shape_damping_factor must be between 0.0 and 1.0, but is {}.",
                self.shape_damping_factor
            ));
        }

        if error_messages.is_empty() {
            Ok(())
        } else {
            Err(Error::InvalidInput(format!(
                "Invalid dynamic wake settings: {}",
                error_messages.join(" ")
            )))
        }
    }

    /// Builds the dynamic wake for the given line force model.
    ///
    /// # Errors
    /// If the settings are not valid, see [`settings_is_valid`](Self::settings_is_valid), or the
    /// symmetry condition is not valid.
    pub fn build(
        &self,
        line_force_model: &LineForceModel,
    ) -> Result<DynamicWake, Error> {
        self.settings_is_valid()?;

        let span_points = FramePoint::slice_as_raw(&line_force_model.world_geometry.span_points);

        let indices = self.get_wake_indices(line_force_model);

        let mut points = vec![SpatialVector::default(); indices.nr_points()];

        for i_stream in 0..indices.nr_points_per_line_element {
            for (i_span, &span_point) in span_points.iter().enumerate() {
                let flat_index = indices.point_index(i_stream, i_span);

                points[flat_index] = span_point;
            }
        }

        let points_with_induced_velocities = points_with_induced_velocities(
            &indices,
            self.ratio_of_wake_affected_by_induced_velocities,
            self.first_wake_points_direction
        );

        let points_moved_with_induced_velocities = points_moved_with_induced_velocities(
            &indices,
            self.ratio_of_wake_affected_by_induced_velocities,
        );

        let settings = WakeSettings {
            first_panel_relative_length: self.first_panel_relative_length,
            last_panel_relative_length: self.last_panel_relative_length,
            first_wake_points_direction: self.first_wake_points_direction,
            points_with_induced_velocities,
            points_moved_with_induced_velocities,
            shape_damping_factor: self.shape_damping_factor,
            steady_state_strength_update: self.steady_state_strength_update,
            far_field_ratio: self.far_field_ratio,
        };

        let symmetry = WakeSymmetry::new(self.symmetry_condition, &line_force_model.pose)?;

        let nr_panels = indices.nr_panels();

        let strengths: Vec<Float> = vec![0.0; nr_panels];

        let panels_viscous_core_length = self.get_panels_viscous_core_length(
            line_force_model,
            &indices
        );

        let panels_as_edges = vec![PanelEdges::default(); nr_panels];
        let panels_as_point_doublets = PointDoubletArrays::new(nr_panels);

        let zero_velocity_at_points = vec![SpatialVector::default(); indices.nr_points()];

        let representative_chord_length = line_force_model.chord_lengths.iter().copied()
            .sum::<Float>() / line_force_model.chord_lengths.len() as Float;

        let mut wake = DynamicWake {
            indices,
            points,
            freestream_velocity_at_points: zero_velocity_at_points.clone(),
            induced_velocity_at_points: zero_velocity_at_points,
            strengths,
            panels_viscous_core_length,
            settings,
            symmetry,
            wing_indices: line_force_model.wing_indices.clone(),
            number_of_time_steps_completed: 0,
            panels_as_edges,
            panels_as_point_doublets,
            representative_chord_length,
        };

        wake.initialize_based_on_chord_length(
            line_force_model, 
            self.initial_relative_wake_length
        );

        Ok(wake)
    }

    /// The function that calculates the viscous core length for each panel in the wake.
    pub fn get_panels_viscous_core_length(
        &self, 
        line_force_model: &LineForceModel,
        wake_indices: &WakeIndices,
    ) -> Vec<Float> {
        let mut out = vec![0.0; wake_indices.nr_panels()];

        let span_lines = &line_force_model.world_geometry.span_lines;

        let span_line_lengths: Vec<Float> = span_lines.iter()
            .map(|line| line.length())
            .collect();

        for i_stream in 0..wake_indices.nr_panels_per_line_element {
            for (i_span, &span_line_length) in span_line_lengths.iter().enumerate().take(wake_indices.nr_panels_along_span) {
                let flat_index = wake_indices.panel_index(
                    i_stream, 
                    i_span
                );

                let viscous_core_length_raw = match self.viscous_core_length {
                    ViscousCoreLength::Relative(relative_length) => {
                        relative_length * span_line_length
                    },
                    ViscousCoreLength::Absolute(length) => length,
                    ViscousCoreLength::NoViscousCore => MIN_POSITIVE
                };

                out[flat_index] = match self.viscous_core_length_evolution {
                    ViscousCoreLengthEvolution::Constant => viscous_core_length_raw,
                    ViscousCoreLengthEvolution::SinIncrease(evolution_settings) => {
                        let final_viscous_core_length = match evolution_settings.last_panel_value {
                            ViscousCoreLength::Relative(relative_length) => {
                                relative_length * span_line_length
                            },
                            ViscousCoreLength::Absolute(length) => length,
                            ViscousCoreLength::NoViscousCore => MIN_POSITIVE
                        };

                        let length_before_last_value_is_used = (wake_indices.nr_panels_per_line_element - 1) as Float * evolution_settings.evolution_length_factor;

                        let relative_stream_value = if length_before_last_value_is_used == 0.0 {
                            1.0
                        } else {
                            i_stream as Float / length_before_last_value_is_used
                        };

                        let sin_factor = ViscousCoreLengthEvolution::sin_increase_factor(
                            relative_stream_value
                        );

                        viscous_core_length_raw * (1.0 - sin_factor) +
                        final_viscous_core_length * sin_factor
                    }
                };
            }
        }

        out
    }

    /// Returns the indices that describe the structure of the wake for the given line force model
    pub fn get_wake_indices(
        &self,
        line_force_model: &LineForceModel,
    ) -> WakeIndices {
        let span_points = &line_force_model.world_geometry.span_points;

        let nr_panels_along_span = line_force_model.nr_span_lines();
        let nr_points_along_span = span_points.len();

        let nr_panels_per_line_element = self.nr_panels_per_line_element;
        let nr_points_per_line_element = self.nr_panels_per_line_element + 1;

        WakeIndices {
            nr_points_along_span,
            nr_panels_along_span,
            nr_panels_per_line_element,
            nr_points_per_line_element,
        }
    }

}

impl Default for DynamicWakeBuilder {
    fn default() -> Self {
        Self {
            nr_panels_per_line_element: Self::default_number_of_panels_per_line_element(),
            viscous_core_length: Default::default(),
            viscous_core_length_evolution: Default::default(),
            first_panel_relative_length: Self::default_first_panel_relative_length(),
            last_panel_relative_length: Self::default_last_panel_relative_length(),
            first_wake_points_direction: FirstWakePointsDirection::default(),
            symmetry_condition: Default::default(),
            ratio_of_wake_affected_by_induced_velocities: Default::default(),
            far_field_ratio: Self::default_far_field_ratio(),
            shape_damping_factor: 0.0,
            steady_state_strength_update: false,
            initial_relative_wake_length: Self::default_initial_relative_wake_length(),
        }
    }
}
