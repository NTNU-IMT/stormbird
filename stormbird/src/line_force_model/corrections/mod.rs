// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Various corrections for the circulation strength, the angle of attack and the forces calculated
//! 
//! The module contains an implementation block for the [LineForceModel] and various correction 
//! structs.
//! 
//! # Available methods for the LineForceModel
//! - [`circulation_strength_smoothed`](LineForceModel::circulation_strength_smoothed)
//! - [`gaussian_smoothed_values`](LineForceModel::gaussian_smoothed_values)
//! - [`polynomial_smoothed_values`](LineForceModel::polynomial_smoothed_values)
//! - [`circulation_strength_prescribed`](LineForceModel::circulation_strength_prescribed)
//! - [`apply_force_corrections`](LineForceModel::apply_force_corrections)

/// Corrections of the circulation distribution
pub mod circulation;
/// Corrections of the angle of attack
pub mod angle_of_attack;
pub mod force;

use stormath::type_aliases::Float;
use stormath::consts::MIN_POSITIVE;

use stormath::smoothing::{
    gaussian::GaussianSmoothing, 
    polynomial::CubicPolynomialSmoothing
};

use circulation::prescribed::{
    PrescribedCirculation,
    PrescribedCirculationShape
};
use circulation::smoothing::{
    CirculationSmoothing,
    SmoothingType
};

use super::*;

impl LineForceModel {
    /// Returns the circulation strength with smoothing applied.
    /// 
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `velocity` - the velocity vector at each control point
    /// * `circulation_smoothing` - The smoothing settings to be applied to the circulation
    ///   strength.
    /// * `dynamic_stall` - the state of the dynamic stall models, in time-domain simulations.
    ///   `None` gives the static values, e.g., in a steady simulation.
    pub fn circulation_strength_smoothed(
        &self, 
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        circulation_smoothing: &CirculationSmoothing,
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {
        let raw_strength = self.circulation_strength_raw(
            angles_of_attack,
            internal_states,
            velocity,
            dynamic_stall,
        );

        let values_to_subtract = if let Some(prescribed_circulation) = &circulation_smoothing.prescribed_to_subtract_before_smoothing {
            self.circulation_strength_prescribed(
                angles_of_attack,
                internal_states,
                velocity,
                prescribed_circulation,
                dynamic_stall,
            )
        } else {
            vec![0.0; raw_strength.len()]
        };

        let values_to_smooth: Vec<Float> = raw_strength.iter()
            .zip(values_to_subtract.iter())
            .map(|(raw, subtract)| raw - subtract)
            .collect();

        let smoothed_values = match circulation_smoothing.smoothing_type {
            SmoothingType::Gaussian(ref settings) => {
                self.gaussian_smoothed_values(&values_to_smooth, settings)
            },
            SmoothingType::CubicPolynomial(ref settings) => {
                self.polynomial_smoothed_values(&values_to_smooth, settings)
            }
        };

        smoothed_values.iter()
            .zip(values_to_subtract.iter())
            .map(|(smoothed, subtract)| smoothed + subtract)
            .collect()
    }

    /// Function that applies a Gaussian smoothing to the supplied strength vector. 
    /// 
    /// # Arguments
    /// - `noisy_values` - A slice of Float values representing the noisy values to be smoothed.
    /// - `smoothing_settings` - A slice of Gaussian smoothing settings for each wing.
    /// 
    /// # Returns
    /// A vector of smoothed values, where each value corresponds to the smoothed value of the input 
    /// noisy value.
    pub fn gaussian_smoothed_values(
        &self, 
        noisy_values: &[Float],
        smoothing_settings: &[GaussianSmoothing<Float>],
    ) -> Vec<Float> {        
        let mut smoothed_values: Vec<Float> = Vec::with_capacity(noisy_values.len());
        
        let span_distance = &self.ctrl_point_spanwise_distances.dimensional;
        let span_distance_non_dim = &self.ctrl_point_spanwise_distances.non_dimensional;

        for (wing_index, wing_indices) in self.wing_indices.iter().enumerate() {
            let settings = &smoothing_settings[wing_index];
            
            let local_span_distance = span_distance[wing_indices.clone()].to_vec();
            let local_span_distance_non_dim = span_distance_non_dim[wing_indices.clone()].to_vec();
            
            let local_noisy_values = noisy_values[wing_indices.clone()].to_vec();
            
            let mut smoothing_weight: Vec<Float> = Vec::with_capacity(local_span_distance_non_dim.len());
            
            // TODO: make the power of the local span distance a variable
            for span_distance_non_dim in &local_span_distance_non_dim {
                smoothing_weight.push(
                     1.0 - 2.0 * span_distance_non_dim.abs().powi(4)
                );
            }

            let wing_smoothed_values = settings.apply_smoothing_with_varying_smoothing_weight(
                &local_span_distance, 
                &local_noisy_values,
                &smoothing_weight
            );
            
            smoothed_values.extend_from_slice(&wing_smoothed_values);
        }

        smoothed_values
    }

    /// Returns the values smoothed with cubic polynomial smoothing, applied to each wing separately
    pub fn polynomial_smoothed_values(
        &self, 
        noisy_values: &[Float],
        smoothing_settings: &[CubicPolynomialSmoothing<Float>],
    ) -> Vec<Float> {
        let mut smoothed_values: Vec<Float> = Vec::with_capacity(noisy_values.len());

        for (wing_index, wing_indices) in self.wing_indices.iter().enumerate() {

            let local_noisy_values = noisy_values[wing_indices.clone()].to_vec();

            let settings = &smoothing_settings[wing_index];
            let wing_smoothed_values = settings.apply_smoothing(&local_noisy_values);

            smoothed_values.extend_from_slice(&wing_smoothed_values);
        }

        smoothed_values
    }

    /// Returns a circulation distribution that is forced to follow the specified distribution 
    /// shape, but where the averaged value still is the same as what is calculated from the raw 
    /// lifting line theory.
    /// 
    /// The shape is enforced on the circulation divided by the magnitude of the velocity, which is
    /// proportional to the lift coefficient times the chord length, so that changes due to external
    /// velocity variations (e.g., velocity due to rotational 
    /// motion, atmospheric boundary layer, interactions with a another structure, etc.) are taken 
    /// into account.
    /// 
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `velocity` - The velocity at the control points, used to calculate the circulation
    /// * `prescribed_circulation` - The shape of the circulation distribution to be followed
    /// * `dynamic_stall` - the state of the dynamic stall models, in time-domain simulations.
    ///   `None` gives the static values, e.g., in a steady simulation.
    pub fn circulation_strength_prescribed(
        &self, 
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector], 
        prescribed_circulation: &PrescribedCirculation, 
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {

        let nr_wings = self.nr_wings();

        let raw_circulation_strength = self.circulation_strength_raw(
            angles_of_attack,
            internal_states,
            velocity,
            dynamic_stall,
        );

        let velocity_magnitude: Vec<Float> = velocity.iter().map(
            |v| v.length()
        ).collect();

        let mut gamma_divided_by_u = Vec::with_capacity(raw_circulation_strength.len());

        for i in 0..raw_circulation_strength.len() {
            if velocity_magnitude[i] < MIN_POSITIVE {
                gamma_divided_by_u.push(0.0);
            } else {
                gamma_divided_by_u.push(raw_circulation_strength[i] / velocity_magnitude[i]);
            }
        }

        // The averages are weighted with the lengths of the line elements, so that the factor below
        // keeps the span integral of the circulation divided by the velocity, also when the line
        // elements have different lengths
        let span_line_lengths: Vec<Float> = self.body_geometry.span_lines.iter()
            .map(|line| line.length())
            .collect();

        let length_weighted_mean = |values: &[Float], lengths: &[Float]| -> Float {
            values.iter().zip(lengths).map(|(value, length)| value * length).sum::<Float>() /
                lengths.iter().sum::<Float>()
        };

        let averaged_gamma_divided_by_u: Vec<Float> = self.wing_indices.iter()
            .map(|indices| length_weighted_mean(
                &gamma_divided_by_u[indices.clone()], &span_line_lengths[indices.clone()]
            ))
            .collect();

        let effective_relative_span_distance = &self.ctrl_point_spanwise_distances.circulation_model;

        let prescribed_shape_vector = if prescribed_circulation.curve_fit_shape_parameters {
            let mut local_shape_vector = Vec::with_capacity(nr_wings);
            
            for wing_index in 0..nr_wings {
                let wing_indices = self.wing_indices[wing_index].clone();

                local_shape_vector.push(
                    PrescribedCirculationShape::from_curve_fit(
                        &effective_relative_span_distance[wing_indices.clone()], 
                        &gamma_divided_by_u[wing_indices.clone()], 
                        &prescribed_circulation.shape.as_params_vector()
                    )
                )
            }

            local_shape_vector
        } else {
            vec![prescribed_circulation.shape.clone(); nr_wings]
        };

        let mut out: Vec<Float> = Vec::with_capacity(raw_circulation_strength.len());

        for wing_index in 0..nr_wings {
            let wing_indices = self.wing_indices[wing_index].clone();

            let local_effective_relative_span_distance = effective_relative_span_distance[wing_indices.clone()].to_vec();
            let local_velocity_magnitude = velocity_magnitude[wing_indices.clone()].to_vec();

            let local_prescribed_circulation_shape_values = prescribed_shape_vector[wing_index].get_values(
                &local_effective_relative_span_distance
            );

            let averaged_averaged_prescribed_circulation_value = length_weighted_mean(
                &local_prescribed_circulation_shape_values, &span_line_lengths[wing_indices.clone()]
            );

            for i in 0..local_effective_relative_span_distance.len() {
                let factor = if averaged_averaged_prescribed_circulation_value == 0.0 {
                    0.0
                } else {
                    averaged_gamma_divided_by_u[wing_index] / 
                    averaged_averaged_prescribed_circulation_value
                };

                out.push(
                    factor * 
                    local_prescribed_circulation_shape_values[i] * 
                    local_velocity_magnitude[i]
                );
            }
        }

        out
    }
}
