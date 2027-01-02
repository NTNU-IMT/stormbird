// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use serde::{Deserialize, Serialize};

use crate::{
    line_force_model::LineForceModel,
    common_utils::results::simulation::SimulationResult,
};

use super::measurements::{SpanwiseMeasurement, apparent_wind_directions_around_wing_axes};

use stormath::{spatial_vector::SpatialVector, type_aliases::Float};

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
#[serde(deny_unknown_fields)]
/// Structure containing input values that are used by the controllers to set the local wing angles
/// and the section models' internal state.
pub struct ControllerInput {
    /// How much of the max value that should be used
    pub loading: Float,
    /// The current local wing angles, so that the controller knows what to change from
    pub current_local_wing_angle: Float,
    /// Current internal state
    pub current_internal_state: Float,
    /// Measured angles of attack according to the measurement settings
    pub angle_of_attack: Float,
    /// Measured velocity magnitude, in the plane normal to the span lines, i.e., without the
    /// velocity along the span. This is the speed that the section models use, e.g., for the spin
    /// ratio of a rotor sail, so that a set point converted with it gives the intended value.
    pub velocity: Float,
    /// Measured apparent wind direction
    pub apparent_wind_direction: Float,
}

impl ControllerInput {
    /// Method that creates input to a controller based on a simulation results structure. This will
    /// then contain information about the lift-induced velocities in the measurements, which might 
    /// be critical for certain controller logic (e.g., effective angle of attack controller). 
    pub fn new_from_simulation_result(
        loading: Float,
        line_force_model: &LineForceModel,
        simulation_result: &SimulationResult,
        spanwise_measurement: &SpanwiseMeasurement,
        use_input_velocity_for_apparent_wind_direction: bool,
    ) -> Vec<Self> {        
        let nr_wings = line_force_model.nr_wings();
        
        let angles_of_attack = spanwise_measurement.measure_angles_of_attack(simulation_result);
        
        let velocities = spanwise_measurement.measure_wind_velocity_magnitude(simulation_result);
        
        let apparent_wind_directions = spanwise_measurement.measure_apparent_wind_direction(
            simulation_result,
            line_force_model,
            use_input_velocity_for_apparent_wind_direction
        );
        
        let mut out: Vec<Self> = Vec::with_capacity(nr_wings);
        
        for i in 0..nr_wings {
            out.push(
                Self {
                    loading,
                    current_local_wing_angle: line_force_model.local_wing_angles[i],
                    current_internal_state: line_force_model.internal_state[i].representative_value(),
                    angle_of_attack: angles_of_attack[i],
                    velocity: velocities[i],
                    apparent_wind_direction: apparent_wind_directions[i]
                }
            )
        }
        
        out
    }

    /// Method for creating controller input based on a supplied velocity vector. The intended use 
    /// case is mostly to be able to create controller input based only on the freestream conditions,
    /// which then do not include induced velocities.
    ///
    /// The velocity is the felt velocity at the control points, in body axes, e.g., the felt
    /// freestream velocity from
    /// [`felt_ctrl_points_freestream_velocity`](LineForceModel::felt_ctrl_points_freestream_velocity).
    /// The angles of attack, the velocity magnitude and the apparent wind direction are all
    /// measured on this velocity, in the plane normal to the span line of each line element, as
    /// on the result path, where the velocity from the solver has no component along the span.
    pub fn new_from_velocity(
        loading: Float,
        line_force_model: &LineForceModel,
        velocity: &[SpatialVector],
        spanwise_measurement: &SpanwiseMeasurement,
    ) -> Vec<Self> {
        let nr_wings = line_force_model.nr_wings();
        let wing_indices = line_force_model.wing_indices.clone();
        
        // The speed in the section plane, as used by the section models and measured on the result
        // path
        let velocities_all_sections: Vec<Float> = line_force_model.remove_span_velocity(velocity)
            .iter()
            .map(|v| v.length())
            .collect();

        let angles_of_attack_all_sections = line_force_model.angles_of_attack(velocity);
        
        let angles_of_attack = spanwise_measurement.measure_float_values(
            &angles_of_attack_all_sections, 
            wing_indices.clone(),
        );
        
        let velocities = spanwise_measurement.measure_float_values(
            &velocities_all_sections, 
            wing_indices.clone(),
        );
        
        let wind_directions = apparent_wind_directions_around_wing_axes(
            velocity,
            line_force_model
        );
        
        let apparent_wind_directions = spanwise_measurement.measure_angle_values(
            &wind_directions, 
            wing_indices.clone(),
        );
        
        let mut out: Vec<Self> = Vec::with_capacity(nr_wings);
        
        for i in 0..nr_wings {
            out.push(
                Self {
                    loading,
                    current_local_wing_angle: line_force_model.local_wing_angles[i],
                    current_internal_state: line_force_model.internal_state[i].representative_value(),
                    angle_of_attack: angles_of_attack[i],
                    velocity: velocities[i],
                    apparent_wind_direction: apparent_wind_directions[i]
                }
            )
        }
        
        out
    }
}
