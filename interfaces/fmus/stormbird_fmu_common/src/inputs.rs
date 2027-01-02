// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Conversion of the inputs that are the same in both FMUs: angles, wind, and the wing angles and
//! internal states of the sails.

use std::f64::consts::PI;

use stormbird::wind::{
    wind_condition::WindCondition,
    wind_condition::velocity_variation::VelocityVariation,
    wind_condition::velocity_variation::power_model::PowerModel,
};

use crate::MAX_NR_SAILS;

/// Converts an angle from the input to radians, if the angles are given in degrees
pub fn input_angle(angles_in_degrees: bool, angle: f64) -> f64 {
    if angles_in_degrees {
        angle.to_radians()
    } else {
        angle
    }
}

/// Converts an angle in radians to the output unit, i.e., degrees if the angles are given in
/// degrees
pub fn output_angle(angles_in_degrees: bool, angle: f64) -> f64 {
    if angles_in_degrees {
        angle.to_degrees()
    } else {
        angle
    }
}

/// Returns the wind direction in radians, within +/- 180 degrees, from the input
pub fn wind_direction(angles_in_degrees: bool, wind_direction_coming_from: f64) -> f64 {
    let mut wind_direction = input_angle(angles_in_degrees, wind_direction_coming_from);

    if wind_direction < -PI {
        wind_direction += 2.0 * PI;
    } else if wind_direction > PI {
        wind_direction -= 2.0 * PI;
    }

    wind_direction
}

/// Returns the wind condition from the wind inputs, with a power model for the velocity variation
/// with height
pub fn wind_condition(
    angles_in_degrees: bool,
    wind_velocity: f64,
    wind_direction_coming_from: f64,
) -> WindCondition {
    WindCondition {
        direction_coming_from: wind_direction(angles_in_degrees, wind_direction_coming_from),
        velocity_variation: VelocityVariation::PowerModel(
            PowerModel {
                reference_velocity: wind_velocity,
                reference_height: PowerModel::default_reference_height(),
                power_factor: PowerModel::default_power_factor()
            }
        ),
        parallel_gust: None,
        perpendicular_gust: None,
        vertical_gust: None
    }
}

/// Returns the local wing angles from the inputs, in radians, for the given number of sails
pub fn local_wing_angles(
    angles_in_degrees: bool,
    inputs: &[f64; MAX_NR_SAILS],
    nr_sails: usize,
) -> Vec<f64> {
    inputs.iter()
        .take(nr_sails)
        .map(|angle| input_angle(angles_in_degrees, *angle))
        .collect()
}

/// Returns the internal states of the section models from the inputs, for the given number of
/// sails
pub fn section_models_internal_states(inputs: &[f64; MAX_NR_SAILS], nr_sails: usize) -> Vec<f64> {
    inputs.iter().take(nr_sails).copied().collect()
}

#[macro_export]
/// The `local_wing_angle_1` to `local_wing_angle_10` inputs of an FMU structure, as an array
macro_rules! local_wing_angle_inputs {
    ($fmu:expr) => {
        [
            $fmu.local_wing_angle_1,
            $fmu.local_wing_angle_2,
            $fmu.local_wing_angle_3,
            $fmu.local_wing_angle_4,
            $fmu.local_wing_angle_5,
            $fmu.local_wing_angle_6,
            $fmu.local_wing_angle_7,
            $fmu.local_wing_angle_8,
            $fmu.local_wing_angle_9,
            $fmu.local_wing_angle_10,
        ]
    };
}

#[macro_export]
/// The `section_models_internal_state_1` to `section_models_internal_state_10` inputs of an FMU
/// structure, as an array
macro_rules! section_models_internal_state_inputs {
    ($fmu:expr) => {
        [
            $fmu.section_models_internal_state_1,
            $fmu.section_models_internal_state_2,
            $fmu.section_models_internal_state_3,
            $fmu.section_models_internal_state_4,
            $fmu.section_models_internal_state_5,
            $fmu.section_models_internal_state_6,
            $fmu.section_models_internal_state_7,
            $fmu.section_models_internal_state_8,
            $fmu.section_models_internal_state_9,
            $fmu.section_models_internal_state_10,
        ]
    };
}
