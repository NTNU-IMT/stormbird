// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Set points for the controller, for each sail.
//!
//! The set points are given with the mode-independent
//! [`ControllerSetPointsBuilder`](crate::controller::set_points::ControllerSetPointsBuilder), which
//! is what is serialized, and built into
//! [`ControllerSetPoints<M>`](crate::controller::set_points::ControllerSetPoints) in a
//! [simulation mode](crate::common_utils::simulation_mode). The settings that are only used in a
//! time-domain simulation, i.e., the [`RateLimits`](crate::controller::set_points::RateLimits),
//! only exist in the dynamic mode.
//!
//! The files of the module: the shared structure and methods in this file, the builder in
//! [`builder`](crate::controller::set_points::builder), the steady methods in
//! [`steady`](crate::controller::set_points::steady) and the dynamic methods in
//! [`dynamic`](crate::controller::set_points::dynamic).
//!
//! The value given by the set points (the *target*) is used in the following order:
//!
//! 1. The target is computed from the set points and the measured input, including the maximum
//!    value of the internal state, see
//!    [`target_local_wing_angle`](crate::controller::set_points::ControllerSetPoints::target_local_wing_angle) and
//!    [`target_internal_state`](crate::controller::set_points::ControllerSetPoints::target_internal_state).
//! 2. Both modes: the optional
//!    [`DampingFactors`](crate::controller::set_points::DampingFactors) reduce the change from the
//!    current value towards the target, `new = current + factor · (target − current)`, which can
//!    be used to stabilize the controller, e.g., in the controller iterations of a steady
//!    simulation.
//! 3. Dynamic mode: the optional [`RateLimits`](crate::controller::set_points::RateLimits) limit
//!    the change over the time since the last update.

/// Builder for the set points
pub mod builder;
/// The methods of the set points in the steady mode
pub mod steady;
/// The methods of the set points in the dynamic mode
pub mod dynamic;

#[cfg(test)]
mod tests;

use serde::{Deserialize, Serialize};

use stormath::interpolation::linear_interpolation;

use super::input::ControllerInput;
use crate::common_utils::simulation_mode::SimulationMode;
use crate::line_force_model::LineForceModel;
use crate::section_models::SectionModel;
use crate::section_models::rotating_cylinder::RotatingCylinder;

use stormath::type_aliases::Float;
use stormath::consts::{PI, TAU};

pub use builder::ControllerSetPointsBuilder;

/// Generic function to limit a value to a maximum magnitude
pub fn limit_value(
    old_value: Float,
    raw_new_value: Float,
    max_change: Float,
) -> Float {
    let raw_difference = raw_new_value - old_value;

    if raw_difference.abs() > max_change {
        old_value + max_change * raw_difference.signum()
    } else {
        raw_new_value
    }
}

/// Limits the change of an angle to a maximum magnitude, along the shortest way around the circle.
///
/// Unlike [`limit_value`], the difference between the angles is wrapped to be between -pi and pi
/// before it is limited, so that, e.g., a change from 179 to -179 degrees is a change of +2
/// degrees, and not -358 degrees. The returned angle is between -pi and pi.
pub fn limit_angle(
    old_angle: Float,
    raw_new_angle: Float,
    max_change: Float,
) -> Float {
    let difference = wrap_angle(raw_new_angle - old_angle);

    let limited_difference = if difference.abs() > max_change {
        max_change * difference.signum()
    } else {
        difference
    };

    wrap_angle(old_angle + limited_difference)
}

/// Moves a value from the old value towards the new value, by the damping factor times the
/// difference, i.e., `old + damping_factor · (new − old)`. A damping factor of one gives the new
/// value.
pub fn damp_value(old_value: Float, raw_new_value: Float, damping_factor: Float) -> Float {
    old_value + damping_factor * (raw_new_value - old_value)
}

/// Moves an angle from the old angle towards the new angle, by the damping factor times the
/// difference, along the shortest way around the circle (as in [`limit_angle`]). The returned
/// angle is between -pi and pi.
pub fn damp_angle(old_angle: Float, raw_new_angle: Float, damping_factor: Float) -> Float {
    let difference = wrap_angle(raw_new_angle - old_angle);

    wrap_angle(old_angle + damping_factor * difference)
}

/// Wraps an angle to be between -pi and pi
#[inline(always)]
fn wrap_angle(angle: Float) -> Float {
    let mut corrected_angle = angle;

    while corrected_angle > PI {
        corrected_angle -= TAU;
    }
    while corrected_angle < -PI {
        corrected_angle += TAU;
    }

    corrected_angle
}


#[derive(Debug, Default, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Defines the units of the internal state set point data
pub enum InternalStateSetPointType {
    #[default]
    /// The data is given in the units of the section model, e.g., spin ratio for rotor sails or
    /// the suction coefficient for suction sails, and is converted to the wing internal state.
    SectionModel,
    /// The data is given directly as the wing internal state, e.g., the power (with the sign
    /// setting the direction) for suction sails, and is used without conversion.
    Wing,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
/// Optional damping factors for the change of the controller output, used in both modes. See
/// `local_wing_angle_damping_factor` and `wing_internal_state_damping_factor` in
/// [`ControllerSetPointsBuilder`].
pub struct DampingFactors {
    /// Damping factor for the change of the local wing angle
    pub local_wing_angle: Option<Float>,
    /// Damping factor for the change of the wing internal state
    pub wing_internal_state: Option<Float>,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
/// Optional limits on the change rates of the controller output, per unit time, which only exist
/// in the dynamic mode. See `max_local_wing_angle_change_rate` and
/// `wing_internal_state_max_change_rate` in [`ControllerSetPointsBuilder`].
pub struct RateLimits {
    /// Maximum change rate of the local wing angle
    pub max_local_wing_angle: Option<Float>,
    /// Maximum change rate of the wing internal state
    pub max_wing_internal_state: Option<Float>,
}

#[derive(Debug, Clone)]
/// Set points for a sail, that depend on the apparent wind direction, built from a
/// [`ControllerSetPointsBuilder`] in a [simulation mode](crate::common_utils::simulation_mode).
/// See the builder for the documentation of the fields.
///
/// - Both modes: the value given by the set points, see
///   [`target_local_wing_angle`](Self::target_local_wing_angle) and
///   [`target_internal_state`](Self::target_internal_state), and the same with the damping, see
///   [`damped_local_wing_angle`](Self::damped_local_wing_angle) and
///   [`damped_internal_state`](Self::damped_internal_state).
/// - `ControllerSetPoints<Steady>`: `get_local_wing_angle(input)` and
///   `get_internal_state(wing_index, line_force_model, input)`, without a time step, which are
///   the damped values.
/// - `ControllerSetPoints<Dynamic>`: the same methods with the time since the last change of the
///   output, which limits the change rates after the damping.
pub struct ControllerSetPoints<M: SimulationMode> {
    /// The apparent wind directions where the set points are given
    pub apparent_wind_directions_data: Vec<Float>,
    /// Optional angle of attack set points at each apparent wind direction
    pub angle_of_attack_data: Option<Vec<Float>>,
    /// Internal state set points, given in the units specified by `internal_state_set_point_type`
    pub internal_state_data: Option<Vec<Float>>,
    /// Defines the units of the internal state set point data
    pub internal_state_set_point_type: InternalStateSetPointType,
    /// Maximum absolute value of the wing internal state
    pub wing_internal_state_max_value: Option<Float>,
    /// If true, the local wing angle is set from the measured effective angle of attack
    pub use_effective_angle_of_attack: bool,
    /// Damping factors for the change of the output, in both modes
    pub damping_factors: DampingFactors,
    /// Limits on the change rates, only in the dynamic mode
    pub rate_limits: M::DynamicOnly<RateLimits>,
}
impl<M: SimulationMode> ControllerSetPoints<M> {
    /// Returns the local wing angle given by the set points, without any limit on the change
    pub fn target_local_wing_angle(&self, input: &ControllerInput) -> Float {
        if self.use_effective_angle_of_attack {
            self.get_local_wing_angle_effective(input)
        } else {
            self.get_local_wing_angle_geometric(input)
        }
    }

    /// Returns the angle of attack set point at the given apparent wind direction, or zero if no
    /// angle of attack data is given
    pub fn get_angle_of_attack_set_point(&self, apparent_wind_direction: Float) -> Float {
        if let Some(angle_data) = &self.angle_of_attack_data {
            linear_interpolation(
                apparent_wind_direction,
                &self.apparent_wind_directions_data,
                angle_data,
            )
        } else {
            0.0
        }
    }

    /// Returns the local wing angle that gives the angle of attack set point, based on the geometric
    /// angle between the apparent wind and the wing
    pub fn get_local_wing_angle_geometric(&self, input: &ControllerInput) -> Float {
        if self.angle_of_attack_data.is_some() {
            let set_point = input.loading * self.get_angle_of_attack_set_point(
                input.apparent_wind_direction
            );

            input.apparent_wind_direction - set_point
        } else {
            0.0
        }
    }

    /// Returns the local wing angle that gives the angle of attack set point, based on the error in
    /// the measured effective angle of attack
    pub fn get_local_wing_angle_effective(&self, input: &ControllerInput) -> Float {
        let angle_measurement = &input.angle_of_attack;

        if self.angle_of_attack_data.is_some() {
            let set_point = input.loading * self.get_angle_of_attack_set_point(
                input.apparent_wind_direction
            );

            let angle_error = wrap_angle(angle_measurement - set_point);

            wrap_angle(input.current_local_wing_angle + angle_error)
        } else {
            0.0
        }
    }

    /// Returns the internal state of the wing given by the set points, limited by the maximum
    /// value if given, but without any limit on the change
    pub fn target_internal_state(
        &self,
        wing_index: usize,
        line_force_model: &LineForceModel,
        input: &ControllerInput,
    ) -> Float {
        if self.internal_state_data.is_some() {
            let set_point = input.loading * self.get_internal_state_set_point(
                input.apparent_wind_direction
            );

            let internal_state = match self.internal_state_set_point_type {
                InternalStateSetPointType::Wing => set_point,
                InternalStateSetPointType::SectionModel => Self::wing_state_from_section_state(
                    set_point, wing_index, line_force_model, input
                ),
            };

            if let Some(max_value) = self.wing_internal_state_max_value {
                internal_state.abs().min(max_value) * internal_state.signum()
            } else {
                internal_state
            }
        } else {
            0.0
        }
    }

    /// Returns the local wing angle given by the set points, with the change from the current
    /// local wing angle reduced by the damping factor, if given
    pub fn damped_local_wing_angle(&self, input: &ControllerInput) -> Float {
        let target = self.target_local_wing_angle(input);

        match self.damping_factors.local_wing_angle {
            Some(factor) => damp_angle(input.current_local_wing_angle, target, factor),
            None => target,
        }
    }

    /// Returns the internal state given by the set points, limited by the maximum value if given,
    /// with the change from the current internal state reduced by the damping factor, if given
    pub fn damped_internal_state(
        &self,
        wing_index: usize,
        line_force_model: &LineForceModel,
        input: &ControllerInput,
    ) -> Float {
        let target = self.target_internal_state(wing_index, line_force_model, input);

        match self.damping_factors.wing_internal_state {
            Some(factor) => damp_value(input.current_internal_state, target, factor),
            None => target,
        }
    }

    /// Converts an internal state given in the units of the section model to the wing internal
    /// state, using the measured flow conditions as representative for the whole wing.
    pub fn wing_state_from_section_state(
        section_model_internal_state: Float,
        wing_index: usize,
        line_force_model: &LineForceModel,
        input: &ControllerInput,
    ) -> Float {
        match &line_force_model.section_models[wing_index] {
            SectionModel::SingleElementFoil(_) | SectionModel::MultiElementFoil(_) | SectionModel::EffectiveWindSensor => {
                section_model_internal_state
            },
            SectionModel::RotatingCylinder(_) => {
                // TODO: find a more elegant way of getting the diameter
                let diameter = line_force_model.chord_lengths[line_force_model.wing_indices[wing_index].clone()][0];

                RotatingCylinder::revolutions_per_second_from_spin_ratio(
                    section_model_internal_state,
                    diameter,
                    input.velocity
                )
            },
            SectionModel::ActiveAirFlowFoil(active_air_flow_foil) => {
                // TODO: find a more elegant way of reading the right projected area
                let area = line_force_model.projected_areas()[wing_index];

                active_air_flow_foil.wing_state_from_section_state(
                    section_model_internal_state,
                    input.velocity,
                    area,
                    line_force_model.internal_compartments[wing_index].nr_compartments(),
                    line_force_model.density
                )
            }
        }
    }

    /// Returns the internal state set point at the given apparent wind direction, or zero if no
    /// internal state data is given
    pub fn get_internal_state_set_point(&self, apparent_wind_direction: Float) -> Float {
        if let Some(internal_states_data) = &self.internal_state_data {
            linear_interpolation(
                apparent_wind_direction,
                &self.apparent_wind_directions_data,
                internal_states_data,
            )
        } else {
            0.0
        }
    }
}
