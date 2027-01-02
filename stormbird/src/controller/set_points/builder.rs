// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Builder for the set points of a sail, which does not depend on the simulation mode

use serde::{Deserialize, Serialize};

use super::{ControllerSetPoints, InternalStateSetPointType, DampingFactors, RateLimits};
use crate::common_utils::simulation_mode::SimulationMode;
use crate::error::Error;

use stormath::type_aliases::Float;

#[derive(Debug, Default, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Builder for the set points of a sail, that depend on the apparent wind direction.
///
/// The builder does not depend on the
/// [simulation mode](crate::common_utils::simulation_mode), and accepts all settings in both
/// modes. Settings that are only used in one mode are stated in their documentation; they are
/// allowed, but not used, in the other mode.
pub struct ControllerSetPointsBuilder {
    /// The apparent wind directions where the set points are given.
    ///
    /// **Note**: the controller measures the apparent wind direction for each wing as the angle from
    /// the chord to the velocity, around the span direction of the wing, in the plane normal to the
    /// span. This is not the same as in the wind environment, which measures it around the
    /// `wind_rotation_axis`. For sails built from the bottom to the top, with the default wind
    /// environment, the two have opposite signs, so a wind from starboard is negative here. Set
    /// points that are mirrored between positive and negative directions are not affected. This is
    /// a known inconsistency, which may be changed in a future version.
    ///
    /// The data is not wrapped around ±π. Outside the given directions, the closest set point is
    /// used, so the data should cover the full range from -π to π.
    pub apparent_wind_directions_data: Vec<Float>,
    /// Optional angle of attack set points at each apparent wind direction
    #[serde(default)]
    pub angle_of_attack_data: Option<Vec<Float>>,
    #[serde(default)]
    /// Internal state set points, given in the units specified by `internal_state_set_point_type`
    pub internal_state_data: Option<Vec<Float>>,
    #[serde(default)]
    /// Defines the units of the internal state set point data
    pub internal_state_set_point_type: InternalStateSetPointType,
    #[serde(default)]
    /// Maximum absolute value of the wing internal state, applied after any conversion from the
    /// set point data. The sign of the internal state is preserved. The meaning depends on the
    /// section model: e.g., revolutions per second for rotor sails, or the power for suction
    /// sails where the wing state is the power. For suction sails using
    /// `SuctionCoefficientDirect`, the wing state, and therefore this value, is the suction
    /// coefficient.
    pub wing_internal_state_max_value: Option<Float>,
    /// If true, the local wing angle is set from the measured effective angle of attack. If false,
    /// it is set from the geometric angle between the apparent wind and the wing.
    #[serde(default)]
    pub use_effective_angle_of_attack: bool,
    /// Optional maximum change rate of the local wing angle, per unit time. Only used in the
    /// dynamic mode.
    #[serde(default)]
    pub max_local_wing_angle_change_rate: Option<Float>,
    #[serde(default)]
    /// Maximum change rate of the wing internal state, per unit time. Applied after any
    /// conversion from the set point data, so the units follow the wing internal state, e.g.,
    /// power per second for suction sails where the wing state is the power. Only used in the
    /// dynamic mode.
    pub wing_internal_state_max_change_rate: Option<Float>,
    /// Optional damping factor for the change of the local wing angle, larger than zero and at
    /// most one. In each update, only this part of the change from the current local wing angle
    /// towards the value given by the set points is used, along the shortest way around the
    /// circle. Used in both modes, before any rate limit. Off by default, which uses the full
    /// change (the same as one).
    ///
    /// The damping can stabilize a controller where the output affects its own input, e.g., the
    /// effective angle of attack controller. In the steady mode, a damped controller needs more
    /// controller iterations to converge (`max_controller_iterations` in the settings of the
    /// complete sail model).
    #[serde(default)]
    pub local_wing_angle_damping_factor: Option<Float>,
    /// Optional damping factor for the change of the wing internal state, larger than zero and at
    /// most one. As `local_wing_angle_damping_factor`, but for the internal state, applied after
    /// the maximum value and before any rate limit.
    #[serde(default)]
    pub wing_internal_state_damping_factor: Option<Float>,
}

impl ControllerSetPointsBuilder {
    /// Builds the set points in the given [simulation mode](crate::common_utils::simulation_mode).
    /// The change rate limits are only kept in the dynamic mode.
    ///
    /// # Errors
    /// If a damping factor is not larger than zero and at most one. The settings are checked in
    /// both modes.
    pub fn build<M: SimulationMode>(&self) -> Result<ControllerSetPoints<M>, Error> {
        for (name, damping_factor) in [
            ("local_wing_angle_damping_factor", self.local_wing_angle_damping_factor),
            ("wing_internal_state_damping_factor", self.wing_internal_state_damping_factor),
        ] {
            if let Some(factor) = damping_factor {
                if !(factor > 0.0 && factor <= 1.0) {
                    return Err(Error::invalid_input(format!(
                        "{} in the controller set points must be larger than zero and at most \
                        one, got {}", name, factor
                    )));
                }
            }
        }

        Ok(ControllerSetPoints {
            apparent_wind_directions_data: self.apparent_wind_directions_data.clone(),
            angle_of_attack_data: self.angle_of_attack_data.clone(),
            internal_state_data: self.internal_state_data.clone(),
            internal_state_set_point_type: self.internal_state_set_point_type.clone(),
            wing_internal_state_max_value: self.wing_internal_state_max_value,
            use_effective_angle_of_attack: self.use_effective_angle_of_attack,
            damping_factors: DampingFactors {
                local_wing_angle: self.local_wing_angle_damping_factor,
                wing_internal_state: self.wing_internal_state_damping_factor,
            },
            rate_limits: M::dynamic_only(|| RateLimits {
                max_local_wing_angle: self.max_local_wing_angle_change_rate,
                max_wing_internal_state: self.wing_internal_state_max_change_rate,
            }),
        })
    }
}
