// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the set points in the dynamic mode, i.e., `ControllerSetPoints<Dynamic>`: the
//! value given by the set points, with the damping and the rate limits over the time that the
//! controller was active since its last output.

use super::{ControllerSetPoints, limit_angle, limit_value};
use crate::controller::input::ControllerInput;
use crate::common_utils::simulation_mode::Dynamic;
use crate::line_force_model::LineForceModel;

use stormath::type_aliases::Float;

impl ControllerSetPoints<Dynamic> {
    /// Returns the new local wing angle, with the damping and the maximum change rate if given. The
    /// `time_step` is the time that the change rate is limited over, see
    /// [`Controller::update`](crate::controller::Controller::update).
    pub fn get_local_wing_angle(&self, input: &ControllerInput, time_step: Float) -> Float {
        let local_wing_angle = self.damped_local_wing_angle(input);

        match self.rate_limits.max_local_wing_angle {
            Some(max_change_rate) => limit_angle(
                input.current_local_wing_angle,
                local_wing_angle,
                max_change_rate * time_step
            ),
            None => local_wing_angle,
        }
    }

    /// Returns the new internal state of the wing, limited by the maximum value, with the damping
    /// and limited by the change rate, if given. The `time_step` is the time that the change rate
    /// is limited over, see [`Controller::update`](crate::controller::Controller::update).
    pub fn get_internal_state(
        &self,
        wing_index: usize,
        line_force_model: &LineForceModel,
        input: &ControllerInput,
        time_step: Float
    ) -> Float {
        let internal_state = self.damped_internal_state(wing_index, line_force_model, input);

        match self.rate_limits.max_wing_internal_state {
            // Without internal state data, the internal state is zero, without a limit on the
            // change
            Some(max_change_rate) if self.internal_state_data.is_some() => limit_value(
                input.current_internal_state,
                internal_state,
                max_change_rate * time_step
            ),
            _ => internal_state,
        }
    }
}
