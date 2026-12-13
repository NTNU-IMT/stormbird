// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the set points in the steady mode, i.e., `ControllerSetPoints<Steady>`: the
//! value given by the set points, with the damping, without a time step.

use super::ControllerSetPoints;
use crate::controller::input::ControllerInput;
use crate::common_utils::simulation_mode::Steady;
use crate::line_force_model::LineForceModel;

use stormath::type_aliases::Float;

impl ControllerSetPoints<Steady> {
    /// Returns the new local wing angle, with the damping if given
    pub fn get_local_wing_angle(&self, input: &ControllerInput) -> Float {
        self.damped_local_wing_angle(input)
    }

    /// Returns the new internal state of the wing, limited by the maximum value and with the
    /// damping if given
    pub fn get_internal_state(
        &self,
        wing_index: usize,
        line_force_model: &LineForceModel,
        input: &ControllerInput,
    ) -> Float {
        self.damped_internal_state(wing_index, line_force_model, input)
    }
}
