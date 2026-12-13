// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the controller in the steady mode, i.e., `Controller<Steady>`. The output only
//! depends on the inputs, and the controller has no state that changes.

use crate::common_utils::simulation_mode::Steady;
use crate::line_force_model::LineForceModel;

use super::Controller;
use super::input::ControllerInput;
use super::output::ControllerOutput;

use stormath::type_aliases::Float;

impl Controller<Steady> {
    /// Returns the new local wing angle for each wing
    pub fn get_local_wing_angles(
        &self,
        inputs: &[ControllerInput],
        line_force_model: &LineForceModel,
    ) -> Vec<Float> {
        (0..line_force_model.nr_wings()).map(
            |wing_index| self.set_points[wing_index].get_local_wing_angle(&inputs[wing_index])
        ).collect()
    }

    /// Returns the new internal state for each wing
    pub fn get_internal_states(
        &self,
        inputs: &[ControllerInput],
        line_force_model: &LineForceModel,
    ) -> Vec<Float> {
        (0..line_force_model.nr_wings()).map(
            |wing_index| self.set_points[wing_index].get_internal_state(
                wing_index, line_force_model, &inputs[wing_index]
            )
        ).collect()
    }

    /// Returns the output of the controller for the given inputs, with the damping of the set
    /// points, if given. The output only depends on the inputs, as the steady controller has no
    /// state. See [`target_output`](Self::target_output) for the output without damping.
    pub fn output(
        &self,
        inputs: &[ControllerInput],
        line_force_model: &LineForceModel,
    ) -> ControllerOutput {
        ControllerOutput {
            local_wing_angles: self.get_local_wing_angles(inputs, line_force_model),
            internal_states: self.get_internal_states(inputs, line_force_model),
        }
    }
}
