// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the controller in the dynamic mode, i.e., `Controller<Dynamic>`, which is
//! updated in the time domain.

use crate::common_utils::simulation_mode::Dynamic;
use crate::line_force_model::LineForceModel;

use super::Controller;
use super::input::ControllerInput;
use super::output::ControllerOutput;
use super::input_filter::ControllerInputFilter;

use stormath::type_aliases::Float;

#[derive(Debug, Clone)]
/// The settings and the state of the controller that are only used in a time-domain simulation,
/// i.e., in `Controller<Dynamic>`.
pub struct DynamicState {
    /// How often to update the controller
    pub time_steps_between_updates: usize,
    /// When to start using the controller
    pub start_time: Float,
    /// Internal variable to keep track of the number of time steps executed
    pub time_step_index: usize,
    /// Time of the last update of the output. None before the first update. Used to limit the
    /// change rates over the time since the last update, rather than a single time step, as the
    /// output is only changed every `time_steps_between_updates` time step.
    pub last_update_time: Option<Float>,
    /// Optional moving average filters for the input, one for each wing
    pub input_filters: Option<Vec<ControllerInputFilter>>,
}

impl Controller<Dynamic> {
    /// Returns the new local wing angle for each wing. The `time_step` is the time since the last
    /// change of the output, which limits the change rates.
    pub fn get_local_wing_angles(
        &self,
        time_step: Float,
        inputs: &[ControllerInput],
        line_force_model: &LineForceModel,
    ) -> Vec<Float> {
        (0..line_force_model.nr_wings()).map(
            |wing_index| self.set_points[wing_index].get_local_wing_angle(
                &inputs[wing_index], time_step
            )
        ).collect()
    }

    /// Returns the new internal state for each wing. The `time_step` is the time since the last
    /// change of the output, which limits the change rates.
    pub fn get_internal_states(
        &self,
        time_step: Float,
        inputs: &[ControllerInput],
        line_force_model: &LineForceModel,
    ) -> Vec<Float> {
        (0..line_force_model.nr_wings()).map(
            |wing_index| self.set_points[wing_index].get_internal_state(
                wing_index, line_force_model, &inputs[wing_index], time_step
            )
        ).collect()
    }

    /// Updates the controller. Returns the new output if it is time to update, and `None` otherwise.
    ///
    /// If the controller has input filters, the inputs are added to the filters at every call, and
    /// the output is computed from the filtered inputs.
    pub fn update(
        &mut self,
        time: Float,
        time_step: Float,
        inputs: &[ControllerInput],
        line_force_model: &LineForceModel,
    ) -> Option<ControllerOutput> {
        let state = &mut self.dynamic_state;

        let filtered_inputs: Option<Vec<ControllerInput>> = state.input_filters.as_mut().map(
            |filters| filters.iter_mut()
                .zip(inputs)
                .map(|(filter, input)| filter.filter(input))
                .collect()
        );

        let inputs = filtered_inputs.as_deref().unwrap_or(inputs);
        let initialization_done = time >= state.start_time;
        let time_to_update = state.time_step_index % state.time_steps_between_updates == 0;
        let first_time_step = state.time_step_index == 0;

        // Increment the counter
        state.time_step_index += 1;

        if first_time_step || (time_to_update && initialization_done) {
            // The output is kept constant between the updates, so the change rates are limited
            // over the time since the last update. The time step is used for the first update, and
            // if the time has not increased, e.g., if a simulation is restarted from an earlier
            // time.
            let time_since_last_update = match state.last_update_time {
                Some(last_update_time) if time > last_update_time => time - last_update_time,
                _ => time_step,
            };

            state.last_update_time = Some(time);

            let local_wing_angles = self.get_local_wing_angles(
                time_since_last_update, inputs, line_force_model
            );
            let internal_states = self.get_internal_states(
                time_since_last_update, inputs, line_force_model
            );

            return Some(
                ControllerOutput {
                    local_wing_angles,
                    internal_states
                }
            )
        }

        None
    }
}
