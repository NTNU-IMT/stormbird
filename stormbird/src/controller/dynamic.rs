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
    /// The sum of the time steps of the calls to [`update`](Controller::update) where the
    /// controller was active, since the last output, including the current call once it is added.
    /// The change rates are limited over this time: the output is only changed every
    /// `time_steps_between_updates` time step, so the change that is allowed over these steps is
    /// applied at once, while the time before the `start_time`, where the output is held, is not
    /// counted.
    pub active_time_since_last_output: Float,
    /// Optional moving average filters for the input, one for each wing
    pub input_filters: Option<Vec<ControllerInputFilter>>,
}

impl Controller<Dynamic> {
    /// Returns the new local wing angle for each wing. The `time_step` is the time that the change
    /// rates are limited over, see [`update`](Self::update).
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

    /// Returns the new internal state for each wing. The `time_step` is the time that the change
    /// rates are limited over, see [`update`](Self::update).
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
    ///
    /// # Arguments
    /// * `time` - the time of the call, used to schedule the updates (the `start_time`)
    /// * `time_step` - the length of the time step that the output of this call is applied over,
    ///   which the change rates are limited with. For an update before a time step, where the
    ///   output is used in that step (e.g., from the freestream), it is the length of that step.
    ///   For an update after a time step, where the output is first used in the next step (e.g.,
    ///   from the simulation result), it is the length of the next step.
    /// * `inputs` - the measured flow conditions of each wing
    /// * `line_force_model` - the line force model that the output is for
    ///
    /// The change rates are limited over the sum of the time steps of the calls since the last
    /// output, where the controller was active. Before the `start_time`, the output is held and
    /// the time is not counted, so the first change after the start time is limited to a single
    /// time step. Time steps where the controller is not called are not counted either.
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

        // The output of the first call is always used, and the controller is active from the
        // start time. The output is held between the updates, so the change rates are limited over
        // the time steps since the last output.
        if first_time_step || initialization_done {
            state.active_time_since_last_output += time_step;
        }

        if first_time_step || (time_to_update && initialization_done) {
            let rate_limit_time = state.active_time_since_last_output;

            state.active_time_since_last_output = 0.0;

            let local_wing_angles = self.get_local_wing_angles(
                rate_limit_time, inputs, line_force_model
            );
            let internal_states = self.get_internal_states(
                rate_limit_time, inputs, line_force_model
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
