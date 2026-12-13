// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Implementations of a controller for wind propulsion devices intended to be used together
//! with the simulation models in the library.
//!
//! The controller has a [simulation mode](crate::common_utils::simulation_mode), chosen when it
//! is built, e.g., `builder.build::<Steady>(&line_force_model)`:
//!
//! - `Controller<Steady>`: the output only depends on the inputs, see the steady methods in
//!   [`steady`], e.g., [`output`](Controller::output).
//! - `Controller<Dynamic>`: the controller is updated in the time domain, with input filters,
//!   change rate limits, a start time and a number of time steps between the updates, see the
//!   dynamic methods in [`dynamic`], e.g., [`update`](Controller::update).

/// Builder for the controller
pub mod builder;
/// Input to the controller
pub mod input;
/// Output from the controller
pub mod output;
/// Measurement of representative flow conditions on the sails
pub mod measurements;
/// Moving average filter for the input to the controller
pub mod input_filter;
/// Set points for the controller
pub mod set_points;
/// Re-exports of commonly used structures, to simplify imports
pub mod prelude;
/// The methods of the controller in the steady mode
pub mod steady;
/// The methods of the controller in the dynamic mode
pub mod dynamic;

use crate::common_utils::simulation_mode::SimulationMode;
use crate::line_force_model::LineForceModel;
use input::ControllerInput;
use output::ControllerOutput;
use set_points::ControllerSetPoints;
use measurements::SpanwiseMeasurement;

pub use dynamic::DynamicState;

#[derive(Debug, Clone)]
/// A controller that sets the local wing angles and internal states of the sails, based on the
/// measured flow conditions and the set points for each sail.
///
/// The type parameter is the [simulation mode](crate::common_utils::simulation_mode). The settings
/// and the state that are only used in a time-domain simulation are in [`DynamicState`], which
/// only exists in the dynamic mode. See the [module documentation](self).
pub struct Controller<M: SimulationMode> {
    /// Vector containing the set points for all the sails
    pub set_points: Vec<ControllerSetPoints<M>>,
    /// Structure defining how to measure the representative flow conditions on the sail
    pub spanwise_measurement: SpanwiseMeasurement,
    /// Switch to determine which velocity to use when measuring the apparent wind direction
    pub use_input_velocity_for_apparent_wind_direction: bool,
    /// The time-domain settings and state, only in the dynamic mode
    pub dynamic_state: M::DynamicOnly<DynamicState>,
}

impl<M: SimulationMode> Controller<M> {
    /// Returns the output given by the set points for the given inputs, without any damping or
    /// limit on the change, i.e., the value that the controller moves towards. With the damping
    /// factors off, this is the same as the output of a steady controller.
    pub fn target_output(
        &self,
        inputs: &[ControllerInput],
        line_force_model: &LineForceModel,
    ) -> ControllerOutput {
        let nr_wings = line_force_model.nr_wings();

        ControllerOutput {
            local_wing_angles: (0..nr_wings).map(
                |wing_index| self.set_points[wing_index].target_local_wing_angle(&inputs[wing_index])
            ).collect(),
            internal_states: (0..nr_wings).map(
                |wing_index| self.set_points[wing_index].target_internal_state(
                    wing_index, line_force_model, &inputs[wing_index]
                )
            ).collect(),
        }
    }
}
