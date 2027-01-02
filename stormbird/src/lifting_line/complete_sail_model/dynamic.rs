// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the complete sail model in the dynamic mode, i.e., for
//! `CompleteSailModel<Dynamic>`: time steps of the lifting line simulation, and the updates of the
//! controller in the time domain.

use stormath::{
    type_aliases::Float,
    spatial_vector::SpatialVector,
};

use crate::common_utils::motion::MotionInput;
use crate::common_utils::simulation_mode::Dynamic;
use crate::common_utils::results::simulation::SimulationResult;
use crate::controller::input::ControllerInput;
use crate::wind::wind_condition::WindCondition;
use crate::error::Error;

use super::CompleteSailModel;

impl CompleteSailModel<Dynamic> {
    /// Sets the motion of the ship for the next time step, see
    /// [`Simulation::set_motion`](crate::lifting_line::simulation::Simulation::set_motion). The
    /// pose is relative to a reference frame that moves with the ship velocity, which is given as a
    /// scalar ship speed in each call to the model (see
    /// [`reference_frame_velocity_from_ship_speed`](CompleteSailModel::reference_frame_velocity_from_ship_speed)).
    /// The motion input therefore only contains the rest of the motion, e.g., the heading, the
    /// heel, and the seakeeping motion. Cases that need a general reference frame velocity, e.g.,
    /// with drift or a current, can use the lifting line simulation directly.
    pub fn set_motion(&mut self, motion: MotionInput) -> Result<(), Error> {
        self.lifting_line_simulation.set_motion(motion)
    }

    /// Sets the local wing angles of the sails as initial values, so that the wing angle rates of
    /// the next time step are zero, see
    /// [`Simulation::set_initial_local_wing_angles`](crate::lifting_line::simulation::Simulation::set_initial_local_wing_angles).
    /// Use [`set_local_wing_angles`](CompleteSailModel::set_local_wing_angles) for changes during a
    /// simulation.
    pub fn set_initial_local_wing_angles(&mut self, local_wing_angles: &[Float]) {
        self.lifting_line_simulation.set_initial_local_wing_angles(local_wing_angles);
    }

    /// The freestream velocity for the next time step, in world axes, at the freestream velocity
    /// points of the lifting line simulation: the true wind from the wind condition at the given
    /// time (see [`true_wind_velocity`](CompleteSailModel::true_wind_velocity)), with the inflow
    /// corrections, if any, applied with the motion that the next time step will use (see
    /// [`apply_inflow_corrections`](CompleteSailModel::apply_inflow_corrections)). The motion is
    /// the pending motion input, with the reference frame velocity from the ship speed, see
    /// [`Simulation::motion_preview`](crate::lifting_line::simulation::Simulation::motion_preview).
    ///
    /// This is the freestream that [`do_step`](Self::do_step) gives to the simulation, with the
    /// same arguments.
    pub fn freestream_velocity(
        &mut self,
        wind_condition: &WindCondition,
        time: Float,
        time_step: Float,
        ship_speed: Float,
    ) -> Vec<SpatialVector> {
        let mut freestream_velocity = self.true_wind_velocity(wind_condition, time);

        if self.inflow_corrections.is_some() {
            let reference_frame_velocity = self.reference_frame_velocity_from_ship_speed(ship_speed);

            let motion = self.lifting_line_simulation.motion_preview(
                time_step,
                reference_frame_velocity,
            );

            self.apply_inflow_corrections(&mut freestream_velocity, &motion);
        }

        freestream_velocity
    }

    /// Simulate a condition for the sail, specified by a wind condition and a ship speed, from
    /// time zero to the end time
    pub fn do_multiple_steps(
        &mut self,
        end_time: Float,
        time_step: Float,
        wind_condition: &WindCondition,
        ship_speed: Float,
    ) -> Vec<SimulationResult> {
        let mut results = Vec::new();

        self.lifting_line_simulation.restart(); // Make sure the wake is re-initialized

        let mut current_time = 0.0;

        while current_time < end_time {
            results.push(
                self.do_step(
                    current_time,
                    time_step,
                    wind_condition,
                    ship_speed,
                )
            );

            current_time += time_step;
        }

        results
    }

    /// Runs a single time step of the lifting line simulation, with the motion set with
    /// [`set_motion`](CompleteSailModel::set_motion), if any, and the reference frame velocity
    /// from the ship speed (see
    /// [`reference_frame_velocity_from_ship_speed`](CompleteSailModel::reference_frame_velocity_from_ship_speed)),
    /// with the pose of the time step, and the freestream from
    /// [`freestream_velocity`](Self::freestream_velocity). The controller is not applied.
    pub fn do_step(
        &mut self,
        current_time: Float,
        time_step: Float,
        wind_condition: &WindCondition,
        ship_speed: Float
    ) -> SimulationResult {
        let reference_frame_velocity = self.reference_frame_velocity_from_ship_speed(ship_speed);

        let freestream_velocity = self.freestream_velocity(
            wind_condition, current_time, time_step, ship_speed
        );

        self.lifting_line_simulation.do_step(
            current_time,
            time_step,
            &freestream_velocity,
            reference_frame_velocity,
        )
    }

    /// Updates the controller, based on the freestream velocity from the given wind condition and
    /// ship speed, see [`apply_controller_based_on_freestream`](Self::apply_controller_based_on_freestream)
    pub fn apply_controller_based_on_wind_condition(
        &mut self,
        current_time: Float,
        time_step: Float,
        wind_condition: &WindCondition,
        ship_speed: Float,
        controller_loading: Float,
    ) {
        let freestream_velocity = self.freestream_velocity(
            wind_condition, current_time, time_step, ship_speed
        );

        self.apply_controller_based_on_freestream(
            current_time,
            time_step,
            controller_loading,
            ship_speed,
            &freestream_velocity
        );
    }

    /// Updates the controller, based on the given freestream velocity (the air velocity at the
    /// freestream points, with the inflow corrections, see
    /// [`freestream_velocity`](Self::freestream_velocity)) and ship speed. Does nothing if there is no controller. The controller input is given by
    /// [`controller_inputs_from_freestream`](Self::controller_inputs_from_freestream).
    ///
    /// This is an update before a time step: the new settings are used in the next
    /// [`do_step`](Self::do_step), and `time_step` is the length of that step, which the change
    /// rates of the controller are limited over.
    pub fn apply_controller_based_on_freestream(
        &mut self,
        current_time: Float,
        time_step: Float,
        loading: Float,
        ship_speed: Float,
        freestream_velocity: &[SpatialVector]
    ) {
        if !self.has_controller() {
            return;
        }

        let controller_inputs = self.controller_inputs_from_freestream(
            time_step, loading, ship_speed, freestream_velocity
        );

        self.update_controller(current_time, time_step, &controller_inputs);
    }

    /// The controller input from the given freestream velocity (the air velocity at the freestream
    /// points, with the inflow corrections, see [`freestream_velocity`](Self::freestream_velocity))
    /// and ship speed, for the next time step.
    ///
    /// The input is measured on the felt freestream velocity at the control points, without the
    /// induced velocities, and with the motion that the next
    /// time step will use: the pending motion input (see
    /// [`Simulation::motion_preview`](crate::lifting_line::simulation::Simulation::motion_preview)), with the reference
    /// frame velocity from the ship speed, and the wing angle rates from the current local wing
    /// angles. It is therefore the same felt velocity as the `solver_input_ctrl_points_velocity` of
    /// the result of the next [`do_step`](Self::do_step) with the same `time_step` and ship speed,
    /// as long as the local wing angles are not changed in between. When the controller changes
    /// the wing angles, the rate from that change is not part of its own input.
    pub fn controller_inputs_from_freestream(
        &self,
        time_step: Float,
        loading: Float,
        ship_speed: Float,
        freestream_velocity: &[SpatialVector]
    ) -> Vec<ControllerInput> {
        let reference_frame_velocity = self.reference_frame_velocity_from_ship_speed(ship_speed);

        let motion = self.lifting_line_simulation.motion_preview(
            time_step,
            reference_frame_velocity,
        );

        let line_force_model = &self.lifting_line_simulation.line_force_model;

        let felt_velocity = Self::felt_ctrl_points_velocity(
            line_force_model, freestream_velocity, &motion
        );

        ControllerInput::new_from_velocity(
            loading,
            line_force_model,
            &felt_velocity,
            self.spanwise_measurement(),
        )
    }

    /// Updates the controller, based on the result of a simulation. Does nothing if there is no
    /// controller.
    ///
    /// This is an update after a time step: the new settings are first used in the next time step,
    /// so `time_step` must be the length of the *next* time step, i.e., the time until the
    /// settings are used, which the change rates of the controller are limited over.
    pub fn apply_controller_based_on_simulation_result(
        &mut self,
        current_time: Float,
        time_step: Float,
        loading: Float,
        simulation_result: &SimulationResult
    ) {
        if !self.has_controller() {
            return;
        }

        let controller_inputs = self.flow_measurements_from_simulation_result(
            loading,
            simulation_result
        );

        self.update_controller(current_time, time_step, &controller_inputs);
    }

    /// Updates the controller with the given inputs, and applies the output to the line force
    /// model, if there is any output. Does nothing if there is no controller. See
    /// [`Controller::update`](crate::controller::Controller::update) for the `time` and the
    /// `time_step`: the `time_step` is the length of the time step that the new settings are
    /// applied over.
    pub fn update_controller(
        &mut self,
        current_time: Float,
        time_step: Float,
        controller_inputs: &[ControllerInput]
    ) {
        let Some(controller) = &mut self.controller else {
            return;
        };

        let controller_output = controller.update(
            current_time,
            time_step,
            controller_inputs,
            &self.lifting_line_simulation.line_force_model
        );

        if let Some(output) = &controller_output {
            self.lifting_line_simulation.line_force_model.set_controller_output(
                output
            );
        }
    }
}
