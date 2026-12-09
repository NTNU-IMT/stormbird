// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The methods of the complete sail model in the steady mode, i.e., for
//! `CompleteSailModel<Steady>`: simulations of steady-state conditions, with and without an
//! optimization of the controller loading.

use stormath::frame::FrameVector;
use stormath::{
    type_aliases::Float,
    array_generation,
};

use crate::common_utils::frames::World;
use crate::common_utils::motion::{AppliedMotion, PoseInput};
use crate::common_utils::simulation_mode::Steady;
use crate::common_utils::forces_and_moments::IntegratedValues;
use crate::common_utils::results::{
    simulation::SimulationResult,
    simplfied::SingleSailResult,
};
use crate::controller::{
    input::ControllerInput,
    output::ControllerOutput,
};
use crate::line_force_model::LineForceModel;
use crate::wind::wind_condition::WindCondition;

use super::CompleteSailModel;

impl CompleteSailModel<Steady> {
    /// The time step used in the iterations of the steady-state simulations
    const STEADY_STATE_TIME_STEP: Float = 1.0;

    /// Sets the pose of the ship, e.g., the heading and the heel, which is used by the following
    /// simulations. The pose is relative to a reference frame that moves with the ship velocity,
    /// which is given as a scalar ship speed in each simulation (see
    /// [`reference_frame_velocity_from_ship_speed`](CompleteSailModel::reference_frame_velocity_from_ship_speed)).
    ///
    /// The pose is applied at once, so the freestream velocity points and the
    /// [direction of the ship](CompleteSailModel::ship_direction) follow it. A steady model has no
    /// other motion than the ship speed.
    pub fn set_pose(&mut self, pose: PoseInput) {
        self.lifting_line_simulation.line_force_model.set_pose(pose.pose());
    }

    /// Runs multiple `simulate` calls with different loadings, and chooses
    /// the best one based on the maximum effective power, i.e., the delivered power (the thrust
    /// times the ship speed) minus the input power. The thrust is the total force on the sails
    /// along the `thrust_direction`, both in the body frame, so it follows the ship when the ship
    /// is rotated.
    ///
    /// Without a controller, the loading has no effect, so only a single simulation is run.
    pub fn simulate_optimal(
        &mut self,
        wind_condition: &WindCondition,
        ship_speed: Float,
        max_loading: Float
    ) -> SimulationResult {
        let reference_frame_velocity = self.reference_frame_velocity_from_ship_speed(ship_speed);

        self.simulate_optimal_for_ship_speed(
            wind_condition,
            reference_frame_velocity,
            ship_speed,
            max_loading
        )
    }

    /// Same as [`simulate_optimal`](Self::simulate_optimal),
    /// but with a general velocity of the ship, given as the reference frame velocity in world
    /// axes. The ship speed in the delivered power is the component of the velocity along the
    /// `thrust_direction`, in body axes.
    pub fn simulate_optimal_with_reference_frame_velocity(
        &mut self,
        wind_condition: &WindCondition,
        reference_frame_velocity: FrameVector<World>,
        max_loading: Float
    ) -> SimulationResult {
        let body_velocity = self.lifting_line_simulation.line_force_model.pose.inverse()
            .apply_vector(reference_frame_velocity);

        let ship_speed_along_thrust = body_velocity.raw().dot(
            self.settings.thrust_direction.normalize()
        );

        self.simulate_optimal_for_ship_speed(
            wind_condition,
            reference_frame_velocity,
            ship_speed_along_thrust,
            max_loading
        )
    }

    /// Implementation of the optimal steady state simulation, where the ship speed is the speed
    /// used to compute the delivered power
    fn simulate_optimal_for_ship_speed(
        &mut self,
        wind_condition: &WindCondition,
        reference_frame_velocity: FrameVector<World>,
        ship_speed: Float,
        max_loading: Float
    ) -> SimulationResult {
        let loadings_to_test = if self.has_controller() {
            array_generation::linspace(
                0.0,
                max_loading,
                self.settings.nr_loadings_to_test_during_optimization
            )
        } else {
            vec![max_loading]
        };

        let nr_loadings_to_test = loadings_to_test.len();

        let mut results: Vec<SimulationResult> = Vec::with_capacity(nr_loadings_to_test);
        let mut effective_power: Vec<Float> = Vec::with_capacity(nr_loadings_to_test);

        let mut max_effective_power = Float::NEG_INFINITY;
        let mut best_index = 0;

        for i in 0..nr_loadings_to_test {
            let result = self.simulate_with_reference_frame_velocity(
                wind_condition,
                reference_frame_velocity,
                loadings_to_test[i]
            );

            // The result and the thrust direction are both in the body frame, so the thrust follows
            // the ship when it is rotated
            let thrust = result.integrated_forces_sum().dot(
                self.settings.thrust_direction.normalize()
            );
            let delivered_power = thrust * ship_speed;
            let input_power = result.input_power_sum();

            effective_power.push(delivered_power - input_power);

            if effective_power[i] > max_effective_power {
                max_effective_power = effective_power[i];
                best_index = i;
            }

            results.push(
              result
            );
        }

        let mut best_result = results[best_index].clone();

        // Set all integrated values to zero if the sails are not providing any useful work AND they
        // are set to be retractable
        if max_effective_power < 0.0 && self.settings.retractable {
            let nr_wings = best_result.nr_of_wings();

            best_result.input_power = vec![0.0; nr_wings];
            best_result.integrated_forces = vec![IntegratedValues::default(); nr_wings];
            best_result.integrated_moments = vec![IntegratedValues::default(); nr_wings];
        }

        best_result
    }

    /// The main interface to use the sail model in steady state conditions.
    ///
    /// With a controller, the model alternates between running the simulation and updating the
    /// controller until the local wing angles and internal states converge. Without a controller,
    /// a single simulation is run with the current local wing angles and internal states.
    ///
    /// The simulation is a true steady state, which is independent of earlier calls:
    /// - The ship is at the current pose (see [`set_pose`](Self::set_pose)), and moves with the
    ///   ship speed, without any other motion.
    /// - The controller is applied with [`Controller::steady_state_output`](crate::controller::Controller::steady_state_output), which gives the set
    ///   points directly. Settings that are only meaningful in the time domain, i.e., input
    ///   filters, rate limits, the number of time steps between updates and the start time, are not
    ///   used, and the internal state of the controller is not changed.
    /// - The steady part of the wind condition is used, so any gusts are neglected.
    /// - The dynamic stall models, if any, are reset before each iteration, so that they give the
    ///   static values.
    /// - The time history of the simulation (the
    ///   [kinematics tracker](crate::lifting_line::simulation::Simulation::kinematics)) is neither used nor changed, so
    ///   the flow acceleration (added mass) is zero. See
    ///   [`do_steady_state_step`](crate::lifting_line::simulation::Simulation::do_steady_state_step).
    ///
    /// **Note**: the rest of the state is not restored: the wake (also a dynamic wake) and the
    /// dynamic stall models are updated by the iterations, and the local wing angles and internal
    /// states are left at the steady-state controller output.
    ///
    /// # Arguments
    /// - `wind_condition`: structure containing variables defining the wind condition.
    /// - `ship_speed`: The speed of the ship in m/s, along the
    ///   [direction of the ship](CompleteSailModel::ship_direction)
    /// - `controller_loading`: the loading of the controller, meaning how close to the max angle of
    ///   attack/max spin ratio/max flap angle/max suction rate the sail should be operated at. 1.0
    ///   means max values, while 0.0 means sails in neutral position
    pub fn simulate(
        &mut self,
        wind_condition: &WindCondition,
        ship_speed: Float,
        controller_loading: Float
    ) -> SimulationResult {
        let reference_frame_velocity = self.reference_frame_velocity_from_ship_speed(ship_speed);

        self.simulate_with_reference_frame_velocity(
            wind_condition,
            reference_frame_velocity,
            controller_loading
        )
    }

    /// Same as [`simulate`](Self::simulate), but with
    /// a general velocity of the ship, given as the reference frame velocity in world axes, e.g.,
    /// from an external motion simulation.
    ///
    /// # Panics
    /// If the reference frame velocity has a component normal to the symmetry plane of the wake.
    pub fn simulate_with_reference_frame_velocity(
        &mut self,
        wind_condition: &WindCondition,
        reference_frame_velocity: FrameVector<World>,
        controller_loading: Float
    ) -> SimulationResult {
        self.lifting_line_simulation
            .check_reference_frame_velocity(reference_frame_velocity)
            .expect("The reference frame velocity is not valid for the symmetry plane");

        let loading_used = controller_loading.clamp(0.0, 1.0);

        let freestream_velocity = self.freestream_velocity_internal(wind_condition, None);

        // Apply initial controller settings based on the wind conditions alone, which neglects the
        // lift-induced velocities.
        if let Some(controller) = &self.controller {
            let line_force_model = &self.lifting_line_simulation.line_force_model;

            let motion = AppliedMotion::at_rest(
                line_force_model.pose,
                line_force_model.rotation_type,
                reference_frame_velocity,
                line_force_model.nr_wings(),
            );

            let felt_velocity = Self::felt_ctrl_points_velocity(
                line_force_model, &freestream_velocity, &motion
            );

            let controller_inputs = ControllerInput::new_from_velocity(
                loading_used,
                line_force_model,
                &felt_velocity,
                &controller.spanwise_measurement,
            );

            let output = controller.steady_state_output(
                &controller_inputs,
                line_force_model
            );

            self.lifting_line_simulation.line_force_model.set_controller_output(&output);
        }

        let mut iteration = 0;

        loop {
            let line_force_model = &self.lifting_line_simulation.line_force_model;

            let wing_angles_before = line_force_model.local_wing_angles.clone();
            let internal_states_before = Self::representative_internal_states(line_force_model);

            // The iterations are not a time history, so the dynamic stall models, if any, should
            // give static values
            self.lifting_line_simulation.line_force_model.reset_dynamic_stall();

            // The iterations are not a time history either, so the kinematics tracker is bypassed:
            // no flow acceleration and no velocities from the history
            let result = self.lifting_line_simulation.do_steady_state_step(
                iteration as Float,
                Self::STEADY_STATE_TIME_STEP,
                &freestream_velocity,
                reference_frame_velocity,
            );

            iteration += 1;

            let Some(controller) = &self.controller else {
                return result;
            };

            let controller_inputs = self.flow_measurements_from_simulation_result(
                loading_used,
                &result
            );

            let output = controller.steady_state_output(
                &controller_inputs,
                &self.lifting_line_simulation.line_force_model
            );

            let converged = self.controller_output_is_converged(
                &output,
                &wing_angles_before,
                &internal_states_before
            );

            if converged || iteration >= self.settings.max_controller_iterations {
                return result;
            }

            self.lifting_line_simulation.line_force_model.set_controller_output(&output);
        }
    }

    /// Returns the representative value of the internal state of each wing
    fn representative_internal_states(line_force_model: &LineForceModel) -> Vec<Float> {
        line_force_model.internal_state.iter()
            .map(|internal_state| internal_state.representative_value())
            .collect()
    }

    /// Checks if the controller output is close enough to the wing angles and internal states that
    /// were used in the last simulation, so that the result of that simulation can be used as the
    /// converged result.
    fn controller_output_is_converged(
        &self,
        output: &ControllerOutput,
        wing_angles_used: &[Float],
        internal_states_used: &[Float],
    ) -> bool {
        let wing_angles_converged = output.local_wing_angles.iter()
            .zip(wing_angles_used)
            .all(|(new, old)| (new - old).abs() <= self.settings.allowed_angle_error);

        let internal_states_converged = output.internal_states.iter()
            .zip(internal_states_used)
            .all(|(new, old)| {
                let scale = new.abs().max(old.abs());

                (new - old).abs() <= self.settings.allowed_relative_internal_state_error * scale
            });

        wing_angles_converged && internal_states_converged
    }

    /// Same as `simulate`, but returns the simplified results for each sail
    pub fn simulate_simple_output(
        &mut self,
        wind_condition: &WindCondition,
        ship_speed: Float,
        controller_loading: Float
    ) -> Vec<SingleSailResult> {
        let full_results = self.simulate(
            wind_condition,
            ship_speed,
            controller_loading
        );

        full_results.as_simplified()
    }

    /// Same as `simulate_optimal`, but returns the simplified results for each
    /// sail
    pub fn simulate_optimal_simple_output(
        &mut self,
        wind_condition: &WindCondition,
        ship_speed: Float,
        max_loading: Float
    ) -> Vec<SingleSailResult> {
        let full_results = self.simulate_optimal(
            wind_condition,
            ship_speed,
            max_loading
        );

        full_results.as_simplified()
    }
}
