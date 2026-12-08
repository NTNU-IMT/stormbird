// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The complete sail model combines a lifting line simulation with other functionality necessary
//! for modeling a sail as a *complete unit*.

/// Builder for the complete sail model
pub mod builder;
/// Settings for the complete sail model
pub mod settings;

use stormath::frame::FrameVector;
use crate::common_utils::frames::{Body, World};
use crate::common_utils::motion::{AppliedMotion, MotionInput};
use crate::lifting_line::simulation::Simulation as LiftingLineSimulation;
use crate::common_utils::forces_and_moments::IntegratedValues;

use crate::wind::{
    environment::WindEnvironment,
    wind_condition::WindCondition
};

use crate::controller::{
    Controller,
    input::ControllerInput,
    output::ControllerOutput,
    measurements::SpanwiseMeasurement,
};
use crate::line_force_model::LineForceModel;

use crate::common_utils::results::{
    simulation::SimulationResult,
    simplfied::SingleSailResult,
};

use builder::CompleteSailModelBuilder;
use settings::CompleteSailModelSettings;

use stormath::{
    type_aliases::Float,
    spatial_vector::SpatialVector,
    array_generation,
};
use crate::error::Error;
use crate::line_force_model::wing_internal_state::WingInternalState;

#[derive(Debug, Clone)]
/// Collection of the necessary functionality to simulate a *complete sail system* using the lifting
/// line model. This means combining a lifting line model of the sails with a model of the wind
/// environment and an optional control system that adjust the control parameters of the sails
/// based on the wind conditions.
pub struct CompleteSailModel {
    /// The lifting line simulation of the sails
    pub lifting_line_simulation: LiftingLineSimulation,
    /// The model of the wind environment
    pub wind_environment: WindEnvironment,
    /// Optional control system for the sails. Without a controller, the sails are operated with the
    /// local wing angles and internal states that are set directly on the model, and the controller
    /// loading has no effect.
    pub controller: Option<Controller>,
    /// Settings that are specific to the complete sail model
    pub settings: CompleteSailModelSettings,
    /// Spanwise measurement used for the flow measurements when there is no controller
    default_spanwise_measurement: SpanwiseMeasurement,
}

impl CompleteSailModel {
    /// The time step used in the iterations of the steady-state simulations
    const STEADY_STATE_TIME_STEP: Float = 1.0;

    /// Generate a model from an input json string
    pub fn new_from_string(setup_string: &str) -> Result<Self, Error> {
        let builder = CompleteSailModelBuilder::new_from_string(setup_string)?;

        builder.build()
    }
    
    /// Query the model for the number of sails
    pub fn get_number_of_sails(&self) -> usize {
        self.lifting_line_simulation.line_force_model.nr_wings()
    }
    
    /// Returns true if the model has a controller
    pub fn has_controller(&self) -> bool {
        self.controller.is_some()
    }

    /// Returns the spanwise measurement used to measure the flow conditions on the sails. This is
    /// the measurement of the controller, if there is one, and a default measurement otherwise.
    pub fn spanwise_measurement(&self) -> &SpanwiseMeasurement {
        match &self.controller {
            Some(controller) => &controller.spanwise_measurement,
            None => &self.default_spanwise_measurement,
        }
    }

    /// Sets the motion of the ship for the next time step, see
    /// [`Simulation::set_motion`](LiftingLineSimulation::set_motion). The pose is relative to a
    /// reference frame that moves with the ship velocity, which is given as a scalar ship speed in
    /// each call to the model (see
    /// [`reference_frame_velocity_from_ship_speed`](Self::reference_frame_velocity_from_ship_speed)).
    /// The motion input therefore only contains the rest of the motion, e.g., the heading, the
    /// heel, and the seakeeping motion.
    ///
    /// The steady-state calls only use the pose, see
    /// [`simulate_steady_state_condition`](Self::simulate_steady_state_condition).
    ///
    /// # Errors
    /// If the motion input contains a reference frame velocity, as the complete sail model sets it
    /// from the ship speed. Cases that need a general reference frame velocity, e.g., with drift or
    /// a current, can use the lifting line simulation directly.
    pub fn set_motion(&mut self, motion: MotionInput) -> Result<(), Error> {
        if motion.reference_frame_velocity.is_some() {
            return Err(Error::invalid_input(
                "The motion input to the complete sail model can not contain a reference frame \
                 velocity, as it is set from the ship speed in each call to the model"
            ));
        }

        self.lifting_line_simulation.set_motion(motion)
    }

    /// The direction that the ship moves in, in world axes, for the current pose: the horizontal
    /// part of the `thrust_direction` in the settings (body axes), i.e., the thrust direction
    /// rotated with the pose and projected onto the plane normal to the `up_direction` of the wind
    /// environment, with unit length. The ship velocity therefore follows the heading, but not the
    /// roll and the pitch.
    ///
    /// # Panics
    /// If the thrust direction is vertical in the current pose, as the ship then has no direction
    /// to move in.
    pub fn ship_direction(&self) -> FrameVector<World> {
        let thrust_direction = FrameVector::<Body>::from_raw(self.settings.thrust_direction);

        let world_thrust_direction = self.lifting_line_simulation.line_force_model.pose
            .apply_vector(thrust_direction).raw().normalize();

        let horizontal_direction = world_thrust_direction.project_on_plane(
            self.wind_environment.up_direction.normalize()
        );

        assert!(
            horizontal_direction.length() > 1e-6,
            "The thrust direction is vertical in the current pose, so the direction of the ship \
             velocity is not defined"
        );

        FrameVector::from_raw(horizontal_direction.normalize())
    }

    /// The reference frame velocity that corresponds to a ship speed: the speed along the
    /// [direction of the ship](Self::ship_direction), in world axes. This is the velocity of the
    /// frame that the pose of the ship is given relative to.
    pub fn reference_frame_velocity_from_ship_speed(&self, ship_speed: Float) -> FrameVector<World> {
        if ship_speed == 0.0 {
            return FrameVector::zero();
        }

        ship_speed * self.ship_direction()
    }

    /// Runs multiple `simulate_steady_state_condition` calls with different loadings, and chooses
    /// the best one based on the maximum effective power, i.e., the delivered power (the thrust
    /// times the ship speed) minus the input power. The thrust is the total force on the sails
    /// along the `thrust_direction`, both in the body frame, so it follows the ship when the ship
    /// is rotated.
    ///
    /// Without a controller, the loading has no effect, so only a single simulation is run.
    pub fn simulate_optimal_steady_state_condition(
        &mut self,
        wind_condition: &WindCondition,
        ship_speed: Float,
        max_loading: Float
    ) -> SimulationResult {
        let reference_frame_velocity = self.reference_frame_velocity_from_ship_speed(ship_speed);

        self.optimal_steady_state_condition(
            wind_condition,
            reference_frame_velocity,
            ship_speed,
            max_loading
        )
    }

    /// Same as [`simulate_optimal_steady_state_condition`](Self::simulate_optimal_steady_state_condition),
    /// but with a general velocity of the ship, given as the reference frame velocity in world
    /// axes. The ship speed in the delivered power is the component of the velocity along the
    /// `thrust_direction`, in body axes.
    pub fn simulate_optimal_steady_state_condition_with_reference_frame_velocity(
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

        self.optimal_steady_state_condition(
            wind_condition,
            reference_frame_velocity,
            ship_speed_along_thrust,
            max_loading
        )
    }

    /// Implementation of the optimal steady state simulation, where the ship speed is the speed
    /// used to compute the delivered power
    fn optimal_steady_state_condition(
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
            let result = self.simulate_steady_state_condition_with_reference_frame_velocity(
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
    /// - The ship is at the current pose (see [`set_motion`](Self::set_motion)), and moves with
    ///   the ship speed, without any other motion.
    /// - The controller is applied with [`Controller::steady_state_output`], which gives the set
    ///   points directly. Settings that are only meaningful in the time domain, i.e., input
    ///   filters, rate limits, the number of time steps between updates and the start time, are not
    ///   used, and the internal state of the controller is not changed.
    /// - The steady part of the wind condition is used, so any gusts are neglected.
    /// - The dynamic stall models, if any, are reset before each iteration, so that they give the
    ///   static values.
    /// - The time history of the simulation (the
    ///   [kinematics tracker](LiftingLineSimulation::kinematics)) is neither used nor changed, so
    ///   the flow acceleration (added mass) is zero, and a later time-domain step continues from
    ///   the history as if this call had not been made. A pending motion input from
    ///   [`set_motion`](Self::set_motion) is kept for the next time step. See
    ///   [`do_steady_state_step`](LiftingLineSimulation::do_steady_state_step).
    ///
    /// **Note**: the rest of the state is not restored: the wake (also a dynamic wake) and the
    /// dynamic stall models are updated by the iterations, and the local wing angles and internal
    /// states are left at the steady-state controller output. As the time history is not changed,
    /// a later time-domain step sees a change in the local wing angles from this call as a wing
    /// angle rate, i.e., as a rotation of the wings over that time step.
    ///
    /// # Arguments
    /// - `wind_condition`: structure containing variables defining the wind condition.
    /// - `ship_speed`: The speed of the ship in m/s, along the
    ///   [direction of the ship](Self::ship_direction)
    /// - `controller_loading`: the loading of the controller, meaning how close to the max angle of
    ///   attack/max spin ratio/max flap angle/max suction rate the sail should be operated at. 1.0
    ///   means max values, while 0.0 means sails in neutral position
    pub fn simulate_steady_state_condition(
        &mut self,
        wind_condition: &WindCondition,
        ship_speed: Float,
        controller_loading: Float
    ) -> SimulationResult {
        let reference_frame_velocity = self.reference_frame_velocity_from_ship_speed(ship_speed);

        self.simulate_steady_state_condition_with_reference_frame_velocity(
            wind_condition,
            reference_frame_velocity,
            controller_loading
        )
    }

    /// Same as [`simulate_steady_state_condition`](Self::simulate_steady_state_condition), but with
    /// a general velocity of the ship, given as the reference frame velocity in world axes, e.g.,
    /// from an external motion simulation.
    ///
    /// # Panics
    /// If the reference frame velocity has a component normal to the symmetry plane of the wake.
    pub fn simulate_steady_state_condition_with_reference_frame_velocity(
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
            // no flow acceleration and no velocities from the history, and a pending motion input
            // is left for the next time step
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

    /// The felt freestream velocity at the control points, in body axes, from the air velocity at
    /// the freestream points (world axes) and the motion
    fn felt_ctrl_points_velocity(
        line_force_model: &LineForceModel,
        freestream_velocity: &[SpatialVector],
        motion: &AppliedMotion,
    ) -> Vec<SpatialVector> {
        let nr_ctrl_points = line_force_model.nr_span_lines();

        let felt_velocity = line_force_model.felt_ctrl_points_freestream_velocity(
            FrameVector::slice_from_raw(&freestream_velocity[0..nr_ctrl_points]),
            motion,
        );

        FrameVector::slice_as_raw(&felt_velocity).to_vec()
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

    /// Same as `simulate_steady_state_condition`, but returns the simplified results for each sail
    pub fn simulate_steady_state_condition_simple_output(
        &mut self,
        wind_condition: &WindCondition,
        ship_speed: Float,
        controller_loading: Float
    ) -> Vec<SingleSailResult> {
        let full_results = self.simulate_steady_state_condition(
            wind_condition, 
            ship_speed, 
            controller_loading
        );
        
        full_results.as_simplified()
    }

    /// Same as `simulate_optimal_steady_state_condition`, but returns the simplified results for each
    /// sail
    pub fn simulate_optimal_steady_state_condition_simple_output(
        &mut self,
        wind_condition: &WindCondition,
        ship_speed: Float,
        max_loading: Float
    ) -> Vec<SingleSailResult> {
        let full_results = self.simulate_optimal_steady_state_condition(
            wind_condition, 
            ship_speed,
            max_loading
        );
        
        full_results.as_simplified()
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

        self.lifting_line_simulation.first_time_step_completed = false; // Make sure the wake is re-initialized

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
    /// [`set_motion`](Self::set_motion), if any, and the reference frame velocity from the ship
    /// speed (see
    /// [`reference_frame_velocity_from_ship_speed`](Self::reference_frame_velocity_from_ship_speed)),
    /// with the pose of the time step. The controller is not applied.
    pub fn do_step(
        &mut self,
        current_time: Float,
        time_step: Float,
        wind_condition: &WindCondition,
        ship_speed: Float
    ) -> SimulationResult {
        let reference_frame_velocity = self.reference_frame_velocity_from_ship_speed(ship_speed);

        self.lifting_line_simulation
            .set_reference_frame_velocity_of_next_step(reference_frame_velocity)
            .expect("The reference frame velocity is not valid for the symmetry plane");

        let freestream_velocity = self.freestream_velocity(wind_condition, current_time);

        self.lifting_line_simulation.do_step(
            current_time,
            time_step,
            &freestream_velocity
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
        let freestream_velocity = self.freestream_velocity(wind_condition, current_time);

        self.apply_controller_based_on_freestream(
            current_time,
            time_step,
            controller_loading,
            ship_speed,
            &freestream_velocity
        );
    }
    
    /// Returns the true wind, i.e., the air velocity relative to the ground, in world axes, at the
    /// freestream velocity points of the lifting line simulation (see
    /// [`get_freestream_velocity_points`](LiftingLineSimulation::get_freestream_velocity_points)),
    /// from the given wind condition. This is the freestream input to the simulation. The ship
    /// speed, the motion and the inflow corrections are applied in the simulation.
    pub fn freestream_velocity(
        &self,
        wind_condition: &WindCondition,
        time: Float,
    ) -> Vec<SpatialVector> {
        self.freestream_velocity_internal(wind_condition, Some(time))
    }

    /// Returns the freestream velocity, see [`freestream_velocity`](Self::freestream_velocity).
    /// If the time is `None`, only the steady part of the wind condition is used, i.e., without
    /// gusts.
    fn freestream_velocity_internal(
        &self,
        wind_condition: &WindCondition,
        time: Option<Float>,
    ) -> Vec<SpatialVector> {
        self.lifting_line_simulation.get_freestream_velocity_points().iter()
            .map(|&point| match time {
                Some(time) => self.wind_environment.unsteady_true_wind_velocity_vector_at_location(
                    wind_condition,
                    point,
                    time
                ),
                None => self.wind_environment.steady_true_wind_velocity_vector_at_location(
                    wind_condition,
                    point,
                ),
            })
            .collect()
    }

    /// Updates the controller, based on the given freestream velocity (the true wind at the
    /// freestream points, see [`freestream_velocity`](Self::freestream_velocity)) and ship speed.
    /// Does nothing if there is no controller. The controller input is given by
    /// [`controller_inputs_from_freestream`](Self::controller_inputs_from_freestream).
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

    /// The controller input from the given freestream velocity (the true wind at the freestream
    /// points) and ship speed, for the next time step.
    ///
    /// The input is measured on the felt freestream velocity at the control points, without the
    /// induced velocities, with the inflow corrections, if any, and with the motion that the next
    /// time step will use: the pending motion input (see
    /// [`Simulation::motion_preview`](LiftingLineSimulation::motion_preview)), with the reference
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

        let motion = self.lifting_line_simulation.motion_preview_with_reference_frame_velocity(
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

    /// Returns the flow conditions measured on each sail for the given simulation result, in the
    /// form of controller input. The measurements use the spanwise measurement of the controller,
    /// if there is one, and a default measurement otherwise, see
    /// [`spanwise_measurement`](Self::spanwise_measurement). This makes it possible to get the
    /// measured flow conditions also when there is no controller.
    pub fn flow_measurements_from_simulation_result(
        &self,
        loading: Float,
        simulation_result: &SimulationResult
    ) -> Vec<ControllerInput> {
        let use_input_velocity_for_apparent_wind_direction = self.controller.as_ref()
            .is_some_and(|controller| controller.use_input_velocity_for_apparent_wind_direction);

        ControllerInput::new_from_simulation_result(
            loading,
            &self.lifting_line_simulation.line_force_model,
            simulation_result,
            self.spanwise_measurement(),
            use_input_velocity_for_apparent_wind_direction
        )
    }

    /// Updates the controller, based on the result of a simulation. Does nothing if there is no
    /// controller.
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
    /// model, if there is any output. Does nothing if there is no controller.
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
    
    /// Sets the local wing angles of the sails
    pub fn set_local_wing_angles(&mut self, local_wing_angles: &[Float]) {
        self.lifting_line_simulation
            .line_force_model
            .set_local_wing_angles(local_wing_angles);
    }
    
    /// Sets a constant internal state for each sail
    pub fn set_internal_state(&mut self, internal_state: &[Float]) {
        self.lifting_line_simulation
            .line_force_model
            .set_internal_state(internal_state);
    }

    /// Sets the internal state of a single wing, which can be constant or vary along the span.
    ///
    /// **Note**: if the controller is active, it sets a constant internal state for all wings when
    /// it updates, which overwrites the internal state set here.
    pub fn set_wing_internal_state(&mut self, wing_index: usize, internal_state: WingInternalState) {
        self.lifting_line_simulation
            .line_force_model
            .set_wing_internal_state(wing_index, internal_state);
    }
}
