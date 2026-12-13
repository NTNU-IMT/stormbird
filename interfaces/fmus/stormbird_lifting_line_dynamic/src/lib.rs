// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Functional Mockup Unit (FMU) for dynamic lifting line simulations with the Stormbird library,
//! i.e., time-domain simulations, with both quasi-steady and dynamic wakes.
//!
//! The FMU is built around the dynamic [`CompleteSailModel`] from Stormbird, which is set up from a
//! single JSON file with parameters. Steady simulations are done with the steady FMU,
//! `stormbird_lifting_line_steady`. See the README and the Stormbird book for more information.

mod input_filters;
mod parameters;
mod model_scaling;
mod setup;

use fmu_from_struct::prelude::*;

use stormath::spatial_vector::SpatialVector;
use stormath::rotation::Quaternion;
use stormath::frame::{FrameVector, RigidBodyVelocity};
use stormbird::common_utils::frames::{Body, Pose, World};
use stormbird::common_utils::simulation_mode::Dynamic;

use stormbird::controller::input::ControllerInput;
use stormbird::lifting_line::complete_sail_model::CompleteSailModel;
use stormbird::common_utils::motion::{
    BodyVelocityInput, MotionInput as SimulationMotionInput, PoseInput, VelocityInput,
};

use stormbird_fmu_common::error_codes::{self, FmuError};
use stormbird_fmu_common::inputs;
use stormbird_fmu_common::outputs::FmuOutputs;
use stormbird_fmu_common::sail_models;
use stormbird_fmu_common::{
    local_wing_angle_inputs, section_models_internal_state_inputs, write_fmu_outputs,
};

use input_filters::{InputFilters, MotionInput};
use parameters::FmuParameters;
use model_scaling::ModelScaling;

pub use stormbird_fmu_common::MAX_NR_SAILS;

// Exactly one version of the FMI standard must be selected with the cargo features
#[cfg(all(feature = "fmi2", feature = "fmi3"))]
compile_error!("The features 'fmi2' and 'fmi3' are mutually exclusive. Select only one of them.");

#[cfg(not(any(feature = "fmi2", feature = "fmi3")))]
compile_error!("Select the version of the FMI standard with either the 'fmi2' or the 'fmi3' feature.");

#[derive(Debug, Default, Clone, Fmu)]
#[cfg_attr(feature = "fmi2", fmu_from_struct(fmi_version = 2))]
#[cfg_attr(feature = "fmi3", fmu_from_struct(fmi_version = 3))]
/// FMU for dynamic lifting line simulations, i.e., time-domain simulations, using the Stormbird
/// library.
pub struct StormbirdLiftingLineDynamic {
    #[fmu_from_struct(parameter)]
    /// Path to the parameters file. If empty, the parameters file is expected to be in the resource
    /// directory of the FMU.
    pub parameters_path: String,
    pub time_model_scale: f64,
    #[fmu_from_struct(input)]
    /// Variables specifying the wind conditions.
    pub wind_velocity: f64,
    pub wind_direction_coming_from: f64,
    /// The rotation of the ship, as Euler angles applied as given by the rotation type of the sail
    /// model. There is no translation: the ship moves with the linear velocity below.
    pub rotation_x: f64,
    pub rotation_y: f64,
    pub rotation_z: f64,
    /// The linear velocity of the ship, (u, v, w), in body axes. The horizontal part of the
    /// velocity, in world axes, is the velocity of the reference frame, i.e., the velocity of the
    /// ship that the sails are moved with. The full velocity, including any vertical part, is the
    /// linear velocity of the sails. The vertical part does not move the geometry of the sails.
    pub motion_velocity_linear_x: f64,
    pub motion_velocity_linear_y: f64,
    pub motion_velocity_linear_z: f64,
    /// The angular velocity of the ship, (p, q, r), in body axes. Only used if
    /// `use_motion_velocity` is true. Otherwise, the angular velocity is found from finite
    /// differences of the rotation input.
    pub motion_velocity_angular_x: f64,
    pub motion_velocity_angular_y: f64,
    pub motion_velocity_angular_z: f64,
    /// Local wing angles for each wing. The angles are given in radians if `angles_in_degrees` is
    /// set to false, and in degrees if `angles_in_degrees` is set to true. It is the angle relative
    /// to the x-axis of the local body-fixed coordinate system.
    pub local_wing_angle_1: f64,
    pub local_wing_angle_2: f64,
    pub local_wing_angle_3: f64,
    pub local_wing_angle_4: f64,
    pub local_wing_angle_5: f64,
    pub local_wing_angle_6: f64,
    pub local_wing_angle_7: f64,
    pub local_wing_angle_8: f64,
    pub local_wing_angle_9: f64,
    pub local_wing_angle_10: f64,
    /// Internal state of the section models for each wing. The internal state is a single value
    /// that can be used to represent the state of the section model. The interpretation of the
    /// internal state depends on the sail type. For a wing sail, it can be the flap angle. For a
    /// rotor sail, it is the rotational speed.
    pub section_models_internal_state_1: f64,
    pub section_models_internal_state_2: f64,
    pub section_models_internal_state_3: f64,
    pub section_models_internal_state_4: f64,
    pub section_models_internal_state_5: f64,
    pub section_models_internal_state_6: f64,
    pub section_models_internal_state_7: f64,
    pub section_models_internal_state_8: f64,
    pub section_models_internal_state_9: f64,
    pub section_models_internal_state_10: f64,
    /// Optional variable to control the amount of thrust from controller
    pub controller_loading: f64,
    /// Index of the active sail model, starting at zero, when the parameters file contains a list
    /// of sail models. Changing the index during a simulation switches to a fresh copy of the
    /// selected model. Must be zero if the parameters file contains a single sail model.
    pub sail_model_index: i32,
    #[fmu_from_struct(output)]
    /// Error code. Zero means that everything is OK. Any other value means that an error has
    /// occurred, and that the model is not simulated anymore. All other outputs are then zero. See
    /// the README or the Stormbird book for the meaning of each code.
    pub error_code: i32,
    /// Index of the sail model that is currently simulated
    pub active_sail_model_index: i32,

    /// Forces and moments acting on the sails, in total, in the body frame, i.e., in the axes of the
    /// ship, with the moments about the origin of the body.
    pub force_x: f64,
    pub force_y: f64,
    pub force_z: f64,
    pub moment_x: f64,
    pub moment_y: f64,
    pub moment_z: f64,

    /// Forces and moments on each sail, in the body frame
    pub force_sail_1_x: f64,
    pub force_sail_1_y: f64,
    pub force_sail_1_z: f64,
    pub moment_sail_1_x: f64,
    pub moment_sail_1_y: f64,
    pub moment_sail_1_z: f64,

    pub force_sail_2_x: f64,
    pub force_sail_2_y: f64,
    pub force_sail_2_z: f64,
    pub moment_sail_2_x: f64,
    pub moment_sail_2_y: f64,
    pub moment_sail_2_z: f64,

    pub force_sail_3_x: f64,
    pub force_sail_3_y: f64,
    pub force_sail_3_z: f64,
    pub moment_sail_3_x: f64,
    pub moment_sail_3_y: f64,
    pub moment_sail_3_z: f64,

    pub force_sail_4_x: f64,
    pub force_sail_4_y: f64,
    pub force_sail_4_z: f64,
    pub moment_sail_4_x: f64,
    pub moment_sail_4_y: f64,
    pub moment_sail_4_z: f64,

    pub force_sail_5_x: f64,
    pub force_sail_5_y: f64,
    pub force_sail_5_z: f64,
    pub moment_sail_5_x: f64,
    pub moment_sail_5_y: f64,
    pub moment_sail_5_z: f64,

    pub force_sail_6_x: f64,
    pub force_sail_6_y: f64,
    pub force_sail_6_z: f64,
    pub moment_sail_6_x: f64,
    pub moment_sail_6_y: f64,
    pub moment_sail_6_z: f64,

    pub force_sail_7_x: f64,
    pub force_sail_7_y: f64,
    pub force_sail_7_z: f64,
    pub moment_sail_7_x: f64,
    pub moment_sail_7_y: f64,
    pub moment_sail_7_z: f64,

    pub force_sail_8_x: f64,
    pub force_sail_8_y: f64,
    pub force_sail_8_z: f64,
    pub moment_sail_8_x: f64,
    pub moment_sail_8_y: f64,
    pub moment_sail_8_z: f64,

    pub force_sail_9_x: f64,
    pub force_sail_9_y: f64,
    pub force_sail_9_z: f64,
    pub moment_sail_9_x: f64,
    pub moment_sail_9_y: f64,
    pub moment_sail_9_z: f64,

    pub force_sail_10_x: f64,
    pub force_sail_10_y: f64,
    pub force_sail_10_z: f64,
    pub moment_sail_10_x: f64,
    pub moment_sail_10_y: f64,
    pub moment_sail_10_z: f64,

    /// Power consumed by the sails, in total and for each sail, e.g., by the motors of rotor sails
    /// or the fans of suction sails. The power is computed with the input power model of each
    /// wing, which by default uses the power coefficient of the section model. The power is zero for
    /// sails that do not need power, such as regular foils.
    pub input_power: f64,
    pub input_power_sail_1: f64,
    pub input_power_sail_2: f64,
    pub input_power_sail_3: f64,
    pub input_power_sail_4: f64,
    pub input_power_sail_5: f64,
    pub input_power_sail_6: f64,
    pub input_power_sail_7: f64,
    pub input_power_sail_8: f64,
    pub input_power_sail_9: f64,
    pub input_power_sail_10: f64,

    /// Measurements of the effective angle of attack at different wings. Max 10 as output in the
    /// FMU
    pub angle_of_attack_measurement_1: f64,
    pub angle_of_attack_measurement_2: f64,
    pub angle_of_attack_measurement_3: f64,
    pub angle_of_attack_measurement_4: f64,
    pub angle_of_attack_measurement_5: f64,
    pub angle_of_attack_measurement_6: f64,
    pub angle_of_attack_measurement_7: f64,
    pub angle_of_attack_measurement_8: f64,
    pub angle_of_attack_measurement_9: f64,
    pub angle_of_attack_measurement_10: f64,
    /// Measurements of the wind velocity at different wings. Max 10 as output in the FMU
    pub velocity_measurement_1: f64,
    pub velocity_measurement_2: f64,
    pub velocity_measurement_3: f64,
    pub velocity_measurement_4: f64,
    pub velocity_measurement_5: f64,
    pub velocity_measurement_6: f64,
    pub velocity_measurement_7: f64,
    pub velocity_measurement_8: f64,
    pub velocity_measurement_9: f64,
    pub velocity_measurement_10: f64,
    /// Measurements of the apparent wind directions at different wings. Max 10 as output in the FMU
    pub apparent_wind_direction_measurement_1: f64,
    pub apparent_wind_direction_measurement_2: f64,
    pub apparent_wind_direction_measurement_3: f64,
    pub apparent_wind_direction_measurement_4: f64,
    pub apparent_wind_direction_measurement_5: f64,
    pub apparent_wind_direction_measurement_6: f64,
    pub apparent_wind_direction_measurement_7: f64,
    pub apparent_wind_direction_measurement_8: f64,
    pub apparent_wind_direction_measurement_9: f64,
    pub apparent_wind_direction_measurement_10: f64,

    /// Controller variables
    pub controller_section_models_internal_state_1: f64,
    pub controller_section_models_internal_state_2: f64,
    pub controller_section_models_internal_state_3: f64,
    pub controller_section_models_internal_state_4: f64,
    pub controller_section_models_internal_state_5: f64,
    pub controller_section_models_internal_state_6: f64,
    pub controller_section_models_internal_state_7: f64,
    pub controller_section_models_internal_state_8: f64,
    pub controller_section_models_internal_state_9: f64,
    pub controller_section_models_internal_state_10: f64,

    /// Calculated angular velocity, in body axes, from finite differences of the rotation inputs,
    /// primarily used for debugging purposes. Zero in the first time step.
    pub calculated_motion_velocity_angular_x: f64,
    pub calculated_motion_velocity_angular_y: f64,
    pub calculated_motion_velocity_angular_z: f64,

    /// Magnitude of the angular part of the motion consistency residual, in rad/s: the difference
    /// between the angular velocity from the change in the rotation input over the time step and
    /// the average of the given angular velocity input at both ends of the time step. Large values
    /// indicate that the rotation and the angular velocity inputs do not describe the same motion,
    /// e.g., an angular velocity in the wrong axes. Zero if `use_motion_velocity` is false, as the
    /// angular velocity from finite differences is consistent by definition, and in the first time
    /// step, where there is no previous input.
    pub motion_consistency_residual_angular: f64,

    /// The FmuInfo variable is used by the fmu_from_struct macro to store information given about
    /// the FMU using the FMI-standard. This includes, for instance, the path to the unzipped
    /// resource directory which is later used to set a default path to the parameters file.
    pub fmu_info: FmuInfo,

    /// Tracker of number of calls to `do_step`
    iterations_completed: usize,
    /// Tracker of the number of time steps where the sail model was simulated
    model_steps_completed: usize,
    /// Whether the motion of the sails has been set from the input at least once
    motion_is_initialized: bool,
    /// The time of the previous call to `do_step`, after any time scaling. Used to compute the
    /// time between the samples of the input, which is not necessarily the same as the
    /// communication step size given to `do_step`.
    previous_step_time: Option<f64>,

    /// Time that is subtracted from the time of the FMU before it is given to the active sail
    /// model, so that the time of the model starts at zero when it is switched to
    sail_model_time_offset: f64,

    /// Non public variables containing functionality from the Stormbird library
    parameters: Option<FmuParameters>,
    /// The active sail model, which is a copy of one of the templates
    sail_model: Option<CompleteSailModel<Dynamic>>,
    /// All the sail models from the parameters file, built but never simulated. They are cloned
    /// when activated, so that the active model always starts from a fresh state.
    sail_model_templates: Vec<CompleteSailModel<Dynamic>>,
    input_filters: Option<InputFilters>,
    time_model_scaling: Option<ModelScaling>,
    /// The values of the outputs that are the same in both FMUs, which are copied into the output
    /// fields
    outputs: FmuOutputs,
}

impl FmuFunctions for StormbirdLiftingLineDynamic {
    /// Sets up the model. Errors, including panics, are reported through the `error_code` output,
    /// rather than as an error status to the importer.
    fn exit_initialization_mode(&mut self) {
        let result = error_codes::run_guarded(
            error_codes::PANIC_DURING_INITIALIZATION,
            || self.initialize()
        );

        if let Err(error) = result {
            self.set_error(error);
        }
    }

    /// Simulates a time step. Errors, including panics, are reported through the `error_code`
    /// output, rather than as an error status to the importer. After an error, the model is not
    /// simulated anymore, and all the outputs are zero, until the FMU is restarted.
    fn do_step(&mut self, current_time: f64, time_step: f64) {
        if self.error_code != error_codes::OK {
            return;
        }

        let result = error_codes::run_guarded(
            error_codes::PANIC_DURING_TIME_STEP,
            || self.step(current_time, time_step)
        );

        if let Err(error) = result {
            self.set_error(error);
        }
    }
}

impl StormbirdLiftingLineDynamic {
    /// Stores the error code as output, prints the error message, and removes the sail model, as
    /// its state may be inconsistent after an error. All other outputs are set to zero.
    fn set_error(&mut self, error: FmuError) {
        eprintln!("Stormbird lifting line dynamic FMU, {}", error);

        self.error_code = error.code;
        self.sail_model = None;

        self.set_zero_force_output();
        self.set_measurement_output(&[]);
    }

    /// Simulates a single time step
    fn step(&mut self, current_time_in: f64, time_step_in: f64) -> Result<(), FmuError> {
        let (current_time, time_step) = if let Some(scaling) = self.time_model_scaling {
            (scaling.upscale_time(current_time_in), scaling.upscale_time(time_step_in))
        } else {
            (current_time_in, time_step_in)
        };

        let Some(parameters) = self.parameters.clone() else {
            return Err(FmuError::new(
                error_codes::MODEL_NOT_INITIALIZED,
                "The model is not set up. The initialization mode must be exited before simulating"
            ));
        };

        let elapsed_time = self.elapsed_time_since_previous_step(current_time, time_step);

        // Switch to another sail model if the index has changed. This is done before the motion is
        // updated, so that the new model gets the motion from this time step.
        if self.sail_model_index != self.active_sail_model_index {
            eprintln!(
                "Stormbird lifting line dynamic FMU: switching from sail model {} to {} at time {}",
                self.active_sail_model_index, self.sail_model_index, current_time
            );

            self.activate_sail_model(self.sail_model_index, current_time)?;
        }

        // The time of the active sail model, which starts at zero when the model is switched to
        let model_time = current_time - self.sail_model_time_offset;

        // The time since the previous step, which is the interval between the current and the
        // previous input samples. This is used both for the finite differences of the motion and as
        // the time step of the lifting line simulation, which, e.g., computes the acceleration of
        // the flow and moves the dynamic wake over the time since the previous step. In the first
        // step, there is no previous step, and the communication step size is used instead.
        let simulation_time_step = elapsed_time.unwrap_or(time_step);

        // The motion input is filtered in every time step, also while waiting for the simulation to
        // start, so that the filters are filled when the simulation starts.
        let motion_input = self.motion_input(&parameters)?;

        // The motion is updated in every time step, also while waiting for the simulation to start,
        // so that the velocities from finite differences are correct when the simulation starts.
        self.update_motion(&motion_input, simulation_time_step)?;

        let waiting_iterations_is_done =
            self.iterations_completed >= parameters.number_of_iterations_before_building_model;

        self.iterations_completed += 1;

        if !waiting_iterations_is_done {
            // The simulation is not run, but the motion is kept track of, so that the finite
            // differences are correct when the simulation starts
            self.sail_model_mut()?.lifting_line_simulation.advance_motion(simulation_time_step);

            return Ok(());
        }

        self.set_control_values(&parameters)?;

        let wind_condition = inputs::wind_condition(
            parameters.angles_in_degrees,
            self.wind_velocity,
            self.wind_direction_coming_from,
        );

        // The true wind. The velocity of the ship is part of the motion, through the reference
        // frame velocity and the linear velocity of the sails.
        let freestream_velocity = self.sail_model()?.freestream_velocity(
            &wind_condition,
            model_time,
        );

        // The velocity felt by the sails, i.e., the freestream minus the motion of the sails, from
        // the motion that the next time step will use.
        let felt_ctrl_points_velocity: Vec<SpatialVector> = {
            let simulation = &self.sail_model()?.lifting_line_simulation;
            let line_force_model = &simulation.line_force_model;

            let motion = simulation.motion_preview(simulation_time_step);

            line_force_model.felt_ctrl_points_freestream_velocity(
                FrameVector::slice_from_raw(&freestream_velocity[0..line_force_model.nr_span_lines()]),
                &motion
            ).iter().map(|velocity| velocity.raw()).collect()
        };

        let is_finite = |velocity: &SpatialVector| (0..3).all(|i| velocity[i].is_finite());

        let finite_input = freestream_velocity.iter().all(is_finite) &&
            felt_ctrl_points_velocity.iter().all(is_finite);

        if !finite_input {
            return Err(FmuError::new(
                error_codes::NON_FINITE_INPUT,
                "The freestream velocity or the motion velocity is not finite. Check the wind and \
                motion input"
            ));
        }

        let non_zero_input = felt_ctrl_points_velocity.iter()
            .any(|velocity| velocity.length_squared() > 0.0);

        if !non_zero_input {
            // The simulation is not run, but the motion is kept track of
            self.sail_model_mut()?.lifting_line_simulation.advance_motion(simulation_time_step);

            self.set_zero_force_output();
            self.set_measurement_output(&[]);

            return Ok(());
        }

        let controller_loading = self.controller_loading;

        let model = self.sail_model_mut()?;

        let result = model.lifting_line_simulation.do_step(
            model_time,
            simulation_time_step,
            &freestream_velocity
        );

        error_codes::check_result(&result)?;

        let flow_measurements = model.flow_measurements_from_simulation_result(
            controller_loading,
            &result
        );

        // The controller uses the communication step size, rather than the time since the previous
        // step, as the sail settings it computes are first used in the next step, at the end of
        // the communication step. The rate limits are therefore applied over this interval.
        model.update_controller(model_time, time_step, &flow_measurements);

        self.model_steps_completed += 1;

        // The result, and so the outputs, are in the body frame, with the moments about the origin
        // of the body
        self.set_force_output(&result);
        self.set_measurement_output(&flow_measurements);

        Ok(())
    }

    fn sail_model(&self) -> Result<&CompleteSailModel<Dynamic>, FmuError> {
        self.sail_model.as_ref().ok_or_else(|| FmuError::new(
            error_codes::MODEL_NOT_INITIALIZED,
            "The sail model is not set up"
        ))
    }

    fn sail_model_mut(&mut self) -> Result<&mut CompleteSailModel<Dynamic>, FmuError> {
        self.sail_model.as_mut().ok_or_else(|| FmuError::new(
            error_codes::MODEL_NOT_INITIALIZED,
            "The sail model is not set up"
        ))
    }

    /// Sets the control values of the sails from the input, if there is no controller. With a
    /// controller, the input is only used as initial values.
    fn set_control_values(&mut self, parameters: &FmuParameters) -> Result<(), FmuError> {
        let nr_sails = self.sail_model()?.get_number_of_sails();

        let local_wing_angles = inputs::local_wing_angles(
            parameters.angles_in_degrees,
            &local_wing_angle_inputs!(self),
            nr_sails
        );

        let section_models_internal_state = inputs::section_models_internal_states(
            &section_models_internal_state_inputs!(self),
            nr_sails
        );

        let model_steps_completed = self.model_steps_completed;

        let model = self.sail_model_mut()?;

        if !model.has_controller() || model_steps_completed == 0 {
            model.set_local_wing_angles(&local_wing_angles);
            model.set_internal_state(&section_models_internal_state);
        }

        Ok(())
    }

    /// Returns the time since the previous call to `do_step`, and stores the current time for the
    /// next call. Both times are after any time scaling.
    ///
    /// Returns `None` in the first call, as there is no previous call. If the time has not
    /// increased since the previous call, e.g., if the importer repeats a step, `None` is returned,
    /// so that the communication step size is used instead, and a message is printed.
    fn elapsed_time_since_previous_step(&mut self, current_time: f64, time_step: f64) -> Option<f64> {
        let previous_step_time = self.previous_step_time.replace(current_time)?;

        let elapsed_time = current_time - previous_step_time;

        if elapsed_time.is_finite() && elapsed_time > 0.0 {
            Some(elapsed_time)
        } else {
            eprintln!(
                "Stormbird lifting line dynamic FMU: the time {} is not later than the time of the \
                previous step, {}. The communication step size, {}, is used as the time since the \
                previous step",
                current_time, previous_step_time, time_step
            );

            None
        }
    }

    /// Returns the motion input in the units used by Stormbird, filtered with the moving average
    /// filters if they are activated. The rotation input is converted to a quaternion with the
    /// rotation type of the active sail model, and the velocities are in body axes.
    ///
    /// The inputs of the FMU are never changed, as they keep their value until the importer sets
    /// them again. The filters therefore always get the raw input, also if the importer does not
    /// set an input that has not changed.
    fn motion_input(&mut self, parameters: &FmuParameters) -> Result<MotionInput, FmuError> {
        let angle = |value: f64| inputs::input_angle(parameters.angles_in_degrees, value);

        let rotation_type = self.sail_model()?.lifting_line_simulation.line_force_model.rotation_type;

        let raw_input = MotionInput {
            rotation: Quaternion::from_euler_angles(
                SpatialVector::new(
                    angle(self.rotation_x),
                    angle(self.rotation_y),
                    angle(self.rotation_z),
                ),
                rotation_type,
            ),
            velocity_linear: SpatialVector::new(
                self.motion_velocity_linear_x,
                self.motion_velocity_linear_y,
                self.motion_velocity_linear_z,
            ),
            velocity_angular: SpatialVector::new(
                angle(self.motion_velocity_angular_x),
                angle(self.motion_velocity_angular_y),
                angle(self.motion_velocity_angular_z),
            ),
        };

        Ok(match &mut self.input_filters {
            Some(filters) => filters.filter(&raw_input),
            None => raw_input,
        })
    }

    /// Sets the motion of the sails for the next time step from the input.
    ///
    /// The pose is the rotation from the input, with no translation. The linear velocity input,
    /// (u, v, w) in body axes, is used as follows:
    ///
    /// - The velocity of the reference frame is the horizontal part of the linear velocity in
    ///   world axes, i.e., `R (u, v, w)` projected onto the plane normal to the up direction of the
    ///   wind environment. The reference frame velocity is horizontal, so that it never moves a
    ///   symmetry plane of the wake, such as the deck of the ship.
    /// - The linear velocity of the sails is the full (u, v, w), so that the forces include any
    ///   vertical velocity, e.g., from heave, while the geometry does not move vertically.
    ///
    /// The angular velocity is the angular velocity input, (p, q, r) in body axes, if
    /// `use_motion_velocity` is true. Otherwise, it is found from finite differences of the
    /// rotation since the previous time step, over the given time step, which should be the time
    /// since the previous sample of the input. In the first call, the angular velocity from finite
    /// differences is zero, as there is no previous rotation. Otherwise, a non-zero initial
    /// rotation, e.g., a heading, would give a large angular velocity in the first time step.
    ///
    /// The angular velocity from finite differences is always computed, and given as output, together
    /// with the magnitude of the angular part of the motion consistency residual.
    fn update_motion(
        &mut self,
        motion_input: &MotionInput,
        time_step: f64
    ) -> Result<(), FmuError> {
        let use_motion_velocity = self.parameters.as_ref()
            .is_some_and(|parameters| parameters.use_motion_velocity);

        let motion_is_initialized = self.motion_is_initialized;

        let model = self.sail_model_mut()?;

        let up_direction = model.wind_environment.up_direction.normalize();

        let simulation = &mut model.lifting_line_simulation;

        let pose = PoseInput::Pose(Pose::from_quaternion(FrameVector::zero(), motion_input.rotation));

        let linear_velocity = FrameVector::<Body>::from_raw(motion_input.velocity_linear);

        let reference_frame_velocity = FrameVector::<World>::from_raw(
            pose.pose().apply_vector(linear_velocity).raw().project_on_plane(up_direction)
        );

        let calculated_angular_velocity = if motion_is_initialized {
            simulation.finite_difference_motion_preview(pose.pose(), time_step)
                .body_velocity.angular.raw()
        } else {
            SpatialVector::default()
        };

        let angular_velocity = if use_motion_velocity {
            motion_input.velocity_angular
        } else {
            calculated_angular_velocity
        };

        simulation.set_motion(SimulationMotionInput {
            pose,
            body_velocity: BodyVelocityInput::Given(VelocityInput::Body(RigidBodyVelocity {
                linear: linear_velocity,
                angular: FrameVector::from_raw(angular_velocity),
            })),
            reference_frame_velocity: Some(reference_frame_velocity),
        })?;

        // Only the angular part of the residual is given, as the linear part has no meaning
        // without translation
        let consistency_residual_angular = if use_motion_velocity && motion_is_initialized {
            simulation.motion_preview(time_step).consistency_residual.angular.raw().length()
        } else {
            0.0
        };

        self.calculated_motion_velocity_angular_x = calculated_angular_velocity[0];
        self.calculated_motion_velocity_angular_y = calculated_angular_velocity[1];
        self.calculated_motion_velocity_angular_z = calculated_angular_velocity[2];
        self.motion_consistency_residual_angular = consistency_residual_angular;

        self.motion_is_initialized = true;

        Ok(())
    }

    /// Whether the angles of the inputs and outputs are in degrees. False before the parameters
    /// are read.
    fn angles_in_degrees(&self) -> bool {
        self.parameters.as_ref().is_some_and(|parameters| parameters.angles_in_degrees)
    }

    /// Copies the shared output values into the output fields
    fn write_outputs(&mut self) {
        write_fmu_outputs!(self, self.outputs);
    }

    /// Sets the forces, moments and input power to zero
    fn set_zero_force_output(&mut self) {
        self.outputs.set_zero_forces();
        self.write_outputs();
    }

    /// Sets the forces, moments and input power from the result, in the frame of the result
    fn set_force_output(&mut self, result: &stormbird::common_utils::results::simulation::SimulationResult) {
        self.outputs.set_forces(result);
        self.write_outputs();
    }

    /// Sets the measured flow conditions and the current internal state for each sail as output.
    /// Sails without a measurement, including all sails if the slice is empty, get zero values.
    fn set_measurement_output(&mut self, flow_measurements: &[ControllerInput]) {
        let angles_in_degrees = self.angles_in_degrees();

        self.outputs.set_measurements(flow_measurements, angles_in_degrees);
        self.write_outputs();
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod motion_rework_reference;
