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
use stormbird::lifting_line::kinematics::KinematicsTracker;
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
    /// model.
    pub rotation_x: f64,
    pub rotation_y: f64,
    pub rotation_z: f64,
    /// The heave of the ship: the displacement of the origin of the body (the origin of the sail
    /// models) along the up direction of the wind environment of the sail model, in world axes,
    /// positive in the up direction. It is **not** along the z-axis of the ship, which tilts with
    /// roll and pitch. This is the only translation of the sails: the horizontal motion of the ship
    /// is the velocity of the reference frame, see the linear velocity below.
    pub heave: f64,
    /// The linear velocity of the ship, (u, v, w), in body axes, i.e., the velocity in surge, sway
    /// and heave of the origin of the body, in the axes of the ship. This is the linear velocity of
    /// the sails. Its horizontal part in world axes, i.e., `R (u, v, w)` projected onto the plane
    /// normal to the up direction, is the velocity of the reference frame, which moves the sails
    /// horizontally. Note that `velocity_heave` is not the rate of change of `heave`: with a pitch
    /// angle θ, the rate of change of the heave also has a part `u sin θ` from the surge velocity.
    pub velocity_surge: f64,
    pub velocity_sway: f64,
    pub velocity_heave: f64,
    /// The angular velocity of the ship, (p, q, r), in body axes. These are **not** the rates of
    /// change of the Euler angles of the rotation input, which are only the same for small angles.
    /// In degrees per second if `angles_in_degrees` is true, and in radians per second otherwise.
    pub angular_velocity_roll: f64,
    pub angular_velocity_pitch: f64,
    pub angular_velocity_yaw: f64,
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

    /// Velocities from finite differences of the heave and rotation inputs over the time since the
    /// previous step, in body axes, for debugging only: they are not used in the simulation, which
    /// always uses the velocity inputs. The linear velocity includes the velocity of the reference
    /// frame, so it can be compared directly with the linear velocity input. The difference between
    /// them is vertical in world axes, as the horizontal motion is the reference frame velocity
    /// from the linear velocity input. The angular velocity is in the same unit as the angular velocity
    /// input. Zero in the first time step, where there is no previous input, and in the first time
    /// step after a switch to a sail model with another rotation type. Computed from the raw input,
    /// before the moving average filter, if any.
    pub calculated_motion_velocity_linear_x: f64,
    pub calculated_motion_velocity_linear_y: f64,
    pub calculated_motion_velocity_linear_z: f64,
    pub calculated_motion_velocity_angular_x: f64,
    pub calculated_motion_velocity_angular_y: f64,
    pub calculated_motion_velocity_angular_z: f64,

    /// Magnitudes of the motion consistency residual, for debugging only: the difference between
    /// the velocity from the change in the pose over the time step and the average of the velocity
    /// inputs at both ends of the time step. Large values indicate that the pose and the velocity
    /// inputs do not describe the same motion, e.g., velocities in the wrong axes, with the wrong
    /// sign, or about another reference point than the origin of the body. Computed from the raw
    /// input, before the moving average filter, if any.
    ///
    /// The linear residual, in m/s, only checks the vertical motion, i.e., the heave input against
    /// the vertical part of the linear velocity input in world axes, as the horizontal motion is the
    /// reference frame velocity, which is consistent by definition. The angular residual is in the
    /// same unit as the angular velocity input. Both are zero in the first time step, as the
    /// calculated velocities above.
    pub motion_consistency_residual_linear: f64,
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
    /// The time history of the raw motion input, before the moving average filters, which is used
    /// for the calculated motion velocities and the motion consistency residuals. `None` before
    /// the first input, and after a switch of the sail model that starts the motion history again.
    raw_input_motion_history: Option<KinematicsTracker>,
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
    /// its state may be inconsistent after an error. All other outputs are set to zero, including
    /// the index of the active sail model and the motion debug outputs.
    fn set_error(&mut self, error: FmuError) {
        eprintln!("Stormbird lifting line dynamic FMU, {}", error);

        self.error_code = error.code;
        self.sail_model = None;
        self.raw_input_motion_history = None;
        self.active_sail_model_index = 0;

        self.set_zero_force_output();
        self.set_measurement_output(&[]);
        self.set_motion_debug_output([SpatialVector::default(); 2], [0.0; 2]);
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
        let (raw_motion_input, motion_input) = self.motion_input(&parameters)?;

        // The motion is updated in every time step, also while waiting for the simulation to start,
        // so that the time history of the motion (e.g., for the debug velocities from finite
        // differences and the consistency residual) is correct when the simulation starts. The
        // reference frame velocity follows from the same input, and is given to the time step.
        let reference_frame_velocity = self.update_motion(
            &motion_input, &raw_motion_input, simulation_time_step
        )?;

        let waiting_iterations_is_done =
            self.iterations_completed >= parameters.number_of_iterations_before_building_model;

        self.iterations_completed += 1;

        if !waiting_iterations_is_done {
            // The simulation is not run, but the motion is kept track of, so that the time history
            // of the motion is correct when the simulation starts
            self.sail_model_mut()?.lifting_line_simulation.advance_motion(
                simulation_time_step, reference_frame_velocity
            );

            return Ok(());
        }

        self.set_control_values(&parameters)?;

        let wind_condition = inputs::wind_condition(
            parameters.angles_in_degrees,
            self.wind_velocity,
            self.wind_direction_coming_from,
        );

        // The motion that the next time step will use. The velocity of the ship is part of the
        // motion, through the reference frame velocity and the linear velocity of the sails.
        let motion = self.sail_model()?.lifting_line_simulation.motion_preview(
            simulation_time_step, reference_frame_velocity
        );

        // The true wind, with the inflow corrections, if any, applied with the motion of the next
        // time step
        let freestream_velocity = {
            let model = self.sail_model_mut()?;

            let mut freestream_velocity = model.true_wind_velocity(&wind_condition, model_time);

            model.apply_inflow_corrections(&mut freestream_velocity, &motion);

            freestream_velocity
        };

        // The velocity felt by the sails, i.e., the freestream minus the motion of the sails
        let felt_ctrl_points_velocity: Vec<SpatialVector> = {
            let simulation = &self.sail_model()?.lifting_line_simulation;
            let line_force_model = &simulation.line_force_model;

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

        // The simulation is run also when the sails feel no freestream velocity, so that the time
        // history (flow acceleration, dynamic wake and dynamic stall) stays continuous, and the
        // loads that remain without freestream, e.g., from added mass, wake induction and input
        // power, are part of the output. Only the controller is held, see below.
        let felt_freestream_is_zero = felt_ctrl_points_velocity.iter()
            .all(|velocity| velocity.length_squared() == 0.0);

        let controller_loading = self.controller_loading;

        let model = self.sail_model_mut()?;

        let result = model.lifting_line_simulation.do_step(
            model_time,
            simulation_time_step,
            &freestream_velocity,
            reference_frame_velocity,
        );

        error_codes::check_result(&result)?;

        let flow_measurements = model.flow_measurements_from_simulation_result(
            controller_loading,
            &result
        );

        // The controller uses the communication step size, rather than the time since the previous
        // step, as the sail settings it computes are first used in the next step, at the end of
        // the communication step. The rate limits are therefore applied over this interval.
        //
        // Without freestream velocity, the measured flow direction is not defined, so the
        // controller is not updated, and the sail settings are held until the flow returns. The
        // held time is not counted in the rate limits, so the first change after the calm period
        // is limited to a single step.
        if !felt_freestream_is_zero {
            model.update_controller(model_time, time_step, &flow_measurements);
        }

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
    ///
    /// In the first simulated time step of the active sail model (at the start, after the waiting
    /// iterations, and after a switch of the model), the local wing angles from the input are set
    /// as initial values, so that they are not a step change from the angles in the builder, which
    /// would give a large wing angle rate in the first time step. Later changes of the input, without
    /// a controller, move the wings with a wing angle rate.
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

        if model_steps_completed == 0 {
            model.set_initial_local_wing_angles(&local_wing_angles);
            model.set_internal_state(&section_models_internal_state);
        } else if !model.has_controller() {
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

    /// Returns the motion input in the units used by Stormbird, as the raw input and the input that
    /// is used in the simulation, which is filtered with the moving average filters if they are
    /// activated. The rotation input is converted to a quaternion with the rotation type of the
    /// active sail model, the heave is along the up direction, and the velocities are in body axes.
    ///
    /// The inputs of the FMU are never changed, as they keep their value until the importer sets
    /// them again. The filters therefore always get the raw input, also if the importer does not
    /// set an input that has not changed.
    fn motion_input(&mut self, parameters: &FmuParameters) -> Result<(MotionInput, MotionInput), FmuError> {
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
            heave: self.heave,
            velocity_linear: SpatialVector::new(
                self.velocity_surge,
                self.velocity_sway,
                self.velocity_heave,
            ),
            velocity_angular: SpatialVector::new(
                angle(self.angular_velocity_roll),
                angle(self.angular_velocity_pitch),
                angle(self.angular_velocity_yaw),
            ),
        };

        let used_input = match &mut self.input_filters {
            Some(filters) => filters.filter(&raw_input),
            None => raw_input,
        };

        Ok((raw_input, used_input))
    }

    /// Sets the motion of the sails for the next time step from the input.
    ///
    /// - The pose is the rotation from the input, and a translation of `heave` along the up
    ///   direction of the wind environment, in world axes.
    /// - The body velocity is always the velocity input: (u, v, w) and (p, q, r) in body axes.
    /// - The velocity of the reference frame is the horizontal part of the linear velocity in
    ///   world axes, i.e., `R (u, v, w)` projected onto the plane normal to the up direction. The
    ///   horizontal motion of the sails is therefore the motion of the reference frame, and the
    ///   vertical motion is the heave. Together they describe the same motion as the velocity
    ///   input, if the inputs are consistent.
    ///
    /// The velocities from finite differences of the pose since the previous time step, over the
    /// given time step (which should be the time since the previous sample of the input), and the
    /// magnitudes of the motion consistency residual are given as outputs for debugging. They are
    /// computed from the raw input, before the moving average filters, as they are meant to check
    /// the input: a moving average over a number of samples keeps the pose and the velocity
    /// consistent only with a constant time step and a full window. They are not used in the
    /// simulation, and they are zero when there is no previous input.
    ///
    /// Returns the velocity of the reference frame, which must be given to the time step.
    fn update_motion(
        &mut self,
        motion_input: &MotionInput,
        raw_motion_input: &MotionInput,
        time_step: f64
    ) -> Result<FrameVector<World>, FmuError> {
        let motion_is_initialized = self.motion_is_initialized;

        let model = self.sail_model_mut()?;

        let up_direction = model.wind_environment.up_direction.normalize();

        let simulation = &mut model.lifting_line_simulation;

        let rotation_type = simulation.line_force_model.rotation_type;

        let (pose, body_velocity, reference_frame_velocity) =
            Self::pose_and_velocity(motion_input, up_direction);

        simulation.set_motion(SimulationMotionInput {
            pose: PoseInput::Pose(pose),
            body_velocity: BodyVelocityInput::Given(VelocityInput::Body(body_velocity)),
        })?;

        // The debug outputs are found from the raw input, with its own time history. Without a
        // previous input, or after a switch to a sail model with another rotation type, the history
        // starts again, and the outputs are zero, as there is no meaningful previous pose.
        let (raw_pose, raw_body_velocity, raw_reference_frame_velocity) =
            Self::pose_and_velocity(raw_motion_input, up_direction);

        if !motion_is_initialized {
            self.raw_input_motion_history = None;
        }

        let history = self.raw_input_motion_history.get_or_insert_with(
            || KinematicsTracker::new(raw_pose, &[])
        );

        let raw_motion = history.resolve(
            Some(&BodyVelocityInput::Given(VelocityInput::Body(raw_body_velocity))),
            raw_pose,
            rotation_type,
            raw_reference_frame_velocity,
            &[],
            time_step,
        );

        let (calculated_velocity, consistency_residual) = if motion_is_initialized {
            let calculated_velocity = history.resolve(
                Some(&BodyVelocityInput::FiniteDifference),
                raw_pose,
                rotation_type,
                raw_reference_frame_velocity,
                &[],
                time_step,
            ).body_velocity;

            let consistency_residual = raw_motion.consistency_residual;

            (
                [calculated_velocity.linear.raw(), calculated_velocity.angular.raw()],
                [consistency_residual.linear.raw().length(), consistency_residual.angular.raw().length()],
            )
        } else {
            ([SpatialVector::default(); 2], [0.0; 2])
        };

        history.commit_motion(raw_motion, &[]);

        self.set_motion_debug_output(calculated_velocity, consistency_residual);

        self.motion_is_initialized = true;

        Ok(reference_frame_velocity)
    }

    /// The pose, the body velocity and the reference frame velocity from the motion input:
    ///
    /// - The pose is the rotation from the input, and a translation of `heave` along the up
    ///   direction, in world axes.
    /// - The body velocity is the velocity input: (u, v, w) and (p, q, r) in body axes.
    /// - The velocity of the reference frame is the horizontal part of the linear velocity in
    ///   world axes.
    fn pose_and_velocity(
        motion_input: &MotionInput,
        up_direction: SpatialVector,
    ) -> (Pose, RigidBodyVelocity<Body>, FrameVector<World>) {
        let pose = Pose::from_quaternion(
            FrameVector::from_raw(motion_input.heave * up_direction),
            motion_input.rotation
        );

        let body_velocity = RigidBodyVelocity {
            linear: FrameVector::<Body>::from_raw(motion_input.velocity_linear),
            angular: FrameVector::<Body>::from_raw(motion_input.velocity_angular),
        };

        let reference_frame_velocity = FrameVector::<World>::from_raw(
            pose.apply_vector(body_velocity.linear).raw().project_on_plane(up_direction)
        );

        (pose, body_velocity, reference_frame_velocity)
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

    /// Sets the motion debug outputs: the calculated linear and angular velocities, and the
    /// magnitudes of the linear and angular consistency residuals, with the angular values in
    /// radians, converted to the output unit
    fn set_motion_debug_output(&mut self, calculated_velocity: [SpatialVector; 2], consistency_residual: [f64; 2]) {
        let angles_in_degrees = self.angles_in_degrees();
        let angular_output = |value: f64| inputs::output_angle(angles_in_degrees, value);

        let [calculated_linear, calculated_angular] = calculated_velocity;

        self.calculated_motion_velocity_linear_x = calculated_linear[0];
        self.calculated_motion_velocity_linear_y = calculated_linear[1];
        self.calculated_motion_velocity_linear_z = calculated_linear[2];
        self.calculated_motion_velocity_angular_x = angular_output(calculated_angular[0]);
        self.calculated_motion_velocity_angular_y = angular_output(calculated_angular[1]);
        self.calculated_motion_velocity_angular_z = angular_output(calculated_angular[2]);
        self.motion_consistency_residual_linear = consistency_residual[0];
        self.motion_consistency_residual_angular = angular_output(consistency_residual[1]);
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
