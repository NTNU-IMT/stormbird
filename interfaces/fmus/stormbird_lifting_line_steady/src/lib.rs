// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Functional Mockup Unit (FMU) for steady lifting line simulations with the Stormbird library.
//!
//! Each call to `do_step` is an independent steady state simulation with the steady
//! [`CompleteSailModel`] from Stormbird, e.g., for a ship simulator that searches for the steady
//! ship speed. The result does not depend on the time, the time step or earlier steps.
//! Time-domain simulations are done with the dynamic FMU, `stormbird_lifting_line_dynamic`. See
//! the README and the Stormbird book for more information.

mod parameters;
mod setup;

use fmu_from_struct::prelude::*;

use stormath::spatial_vector::SpatialVector;
use stormath::frame::FrameVector;
use stormbird::common_utils::motion::PoseInput;
use stormbird::common_utils::results::simulation::SimulationResult;
use stormbird::common_utils::simulation_mode::Steady;
use stormbird::controller::input::ControllerInput;
use stormbird::lifting_line::complete_sail_model::CompleteSailModel;

use stormbird_fmu_common::error_codes::{self, FmuError};
use stormbird_fmu_common::inputs;
use stormbird_fmu_common::outputs::FmuOutputs;
use stormbird_fmu_common::sail_models;
use stormbird_fmu_common::{
    local_wing_angle_inputs, section_models_internal_state_inputs, write_fmu_outputs,
};

use parameters::FmuParameters;

pub use stormbird_fmu_common::MAX_NR_SAILS;

// Exactly one version of the FMI standard must be selected with the cargo features
#[cfg(all(feature = "fmi2", feature = "fmi3"))]
compile_error!("The features 'fmi2' and 'fmi3' are mutually exclusive. Select only one of them.");

#[cfg(not(any(feature = "fmi2", feature = "fmi3")))]
compile_error!("Select the version of the FMI standard with either the 'fmi2' or the 'fmi3' feature.");

#[derive(Debug, Default, Clone, Fmu)]
#[cfg_attr(feature = "fmi2", fmu_from_struct(fmi_version = 2))]
#[cfg_attr(feature = "fmi3", fmu_from_struct(fmi_version = 3))]
/// FMU for steady lifting line simulations, using the Stormbird library. Each step is an
/// independent steady state simulation.
pub struct StormbirdLiftingLineSteady {
    #[fmu_from_struct(parameter)]
    /// Path to the parameters file. If empty, the parameters file is expected to be in the resource
    /// directory of the FMU.
    pub parameters_path: String,
    #[fmu_from_struct(input)]
    /// Variables specifying the wind conditions.
    pub wind_velocity: f64,
    pub wind_direction_coming_from: f64,
    /// The speed of the ship, along the direction of the ship, which is the horizontal part of the
    /// thrust direction of the sail model, rotated with the pose.
    pub ship_speed: f64,
    /// The rotation of the ship, i.e., the angles around the x, y and z axes (roll, pitch and
    /// heading), applied in the order given by the rotation type of the sail model.
    pub rotation_x: f64,
    pub rotation_y: f64,
    pub rotation_z: f64,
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
    /// The loading of the controller, from 0 (sails in neutral position) to 1 (maximum values). With
    /// `optimize_loading`, the maximum loading in the search for the highest effective power.
    pub controller_loading: f64,
    /// Index of the active sail model, starting at zero, when the parameters file contains a list
    /// of sail models. Must be zero if the parameters file contains a single sail model.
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

    /// The FmuInfo variable is used by the fmu_from_struct macro to store information given about
    /// the FMU using the FMI-standard. This includes, for instance, the path to the unzipped
    /// resource directory which is later used to set a default path to the parameters file.
    pub fmu_info: FmuInfo,

    /// The number of steps where the sail model was simulated, since it was activated
    model_steps_completed: usize,

    /// Non public variables containing functionality from the Stormbird library
    parameters: Option<FmuParameters>,
    /// The active sail model, which is a copy of one of the templates
    sail_model: Option<CompleteSailModel<Steady>>,
    /// All the sail models from the parameters file, built but never simulated
    sail_model_templates: Vec<CompleteSailModel<Steady>>,
    /// The values of the outputs that are the same in both FMUs, which are copied into the output
    /// fields
    outputs: FmuOutputs,
}

impl FmuFunctions for StormbirdLiftingLineSteady {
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

    /// Runs a steady state simulation with the current inputs. The time and the communication step
    /// size are not used. Errors, including panics, are reported through the `error_code` output,
    /// rather than as an error status to the importer. After an error, the model is not simulated
    /// anymore, and all the outputs are zero, until the FMU is restarted.
    fn do_step(&mut self, _current_time: f64, _time_step: f64) {
        if self.error_code != error_codes::OK {
            return;
        }

        let result = error_codes::run_guarded(
            error_codes::PANIC_DURING_TIME_STEP,
            || self.step()
        );

        if let Err(error) = result {
            self.set_error(error);
        }
    }
}

impl StormbirdLiftingLineSteady {
    /// Stores the error code as output, prints the error message, and removes the sail model. All
    /// other outputs are set to zero.
    fn set_error(&mut self, error: FmuError) {
        eprintln!("Stormbird lifting line steady FMU, {}", error);

        self.error_code = error.code;
        self.sail_model = None;
        self.active_sail_model_index = 0;

        self.set_zero_force_output();
        self.set_measurement_output(&[]);
    }

    /// Runs a single steady state simulation
    fn step(&mut self) -> Result<(), FmuError> {
        let Some(parameters) = self.parameters.clone() else {
            return Err(FmuError::new(
                error_codes::MODEL_NOT_INITIALIZED,
                "The model is not set up. The initialization mode must be exited before simulating"
            ));
        };

        // A steady model has no state to carry over, so a switch is only a change of the model
        if self.sail_model_index != self.active_sail_model_index {
            eprintln!(
                "Stormbird lifting line steady FMU: switching from sail model {} to {}",
                self.active_sail_model_index, self.sail_model_index
            );

            self.activate_sail_model(self.sail_model_index)?;
        }

        self.set_pose(&parameters)?;
        self.set_control_values(&parameters)?;

        let wind_condition = inputs::wind_condition(
            parameters.angles_in_degrees,
            self.wind_velocity,
            self.wind_direction_coming_from,
        );

        let ship_speed = self.ship_speed;

        if !ship_speed.is_finite() {
            return Err(FmuError::new(
                error_codes::NON_FINITE_INPUT,
                "The ship speed is not finite. Check the ship speed input"
            ));
        }

        let model = self.sail_model()?;

        // The true wind at the control points, in world axes, for the input checks. The wind
        // condition has no gusts, so the time is not used. The inflow corrections, if any, are
        // applied in the simulation of the model, and only scale and rotate the velocity.
        let freestream_velocity = model.true_wind_velocity(&wind_condition, 0.0);

        let reference_frame_velocity = model.reference_frame_velocity_from_ship_speed(ship_speed)
            .raw();

        // The velocity felt by the sails, i.e., the wind minus the velocity of the ship
        let nr_ctrl_points = model.lifting_line_simulation.line_force_model.nr_span_lines();

        let felt_ctrl_points_velocity: Vec<SpatialVector> = freestream_velocity[0..nr_ctrl_points]
            .iter()
            .map(|velocity| *velocity - reference_frame_velocity)
            .collect();

        let is_finite = |velocity: &SpatialVector| (0..3).all(|i| velocity[i].is_finite());

        if !felt_ctrl_points_velocity.iter().all(is_finite) {
            return Err(FmuError::new(
                error_codes::NON_FINITE_INPUT,
                "The freestream velocity or the ship velocity is not finite. Check the wind and \
                ship speed input"
            ));
        }

        let felt_freestream_is_zero = felt_ctrl_points_velocity.iter()
            .all(|velocity| velocity.length_squared() == 0.0);

        let controller_loading = self.controller_loading;

        let model = self.sail_model_mut()?;

        let result = if felt_freestream_is_zero {
            // Without freestream velocity, the flow direction that the controller measures is not
            // defined, so the model is solved with the current sail settings, without the
            // controller and the optimization of the loading. The result gives the loads that
            // remain without freestream, e.g., the input power.
            let reference_frame_velocity = FrameVector::from_raw(reference_frame_velocity);

            let freestream_velocity = model.freestream_velocity_with_reference_frame_velocity(
                &wind_condition, reference_frame_velocity
            );

            model.lifting_line_simulation.solve(&freestream_velocity, reference_frame_velocity)
        } else if parameters.optimize_loading {
            model.simulate_optimal(&wind_condition, ship_speed, controller_loading)
        } else {
            model.simulate(&wind_condition, ship_speed, controller_loading)
        };

        error_codes::check_result(&result)?;

        let flow_measurements = model.flow_measurements_from_simulation_result(
            controller_loading,
            &result
        );

        self.model_steps_completed += 1;

        // The result, and so the outputs, are in the body frame, with the moments about the origin
        // of the body
        self.set_force_output(&result);
        self.set_measurement_output(&flow_measurements);

        Ok(())
    }

    fn sail_model(&self) -> Result<&CompleteSailModel<Steady>, FmuError> {
        self.sail_model.as_ref().ok_or_else(|| FmuError::new(
            error_codes::MODEL_NOT_INITIALIZED,
            "The sail model is not set up"
        ))
    }

    fn sail_model_mut(&mut self) -> Result<&mut CompleteSailModel<Steady>, FmuError> {
        self.sail_model.as_mut().ok_or_else(|| FmuError::new(
            error_codes::MODEL_NOT_INITIALIZED,
            "The sail model is not set up"
        ))
    }

    /// Sets the pose of the sail model from the rotation inputs, at the origin
    fn set_pose(&mut self, parameters: &FmuParameters) -> Result<(), FmuError> {
        let angle = |value: f64| inputs::input_angle(parameters.angles_in_degrees, value);

        let rotation = SpatialVector::new(
            angle(self.rotation_x),
            angle(self.rotation_y),
            angle(self.rotation_z),
        );

        if !(0..3).all(|i| rotation[i].is_finite()) {
            return Err(FmuError::new(
                error_codes::NON_FINITE_INPUT,
                "The rotation is not finite. Check the rotation input"
            ));
        }

        let model = self.sail_model_mut()?;

        let rotation_type = model.lifting_line_simulation.line_force_model.rotation_type;

        model.set_pose(PoseInput::from_euler_angles(
            SpatialVector::default(),
            rotation,
            rotation_type,
        ));

        Ok(())
    }

    /// Sets the control values of the sails from the input, if there is no controller. With a
    /// controller, the input is only used as initial values in the first step of a model.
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
    fn set_force_output(&mut self, result: &SimulationResult) {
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
