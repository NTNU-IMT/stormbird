// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use super::*;

impl StormbirdLiftingLineDynamic {
    /// Reads the parameters file and builds all the parts of the model.
    ///
    /// All the sail models in the parameters file are built here, so that errors in any of them are
    /// reported when the FMU is set up, rather than when the model is switched to during a
    /// simulation. The built models are kept as templates, which are cloned when they are
    /// activated, so that switching is fast and always starts from a fresh state.
    pub fn initialize(&mut self) -> Result<(), FmuError> {
        let parameters_path = sail_models::parameters_path(
            &self.parameters_path,
            &self.fmu_info.resource_path
        );

        let parameters: FmuParameters = sail_models::read_parameters(&parameters_path)?;

        let sail_model_templates = parameters.sail_model.build::<Dynamic>()?;

        if parameters.input_moving_average_window_size > 0 {
            self.input_filters = Some(
                InputFilters::new(parameters.input_moving_average_window_size)
            );
        }

        if self.time_model_scale > 0.0 {
            self.time_model_scaling = Some(
                ModelScaling {
                    scale: self.time_model_scale
                }
            );
        }

        self.parameters = Some(parameters);
        self.sail_model_templates = sail_model_templates;

        // The first model is activated with the time of the model equal to the time of the FMU, as
        // before multiple sail models were supported.
        self.activate_sail_model(self.sail_model_index, 0.0)?;

        Ok(())
    }

    /// Activates the sail model with the given index, as a fresh copy of the template. The time
    /// offset is subtracted from the time of the FMU before it is given to the sail model, so that
    /// the time of the model starts at zero when the model is switched to during a simulation.
    ///
    /// Everything that depends on the history of the active sail model is reset, so that the new
    /// model behaves as if the FMU was restarted with it. This includes the wake, the dynamic stall
    /// models and the controller, which are fresh in the copy, and the number of time steps where
    /// the model is simulated, so that the local wing angles and internal states from the input are
    /// used as initial values for a controller. All the outputs for the sails are set to zero, so
    /// that outputs for sails that are not in the new model are not left with old values.
    ///
    /// The motion of the ship is continuous across a switch, so the motion is moved from the old
    /// model to the new, which keeps the time history of the motion (e.g., for the debug velocities
    /// from finite differences and the consistency residual) correct. This is only done when both
    /// models use the same rotation type, as the rotation angles otherwise have a different
    /// meaning. Otherwise, the next time step starts the time history again, as in the first time
    /// step of the FMU, where the debug outputs are zero.
    pub fn activate_sail_model(&mut self, index: i32, time_offset: f64) -> Result<(), FmuError> {
        let mut new_model = sail_models::sail_model_template(&self.sail_model_templates, index)?
            .clone();

        let previous_simulation = self.sail_model.as_ref()
            .map(|model| &model.lifting_line_simulation);

        let keep_motion = self.motion_is_initialized && previous_simulation.is_some_and(|simulation|
            simulation.line_force_model.rotation_type ==
                new_model.lifting_line_simulation.line_force_model.rotation_type
        );

        if keep_motion {
            new_model.lifting_line_simulation.continue_motion_from(previous_simulation.unwrap());
        }

        // Nothing can fail after this point, so the state of the FMU is changed as a whole
        self.sail_model = Some(new_model);
        self.active_sail_model_index = index;
        self.sail_model_time_offset = time_offset;
        self.model_steps_completed = 0;
        self.motion_is_initialized = keep_motion;

        self.set_zero_force_output();
        self.set_measurement_output(&[]);

        Ok(())
    }
}
