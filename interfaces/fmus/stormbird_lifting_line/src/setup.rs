// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use super::*;

impl StormbirdLiftingLine {
    /// Function that checks if the parameters file path is set, and if not, sets the default path
    /// to the resource directory of the FMU.
    pub fn parameters_path(&self) -> PathBuf {
        if self.parameters_path.is_empty() {
            let mut path = self.fmu_info.resource_path.clone();

            path.push("parameters.json");

            path
        } else {
            PathBuf::from(&self.parameters_path)
        }
    }

    /// Reads the parameters file and builds all the parts of the model.
    ///
    /// All the sail models in the parameters file are built here, so that errors in any of them are
    /// reported when the FMU is set up, rather than when the model is switched to during a
    /// simulation. The built models are kept as templates, which are cloned when they are
    /// activated, so that switching is fast and always starts from a fresh state.
    pub fn initialize(&mut self) -> Result<(), FmuError> {
        let parameters_path = self.parameters_path();

        let parameters = FmuParameters::from_json_file(&parameters_path).map_err(|error| {
            FmuError::new(
                error.code(),
                format!(
                    "Could not read the parameters file {}: {}",
                    parameters_path.to_string_lossy(),
                    error
                )
            )
        })?;

        parameters.check()?;

        let mut sail_model_templates = Vec::with_capacity(parameters.sail_model.builders().len());

        for (index, builder) in parameters.sail_model.builders().iter().enumerate() {
            let sail_model = builder.build().map_err(|error| {
                FmuError::new(
                    error.code(),
                    format!("Could not build the sail model with index {}: {}", index, error)
                )
            })?;

            let nr_sails = sail_model.get_number_of_sails();

            if nr_sails > MAX_NR_SAILS {
                return Err(FmuError::new(
                    error_codes::TOO_MANY_SAILS,
                    format!(
                        "The sail model with index {} has {} sails, but the FMU only supports up \
                        to {} sails",
                        index, nr_sails, MAX_NR_SAILS
                    )
                ));
            }

            sail_model_templates.push(sail_model);
        }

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
    /// model to the new, which keeps the velocities from finite differences correct. This is only
    /// done when both models use the same rotation type, as the rotation angles otherwise have a
    /// different meaning. Otherwise, the next time step sets the position with zero velocity, as in
    /// the first time step of the FMU.
    pub fn activate_sail_model(&mut self, index: i32, time_offset: f64) -> Result<(), FmuError> {
        let nr_models = self.sail_model_templates.len();

        let template = usize::try_from(index).ok()
            .and_then(|index| self.sail_model_templates.get(index))
            .ok_or_else(|| FmuError::new(
                error_codes::INVALID_SAIL_MODEL_INDEX,
                format!(
                    "The sail model index is {}, but there are only {} sail model(s) in the \
                    parameters file, with indices from 0 to {}",
                    index, nr_models, nr_models.saturating_sub(1)
                )
            ))?;

        let mut new_model = template.clone();

        let previous_motion = self.sail_model.as_ref()
            .map(|model| &model.lifting_line_simulation.line_force_model.rigid_body_motion);

        let keep_motion = self.motion_is_initialized && previous_motion.is_some_and(|motion|
            motion.rotation_type ==
                new_model.lifting_line_simulation.line_force_model.rigid_body_motion.rotation_type
        );

        if keep_motion {
            let line_force_model = &mut new_model.lifting_line_simulation.line_force_model;

            line_force_model.rigid_body_motion = previous_motion.unwrap().clone();
            line_force_model.update_global_data_representations();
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
