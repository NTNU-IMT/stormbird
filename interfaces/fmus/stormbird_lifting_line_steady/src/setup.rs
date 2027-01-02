// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use super::*;

impl StormbirdLiftingLineSteady {
    /// Reads the parameters file and builds all the sail models, in the steady mode.
    ///
    /// All the sail models in the parameters file are built here, so that errors in any of them are
    /// reported when the FMU is set up, rather than when the model is switched to. This includes
    /// sail models with dynamic settings for the lifting line simulation, as a steady simulation
    /// can only use the quasi-steady wake (error code 3).
    pub fn initialize(&mut self) -> Result<(), FmuError> {
        let parameters_path = sail_models::parameters_path(
            &self.parameters_path,
            &self.fmu_info.resource_path
        );

        let parameters: FmuParameters = sail_models::read_parameters(&parameters_path)?;

        let sail_model_templates = parameters.sail_model.build::<Steady>()?;

        self.parameters = Some(parameters);
        self.sail_model_templates = sail_model_templates;

        self.activate_sail_model(self.sail_model_index)?;

        Ok(())
    }

    /// Activates the sail model with the given index, as a fresh copy of the template. The local
    /// wing angles and internal states from the input are used as initial values for a controller
    /// in the first step, and all the outputs for the sails are set to zero, so that outputs for
    /// sails that are not in the new model are not left with old values.
    pub fn activate_sail_model(&mut self, index: i32) -> Result<(), FmuError> {
        let new_model = sail_models::sail_model_template(&self.sail_model_templates, index)?
            .clone();

        self.sail_model = Some(new_model);
        self.active_sail_model_index = index;
        self.model_steps_completed = 0;

        self.set_zero_force_output();
        self.set_measurement_output(&[]);

        Ok(())
    }
}
