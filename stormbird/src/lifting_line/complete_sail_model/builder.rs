// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use std::marker::PhantomData;

use serde::{Serialize, Deserialize};

use crate::lifting_line::simulation_builder::SimulationBuilder;
use crate::wind::environment::WindEnvironment;
use crate::controller::builder::ControllerBuilder;
use crate::controller::measurements::SpanwiseMeasurementBuilder;

use super::CompleteSailModel;
use super::settings::CompleteSailModelSettings;

use crate::common_utils::simulation_mode::SimulationMode;
use crate::error::Error;
use crate::lifting_line::simulation::Simulation as LiftingLineSimulation;
use crate::lifting_line::singularity_elements::symmetry_condition::SymmetryCondition;
use crate::lifting_line::wake::WakeModel;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Builder for the complete sail model
pub struct CompleteSailModelBuilder {
    /// Builder for the lifting line simulation of the sails
    pub lifting_line_simulation: SimulationBuilder,
    /// The model of the wind environment. The default wind environment is used if not given.
    #[serde(default)]
    pub wind_environment: WindEnvironment,
    /// Optional builder for the control system of the sails. Without a controller, the sails are
    /// operated with the local wing angles and internal states that are set directly on the model.
    #[serde(default)]
    pub controller: Option<ControllerBuilder>,
    /// Settings that are specific to the complete sail model
    #[serde(default)]
    pub settings: CompleteSailModelSettings
}

impl CompleteSailModelBuilder {
    /// Creates a builder from a JSON string
    pub fn new_from_string(setup_string: &str) -> Result<Self, Error> {
        let builder = serde_json::from_str(setup_string)?;
        
        Ok(builder)
    }

    /// Creates a builder from a JSON file
    pub fn new_from_file(file_path: &str) -> Result<Self, Error> {
        let string = std::fs::read_to_string(file_path)?;

        Self::new_from_string(&string)
    }

    /// Builds the complete sail model in the given
    /// [simulation mode](crate::common_utils::simulation_mode), e.g., `build::<Steady>()` or
    /// `build::<Dynamic>()`. The builder itself does not depend on the mode.
    ///
    /// The inflow corrections of the wind environment, if any, are given to the line force model,
    /// where they are applied to the felt velocity.
    ///
    /// # Errors
    /// If the settings are not valid, see [`CompleteSailModelSettings::check_settings`], if the
    /// inflow corrections are not valid, if the lifting line simulation or the controller can not
    /// be built, or if the wake has a symmetry plane that is not normal to the `up_direction` of
    /// the wind environment, as the ship then moves through the plane.
    pub fn build<M: SimulationMode>(&self) -> Result<CompleteSailModel<M>, Error> {
        self.settings.check_settings()?;

        if let Some(inflow_corrections) = &self.wind_environment.inflow_corrections {
            inflow_corrections.check()?;
        }

        let mut lifting_line_simulation = self.lifting_line_simulation.build()?;

        self.check_symmetry_plane(&lifting_line_simulation)?;

        lifting_line_simulation.line_force_model.inflow_corrections =
            self.wind_environment.inflow_corrections.clone();

        let line_force_model = &lifting_line_simulation.line_force_model;

        let controller = match &self.controller {
            Some(controller_builder) => Some(controller_builder.build::<M>(line_force_model)?),
            None => None,
        };

        let default_spanwise_measurement = SpanwiseMeasurementBuilder::default()
            .build(line_force_model)?;

        Ok(CompleteSailModel {
            lifting_line_simulation,
            wind_environment: self.wind_environment.clone(),
            controller,
            settings: self.settings.clone(),
            default_spanwise_measurement,
            _mode: PhantomData,
        })
    }

    /// Checks that the symmetry plane of the wake, if any, is normal to the up direction of the
    /// wind environment, so that the ship velocity, which is horizontal, is along the plane
    fn check_symmetry_plane<M: SimulationMode>(&self, simulation: &LiftingLineSimulation<M>) -> Result<(), Error> {
        let normal_index = match simulation.wake_data.symmetry_condition() {
            SymmetryCondition::NoSymmetry => return Ok(()),
            SymmetryCondition::X => 0,
            SymmetryCondition::Y => 1,
            SymmetryCondition::Z => 2,
        };

        let up_direction = self.wind_environment.up_direction;

        let normal_to_plane = (0..3)
            .filter(|index| *index != normal_index)
            .all(|index| up_direction[index] == 0.0);

        if !normal_to_plane {
            return Err(Error::invalid_input(format!(
                "The symmetry plane of the wake ({:?}) must be normal to the up direction of the                  wind environment ({:?}), as the ship moves horizontally",
                simulation.wake_data.symmetry_condition(), up_direction
            )));
        }

        Ok(())
    }
}
