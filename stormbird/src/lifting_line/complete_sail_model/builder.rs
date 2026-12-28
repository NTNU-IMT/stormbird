// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use std::marker::PhantomData;

use serde::{Serialize, Deserialize};

use stormath::spatial_vector::SpatialVector;

use crate::lifting_line::simulation_builder::SimulationBuilder;
use crate::wind::environment::WindEnvironment;
use crate::controller::builder::ControllerBuilder;
use crate::controller::measurements::SpanwiseMeasurementBuilder;
use crate::inflow_corrections::{InflowCorrections, InflowCorrectionsBuilder};
use crate::line_force_model::LineForceModel;

use super::CompleteSailModel;
use super::settings::CompleteSailModelSettings;

use crate::common_utils::simulation_mode::SimulationMode;
use crate::error::Error;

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
    /// Optional empirical corrections of the inflow to the sails, for the disturbances from the
    /// ship, see [`inflow_corrections`](crate::inflow_corrections). They are built for the
    /// reference span lines of the sails, and follow the pose of the line force model.
    #[serde(default)]
    pub inflow_corrections: Option<InflowCorrectionsBuilder>,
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
    /// The inflow corrections, if any, are built for the reference span lines of the line force
    /// model.
    ///
    /// # Errors
    /// If the settings are not valid, see [`CompleteSailModelSettings::check_settings`], if the
    /// inflow corrections are not valid, or if the lifting line simulation or the controller can
    /// not be built.
    pub fn build<M: SimulationMode>(&self) -> Result<CompleteSailModel<M>, Error> {
        self.settings.check_settings()?;

        let lifting_line_simulation = self.lifting_line_simulation.build()?;

        let line_force_model = &lifting_line_simulation.line_force_model;

        let inflow_corrections = match &self.inflow_corrections {
            Some(builder) => Some(Self::build_inflow_corrections(builder, line_force_model)?),
            None => None,
        };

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
            inflow_corrections,
            settings: self.settings.clone(),
            default_spanwise_measurement,
            _mode: PhantomData,
        })
    }

    /// Builds the inflow corrections for the reference span lines of the line force model, i.e.,
    /// in the body frame, before the local wing angles, with the pose of the line force model
    fn build_inflow_corrections(
        builder: &InflowCorrectionsBuilder,
        line_force_model: &LineForceModel,
    ) -> Result<InflowCorrections, Error> {
        let wing_span_lines: Vec<Vec<[SpatialVector; 2]>> =
            line_force_model.wing_indices.iter()
                .map(|range| line_force_model.reference_span_lines[range.clone()].iter()
                    .map(|line| [line.start_point.raw(), line.end_point.raw()])
                    .collect()
                )
                .collect();

        let mut inflow_corrections = builder.build(&wing_span_lines)?;

        inflow_corrections.set_pose(line_force_model.pose);

        Ok(inflow_corrections)
    }
}
