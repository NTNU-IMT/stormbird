// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use serde::{Deserialize, Deserializer, Serialize};
use serde::de::{self, MapAccess, SeqAccess, Visitor};
use serde::de::value::MapAccessDeserializer;

use std::fmt;
use std::path::Path;

use stormbird::error::Error;
use stormbird::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder;
use stormbird::lifting_line::simulation_builder::SimulationSettings;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Parameters for the Stormbird lifting line FMU, read from a single JSON file. These variables
/// could also be part of the FMU directly. However, they are stored in a separate JSON file, as
/// several of them are structured data, such as the sail models, that can not be represented by
/// the variable types in the FMI standard, and to keep all the settings for a setup in one place.
pub struct FmuParameters {
    /// The complete sail model, i.e., the lifting line simulation, the wind environment and the
    /// optional controller. Either a single model, or a list of models where the active model is
    /// selected with the `sail_model_index` input of the FMU.
    pub sail_model: SailModels,
    #[serde(default)]
    /// Switch to specify if angles is given in degrees or radians.
    pub angles_in_degrees: bool,
    #[serde(default)]
    /// Switch to specify whether or not to use the motion velocity input
    pub use_motion_velocity: bool,
    #[serde(default)]
    /// Switch to specify which coordinate system the input motion velocity is given in.
    pub motion_velocity_in_body_fixed_frame: bool,
    #[serde(default)]
    /// Switch to specify whether to apply the motion velocity directly or to use the linear
    /// velocity as freestream. WARNING: this switch must be used with care. It does not make sense
    /// to set this to true if the translation is also actively used. This should only be used if
    /// the translation is always zero. It can be used with rotation.
    pub use_motion_velocity_linear_as_freestream: bool,
    #[serde(default)]
    /// If larger than zero, this variable is used to construct moving average filters on the input
    pub input_moving_average_window_size: usize,
    #[serde(default)]
    /// If larger than zero, the model is not simulated until this number of time steps have been
    /// completed. This is useful in situations where the input velocity may not be properly set
    /// until a couple of time steps into the simulation.
    pub number_of_iterations_before_building_model: usize,
    #[serde(default)]
    /// If true, each time step is a steady state simulation with the steady state methods of the
    /// complete sail model, rather than a step in a time-domain simulation. The sails are placed at
    /// the input translation and rotation without any motion velocity, the ship velocity is the
    /// linear motion velocity input, and the controller, if any, is iterated until it converges.
    /// The lifting line simulation must use quasi-steady settings.
    pub steady_state: bool,
    #[serde(default)]
    /// If true, the steady state simulations search for the controller loading that gives the
    /// highest effective power, up to the `controller_loading` input. Only used together with
    /// `steady_state`.
    pub steady_state_optimize_loading: bool,
}

#[derive(Debug, Clone, Serialize)]
#[serde(untagged)]
/// One or more complete sail models. In JSON, a single model is given as an object, and multiple
/// models as a list of objects.
///
/// The deserialization is implemented manually, rather than derived with `untagged`, so that the
/// errors from the sail models, e.g., unknown fields, are reported as they are, with the location
/// in the file. An untagged enum replaces all such errors with a generic message.
pub enum SailModels {
    Single(CompleteSailModelBuilder),
    Multiple(Vec<CompleteSailModelBuilder>),
}

impl SailModels {
    /// Returns the builders for all the sail models. A single model gives a slice with one element.
    pub fn builders(&self) -> &[CompleteSailModelBuilder] {
        match self {
            Self::Single(builder) => std::slice::from_ref(builder),
            Self::Multiple(builders) => builders,
        }
    }
}

impl<'de> Deserialize<'de> for SailModels {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct SailModelsVisitor;

        impl<'de> Visitor<'de> for SailModelsVisitor {
            type Value = SailModels;

            fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
                formatter.write_str("a complete sail model, or a list of complete sail models")
            }

            /// A JSON object, which is a single sail model
            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<SailModels, A::Error> {
                CompleteSailModelBuilder::deserialize(MapAccessDeserializer::new(map))
                    .map(SailModels::Single)
            }

            /// A JSON array, which is a list of sail models
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<SailModels, A::Error> {
                let mut builders = Vec::new();

                while let Some(builder) = seq.next_element::<CompleteSailModelBuilder>()? {
                    builders.push(builder);
                }

                if builders.is_empty() {
                    return Err(de::Error::invalid_length(0, &"at least one sail model"));
                }

                Ok(SailModels::Multiple(builders))
            }
        }

        deserializer.deserialize_any(SailModelsVisitor)
    }
}

impl FmuParameters {
    /// Checks that the settings are consistent, for all the sail models
    pub fn check(&self) -> Result<(), Error> {
        if self.steady_state_optimize_loading && !self.steady_state {
            return Err(Error::invalid_input(
                "steady_state_optimize_loading can only be used together with steady_state"
            ));
        }

        for (index, builder) in self.sail_model.builders().iter().enumerate() {
            let is_quasi_steady = matches!(
                builder.lifting_line_simulation.simulation_settings,
                SimulationSettings::QuasiSteady(_)
            );

            if self.steady_state && !is_quasi_steady {
                return Err(Error::invalid_input(format!(
                    "The steady state mode of the FMU requires quasi-steady settings for the \
                    lifting line simulation, which is not the case for the sail model with index {}",
                    index
                )));
            }
        }

        Ok(())
    }

    /// Construct a new Parameters object from a JSON file.
    pub fn from_json_file(file_path: &Path) -> Result<Self, Error> {
        let json_string = std::fs::read_to_string(file_path)?;

        Ok(serde_json::from_str(&json_string)?)
    }
}
