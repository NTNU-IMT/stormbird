// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The sail models in the parameters file of the FMUs: reading the file, and building the models.

use serde::{Deserialize, Deserializer, Serialize};
use serde::de::{self, DeserializeOwned, MapAccess, SeqAccess, Visitor};
use serde::de::value::MapAccessDeserializer;

use std::fmt;
use std::path::{Path, PathBuf};

use stormbird::common_utils::simulation_mode::SimulationMode;
use stormbird::error::Error;
use stormbird::lifting_line::complete_sail_model::CompleteSailModel;
use stormbird::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder;

use crate::MAX_NR_SAILS;
use crate::error_codes::{self, FmuError};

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

    /// Builds all the sail models in the given mode, and checks that none of them has more sails
    /// than the FMUs have inputs and outputs for.
    ///
    /// All the models are built when the FMU is set up, so that errors in any of them are reported
    /// at the start of the simulation, rather than when the model is switched to.
    pub fn build<M: SimulationMode>(&self) -> Result<Vec<CompleteSailModel<M>>, FmuError> {
        let mut sail_models = Vec::with_capacity(self.builders().len());

        for (index, builder) in self.builders().iter().enumerate() {
            let sail_model = builder.build::<M>().map_err(|error| {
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

            sail_models.push(sail_model);
        }

        Ok(sail_models)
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

/// Returns the template with the given index, which is the `sail_model_index` input of the FMUs, or
/// an error if the index does not refer to one of the sail models.
pub fn sail_model_template<M: SimulationMode>(
    templates: &[CompleteSailModel<M>],
    index: i32,
) -> Result<&CompleteSailModel<M>, FmuError> {
    let nr_models = templates.len();

    usize::try_from(index).ok()
        .and_then(|index| templates.get(index))
        .ok_or_else(|| FmuError::new(
            error_codes::INVALID_SAIL_MODEL_INDEX,
            format!(
                "The sail model index is {}, but there are only {} sail model(s) in the \
                parameters file, with indices from 0 to {}",
                index, nr_models, nr_models.saturating_sub(1)
            )
        ))
}

/// The path to the parameters file: the given path, or, if it is empty, `parameters.json` in the
/// resource directory of the FMU.
pub fn parameters_path(parameters_path: &str, resource_path: &Path) -> PathBuf {
    if parameters_path.is_empty() {
        resource_path.join("parameters.json")
    } else {
        PathBuf::from(parameters_path)
    }
}

/// Reads the parameters of an FMU from a JSON file. Errors are given with the path to the file.
pub fn read_parameters<T: DeserializeOwned>(path: &Path) -> Result<T, FmuError> {
    let read = || -> Result<T, Error> {
        let json_string = std::fs::read_to_string(path)?;

        Ok(serde_json::from_str(&json_string)?)
    };

    read().map_err(|error| {
        FmuError::new(
            error.code(),
            format!(
                "Could not read the parameters file {}: {}",
                path.to_string_lossy(),
                error
            )
        )
    })
}
