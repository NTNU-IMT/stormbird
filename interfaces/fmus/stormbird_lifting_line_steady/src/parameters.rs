// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use serde::{Deserialize, Serialize};

use stormbird_fmu_common::sail_models::SailModels;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Parameters for the steady Stormbird lifting line FMU, read from a single JSON file. The sail
/// models are structured data that can not be represented by the variable types in the FMI
/// standard, so all the settings for a setup are kept in this file.
pub struct FmuParameters {
    /// The complete sail model, i.e., the lifting line simulation, the wind environment and the
    /// optional controller. Either a single model, or a list of models where the active model is
    /// selected with the `sail_model_index` input of the FMU. The lifting line simulations must use
    /// quasi-steady settings, as a steady simulation can not use the dynamic wake.
    pub sail_model: SailModels,
    #[serde(default)]
    /// Whether the angles in the inputs and outputs are given in degrees, rather than radians
    pub angles_in_degrees: bool,
    #[serde(default)]
    /// If true, the simulations search for the controller loading that gives the highest effective
    /// power, i.e., the thrust times the ship speed minus the input power, up to the
    /// `controller_loading` input. Without a controller, the loading has no effect.
    pub optimize_loading: bool,
}
