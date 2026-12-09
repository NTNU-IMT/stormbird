// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! C interface to the complete sail model, with one opaque type per simulation mode:
//!
//! - `CompleteSailModelSteady`, with the `complete_sail_model_steady_*` functions, for
//!   steady-state conditions (see [`steady`]).
//! - `CompleteSailModelDynamic`, with the `complete_sail_model_dynamic_*` functions, for
//!   time-domain simulations (see [`dynamic`]).
//!
//! The functions that are the same in both modes exist for both types, as thin wrappers around a
//! generic implementation in [`shared`]. Each function is written out explicitly, so that cbindgen
//! includes it, with its documentation, in the header.

pub(crate) mod shared;
pub mod steady;
pub mod dynamic;

use stormbird::common_utils::simulation_mode::{SimulationMode, Steady, Dynamic};

pub use steady::*;
pub use dynamic::*;

/// Opaque pointer structure to a complete sail model in the steady mode
#[repr(C)]
pub struct CompleteSailModelSteady {
    _private: [u8; 0],
}

/// Opaque pointer structure to a complete sail model in the dynamic mode
#[repr(C)]
pub struct CompleteSailModelDynamic {
    _private: [u8; 0],
}

/// Connects an opaque model type to the simulation mode of the Rust model that it points to
pub(crate) trait OpaqueCompleteSailModel {
    type Mode: SimulationMode;
}

impl OpaqueCompleteSailModel for CompleteSailModelSteady {
    type Mode = Steady;
}

impl OpaqueCompleteSailModel for CompleteSailModelDynamic {
    type Mode = Dynamic;
}
