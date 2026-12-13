// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Code shared by the Stormbird lifting line FMUs, `stormbird_lifting_line_steady` and
//! `stormbird_lifting_line_dynamic`: the error codes, the sail models in the parameters file, the
//! conversion of the inputs that are the same in both FMUs, and the outputs of the forces and the
//! flow measurements.
//!
//! The FMI variables themselves are fields of each FMU structure, as they differ between the FMUs.
//! The macros in this crate copy values between the shared structures and these fields, so that
//! the long lists of fields for each sail are only written once.

pub mod error_codes;
pub mod inputs;
pub mod outputs;
pub mod sail_models;

/// The maximum number of sails, given by the number of inputs and outputs for each sail
pub const MAX_NR_SAILS: usize = 10;

#[cfg(test)]
mod tests;
