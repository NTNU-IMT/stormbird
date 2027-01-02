// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Error codes for the `error_code` output of the FMUs.
//!
//! The FMUs never crash, or return an error status to the importer, due to errors in the input or
//! in the simulation. Instead, the error is reported as a non-zero `error_code` output, and the
//! error message is printed to the standard error output. The codes from 1 to 9 are the same as
//! [`stormbird::error::Error::code`], while the codes from 10 and up are specific to the FMUs.

use std::any::Any;
use std::fmt;
use std::panic::{catch_unwind, AssertUnwindSafe};

use stormbird::common_utils::results::simulation::SimulationResult;

/// No error
pub const OK: i32 = 0;
/// A panic was caught while setting up the model
pub const PANIC_DURING_INITIALIZATION: i32 = 10;
/// A panic was caught while simulating a time step
pub const PANIC_DURING_TIME_STEP: i32 = 11;
/// The simulation gave forces, moments or input power that are not finite, e.g., NaN
pub const NON_FINITE_RESULT: i32 = 12;
/// The sail model has more sails than the FMU has inputs and outputs for
pub const TOO_MANY_SAILS: i32 = 13;
/// A step was requested, but the model was not set up
pub const MODEL_NOT_INITIALIZED: i32 = 14;
/// The input gave a freestream velocity that is not finite, e.g., NaN
pub const NON_FINITE_INPUT: i32 = 15;
/// The `sail_model_index` input does not refer to one of the sail models in the parameters file
pub const INVALID_SAIL_MODEL_INDEX: i32 = 16;

#[derive(Debug, Clone)]
/// An error in the FMU, with the code that is given as output and a message that is printed
pub struct FmuError {
    pub code: i32,
    pub message: String,
}

impl FmuError {
    pub fn new(code: i32, message: impl Into<String>) -> Self {
        Self { code, message: message.into() }
    }

    /// Creates an error from a panic payload, as returned by `std::panic::catch_unwind`
    pub fn from_panic(code: i32, payload: Box<dyn Any + Send>) -> Self {
        let message = if let Some(message) = payload.downcast_ref::<&str>() {
            message.to_string()
        } else if let Some(message) = payload.downcast_ref::<String>() {
            message.clone()
        } else {
            "unknown panic".to_string()
        };

        Self::new(code, format!("Panic: {}", message))
    }
}

impl From<stormbird::error::Error> for FmuError {
    fn from(error: stormbird::error::Error) -> Self {
        Self::new(error.code(), error.to_string())
    }
}

/// Runs the function, and converts a panic into an error with the given code, so that panics are
/// reported through the `error_code` output rather than crashing the importer of the FMU.
pub fn run_guarded<F>(panic_code: i32, function: F) -> Result<(), FmuError>
where
    F: FnOnce() -> Result<(), FmuError>,
{
    match catch_unwind(AssertUnwindSafe(function)) {
        Ok(result) => result,
        Err(payload) => Err(FmuError::from_panic(panic_code, payload)),
    }
}

/// Checks that the forces, moments and input power in the result are finite
pub fn check_result(result: &SimulationResult) -> Result<(), FmuError> {
    let force = result.integrated_forces_sum();
    let moment = result.integrated_moments_sum();

    let is_finite = (0..3).all(|i| force[i].is_finite() && moment[i].is_finite()) &&
        result.input_power_sum().is_finite();

    if is_finite {
        Ok(())
    } else {
        Err(FmuError::new(
            NON_FINITE_RESULT,
            "The simulation gave forces, moments or input power that are not finite"
        ))
    }
}

impl fmt::Display for FmuError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "error code {}: {}", self.code, self.message)
    }
}
