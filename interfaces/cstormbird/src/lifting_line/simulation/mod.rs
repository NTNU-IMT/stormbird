// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! C interface to a simulation using a lifting line model, without the additional functionality
//! of the complete sail model. There is one opaque type per simulation mode:
//!
//! - `LiftingLineSimulationSteady`, with the `lifting_line_simulation_steady_*` functions, for
//!   steady-state conditions (see [`steady`]).
//! - `LiftingLineSimulationDynamic`, with the `lifting_line_simulation_dynamic_*` functions, for
//!   time-domain simulations (see [`dynamic`]).
//!
//! The functions that are the same in both modes exist for both types, as thin wrappers around a
//! generic implementation in `shared`. Each function is written out explicitly, so that cbindgen
//! includes it, with its documentation, in the header.

pub(crate) mod shared;
pub mod steady;
pub mod dynamic;

use stormbird::common_utils::simulation_mode::{SimulationMode, Steady, Dynamic};
use stormbird::common_utils::motion::{BodyVelocityInput, VelocityInput};

use stormath::spatial_vector::SpatialVector;
use stormath::frame::{FrameVector, RigidBodyVelocity};

use crate::error::{
    set_last_error,
    STORMBIRD_ERROR_INVALID_INPUT,
    STORMBIRD_ERROR_NULL_POINTER,
};
use crate::ffi_utils::read_vector;

pub use steady::*;
pub use dynamic::*;

/// Opaque pointer structure to a lifting line simulation in the steady mode
#[repr(C)]
pub struct LiftingLineSimulationSteady {
    _private: [u8; 0],
}

/// Opaque pointer structure to a lifting line simulation in the dynamic mode
#[repr(C)]
pub struct LiftingLineSimulationDynamic {
    _private: [u8; 0],
}

/// Connects an opaque simulation type to the simulation mode of the Rust simulation that it
/// points to
pub(crate) trait OpaqueSimulation {
    type Mode: SimulationMode;
}

impl OpaqueSimulation for LiftingLineSimulationSteady {
    type Mode = Steady;
}

impl OpaqueSimulation for LiftingLineSimulationDynamic {
    type Mode = Dynamic;
}

/// The motion of the sails is fixed at the given pose, with no velocity relative to the reference
/// frame. Value for the `body_velocity_type` argument of the `set_motion` functions in the dynamic
/// mode.
pub const STORMBIRD_BODY_VELOCITY_STATIC: i32 = 0;
/// The velocity of the sails is computed with finite differences from the pose of the previous time
/// step. Value for the `body_velocity_type` argument of the `set_motion` functions in the dynamic
/// mode.
pub const STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE: i32 = 1;
/// The velocity of the sails is given by the `velocity_linear` and `velocity_angular` arguments.
/// Value for the `body_velocity_type` argument of the `set_motion` functions in the dynamic mode.
pub const STORMBIRD_BODY_VELOCITY_GIVEN: i32 = 2;

/// Helper that reads a list of vectors from a caller owned array with 3 doubles per vector.
///
/// # Safety
/// - `vectors` must be a non-null pointer to an array with at least `3 * nr_vectors` doubles.
pub(crate) unsafe fn vectors_from_c(vectors: *const f64, nr_vectors: usize) -> Vec<SpatialVector> {
    let values = unsafe { std::slice::from_raw_parts(vectors, 3 * nr_vectors) };

    values.chunks_exact(3).map(
        |v| SpatialVector::from([v[0], v[1], v[2]])
    ).collect()
}

/// The body velocity input from the arguments of the C functions that set the motion, see
/// `lifting_line_simulation_dynamic_set_motion`. Returns the negative error code on error, with the
/// last error set.
pub(crate) fn body_velocity_from_c(
    function_name: &str,
    body_velocity_type: i32,
    velocity_linear: *const f64,
    velocity_angular: *const f64,
    velocity_in_body_frame: bool,
) -> Result<BodyVelocityInput, i32> {
    let invalid_input = |message: String| {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: {}", function_name, message));

        -STORMBIRD_ERROR_INVALID_INPUT
    };

    let velocities_given = !velocity_linear.is_null() || !velocity_angular.is_null();

    let body_velocity = match body_velocity_type {
        STORMBIRD_BODY_VELOCITY_STATIC | STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE => {
            if velocities_given {
                return Err(invalid_input(
                    "the velocities are only used with STORMBIRD_BODY_VELOCITY_GIVEN, and must \
                    be null otherwise".to_string()
                ));
            }

            if body_velocity_type == STORMBIRD_BODY_VELOCITY_STATIC {
                BodyVelocityInput::Static
            } else {
                BodyVelocityInput::FiniteDifference
            }
        },
        STORMBIRD_BODY_VELOCITY_GIVEN => {
            if velocity_linear.is_null() || velocity_angular.is_null() {
                set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!(
                    "{}: both velocities must be given with STORMBIRD_BODY_VELOCITY_GIVEN",
                    function_name
                ));

                return Err(-STORMBIRD_ERROR_NULL_POINTER);
            }

            let linear = read_vector(velocity_linear);
            let angular = read_vector(velocity_angular);

            let velocity = if velocity_in_body_frame {
                VelocityInput::Body(RigidBodyVelocity {
                    linear: FrameVector::from_raw(linear),
                    angular: FrameVector::from_raw(angular),
                })
            } else {
                VelocityInput::World(RigidBodyVelocity {
                    linear: FrameVector::from_raw(linear),
                    angular: FrameVector::from_raw(angular),
                })
            };

            BodyVelocityInput::Given(velocity)
        },
        _ => return Err(invalid_input(format!("unknown body velocity type: {}", body_velocity_type)))
    };

    Ok(body_velocity)
}
