// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The C functions of the complete sail model in the steady mode, `CompleteSailModelSteady`, for
//! steady-state conditions: the ship is at a fixed pose, and moves with a constant speed, without
//! any time history.

use std::os::raw::c_char;

use crate::error::{
    set_last_error,
    STORMBIRD_ERROR_INVALID_INPUT,
    STORMBIRD_ERROR_NULL_POINTER,
};
use crate::wind::{
    WindCondition,
    wind_condition_ref,
};
use crate::results::{
    SimulationResult,
    SingleSailResult,
    box_simulation_result,
};

use stormath::frame::FrameVector;
use stormbird::common_utils::motion::PoseInput;

use crate::ffi_utils::read_vector;

use super::CompleteSailModelSteady;
use super::shared::{self, model_mut};

// ------------------------------------------------------------------------------------------------
// Functions that exist for both modes
// ------------------------------------------------------------------------------------------------

/// Creates a new `CompleteSailModelSteady` from a JSON setup string.
///
/// Returns NULL on error, in which case `stormbird_last_error_message` describes what went wrong.
///
/// # Safety
/// - `setup_string` must be a valid null-terminated C string
/// - The returned pointer must be freed with `complete_sail_model_steady_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_new(setup_string: *const c_char) -> *mut CompleteSailModelSteady {
    shared::new("complete_sail_model_steady_new", setup_string)
}

/// Frees a model created with `complete_sail_model_steady_new`. A null pointer is ignored.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_drop(sail_model: *mut CompleteSailModelSteady) {
    shared::drop(sail_model)
}

/// Query the model for the number of sails
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_get_number_of_sails(sail_model: *mut CompleteSailModelSteady) -> i32 {
    shared::get_number_of_sails("complete_sail_model_steady_get_number_of_sails", sail_model)
}

/// Query the model for the total number of span lines (control points) in all the sails.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_get_number_of_span_lines(sail_model: *mut CompleteSailModelSteady) -> i32 {
    shared::get_number_of_span_lines("complete_sail_model_steady_get_number_of_span_lines", sail_model)
}

/// Query the model for the number of points where the freestream velocity is needed.
///
/// This is the number of points returned by `complete_sail_model_steady_freestream_velocity`.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_get_number_of_freestream_velocity_points(
    sail_model: *mut CompleteSailModelSteady
) -> i32 {
    shared::get_number_of_freestream_velocity_points(
        "complete_sail_model_steady_get_number_of_freestream_velocity_points", sail_model
    )
}

/// The freestream velocity of a steady simulation at all the points where it is needed by the
/// simulation, in world axes: the steady part of the true wind (the air velocity relative to the
/// ground, without gusts), with the inflow corrections, if any, applied for the ship at rest
/// relative to the reference frame, with the reference frame velocity from `ship_speed`. This is
/// the freestream that `complete_sail_model_steady_simulate` uses with the same ship speed. The
/// ship velocity is applied inside the simulation.
///
/// The velocities are written to `velocity_out` as 3 doubles per point. The number of points is
/// given by `complete_sail_model_steady_get_number_of_freestream_velocity_points`.
///
/// Returns the number of points written to `velocity_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `nr_points` is zero.
///
/// # Safety
/// - `velocity_out` must point to an array with room for at least `3 * nr_points` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_freestream_velocity(
    sail_model: *mut CompleteSailModelSteady,
    wind_condition: *const WindCondition,
    ship_speed: f64,
    velocity_out: *mut f64,
    nr_points: usize,
) -> i32 {
    shared::freestream_velocity(
        "complete_sail_model_steady_freestream_velocity", sail_model, wind_condition, velocity_out, nr_points,
        |model, wind_condition| model.freestream_velocity(wind_condition, ship_speed)
    )
}

/// The current rotation angle of each sail around its span axis, in radians. There is one angle
/// per sail, and the number of sails is given by `complete_sail_model_steady_get_number_of_sails`.
///
/// Returns the number of angles written to `angles_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `angles_out_length` is zero.
///
/// # Safety
/// - `angles_out` must point to an array with room for at least `angles_out_length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_local_wing_angles(
    sail_model: *mut CompleteSailModelSteady,
    angles_out: *mut f64,
    angles_out_length: usize,
) -> i32 {
    shared::local_wing_angles("complete_sail_model_steady_local_wing_angles", sail_model, angles_out, angles_out_length)
}

/// Sets the rotation angle of each sail around its span axis, in radians. The number of values
/// must match the number of sails, given by `complete_sail_model_steady_get_number_of_sails`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if the number of
/// values does not match the number of sails.
///
/// # Safety
/// - `local_wing_angles` must point to an array with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_set_local_wing_angles(
    sail_model: *mut CompleteSailModelSteady,
    local_wing_angles: *const f64,
    length: usize,
) -> i32 {
    shared::set_local_wing_angles("complete_sail_model_steady_set_local_wing_angles", sail_model, local_wing_angles, length)
}

/// The internal state of each sail. The meaning depends on the section model that is used, and is
/// for instance the revolutions per second for a rotating cylinder. There is one value per sail.
/// For a sail with an internal state that varies along the span, the value is the mean over the
/// span.
///
/// Returns the number of values written to `internal_state_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `internal_state_out_length` is zero.
///
/// # Safety
/// - `internal_state_out` must point to an array with room for at least
///   `internal_state_out_length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_internal_state(
    sail_model: *mut CompleteSailModelSteady,
    internal_state_out: *mut f64,
    internal_state_out_length: usize,
) -> i32 {
    shared::internal_state(
        "complete_sail_model_steady_internal_state", sail_model, internal_state_out, internal_state_out_length
    )
}

/// Sets a constant internal state for each sail. The number of values must match the
/// number of sails, given by `complete_sail_model_steady_get_number_of_sails`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if the number of
/// values does not match the number of sails.
///
/// # Safety
/// - `internal_state` must point to an array with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_set_internal_state(
    sail_model: *mut CompleteSailModelSteady,
    internal_state: *const f64,
    length: usize,
) -> i32 {
    shared::set_internal_state("complete_sail_model_steady_set_internal_state", sail_model, internal_state, length)
}

/// Sets an internal state on a single sail that is linearly interpolated between non-dimensional
/// span locations, from -0.5 at the start to 0.5 at the end of the sail. The locations must be
/// strictly increasing, and there must be one value for each location.
///
/// **Note**: if the model has a controller, it sets a constant internal state for all sails when it
/// updates, which overwrites the internal state set here.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if `length` is
/// zero, -3 if the wing index is out of range or the locations are not valid.
///
/// # Safety
/// - `locations` and `values` must point to arrays with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_set_internal_state_linear(
    sail_model: *mut CompleteSailModelSteady,
    wing_index: usize,
    locations: *const f64,
    values: *const f64,
    length: usize,
) -> i32 {
    shared::set_internal_state_linear(
        "complete_sail_model_steady_set_internal_state_linear", sail_model, wing_index, locations, values, length
    )
}

/// Sets an internal state on a single sail that is constant within zones along the span. The
/// zones are given by their non-dimensional boundaries, from -0.5 at the start to 0.5 at the end
/// of the sail, and there must be one more boundary than values. The boundaries must be strictly
/// increasing.
///
/// **Note**: if the model has a controller, it sets a constant internal state for all sails when it
/// updates, which overwrites the internal state set here.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if an array has
/// zero length, -3 if the wing index is out of range or the boundaries and values are not valid.
///
/// # Safety
/// - `boundaries` must point to an array with at least `nr_boundaries` doubles, and `values` to an
///   array with at least `nr_values` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_set_internal_state_piecewise_constant(
    sail_model: *mut CompleteSailModelSteady,
    wing_index: usize,
    boundaries: *const f64,
    nr_boundaries: usize,
    values: *const f64,
    nr_values: usize,
) -> i32 {
    shared::set_internal_state_piecewise_constant(
        "complete_sail_model_steady_set_internal_state_piecewise_constant",
        sail_model,
        wing_index,
        boundaries,
        nr_boundaries,
        values,
        nr_values
    )
}

/// Returns 1 if the model has a controller, 0 if it does not, or -20 if the pointer is null.
///
/// Without a controller, the sails are operated with the local wing angles and internal states
/// that are set directly on the model.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_has_controller(sail_model: *const CompleteSailModelSteady) -> i32 {
    shared::has_controller("complete_sail_model_steady_has_controller", sail_model)
}

/// The velocity of the reference frame, in world axes, for the given ship speed, written as 3
/// doubles to `vector_out`. The ship moves along the thrust direction in the settings (body
/// axes), rotated with the current pose and projected onto the horizontal plane of the wind
/// environment, so that it follows the heading, but not the roll and the pitch.
///
/// Returns 0 on success, -20 if a pointer is null, or -99 if the thrust direction is vertical in
/// the current pose.
///
/// # Safety
/// - `vector_out` must point to an array with room for at least 3 doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_reference_frame_velocity_from_ship_speed(
    sail_model: *const CompleteSailModelSteady,
    ship_speed: f64,
    vector_out: *mut f64,
) -> i32 {
    shared::reference_frame_velocity_from_ship_speed(
        "complete_sail_model_steady_reference_frame_velocity_from_ship_speed", sail_model, ship_speed, vector_out
    )
}

// ------------------------------------------------------------------------------------------------
// Functions that only exist in the steady mode
// ------------------------------------------------------------------------------------------------

/// Sets the pose of the ship, e.g., the heading and the heel, which is used by the following
/// simulations. The pose is given by the translation and the rotation as Euler angles (3 doubles
/// each), with the rotation type of the model, and is relative to a reference frame that moves
/// with the ship speed of each simulation.
///
/// Returns 0 on success, or -20 if a pointer is null.
///
/// # Safety
/// - `translation` and `rotation` must point to arrays with at least 3 doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_set_pose(
    sail_model: *mut CompleteSailModelSteady,
    translation: *const f64,
    rotation: *const f64,
) -> i32 {
    if sail_model.is_null() || translation.is_null() || rotation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_steady_set_pose: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_mut(sail_model) };

    let pose = PoseInput::from_euler_angles(
        read_vector(translation),
        read_vector(rotation),
        rust_model.lifting_line_simulation.line_force_model.rotation_type,
    );

    rust_model.set_pose(pose);

    0
}

/// Applies the controller and simulates a single steady state condition.
///
/// `controller_loading` defines how close to the max angle of attack/max spin ratio/max flap
/// angle/max suction rate the sails should be operated at. 1.0 means max values, while 0.0 means
/// sails in neutral position.
///
/// Returns NULL if a pointer is null.
///
/// # Safety
/// - `wind_condition` must be a pointer returned by one of the `wind_condition_new_*` functions
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_simulate(
    sail_model: *mut CompleteSailModelSteady,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    controller_loading: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_steady_simulate: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe { model_mut(sail_model) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.simulate(
        wind_condition_rust,
        ship_velocity,
        controller_loading
    );

    box_simulation_result(result)
}

/// Runs multiple steady state simulations with different controller loadings, and returns the
/// result with the highest effective power. That is, the power delivered by the thrust, minus the
/// power that is used by the sails. The number of loadings that are tested is defined by the
/// model settings.
///
/// Returns NULL if a pointer is null.
///
/// # Safety
/// - `wind_condition` must be a pointer returned by one of the `wind_condition_new_*` functions
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_simulate_optimal(
    sail_model: *mut CompleteSailModelSteady,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    max_loading: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_steady_simulate_optimal: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe { model_mut(sail_model) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.simulate_optimal(
        wind_condition_rust,
        ship_velocity,
        max_loading
    );

    box_simulation_result(result)
}

/// Same as `complete_sail_model_steady_simulate`, but the result is simplified to the total force
/// and moment and the input power for each sail.
///
/// Returns the number of sails written to `results_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `results_out_length` is zero.
///
/// # Safety
/// - `results_out` must point to an array with room for at least `results_out_length` elements.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_simulate_simple_output(
    sail_model: *mut CompleteSailModelSteady,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    controller_loading: f64,
    results_out: *mut SingleSailResult,
    results_out_length: usize,
) -> i32 {
    if sail_model.is_null() || wind_condition.is_null() || results_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_steady_simulate_simple_output: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if results_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_steady_simulate_simple_output: \
             the output array has zero length"
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe { model_mut(sail_model) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let rust_results = rust_model.simulate_simple_output(
        wind_condition_rust,
        ship_velocity,
        controller_loading
    );

    shared::write_single_sail_results(&rust_results, results_out, results_out_length)
}

/// Same as `complete_sail_model_steady_simulate_optimal`, but the result is simplified to the total
/// force and moment and the input power for each sail.
///
/// Returns the number of sails written to `results_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `results_out_length` is zero.
///
/// # Safety
/// - `results_out` must point to an array with room for at least `results_out_length` elements.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_simulate_optimal_simple_output(
    sail_model: *mut CompleteSailModelSteady,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    max_loading: f64,
    results_out: *mut SingleSailResult,
    results_out_length: usize,
) -> i32 {
    if sail_model.is_null() || wind_condition.is_null() || results_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_steady_simulate_optimal_simple_output: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if results_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_steady_simulate_optimal_simple_output: \
             the output array has zero length"
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe { model_mut(sail_model) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let rust_results = rust_model.simulate_optimal_simple_output(
        wind_condition_rust,
        ship_velocity,
        max_loading
    );

    shared::write_single_sail_results(&rust_results, results_out, results_out_length)
}

/// Same as `complete_sail_model_steady_simulate`, but with a general velocity of the ship, given
/// as the reference frame velocity in world axes, as 3 doubles.
///
/// Returns NULL if a pointer is null.
///
/// # Safety
/// - `reference_frame_velocity` must point to an array with at least 3 doubles.
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_simulate_with_reference_frame_velocity(
    sail_model: *mut CompleteSailModelSteady,
    wind_condition: *const WindCondition,
    reference_frame_velocity: *const f64,
    controller_loading: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() || reference_frame_velocity.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_steady_simulate_with_reference_frame_velocity: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe { model_mut(sail_model) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.simulate_with_reference_frame_velocity(
        wind_condition_rust,
        FrameVector::from_raw(read_vector(reference_frame_velocity)),
        controller_loading
    );

    box_simulation_result(result)
}

/// Same as `complete_sail_model_steady_simulate_optimal`, but with a general velocity of the ship,
/// given as the reference frame velocity in world axes, as 3 doubles. The delivered power is the
/// thrust times the component of the ship velocity along the thrust direction in the settings, in
/// body axes.
///
/// Returns NULL if a pointer is null.
///
/// # Safety
/// - `reference_frame_velocity` must point to an array with at least 3 doubles.
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_steady_simulate_optimal_with_reference_frame_velocity(
    sail_model: *mut CompleteSailModelSteady,
    wind_condition: *const WindCondition,
    reference_frame_velocity: *const f64,
    max_loading: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() || reference_frame_velocity.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_steady_simulate_optimal_with_reference_frame_velocity: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe { model_mut(sail_model) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.simulate_optimal_with_reference_frame_velocity(
        wind_condition_rust,
        FrameVector::from_raw(read_vector(reference_frame_velocity)),
        max_loading
    );

    box_simulation_result(result)
}
