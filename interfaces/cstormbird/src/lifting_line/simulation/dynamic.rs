// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The C functions of the lifting line simulation in the dynamic mode,
//! `LiftingLineSimulationDynamic`, for time-domain simulations, with either a quasi-steady or a
//! dynamic wake.

use std::os::raw::c_char;

use crate::error::{
    set_last_error,
    STORMBIRD_ERROR_INVALID_INPUT,
    STORMBIRD_ERROR_NULL_POINTER,
};
use crate::results::{
    SimulationResult,
    box_simulation_result,
};

use stormbird::lifting_line::wake::WakeData;

use stormath::frame::FrameVector;
use stormbird::common_utils::motion::{MotionInput, PoseInput};

use crate::ffi_utils::read_vector;

use super::LiftingLineSimulationDynamic;
use super::body_velocity_from_c;
use super::shared::{self, simulation_mut, simulation_ref};

// ------------------------------------------------------------------------------------------------
// Functions that exist for both modes
// ------------------------------------------------------------------------------------------------

/// Creates a new `LiftingLineSimulationDynamic` from a JSON setup string.
///
/// Returns NULL on error, in which case `stormbird_last_error_message` describes what went wrong.
///
/// # Safety
/// - `setup_string` must be a valid null-terminated C string
/// - The returned pointer must be freed with `lifting_line_simulation_dynamic_drop`
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_new(setup_string: *const c_char) -> *mut LiftingLineSimulationDynamic {
    shared::new("lifting_line_simulation_dynamic_new", setup_string)
}

/// Frees a simulation created with `lifting_line_simulation_dynamic_new`. A null pointer is ignored.
///
/// # Safety
/// - `simulation` must be a pointer returned by this library, and must not be used afterwards.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_drop(simulation: *mut LiftingLineSimulationDynamic) {
    shared::drop(simulation)
}

/// Query the simulation for the number of sails (wings).
///
/// This is the number of values used by the local wing angles and the internal states of the
/// section models.
///
/// Returns -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_get_number_of_sails(simulation: *mut LiftingLineSimulationDynamic) -> i32 {
    shared::get_number_of_sails("lifting_line_simulation_dynamic_get_number_of_sails", simulation)
}

/// Query the simulation for the total number of span lines (control points) in all the sails.
///
/// Returns -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_get_number_of_span_lines(simulation: *mut LiftingLineSimulationDynamic) -> i32 {
    shared::get_number_of_span_lines("lifting_line_simulation_dynamic_get_number_of_span_lines", simulation)
}

/// Query the simulation for the number of points where the freestream velocity must be specified
/// in `lifting_line_simulation_dynamic_do_step`.
///
/// This is the number of control points for a quasi-steady wake, and the control points
/// plus all the wake points for a dynamic wake. The number can change between time steps
/// while a dynamic wake is growing, so it should be queried before each `lifting_line_simulation_dynamic_do_step` call.
///
/// Returns -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_get_number_of_freestream_velocity_points(
    simulation: *mut LiftingLineSimulationDynamic
) -> i32 {
    shared::get_number_of_freestream_velocity_points(
        "lifting_line_simulation_dynamic_get_number_of_freestream_velocity_points",
        simulation
    )
}

/// The points where the freestream velocity must be specified in `lifting_line_simulation_dynamic_do_step`.
///
/// The points are written to `points_out` as 3 doubles per point. The number of points is given
/// by `lifting_line_simulation_dynamic_get_number_of_freestream_velocity_points`.
///
/// Returns the number of points written to `points_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `nr_points` is zero.
///
/// # Safety
/// - `points_out` must point to an array with room for at least `3 * nr_points` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_get_freestream_velocity_points(
    simulation: *mut LiftingLineSimulationDynamic,
    points_out: *mut f64,
    nr_points: usize,
) -> i32 {
    shared::get_freestream_velocity_points(
        "lifting_line_simulation_dynamic_get_freestream_velocity_points",
        simulation,
        points_out,
        nr_points
    )
}

/// The current rotation angle of each sail around its span axis, in radians. There is one angle
/// per sail, and the number of sails is given by `lifting_line_simulation_dynamic_get_number_of_sails`.
///
/// Returns the number of angles written to `angles_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `angles_out_length` is zero.
///
/// # Safety
/// - `angles_out` must point to an array with room for at least `angles_out_length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_local_wing_angles(
    simulation: *mut LiftingLineSimulationDynamic,
    angles_out: *mut f64,
    angles_out_length: usize,
) -> i32 {
    shared::local_wing_angles("lifting_line_simulation_dynamic_local_wing_angles", simulation, angles_out, angles_out_length)
}

/// Sets the rotation angle of each sail around its span axis, in radians. The number of values
/// must match the number of sails, given by `lifting_line_simulation_dynamic_get_number_of_sails`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if the number of
/// values does not match the number of sails.
///
/// # Safety
/// - `local_wing_angles` must point to an array with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_set_local_wing_angles(
    simulation: *mut LiftingLineSimulationDynamic,
    local_wing_angles: *const f64,
    length: usize,
) -> i32 {
    shared::set_local_wing_angles("lifting_line_simulation_dynamic_set_local_wing_angles", simulation, local_wing_angles, length)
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
pub extern "C" fn lifting_line_simulation_dynamic_internal_state(
    simulation: *mut LiftingLineSimulationDynamic,
    internal_state_out: *mut f64,
    internal_state_out_length: usize,
) -> i32 {
    shared::internal_state(
        "lifting_line_simulation_dynamic_internal_state",
        simulation,
        internal_state_out,
        internal_state_out_length
    )
}

/// Sets a constant internal state for each sail. The number of values must match the number of
/// sails, given by `lifting_line_simulation_dynamic_get_number_of_sails`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if the number of
/// values does not match the number of sails.
///
/// # Safety
/// - `internal_state` must point to an array with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_set_internal_state(
    simulation: *mut LiftingLineSimulationDynamic,
    internal_state: *const f64,
    length: usize,
) -> i32 {
    shared::set_internal_state("lifting_line_simulation_dynamic_set_internal_state", simulation, internal_state, length)
}

/// Sets an internal state on a single sail that is linearly interpolated between non-dimensional
/// span locations, from -0.5 at the start to 0.5 at the end of the sail. The locations must be
/// strictly increasing, and there must be one value for each location.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if `length` is
/// zero, -3 if the wing index is out of range or the locations are not valid.
///
/// # Safety
/// - `locations` and `values` must point to arrays with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_set_internal_state_linear(
    simulation: *mut LiftingLineSimulationDynamic,
    wing_index: usize,
    locations: *const f64,
    values: *const f64,
    length: usize,
) -> i32 {
    shared::set_internal_state_linear(
        "lifting_line_simulation_dynamic_set_internal_state_linear",
        simulation,
        wing_index,
        locations,
        values,
        length
    )
}

/// Sets an internal state on a single sail that is constant within zones along the span. The
/// zones are given by their non-dimensional boundaries, from -0.5 at the start to 0.5 at the end
/// of the sail, and there must be one more boundary than values. The boundaries must be strictly
/// increasing.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if an array has
/// zero length, -3 if the wing index is out of range or the boundaries and values are not valid.
///
/// # Safety
/// - `boundaries` must point to an array with at least `nr_boundaries` doubles, and `values` to an
///   array with at least `nr_values` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_set_internal_state_piecewise_constant(
    simulation: *mut LiftingLineSimulationDynamic,
    wing_index: usize,
    boundaries: *const f64,
    nr_boundaries: usize,
    values: *const f64,
    nr_values: usize,
) -> i32 {
    shared::set_internal_state_piecewise_constant(
        "lifting_line_simulation_dynamic_set_internal_state_piecewise_constant",
        simulation,
        wing_index,
        boundaries,
        nr_boundaries,
        values,
        nr_values
    )
}

/// The velocities induced by the wake at the given points, written as 3 doubles per point.
///
/// Available for both dynamic and quasi-steady wakes, and based on the state of the wake at the
/// last completed time step. For a quasi-steady wake, the velocities are zero before the first
/// time step.
///
/// Returns the number of points written to `velocity_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `nr_points` is zero.
///
/// # Safety
/// - `points` and `velocity_out` must both point to arrays with at least `3 * nr_points` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_induced_velocities(
    simulation: *mut LiftingLineSimulationDynamic,
    points: *const f64,
    nr_points: usize,
    velocity_out: *mut f64,
) -> i32 {
    shared::induced_velocities("lifting_line_simulation_dynamic_induced_velocities", simulation, points, nr_points, velocity_out)
}


/// Replaces the symmetry condition of the wake, from a JSON string with the same format as the
/// `symmetry_condition` in the wake settings, e.g., `"Z"`, `"NoSymmetry"` or
/// `{"Plane": {"point": {"x": 0, "y": 0, "z": 2}, "normal": {"x": 0, "y": 0, "z": 1}, "frame": "World"}}`.
/// Note that the strings of the simple variants are JSON strings, i.e., with quotes.
///
/// Can be called at any time, e.g., before each time step when the symmetry plane changes during a
/// simulation. The condition replaces the old one completely, so a plane in the world frame stops
/// a plane that followed the body. The plane is placed at the current pose, and is used from the
/// next solution.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -2 if the string is
/// not a valid symmetry condition, -3 if the plane is not valid (e.g., a zero normal). The old
/// condition is kept on error.
///
/// # Safety
/// - `condition_string` must be a valid null-terminated C string
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_set_symmetry_condition(
    simulation: *mut LiftingLineSimulationDynamic,
    condition_string: *const c_char,
) -> i32 {
    shared::set_symmetry_condition("lifting_line_simulation_dynamic_set_symmetry_condition", simulation, condition_string)
}

/// The current symmetry plane in the world frame (relative to the reference frame), as a point on
/// the plane and the unit normal, written as 3 doubles each.
///
/// Returns 1 if there is a symmetry plane, 0 if there is no symmetry (nothing is written), or -20
/// if a pointer is null.
///
/// # Safety
/// - `point_out` and `normal_out` must both point to arrays with at least 3 doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_symmetry_plane(
    simulation: *mut LiftingLineSimulationDynamic,
    point_out: *mut f64,
    normal_out: *mut f64,
) -> i32 {
    shared::symmetry_plane("lifting_line_simulation_dynamic_symmetry_plane", simulation, point_out, normal_out)
}

// ------------------------------------------------------------------------------------------------
// Functions that only exist in the dynamic mode
// ------------------------------------------------------------------------------------------------

/// Whether the simulation uses a dynamic wake. Returns 1 for a dynamic wake, 0 for a quasi-steady
/// wake, and -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_has_dynamic_wake(
    simulation: *mut LiftingLineSimulationDynamic
) -> i32 {
    if simulation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "lifting_line_simulation_dynamic_has_dynamic_wake: the simulation pointer is null");

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    match unsafe { simulation_ref(simulation) }.wake_data {
        WakeData::Dynamic(_) => 1,
        WakeData::QuasiSteady(_) => 0
    }
}

/// Sets the motion of the sails for the next time step.
///
/// The pose is set immediately, so that
/// `lifting_line_simulation_dynamic_get_freestream_velocity_points` returns the points at the new
/// position. The velocities are applied in the next call to `lifting_line_simulation_dynamic_do_step`,
/// which also gives the time step for finite differences. A time step without a call to this
/// function keeps the previous pose, with no velocity relative to the reference frame. Calling the
/// function more than once before a time step replaces the earlier values.
///
/// Arguments:
/// - `translation`: the position of the sails, as 3 doubles in the global coordinate system.
/// - `rotation`: the rotation angles of the sails, in radians, as 3 doubles. The order of the
///   rotations is given by the rotation type of the line force model.
/// - `body_velocity_type`: how the velocity of the sails is found, one of
///   `STORMBIRD_BODY_VELOCITY_STATIC`, `STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE` and
///   `STORMBIRD_BODY_VELOCITY_GIVEN`.
/// - `velocity_linear` and `velocity_angular`: the linear velocity and the angular velocity vector
///   of the sails, as 3 doubles each. Only used, and must only be non-null, with
///   `STORMBIRD_BODY_VELOCITY_GIVEN`. The linear velocity is the total velocity of the sails, also
///   including the velocity of the reference frame.
/// - `velocity_in_body_frame`: whether the given velocities are in the body fixed coordinate
///   system, e.g., (u, v, w) and (p, q, r) from a ship simulator, or in the global coordinate
///   system. Body fixed velocities are converted with the rotation given in the same call.
/// - `set_reference_frame_velocity` and `reference_frame_velocity`: if the flag is true, the
///   velocity of the reference frame is set to the 3 doubles in `reference_frame_velocity`. If it
///   is false, the current value is kept, and `reference_frame_velocity` must be null. The value
///   persists until it is changed.
///
/// Returns 0 on success, or a negative error code: -20 if a required pointer is null, -3 if the
/// velocity type is unknown, or if a velocity pointer is given when it is not used.
///
/// # Safety
/// - `translation` and `rotation` must point to arrays with at least 3 doubles.
/// - `velocity_linear` and `velocity_angular` must be null or point to arrays with at least 3
///   doubles.
/// - `reference_frame_velocity` must be null or point to an array with at least 3 doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_set_motion(
    simulation: *mut LiftingLineSimulationDynamic,
    translation: *const f64,
    rotation: *const f64,
    body_velocity_type: i32,
    velocity_linear: *const f64,
    velocity_angular: *const f64,
    velocity_in_body_frame: bool,
    set_reference_frame_velocity: bool,
    reference_frame_velocity: *const f64,
) -> i32 {
    let function_name = "lifting_line_simulation_dynamic_set_motion";

    if simulation.is_null() || translation.is_null() || rotation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let body_velocity = match body_velocity_from_c(
        function_name,
        body_velocity_type,
        velocity_linear,
        velocity_angular,
        velocity_in_body_frame,
    ) {
        Ok(body_velocity) => body_velocity,
        Err(code) => return code,
    };

    let reference_frame_velocity = if set_reference_frame_velocity {
        if reference_frame_velocity.is_null() {
            set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!(
                "{}: the reference frame velocity pointer is null", function_name
            ));

            return -STORMBIRD_ERROR_NULL_POINTER;
        }

        Some(FrameVector::from_raw(read_vector(reference_frame_velocity)))
    } else {
        if !reference_frame_velocity.is_null() {
            set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                "{}: the reference frame velocity must be null when it is not set", function_name
            ));

            return -STORMBIRD_ERROR_INVALID_INPUT;
        }

        None
    };

    let rust_simulation = unsafe { simulation_mut(simulation) };

    let pose = PoseInput::from_euler_angles(
        read_vector(translation),
        read_vector(rotation),
        rust_simulation.line_force_model.rotation_type,
    );

    let motion = MotionInput {
        pose,
        body_velocity,
        reference_frame_velocity,
    };

    match rust_simulation.set_motion(motion) {
        Ok(()) => 0,
        Err(error) => {
            set_last_error(error.code(), format!("{}: {}", function_name, error));

            -error.code()
        }
    }
}

/// Restarts the simulation at the next time step: the wake is built again from the inflow of that
/// step, the dynamic stall models and the previous circulation strength are reset, and the history
/// of the flow velocity starts again. The motion history is kept, so that the finite differences
/// stay continuous.
///
/// Returns 0 on success, or -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_restart(
    simulation: *mut LiftingLineSimulationDynamic
) -> i32 {
    if simulation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "lifting_line_simulation_dynamic_restart: the simulation pointer is null");

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    unsafe { simulation_mut(simulation) }.restart();

    0
}

/// Steps the simulation forward in time by one time step, and returns the forces on the sails.
///
/// `freestream_velocity` holds 3 doubles per point, for the points returned by
/// `lifting_line_simulation_dynamic_get_freestream_velocity_points`, and `nr_points` must match
/// that number exactly.
///
/// Returns NULL on error, in which case `stormbird_last_error_message` describes what went wrong.
///
/// # Safety
/// - `freestream_velocity` must point to an array with at least `3 * nr_points` doubles.
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_dynamic_do_step(
    simulation: *mut LiftingLineSimulationDynamic,
    time: f64,
    time_step: f64,
    freestream_velocity: *const f64,
    nr_points: usize,
) -> *mut SimulationResult {
    let freestream_velocity_rust = match shared::freestream_velocity_from_c(
        "lifting_line_simulation_dynamic_do_step", simulation, freestream_velocity, nr_points
    ) {
        Ok(velocity) => velocity,
        Err(_) => return std::ptr::null_mut(),
    };

    let result = unsafe { simulation_mut(simulation) }.do_step(time, time_step, &freestream_velocity_rust);

    box_simulation_result(result)
}
