// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Interface to a dynamic simulation using a lifting line model, without the additional
//! functionality of the complete sail model.

use std::ffi::CStr;
use std::os::raw::c_char;

use crate::error::{
    catch_panic,
    set_last_error,
    STORMBIRD_ERROR_INVALID_INPUT,
    STORMBIRD_ERROR_NULL_POINTER,
};
use crate::results::{
    SimulationResult,
    box_simulation_result,
};

use stormbird::lifting_line::simulation::Simulation as SimulationImpl;
use stormbird::lifting_line::wake::WakeData;

use stormath::spatial_vector::SpatialVector;
use stormath::frame::{FrameVector, RigidBodyVelocity};

use stormbird::common_utils::motion::{BodyVelocityInput, MotionInput, PoseInput, VelocityInput};

use crate::ffi_utils::write_floats;
use crate::span_varying_internal_state;

/// Opaque pointer structure to a lifting line Simulation
#[repr(C)]
pub struct LiftingLineSimulation {
    _private: [u8; 0],
}

/// Creates a new lifting line simulation from a JSON setup string.
///
/// Returns NULL on error, in which case `stormbird_last_error_message` describes what went wrong.
///
/// # Safety
/// - `setup_string` must be a valid null-terminated C string
/// - The returned pointer must be freed with `lifting_line_simulation_drop`
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_new(
    setup_string: *const c_char
) -> *mut LiftingLineSimulation {
    if setup_string.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "lifting_line_simulation_new: the setup string pointer is null");

        return std::ptr::null_mut();
    }

    let setup_str = match unsafe { CStr::from_ptr(setup_string) }.to_str() {
        Ok(s) => s.to_string(),
        Err(error) => {
            set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                    "lifting_line_simulation_new: the setup string is not valid UTF-8: {}",
                    error
                )
            );

            return std::ptr::null_mut();
        }
    };

    // Building a simulation from a valid setup string can still panic on inconsistent input, and
    // a panic that unwinds out of this function would abort the process.
    let build_result = catch_panic(|| SimulationImpl::new_from_string(&setup_str));

    match build_result {
        Some(Ok(simulation)) => {
            Box::into_raw(Box::new(simulation)) as *mut LiftingLineSimulation
        },
        Some(Err(error)) => {
            set_last_error(error.code(), format!("lifting_line_simulation_new: {}", error));

            std::ptr::null_mut()
        },
        // The panic message is already stored as the last error
        None => std::ptr::null_mut()
    }
}

/// Frees a simulation returned by `lifting_line_simulation_new`.
///
/// # Safety
/// - `simulation` must be a pointer returned by this library, and must not be used afterwards.
/// - Calling this function with a null pointer is allowed, and does nothing.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_drop(simulation: *mut LiftingLineSimulation) {
    if !simulation.is_null() {
        unsafe {
            let _ = Box::from_raw(simulation as *mut SimulationImpl);
        }
    }
}

/// Query the simulation for the number of sails (wings).
///
/// This is the number of values used by the local wing angles and the internal states of the
/// section models.
///
/// Returns -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_get_number_of_sails(
    simulation: *mut LiftingLineSimulation
) -> i32 {
    match simulation_ref(simulation, "lifting_line_simulation_get_number_of_sails") {
        Some(rust_simulation) => rust_simulation.line_force_model.nr_wings() as i32,
        None => -STORMBIRD_ERROR_NULL_POINTER
    }
}

/// Query the simulation for the total number of span lines (control points) in all the sails.
///
/// Returns -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_get_number_of_span_lines(
    simulation: *mut LiftingLineSimulation
) -> i32 {
    match simulation_ref(simulation, "lifting_line_simulation_get_number_of_span_lines") {
        Some(rust_simulation) => rust_simulation.line_force_model.nr_span_lines() as i32,
        None => -STORMBIRD_ERROR_NULL_POINTER
    }
}

/// Query the simulation for the number of points where the freestream velocity must be specified
/// in order to run a time step.
///
/// This is the number of control points for a quasi-steady simulation, and the control points
/// plus all the wake points for a dynamic simulation. The number can change between time steps
/// while a dynamic wake is growing, so it should be queried before each `do_step` call.
///
/// Returns -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_get_number_of_freestream_velocity_points(
    simulation: *mut LiftingLineSimulation
) -> i32 {
    let function_name = "lifting_line_simulation_get_number_of_freestream_velocity_points";

    match simulation_ref(simulation, function_name) {
        Some(rust_simulation) => rust_simulation.get_freestream_velocity_points().len() as i32,
        None => -STORMBIRD_ERROR_NULL_POINTER
    }
}

/// Whether the simulation uses a dynamic wake. Returns 1 for a dynamic wake, 0 for a quasi-steady
/// wake, and -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_has_dynamic_wake(
    simulation: *mut LiftingLineSimulation
) -> i32 {
    match simulation_ref(simulation, "lifting_line_simulation_has_dynamic_wake") {
        Some(rust_simulation) => {
            match rust_simulation.wake_data {
                WakeData::Dynamic(_) => 1,
                WakeData::QuasiSteady(_) => 0
            }
        },
        None => -STORMBIRD_ERROR_NULL_POINTER
    }
}

/// The points where the freestream velocity must be specified in order to run a time step.
///
/// The points are written to `points_out` as 3 doubles per point. The number of points is given
/// by `lifting_line_simulation_get_number_of_freestream_velocity_points`.
///
/// Returns the number of points written to `points_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `nr_points` is zero.
///
/// # Safety
/// - `points_out` must point to an array with room for at least `3 * nr_points` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_get_freestream_velocity_points(
    simulation: *mut LiftingLineSimulation,
    points_out: *mut f64,
    nr_points: usize,
) -> i32 {
    let function_name = "lifting_line_simulation_get_freestream_velocity_points";

    if simulation.is_null() || points_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if nr_points == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_simulation = unsafe { &*(simulation as *const SimulationImpl) };

    let points = rust_simulation.get_freestream_velocity_points();

    write_vectors(&points, points_out, nr_points)
}

/// The motion of the sails is fixed at the given pose, with no velocity relative to the reference
/// frame. Value for the `body_velocity_type` argument of `lifting_line_simulation_set_motion`.
pub const STORMBIRD_BODY_VELOCITY_STATIC: i32 = 0;
/// The velocity of the sails is computed with finite differences from the pose of the previous time
/// step. Value for the `body_velocity_type` argument of `lifting_line_simulation_set_motion`.
pub const STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE: i32 = 1;
/// The velocity of the sails is given by the `velocity_linear` and `velocity_angular` arguments.
/// Value for the `body_velocity_type` argument of `lifting_line_simulation_set_motion`.
pub const STORMBIRD_BODY_VELOCITY_GIVEN: i32 = 2;

/// Sets the motion of the sails for the next time step.
///
/// The pose is set immediately, so that `lifting_line_simulation_get_freestream_velocity_points`
/// returns the points at the new position. The velocities are applied in the next call to
/// `lifting_line_simulation_do_step`, which also gives the time step for finite differences. A time
/// step without a call to this function keeps the previous pose, with no velocity relative to the
/// reference frame. Calling the function more than once before a time step replaces the earlier
/// values.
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
/// velocity type is unknown, if a velocity pointer is given when it is not used, or if the
/// reference frame velocity has a component normal to a symmetry plane.
///
/// # Safety
/// - `translation` and `rotation` must point to arrays with at least 3 doubles.
/// - `velocity_linear` and `velocity_angular` must be null or point to arrays with at least 3
///   doubles.
/// - `reference_frame_velocity` must be null or point to an array with at least 3 doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_set_motion(
    simulation: *mut LiftingLineSimulation,
    translation: *const f64,
    rotation: *const f64,
    body_velocity_type: i32,
    velocity_linear: *const f64,
    velocity_angular: *const f64,
    velocity_in_body_frame: bool,
    set_reference_frame_velocity: bool,
    reference_frame_velocity: *const f64,
) -> i32 {
    let function_name = "lifting_line_simulation_set_motion";

    if simulation.is_null() || translation.is_null() || rotation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let invalid_input = |message: String| {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: {}", function_name, message));

        -STORMBIRD_ERROR_INVALID_INPUT
    };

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

        Some(FrameVector::from_raw(unsafe { vector_from_c(reference_frame_velocity) }))
    } else {
        if !reference_frame_velocity.is_null() {
            return invalid_input(
                "the reference frame velocity must be null when it is not set".to_string()
            );
        }

        None
    };

    let rust_simulation = unsafe { &mut *(simulation as *mut SimulationImpl) };

    let pose = PoseInput::from_euler_angles(
        unsafe { vector_from_c(translation) },
        unsafe { vector_from_c(rotation) },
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

/// The current rotation angle of each sail around its span axis, in radians. There is one angle
/// per sail, and the number of sails is given by `lifting_line_simulation_get_number_of_sails`.
///
/// Returns the number of angles written to `angles_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `angles_out_length` is zero.
///
/// # Safety
/// - `angles_out` must point to an array with room for at least `angles_out_length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_local_wing_angles(
    simulation: *mut LiftingLineSimulation,
    angles_out: *mut f64,
    angles_out_length: usize,
) -> i32 {
    let function_name = "lifting_line_simulation_local_wing_angles";

    if simulation.is_null() || angles_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if angles_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_simulation = unsafe { &*(simulation as *const SimulationImpl) };

    write_floats(
        &rust_simulation.line_force_model.local_wing_angles,
        angles_out,
        angles_out_length
    )
}

/// Sets the rotation angle of each sail around its span axis, in radians. The number of values
/// must match the number of sails, given by `lifting_line_simulation_get_number_of_sails`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if the number of
/// values does not match the number of sails.
///
/// # Safety
/// - `local_wing_angles` must point to an array with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_set_local_wing_angles(
    simulation: *mut LiftingLineSimulation,
    local_wing_angles: *const f64,
    length: usize,
) -> i32 {
    let function_name = "lifting_line_simulation_set_local_wing_angles";

    let input_slice = match input_values_for_each_sail(
        simulation,
        local_wing_angles,
        length,
        "angles",
        function_name
    ) {
        Ok(slice) => slice,
        Err(code) => return code
    };

    let rust_simulation = unsafe { &mut *(simulation as *mut SimulationImpl) };

    rust_simulation.line_force_model.set_local_wing_angles(input_slice);

    0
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
pub extern "C" fn lifting_line_simulation_internal_state(
    simulation: *mut LiftingLineSimulation,
    internal_state_out: *mut f64,
    internal_state_out_length: usize,
) -> i32 {
    let function_name = "lifting_line_simulation_internal_state";

    if simulation.is_null() || internal_state_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if internal_state_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_simulation = unsafe { &*(simulation as *const SimulationImpl) };

    let internal_state = rust_simulation.line_force_model.internal_state_representative_values();

    write_floats(&internal_state, internal_state_out, internal_state_out_length)
}

/// Sets a constant internal state for each sail. The number of values must match the
/// number of sails, given by `lifting_line_simulation_get_number_of_sails`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if the number of
/// values does not match the number of sails.
///
/// # Safety
/// - `internal_state` must point to an array with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_set_internal_state(
    simulation: *mut LiftingLineSimulation,
    internal_state: *const f64,
    length: usize,
) -> i32 {
    let function_name = "lifting_line_simulation_set_internal_state";

    let input_slice = match input_values_for_each_sail(
        simulation,
        internal_state,
        length,
        "values",
        function_name
    ) {
        Ok(slice) => slice,
        Err(code) => return code
    };

    let rust_simulation = unsafe { &mut *(simulation as *mut SimulationImpl) };

    rust_simulation.line_force_model.set_internal_state(input_slice);

    0
}

/// Resets the circulation strength stored from the previous time step to zero.
///
/// Returns 0 on success, or -20 if the input pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_reset_previous_circulation_strength(
    simulation: *mut LiftingLineSimulation
) -> i32 {
    let function_name = "lifting_line_simulation_reset_previous_circulation_strength";

    if simulation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the simulation pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_simulation = unsafe { &mut *(simulation as *mut SimulationImpl) };

    let nr_sections = rust_simulation.line_force_model.nr_span_lines();

    rust_simulation.previous_circulation_strength = vec![0.0; nr_sections];

    0
}

/// Steps the simulation forward in time by one time step, and returns the forces on the sails.
///
/// `freestream_velocity` holds 3 doubles per point, for the points returned by
/// `lifting_line_simulation_get_freestream_velocity_points`, and `nr_points` must match that
/// number exactly.
///
/// Returns NULL on error, in which case `stormbird_last_error_message` describes what went wrong.
///
/// # Safety
/// - `freestream_velocity` must point to an array with at least `3 * nr_points` doubles.
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn lifting_line_simulation_do_step(
    simulation: *mut LiftingLineSimulation,
    time: f64,
    time_step: f64,
    freestream_velocity: *const f64,
    nr_points: usize,
) -> *mut SimulationResult {
    let function_name = "lifting_line_simulation_do_step";

    if simulation.is_null() || freestream_velocity.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return std::ptr::null_mut();
    }

    let rust_simulation = unsafe { &mut *(simulation as *mut SimulationImpl) };

    let expected_nr_points = rust_simulation.get_freestream_velocity_points().len();

    if nr_points != expected_nr_points {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                "{}: got the freestream velocity at {} points, but the simulation needs it at {} \
                 points",
                function_name,
                nr_points,
                expected_nr_points
            )
        );

        return std::ptr::null_mut();
    }

    let freestream_velocity_rust = unsafe { vectors_from_c(freestream_velocity, nr_points) };

    let result = rust_simulation.do_step(time, time_step, &freestream_velocity_rust);

    box_simulation_result(result)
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
pub extern "C" fn lifting_line_simulation_induced_velocities(
    simulation: *mut LiftingLineSimulation,
    points: *const f64,
    nr_points: usize,
    velocity_out: *mut f64,
) -> i32 {
    let function_name = "lifting_line_simulation_induced_velocities";

    if simulation.is_null() || points.is_null() || velocity_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if nr_points == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: no points were given", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_simulation = unsafe { &*(simulation as *const SimulationImpl) };


    let rust_points = unsafe { vectors_from_c(points, nr_points) };

    let induced_velocities = rust_simulation.induced_velocities(&rust_points);

    write_vectors(&induced_velocities, velocity_out, nr_points)
}

/// Helper that borrows the rust simulation, and reports a null pointer as an error.
fn simulation_ref<'a>(
    simulation: *mut LiftingLineSimulation,
    function_name: &str,
) -> Option<&'a SimulationImpl> {
    if simulation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the simulation pointer is null", function_name));

        return None;
    }

    Some(unsafe { &*(simulation as *const SimulationImpl) })
}

/// Helper for the setters that need one value for each sail, which checks the input and returns
/// it as a slice, or the error code to report.
fn input_values_for_each_sail<'a>(
    simulation: *mut LiftingLineSimulation,
    values: *const f64,
    length: usize,
    value_name: &str,
    function_name: &str,
) -> Result<&'a [f64], i32> {
    if simulation.is_null() || values.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return Err(-STORMBIRD_ERROR_NULL_POINTER);
    }

    let rust_simulation = unsafe { &*(simulation as *const SimulationImpl) };

    let nr_sails = rust_simulation.line_force_model.nr_wings();

    if length != nr_sails {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                "{}: got {} {}, but the simulation has {} sails",
                function_name,
                length,
                value_name,
                nr_sails
            )
        );

        return Err(-STORMBIRD_ERROR_INVALID_INPUT);
    }

    Ok(unsafe { std::slice::from_raw_parts(values, length) })
}

/// Helper that reads a single vector from a caller owned array of 3 doubles.
///
/// # Safety
/// - `vector` must be a non-null pointer to an array with at least 3 doubles.
unsafe fn vector_from_c(vector: *const f64) -> SpatialVector {
    let values = unsafe { std::slice::from_raw_parts(vector, 3) };

    SpatialVector::from([values[0], values[1], values[2]])
}

/// Helper that reads a list of vectors from a caller owned array with 3 doubles per vector.
///
/// # Safety
/// - `vectors` must be a non-null pointer to an array with at least `3 * nr_vectors` doubles.
unsafe fn vectors_from_c(vectors: *const f64, nr_vectors: usize) -> Vec<SpatialVector> {
    let values = unsafe { std::slice::from_raw_parts(vectors, 3 * nr_vectors) };

    values.chunks_exact(3).map(
        |v| SpatialVector::from([v[0], v[1], v[2]])
    ).collect()
}

/// Helper that copies a list of vectors into a caller owned array, with 3 doubles per vector.
fn write_vectors(vectors: &[SpatialVector], vectors_out: *mut f64, nr_vectors: usize) -> i32 {
    let actual_count = vectors.len().min(nr_vectors);

    let output_slice = unsafe {
        std::slice::from_raw_parts_mut(vectors_out, 3 * actual_count)
    };

    for (i, vector) in vectors.iter().take(actual_count).enumerate() {
        output_slice[3 * i..3 * i + 3].copy_from_slice(&vector.0);
    }

    actual_count as i32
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
pub extern "C" fn lifting_line_simulation_set_internal_state_linear(
    simulation: *mut LiftingLineSimulation,
    wing_index: usize,
    locations: *const f64,
    values: *const f64,
    length: usize,
) -> i32 {
    let function_name = "lifting_line_simulation_set_internal_state_linear";

    if simulation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the simulation pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_simulation = unsafe { &mut *(simulation as *mut SimulationImpl) };

    span_varying_internal_state::set_internal_state_linear(
        function_name,
        &mut rust_simulation.line_force_model,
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
pub extern "C" fn lifting_line_simulation_set_internal_state_piecewise_constant(
    simulation: *mut LiftingLineSimulation,
    wing_index: usize,
    boundaries: *const f64,
    nr_boundaries: usize,
    values: *const f64,
    nr_values: usize,
) -> i32 {
    let function_name = "lifting_line_simulation_set_internal_state_piecewise_constant";

    if simulation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the simulation pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_simulation = unsafe { &mut *(simulation as *mut SimulationImpl) };

    span_varying_internal_state::set_internal_state_piecewise_constant(
        function_name,
        &mut rust_simulation.line_force_model,
        wing_index,
        boundaries,
        nr_boundaries,
        values,
        nr_values
    )
}

/// The body velocity input from the arguments of the C functions that set the motion, see
/// `lifting_line_simulation_set_motion`. Returns the negative error code on error, with the last
/// error set.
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

            let linear = unsafe { vector_from_c(velocity_linear) };
            let angular = unsafe { vector_from_c(velocity_angular) };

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
