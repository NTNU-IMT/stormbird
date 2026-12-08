
use std::ffi::CStr;
use std::os::raw::c_char;

use crate::error::{
    catch_panic,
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

use stormbird::{
    lifting_line::complete_sail_model::CompleteSailModel as CompleteSailModelImpl,
    common_utils::results::simulation::SimulationResult as SimulationResultImpl,
};

use stormath::spatial_vector::SpatialVector;

use crate::ffi_utils::{read_vector, write_floats, write_vectors};
use crate::span_varying_internal_state;

/// Opaque pointer structure to the CompleteSailModel
#[repr(C)]
pub struct CompleteSailModel {
    _private: [u8; 0],
}

/// Creates a new CompleteSailModel from a JSON setup string.
///
/// Returns NULL on error, in which case `stormbird_last_error_message` describes what went wrong.
///
/// # Safety
/// - `setup_string` must be a valid null-terminated C string
/// - The returned pointer must be freed with `complete_sail_model_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_new(setup_string: *const c_char) -> *mut CompleteSailModel {
    if setup_string.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_new: the setup string pointer is null");

        return std::ptr::null_mut();
    }

    let setup_str = match unsafe { CStr::from_ptr(setup_string) }.to_str() {
        Ok(s) => s.to_string(),
        Err(error) => {
            set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("complete_sail_model_new: the setup string is not valid UTF-8: {}", error)
            );

            return std::ptr::null_mut();
        }
    };

    // Building a model from a valid setup string can still panic, for instance if the number of
    // local wing angles does not match the number of wings. A panic that unwinds out of this
    // function would abort the process, so it is reported as an error instead.
    let build_result = catch_panic(
        || CompleteSailModelImpl::new_from_string(&setup_str)
    );

    match build_result {
        Some(Ok(model)) => Box::into_raw(Box::new(model)) as *mut CompleteSailModel,
        Some(Err(error)) => {
            set_last_error(error.code(), format!("complete_sail_model_new: {}", error));

            std::ptr::null_mut()
        },
        // The panic message is already stored as the last error
        None => std::ptr::null_mut()
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_drop(sail_model: *mut CompleteSailModel) {
    if !sail_model.is_null() {
        unsafe {
            let _ = Box::from_raw(sail_model as *mut CompleteSailModelImpl);
        }
    }
}

/// Query the model for the number of sails
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_get_number_of_sails(sail_model: *mut CompleteSailModel) -> i32 {
    if sail_model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_get_number_of_sails: the model pointer is null");

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    rust_model.get_number_of_sails() as i32
}

/// Query the model for the total number of span lines (control points) in all the sails.
///
/// This is the minimum number of points needed by
/// `complete_sail_model_apply_controller_based_on_freestream`.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_get_number_of_span_lines(
    sail_model: *mut CompleteSailModel
) -> i32 {
    if sail_model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_get_number_of_span_lines: the model pointer is null");

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    rust_model.lifting_line_simulation.line_force_model.nr_span_lines() as i32
}

/// Query the model for the number of points where the freestream velocity is needed.
///
/// This is the number of points returned by `complete_sail_model_freestream_velocity`.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_get_number_of_freestream_velocity_points(
    sail_model: *mut CompleteSailModel
) -> i32 {
    if sail_model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_get_number_of_freestream_velocity_points: \
             the model pointer is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    rust_model.lifting_line_simulation.get_freestream_velocity_points().len() as i32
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
pub extern "C" fn complete_sail_model_simulate_optimal_steady_state_condition(
    sail_model: *mut CompleteSailModel,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    max_loading: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_simulate_optimal_steady_state_condition: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.simulate_optimal_steady_state_condition(
        wind_condition_rust,
        ship_velocity,
        max_loading
    );

    box_simulation_result(result)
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
pub extern "C" fn complete_sail_model_simulate_steady_state_condition(
    sail_model: *mut CompleteSailModel,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    controller_loading: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_simulate_steady_state_condition: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.simulate_steady_state_condition(
        wind_condition_rust,
        ship_velocity,
        controller_loading
    );

    box_simulation_result(result)
}

/// Same as `complete_sail_model_simulate_steady_state_condition`, but the result is simplified to
/// the total force and moment and the input power for each sail.
///
/// Returns the number of sails written to `results_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `results_out_length` is zero.
///
/// # Safety
/// - `results_out` must point to an array with room for at least `results_out_length` elements.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_simulate_steady_state_condition_simple_output(
    sail_model: *mut CompleteSailModel,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    controller_loading: f64,
    results_out: *mut SingleSailResult,
    results_out_length: usize,
) -> i32 {
    // Check for null pointer
    if sail_model.is_null() || wind_condition.is_null() || results_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_simulate_steady_state_condition_simple_output: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if results_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_simulate_steady_state_condition_simple_output: \
             the output array has zero length"
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let rust_results = rust_model.simulate_steady_state_condition_simple_output(
        wind_condition_rust,
        ship_velocity,
        controller_loading
    );

    write_single_sail_results(&rust_results, results_out, results_out_length)
}

/// Same as `complete_sail_model_simulate_optimal_steady_state_condition`, but the result is
/// simplified to the total force and moment and the input power for each sail.
///
/// Returns the number of sails written to `results_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `results_out_length` is zero.
///
/// # Safety
/// - `results_out` must point to an array with room for at least `results_out_length` elements.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_simulate_optimal_steady_state_condition_simple_output(
    sail_model: *mut CompleteSailModel,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    max_loading: f64,
    results_out: *mut SingleSailResult,
    results_out_length: usize,
) -> i32 {
    if sail_model.is_null() || wind_condition.is_null() || results_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_simulate_optimal_steady_state_condition_simple_output: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if results_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_simulate_optimal_steady_state_condition_simple_output: \
             the output array has zero length"
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let rust_results = rust_model.simulate_optimal_steady_state_condition_simple_output(
        wind_condition_rust,
        ship_velocity,
        max_loading
    );

    write_single_sail_results(&rust_results, results_out, results_out_length)
}

/// Runs an unsteady simulation from time zero until `end_time`, with a fixed `time_step`, and
/// stores a result for each time step in `results_out`.
///
/// Returns the number of results written to `results_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `results_out_length` is zero. Results that do not fit in
/// `results_out` are discarded, and entries beyond the returned count are left untouched.
///
/// # Safety
/// - `results_out` must point to an array with room for at least `results_out_length` pointers.
/// - Each of the returned result pointers must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_do_multiple_steps(
    sail_model: *mut CompleteSailModel,
    end_time: f64,
    time_step: f64,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    results_out: *mut *mut SimulationResult,
    results_out_length: usize,
) -> i32 {
    if sail_model.is_null() || wind_condition.is_null() || results_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_do_multiple_steps: one of the input pointers is null");

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if results_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_do_multiple_steps: the output array has zero length");

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let rust_results = rust_model.do_multiple_steps(
        end_time,
        time_step,
        wind_condition_rust,
        ship_velocity
    );

    let actual_count = rust_results.len().min(results_out_length);

    let output_slice = unsafe {
        std::slice::from_raw_parts_mut(results_out, actual_count)
    };

    for (i, rust_result) in rust_results.into_iter().take(actual_count).enumerate() {
        output_slice[i] = box_simulation_result(rust_result);
    }

    actual_count as i32
}

/// Returns the forces on the sails for a single time step.
///
/// Returns NULL if a pointer is null.
///
/// # Safety
/// - `wind_condition` must be a pointer returned by one of the `wind_condition_new_*` functions
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_do_step(
    sail_model: *mut CompleteSailModel,
    current_time: f64,
    time_step: f64,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_do_step: one of the input pointers is null");

        return std::ptr::null_mut();
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.do_step(
        current_time,
        time_step,
        wind_condition_rust,
        ship_velocity
    );

    box_simulation_result(result)
}

/// Updates the control parameters of the sails based on the wind condition alone, meaning that
/// the lift induced velocity is neglected.
///
/// Returns 0 on success, or -20 if a pointer is null.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_apply_controller_based_on_wind_condition(
    sail_model: *mut CompleteSailModel,
    current_time: f64,
    time_step: f64,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    controller_loading: f64,
) -> i32 {
    if sail_model.is_null() || wind_condition.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_apply_controller_based_on_wind_condition: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    rust_model.apply_controller_based_on_wind_condition(
        current_time,
        time_step,
        wind_condition_rust,
        ship_velocity,
        controller_loading
    );

    0
}

/// The freestream velocity at all the points where it is needed by the simulation. That is, the
/// apparent wind, including the effect of the ship velocity and inflow corrections.
///
/// The velocities are written to `velocity_out` as 3 doubles per point. The number of points is
/// given by `complete_sail_model_get_number_of_freestream_velocity_points`.
///
/// `time_step` is the time step of the next call to `complete_sail_model_do_step`. It is only used
/// when the motion of the sails is set with finite difference velocities, to compute the velocity
/// of the sails, which is part of the apparent wind direction used for the inflow corrections.
///
/// Returns the number of points written to `velocity_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `nr_points` is zero.
///
/// # Safety
/// - `velocity_out` must point to an array with room for at least `3 * nr_points` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_freestream_velocity(
    sail_model: *mut CompleteSailModel,
    wind_condition: *const WindCondition,
    ship_velocity: f64,
    time: f64,
    time_step: f64,
    velocity_out: *mut f64,
    nr_points: usize,
) -> i32 {
    if sail_model.is_null() || wind_condition.is_null() || velocity_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_freestream_velocity: one of the input pointers is null");

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if nr_points == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_freestream_velocity: the output array has zero length");

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe {
        &*(sail_model as *const CompleteSailModelImpl)
    };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let freestream_velocity = rust_model.freestream_velocity(
        wind_condition_rust,
        ship_velocity,
        time,
        time_step
    );

    let actual_count = freestream_velocity.len().min(nr_points);

    let output_slice = unsafe {
        std::slice::from_raw_parts_mut(velocity_out, 3 * actual_count)
    };

    for (i, velocity) in freestream_velocity.iter().take(actual_count).enumerate() {
        output_slice[3 * i..3 * i + 3].copy_from_slice(&velocity.0);
    }

    actual_count as i32
}

/// Updates the control parameters of the sails based on a freestream velocity field, given as 3
/// doubles per point.
///
/// `nr_points` must be at least the number of span lines in the model, which is given by
/// `complete_sail_model_get_number_of_span_lines`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if `nr_points` is
/// smaller than the number of span lines.
///
/// # Safety
/// - `freestream_velocity` must point to an array with at least `3 * nr_points` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_apply_controller_based_on_freestream(
    sail_model: *mut CompleteSailModel,
    current_time: f64,
    time_step: f64,
    loading: f64,
    freestream_velocity: *const f64,
    nr_points: usize,
) -> i32 {
    if sail_model.is_null() || freestream_velocity.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_apply_controller_based_on_freestream: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let nr_span_lines = rust_model.lifting_line_simulation.line_force_model.nr_span_lines();

    if nr_points < nr_span_lines {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                "complete_sail_model_apply_controller_based_on_freestream: got {} velocity \
                 points, but the model has {} span lines",
                nr_points,
                nr_span_lines
            )
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let input_slice = unsafe {
        std::slice::from_raw_parts(freestream_velocity, 3 * nr_points)
    };

    let freestream_velocity_rust: Vec<SpatialVector> = input_slice.chunks_exact(3).map(
        |v| SpatialVector::from([v[0], v[1], v[2]])
    ).collect();

    rust_model.apply_controller_based_on_freestream(
        current_time,
        time_step,
        loading,
        &freestream_velocity_rust
    );

    0
}

/// Updates the control parameters of the sails based on the result of a previous simulation step.
///
/// Returns 0 on success, or -20 if a pointer is null.
///
/// # Safety
/// - `simulation_result` must be a pointer returned by one of the simulation functions.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_apply_controller_based_on_simulation_result(
    sail_model: *mut CompleteSailModel,
    current_time: f64,
    time_step: f64,
    loading: f64,
    simulation_result: *const SimulationResult,
) -> i32 {
    if sail_model.is_null() || simulation_result.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_apply_controller_based_on_simulation_result: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    let rust_result = unsafe {
        &*(simulation_result as *const SimulationResultImpl)
    };

    rust_model.apply_controller_based_on_simulation_result(
        current_time,
        time_step,
        loading,
        rust_result
    );

    0
}

/// The current rotation angle of each sail around its span axis, in radians. There is one angle
/// per sail, and the number of sails is given by `complete_sail_model_get_number_of_sails`.
///
/// Returns the number of angles written to `angles_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `angles_out_length` is zero.
///
/// # Safety
/// - `angles_out` must point to an array with room for at least `angles_out_length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_local_wing_angles(
    sail_model: *mut CompleteSailModel,
    angles_out: *mut f64,
    angles_out_length: usize,
) -> i32 {
    if sail_model.is_null() || angles_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_local_wing_angles: one of the input pointers is null");

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if angles_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_local_wing_angles: the output array has zero length");

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe {
        &*(sail_model as *const CompleteSailModelImpl)
    };

    let angles = &rust_model.lifting_line_simulation.line_force_model.local_wing_angles;

    write_floats(angles, angles_out, angles_out_length)
}

/// Sets the rotation angle of each sail around its span axis, in radians. The number of values
/// must match the number of sails, given by `complete_sail_model_get_number_of_sails`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if the number of
/// values does not match the number of sails.
///
/// # Safety
/// - `local_wing_angles` must point to an array with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_set_local_wing_angles(
    sail_model: *mut CompleteSailModel,
    local_wing_angles: *const f64,
    length: usize,
) -> i32 {
    if sail_model.is_null() || local_wing_angles.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_set_local_wing_angles: one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    if length != rust_model.get_number_of_sails() {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                "complete_sail_model_set_local_wing_angles: got {} angles, but the model has {} \
                 sails",
                length,
                rust_model.get_number_of_sails()
            )
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let input_slice = unsafe {
        std::slice::from_raw_parts(local_wing_angles, length)
    };

    rust_model.set_local_wing_angles(input_slice);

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
pub extern "C" fn complete_sail_model_internal_state(
    sail_model: *mut CompleteSailModel,
    internal_state_out: *mut f64,
    internal_state_out_length: usize,
) -> i32 {
    if sail_model.is_null() || internal_state_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_internal_state: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if internal_state_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_internal_state: \
             the output array has zero length"
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe {
        &*(sail_model as *const CompleteSailModelImpl)
    };

    let internal_state = rust_model
        .lifting_line_simulation
        .line_force_model
        .internal_state_representative_values();

    write_floats(&internal_state, internal_state_out, internal_state_out_length)
}

/// Sets a constant internal state for each sail. The number of values must match the
/// number of sails, given by `complete_sail_model_get_number_of_sails`.
///
/// Returns 0 on success, or a negative error code: -20 if a pointer is null, -3 if the number of
/// values does not match the number of sails.
///
/// # Safety
/// - `internal_state` must point to an array with at least `length` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_set_internal_state(
    sail_model: *mut CompleteSailModel,
    internal_state: *const f64,
    length: usize,
) -> i32 {
    if sail_model.is_null() || internal_state.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_set_internal_state: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe {
        &mut *(sail_model as *mut CompleteSailModelImpl)
    };

    if length != rust_model.get_number_of_sails() {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                "complete_sail_model_set_internal_state: got {} values, but the \
                 model has {} sails",
                length,
                rust_model.get_number_of_sails()
            )
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let input_slice = unsafe {
        std::slice::from_raw_parts(internal_state, length)
    };

    rust_model.set_internal_state(input_slice);

    0
}

/// Helper that copies simplified results into a caller owned array.
fn write_single_sail_results(
    rust_results: &[stormbird::common_utils::results::simplfied::SingleSailResult],
    results_out: *mut SingleSailResult,
    results_out_length: usize,
) -> i32 {
    let actual_count = rust_results.len().min(results_out_length);

    let output_slice = unsafe {
        std::slice::from_raw_parts_mut(results_out, actual_count)
    };

    for (i, rust_result) in rust_results.iter().take(actual_count).enumerate() {
        output_slice[i] = SingleSailResult::from(rust_result.clone());
    }

    actual_count as i32
}


/// Returns 1 if the model has a controller, 0 if it does not, or -20 if the pointer is null.
///
/// Without a controller, the `complete_sail_model_apply_controller_*` functions do nothing, and
/// the sails are operated with the local wing angles and internal states that are set directly on
/// the model.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_has_controller(sail_model: *const CompleteSailModel) -> i32 {
    if sail_model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_has_controller: the model pointer is null");

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { &*(sail_model as *const CompleteSailModelImpl) };

    rust_model.has_controller() as i32
}

/// The velocity vector of the ship for the given ship velocity, written as 3 doubles to
/// `vector_out`. The ship is assumed to move in the opposite direction of the
/// `zero_direction_vector` in the wind environment.
///
/// Returns 0 on success, or -20 if a pointer is null.
///
/// # Safety
/// - `vector_out` must point to an array with room for at least 3 doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_ship_velocity_vector(
    sail_model: *const CompleteSailModel,
    ship_velocity: f64,
    vector_out: *mut f64,
) -> i32 {
    if sail_model.is_null() || vector_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_ship_velocity_vector: one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { &*(sail_model as *const CompleteSailModelImpl) };

    let vector = rust_model.ship_velocity_vector(ship_velocity);

    write_vectors(&[vector], vector_out, 1);

    0
}

/// Same as `complete_sail_model_simulate_steady_state_condition`, but with the velocity of the
/// ship given as a vector of 3 doubles, rather than as a scalar along the negative
/// `zero_direction_vector` in the wind environment.
///
/// Returns NULL if a pointer is null.
///
/// # Safety
/// - `ship_velocity_vector` must point to an array with at least 3 doubles.
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_simulate_steady_state_condition_with_ship_velocity_vector(
    sail_model: *mut CompleteSailModel,
    wind_condition: *const WindCondition,
    ship_velocity_vector: *const f64,
    controller_loading: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() || ship_velocity_vector.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_simulate_steady_state_condition_with_ship_velocity_vector: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe { &mut *(sail_model as *mut CompleteSailModelImpl) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.simulate_steady_state_condition_with_ship_velocity_vector(
        wind_condition_rust,
        read_vector(ship_velocity_vector),
        controller_loading
    );

    box_simulation_result(result)
}

/// Same as `complete_sail_model_simulate_optimal_steady_state_condition`, but with the velocity of
/// the ship given as a vector of 3 doubles. The delivered power is the thrust times the component
/// of the ship velocity along the thrust direction in the settings.
///
/// Returns NULL if a pointer is null.
///
/// # Safety
/// - `ship_velocity_vector` must point to an array with at least 3 doubles.
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_simulate_optimal_steady_state_condition_with_ship_velocity_vector(
    sail_model: *mut CompleteSailModel,
    wind_condition: *const WindCondition,
    ship_velocity_vector: *const f64,
    max_loading: f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() || ship_velocity_vector.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_simulate_optimal_steady_state_condition_with_ship_velocity_vector: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe { &mut *(sail_model as *mut CompleteSailModelImpl) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.simulate_optimal_steady_state_condition_with_ship_velocity_vector(
        wind_condition_rust,
        read_vector(ship_velocity_vector),
        max_loading
    );

    box_simulation_result(result)
}

/// Same as `complete_sail_model_freestream_velocity`, but with the velocity of the ship given as a
/// vector of 3 doubles.
///
/// Returns the number of points written to `velocity_out`, or a negative error code:
/// -20 if a pointer is null, -3 if `nr_points` is zero.
///
/// # Safety
/// - `ship_velocity_vector` must point to an array with at least 3 doubles.
/// - `velocity_out` must point to an array with room for at least `3 * nr_points` doubles.
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_freestream_velocity_with_ship_velocity_vector(
    sail_model: *const CompleteSailModel,
    wind_condition: *const WindCondition,
    ship_velocity_vector: *const f64,
    time: f64,
    time_step: f64,
    velocity_out: *mut f64,
    nr_points: usize,
) -> i32 {
    if sail_model.is_null() || wind_condition.is_null() || ship_velocity_vector.is_null() ||
        velocity_out.is_null()
    {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_freestream_velocity_with_ship_velocity_vector: \
             one of the input pointers is null"
        );

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if nr_points == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, "complete_sail_model_freestream_velocity_with_ship_velocity_vector: \
             the output array has zero length"
        );

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe { &*(sail_model as *const CompleteSailModelImpl) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let freestream_velocity = rust_model.freestream_velocity_with_ship_velocity_vector(
        wind_condition_rust,
        read_vector(ship_velocity_vector),
        time,
        time_step
    );

    write_vectors(&freestream_velocity, velocity_out, nr_points)
}

/// Same as `complete_sail_model_do_step`, but with the velocity of the ship given as a vector of 3
/// doubles.
///
/// Returns NULL if a pointer is null.
///
/// # Safety
/// - `ship_velocity_vector` must point to an array with at least 3 doubles.
/// - The returned pointer must be freed with `simulation_result_drop`
#[unsafe(no_mangle)]
pub extern "C" fn complete_sail_model_do_step_with_ship_velocity_vector(
    sail_model: *mut CompleteSailModel,
    current_time: f64,
    time_step: f64,
    wind_condition: *const WindCondition,
    ship_velocity_vector: *const f64,
) -> *mut SimulationResult {
    if sail_model.is_null() || wind_condition.is_null() || ship_velocity_vector.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, "complete_sail_model_do_step_with_ship_velocity_vector: \
             one of the input pointers is null"
        );

        return std::ptr::null_mut();
    }

    let rust_model = unsafe { &mut *(sail_model as *mut CompleteSailModelImpl) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let result = rust_model.do_step_with_ship_velocity_vector(
        current_time,
        time_step,
        wind_condition_rust,
        read_vector(ship_velocity_vector)
    );

    box_simulation_result(result)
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
pub extern "C" fn complete_sail_model_set_internal_state_linear(
    sail_model: *mut CompleteSailModel,
    wing_index: usize,
    locations: *const f64,
    values: *const f64,
    length: usize,
) -> i32 {
    let function_name = "complete_sail_model_set_internal_state_linear";

    if sail_model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the model pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { &mut *(sail_model as *mut CompleteSailModelImpl) };

    span_varying_internal_state::set_internal_state_linear(
        function_name,
        &mut rust_model.lifting_line_simulation.line_force_model,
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
pub extern "C" fn complete_sail_model_set_internal_state_piecewise_constant(
    sail_model: *mut CompleteSailModel,
    wing_index: usize,
    boundaries: *const f64,
    nr_boundaries: usize,
    values: *const f64,
    nr_values: usize,
) -> i32 {
    let function_name = "complete_sail_model_set_internal_state_piecewise_constant";

    if sail_model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the model pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { &mut *(sail_model as *mut CompleteSailModelImpl) };

    span_varying_internal_state::set_internal_state_piecewise_constant(
        function_name,
        &mut rust_model.lifting_line_simulation.line_force_model,
        wing_index,
        boundaries,
        nr_boundaries,
        values,
        nr_values
    )
}
