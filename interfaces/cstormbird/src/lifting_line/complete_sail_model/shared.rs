// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Generic implementation of the functions that are the same for both opaque complete sail model
//! types. Each function takes the name of the C function that calls it, which is used in the error
//! messages.

use std::ffi::CStr;
use std::os::raw::c_char;

use std::panic::AssertUnwindSafe;

use crate::error::{
    catch_panic,
    set_last_error,
    STORMBIRD_ERROR_INVALID_INPUT,
    STORMBIRD_ERROR_NULL_POINTER,
    STORMBIRD_ERROR_UNEXPECTED,
};
use crate::wind::{
    WindCondition,
    wind_condition_ref,
};
use crate::results::SingleSailResult;

use stormbird::lifting_line::complete_sail_model::CompleteSailModel as CompleteSailModelImpl;

use crate::ffi_utils::{write_floats, write_vectors};
use crate::span_varying_internal_state;

use super::OpaqueCompleteSailModel;

/// The Rust model behind an opaque pointer, which must not be null
///
/// # Safety
/// `model` must be a pointer returned by the `new` function of the same opaque type.
pub(crate) unsafe fn model_ref<'a, T: OpaqueCompleteSailModel>(
    model: *const T
) -> &'a CompleteSailModelImpl<T::Mode> {
    unsafe { &*(model as *const CompleteSailModelImpl<T::Mode>) }
}

/// The mutable Rust model behind an opaque pointer, which must not be null
///
/// # Safety
/// `model` must be a pointer returned by the `new` function of the same opaque type.
pub(crate) unsafe fn model_mut<'a, T: OpaqueCompleteSailModel>(
    model: *mut T
) -> &'a mut CompleteSailModelImpl<T::Mode> {
    unsafe { &mut *(model as *mut CompleteSailModelImpl<T::Mode>) }
}

pub(crate) fn new<T: OpaqueCompleteSailModel>(
    function_name: &str,
    setup_string: *const c_char
) -> *mut T {
    if setup_string.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the setup string pointer is null", function_name));

        return std::ptr::null_mut();
    }

    let setup_str = match unsafe { CStr::from_ptr(setup_string) }.to_str() {
        Ok(s) => s.to_string(),
        Err(error) => {
            set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                "{}: the setup string is not valid UTF-8: {}", function_name, error
            ));

            return std::ptr::null_mut();
        }
    };

    // Building a model from a valid setup string can still panic, for instance if the number of
    // local wing angles does not match the number of wings. A panic that unwinds out of this
    // function would abort the process, so it is reported as an error instead.
    let build_result = catch_panic(
        || CompleteSailModelImpl::<T::Mode>::new_from_string(&setup_str)
    );

    match build_result {
        Some(Ok(model)) => Box::into_raw(Box::new(model)) as *mut T,
        Some(Err(error)) => {
            set_last_error(error.code(), format!("{}: {}", function_name, error));

            std::ptr::null_mut()
        },
        // The panic message is already stored as the last error
        None => std::ptr::null_mut()
    }
}

pub(crate) fn drop<T: OpaqueCompleteSailModel>(model: *mut T) {
    if !model.is_null() {
        unsafe {
            let _ = Box::from_raw(model as *mut CompleteSailModelImpl<T::Mode>);
        }
    }
}

pub(crate) fn get_number_of_sails<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *const T
) -> i32 {
    if model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the model pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_ref(model) };

    rust_model.get_number_of_sails() as i32
}

pub(crate) fn get_number_of_span_lines<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *const T
) -> i32 {
    if model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the model pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_ref(model) };

    rust_model.lifting_line_simulation.line_force_model.nr_span_lines() as i32
}

pub(crate) fn get_number_of_freestream_velocity_points<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *const T
) -> i32 {
    if model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the model pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_ref(model) };

    rust_model.lifting_line_simulation.get_freestream_velocity_points().len() as i32
}

/// Writes the freestream velocity that `compute` gives for the model and the wind condition
pub(crate) fn freestream_velocity<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *mut T,
    wind_condition: *const WindCondition,
    velocity_out: *mut f64,
    nr_points: usize,
    compute: impl FnOnce(
        &mut CompleteSailModelImpl<T::Mode>,
        &stormbird::wind::wind_condition::WindCondition,
    ) -> Vec<stormath::spatial_vector::SpatialVector>,
) -> i32 {
    if model.is_null() || wind_condition.is_null() || velocity_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if nr_points == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe { model_mut(model) };

    let wind_condition_rust = unsafe { wind_condition_ref(wind_condition) };

    let freestream_velocity = compute(rust_model, wind_condition_rust);

    let actual_count = freestream_velocity.len().min(nr_points);

    let output_slice = unsafe {
        std::slice::from_raw_parts_mut(velocity_out, 3 * actual_count)
    };

    for (i, velocity) in freestream_velocity.iter().take(actual_count).enumerate() {
        output_slice[3 * i..3 * i + 3].copy_from_slice(&velocity.0);
    }

    actual_count as i32
}

pub(crate) fn local_wing_angles<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *const T,
    angles_out: *mut f64,
    angles_out_length: usize,
) -> i32 {
    if model.is_null() || angles_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if angles_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe { model_ref(model) };

    let angles = &rust_model.lifting_line_simulation.line_force_model.local_wing_angles;

    write_floats(angles, angles_out, angles_out_length)
}

pub(crate) fn set_local_wing_angles<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *mut T,
    local_wing_angles: *const f64,
    length: usize,
) -> i32 {
    if model.is_null() || local_wing_angles.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_mut(model) };

    if length != rust_model.get_number_of_sails() {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
            "{}: got {} angles, but the model has {} sails",
            function_name,
            length,
            rust_model.get_number_of_sails()
        ));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let input_slice = unsafe {
        std::slice::from_raw_parts(local_wing_angles, length)
    };

    rust_model.set_local_wing_angles(input_slice);

    0
}

pub(crate) fn internal_state<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *const T,
    internal_state_out: *mut f64,
    internal_state_out_length: usize,
) -> i32 {
    if model.is_null() || internal_state_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if internal_state_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_model = unsafe { model_ref(model) };

    let internal_state = rust_model
        .lifting_line_simulation
        .line_force_model
        .internal_state_representative_values();

    write_floats(&internal_state, internal_state_out, internal_state_out_length)
}

pub(crate) fn set_internal_state<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *mut T,
    internal_state: *const f64,
    length: usize,
) -> i32 {
    if model.is_null() || internal_state.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_mut(model) };

    if length != rust_model.get_number_of_sails() {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
            "{}: got {} values, but the model has {} sails",
            function_name,
            length,
            rust_model.get_number_of_sails()
        ));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let input_slice = unsafe {
        std::slice::from_raw_parts(internal_state, length)
    };

    rust_model.set_internal_state(input_slice);

    0
}

pub(crate) fn set_internal_state_linear<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *mut T,
    wing_index: usize,
    locations: *const f64,
    values: *const f64,
    length: usize,
) -> i32 {
    if model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the model pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_mut(model) };

    span_varying_internal_state::set_internal_state_linear(
        function_name,
        &mut rust_model.lifting_line_simulation.line_force_model,
        wing_index,
        locations,
        values,
        length
    )
}

pub(crate) fn set_internal_state_piecewise_constant<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *mut T,
    wing_index: usize,
    boundaries: *const f64,
    nr_boundaries: usize,
    values: *const f64,
    nr_values: usize,
) -> i32 {
    if model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the model pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_mut(model) };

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

pub(crate) fn has_controller<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *const T
) -> i32 {
    if model.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the model pointer is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_ref(model) };

    rust_model.has_controller() as i32
}

pub(crate) fn reference_frame_velocity_from_ship_speed<T: OpaqueCompleteSailModel>(
    function_name: &str,
    model: *const T,
    ship_speed: f64,
    vector_out: *mut f64,
) -> i32 {
    if model.is_null() || vector_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let rust_model = unsafe { model_ref(model) };

    let Some(vector) = catch_panic(AssertUnwindSafe(
        || rust_model.reference_frame_velocity_from_ship_speed(ship_speed)
    )) else {
        return -STORMBIRD_ERROR_UNEXPECTED;
    };

    write_vectors(&[vector.raw()], vector_out, 1);

    0
}

/// Copies simplified results into a caller owned array.
pub(crate) fn write_single_sail_results(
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
