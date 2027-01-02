// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Generic implementation of the functions that are the same for both opaque lifting line
//! simulation types. Each function takes the name of the C function that calls it, which is used in
//! the error messages.

use std::ffi::CStr;
use std::os::raw::c_char;

use crate::error::{
    catch_panic,
    set_last_error,
    STORMBIRD_ERROR_INVALID_INPUT,
    STORMBIRD_ERROR_JSON,
    STORMBIRD_ERROR_NULL_POINTER,
};

use stormbird::lifting_line::simulation::Simulation as SimulationImpl;
use stormbird::lifting_line::singularity_elements::symmetry_condition::SymmetryCondition;

use crate::ffi_utils::{write_floats, write_vectors};
use crate::span_varying_internal_state;

use super::{OpaqueSimulation, vectors_from_c};

/// The Rust simulation behind an opaque pointer, which must not be null
///
/// # Safety
/// `simulation` must be a pointer returned by the `new` function of the same opaque type.
pub(crate) unsafe fn simulation_ref<'a, T: OpaqueSimulation>(
    simulation: *const T
) -> &'a SimulationImpl<T::Mode> {
    unsafe { &*(simulation as *const SimulationImpl<T::Mode>) }
}

/// The mutable Rust simulation behind an opaque pointer, which must not be null
///
/// # Safety
/// `simulation` must be a pointer returned by the `new` function of the same opaque type.
pub(crate) unsafe fn simulation_mut<'a, T: OpaqueSimulation>(
    simulation: *mut T
) -> &'a mut SimulationImpl<T::Mode> {
    unsafe { &mut *(simulation as *mut SimulationImpl<T::Mode>) }
}

/// Reports a null simulation pointer as an error. Returns true if the pointer is null.
fn simulation_is_null<T>(function_name: &str, simulation: *const T) -> bool {
    if simulation.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: the simulation pointer is null", function_name));

        return true;
    }

    false
}

pub(crate) fn new<T: OpaqueSimulation>(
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

    // Building a simulation from a valid setup string can still panic on inconsistent input, and
    // a panic that unwinds out of this function would abort the process.
    let build_result = catch_panic(|| SimulationImpl::<T::Mode>::new_from_string(&setup_str));

    match build_result {
        Some(Ok(simulation)) => Box::into_raw(Box::new(simulation)) as *mut T,
        Some(Err(error)) => {
            set_last_error(error.code(), format!("{}: {}", function_name, error));

            std::ptr::null_mut()
        },
        // The panic message is already stored as the last error
        None => std::ptr::null_mut()
    }
}

pub(crate) fn drop<T: OpaqueSimulation>(simulation: *mut T) {
    if !simulation.is_null() {
        unsafe {
            let _ = Box::from_raw(simulation as *mut SimulationImpl<T::Mode>);
        }
    }
}

pub(crate) fn get_number_of_sails<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T
) -> i32 {
    if simulation_is_null(function_name, simulation) {
        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    unsafe { simulation_ref(simulation) }.line_force_model.nr_wings() as i32
}

pub(crate) fn get_number_of_span_lines<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T
) -> i32 {
    if simulation_is_null(function_name, simulation) {
        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    unsafe { simulation_ref(simulation) }.line_force_model.nr_span_lines() as i32
}

pub(crate) fn get_number_of_freestream_velocity_points<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T
) -> i32 {
    if simulation_is_null(function_name, simulation) {
        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    unsafe { simulation_ref(simulation) }.get_freestream_velocity_points().len() as i32
}

pub(crate) fn get_freestream_velocity_points<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T,
    points_out: *mut f64,
    nr_points: usize,
) -> i32 {
    if simulation.is_null() || points_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if nr_points == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let points = unsafe { simulation_ref(simulation) }.get_freestream_velocity_points();

    write_vectors(&points, points_out, nr_points)
}

/// Checks the freestream velocity input of a solution or a time step, and reads it. Returns the
/// negative error code on error, with the last error set.
pub(crate) fn freestream_velocity_from_c<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T,
    freestream_velocity: *const f64,
    nr_points: usize,
) -> Result<Vec<stormath::spatial_vector::SpatialVector>, i32> {
    if simulation.is_null() || freestream_velocity.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return Err(-STORMBIRD_ERROR_NULL_POINTER);
    }

    let expected_nr_points = unsafe { simulation_ref(simulation) }.get_freestream_velocity_points().len();

    if nr_points != expected_nr_points {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
            "{}: got the freestream velocity at {} points, but the simulation needs it at {} points",
            function_name,
            nr_points,
            expected_nr_points
        ));

        return Err(-STORMBIRD_ERROR_INVALID_INPUT);
    }

    Ok(unsafe { vectors_from_c(freestream_velocity, nr_points) })
}

pub(crate) fn local_wing_angles<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T,
    angles_out: *mut f64,
    angles_out_length: usize,
) -> i32 {
    if simulation.is_null() || angles_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if angles_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    write_floats(
        &unsafe { simulation_ref(simulation) }.line_force_model.local_wing_angles,
        angles_out,
        angles_out_length
    )
}

pub(crate) fn set_local_wing_angles<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *mut T,
    local_wing_angles: *const f64,
    length: usize,
) -> i32 {
    let input_slice = match input_values_for_each_sail(
        function_name, simulation, local_wing_angles, length, "angles"
    ) {
        Ok(slice) => slice,
        Err(code) => return code
    };

    unsafe { simulation_mut(simulation) }.line_force_model.set_local_wing_angles(input_slice);

    0
}

pub(crate) fn internal_state<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T,
    internal_state_out: *mut f64,
    internal_state_out_length: usize,
) -> i32 {
    if simulation.is_null() || internal_state_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if internal_state_out_length == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: the output array has zero length", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let internal_state = unsafe { simulation_ref(simulation) }
        .line_force_model
        .internal_state_representative_values();

    write_floats(&internal_state, internal_state_out, internal_state_out_length)
}

pub(crate) fn set_internal_state<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *mut T,
    internal_state: *const f64,
    length: usize,
) -> i32 {
    let input_slice = match input_values_for_each_sail(
        function_name, simulation, internal_state, length, "values"
    ) {
        Ok(slice) => slice,
        Err(code) => return code
    };

    unsafe { simulation_mut(simulation) }.line_force_model.set_internal_state(input_slice);

    0
}

pub(crate) fn set_internal_state_linear<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *mut T,
    wing_index: usize,
    locations: *const f64,
    values: *const f64,
    length: usize,
) -> i32 {
    if simulation_is_null(function_name, simulation) {
        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    span_varying_internal_state::set_internal_state_linear(
        function_name,
        &mut unsafe { simulation_mut(simulation) }.line_force_model,
        wing_index,
        locations,
        values,
        length
    )
}

pub(crate) fn set_internal_state_piecewise_constant<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *mut T,
    wing_index: usize,
    boundaries: *const f64,
    nr_boundaries: usize,
    values: *const f64,
    nr_values: usize,
) -> i32 {
    if simulation_is_null(function_name, simulation) {
        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    span_varying_internal_state::set_internal_state_piecewise_constant(
        function_name,
        &mut unsafe { simulation_mut(simulation) }.line_force_model,
        wing_index,
        boundaries,
        nr_boundaries,
        values,
        nr_values
    )
}

pub(crate) fn induced_velocities<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T,
    points: *const f64,
    nr_points: usize,
    velocity_out: *mut f64,
) -> i32 {
    if simulation.is_null() || points.is_null() || velocity_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    if nr_points == 0 {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!("{}: no points were given", function_name));

        return -STORMBIRD_ERROR_INVALID_INPUT;
    }

    let rust_points = unsafe { vectors_from_c(points, nr_points) };

    let induced_velocities = unsafe { simulation_ref(simulation) }.induced_velocities(&rust_points);

    write_vectors(&induced_velocities, velocity_out, nr_points)
}

pub(crate) fn set_symmetry_condition<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *mut T,
    condition_string: *const c_char,
) -> i32 {
    if simulation.is_null() || condition_string.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    let condition_str = match unsafe { CStr::from_ptr(condition_string) }.to_str() {
        Ok(s) => s,
        Err(error) => {
            set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
                "{}: the symmetry condition string is not valid UTF-8: {}", function_name, error
            ));

            return -STORMBIRD_ERROR_INVALID_INPUT;
        }
    };

    let condition: SymmetryCondition = match serde_json::from_str(condition_str) {
        Ok(condition) => condition,
        Err(error) => {
            set_last_error(STORMBIRD_ERROR_JSON, format!(
                "{}: failed to read the symmetry condition: {}", function_name, error
            ));

            return -STORMBIRD_ERROR_JSON;
        }
    };

    match unsafe { simulation_mut(simulation) }.set_symmetry_condition(condition) {
        Ok(()) => 0,
        Err(error) => {
            set_last_error(error.code(), format!("{}: {}", function_name, error));

            -error.code()
        }
    }
}

pub(crate) fn symmetry_plane<T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T,
    point_out: *mut f64,
    normal_out: *mut f64,
) -> i32 {
    if simulation.is_null() || point_out.is_null() || normal_out.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return -STORMBIRD_ERROR_NULL_POINTER;
    }

    match unsafe { simulation_ref(simulation) }.symmetry_plane() {
        Some(plane) => {
            write_vectors(&[plane.point()], point_out, 1);
            write_vectors(&[plane.normal()], normal_out, 1);

            1
        },
        None => 0
    }
}

/// Helper for the setters that need one value for each sail, which checks the input and returns
/// it as a slice, or the error code to report.
fn input_values_for_each_sail<'a, T: OpaqueSimulation>(
    function_name: &str,
    simulation: *const T,
    values: *const f64,
    length: usize,
    value_name: &str,
) -> Result<&'a [f64], i32> {
    if simulation.is_null() || values.is_null() {
        set_last_error(STORMBIRD_ERROR_NULL_POINTER, format!("{}: one of the input pointers is null", function_name));

        return Err(-STORMBIRD_ERROR_NULL_POINTER);
    }

    let nr_sails = unsafe { simulation_ref(simulation) }.line_force_model.nr_wings();

    if length != nr_sails {
        set_last_error(STORMBIRD_ERROR_INVALID_INPUT, format!(
            "{}: got {} {}, but the simulation has {} sails",
            function_name,
            length,
            value_name,
            nr_sails
        ));

        return Err(-STORMBIRD_ERROR_INVALID_INPUT);
    }

    Ok(unsafe { std::slice::from_raw_parts(values, length) })
}
