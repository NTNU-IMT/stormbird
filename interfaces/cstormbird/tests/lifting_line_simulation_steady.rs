//! Tests of the C-interface to a lifting line simulation in the steady mode, exercising the
//! functions the same way a C caller would. The functions that are shared with the dynamic mode
//! are tested in more detail in `lifting_line_simulation.rs`.

use std::ffi::{CStr, CString};

use cstormbird::error::*;
use cstormbird::lifting_line::simulation::*;
use cstormbird::results::*;

/// A quasi-steady setup with a single wing
const QUASI_STEADY_SETUP: &str = r#"{
    "line_force_model": {
        "wing_builders": [
            {
                "section_points": [
                    {"x": 0.0, "y": 0.0, "z": 0.0},
                    {"x": 0.0, "y": 0.0, "z": 20.0}
                ],
                "chord_vectors": [
                    {"x": -2.0, "y": 0.0, "z": 0.0},
                    {"x": -2.0, "y": 0.0, "z": 0.0}
                ],
                "section_model": {"SingleElementFoil": {}},
                "non_zero_circulation_at_ends": [false, false]
            }
        ],
        "nr_sections": 8,
        "density": 1.225,
        "local_wing_angles": [0.0]
    },
    "simulation_settings": {"QuasiSteady": {}}
}"#;

/// The last error message, read the same way a C caller would.
fn last_error_message() -> Option<String> {
    let message = stormbird_last_error_message();

    if message.is_null() {
        return None;
    }

    Some(unsafe { CStr::from_ptr(message) }.to_string_lossy().into_owned())
}

/// Builds the simulation used by the tests, and fails the test if the setup is rejected.
fn new_simulation(setup: &str) -> *mut LiftingLineSimulationSteady {
    let setup_string = CString::new(setup).unwrap();

    let simulation = lifting_line_simulation_steady_new(setup_string.as_ptr());

    assert!(
        !simulation.is_null(),
        "the setup was rejected: {}",
        last_error_message().unwrap_or_default()
    );

    simulation
}

/// A uniform freestream velocity at every point the simulation needs it.
fn uniform_freestream(simulation: *mut LiftingLineSimulationSteady, velocity: [f64; 3]) -> Vec<f64> {
    let nr_points = lifting_line_simulation_steady_get_number_of_freestream_velocity_points(simulation);

    assert!(nr_points > 0);

    velocity.iter().cycle().take(3 * nr_points as usize).copied().collect()
}

/// The total force from a steady solution, which fails the test if the solution fails.
fn solve_total_force(
    simulation: *mut LiftingLineSimulationSteady,
    freestream_velocity: [f64; 3],
    reference_frame_velocity: [f64; 3],
) -> [f64; 3] {
    let freestream = uniform_freestream(simulation, freestream_velocity);

    let result = lifting_line_simulation_steady_solve(
        simulation,
        freestream.as_ptr(),
        freestream.len() / 3,
        reference_frame_velocity.as_ptr(),
    );

    assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

    // A steady result has no time
    assert_eq!(simulation_result_time(result), 0.0);

    let mut force = [0.0; 3];

    assert_eq!(simulation_result_integrated_forces_sum(result, force.as_mut_ptr()), 0);

    simulation_result_drop(result);

    force
}

#[test]
fn a_steady_simulation_can_be_built_and_queried() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    assert_eq!(lifting_line_simulation_steady_get_number_of_sails(simulation), 1);
    assert_eq!(lifting_line_simulation_steady_get_number_of_span_lines(simulation), 8);

    // A steady simulation only needs the freestream velocity at the control points
    assert_eq!(lifting_line_simulation_steady_get_number_of_freestream_velocity_points(simulation), 8);

    lifting_line_simulation_steady_drop(simulation);
}

#[test]
/// The dynamic wake is found by time stepping, so it cannot be used in the steady mode
fn a_steady_simulation_with_a_dynamic_wake_is_rejected() {
    let setup = QUASI_STEADY_SETUP.replace(
        r#""simulation_settings": {"QuasiSteady": {}}"#,
        r#""simulation_settings": {"Dynamic": {}}"#
    );

    let setup_string = CString::new(setup).unwrap();

    stormbird_clear_last_error();

    let simulation = lifting_line_simulation_steady_new(setup_string.as_ptr());

    assert!(simulation.is_null());
    assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_INVALID_INPUT);

    let message = last_error_message().expect("a failed call should store a message");

    assert!(message.contains("lifting_line_simulation_steady_new"), "message was: {}", message);
    assert!(message.contains("quasi-steady"), "message was: {}", message);
}

#[test]
fn a_steady_solution_produces_forces_and_is_repeatable() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let angles = [10.0_f64.to_radians()];

    assert_eq!(
        lifting_line_simulation_steady_set_local_wing_angles(simulation, angles.as_ptr(), 1),
        0
    );

    let first = solve_total_force(simulation, [10.0, 0.0, 0.0], [0.0; 3]);
    let second = solve_total_force(simulation, [10.0, 0.0, 0.0], [0.0; 3]);

    // A lifting wing in a flow along the x-axis gives a force in the y-direction
    assert!(first[1].abs() > 1.0, "the side force was {}", first[1]);

    // There is no time history, so the same input gives the same result
    assert_eq!(first, second);

    lifting_line_simulation_steady_drop(simulation);
}

#[test]
/// The sails move with the reference frame, so a reference frame velocity along the flow reduces
/// the felt velocity, and the force
fn the_reference_frame_velocity_is_felt_by_the_sails() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let angles = [10.0_f64.to_radians()];
    lifting_line_simulation_steady_set_local_wing_angles(simulation, angles.as_ptr(), 1);

    let without_motion = solve_total_force(simulation, [10.0, 0.0, 0.0], [0.0; 3]);
    let with_motion = solve_total_force(simulation, [10.0, 0.0, 0.0], [5.0, 0.0, 0.0]);

    assert!(
        with_motion[1].abs() < without_motion[1].abs(),
        "moving with the flow should reduce the force, but got {} and {}",
        without_motion[1],
        with_motion[1]
    );

    // Moving against a still air gives the same felt velocity as the wind alone
    let only_motion = solve_total_force(simulation, [0.0; 3], [-10.0, 0.0, 0.0]);

    for i in 0..3 {
        assert!(
            (only_motion[i] - without_motion[i]).abs() < 1e-9 * (1.0 + without_motion[i].abs()),
            "{:?} and {:?}", only_motion, without_motion
        );
    }

    lifting_line_simulation_steady_drop(simulation);
}

#[test]
fn the_pose_moves_the_freestream_velocity_points() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let nr_points = 8;
    let mut points = vec![0.0; 3 * nr_points];

    assert_eq!(
        lifting_line_simulation_steady_get_freestream_velocity_points(simulation, points.as_mut_ptr(), nr_points),
        nr_points as i32
    );

    let translation = [100.0, 0.0, 0.0];
    let rotation = [0.0; 3];

    assert_eq!(
        lifting_line_simulation_steady_set_pose(simulation, translation.as_ptr(), rotation.as_ptr()),
        0
    );

    let mut moved_points = vec![0.0; 3 * nr_points];

    lifting_line_simulation_steady_get_freestream_velocity_points(simulation, moved_points.as_mut_ptr(), nr_points);

    for i in 0..nr_points {
        assert!((moved_points[3 * i] - points[3 * i] - 100.0).abs() < 1e-9);
    }

    // A null pointer is reported
    stormbird_clear_last_error();

    assert_eq!(
        lifting_line_simulation_steady_set_pose(simulation, std::ptr::null(), rotation.as_ptr()),
        -STORMBIRD_ERROR_NULL_POINTER
    );

    assert!(last_error_message().unwrap().contains("lifting_line_simulation_steady_set_pose"));

    lifting_line_simulation_steady_drop(simulation);
}

#[test]
fn invalid_solve_input_is_reported() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);
    let zero = [0.0; 3];

    // Wrong number of points
    stormbird_clear_last_error();

    let result = lifting_line_simulation_steady_solve(simulation, freestream.as_ptr(), 4, zero.as_ptr());

    assert!(result.is_null());
    assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_INVALID_INPUT);

    let message = last_error_message().unwrap();

    assert!(message.contains("4 points") && message.contains("8 points"), "message was: {}", message);

    // Null reference frame velocity
    stormbird_clear_last_error();

    let result = lifting_line_simulation_steady_solve(simulation, freestream.as_ptr(), 8, std::ptr::null());

    assert!(result.is_null());
    assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_NULL_POINTER);

    // Null simulation
    stormbird_clear_last_error();

    let result = lifting_line_simulation_steady_solve(std::ptr::null_mut(), freestream.as_ptr(), 8, zero.as_ptr());

    assert!(result.is_null());
    assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_NULL_POINTER);

    lifting_line_simulation_steady_drop(simulation);
}

#[test]
fn induced_velocities_are_available_after_a_solution() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let angles = [10.0_f64.to_radians()];
    lifting_line_simulation_steady_set_local_wing_angles(simulation, angles.as_ptr(), 1);

    // The chord vectors in the setup point along the negative x-axis, so the flow must go in the
    // same direction for the wing to have attached flow and a circulation
    solve_total_force(simulation, [-10.0, 0.0, 0.0], [0.0; 3]);

    let points = [1.0, 0.0, 10.0];
    let mut velocity_out = [0.0; 3];

    assert_eq!(
        lifting_line_simulation_steady_induced_velocities(simulation, points.as_ptr(), 1, velocity_out.as_mut_ptr()),
        1,
        "{}",
        last_error_message().unwrap_or_default()
    );

    assert!(velocity_out.iter().all(|value| value.is_finite()));
    assert!(velocity_out.iter().any(|value| value.abs() > 0.0));

    lifting_line_simulation_steady_drop(simulation);
}

#[test]
fn the_internal_state_can_be_set_and_read() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let internal_state = [0.7];

    assert_eq!(lifting_line_simulation_steady_set_internal_state(simulation, internal_state.as_ptr(), 1), 0);

    let mut internal_state_out = [0.0; 1];

    assert_eq!(lifting_line_simulation_steady_internal_state(simulation, internal_state_out.as_mut_ptr(), 1), 1);
    assert_eq!(internal_state_out[0], 0.7);

    let locations = [-0.5, 0.5];
    let values = [0.2, 0.6];

    assert_eq!(
        lifting_line_simulation_steady_set_internal_state_linear(simulation, 0, locations.as_ptr(), values.as_ptr(), 2),
        0
    );

    let boundaries = [-0.5, 0.0, 0.5];
    let zone_values = [0.1, 0.3];

    assert_eq!(
        lifting_line_simulation_steady_set_internal_state_piecewise_constant(
            simulation, 0, boundaries.as_ptr(), 3, zone_values.as_ptr(), 2
        ),
        0
    );

    let mut angles_out = [1.0; 1];

    assert_eq!(lifting_line_simulation_steady_local_wing_angles(simulation, angles_out.as_mut_ptr(), 1), 1);
    assert_eq!(angles_out[0], 0.0);

    lifting_line_simulation_steady_drop(simulation);
}

#[test]
fn null_pointers_return_the_null_pointer_error_code() {
    let null = std::ptr::null_mut();

    let getters: [(&str, extern "C" fn(*mut LiftingLineSimulationSteady) -> i32); 3] = [
        ("lifting_line_simulation_steady_get_number_of_sails", lifting_line_simulation_steady_get_number_of_sails),
        ("lifting_line_simulation_steady_get_number_of_span_lines", lifting_line_simulation_steady_get_number_of_span_lines),
        (
            "lifting_line_simulation_steady_get_number_of_freestream_velocity_points",
            lifting_line_simulation_steady_get_number_of_freestream_velocity_points
        ),
    ];

    for (name, getter) in getters {
        stormbird_clear_last_error();

        assert_eq!(getter(null), -STORMBIRD_ERROR_NULL_POINTER, "{}", name);
        assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_NULL_POINTER, "{}", name);
        assert!(last_error_message().unwrap().contains(name));
    }

    // Dropping a null pointer is allowed
    lifting_line_simulation_steady_drop(null);
}

/// Sets the symmetry condition from a JSON string, and returns the return code
fn set_symmetry_condition(simulation: *mut LiftingLineSimulationSteady, condition: &str) -> i32 {
    let condition_string = CString::new(condition).unwrap();

    lifting_line_simulation_steady_set_symmetry_condition(simulation, condition_string.as_ptr())
}

#[test]
fn the_symmetry_condition_can_be_set_and_removed() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let mut point = [f64::NAN; 3];
    let mut normal = [f64::NAN; 3];

    assert_eq!(
        lifting_line_simulation_steady_symmetry_plane(simulation, point.as_mut_ptr(), normal.as_mut_ptr()),
        0
    );

    // The base of the wing is at z = 0, so a symmetry plane there changes the force
    let force_without_symmetry = solve_total_force(simulation, [8.0, 2.0, 0.0], [0.0; 3]);

    assert_eq!(set_symmetry_condition(simulation, "\"Z\""), 0);

    let force_with_symmetry = solve_total_force(simulation, [8.0, 2.0, 0.0], [0.0; 3]);

    assert!((force_with_symmetry[1] - force_without_symmetry[1]).abs() > 1e-3 * force_without_symmetry[1].abs());

    assert_eq!(
        lifting_line_simulation_steady_symmetry_plane(simulation, point.as_mut_ptr(), normal.as_mut_ptr()),
        1
    );
    assert_eq!(point, [0.0; 3]);
    assert_eq!(normal, [0.0, 0.0, 1.0]);

    // A general plane, with a normal that is not of unit length
    assert_eq!(
        set_symmetry_condition(
            simulation,
            r#"{"Plane": {"point": {"x": 0.0, "y": 0.0, "z": -1.0}, "normal": {"x": 0.0, "y": 0.0, "z": 2.0}}}"#
        ),
        0
    );
    assert_eq!(
        lifting_line_simulation_steady_symmetry_plane(simulation, point.as_mut_ptr(), normal.as_mut_ptr()),
        1
    );
    assert_eq!(point, [0.0, 0.0, -1.0]);
    assert_eq!(normal, [0.0, 0.0, 1.0]);

    // Removing the plane gives the same force as without symmetry
    assert_eq!(set_symmetry_condition(simulation, "\"NoSymmetry\""), 0);

    assert_eq!(solve_total_force(simulation, [8.0, 2.0, 0.0], [0.0; 3]), force_without_symmetry);

    lifting_line_simulation_steady_drop(simulation);
}
