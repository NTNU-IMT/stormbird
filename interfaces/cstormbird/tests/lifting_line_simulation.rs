//! Tests of the C-interface to a lifting line simulation in the dynamic mode, exercising the
//! functions the same way a C caller would. The steady mode is tested in
//! `lifting_line_simulation_steady.rs`.

use std::ffi::{CStr, CString};

use cstormbird::error::*;
use cstormbird::lifting_line::simulation::*;
use cstormbird::results::*;

/// A quasi-steady setup with a single wing, used by most of the tests.
/// No velocity of the reference frame, for the time steps where it is not relevant
static ZERO_REFERENCE_FRAME_VELOCITY: [f64; 3] = [0.0; 3];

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
fn new_simulation(setup: &str) -> *mut LiftingLineSimulationDynamic {
    let setup_string = CString::new(setup).unwrap();

    let simulation = lifting_line_simulation_dynamic_new(setup_string.as_ptr());

    assert!(
        !simulation.is_null(),
        "the setup was rejected: {}",
        last_error_message().unwrap_or_default()
    );

    simulation
}

/// A uniform freestream velocity at every point the simulation needs it.
fn uniform_freestream(simulation: *mut LiftingLineSimulationDynamic, velocity: [f64; 3]) -> Vec<f64> {
    let nr_points = lifting_line_simulation_dynamic_get_number_of_freestream_velocity_points(simulation);

    assert!(nr_points > 0);

    velocity.iter().cycle().take(3 * nr_points as usize).copied().collect()
}

#[test]
fn a_simulation_can_be_built_and_queried() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    assert_eq!(lifting_line_simulation_dynamic_get_number_of_sails(simulation), 1);
    assert_eq!(lifting_line_simulation_dynamic_get_number_of_span_lines(simulation), 8);
    assert_eq!(lifting_line_simulation_dynamic_has_dynamic_wake(simulation), 0);

    // A quasi-steady simulation only needs the freestream velocity at the control points
    assert_eq!(
        lifting_line_simulation_dynamic_get_number_of_freestream_velocity_points(simulation),
        8
    );

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn the_freestream_velocity_points_follow_the_position_of_the_sails() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let nr_points = 8;
    let mut points = vec![0.0; 3 * nr_points];

    assert_eq!(
        lifting_line_simulation_dynamic_get_freestream_velocity_points(
            simulation,
            points.as_mut_ptr(),
            nr_points
        ),
        nr_points as i32
    );

    // The wing starts at the origin, so every control point is on the z-axis
    assert!(points[0].abs() < 1e-12);
    assert!(points[1].abs() < 1e-12);
    assert!(points[2] > 0.0);

    let translation = [100.0, 0.0, 0.0];
    let rotation = [0.0; 3];

    // The pose is applied when the motion is set, before the next time step
    assert_eq!(
        set_static_pose(simulation, translation, rotation),
        0
    );

    let mut moved_points = vec![0.0; 3 * nr_points];

    lifting_line_simulation_dynamic_get_freestream_velocity_points(
        simulation,
        moved_points.as_mut_ptr(),
        nr_points
    );

    for i in 0..nr_points {
        assert!((moved_points[3 * i] - points[3 * i] - 100.0).abs() < 1e-9);
    }

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn a_time_step_produces_forces_on_the_sail() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    // The wing is rotated relative to the flow, so it should produce a side force
    let angles = [10.0_f64.to_radians()];

    assert_eq!(
        lifting_line_simulation_dynamic_set_local_wing_angles(simulation, angles.as_ptr(), angles.len()),
        0
    );

    let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);

    let result = lifting_line_simulation_dynamic_do_step(
        simulation,
        0.0,
        1.0,
        freestream.as_ptr(),
        freestream.len() / 3,
        ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
    );

    assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

    assert_eq!(simulation_result_nr_of_wings(result), 1);
    assert!((simulation_result_time(result) - 0.0).abs() < 1e-12);

    let mut single_sail_results = [SingleSailResult::default(); 1];

    assert_eq!(
        simulation_result_as_simplified(result, single_sail_results.as_mut_ptr(), 1),
        1
    );

    let force = single_sail_results[0].force;

    // A lifting wing in a flow along the x-axis gives a force in the y-direction
    assert!(force[1].abs() > 1.0, "the side force was {}", force[1]);

    let mut total_force = [0.0; 3];

    assert_eq!(simulation_result_integrated_forces_sum(result, total_force.as_mut_ptr()), 0);

    // With a single sail the total equals the force on that sail
    for i in 0..3 {
        assert!((total_force[i] - force[i]).abs() < 1e-9);
    }

    simulation_result_drop(result);
    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn the_wing_angle_changes_the_forces() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);
    let nr_points = freestream.len() / 3;

    let side_force_at_angle = |angle: f64| {
        let angles = [angle];

        lifting_line_simulation_dynamic_set_local_wing_angles(simulation, angles.as_ptr(), 1);

        let result = lifting_line_simulation_dynamic_do_step(
            simulation,
            0.0,
            1.0,
            freestream.as_ptr(),
            nr_points,
            ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
        );

        assert!(!result.is_null());

        let mut force = [0.0; 3];
        simulation_result_integrated_forces_sum(result, force.as_mut_ptr());

        simulation_result_drop(result);

        force[1]
    };

    let small_angle_force = side_force_at_angle(5.0_f64.to_radians());
    let large_angle_force = side_force_at_angle(10.0_f64.to_radians());

    assert!(
        large_angle_force.abs() > small_angle_force.abs(),
        "a larger angle should give a larger side force, but got {} and {}",
        small_angle_force,
        large_angle_force
    );

    // The angle that was set can be read back
    let mut angles_out = [0.0; 1];

    assert_eq!(
        lifting_line_simulation_dynamic_local_wing_angles(simulation, angles_out.as_mut_ptr(), 1),
        1
    );

    assert!((angles_out[0] - 10.0_f64.to_radians()).abs() < 1e-12);

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn the_velocity_of_the_sails_is_felt_as_a_change_in_the_inflow() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let angles = [10.0_f64.to_radians()];
    lifting_line_simulation_dynamic_set_local_wing_angles(simulation, angles.as_ptr(), 1);

    let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);
    let nr_points = freestream.len() / 3;

    let result = lifting_line_simulation_dynamic_do_step(
        simulation,
        0.0,
        1.0,
        freestream.as_ptr(),
        nr_points,
        ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
    );

    let mut force_without_motion = [0.0; 3];
    simulation_result_integrated_forces_sum(result, force_without_motion.as_mut_ptr());
    simulation_result_drop(result);

    // Moving the sail along the flow direction reduces the felt velocity
    let velocity = [5.0, 0.0, 0.0];
    let zero = [0.0; 3];

    assert_eq!(
        lifting_line_simulation_dynamic_set_motion(
            simulation,
            zero.as_ptr(),
            zero.as_ptr(),
            STORMBIRD_BODY_VELOCITY_GIVEN,
            velocity.as_ptr(),
            zero.as_ptr(),
            false,
        ),
        0
    );

    let result = lifting_line_simulation_dynamic_do_step(
        simulation,
        1.0,
        1.0,
        freestream.as_ptr(),
        nr_points,
        ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
    );

    let mut force_with_motion = [0.0; 3];
    simulation_result_integrated_forces_sum(result, force_with_motion.as_mut_ptr());
    simulation_result_drop(result);

    assert!(
        force_with_motion[1].abs() < force_without_motion[1].abs(),
        "moving with the flow should reduce the force, but got {} and {}",
        force_without_motion[1],
        force_with_motion[1]
    );

    lifting_line_simulation_dynamic_drop(simulation);
}

/// The total force on a new simulation, with a heading of 90 degrees, and the given motion
/// velocities, set with the given coordinate system for the input.
fn force_with_heading_and_motion_velocity(
    linear_velocity: [f64; 3],
    angular_velocity: [f64; 3],
    in_body_fixed_frame: bool,
) -> [f64; 3] {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let translation = [0.0; 3];
    let rotation = [0.0, 0.0, 90.0_f64.to_radians()];

    // A body fixed velocity is converted with the rotation given in the same call
    assert_eq!(
        lifting_line_simulation_dynamic_set_motion(
            simulation,
            translation.as_ptr(),
            rotation.as_ptr(),
            STORMBIRD_BODY_VELOCITY_GIVEN,
            linear_velocity.as_ptr(),
            angular_velocity.as_ptr(),
            in_body_fixed_frame,
        ),
        0
    );

    let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);
    let nr_points = freestream.len() / 3;

    let result = lifting_line_simulation_dynamic_do_step(
        simulation, 0.0, 1.0, freestream.as_ptr(), nr_points,
        ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
    );

    assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

    let mut force = [0.0; 3];
    simulation_result_integrated_forces_sum(result, force.as_mut_ptr());

    simulation_result_drop(result);
    lifting_line_simulation_dynamic_drop(simulation);

    force
}

#[test]
/// With a heading of 90 degrees, the x-axis of the body points along the world y-axis, and the
/// y-axis of the body points along the negative world x-axis. A body fixed velocity must
/// therefore give the same forces as the corresponding world-frame velocity, and different forces
/// from the same numbers used as a world-frame velocity.
fn body_fixed_motion_velocities_are_converted_to_the_world_frame() {
    let difference = |a: [f64; 3], b: [f64; 3]| {
        ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
    };

    let length = |a: [f64; 3]| (a[0].powi(2) + a[1].powi(2) + a[2].powi(2)).sqrt();

    // Surge and roll rate in the body fixed coordinate system, e.g., (u, v, w) and (p, q, r)
    let body_fixed = force_with_heading_and_motion_velocity([3.0, 0.0, 0.0], [0.1, 0.0, 0.0], true);

    // The same motion in the world frame
    let world = force_with_heading_and_motion_velocity([0.0, 3.0, 0.0], [0.0, 0.1, 0.0], false);

    // The same numbers, but interpreted as world-frame velocities
    let wrong_frame = force_with_heading_and_motion_velocity([3.0, 0.0, 0.0], [0.1, 0.0, 0.0], false);

    assert!(
        difference(body_fixed, world) < 1e-9 * length(world),
        "body fixed input {:?} should equal world-frame input {:?}", body_fixed, world
    );

    assert!(
        difference(body_fixed, wrong_frame) > 1e-2 * length(world),
        "the coordinate system of the input should matter: {:?} and {:?}", body_fixed, wrong_frame
    );
}

#[test]
/// Null pointers to the getters and the motion setters return the negative of the null pointer
/// error code, as documented, and store the error with the name of the function.
fn null_pointers_return_the_null_pointer_error_code() {
    let null = std::ptr::null_mut();

    let getters: [(&str, extern "C" fn(*mut LiftingLineSimulationDynamic) -> i32); 4] = [
        ("lifting_line_simulation_dynamic_get_number_of_sails", lifting_line_simulation_dynamic_get_number_of_sails),
        ("lifting_line_simulation_dynamic_get_number_of_span_lines", lifting_line_simulation_dynamic_get_number_of_span_lines),
        (
            "lifting_line_simulation_dynamic_get_number_of_freestream_velocity_points",
            lifting_line_simulation_dynamic_get_number_of_freestream_velocity_points
        ),
        ("lifting_line_simulation_dynamic_has_dynamic_wake", lifting_line_simulation_dynamic_has_dynamic_wake),
    ];

    for (name, getter) in getters {
        stormbird_clear_last_error();

        assert_eq!(getter(null), -STORMBIRD_ERROR_NULL_POINTER, "{}", name);
        assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_NULL_POINTER, "{}", name);

        let message = last_error_message().expect("a failed call should store a message");
        assert!(message.contains(name), "message was: {}", message);
    }

    // The motion setter, with a null simulation and with a null vector
    let simulation = new_simulation(QUASI_STEADY_SETUP);
    let vector = [0.0; 3];
    let null_vector = std::ptr::null();

    let calls: [(&str, *mut LiftingLineSimulationDynamic, [*const f64; 4], i32); 4] = [
        ("null simulation", null, [vector.as_ptr(); 4], STORMBIRD_BODY_VELOCITY_STATIC),
        (
            "null translation",
            simulation,
            [null_vector, vector.as_ptr(), null_vector, null_vector],
            STORMBIRD_BODY_VELOCITY_STATIC
        ),
        (
            "null rotation",
            simulation,
            [vector.as_ptr(), null_vector, null_vector, null_vector],
            STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE
        ),
        (
            "null given velocity",
            simulation,
            [vector.as_ptr(), vector.as_ptr(), vector.as_ptr(), null_vector],
            STORMBIRD_BODY_VELOCITY_GIVEN
        ),
    ];

    for (description, simulation_pointer, [translation, rotation, linear, angular], velocity_type) in calls {
        stormbird_clear_last_error();

        let result = lifting_line_simulation_dynamic_set_motion(
            simulation_pointer,
            translation,
            rotation,
            velocity_type,
            linear,
            angular,
            false,
        );

        assert_eq!(result, -STORMBIRD_ERROR_NULL_POINTER, "{}", description);
        assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_NULL_POINTER, "{}", description);

        let message = last_error_message().expect("a failed call should store a message");
        assert!(message.contains("lifting_line_simulation_dynamic_set_motion"), "message was: {}", message);
    }

    lifting_line_simulation_dynamic_drop(simulation);
}

/// Sets a pose with no velocity relative to the reference frame
fn set_static_pose(
    simulation: *mut LiftingLineSimulationDynamic,
    translation: [f64; 3],
    rotation: [f64; 3],
) -> i32 {
    lifting_line_simulation_dynamic_set_motion(
        simulation,
        translation.as_ptr(),
        rotation.as_ptr(),
        STORMBIRD_BODY_VELOCITY_STATIC,
        std::ptr::null(),
        std::ptr::null(),
        false,
    )
}

#[test]
/// Inputs that do not fit the velocity type, and an unknown velocity type, are invalid input
fn invalid_motion_input_is_reported() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);
    let vector = [0.0; 3];

    // Velocities given with a velocity type that does not use them
    stormbird_clear_last_error();

    let result = lifting_line_simulation_dynamic_set_motion(
        simulation,
        vector.as_ptr(),
        vector.as_ptr(),
        STORMBIRD_BODY_VELOCITY_FINITE_DIFFERENCE,
        vector.as_ptr(),
        vector.as_ptr(),
        false,
    );

    assert_eq!(result, -STORMBIRD_ERROR_INVALID_INPUT);
    assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_INVALID_INPUT);

    // An unknown velocity type
    stormbird_clear_last_error();

    let result = lifting_line_simulation_dynamic_set_motion(
        simulation,
        vector.as_ptr(),
        vector.as_ptr(),
        3,
        std::ptr::null(),
        std::ptr::null(),
        false,
    );

    assert_eq!(result, -STORMBIRD_ERROR_INVALID_INPUT);

    // A valid call still works afterwards
    assert_eq!(set_static_pose(simulation, [1.0, 0.0, 0.0], [0.0; 3]), 0);

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
/// A reference frame velocity moves the sails relative to the ground, but the sails feel it as a
/// change in the inflow only through the motion of the sails. With `Static`, the sails move with
/// the reference frame, so a reference frame velocity along the flow should reduce the force, in
/// the same way as a given velocity of the sails.
fn reference_frame_velocity_is_felt_by_the_sails() {
    let force_with = |reference_frame_velocity: [f64; 3], given_velocity: Option<[f64; 3]>| {
        let simulation = new_simulation(QUASI_STEADY_SETUP);

        let angles = [10.0_f64.to_radians()];
        lifting_line_simulation_dynamic_set_local_wing_angles(simulation, angles.as_ptr(), 1);

        let zero = [0.0; 3];

        let (velocity_type, linear, angular) = match &given_velocity {
            Some(velocity) => (STORMBIRD_BODY_VELOCITY_GIVEN, velocity.as_ptr(), zero.as_ptr()),
            None => (STORMBIRD_BODY_VELOCITY_STATIC, std::ptr::null(), std::ptr::null()),
        };

        assert_eq!(
            lifting_line_simulation_dynamic_set_motion(
                simulation,
                zero.as_ptr(),
                zero.as_ptr(),
                velocity_type,
                linear,
                angular,
                false,
            ),
            0,
            "{}", last_error_message().unwrap_or_default()
        );

        let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);
        let nr_points = freestream.len() / 3;

        let result = lifting_line_simulation_dynamic_do_step(
            simulation, 0.0, 1.0, freestream.as_ptr(), nr_points, reference_frame_velocity.as_ptr()
        );

        assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

        let mut force = [0.0; 3];
        simulation_result_integrated_forces_sum(result, force.as_mut_ptr());

        simulation_result_drop(result);
        lifting_line_simulation_dynamic_drop(simulation);

        force
    };

    let with_reference_frame = force_with([5.0, 0.0, 0.0], None);
    let with_given_velocity = force_with([0.0; 3], Some([5.0, 0.0, 0.0]));
    let without_motion = force_with([0.0; 3], None);

    for i in 0..3 {
        assert!(
            (with_reference_frame[i] - with_given_velocity[i]).abs() < 1e-9 * (1.0 + with_given_velocity[i].abs()),
            "reference frame velocity {:?} and given velocity {:?}", with_reference_frame, with_given_velocity
        );
    }

    assert!(with_reference_frame[1].abs() < without_motion[1].abs());
}

#[test]
fn a_wrong_number_of_freestream_velocity_points_is_reported() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    stormbird_clear_last_error();

    let too_few = vec![0.0; 3 * 4];

    let result = lifting_line_simulation_dynamic_do_step(
        simulation, 0.0, 1.0, too_few.as_ptr(), 4, ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
    );

    assert!(result.is_null());

    let message = last_error_message().expect("a failed call should store a message");

    assert!(message.contains("4 points"), "message was: {}", message);
    assert!(message.contains("8 points"), "message was: {}", message);

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
/// The reference frame velocity is required in every time step, so a null pointer is an error
fn a_null_reference_frame_velocity_is_reported() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);

    stormbird_clear_last_error();

    let result = lifting_line_simulation_dynamic_do_step(
        simulation, 0.0, 1.0, freestream.as_ptr(), freestream.len() / 3, std::ptr::null()
    );

    assert!(result.is_null());
    assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_NULL_POINTER);

    let message = last_error_message().expect("a failed call should store a message");

    assert!(message.contains("reference frame velocity"), "message was: {}", message);

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn a_wrong_number_of_wing_angles_is_reported() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    stormbird_clear_last_error();

    let too_many = [0.1, 0.2];

    assert_eq!(
        lifting_line_simulation_dynamic_set_local_wing_angles(
            simulation,
            too_many.as_ptr(),
            too_many.len()
        ),
        -STORMBIRD_ERROR_INVALID_INPUT
    );

    let message = last_error_message().expect("a failed call should store a message");

    assert!(message.contains("2 angles"), "message was: {}", message);
    assert!(message.contains("1 sails"), "message was: {}", message);

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn induced_velocities_are_available_for_a_quasi_steady_wake() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let angles = [10.0_f64.to_radians()];

    assert_eq!(
        lifting_line_simulation_dynamic_set_local_wing_angles(simulation, angles.as_ptr(), angles.len()),
        0
    );

    // The chord vectors in the setup point along the negative x-axis, so the flow must go in the
    // same direction for the wing to have attached flow and a circulation
    let freestream = uniform_freestream(simulation, [-10.0, 0.0, 0.0]);

    let result = lifting_line_simulation_dynamic_do_step(
        simulation,
        0.0,
        1.0,
        freestream.as_ptr(),
        freestream.len() / 3,
        ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
    );

    assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

    simulation_result_drop(result);

    // A point next to the middle of the wing, where the bound vortex induces a velocity
    let points = [1.0, 0.0, 10.0];
    let mut velocity_out = [0.0; 3];

    assert_eq!(
        lifting_line_simulation_dynamic_induced_velocities(
            simulation,
            points.as_ptr(),
            1,
            velocity_out.as_mut_ptr()
        ),
        1,
        "{}",
        last_error_message().unwrap_or_default()
    );

    assert!(velocity_out.iter().all(|value| value.is_finite()));
    assert!(velocity_out.iter().any(|value| value.abs() > 0.0));

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn a_dynamic_simulation_needs_the_freestream_velocity_in_the_wake_as_well() {
    let setup = QUASI_STEADY_SETUP.replace(
        r#""simulation_settings": {"QuasiSteady": {}}"#,
        r#""simulation_settings": {"Dynamic": {"wake": {"nr_panels_per_line_element": 4}}}"#
    );

    let simulation = new_simulation(&setup);

    assert_eq!(lifting_line_simulation_dynamic_has_dynamic_wake(simulation), 1);

    // The wake points come in addition to the control points
    let nr_points = lifting_line_simulation_dynamic_get_number_of_freestream_velocity_points(simulation);

    assert!(nr_points > 8, "the dynamic wake should add points, but got {}", nr_points);

    let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);

    let result = lifting_line_simulation_dynamic_do_step(
        simulation,
        0.0,
        1.0,
        freestream.as_ptr(),
        nr_points as usize,
        ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
    );

    assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

    simulation_result_drop(result);

    // The induced velocities are available with a dynamic wake
    let points = [50.0, 0.0, 10.0];
    let mut velocity_out = [0.0; 3];

    assert_eq!(
        lifting_line_simulation_dynamic_induced_velocities(
            simulation,
            points.as_ptr(),
            1,
            velocity_out.as_mut_ptr()
        ),
        1
    );

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn the_internal_state_can_be_set_and_read() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let internal_state = [0.7];

    assert_eq!(
        lifting_line_simulation_dynamic_set_internal_state(
            simulation,
            internal_state.as_ptr(),
            internal_state.len()
        ),
        0,
        "{}",
        last_error_message().unwrap_or_default()
    );

    let mut internal_state_out = [0.0; 1];

    assert_eq!(
        lifting_line_simulation_dynamic_internal_state(
            simulation,
            internal_state_out.as_mut_ptr(),
            internal_state_out.len()
        ),
        1
    );

    assert_eq!(internal_state_out[0], 0.7);

    // The number of values must match the number of sails
    let too_many = [0.7, 0.3];

    assert_eq!(
        lifting_line_simulation_dynamic_set_internal_state(simulation, too_many.as_ptr(), too_many.len()),
        -STORMBIRD_ERROR_INVALID_INPUT
    );

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
fn span_varying_internal_states_can_be_set() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let locations = [-0.5, 0.5];
    let values = [0.2, 0.6];

    assert_eq!(
        lifting_line_simulation_dynamic_set_internal_state_linear(
            simulation, 0, locations.as_ptr(), values.as_ptr(), 2
        ),
        0,
        "{}",
        last_error_message().unwrap_or_default()
    );

    let mut internal_state_out = [0.0; 1];

    assert_eq!(
        lifting_line_simulation_dynamic_internal_state(simulation, internal_state_out.as_mut_ptr(), 1),
        1
    );

    // The representative value is the mean over the span
    assert!((internal_state_out[0] - 0.4).abs() < 1e-12);

    let boundaries = [-0.5, 0.0, 0.5];
    let zone_values = [0.1, 0.3];

    assert_eq!(
        lifting_line_simulation_dynamic_set_internal_state_piecewise_constant(
            simulation, 0, boundaries.as_ptr(), 3, zone_values.as_ptr(), 2
        ),
        0
    );

    // A wing index that is out of range is reported
    stormbird_clear_last_error();

    assert_eq!(
        lifting_line_simulation_dynamic_set_internal_state_piecewise_constant(
            simulation, 1, boundaries.as_ptr(), 3, zone_values.as_ptr(), 2
        ),
        -STORMBIRD_ERROR_INVALID_INPUT
    );

    assert!(last_error_message().unwrap().contains("out of range"));

    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
/// The results are in the body frame, and `simulation_result_to_world` converts them to the world
/// frame: forces rotated with the pose, and moments moved to the world origin. With a heading of 90
/// degrees, the body x-axis points along the world y-axis. The converted result is marked as being
/// in the world frame, and is not converted again.
fn results_are_converted_to_the_world_frame() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let translation = [3.0, -2.0, 1.0];
    let rotation = [0.0, 0.0, 90.0_f64.to_radians()];

    assert_eq!(
        lifting_line_simulation_dynamic_set_motion(
            simulation,
            translation.as_ptr(),
            rotation.as_ptr(),
            STORMBIRD_BODY_VELOCITY_STATIC,
            std::ptr::null(),
            std::ptr::null(),
            true,
        ),
        0
    );

    // Wind mainly along the body x-axis, i.e., the world y-axis, with an angle of attack
    let freestream = uniform_freestream(simulation, [-1.5, 10.0, 0.0]);
    let nr_points = freestream.len() / 3;

    let result = lifting_line_simulation_dynamic_do_step(
        simulation, 0.0, 1.0, freestream.as_ptr(), nr_points,
        ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
    );

    assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

    let world_result = simulation_result_to_world(result);

    assert!(!world_result.is_null());

    let read = |result: *const SimulationResult| {
        let mut force = [0.0; 3];
        let mut moment = [0.0; 3];

        assert_eq!(simulation_result_integrated_forces_sum(result, force.as_mut_ptr()), 0);
        assert_eq!(simulation_result_integrated_moments_sum(result, moment.as_mut_ptr()), 0);

        (force, moment)
    };

    let (body_force, body_moment) = read(result);
    let (world_force, world_moment) = read(world_result);

    // Rotation of 90 degrees around the z-axis
    let rotate = |v: [f64; 3]| [-v[1], v[0], v[2]];
    let cross = |a: [f64; 3], b: [f64; 3]| [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];

    let expected_force = rotate(body_force);
    let rotated_moment = rotate(body_moment);
    let moment_from_translation = cross(translation, expected_force);

    let scale = body_force.iter().map(|v| v.abs()).fold(1.0, f64::max);

    for i in 0..3 {
        assert!(
            (world_force[i] - expected_force[i]).abs() < 1e-9 * scale,
            "force: {:?}, expected {:?}", world_force, expected_force
        );

        let expected_moment = rotated_moment[i] + moment_from_translation[i];

        assert!(
            (world_moment[i] - expected_moment).abs() < 1e-9 * scale * 30.0,
            "moment: {:?}, body moment {:?}", world_moment, body_moment
        );
    }

    // The lift is mainly normal to the wind, i.e., along the body y-axis, which is the world
    // x-axis, so the conversion is not trivial
    assert!(body_force[1].abs() > 1.0, "{:?}", body_force);
    assert!(world_force[0].abs() > 1.0, "{:?}", world_force);

    // The frame is stored in the result, and a result in the world frame is not converted again
    assert_eq!(simulation_result_frame(result), STORMBIRD_RESULT_FRAME_BODY);
    assert_eq!(simulation_result_frame(world_result), STORMBIRD_RESULT_FRAME_WORLD);

    let world_twice = simulation_result_to_world(world_result);

    assert_eq!(simulation_result_frame(world_twice), STORMBIRD_RESULT_FRAME_WORLD);
    assert_eq!(read(world_twice), (world_force, world_moment));

    simulation_result_drop(world_twice);

    // A null pointer gives a null result
    assert!(simulation_result_to_world(std::ptr::null()).is_null());
    assert_eq!(simulation_result_frame(std::ptr::null()), -STORMBIRD_ERROR_NULL_POINTER);

    simulation_result_drop(world_result);
    simulation_result_drop(result);
    lifting_line_simulation_dynamic_drop(simulation);
}

#[test]
/// After a restart, the next time step starts the wake and the flow history again, so that a
/// simulation at a fixed pose repeats the forces of the first time step.
fn a_restart_repeats_the_first_time_step() {
    let setup = QUASI_STEADY_SETUP.replace(
        r#""simulation_settings": {"QuasiSteady": {}}"#,
        r#""simulation_settings": {"Dynamic": {"wake": {"nr_panels_per_line_element": 4}}}"#
    );

    let simulation = new_simulation(&setup);

    let angles = [10.0_f64.to_radians()];
    lifting_line_simulation_dynamic_set_local_wing_angles(simulation, angles.as_ptr(), 1);

    let step = |time: f64| {
        let freestream = uniform_freestream(simulation, [-10.0, 0.0, 0.0]);

        let result = lifting_line_simulation_dynamic_do_step(
            simulation, time, 0.1, freestream.as_ptr(), freestream.len() / 3,
            ZERO_REFERENCE_FRAME_VELOCITY.as_ptr()
        );

        assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

        let mut force = [0.0; 3];
        simulation_result_integrated_forces_sum(result, force.as_mut_ptr());
        simulation_result_drop(result);

        force
    };

    let first = step(0.0);

    let mut later = first;

    for i in 1..5 {
        later = step(0.1 * i as f64);
    }

    assert_ne!(first, later, "the wake should change the forces over time");

    assert_eq!(lifting_line_simulation_dynamic_restart(simulation), 0);

    let after_restart = step(0.5);

    for i in 0..3 {
        assert!(
            (after_restart[i] - first[i]).abs() < 1e-9 * (1.0 + first[i].abs()),
            "after restart {:?}, first step {:?}", after_restart, first
        );
    }

    // A null pointer is reported
    assert_eq!(
        lifting_line_simulation_dynamic_restart(std::ptr::null_mut()),
        -STORMBIRD_ERROR_NULL_POINTER
    );

    lifting_line_simulation_dynamic_drop(simulation);
}

/// The motion in the result is the motion given to `set_motion`, and the accessors check their
/// pointers.
#[test]
fn result_contains_the_applied_motion() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    let yaw: f64 = 0.3;
    let translation = [1.0, 2.0, 3.0];
    let rotation = [0.0, 0.0, yaw];
    let linear_velocity = [1.0, 0.0, 0.0];
    let angular_velocity = [0.0, 0.0, 0.1];
    let reference_frame_velocity = [0.5, 0.0, 0.0];

    assert_eq!(
        lifting_line_simulation_dynamic_set_motion(
            simulation,
            translation.as_ptr(),
            rotation.as_ptr(),
            STORMBIRD_BODY_VELOCITY_GIVEN,
            linear_velocity.as_ptr(),
            angular_velocity.as_ptr(),
            true,
        ),
        0
    );

    let freestream = uniform_freestream(simulation, [10.0, 0.0, 0.0]);
    let nr_points = freestream.len() / 3;

    let result = lifting_line_simulation_dynamic_do_step(
        simulation, 0.7, 0.1, freestream.as_ptr(), nr_points, reference_frame_velocity.as_ptr()
    );

    assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());

    let assert_close = |name: &str, actual: &[f64], expected: &[f64]| {
        for (a, e) in actual.iter().zip(expected) {
            assert!((a - e).abs() < 1e-12, "{}: got {:?}, expected {:?}", name, actual, expected);
        }
    };

    let mut values = [0.0; 3];

    assert_eq!(simulation_result_motion_translation(result, values.as_mut_ptr()), 0);
    assert_close("translation", &values, &translation);

    let mut quaternion = [0.0; 4];
    assert_eq!(simulation_result_motion_rotation(result, quaternion.as_mut_ptr()), 0);
    assert_close(
        "rotation", &quaternion, &[(0.5 * yaw).cos(), 0.0, 0.0, (0.5 * yaw).sin()]
    );

    assert_eq!(simulation_result_motion_euler_angles(result, values.as_mut_ptr()), 0);
    assert_close("euler angles", &values, &rotation);

    assert_eq!(simulation_result_motion_velocity_linear(result, values.as_mut_ptr()), 0);
    assert_close("linear velocity", &values, &linear_velocity);

    assert_eq!(simulation_result_motion_velocity_angular(result, values.as_mut_ptr()), 0);
    assert_close("angular velocity", &values, &angular_velocity);

    assert_eq!(simulation_result_motion_reference_frame_velocity(result, values.as_mut_ptr()), 0);
    assert_close("reference frame velocity", &values, &reference_frame_velocity);

    // The first step starts from the identity pose, so the residuals are not zero. They are only
    // checked to be finite here.
    assert_eq!(simulation_result_motion_consistency_residual_linear(result, values.as_mut_ptr()), 0);
    assert!(values.iter().all(|v| v.is_finite()));

    assert_eq!(simulation_result_motion_consistency_residual_angular(result, values.as_mut_ptr()), 0);
    assert!(values.iter().all(|v| v.is_finite()));

    let mut rates = [f64::NAN; 2];
    assert_eq!(simulation_result_motion_wing_angle_rates(result, rates.as_mut_ptr(), 2), 1);
    assert_eq!(rates[0], 0.0);

    assert_eq!(
        simulation_result_motion_translation(std::ptr::null(), values.as_mut_ptr()),
        -STORMBIRD_ERROR_NULL_POINTER
    );
    assert_eq!(
        simulation_result_motion_rotation(result, std::ptr::null_mut()),
        -STORMBIRD_ERROR_NULL_POINTER
    );
    assert_eq!(
        simulation_result_motion_wing_angle_rates(result, rates.as_mut_ptr(), 0),
        -STORMBIRD_ERROR_INVALID_INPUT
    );

    simulation_result_drop(result);
    lifting_line_simulation_dynamic_drop(simulation);
}

/// Sets the symmetry condition from a JSON string, and returns the return code
fn set_symmetry_condition(simulation: *mut LiftingLineSimulationDynamic, condition: &str) -> i32 {
    let condition_string = CString::new(condition).unwrap();

    lifting_line_simulation_dynamic_set_symmetry_condition(simulation, condition_string.as_ptr())
}

#[test]
fn the_symmetry_plane_follows_the_body_and_invalid_conditions_are_reported() {
    let simulation = new_simulation(QUASI_STEADY_SETUP);

    // A plane in the body frame, at the base of the wing, follows the pose
    assert_eq!(
        set_symmetry_condition(
            simulation,
            r#"{"Plane": {"point": {"x": 0.0, "y": 0.0, "z": 0.0}, "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "frame": "Body"}}"#
        ),
        0
    );

    assert_eq!(set_static_pose(simulation, [0.0, 0.0, 3.0], [0.0; 3]), 0);

    let freestream = uniform_freestream(simulation, [8.0, 2.0, 0.0]);
    let result = lifting_line_simulation_dynamic_do_step(simulation, 0.0, 0.1, freestream.as_ptr(), freestream.len() / 3, ZERO_REFERENCE_FRAME_VELOCITY.as_ptr());
    assert!(!result.is_null(), "{}", last_error_message().unwrap_or_default());
    simulation_result_drop(result);

    let mut point = [f64::NAN; 3];
    let mut normal = [f64::NAN; 3];

    assert_eq!(
        lifting_line_simulation_dynamic_symmetry_plane(simulation, point.as_mut_ptr(), normal.as_mut_ptr()),
        1
    );
    assert!((point[2] - 3.0).abs() < 1e-12, "{point:?}");

    // Not valid JSON for a symmetry condition
    assert_eq!(set_symmetry_condition(simulation, "Z"), -STORMBIRD_ERROR_JSON);
    assert_eq!(stormbird_last_error_code(), STORMBIRD_ERROR_JSON);

    // A zero normal
    assert_eq!(
        set_symmetry_condition(
            simulation,
            r#"{"Plane": {"point": {"x": 0.0, "y": 0.0, "z": 0.0}, "normal": {"x": 0.0, "y": 0.0, "z": 0.0}}}"#
        ),
        -STORMBIRD_ERROR_INVALID_INPUT
    );
    assert!(last_error_message().unwrap_or_default().contains("normal"));

    // The old plane is kept
    assert_eq!(
        lifting_line_simulation_dynamic_symmetry_plane(simulation, point.as_mut_ptr(), normal.as_mut_ptr()),
        1
    );
    assert!((point[2] - 3.0).abs() < 1e-12, "{point:?}");

    // Null pointers
    assert_eq!(
        lifting_line_simulation_dynamic_set_symmetry_condition(simulation, std::ptr::null()),
        -STORMBIRD_ERROR_NULL_POINTER
    );
    assert_eq!(
        lifting_line_simulation_dynamic_symmetry_plane(std::ptr::null_mut(), point.as_mut_ptr(), normal.as_mut_ptr()),
        -STORMBIRD_ERROR_NULL_POINTER
    );

    lifting_line_simulation_dynamic_drop(simulation);
}
