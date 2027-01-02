// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the FMU logic, by calling the FMU functions directly on the struct

use super::*;

use std::f64::consts::PI;
use std::path::{Path, PathBuf};

use serde_json::{json, Value};

use stormbird::lifting_line::simulation_builder::{SimulationBuilder, SimulationSettings};
use stormbird::line_force_model::builder::LineForceModelBuilder;
use stormbird::line_force_model::builder::single_wing::WingBuilder;
use stormbird::section_models::SectionModel;
use stormbird::section_models::foil::Foil;
use stormbird::line_force_model::geometry::WingRotationAxis;
use stormbird::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder;
use stormath::frame::FramePoint;

const TIME_STEP: f64 = 0.1;

/// Lifting line simulation with the given number of sails
fn simulation_builder(nr_sails: usize) -> SimulationBuilder {
    let mut line_force_model = LineForceModelBuilder::new(8);

    for i in 0..nr_sails {
        let x = 20.0 * i as f64;

        line_force_model.add_wing(WingBuilder {
            section_points: vec![
                SpatialVector::new(x, 0.0, 5.0),
                SpatialVector::new(x, 0.0, 35.0),
            ],
            chord_vectors: vec![SpatialVector::new(8.0, 0.0, 0.0); 2],
            section_model: SectionModel::SingleElementFoil(Foil::default()),
            ..Default::default()
        });
    }

    SimulationBuilder::new(line_force_model, SimulationSettings::default())
}

/// Parameters with a sail model without controller and wind environment, which are optional
fn parameters(nr_sails: usize) -> Value {
    json!({
        "sail_model": {
            "lifting_line_simulation": serde_json::to_value(simulation_builder(nr_sails)).unwrap()
        },
        "angles_in_degrees": true,
    })
}

/// Writes the content to a file in a temporary folder that is unique for each test
fn write_file(test_name: &str, content: &str) -> PathBuf {
    let folder = std::env::temp_dir().join("stormbird_lifting_line_dynamic_fmu_tests").join(test_name);

    std::fs::create_dir_all(&folder).unwrap();

    let path = folder.join("parameters.json");

    std::fs::write(&path, content).unwrap();

    path
}

/// Creates the FMU with the parameters file at the given path, and exits the initialization mode
fn initialized_fmu(parameters_path: &Path) -> StormbirdLiftingLineDynamic {
    let mut fmu = StormbirdLiftingLineDynamic {
        parameters_path: parameters_path.to_string_lossy().to_string(),
        wind_velocity: 8.0,
        wind_direction_coming_from: 90.0,
        local_wing_angle_1: 10.0,
        local_wing_angle_2: 10.0,
        ..Default::default()
    };

    fmu.exit_initialization_mode();

    fmu
}

fn run_steps(fmu: &mut StormbirdLiftingLineDynamic, nr_steps: usize) {
    for i in 0..nr_steps {
        fmu.do_step(i as f64 * TIME_STEP, TIME_STEP);
    }
}

fn force_magnitude(fmu: &StormbirdLiftingLineDynamic) -> f64 {
    SpatialVector::new(fmu.force_x, fmu.force_y, fmu.force_z).length()
}

#[test]
fn valid_input_gives_forces_and_no_error() {
    let path = write_file("valid_input", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    assert_eq!(fmu.error_code, error_codes::OK);

    run_steps(&mut fmu, 5);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(force_magnitude(&fmu) > 0.0);
    assert!(fmu.force_sail_2_y.abs() > 0.0);
    assert_eq!(fmu.force_sail_3_y, 0.0);
    assert!(fmu.velocity_measurement_1 > 0.0);
    assert!(fmu.angle_of_attack_measurement_1.abs() > 1.0, "The angle should be in degrees");
}

#[test]
fn missing_parameters_file_gives_io_error() {
    let mut fmu = initialized_fmu(Path::new("this_file_does_not_exist.json"));

    assert_eq!(fmu.error_code, 1);

    run_steps(&mut fmu, 2);

    assert_eq!(fmu.error_code, 1);
    assert_eq!(force_magnitude(&fmu), 0.0);
}

#[test]
fn invalid_json_gives_parse_error() {
    let path = write_file("invalid_json", "{ this is not json");

    assert_eq!(initialized_fmu(&path).error_code, 2);

    let mut unknown_field = parameters(2);
    unknown_field["unknown_field"] = json!(1.0);

    let path = write_file("unknown_field", &unknown_field.to_string());

    assert_eq!(initialized_fmu(&path).error_code, 2);
}

#[test]
fn invalid_model_gives_invalid_input_error() {
    let mut invalid = parameters(2);

    invalid["sail_model"]["lifting_line_simulation"]["line_force_model"]["wing_builders"][0]
        ["section_points"] = json!([{"x": 0.0, "y": 0.0, "z": 0.0}]);

    let path = write_file("invalid_model", &invalid.to_string());

    assert_eq!(initialized_fmu(&path).error_code, 3);
}

#[test]
fn too_many_sails_gives_an_error() {
    let path = write_file("too_many_sails", &parameters(MAX_NR_SAILS + 1).to_string());

    assert_eq!(initialized_fmu(&path).error_code, error_codes::TOO_MANY_SAILS);
}

#[test]
fn step_without_initialization_gives_an_error() {
    let mut fmu = StormbirdLiftingLineDynamic::default();

    fmu.do_step(0.0, TIME_STEP);

    assert_eq!(fmu.error_code, error_codes::MODEL_NOT_INITIALIZED);
}

#[test]
fn errors_during_simulation_are_latched() {
    let path = write_file("latched_error", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    run_steps(&mut fmu, 2);

    assert!(force_magnitude(&fmu) > 0.0);

    fmu.wind_velocity = f64::NAN;

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::NON_FINITE_INPUT);
    assert_eq!(force_magnitude(&fmu), 0.0);
    assert_eq!(fmu.velocity_measurement_1, 0.0);

    let error_code = fmu.error_code;

    // The model is not simulated again, even if the input is valid
    fmu.wind_velocity = 8.0;

    run_steps(&mut fmu, 2);

    assert_eq!(fmu.error_code, error_code);
    assert_eq!(force_magnitude(&fmu), 0.0);
}

#[test]
fn controller_sets_the_wing_angles() {
    let mut with_controller = parameters(1);

    with_controller["sail_model"]["controller"] = json!({
        "set_points": [{
            "apparent_wind_directions_data": [-3.2, 3.2],
            "angle_of_attack_data": [0.2, 0.2]
        }]
    });

    let path = write_file("controller", &with_controller.to_string());

    let mut fmu = initialized_fmu(&path);

    run_steps(&mut fmu, 3);

    assert_eq!(fmu.error_code, error_codes::OK);

    let local_wing_angle = fmu.sail_model.as_ref().unwrap()
        .lifting_line_simulation.line_force_model.local_wing_angles[0];

    assert!((local_wing_angle - 10_f64.to_radians()).abs() > 1e-3);
}

#[test]
fn panics_during_simulation_are_caught() {
    let path = write_file("panic", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    // Corrupt the internal state of the model, so that the next step panics on an index out of
    // bounds
    fmu.sail_model.as_mut().unwrap()
        .lifting_line_simulation.line_force_model.local_wing_angles.clear();

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::PANIC_DURING_TIME_STEP);
    assert!(fmu.sail_model.is_none());
}

/// The motion of the last time step of the sail model
fn applied_motion(fmu: &StormbirdLiftingLineDynamic) -> stormbird::common_utils::motion::AppliedMotion {
    fmu.sail_model.as_ref().unwrap()
        .lifting_line_simulation.dynamic_state.kinematics.previous_motion().unwrap().clone()
}

fn angular_velocity(fmu: &StormbirdLiftingLineDynamic) -> SpatialVector {
    applied_motion(fmu).angular_velocity_world().raw()
}

fn reference_frame_velocity(fmu: &StormbirdLiftingLineDynamic) -> SpatialVector {
    applied_motion(fmu).reference_frame_velocity.raw()
}

#[test]
/// In calm wind, the sails should still feel the apparent wind from the motion of the ship
fn calm_wind_with_moving_ship_gives_forces() {
    let path = write_file("calm_wind", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.wind_velocity = 0.0;
    fmu.velocity_surge = -6.0;

    run_steps(&mut fmu, 5);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(
        (reference_frame_velocity(&fmu) - SpatialVector::new(-6.0, 0.0, 0.0)).length() < 1e-12,
        "reference frame velocity: {:?}", reference_frame_velocity(&fmu)
    );
    assert!(force_magnitude(&fmu) > 0.0);
}

// ------------------------------------------------------------------------------------------------
// No freestream velocity
// ------------------------------------------------------------------------------------------------

/// Wind speeds with a calm period in the middle
const WIND_WITH_CALM_PERIOD: [f64; 9] = [8.0, 8.0, 8.0, 0.0, 0.0, 0.0, 8.0, 8.0, 8.0];

#[test]
/// The simulation is run also in calm wind, so that the flow history stays continuous. With added
/// mass, the forces must match a direct simulation of the same sail model through the same wind,
/// including the added mass forces when the wind stops and starts again.
fn calm_period_keeps_the_flow_history_continuous() {
    let mut with_added_mass = parameters(1);

    with_added_mass["sail_model"]["lifting_line_simulation"]["line_force_model"]["wing_builders"][0]
        ["added_mass"] = json!({"normal_coefficient": 1.0, "chordwise_coefficient": 1.0});

    let path = write_file("calm_period_history", &with_added_mass.to_string());

    let mut fmu = initialized_fmu(&path);

    // A fresh copy of the same sail model, simulated directly
    let mut reference = fmu.sail_model_templates[0].clone();

    for (i, wind_velocity) in WIND_WITH_CALM_PERIOD.iter().enumerate() {
        let time = i as f64 * TIME_STEP;

        fmu.wind_velocity = *wind_velocity;
        fmu.do_step(time, TIME_STEP);

        assert_eq!(fmu.error_code, error_codes::OK);

        // The wing angle input is an initial value in the first step, as in the FMU
        if i == 0 {
            reference.set_initial_local_wing_angles(&[10_f64.to_radians()]);
        } else {
            reference.set_local_wing_angles(&[10_f64.to_radians()]);
        }

        let wind_condition = inputs::wind_condition(true, *wind_velocity, 90.0);
        let freestream_velocity = reference.true_wind_velocity(&wind_condition, time);

        let expected = reference.lifting_line_simulation.do_step(
            time, TIME_STEP, &freestream_velocity, FrameVector::zero()
        ).integrated_forces_sum();

        let force = SpatialVector::new(fmu.force_x, fmu.force_y, fmu.force_z);

        assert!(
            (force - expected).length() <= 1e-9 * (1.0 + expected.length()),
            "Step {}: force {:?}, expected {:?}", i, force, expected
        );

        // The wind stops and starts again abruptly, which gives added mass forces in the first
        // step of the calm period, and in the first step after it
        if i == 3 || i == 6 {
            assert!(force.length() > 1.0, "Step {}: no added mass force: {:?}", i, force);
        }
    }
}

#[test]
/// The measured flow direction is not defined in calm wind, so the controller holds the settings
fn controller_holds_the_settings_in_calm_wind() {
    let mut with_controller = parameters(1);

    with_controller["sail_model"]["controller"] = json!({
        "set_points": [{
            "apparent_wind_directions_data": [-3.2, 3.2],
            "angle_of_attack_data": [0.2, 0.2]
        }]
    });

    let path = write_file("controller_calm", &with_controller.to_string());

    let mut fmu = initialized_fmu(&path);

    let wing_angle = |fmu: &StormbirdLiftingLineDynamic| {
        fmu.sail_model.as_ref().unwrap().lifting_line_simulation.line_force_model.local_wing_angles[0]
    };

    let mut angle_before_calm = 0.0;

    for (i, wind_velocity) in WIND_WITH_CALM_PERIOD.iter().enumerate().take(6) {
        fmu.wind_velocity = *wind_velocity;
        fmu.do_step(i as f64 * TIME_STEP, TIME_STEP);

        assert_eq!(fmu.error_code, error_codes::OK);

        if i == 2 {
            angle_before_calm = wing_angle(&fmu);
        } else if i > 2 {
            assert_eq!(wing_angle(&fmu), angle_before_calm, "Step {}", i);
        }
    }
}

#[test]
/// The input power and the internal state do not depend on the flow, and are given as outputs also
/// in calm wind
fn input_power_and_internal_state_in_calm_wind() {
    let mut with_power = parameters(2);

    with_power["sail_model"]["lifting_line_simulation"]["line_force_model"]["wing_builders"][0]
        ["input_power_model"] = json!("DirectFromInternalState");

    let path = write_file("input_power_calm", &with_power.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.wind_velocity = 0.0;
    fmu.section_models_internal_state_1 = 5000.0;

    run_steps(&mut fmu, 3);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(force_magnitude(&fmu), 0.0);
    assert!((fmu.input_power_sail_1 - 5000.0).abs() < 1e-9);
    assert_eq!(fmu.input_power_sail_2, 0.0);
    assert_eq!(fmu.input_power_sail_3, 0.0);
    assert!((fmu.input_power - 5000.0).abs() < 1e-9);
    assert!((fmu.controller_section_models_internal_state_1 - 5000.0).abs() < 1e-9);
    assert_eq!(fmu.controller_section_models_internal_state_3, 0.0);
}

// ------------------------------------------------------------------------------------------------
// Controller rate limits
// ------------------------------------------------------------------------------------------------

/// Maximum change rate of the local wing angle in the controller, in radians per second
const MAX_WING_ANGLE_RATE: f64 = 0.05;

/// An FMU with a controller where the change of the local wing angle is limited by the rate, as
/// the target is far from the initial wing angle
fn rate_limited_fmu(test_name: &str) -> StormbirdLiftingLineDynamic {
    let mut with_controller = parameters(1);

    with_controller["sail_model"]["controller"] = json!({
        "set_points": [{
            "apparent_wind_directions_data": [-3.2, 3.2],
            "angle_of_attack_data": [0.2, 0.2],
            "max_local_wing_angle_change_rate": MAX_WING_ANGLE_RATE
        }]
    });

    let path = write_file(test_name, &with_controller.to_string());

    initialized_fmu(&path)
}

/// Runs the steps with the given start time, communication step size and wind speed, and checks
/// that the wing angle rate of the motion used in each step is within the limit. In the first step,
/// the wing angle input is the initial value, with a zero rate.
fn assert_wing_angle_rates_within_limit(fmu: &mut StormbirdLiftingLineDynamic, steps: &[(f64, f64, f64)]) {
    let mut max_rate: f64 = 0.0;

    for (i, (time, time_step, wind_velocity)) in steps.iter().enumerate() {
        fmu.wind_velocity = *wind_velocity;
        fmu.do_step(*time, *time_step);

        assert_eq!(fmu.error_code, error_codes::OK);

        let rate = applied_motion(fmu).wing_angle_rates[0].abs();

        assert!(
            rate <= MAX_WING_ANGLE_RATE * (1.0 + 1e-9),
            "Step {}: wing angle rate {} is above the limit {}", i, rate, MAX_WING_ANGLE_RATE
        );

        max_rate = max_rate.max(rate);
    }

    // The target is far away, so the wing angle does change
    assert!(max_rate > 0.5 * MAX_WING_ANGLE_RATE, "max rate: {}", max_rate);
}

#[test]
/// The controller computes the settings for the next step, so the rate limit is applied over the
/// next communication step, also when the step size changes
fn controller_rate_limit_with_a_change_in_the_communication_step() {
    let mut fmu = rate_limited_fmu("rate_limit_step_change");

    assert_wing_angle_rates_within_limit(
        &mut fmu,
        &[(0.0, 1.0, 8.0), (1.0, 0.01, 8.0), (1.01, 0.01, 8.0), (1.02, 0.01, 8.0), (1.03, 1.0, 8.0), (2.03, 1.0, 8.0)],
    );
}

#[test]
/// The controller is held in calm wind, and the time is not counted in the rate limit, so the
/// wing angle does not jump when the wind returns
fn controller_rate_limit_after_calm_wind() {
    let mut fmu = rate_limited_fmu("rate_limit_after_calm");

    let steps: Vec<(f64, f64, f64)> = WIND_WITH_CALM_PERIOD.iter()
        .flat_map(|wind| [*wind; 4])
        .enumerate()
        .map(|(i, wind)| (i as f64 * TIME_STEP, TIME_STEP, wind))
        .collect();

    assert_wing_angle_rates_within_limit(&mut fmu, &steps);
}

#[test]
/// A non-zero pose in the first time step should not give a velocity, neither in the simulation,
/// which uses the velocity input, nor in the debug outputs, as there is no previous input
fn non_zero_initial_pose_gives_no_velocity_spike() {
    let path = write_file("initial_rotation", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.rotation_x = 5.0;
    fmu.rotation_z = 90.0;
    fmu.heave = 1.5;

    fmu.do_step(0.0, TIME_STEP);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.calculated_motion_velocity_angular_z, 0.0);
    assert_eq!(fmu.calculated_motion_velocity_linear_z, 0.0);
    assert_eq!(fmu.motion_consistency_residual_linear, 0.0);
    assert_eq!(fmu.motion_consistency_residual_angular, 0.0);
    assert_eq!(applied_motion(&fmu).body_velocity.angular.raw().length(), 0.0);
    assert_eq!(applied_motion(&fmu).body_velocity.linear.raw().length(), 0.0);
    assert!(force_magnitude(&fmu) > 0.0);
}

#[test]
/// The motion should be tracked while waiting for the simulation to start, so that the debug
/// velocities and the residual are correct in the first simulated time step
fn motion_is_tracked_while_waiting() {
    let mut waiting = parameters(2);
    waiting["number_of_iterations_before_building_model"] = json!(3);

    let path = write_file("waiting", &waiting.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.angular_velocity_yaw = 6.0;

    for i in 0..4 {
        let time = i as f64 * TIME_STEP;

        fmu.rotation_z = 30.0 + 6.0 * time;
        fmu.do_step(time, TIME_STEP);
    }

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.model_steps_completed, 1);
    assert!((fmu.calculated_motion_velocity_angular_z - 6.0).abs() < 1e-9);
    assert!(fmu.motion_consistency_residual_angular < 1e-9);
    assert!((applied_motion(&fmu).body_velocity.angular.raw()[2] - 6_f64.to_radians()).abs() < 1e-12);
}

#[test]
/// With a heading of 90 degrees, the roll motion is around the x-axis of the ship, which points
/// along the global y-axis. The velocity of the control points from the given angular velocity
/// matches the change in their position.
fn roll_with_heading_gives_angular_velocity_around_the_ship_axis() {
    let path = write_file("roll_with_heading", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    let roll_rate_degrees = 2.0;

    fmu.rotation_z = 90.0;
    fmu.angular_velocity_roll = roll_rate_degrees;

    let mut previous_ctrl_points: Vec<SpatialVector> = Vec::new();

    for i in 0..4 {
        let time = i as f64 * TIME_STEP;

        fmu.rotation_x = roll_rate_degrees * time;

        previous_ctrl_points = fmu.sail_model.as_ref().unwrap()
            .lifting_line_simulation.line_force_model.world_geometry.ctrl_points
            .iter().map(|point| point.raw()).collect();

        fmu.do_step(time, TIME_STEP);
    }

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(fmu.motion_consistency_residual_angular < 1e-9);

    let expected = SpatialVector::new(0.0, roll_rate_degrees.to_radians(), 0.0);

    assert!(
        (angular_velocity(&fmu) - expected).length() < 1e-9,
        "angular velocity: {:?}", angular_velocity(&fmu)
    );

    // The velocity of the control points should match the change in their position
    let line_force_model = &fmu.sail_model.as_ref().unwrap().lifting_line_simulation.line_force_model;

    for (point, previous) in line_force_model.world_geometry.ctrl_points.iter().zip(&previous_ctrl_points) {
        let point = point.raw();
        let fd_velocity = (point - *previous) / TIME_STEP;
        let motion = applied_motion(&fmu);
        let velocity = motion.linear_velocity_world().raw() + motion.rotational_velocity_at_world_point(
            stormath::frame::FramePoint::from_raw(0.5 * (point + *previous))
        ).raw();

        assert!(
            (velocity - fd_velocity).length() < 1e-6 * (1.0 + fd_velocity.length()),
            "velocity: {:?}, finite difference: {:?}", velocity, fd_velocity
        );
    }
}

#[test]
/// The angular velocity input is in body axes, so a roll rate with a heading of 90 degrees is
/// around the global y-axis
fn angular_velocity_input_is_in_body_axes() {
    let path = write_file("body_fixed_angular_velocity", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.rotation_z = 90.0;
    fmu.angular_velocity_roll = 0.1_f64.to_degrees();

    run_steps(&mut fmu, 2);

    assert_eq!(fmu.error_code, error_codes::OK);

    let expected = SpatialVector::new(0.0, 0.1, 0.0);

    assert!(
        (angular_velocity(&fmu) - expected).length() < 1e-9,
        "angular velocity: {:?}", angular_velocity(&fmu)
    );
}

#[test]
/// The linear velocity input is in body axes, and it is the linear velocity of the sails. Its
/// horizontal part, in world axes, is the reference frame velocity, so surge and sway move the
/// sails through the reference frame, and not through the pose.
fn linear_velocity_input_gives_the_reference_frame_velocity() {
    let path = write_file("linear_velocity_input", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.rotation_x = 20.0;
    fmu.rotation_z = 90.0;
    fmu.velocity_surge = -6.0;
    fmu.velocity_sway = 0.5;
    fmu.velocity_heave = 0.3;

    run_steps(&mut fmu, 2);

    assert_eq!(fmu.error_code, error_codes::OK);

    let motion = applied_motion(&fmu);

    let body_velocity = SpatialVector::new(-6.0, 0.5, 0.3);

    assert!((motion.body_velocity.linear.raw() - body_velocity).length() < 1e-12);

    let world_velocity = motion.linear_velocity_world().raw();
    let expected = SpatialVector::new(world_velocity[0], world_velocity[1], 0.0);

    assert!(world_velocity[2].abs() > 0.1, "the test should have a vertical velocity");
    assert_eq!(reference_frame_velocity(&fmu)[2], 0.0);
    assert!(
        (reference_frame_velocity(&fmu) - expected).length() < 1e-12,
        "reference frame velocity: {:?}, expected: {:?}", reference_frame_velocity(&fmu), expected
    );

    // The horizontal motion is not a translation, and the heave is zero
    assert_eq!(motion.pose.translation().raw().length(), 0.0);

    // The vertical velocity is not matched by a change in the heave, which the linear residual
    // shows, while the horizontal velocity is consistent by definition: the residual is the
    // vertical world velocity, in body axes
    assert!(
        (fmu.motion_consistency_residual_linear - world_velocity[2].abs()).abs() < 1e-12,
        "linear residual: {}, vertical velocity: {}",
        fmu.motion_consistency_residual_linear, world_velocity[2]
    );
}

#[test]
/// Heave and a vertical velocity work with a symmetry plane at the water surface. The plane is
/// fixed in the world frame, so the heave changes the distance from the sails to the plane, while
/// the reference frame velocity is horizontal.
fn heave_with_a_symmetry_plane() {
    let mut simulation = serde_json::to_value(simulation_builder(2)).unwrap();

    simulation["simulation_settings"] = json!({"Dynamic": {"wake": {"symmetry_condition": "Z"}}});

    let parameters = json!({
        "sail_model": { "lifting_line_simulation": simulation },
        "angles_in_degrees": true,
    });

    let path = write_file("heave_symmetry", &parameters.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.rotation_x = 10.0;
    fmu.velocity_surge = -6.0;
    fmu.velocity_sway = 1.0;
    fmu.velocity_heave = 0.5;

    for i in 0..3 {
        let time = i as f64 * TIME_STEP;

        fmu.heave = 0.5 * time;
        fmu.do_step(time, TIME_STEP);
    }

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(force_magnitude(&fmu) > 0.0);
    assert_eq!(reference_frame_velocity(&fmu)[2], 0.0);
    assert!((applied_motion(&fmu).pose.translation().raw()[2] - 0.5 * 2.0 * TIME_STEP).abs() < 1e-12);
}

#[test]
/// The steady state mode is in the steady FMU, so its parameters are unknown fields here
fn steady_state_parameters_give_an_error() {
    for name in ["steady_state", "steady_state_optimize_loading"] {
        let mut steady_state = parameters(2);
        steady_state[name] = json!(true);

        let path = write_file(name, &steady_state.to_string());

        assert_eq!(initialized_fmu(&path).error_code, 2, "{}", name);
    }
}

#[test]
fn input_power_is_given_as_output() {
    let mut with_power = parameters(2);

    with_power["sail_model"]["lifting_line_simulation"]["line_force_model"]["wing_builders"][0]
        ["input_power_model"] = json!("DirectFromInternalState");

    let path = write_file("input_power", &with_power.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.section_models_internal_state_1 = 5000.0;

    run_steps(&mut fmu, 2);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!((fmu.input_power_sail_1 - 5000.0).abs() < 1e-9);
    assert_eq!(fmu.input_power_sail_2, 0.0);
    assert!((fmu.input_power - 5000.0).abs() < 1e-9);

    // The input power is zero after an error
    fmu.wind_velocity = f64::NAN;

    run_steps(&mut fmu, 1);

    assert_ne!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.input_power, 0.0);
    assert_eq!(fmu.input_power_sail_1, 0.0);
}

// ------------------------------------------------------------------------------------------------
// Multiple sail models
// ------------------------------------------------------------------------------------------------

/// A sail model without controller, with dynamic or quasi-steady settings
fn sail_model_json(nr_sails: usize, dynamic: bool) -> Value {
    let mut simulation = serde_json::to_value(simulation_builder(nr_sails)).unwrap();

    if dynamic {
        simulation["simulation_settings"] = json!({"Dynamic": {}});
    }

    json!({ "lifting_line_simulation": simulation })
}

/// Parameters with a list of sail models
fn multiple_parameters(sail_models: Vec<Value>) -> Value {
    json!({
        "sail_model": sail_models,
        "angles_in_degrees": true,
    })
}

/// Creates the FMU with the given sail model index as input during the initialization
fn initialized_fmu_with_index(parameters_path: &Path, index: i32) -> StormbirdLiftingLineDynamic {
    let mut fmu = StormbirdLiftingLineDynamic {
        parameters_path: parameters_path.to_string_lossy().to_string(),
        wind_velocity: 8.0,
        wind_direction_coming_from: 90.0,
        local_wing_angle_1: 10.0,
        local_wing_angle_2: 10.0,
        sail_model_index: index,
        ..Default::default()
    };

    fmu.exit_initialization_mode();

    fmu
}

/// Runs time steps from the given start index
fn run_steps_from(fmu: &mut StormbirdLiftingLineDynamic, start: usize, nr_steps: usize) {
    for i in start..start + nr_steps {
        fmu.do_step(i as f64 * TIME_STEP, TIME_STEP);
    }
}

/// The force, moment, power and measurement outputs, to compare two FMUs
fn all_force_outputs(fmu: &StormbirdLiftingLineDynamic) -> Vec<f64> {
    vec![
        fmu.force_x, fmu.force_y, fmu.force_z, fmu.moment_x, fmu.moment_y, fmu.moment_z,
        fmu.force_sail_1_x, fmu.force_sail_1_y, fmu.force_sail_2_x, fmu.force_sail_2_y,
        fmu.input_power, fmu.angle_of_attack_measurement_1, fmu.angle_of_attack_measurement_2,
    ]
}

fn assert_same_outputs(a: &StormbirdLiftingLineDynamic, b: &StormbirdLiftingLineDynamic) {
    for (value_a, value_b) in all_force_outputs(a).iter().zip(all_force_outputs(b)) {
        assert!(
            (value_a - value_b).abs() <= 1e-9 * (1.0 + value_b.abs()),
            "outputs differ: {:?} vs {:?}", all_force_outputs(a), all_force_outputs(b)
        );
    }
}

#[test]
fn the_sail_model_index_selects_the_model() {
    let parameters = multiple_parameters(vec![sail_model_json(2, false), sail_model_json(1, false)]);

    let path = write_file("select_model", &parameters.to_string());

    let mut first = initialized_fmu_with_index(&path, 0);
    let mut second = initialized_fmu_with_index(&path, 1);

    run_steps(&mut first, 2);
    run_steps(&mut second, 2);

    assert_eq!(first.error_code, error_codes::OK);
    assert_eq!(second.error_code, error_codes::OK);

    assert_eq!(first.active_sail_model_index, 0);
    assert_eq!(second.active_sail_model_index, 1);

    assert!(first.force_sail_2_y.abs() > 0.0);
    assert!(second.force_sail_1_y.abs() > 0.0);
    assert_eq!(second.force_sail_2_y, 0.0);
}

#[test]
/// A model that is switched to during a simulation should give exactly the same result as a fresh
/// FMU that starts with the same model. This tests that the wake, the dynamic stall, the controller
/// and the time are all reset. The second model has a controller with a start time and an input
/// filter, which only give the same result if the time of the model starts at zero after the
/// switch, and the controller is fresh.
fn switching_gives_the_same_result_as_a_fresh_start() {
    let mut with_controller = sail_model_json(1, true);

    with_controller["controller"] = json!({
        "set_points": [{
            "apparent_wind_directions_data": [-3.2, 3.2],
            "angle_of_attack_data": [0.2, 0.2]
        }],
        "start_time": 0.25,
        "moving_average_window_size": 3
    });

    let parameters = multiple_parameters(vec![sail_model_json(2, true), with_controller]);

    let path = write_file("switch_fresh_start", &parameters.to_string());

    let mut switched = initialized_fmu_with_index(&path, 0);
    switched.controller_loading = 1.0;

    run_steps_from(&mut switched, 0, 5);

    // The outputs are compared in every time step after the switch, as the first time steps are
    // where differences in the initial state show up
    switched.sail_model_index = 1;

    let mut fresh = initialized_fmu_with_index(&path, 1);
    fresh.controller_loading = 1.0;

    for i in 0..8 {
        run_steps_from(&mut switched, 5 + i, 1);
        run_steps_from(&mut fresh, i, 1);

        assert_same_outputs(&switched, &fresh);
    }

    assert_eq!(switched.error_code, error_codes::OK);
    assert_eq!(switched.active_sail_model_index, 1);
    assert!(force_magnitude(&fresh) > 0.0);

    // Switching back gives a fresh copy of the first model, not the state from before
    switched.sail_model_index = 0;

    let mut fresh_first = initialized_fmu_with_index(&path, 0);
    fresh_first.controller_loading = 1.0;

    for i in 0..4 {
        run_steps_from(&mut switched, 13 + i, 1);
        run_steps_from(&mut fresh_first, i, 1);

        assert_same_outputs(&switched, &fresh_first);
    }

    assert_eq!(switched.error_code, error_codes::OK);
}

#[test]
/// When switching to a model with fewer sails, the outputs of the removed sails must be zero
fn switching_to_fewer_sails_zeroes_the_outputs() {
    let parameters = multiple_parameters(vec![sail_model_json(2, false), sail_model_json(1, false)]);

    let path = write_file("switch_fewer_sails", &parameters.to_string());

    let mut fmu = initialized_fmu_with_index(&path, 0);

    run_steps(&mut fmu, 2);

    assert!(fmu.force_sail_2_y.abs() > 0.0);
    assert!(fmu.velocity_measurement_2 > 0.0);

    fmu.sail_model_index = 1;

    run_steps_from(&mut fmu, 2, 1);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.active_sail_model_index, 1);
    assert!(fmu.force_sail_1_y.abs() > 0.0);
    assert_eq!(fmu.force_sail_2_y, 0.0);
    assert_eq!(fmu.moment_sail_2_x, 0.0);
    assert_eq!(fmu.input_power_sail_2, 0.0);
    assert_eq!(fmu.velocity_measurement_2, 0.0);
    assert_eq!(fmu.angle_of_attack_measurement_2, 0.0);
}

#[test]
/// The motion of the ship is continuous across a switch, so the debug velocity from finite
/// differences and the residual should be correct also in the first time step after the switch
fn motion_is_continuous_across_a_switch() {
    let parameters = multiple_parameters(vec![sail_model_json(2, false), sail_model_json(1, false)]);

    let path = write_file("switch_motion", &parameters.to_string());

    let mut fmu = initialized_fmu_with_index(&path, 0);

    for i in 0..6 {
        let time = i as f64 * TIME_STEP;

        if i == 3 {
            fmu.sail_model_index = 1;
        }

        fmu.rotation_z = 90.0 + 6.0 * time;
        fmu.angular_velocity_yaw = 6.0;
        fmu.do_step(time, TIME_STEP);

        if i > 0 {
            assert!(
                (fmu.calculated_motion_velocity_angular_z - 6.0).abs() < 1e-9,
                "time step {}: angular velocity {}", i, fmu.calculated_motion_velocity_angular_z
            );
            assert!(
                fmu.motion_consistency_residual_angular < 1e-9,
                "time step {}: residual {}", i, fmu.motion_consistency_residual_angular
            );
        }
    }

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.active_sail_model_index, 1);
}

#[test]
fn invalid_sail_model_index_gives_an_error() {
    let parameters = multiple_parameters(vec![sail_model_json(2, false), sail_model_json(1, false)]);

    let path = write_file("invalid_index", &parameters.to_string());

    // During the initialization
    assert_eq!(
        initialized_fmu_with_index(&path, 2).error_code, error_codes::INVALID_SAIL_MODEL_INDEX
    );

    // During the simulation, where the error is latched
    let mut fmu = initialized_fmu_with_index(&path, 0);

    run_steps(&mut fmu, 2);

    fmu.sail_model_index = -1;

    run_steps_from(&mut fmu, 2, 1);

    assert_eq!(fmu.error_code, error_codes::INVALID_SAIL_MODEL_INDEX);
    assert_eq!(force_magnitude(&fmu), 0.0);

    fmu.sail_model_index = 1;

    run_steps_from(&mut fmu, 3, 2);

    assert_eq!(fmu.error_code, error_codes::INVALID_SAIL_MODEL_INDEX);
    assert_eq!(force_magnitude(&fmu), 0.0);

    // A single sail model only has index zero
    let path = write_file("invalid_index_single", &self::parameters(2).to_string());

    assert_eq!(
        initialized_fmu_with_index(&path, 1).error_code, error_codes::INVALID_SAIL_MODEL_INDEX
    );
}

#[test]
/// All the sail models are checked when the FMU is set up, not when they are switched to
fn all_sail_models_are_checked_during_initialization() {
    let mut invalid_model = sail_model_json(2, false);

    invalid_model["lifting_line_simulation"]["line_force_model"]["wing_builders"][0]
        ["section_points"] = json!([{"x": 0.0, "y": 0.0, "z": 0.0}]);

    let cases = [
        ("check_invalid_model", vec![sail_model_json(1, false), invalid_model], 3),
        (
            "check_too_many_sails",
            vec![sail_model_json(1, false), sail_model_json(MAX_NR_SAILS + 1, false)],
            error_codes::TOO_MANY_SAILS
        ),
    ];

    for (name, sail_models, expected_code) in cases {
        let parameters = multiple_parameters(sail_models);

        let path = write_file(name, &parameters.to_string());

        assert_eq!(initialized_fmu_with_index(&path, 0).error_code, expected_code, "{}", name);
    }

    let path = write_file("check_empty_list", &multiple_parameters(vec![]).to_string());

    assert_eq!(initialized_fmu_with_index(&path, 0).error_code, 2);
}

#[test]
/// The errors from inside the sail models should be kept, with the location in the file, also for
/// a list of sail models
fn errors_in_the_sail_models_are_reported_as_they_are() {
    let mut misspelled = sail_model_json(1, false);
    misspelled["lifting_line_simulation"]["line_force_model"]["nr_sectons"] = json!(10);

    for parameters in [
        json!({"sail_model": misspelled.clone()}),
        multiple_parameters(vec![sail_model_json(1, false), misspelled]),
    ] {
        let json_string = serde_json::to_string_pretty(&parameters).unwrap();

        let error = serde_json::from_str::<FmuParameters>(&json_string).unwrap_err().to_string();

        assert!(error.contains("unknown field `nr_sectons`"), "{}", error);
        assert!(error.contains(" line "), "{}", error);
    }
}

#[test]
/// The parameters should be written in the same format as they are read
fn sail_models_serialize_in_the_same_format() {
    for parameters in [
        self::parameters(1),
        multiple_parameters(vec![sail_model_json(1, false), sail_model_json(2, false)]),
    ] {
        let parsed: FmuParameters = serde_json::from_value(parameters.clone()).unwrap();
        let written = serde_json::to_value(&parsed).unwrap();

        assert_eq!(written["sail_model"].is_array(), parameters["sail_model"].is_array());

        let reparsed: FmuParameters = serde_json::from_value(written).unwrap();

        assert_eq!(reparsed.sail_model.builders().len(), parsed.sail_model.builders().len());
    }
}

// ------------------------------------------------------------------------------------------------
// Motion input filters and time between samples
// ------------------------------------------------------------------------------------------------

#[test]
/// The filters should not change the inputs of the FMU, as the inputs keep their value until the
/// importer sets them again. An input that is not set again should therefore be filtered as the
/// held raw value, not as the previous filtered value.
fn filters_do_not_change_the_raw_input() {
    let mut filtered = parameters(2);
    filtered["input_moving_average_window_size"] = json!(2);

    let path = write_file("filters_raw_input", &filtered.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.do_step(0.0, TIME_STEP);

    fmu.velocity_surge = -2.0;
    fmu.do_step(TIME_STEP, TIME_STEP);

    assert_eq!(fmu.velocity_surge, -2.0);
    assert!((reference_frame_velocity(&fmu)[0] + 1.0).abs() < 1e-12);

    // The input is not set again by the importer
    fmu.do_step(2.0 * TIME_STEP, TIME_STEP);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.velocity_surge, -2.0);
    assert!(
        (reference_frame_velocity(&fmu)[0] + 2.0).abs() < 1e-12,
        "filtered velocity: {}", reference_frame_velocity(&fmu)[0]
    );
}

#[test]
/// The filtered heading should be continuous across +/- 180 degrees, and the calculated angular
/// velocity from the raw input should be unwrapped across +/- 180 degrees
fn filtered_heading_across_pi() {
    let mut filtered = parameters(2);
    filtered["input_moving_average_window_size"] = json!(2);

    let path = write_file("filtered_heading", &filtered.to_string());

    let mut fmu = initialized_fmu(&path);

    for (i, heading) in [179.0, 179.0, -179.0].iter().enumerate() {
        fmu.rotation_z = *heading;
        fmu.do_step(i as f64 * TIME_STEP, TIME_STEP);
    }

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.rotation_z, -179.0);

    let heading = applied_motion(&fmu).euler_angles[2];

    // The angle can be given as either +180 or -180 degrees
    let heading_error = (heading - PI + PI).rem_euclid(2.0 * PI) - PI;

    assert!(
        heading_error.abs() < 1e-12,
        "filtered heading: {} degrees", heading.to_degrees()
    );

    // The calculated velocity is from the raw input, which changes from 179 to -179 degrees, i.e.,
    // 2 degrees, in one time step (while the filtered heading changes by 1 degree). The output is
    // in degrees per second, as the angles
    let expected = 2.0 / TIME_STEP;

    assert!(
        (fmu.calculated_motion_velocity_angular_z - expected).abs() < 1e-9,
        "angular velocity: {}, expected: {}", fmu.calculated_motion_velocity_angular_z, expected
    );
}

#[test]
/// The finite differences (for the debug outputs and the residual) should use the time since the
/// previous step, rather than the upcoming communication step size, which can be different with
/// variable step sizes
fn finite_differences_use_the_time_since_the_previous_step() {
    let path = write_file("variable_step_size", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.do_step(0.0, 0.1);

    fmu.rotation_z = 1.0;
    fmu.do_step(0.1, 0.2);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(
        (fmu.calculated_motion_velocity_angular_z - 10.0).abs() < 1e-9,
        "angular velocity: {}", fmu.calculated_motion_velocity_angular_z
    );
}

#[test]
/// The time since the previous step should be scaled with the time model scale
fn finite_differences_use_the_scaled_time_since_the_previous_step() {
    let path = write_file("variable_step_size_scaled", &parameters(2).to_string());

    let mut fmu = StormbirdLiftingLineDynamic {
        parameters_path: path.to_string_lossy().to_string(),
        time_model_scale: 100.0,
        wind_velocity: 8.0,
        wind_direction_coming_from: 90.0,
        ..Default::default()
    };

    fmu.exit_initialization_mode();

    fmu.do_step(0.0, 0.1);

    // The time since the previous step is 0.1 s in model scale, which is 1 s in full scale
    fmu.rotation_z = 1.0;
    fmu.do_step(0.1, 0.2);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(
        (fmu.calculated_motion_velocity_angular_z - 1.0).abs() < 1e-9,
        "angular velocity: {}", fmu.calculated_motion_velocity_angular_z
    );
}

#[test]
/// A time that does not increase falls back to the communication step size, rather than giving a
/// division by zero
fn repeated_time_uses_the_communication_step_size() {
    let path = write_file("repeated_time", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.do_step(0.0, TIME_STEP);

    fmu.rotation_z = 1.0;
    fmu.do_step(0.0, TIME_STEP);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!((fmu.calculated_motion_velocity_angular_z - 10.0).abs() < 1e-9);
}

#[test]
/// In a dynamic simulation, the result should only depend on the times of the steps, and not on
/// the communication step sizes, except in the first step, where there is no previous step. This
/// checks that the time since the previous step is also used as the time step of the lifting line
/// simulation, e.g., for moving the dynamic wake.
fn dynamic_simulation_uses_the_time_since_the_previous_step() {
    let parameters = json!({
        "sail_model": sail_model_json(2, true),
        "angles_in_degrees": true,
    });

    let path = write_file("dynamic_variable_step_size", &parameters.to_string());

    let mut fmu_a = initialized_fmu(&path);
    let mut fmu_b = initialized_fmu(&path);

    let times: [f64; 7] = [0.0, 0.1, 0.3, 0.4, 0.6, 0.7, 0.9];

    for (i, time) in times.iter().enumerate() {
        // FMU a gets the actual step sizes, while FMU b gets a constant step size after the first
        // step
        let step_size_a = times.get(i + 1).map_or(0.1, |next| next - time);
        let step_size_b = if i == 0 { step_size_a } else { 0.05 };

        for (fmu, step_size) in [(&mut fmu_a, step_size_a), (&mut fmu_b, step_size_b)] {
            fmu.velocity_surge = -6.0;
            fmu.rotation_x = 2.0 * (3.0 * time).sin();
            fmu.angular_velocity_roll = 6.0 * (3.0 * time).cos();

            fmu.do_step(*time, step_size);
        }
    }

    assert_eq!(fmu_a.error_code, error_codes::OK);
    assert_eq!(fmu_b.error_code, error_codes::OK);
    assert!(force_magnitude(&fmu_a) > 0.0);

    assert_same_outputs(&fmu_a, &fmu_b);
}

#[test]
/// The force and moment outputs are in the body frame, so a heading gives the same outputs when the
/// wind turns with the ship. The wind direction is positive around the wind rotation axis, which is
/// -z by default, and the heading around +z.
fn the_outputs_are_in_the_body_frame() {
    let path = write_file("body_frame", &parameters(2).to_string());

    let mut with_heading = initialized_fmu(&path);
    let mut without_heading = initialized_fmu(&path);

    with_heading.rotation_z = 30.0;
    with_heading.wind_direction_coming_from = 60.0;

    run_steps(&mut with_heading, 3);
    run_steps(&mut without_heading, 3);

    assert_eq!(with_heading.error_code, error_codes::OK);
    assert!(force_magnitude(&without_heading) > 0.0);

    let outputs = |fmu: &StormbirdLiftingLineDynamic| vec![
        fmu.force_x, fmu.force_y, fmu.force_z, fmu.moment_x, fmu.moment_y, fmu.moment_z,
        fmu.force_sail_2_x, fmu.force_sail_2_y, fmu.moment_sail_2_z,
    ];

    for (a, b) in outputs(&with_heading).iter().zip(outputs(&without_heading)) {
        assert!(
            (a - b).abs() <= 1e-9 * (1.0 + b.abs()),
            "{:?} vs {:?}", outputs(&with_heading), outputs(&without_heading)
        );
    }
}

// ------------------------------------------------------------------------------------------------
// Motion consistency residual
// ------------------------------------------------------------------------------------------------

/// Runs an FMU with a constant yaw rate around a heading of 90 degrees, in the rotation input, and
/// the given angular velocity input, in degrees per second, and returns the angular residual
/// output of each time step, also in degrees per second
fn residuals_with_yaw_rate(test_name: &str, angular_velocity: SpatialVector) -> Vec<f64> {
    let path = write_file(test_name, &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    let yaw_rate = 5.0;

    fmu.angular_velocity_roll = angular_velocity[0];
    fmu.angular_velocity_pitch = angular_velocity[1];
    fmu.angular_velocity_yaw = angular_velocity[2];

    let mut residuals = Vec::new();

    for i in 0..5 {
        let time = i as f64 * TIME_STEP;

        fmu.rotation_x = 10.0;
        fmu.rotation_z = 90.0 + yaw_rate * time;
        fmu.do_step(time, TIME_STEP);

        assert_eq!(fmu.error_code, error_codes::OK);

        residuals.push(fmu.motion_consistency_residual_angular);
    }

    residuals
}

#[test]
/// A given angular velocity that matches the change in the rotation gives a residual of zero, to
/// round-off, as the residual is exact for a constant body angular velocity. The yaw rate is around
/// the world z-axis, which is not a body axis with the roll, so the body angular velocity is
/// `R_xᵀ (0, 0, r)` with the roll `R_x` (the rotation type is XYZ by default).
fn consistent_angular_velocity_gives_zero_residual() {
    let roll = 10_f64.to_radians();

    let consistent = SpatialVector::new(0.0, roll.sin(), roll.cos()) * 5.0;

    let residuals = residuals_with_yaw_rate("consistent_residual", consistent);

    assert_eq!(residuals[0], 0.0, "no previous input in the first time step");

    for residual in &residuals[1..] {
        assert!(*residual < 1e-10, "residuals: {:?}", residuals);
    }
}

#[test]
/// An angular velocity in the wrong axes, here the world axes instead of the body axes, is caught
/// by the residual, which recovers the injected error: the difference between the body angular
/// velocity and the given one, as both are constant
fn angular_velocity_in_the_wrong_axes_gives_a_residual() {
    let roll = 10_f64.to_radians();

    let world = SpatialVector::new(0.0, 0.0, 5.0);
    let body = SpatialVector::new(0.0, roll.sin(), roll.cos()) * 5.0;

    let expected = (body - world).length();

    let residuals = residuals_with_yaw_rate("wrong_axes_residual", world);

    // From the third step, both ends of the time step have the wrong velocity
    for residual in &residuals[2..] {
        assert!(
            (residual - expected).abs() < 1e-9 * expected,
            "residuals: {:?}, expected: {}", residuals, expected
        );
    }
}

// ------------------------------------------------------------------------------------------------
// Heave
// ------------------------------------------------------------------------------------------------

/// The world positions of the control points of the active sail model
fn world_ctrl_points(fmu: &StormbirdLiftingLineDynamic) -> Vec<SpatialVector> {
    fmu.sail_model.as_ref().unwrap()
        .lifting_line_simulation.line_force_model.world_geometry.ctrl_points
        .iter().map(|point| point.raw()).collect()
}

#[test]
/// The heave moves the sails along the up direction of the wind environment, in world axes, and
/// not along the z-axis of the ship, which is tilted by the roll. The up direction is the negative
/// z-axis here, so a positive heave moves the sails in the negative z-direction. There is no wind
/// or velocity, so the simulation is not run, and only the geometry is checked.
fn heave_is_along_the_up_direction() {
    let mut parameters = parameters(2);
    parameters["sail_model"]["wind_environment"] = json!({"up_direction": [0.0, 0.0, -1.0]});

    let path = write_file("heave_up_direction", &parameters.to_string());

    let mut with_heave = initialized_fmu(&path);
    let mut without_heave = initialized_fmu(&path);

    let heave = 2.0;

    for fmu in [&mut with_heave, &mut without_heave] {
        fmu.wind_velocity = 0.0;
        fmu.rotation_x = 20.0;
    }

    with_heave.heave = heave;

    with_heave.do_step(0.0, TIME_STEP);
    without_heave.do_step(0.0, TIME_STEP);

    assert_eq!(with_heave.error_code, error_codes::OK);
    assert_eq!(without_heave.error_code, error_codes::OK);

    let expected_offset = SpatialVector::new(0.0, 0.0, -heave);

    for (a, b) in world_ctrl_points(&with_heave).iter().zip(world_ctrl_points(&without_heave)) {
        assert!(
            (*a - b - expected_offset).length() < 1e-12,
            "offset: {:?}, expected: {:?}", *a - b, expected_offset
        );
    }
}

/// Runs an FMU with a constant pitch angle, surge velocity and vertical velocity, where the heave
/// input changes with the vertical velocity of the origin in world axes, i.e., `up · R (u, v, w)`,
/// which includes a part from the surge velocity through the pitch. The given heave velocity, `w`,
/// is multiplied with `heave_velocity_factor`, e.g., -1 for a heave velocity with the wrong sign.
/// Returns the FMU after the last time step, and the linear residual output of each time step.
fn run_with_heave(
    test_name: &str,
    heave_velocity_factor: f64,
) -> (StormbirdLiftingLineDynamic, Vec<f64>, SpatialVector) {
    let path = write_file(test_name, &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    let pitch = 3_f64.to_radians();

    let body_velocity = SpatialVector::new(-6.0, 0.5, 0.4);

    // The rotation type is XYZ by default
    let rotation = Quaternion::from_euler_angles(
        SpatialVector::new(0.0, pitch, 0.0), stormath::rotation::RotationType::XYZ
    );

    let heave_rate = rotation.rotate_vector(body_velocity)[2];

    fmu.rotation_y = pitch.to_degrees();
    fmu.velocity_surge = body_velocity[0];
    fmu.velocity_sway = body_velocity[1];
    fmu.velocity_heave = heave_velocity_factor * body_velocity[2];

    let mut residuals = Vec::new();

    for i in 0..5 {
        let time = i as f64 * TIME_STEP;

        fmu.heave = 1.0 + heave_rate * time;
        fmu.do_step(time, TIME_STEP);

        assert_eq!(fmu.error_code, error_codes::OK);

        residuals.push(fmu.motion_consistency_residual_linear);
    }

    (fmu, residuals, body_velocity)
}

#[test]
/// A heave that changes with the vertical velocity of the origin gives a linear residual of zero,
/// and the debug linear velocity from finite differences is the linear velocity input. The heave
/// rate is not the heave velocity input, `w`, as the surge velocity has a vertical part with pitch.
fn consistent_heave_gives_zero_residual() {
    let (fmu, residuals, body_velocity) = run_with_heave("consistent_heave", 1.0);

    assert_eq!(residuals[0], 0.0, "no previous input in the first time step");

    for residual in &residuals[1..] {
        assert!(*residual < 1e-12, "residuals: {:?}", residuals);
    }

    let calculated = SpatialVector::new(
        fmu.calculated_motion_velocity_linear_x,
        fmu.calculated_motion_velocity_linear_y,
        fmu.calculated_motion_velocity_linear_z,
    );

    assert!(
        (calculated - body_velocity).length() < 1e-9,
        "calculated: {:?}, input: {:?}", calculated, body_velocity
    );

    assert!(force_magnitude(&fmu) > 0.0);
}

#[test]
/// A heave velocity with the wrong sign is caught by the linear residual, which recovers the
/// injected error: the difference in the vertical velocity in world axes, `2 w cos(θ)`
fn heave_velocity_with_the_wrong_sign_gives_a_residual() {
    let (_, residuals, body_velocity) = run_with_heave("wrong_sign_heave", -1.0);

    let expected = 2.0 * body_velocity[2] * 3_f64.to_radians().cos();

    for residual in &residuals[1..] {
        assert!(
            (residual - expected).abs() < 1e-9 * expected,
            "residuals: {:?}, expected: {}", residuals, expected
        );
    }
}

/// Parameters with two sail models, each with one sail, where the sail has a rotation axis away
/// from the wing, so that the wing angle rate gives a velocity at the control points
fn parameters_with_offset_rotation_axis(nr_iterations_before_building_model: usize) -> Value {
    let mut sail_model = parameters(1)["sail_model"].clone();

    sail_model["lifting_line_simulation"]["line_force_model"]["wing_builders"][0]["rotation_axis"] =
        serde_json::to_value(WingRotationAxis {
            point: FramePoint::from_raw(SpatialVector::new(-4.0, 3.0, 0.0)),
            direction: FrameVector::new(0.0, 0.0, 1.0),
        }).unwrap();

    json!({
        "sail_model": [sail_model.clone(), sail_model],
        "angles_in_degrees": true,
        "number_of_iterations_before_building_model": nr_iterations_before_building_model,
    })
}

#[test]
/// The local wing angle input is used as the initial value in the first simulated step of the
/// active sail model: at the start, after the waiting iterations and after a switch of the sail
/// model. The wing angle rate is then zero, instead of the change from the angle in the builder
/// over the first step.
fn wing_angle_input_is_the_initial_value_in_the_first_step() {
    for nr_waiting_iterations in [0, 3] {
        let path = write_file(
            &format!("initial_wing_angle_{nr_waiting_iterations}"),
            &parameters_with_offset_rotation_axis(nr_waiting_iterations).to_string()
        );

        let mut fmu = initialized_fmu(&path);

        let nr_steps = nr_waiting_iterations + 6;
        let switch_step = nr_waiting_iterations + 3;

        for i in 0..nr_steps {
            if i == switch_step {
                fmu.sail_model_index = 1;
            }

            fmu.do_step(i as f64 * TIME_STEP, TIME_STEP);

            assert_eq!(fmu.error_code, error_codes::OK);

            if fmu.model_steps_completed > 0 {
                assert_eq!(
                    applied_motion(&fmu).wing_angle_rates, vec![0.0],
                    "{} waiting iterations, step {}", nr_waiting_iterations, i
                );
            }
        }

        assert_eq!(fmu.active_sail_model_index, 1);
        assert_eq!(fmu.model_steps_completed, 3);
    }
}

#[test]
/// With the wing angle input as the initial value, the FMU gives the same forces as the same sail
/// model with the angle in the builder, also for a wing with a rotation axis away from the wing
fn wing_angle_input_gives_the_same_forces_as_the_angle_in_the_builder() {
    let parameters = parameters_with_offset_rotation_axis(0);

    let path = write_file("initial_wing_angle_forces", &parameters.to_string());

    let mut fmu = initialized_fmu(&path);

    let mut with_builder_angle = parameters["sail_model"][0].clone();

    with_builder_angle["lifting_line_simulation"]["line_force_model"]["local_wing_angles"] =
        json!([10_f64.to_radians()]);

    let mut reference = serde_json::from_value::<CompleteSailModelBuilder>(with_builder_angle)
        .unwrap()
        .build::<Dynamic>()
        .unwrap();

    for i in 0..4 {
        let time = i as f64 * TIME_STEP;

        fmu.do_step(time, TIME_STEP);

        assert_eq!(fmu.error_code, error_codes::OK);

        let wind_condition = inputs::wind_condition(true, fmu.wind_velocity, 90.0);
        let freestream_velocity = reference.true_wind_velocity(&wind_condition, time);

        let expected = reference.lifting_line_simulation.do_step(
            time, TIME_STEP, &freestream_velocity, FrameVector::zero()
        ).integrated_forces_sum();

        let force = SpatialVector::new(fmu.force_x, fmu.force_y, fmu.force_z);

        assert!(
            (force - expected).length() <= 1e-9 * (1.0 + expected.length()),
            "Step {}: force {:?}, expected {:?}", i, force, expected
        );
    }
}

#[test]
/// Without a controller, a change of the wing angle input after the first step moves the wing
/// with the wing angle rate from the change, unwrapped across ±180°
fn wing_angle_input_change_gives_a_wing_angle_rate() {
    let path = write_file(
        "wing_angle_input_change",
        &parameters_with_offset_rotation_axis(0).to_string()
    );

    let mut fmu = initialized_fmu(&path);

    fmu.local_wing_angle_1 = 179.0;
    fmu.do_step(0.0, TIME_STEP);

    assert_eq!(applied_motion(&fmu).wing_angle_rates, vec![0.0]);

    fmu.local_wing_angle_1 = -179.0;
    fmu.do_step(TIME_STEP, TIME_STEP);

    assert_eq!(fmu.error_code, error_codes::OK);

    let rate = applied_motion(&fmu).wing_angle_rates[0];
    let expected = 2_f64.to_radians() / TIME_STEP;

    assert!((rate - expected).abs() < 1e-9, "rate {}, expected {}", rate, expected);
}

/// An FMU with the moving average filter on the motion input, with the given window size
fn filtered_fmu(test_name: &str, window_size: usize) -> StormbirdLiftingLineDynamic {
    let mut filtered = parameters(2);
    filtered["input_moving_average_window_size"] = json!(window_size);

    let path = write_file(test_name, &filtered.to_string());

    initialized_fmu(&path)
}

#[test]
/// The calculated motion velocities and the residuals check the raw input, before the moving
/// average filter: a consistent heave motion with variable time steps gives the input velocity and
/// no residual. The filtered heave, at times 0, 1 and 3 s, is 0, 0.5 and 2 m, with a finite
/// difference of 0.75 m/s in the last step, while the filtered velocity is 1 m/s.
fn motion_diagnostics_check_the_raw_input_with_variable_time_steps() {
    let mut fmu = filtered_fmu("diagnostics_variable_time_steps", 2);

    fmu.velocity_heave = 1.0;

    for (i, time) in [0.0, 1.0, 3.0].iter().enumerate() {
        let time_step = if i == 0 { 1.0 } else { 2.0 };

        fmu.heave = *time;
        fmu.do_step(*time, time_step);

        assert_eq!(fmu.error_code, error_codes::OK);

        if i > 0 {
            assert!(
                (fmu.calculated_motion_velocity_linear_z - 1.0).abs() < 1e-9,
                "step {}: calculated heave velocity {}", i, fmu.calculated_motion_velocity_linear_z
            );
            assert!(
                fmu.motion_consistency_residual_linear < 1e-9,
                "step {}: residual {}", i, fmu.motion_consistency_residual_linear
            );
        }
    }
}

#[test]
/// With a constant time step, the moving average filter gives a filtered pose and velocity that
/// are not consistent while the window fills, but the diagnostics check the raw input, so a
/// consistent heave and yaw motion gives the input velocities and no residuals from the second
/// step
fn motion_diagnostics_check_the_raw_input_while_the_filter_window_fills() {
    let mut fmu = filtered_fmu("diagnostics_window_fills", 5);

    let heave_velocity = 0.5;
    let yaw_rate = 20.0;

    fmu.velocity_heave = heave_velocity;
    fmu.angular_velocity_yaw = yaw_rate;

    for i in 0..8 {
        let time = i as f64 * TIME_STEP;

        fmu.heave = heave_velocity * time;
        fmu.rotation_z = yaw_rate * time;
        fmu.do_step(time, TIME_STEP);

        assert_eq!(fmu.error_code, error_codes::OK);

        if i > 0 {
            assert!(
                (fmu.calculated_motion_velocity_linear_z - heave_velocity).abs() < 1e-9,
                "step {}: calculated heave velocity {}", i, fmu.calculated_motion_velocity_linear_z
            );
            assert!(
                (fmu.calculated_motion_velocity_angular_z - yaw_rate).abs() < 1e-9,
                "step {}: calculated yaw rate {}", i, fmu.calculated_motion_velocity_angular_z
            );
            assert!(
                fmu.motion_consistency_residual_linear < 1e-9,
                "step {}: linear residual {}", i, fmu.motion_consistency_residual_linear
            );
            assert!(
                fmu.motion_consistency_residual_angular < 1e-9,
                "step {}: angular residual {}", i, fmu.motion_consistency_residual_angular
            );
        }
    }
}

#[test]
/// Inconsistent inputs still give a residual with the filter: a heave velocity with the wrong sign
/// gives a residual of twice the velocity
fn inconsistent_input_gives_a_residual_with_the_filter() {
    let mut fmu = filtered_fmu("diagnostics_inconsistent", 3);

    fmu.velocity_heave = -1.0;

    for i in 0..5 {
        let time = i as f64 * TIME_STEP;

        fmu.heave = time;
        fmu.do_step(time, TIME_STEP);

        assert_eq!(fmu.error_code, error_codes::OK);

        if i > 0 {
            assert!(
                (fmu.motion_consistency_residual_linear - 2.0).abs() < 1e-9,
                "step {}: residual {}", i, fmu.motion_consistency_residual_linear
            );
        }
    }
}

/// The names and values of all the outputs that are not zero, apart from the error code. The names
/// are read from the model description embedded in the library, so that every output is checked,
/// also outputs that are added later, and the values from the debug output of the FMU.
fn non_zero_outputs(fmu: &StormbirdLiftingLineDynamic) -> Vec<String> {
    let description = String::from_utf8_lossy(&crate::FMU_FROM_STRUCT_EMBEDDED_MODEL_DESCRIPTION);

    let debug = format!("{:?}", fmu);

    // The fields of the FMU itself come before the FMU information and the private fields
    let fields = &debug[..debug.find(", fmu_info:").expect("The FMU information is missing")];

    let output_names: Vec<&str> = description.lines()
        .filter(|line| line.contains("causality=\"output\""))
        .map(|line| line.split("name=\"").nth(1).unwrap().split('"').next().unwrap())
        .collect();

    assert!(output_names.len() > 50, "Too few outputs found: {:?}", output_names);

    output_names.into_iter()
        .filter(|name| *name != "error_code")
        .filter_map(|name| {
            let key = format!(" {}: ", name);
            let start = fields.find(&key).unwrap_or_else(|| panic!("Output {} not found", name)) + key.len();
            let value = fields[start..].split([',', ' ']).next().unwrap();

            let is_zero = value.parse::<f64>().unwrap_or_else(|_| panic!("{}: {}", name, value)) == 0.0;

            (!is_zero).then(|| format!("{} = {}", name, value))
        })
        .collect()
}

#[test]
/// After an error, all the outputs apart from the error code are zero, including the index of the
/// active sail model and the motion debug outputs, also in the following time steps
fn all_outputs_are_zero_after_an_error() {
    let parameters = multiple_parameters(vec![sail_model_json(2, false), sail_model_json(2, false)]);

    let path = write_file("outputs_after_error", &parameters.to_string());

    let mut fmu = initialized_fmu_with_index(&path, 1);

    // Inconsistent heave input, so that the consistency residual is not zero
    fmu.velocity_heave = -1.0;

    for i in 0..3 {
        let time = i as f64 * TIME_STEP;

        fmu.heave = time;
        fmu.do_step(time, TIME_STEP);
    }

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.active_sail_model_index, 1);
    assert!(fmu.motion_consistency_residual_linear > 0.0);
    assert!(fmu.calculated_motion_velocity_linear_z != 0.0);
    assert!(force_magnitude(&fmu) > 0.0);

    fmu.sail_model_index = 5;

    for i in 3..5 {
        let time = i as f64 * TIME_STEP;

        fmu.heave = time;
        fmu.do_step(time, TIME_STEP);

        assert_eq!(fmu.error_code, error_codes::INVALID_SAIL_MODEL_INDEX);
        assert_eq!(non_zero_outputs(&fmu), Vec::<String>::new(), "step {}", i);
    }
}
