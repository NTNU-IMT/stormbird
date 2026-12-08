// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the FMU logic, by calling the FMU functions directly on the struct

use super::*;

use std::path::Path;

use serde_json::{json, Value};

use stormbird::lifting_line::simulation_builder::{SimulationBuilder, SimulationSettings};
use stormbird::line_force_model::builder::LineForceModelBuilder;
use stormbird::line_force_model::builder::single_wing::WingBuilder;
use stormbird::section_models::SectionModel;
use stormbird::section_models::foil::Foil;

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
    let folder = std::env::temp_dir().join("stormbird_lifting_line_fmu_tests").join(test_name);

    std::fs::create_dir_all(&folder).unwrap();

    let path = folder.join("parameters.json");

    std::fs::write(&path, content).unwrap();

    path
}

/// Creates the FMU with the parameters file at the given path, and exits the initialization mode
fn initialized_fmu(parameters_path: &Path) -> StormbirdLiftingLine {
    let mut fmu = StormbirdLiftingLine {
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

fn run_steps(fmu: &mut StormbirdLiftingLine, nr_steps: usize) {
    for i in 0..nr_steps {
        fmu.do_step(i as f64 * TIME_STEP, TIME_STEP);
    }
}

fn force_magnitude(fmu: &StormbirdLiftingLine) -> f64 {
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
    let mut fmu = StormbirdLiftingLine::default();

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
fn applied_motion(fmu: &StormbirdLiftingLine) -> stormbird::common_utils::motion::AppliedMotion {
    fmu.sail_model.as_ref().unwrap()
        .lifting_line_simulation.kinematics.previous_motion().unwrap().clone()
}

fn angular_velocity(fmu: &StormbirdLiftingLine) -> SpatialVector {
    applied_motion(fmu).angular_velocity_world().raw()
}

#[test]
/// In calm wind, the sails should still feel the apparent wind from the motion of the ship
fn calm_wind_with_moving_ship_gives_forces() {
    let path = write_file("calm_wind", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.wind_velocity = 0.0;

    for i in 0..5 {
        let time = i as f64 * TIME_STEP;

        fmu.translation_x = -6.0 * time;
        fmu.do_step(time, TIME_STEP);
    }

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!((fmu.calculated_motion_velocity_linear_x + 6.0).abs() < 1e-9);
    assert!(force_magnitude(&fmu) > 0.0);
}

#[test]
/// A non-zero position in the first time step should not give a velocity, as there is no previous
/// position
fn non_zero_initial_position_gives_no_velocity_spike() {
    let path = write_file("initial_position", &parameters(2).to_string());

    let mut far_away = initialized_fmu(&path);
    let mut at_origin = initialized_fmu(&path);

    for fmu in [&mut far_away, &mut at_origin] {
        fmu.rotation_z = 90.0;
    }

    far_away.translation_x = 1000.0;
    far_away.translation_y = -500.0;

    far_away.do_step(0.0, TIME_STEP);
    at_origin.do_step(0.0, TIME_STEP);

    assert_eq!(far_away.calculated_motion_velocity_linear_x, 0.0);
    assert_eq!(far_away.calculated_motion_velocity_angular_z, 0.0);

    // The wind only varies with height, so the forces should be the same
    let difference = SpatialVector::new(
        far_away.force_x - at_origin.force_x,
        far_away.force_y - at_origin.force_y,
        far_away.force_z - at_origin.force_z,
    );

    assert!(force_magnitude(&at_origin) > 0.0);
    assert!(difference.length() < 1e-6 * force_magnitude(&at_origin));
}

#[test]
/// The motion should be tracked while waiting for the simulation to start, so that the velocity is
/// correct in the first simulated time step
fn motion_is_tracked_while_waiting() {
    let mut waiting = parameters(2);
    waiting["number_of_iterations_before_building_model"] = json!(3);

    let path = write_file("waiting", &waiting.to_string());

    let mut fmu = initialized_fmu(&path);

    for i in 0..4 {
        let time = i as f64 * TIME_STEP;

        fmu.translation_x = 100.0 - 6.0 * time;
        fmu.do_step(time, TIME_STEP);
    }

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.model_steps_completed, 1);
    assert!((fmu.calculated_motion_velocity_linear_x + 6.0).abs() < 1e-9);
}

#[test]
/// With a heading of 90 degrees, the roll motion is around the x-axis of the ship, which points
/// along the global y-axis
fn roll_with_heading_gives_angular_velocity_around_the_ship_axis() {
    let path = write_file("roll_with_heading", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    let roll_rate_degrees = 2.0;

    fmu.rotation_z = 90.0;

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
/// An angular velocity input in the body fixed frame should be converted to the global frame
fn body_fixed_angular_velocity_input_is_converted_to_global() {
    let mut body_fixed = parameters(2);
    body_fixed["use_motion_velocity"] = json!(true);
    body_fixed["motion_velocity_in_body_fixed_frame"] = json!(true);

    let path = write_file("body_fixed_angular_velocity", &body_fixed.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.rotation_z = 90.0;
    fmu.motion_velocity_angular_x = 0.1_f64.to_degrees();

    run_steps(&mut fmu, 2);

    assert_eq!(fmu.error_code, error_codes::OK);

    let expected = SpatialVector::new(0.0, 0.1, 0.0);

    assert!(
        (angular_velocity(&fmu) - expected).length() < 1e-9,
        "angular velocity: {:?}", angular_velocity(&fmu)
    );
}

fn steady_state_parameters(nr_sails: usize) -> Value {
    let mut parameters = parameters(nr_sails);

    parameters["steady_state"] = json!(true);

    parameters
}

fn controller_json() -> Value {
    json!({
        "set_points": [{
            "apparent_wind_directions_data": [-3.2, 3.2],
            "angle_of_attack_data": [0.2, 0.2]
        }, {
            "apparent_wind_directions_data": [-3.2, 3.2],
            "angle_of_attack_data": [0.2, 0.2]
        }]
    })
}

fn force(fmu: &StormbirdLiftingLine) -> SpatialVector {
    SpatialVector::new(fmu.force_x, fmu.force_y, fmu.force_z)
}

#[test]
/// The steady state mode should give the same result as the steady state method of the complete
/// sail model, with the ship velocity from the linear motion velocity input
fn steady_state_mode_matches_the_complete_sail_model() {
    let parameters = steady_state_parameters(2);

    let path = write_file("steady_state_mode", &parameters.to_string());

    let mut fmu = initialized_fmu(&path);

    let ship_speed = 6.0;

    fmu.motion_velocity_linear_x = -ship_speed;
    fmu.controller_loading = 1.0;

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::OK);

    let mut model: CompleteSailModel = serde_json::from_value::<
        stormbird::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder
    >(parameters["sail_model"].clone()).unwrap().build().unwrap();

    model.set_local_wing_angles(&[10_f64.to_radians(), 10_f64.to_radians()]);

    let wind_condition = WindCondition {
        direction_coming_from: 90_f64.to_radians(),
        velocity_variation: VelocityVariation::PowerModel(PowerModel {
            reference_velocity: 8.0,
            reference_height: PowerModel::default_reference_height(),
            power_factor: PowerModel::default_power_factor(),
        }),
        parallel_gust: None,
        perpendicular_gust: None,
        vertical_gust: None,
    };

    let expected = model.simulate_steady_state_condition(&wind_condition, ship_speed, 1.0)
        .integrated_forces_sum();

    assert!(
        (force(&fmu) - expected).length() < 1e-6 * expected.length(),
        "FMU: {:?}, complete sail model: {:?}", force(&fmu), expected
    );
}

#[test]
/// In the steady state mode, the result should not depend on the time step or on earlier steps,
/// and the motion of the sails should not give any velocity
fn steady_state_mode_is_independent_of_time() {
    let mut parameters = steady_state_parameters(2);
    parameters["sail_model"]["controller"] = controller_json();

    let path = write_file("steady_state_time", &parameters.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.motion_velocity_linear_x = -6.0;
    fmu.controller_loading = 1.0;

    fmu.do_step(0.0, TIME_STEP);

    let first = force(&fmu);

    fmu.rotation_x = 5.0;
    fmu.do_step(TIME_STEP, 10.0 * TIME_STEP);

    fmu.rotation_x = 0.0;
    fmu.do_step(11.0 * TIME_STEP, 0.01);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.calculated_motion_velocity_angular_x, 0.0);
    assert!((force(&fmu) - first).length() < 1e-6 * first.length());
}

#[test]
fn steady_state_mode_with_optimized_loading() {
    let mut parameters = steady_state_parameters(2);
    parameters["sail_model"]["controller"] = controller_json();
    parameters["steady_state_optimize_loading"] = json!(true);

    let path = write_file("steady_state_optimize", &parameters.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.motion_velocity_linear_x = -6.0;
    fmu.controller_loading = 1.0;

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(force_magnitude(&fmu) > 0.0);
}

#[test]
fn inconsistent_steady_state_settings_give_errors() {
    let mut dynamic = steady_state_parameters(2);
    dynamic["sail_model"]["lifting_line_simulation"]["simulation_settings"] = json!({"Dynamic": {}});

    let path = write_file("steady_state_dynamic", &dynamic.to_string());

    assert_eq!(initialized_fmu(&path).error_code, 3);

    let mut optimize_only = parameters(2);
    optimize_only["steady_state_optimize_loading"] = json!(true);

    let path = write_file("optimize_without_steady_state", &optimize_only.to_string());

    assert_eq!(initialized_fmu(&path).error_code, 3);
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
fn initialized_fmu_with_index(parameters_path: &Path, index: i32) -> StormbirdLiftingLine {
    let mut fmu = StormbirdLiftingLine {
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
fn run_steps_from(fmu: &mut StormbirdLiftingLine, start: usize, nr_steps: usize) {
    for i in start..start + nr_steps {
        fmu.do_step(i as f64 * TIME_STEP, TIME_STEP);
    }
}

/// The force, moment, power and measurement outputs, to compare two FMUs
fn all_force_outputs(fmu: &StormbirdLiftingLine) -> Vec<f64> {
    vec![
        fmu.force_x, fmu.force_y, fmu.force_z, fmu.moment_x, fmu.moment_y, fmu.moment_z,
        fmu.force_sail_1_x, fmu.force_sail_1_y, fmu.force_sail_2_x, fmu.force_sail_2_y,
        fmu.input_power, fmu.angle_of_attack_measurement_1, fmu.angle_of_attack_measurement_2,
    ]
}

fn assert_same_outputs(a: &StormbirdLiftingLine, b: &StormbirdLiftingLine) {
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
/// The motion of the ship is continuous across a switch, so the velocity from finite differences
/// should be correct also in the first time step after the switch
fn motion_is_continuous_across_a_switch() {
    let parameters = multiple_parameters(vec![sail_model_json(2, false), sail_model_json(1, false)]);

    let path = write_file("switch_motion", &parameters.to_string());

    let mut fmu = initialized_fmu_with_index(&path, 0);

    fmu.rotation_z = 90.0;

    for i in 0..6 {
        let time = i as f64 * TIME_STEP;

        if i == 3 {
            fmu.sail_model_index = 1;
        }

        fmu.translation_x = 1000.0 - 6.0 * time;
        fmu.do_step(time, TIME_STEP);

        if i > 0 {
            assert!(
                (fmu.calculated_motion_velocity_linear_x + 6.0).abs() < 1e-9,
                "time step {}: velocity {}", i, fmu.calculated_motion_velocity_linear_x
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
        ("check_invalid_model", vec![sail_model_json(1, false), invalid_model], false, 3),
        (
            "check_too_many_sails",
            vec![sail_model_json(1, false), sail_model_json(MAX_NR_SAILS + 1, false)],
            false,
            error_codes::TOO_MANY_SAILS
        ),
        (
            "check_steady_state",
            vec![sail_model_json(1, false), sail_model_json(1, true)],
            true,
            3
        ),
    ];

    for (name, sail_models, steady_state, expected_code) in cases {
        let mut parameters = multiple_parameters(sail_models);
        parameters["steady_state"] = json!(steady_state);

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

/// The translation of the sails, from the pose of the sail model
fn translation(fmu: &StormbirdLiftingLine) -> SpatialVector {
    fmu.sail_model.as_ref().unwrap().lifting_line_simulation.line_force_model.pose.translation().raw()
}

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

    fmu.translation_x = 2.0;
    fmu.do_step(TIME_STEP, TIME_STEP);

    assert_eq!(fmu.translation_x, 2.0);
    assert!((translation(&fmu)[0] - 1.0).abs() < 1e-12);

    // The input is not set again by the importer
    fmu.do_step(2.0 * TIME_STEP, TIME_STEP);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.translation_x, 2.0);
    assert!(
        (translation(&fmu)[0] - 2.0).abs() < 1e-12,
        "filtered translation: {}", translation(&fmu)[0]
    );
}

#[test]
/// The filtered heading should be continuous across +/- 180 degrees, without a false angular
/// velocity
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

    // The filtered heading changes from 179 to 180 degrees in one time step
    let expected = 1_f64.to_radians() / TIME_STEP;

    assert!(
        (fmu.calculated_motion_velocity_angular_z - expected).abs() < 1e-9,
        "angular velocity: {}, expected: {}", fmu.calculated_motion_velocity_angular_z, expected
    );
}

#[test]
/// The finite differences should use the time since the previous step, rather than the upcoming
/// communication step size, which can be different with variable step sizes
fn finite_differences_use_the_time_since_the_previous_step() {
    let path = write_file("variable_step_size", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.do_step(0.0, 0.1);

    fmu.translation_x = 0.1;
    fmu.do_step(0.1, 0.2);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(
        (fmu.calculated_motion_velocity_linear_x - 1.0).abs() < 1e-9,
        "velocity: {}", fmu.calculated_motion_velocity_linear_x
    );
}

#[test]
/// The time since the previous step should be scaled with the time model scale
fn finite_differences_use_the_scaled_time_since_the_previous_step() {
    let path = write_file("variable_step_size_scaled", &parameters(2).to_string());

    let mut fmu = StormbirdLiftingLine {
        parameters_path: path.to_string_lossy().to_string(),
        time_model_scale: 100.0,
        wind_velocity: 8.0,
        wind_direction_coming_from: 90.0,
        ..Default::default()
    };

    fmu.exit_initialization_mode();

    fmu.do_step(0.0, 0.1);

    // The time since the previous step is 0.1 s in model scale, which is 1 s in full scale
    fmu.translation_x = 1.0;
    fmu.do_step(0.1, 0.2);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(
        (fmu.calculated_motion_velocity_linear_x - 1.0).abs() < 1e-9,
        "velocity: {}", fmu.calculated_motion_velocity_linear_x
    );
}

#[test]
/// A time that does not increase falls back to the communication step size, rather than giving a
/// division by zero
fn repeated_time_uses_the_communication_step_size() {
    let path = write_file("repeated_time", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.do_step(0.0, TIME_STEP);

    fmu.translation_x = 0.1;
    fmu.do_step(0.0, TIME_STEP);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!((fmu.calculated_motion_velocity_linear_x - 1.0).abs() < 1e-9);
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

    let times = [0.0, 0.1, 0.3, 0.4, 0.6, 0.7, 0.9];

    for (i, time) in times.iter().enumerate() {
        // FMU a gets the actual step sizes, while FMU b gets a constant step size after the first
        // step
        let step_size_a = times.get(i + 1).map_or(0.1, |next| next - time);
        let step_size_b = if i == 0 { step_size_a } else { 0.05 };

        for (fmu, step_size) in [(&mut fmu_a, step_size_a), (&mut fmu_b, step_size_b)] {
            fmu.translation_x = -6.0 * time;
            fmu.rotation_x = 2.0 * (3.0 * time).sin();

            fmu.do_step(*time, step_size);
        }
    }

    assert_eq!(fmu_a.error_code, error_codes::OK);
    assert_eq!(fmu_b.error_code, error_codes::OK);
    assert!(force_magnitude(&fmu_a) > 0.0);
    assert!((fmu_a.calculated_motion_velocity_linear_x + 6.0).abs() < 1e-9);

    assert_same_outputs(&fmu_a, &fmu_b);
}
