// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the steady FMU, by calling the FMU functions directly on the struct

use super::*;

use std::path::{Path, PathBuf};

use serde_json::{json, Value};

use stormbird::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder;
use stormbird::lifting_line::simulation_builder::{SimulationBuilder, SimulationSettings};
use stormbird::line_force_model::builder::LineForceModelBuilder;
use stormbird::line_force_model::builder::single_wing::WingBuilder;
use stormbird::section_models::SectionModel;
use stormbird::section_models::foil::Foil;
use stormbird::wind::wind_condition::WindCondition;

const TIME_STEP: f64 = 0.1;
const SHIP_SPEED: f64 = 6.0;

/// Lifting line simulation with the given number of sails, with quasi-steady settings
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

/// A sail model without controller, with dynamic or quasi-steady settings
fn sail_model_json(nr_sails: usize, dynamic: bool) -> Value {
    let mut simulation = serde_json::to_value(simulation_builder(nr_sails)).unwrap();

    if dynamic {
        simulation["simulation_settings"] = json!({"Dynamic": {}});
    }

    json!({ "lifting_line_simulation": simulation })
}

/// A controller for two sails, with a constant angle of attack
fn controller_json() -> Value {
    let set_point = json!({
        "apparent_wind_directions_data": [-3.2, 3.2],
        "angle_of_attack_data": [0.2, 0.2]
    });

    json!({ "set_points": [set_point.clone(), set_point] })
}

/// Parameters with a sail model without controller and wind environment, which are optional
fn parameters(nr_sails: usize) -> Value {
    json!({
        "sail_model": sail_model_json(nr_sails, false),
        "angles_in_degrees": true,
    })
}

/// Parameters with two sails and a controller
fn parameters_with_controller() -> Value {
    let mut parameters = parameters(2);

    parameters["sail_model"]["controller"] = controller_json();

    parameters
}

/// Parameters with a list of sail models
fn multiple_parameters(sail_models: Vec<Value>) -> Value {
    json!({
        "sail_model": sail_models,
        "angles_in_degrees": true,
    })
}

/// Writes the content to a file in a temporary folder that is unique for each test
fn write_file(test_name: &str, content: &str) -> PathBuf {
    let folder = std::env::temp_dir().join("stormbird_lifting_line_steady_fmu_tests").join(test_name);

    std::fs::create_dir_all(&folder).unwrap();

    let path = folder.join("parameters.json");

    std::fs::write(&path, content).unwrap();

    path
}

/// Creates the FMU with the parameters file at the given path, and the given sail model index, and
/// exits the initialization mode
fn initialized_fmu_with_index(parameters_path: &Path, index: i32) -> StormbirdLiftingLineSteady {
    let mut fmu = StormbirdLiftingLineSteady {
        parameters_path: parameters_path.to_string_lossy().to_string(),
        wind_velocity: 8.0,
        wind_direction_coming_from: 90.0,
        ship_speed: SHIP_SPEED,
        local_wing_angle_1: 10.0,
        local_wing_angle_2: 10.0,
        controller_loading: 1.0,
        sail_model_index: index,
        ..Default::default()
    };

    fmu.exit_initialization_mode();

    fmu
}

fn initialized_fmu(parameters_path: &Path) -> StormbirdLiftingLineSteady {
    initialized_fmu_with_index(parameters_path, 0)
}

fn run_steps(fmu: &mut StormbirdLiftingLineSteady, nr_steps: usize) {
    for i in 0..nr_steps {
        fmu.do_step(i as f64 * TIME_STEP, TIME_STEP);
    }
}

fn force(fmu: &StormbirdLiftingLineSteady) -> SpatialVector {
    SpatialVector::new(fmu.force_x, fmu.force_y, fmu.force_z)
}

fn moment(fmu: &StormbirdLiftingLineSteady) -> SpatialVector {
    SpatialVector::new(fmu.moment_x, fmu.moment_y, fmu.moment_z)
}

fn force_magnitude(fmu: &StormbirdLiftingLineSteady) -> f64 {
    force(fmu).length()
}

fn assert_close(a: SpatialVector, b: SpatialVector) {
    assert!(
        (a - b).length() <= 1e-9 * (1.0 + b.length()),
        "{:?} differs from {:?}", a, b
    );
}

/// The wind condition that the FMU builds from the inputs in degrees
fn wind_condition(velocity: f64, direction_degrees: f64) -> WindCondition {
    inputs::wind_condition(true, velocity, direction_degrees)
}

/// The steady sail model from the parameters, with the pose of the FMU inputs, in degrees
fn sail_model(parameters: &Value, rotation_degrees: [f64; 3]) -> CompleteSailModel<Steady> {
    let mut model = serde_json::from_value::<CompleteSailModelBuilder>(parameters["sail_model"].clone())
        .unwrap()
        .build::<Steady>()
        .unwrap();

    let rotation_type = model.lifting_line_simulation.line_force_model.rotation_type;

    model.set_pose(PoseInput::from_euler_angles(
        SpatialVector::default(),
        SpatialVector::from(rotation_degrees.map(f64::to_radians)),
        rotation_type,
    ));

    model.set_local_wing_angles(&[10_f64.to_radians(), 10_f64.to_radians()]);

    model
}

#[test]
fn valid_input_gives_forces_and_no_error() {
    let path = write_file("valid_input", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    assert_eq!(fmu.error_code, error_codes::OK);

    run_steps(&mut fmu, 2);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(force_magnitude(&fmu) > 0.0);
    assert!(fmu.force_sail_2_y.abs() > 0.0);
    assert_eq!(fmu.force_sail_3_y, 0.0);
    assert!(fmu.velocity_measurement_1 > 0.0);
    assert!(fmu.angle_of_attack_measurement_1.abs() > 1.0, "The angle should be in degrees");
    assert_eq!(fmu.active_sail_model_index, 0);
}

#[test]
/// The FMU should give the same result as the steady `simulate` of the complete sail model, in the
/// body frame, also with a rotated pose
fn the_result_matches_the_complete_sail_model() {
    let parameters = parameters_with_controller();

    for optimize_loading in [false, true] {
        let mut parameters = parameters.clone();
        parameters["optimize_loading"] = json!(optimize_loading);

        let path = write_file(&format!("matches_optimize_{}", optimize_loading), &parameters.to_string());

        let mut fmu = initialized_fmu(&path);

        fmu.rotation_x = 3.0;
        fmu.rotation_z = 20.0;

        run_steps(&mut fmu, 1);

        assert_eq!(fmu.error_code, error_codes::OK);

        let mut model = sail_model(&parameters, [3.0, 0.0, 20.0]);

        let wind = wind_condition(8.0, 90.0);

        let expected = if optimize_loading {
            model.simulate_optimal(&wind, SHIP_SPEED, 1.0)
        } else {
            model.simulate(&wind, SHIP_SPEED, 1.0)
        };

        assert_close(force(&fmu), expected.integrated_forces_sum());
        assert_close(moment(&fmu), expected.integrated_moments_sum());
    }

    // Without a controller, the wing angles from the inputs are used
    let mut fmu = initialized_fmu(&write_file("matches_no_controller", &self::parameters(2).to_string()));

    run_steps(&mut fmu, 1);

    let expected = sail_model(&self::parameters(2), [0.0; 3])
        .simulate(&wind_condition(8.0, 90.0), SHIP_SPEED, 1.0);

    assert_close(force(&fmu), expected.integrated_forces_sum());
}

#[test]
/// The result should not depend on the time, the time step or on earlier steps
fn the_result_is_independent_of_time_and_earlier_steps() {
    let path = write_file("independent_of_time", &parameters_with_controller().to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.do_step(0.0, TIME_STEP);

    let first = force(&fmu);

    fmu.rotation_x = 5.0;
    fmu.wind_direction_coming_from = 45.0;
    fmu.ship_speed = 2.0;
    fmu.do_step(TIME_STEP, 10.0 * TIME_STEP);

    assert!((force(&fmu) - first).length() > 1e-3 * first.length());

    fmu.rotation_x = 0.0;
    fmu.wind_direction_coming_from = 90.0;
    fmu.ship_speed = SHIP_SPEED;
    fmu.do_step(11.0 * TIME_STEP, 0.01);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_close(force(&fmu), first);
}

#[test]
/// The outputs are in the body frame, so a heading turns the wind, but not the forces, when the
/// wind turns with the ship
fn the_outputs_are_in_the_body_frame() {
    let path = write_file("body_frame", &parameters(2).to_string());

    let mut fmu_heading = initialized_fmu(&path);
    let mut fmu_no_heading = initialized_fmu(&path);

    // The wind comes from 90 degrees relative to the ship in both cases. The wind direction is
    // positive around the wind rotation axis of the wind environment, which is -z by default, and
    // the heading around +z.
    fmu_heading.rotation_z = 30.0;
    fmu_heading.wind_direction_coming_from = 60.0;

    run_steps(&mut fmu_heading, 1);
    run_steps(&mut fmu_no_heading, 1);

    assert_eq!(fmu_heading.error_code, error_codes::OK);
    assert!(force_magnitude(&fmu_no_heading) > 0.0);

    assert_close(force(&fmu_heading), force(&fmu_no_heading));
    assert_close(moment(&fmu_heading), moment(&fmu_no_heading));
    assert!((fmu_heading.apparent_wind_direction_measurement_1 -
        fmu_no_heading.apparent_wind_direction_measurement_1).abs() < 1e-9);
}

#[test]
/// The sails feel the ship speed, so a moving ship in calm wind gives forces, and no wind and no
/// ship speed gives zero outputs without an error
fn calm_wind_and_ship_speed() {
    let path = write_file("calm_wind", &parameters(2).to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.wind_velocity = 0.0;

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!(force_magnitude(&fmu) > 0.0);
    // The measured velocity also contains the induced velocities, so it is only close to the ship
    // speed
    assert!(
        (fmu.velocity_measurement_1 - SHIP_SPEED).abs() < 0.2 * SHIP_SPEED,
        "velocity: {}", fmu.velocity_measurement_1
    );

    fmu.ship_speed = 0.0;

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(force_magnitude(&fmu), 0.0);
    assert_eq!(fmu.velocity_measurement_1, 0.0);
}

#[test]
fn input_power_is_given_as_output() {
    let mut with_power = parameters(2);

    with_power["sail_model"]["lifting_line_simulation"]["line_force_model"]["wing_builders"][0]
        ["input_power_model"] = json!("DirectFromInternalState");

    let path = write_file("input_power", &with_power.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.section_models_internal_state_1 = 5000.0;

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert!((fmu.input_power_sail_1 - 5000.0).abs() < 1e-9);
    assert_eq!(fmu.input_power_sail_2, 0.0);
    assert!((fmu.input_power - 5000.0).abs() < 1e-9);
}

#[test]
/// The input power and the internal state do not depend on the flow, and are given as outputs also
/// without wind and ship speed
fn input_power_and_internal_state_without_flow() {
    let mut with_power = parameters(2);

    with_power["sail_model"]["lifting_line_simulation"]["line_force_model"]["wing_builders"][0]
        ["input_power_model"] = json!("DirectFromInternalState");

    let path = write_file("input_power_without_flow", &with_power.to_string());

    let mut fmu = initialized_fmu(&path);

    fmu.wind_velocity = 0.0;
    fmu.ship_speed = 0.0;
    fmu.section_models_internal_state_1 = 5000.0;

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(force_magnitude(&fmu), 0.0);
    assert!((fmu.input_power_sail_1 - 5000.0).abs() < 1e-9);
    assert_eq!(fmu.input_power_sail_2, 0.0);
    assert!((fmu.input_power - 5000.0).abs() < 1e-9);
    assert!((fmu.controller_section_models_internal_state_1 - 5000.0).abs() < 1e-9);
    assert_eq!(fmu.controller_section_models_internal_state_3, 0.0);
}

#[test]
/// Without flow, the measured flow direction is not defined, so the controller is not used, and
/// the sail settings from the previous step are kept, also with optimization of the loading
fn controller_holds_the_settings_without_flow() {
    for optimize_loading in [false, true] {
        let mut with_controller = parameters_with_controller();

        with_controller["optimize_loading"] = json!(optimize_loading);

        let path = write_file(
            &format!("controller_without_flow_{}", optimize_loading),
            &with_controller.to_string()
        );

        let mut fmu = initialized_fmu(&path);

        let wing_angles = |fmu: &StormbirdLiftingLineSteady| {
            fmu.sail_model.as_ref().unwrap().lifting_line_simulation.line_force_model
                .local_wing_angles.clone()
        };

        run_steps(&mut fmu, 1);

        let angles_with_flow = wing_angles(&fmu);

        fmu.wind_velocity = 0.0;
        fmu.ship_speed = 0.0;

        run_steps(&mut fmu, 2);

        assert_eq!(fmu.error_code, error_codes::OK);
        assert_eq!(force_magnitude(&fmu), 0.0);
        assert_eq!(wing_angles(&fmu), angles_with_flow);
    }
}

// ------------------------------------------------------------------------------------------------
// Errors
// ------------------------------------------------------------------------------------------------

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

    // Unknown fields, including the parameters of the dynamic FMU
    for field in ["unknown_field", "steady_state", "use_motion_velocity", "number_of_iterations_before_building_model"] {
        let mut unknown_field = parameters(2);
        unknown_field[field] = json!(1);

        let path = write_file(&format!("unknown_field_{}", field), &unknown_field.to_string());

        assert_eq!(initialized_fmu(&path).error_code, 2, "{}", field);
    }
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
/// A steady simulation can only use the quasi-steady wake, which is checked when the sail model is
/// built, also for every model in a list
fn dynamic_settings_give_an_error() {
    let dynamic = json!({ "sail_model": sail_model_json(2, true) });

    let path = write_file("dynamic_settings", &dynamic.to_string());

    assert_eq!(initialized_fmu(&path).error_code, 3);

    let list = multiple_parameters(vec![sail_model_json(1, false), sail_model_json(1, true)]);

    let path = write_file("dynamic_settings_list", &list.to_string());

    assert_eq!(initialized_fmu(&path).error_code, 3);
}

#[test]
fn too_many_sails_gives_an_error() {
    let path = write_file("too_many_sails", &parameters(MAX_NR_SAILS + 1).to_string());

    assert_eq!(initialized_fmu(&path).error_code, error_codes::TOO_MANY_SAILS);
}

#[test]
fn step_without_initialization_gives_an_error() {
    let mut fmu = StormbirdLiftingLineSteady::default();

    fmu.do_step(0.0, TIME_STEP);

    assert_eq!(fmu.error_code, error_codes::MODEL_NOT_INITIALIZED);
}

#[test]
fn errors_during_simulation_are_latched() {
    let path = write_file("latched_error", &parameters(2).to_string());

    for invalid_input in ["wind_velocity", "ship_speed", "rotation_z"] {
        let mut fmu = initialized_fmu(&path);

        run_steps(&mut fmu, 1);

        assert!(force_magnitude(&fmu) > 0.0);

        match invalid_input {
            "wind_velocity" => fmu.wind_velocity = f64::NAN,
            "ship_speed" => fmu.ship_speed = f64::NAN,
            _ => fmu.rotation_z = f64::NAN,
        }

        run_steps(&mut fmu, 1);

        assert_eq!(fmu.error_code, error_codes::NON_FINITE_INPUT, "{}", invalid_input);
        assert_eq!(force_magnitude(&fmu), 0.0);
        assert_eq!(fmu.velocity_measurement_1, 0.0);
        assert_eq!(fmu.input_power, 0.0);

        // The model is not simulated again, even if the input is valid
        fmu.wind_velocity = 8.0;
        fmu.ship_speed = SHIP_SPEED;
        fmu.rotation_z = 0.0;

        run_steps(&mut fmu, 1);

        assert_eq!(fmu.error_code, error_codes::NON_FINITE_INPUT);
        assert_eq!(force_magnitude(&fmu), 0.0);
    }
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

// ------------------------------------------------------------------------------------------------
// Multiple sail models
// ------------------------------------------------------------------------------------------------

#[test]
fn the_sail_model_index_selects_the_model() {
    let parameters = multiple_parameters(vec![sail_model_json(2, false), sail_model_json(1, false)]);

    let path = write_file("select_model", &parameters.to_string());

    let mut first = initialized_fmu_with_index(&path, 0);
    let mut second = initialized_fmu_with_index(&path, 1);

    run_steps(&mut first, 1);
    run_steps(&mut second, 1);

    assert_eq!(first.error_code, error_codes::OK);
    assert_eq!(second.error_code, error_codes::OK);

    assert_eq!(first.active_sail_model_index, 0);
    assert_eq!(second.active_sail_model_index, 1);

    assert!(first.force_sail_2_y.abs() > 0.0);
    assert!(second.force_sail_1_y.abs() > 0.0);
    assert_eq!(second.force_sail_2_y, 0.0);
}

#[test]
/// A switch gives the same result as a fresh FMU with the new model, and the outputs of sails that
/// are not in the new model are zero
fn switching_gives_the_same_result_as_a_fresh_start() {
    let mut with_controller = sail_model_json(2, false);
    with_controller["controller"] = controller_json();

    let parameters = multiple_parameters(vec![with_controller, sail_model_json(1, false)]);

    let path = write_file("switch", &parameters.to_string());

    let mut switched = initialized_fmu_with_index(&path, 0);

    run_steps(&mut switched, 2);

    assert!(switched.force_sail_2_y.abs() > 0.0);

    switched.sail_model_index = 1;

    let mut fresh = initialized_fmu_with_index(&path, 1);

    run_steps(&mut switched, 1);
    run_steps(&mut fresh, 1);

    assert_eq!(switched.error_code, error_codes::OK);
    assert_eq!(switched.active_sail_model_index, 1);
    assert_close(force(&switched), force(&fresh));
    assert_eq!(switched.force_sail_2_y, 0.0);
    assert_eq!(switched.moment_sail_2_x, 0.0);
    assert_eq!(switched.velocity_measurement_2, 0.0);

    // Switching back gives the same result as a fresh copy of the first model
    switched.sail_model_index = 0;

    let mut fresh_first = initialized_fmu_with_index(&path, 0);

    run_steps(&mut switched, 1);
    run_steps(&mut fresh_first, 1);

    assert_close(force(&switched), force(&fresh_first));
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
    let mut fmu = initialized_fmu(&path);

    run_steps(&mut fmu, 1);

    fmu.sail_model_index = -1;

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::INVALID_SAIL_MODEL_INDEX);
    assert_eq!(force_magnitude(&fmu), 0.0);

    // A single sail model only has index zero
    let path = write_file("invalid_index_single", &self::parameters(2).to_string());

    assert_eq!(
        initialized_fmu_with_index(&path, 1).error_code, error_codes::INVALID_SAIL_MODEL_INDEX
    );
}

/// The names and values of all the outputs that are not zero, apart from the error code. The names
/// are read from the model description embedded in the library, so that every output is checked,
/// also outputs that are added later, and the values from the debug output of the FMU.
fn non_zero_outputs(fmu: &StormbirdLiftingLineSteady) -> Vec<String> {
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
/// active sail model, also in the following time steps
fn all_outputs_are_zero_after_an_error() {
    let parameters = multiple_parameters(vec![sail_model_json(2, false), sail_model_json(2, false)]);

    let path = write_file("outputs_after_error", &parameters.to_string());

    let mut fmu = initialized_fmu_with_index(&path, 1);

    run_steps(&mut fmu, 1);

    assert_eq!(fmu.error_code, error_codes::OK);
    assert_eq!(fmu.active_sail_model_index, 1);
    assert!(force_magnitude(&fmu) > 0.0);

    fmu.sail_model_index = 5;

    for _ in 0..2 {
        run_steps(&mut fmu, 1);

        assert_eq!(fmu.error_code, error_codes::INVALID_SAIL_MODEL_INDEX);
        assert_eq!(non_zero_outputs(&fmu), Vec::<String>::new());
    }
}
