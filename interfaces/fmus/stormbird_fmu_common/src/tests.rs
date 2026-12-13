// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use std::f64::consts::PI;
use std::path::Path;

use stormath::spatial_vector::SpatialVector;

use stormbird::common_utils::simulation_mode::{Dynamic, Steady};
use stormbird::controller::input::ControllerInput;

use crate::MAX_NR_SAILS;
use crate::error_codes;
use crate::inputs::*;
use crate::outputs::FmuOutputs;
use crate::sail_models::*;

#[test]
fn wind_direction_is_wrapped() {
    assert!((wind_direction(true, 270.0) - (-0.5 * PI)).abs() < 1e-12);
    assert!((wind_direction(true, -270.0) - 0.5 * PI).abs() < 1e-12);
    assert!((wind_direction(false, 1.0) - 1.0).abs() < 1e-12);
}

#[test]
fn angles_are_converted() {
    assert!((input_angle(true, 180.0) - PI).abs() < 1e-12);
    assert_eq!(input_angle(false, 2.0), 2.0);
    assert!((output_angle(true, PI) - 180.0).abs() < 1e-12);
    assert_eq!(output_angle(false, 2.0), 2.0);
}

#[derive(Default)]
struct Inputs {
    local_wing_angle_1: f64, local_wing_angle_2: f64, local_wing_angle_3: f64,
    local_wing_angle_4: f64, local_wing_angle_5: f64, local_wing_angle_6: f64,
    local_wing_angle_7: f64, local_wing_angle_8: f64, local_wing_angle_9: f64,
    local_wing_angle_10: f64,
    section_models_internal_state_1: f64, section_models_internal_state_2: f64,
    section_models_internal_state_3: f64, section_models_internal_state_4: f64,
    section_models_internal_state_5: f64, section_models_internal_state_6: f64,
    section_models_internal_state_7: f64, section_models_internal_state_8: f64,
    section_models_internal_state_9: f64, section_models_internal_state_10: f64,
}

#[test]
fn wing_inputs_are_taken_for_the_sails_in_the_model() {
    let inputs = Inputs {
        local_wing_angle_1: 90.0,
        local_wing_angle_2: 180.0,
        local_wing_angle_10: 1.0,
        section_models_internal_state_1: 3.0,
        section_models_internal_state_2: 4.0,
        ..Default::default()
    };

    let angles = local_wing_angles(true, &crate::local_wing_angle_inputs!(inputs), 2);

    assert_eq!(angles.len(), 2);
    assert!((angles[0] - 0.5 * PI).abs() < 1e-12);
    assert!((angles[1] - PI).abs() < 1e-12);

    let all_angles = crate::local_wing_angle_inputs!(inputs);
    assert_eq!(all_angles[9], 1.0);

    let states = section_models_internal_states(
        &crate::section_models_internal_state_inputs!(inputs), 1
    );

    assert_eq!(states, vec![3.0]);
}

/// A structure with the output fields of an FMU, written as in the FMUs
#[derive(Default)]
struct Outputs {
    force_x: f64, force_y: f64, force_z: f64, moment_x: f64, moment_y: f64, moment_z: f64,
    force_sail_1_x: f64, force_sail_1_y: f64, force_sail_1_z: f64,
    moment_sail_1_x: f64, moment_sail_1_y: f64, moment_sail_1_z: f64,
    force_sail_2_x: f64, force_sail_2_y: f64, force_sail_2_z: f64,
    moment_sail_2_x: f64, moment_sail_2_y: f64, moment_sail_2_z: f64,
    force_sail_3_x: f64, force_sail_3_y: f64, force_sail_3_z: f64,
    moment_sail_3_x: f64, moment_sail_3_y: f64, moment_sail_3_z: f64,
    force_sail_4_x: f64, force_sail_4_y: f64, force_sail_4_z: f64,
    moment_sail_4_x: f64, moment_sail_4_y: f64, moment_sail_4_z: f64,
    force_sail_5_x: f64, force_sail_5_y: f64, force_sail_5_z: f64,
    moment_sail_5_x: f64, moment_sail_5_y: f64, moment_sail_5_z: f64,
    force_sail_6_x: f64, force_sail_6_y: f64, force_sail_6_z: f64,
    moment_sail_6_x: f64, moment_sail_6_y: f64, moment_sail_6_z: f64,
    force_sail_7_x: f64, force_sail_7_y: f64, force_sail_7_z: f64,
    moment_sail_7_x: f64, moment_sail_7_y: f64, moment_sail_7_z: f64,
    force_sail_8_x: f64, force_sail_8_y: f64, force_sail_8_z: f64,
    moment_sail_8_x: f64, moment_sail_8_y: f64, moment_sail_8_z: f64,
    force_sail_9_x: f64, force_sail_9_y: f64, force_sail_9_z: f64,
    moment_sail_9_x: f64, moment_sail_9_y: f64, moment_sail_9_z: f64,
    force_sail_10_x: f64, force_sail_10_y: f64, force_sail_10_z: f64,
    moment_sail_10_x: f64, moment_sail_10_y: f64, moment_sail_10_z: f64,
    input_power: f64,
    input_power_sail_1: f64, input_power_sail_2: f64, input_power_sail_3: f64,
    input_power_sail_4: f64, input_power_sail_5: f64, input_power_sail_6: f64,
    input_power_sail_7: f64, input_power_sail_8: f64, input_power_sail_9: f64,
    input_power_sail_10: f64,
    angle_of_attack_measurement_1: f64, angle_of_attack_measurement_2: f64,
    angle_of_attack_measurement_3: f64, angle_of_attack_measurement_4: f64,
    angle_of_attack_measurement_5: f64, angle_of_attack_measurement_6: f64,
    angle_of_attack_measurement_7: f64, angle_of_attack_measurement_8: f64,
    angle_of_attack_measurement_9: f64, angle_of_attack_measurement_10: f64,
    velocity_measurement_1: f64, velocity_measurement_2: f64, velocity_measurement_3: f64,
    velocity_measurement_4: f64, velocity_measurement_5: f64, velocity_measurement_6: f64,
    velocity_measurement_7: f64, velocity_measurement_8: f64, velocity_measurement_9: f64,
    velocity_measurement_10: f64,
    apparent_wind_direction_measurement_1: f64, apparent_wind_direction_measurement_2: f64,
    apparent_wind_direction_measurement_3: f64, apparent_wind_direction_measurement_4: f64,
    apparent_wind_direction_measurement_5: f64, apparent_wind_direction_measurement_6: f64,
    apparent_wind_direction_measurement_7: f64, apparent_wind_direction_measurement_8: f64,
    apparent_wind_direction_measurement_9: f64, apparent_wind_direction_measurement_10: f64,
    controller_section_models_internal_state_1: f64,
    controller_section_models_internal_state_2: f64,
    controller_section_models_internal_state_3: f64,
    controller_section_models_internal_state_4: f64,
    controller_section_models_internal_state_5: f64,
    controller_section_models_internal_state_6: f64,
    controller_section_models_internal_state_7: f64,
    controller_section_models_internal_state_8: f64,
    controller_section_models_internal_state_9: f64,
    controller_section_models_internal_state_10: f64,
}

#[test]
fn outputs_are_written_to_the_fields_of_each_sail() {
    let mut outputs = FmuOutputs::default();

    outputs.force = SpatialVector::new(1.0, 2.0, 3.0);
    outputs.moment = SpatialVector::new(4.0, 5.0, 6.0);
    outputs.input_power = 7.0;

    for i in 0..MAX_NR_SAILS {
        let value = (i + 1) as f64;

        outputs.sail_forces[i] = SpatialVector::new(value, 10.0 * value, 100.0 * value);
        outputs.sail_moments[i] = SpatialVector::new(-value, -10.0 * value, -100.0 * value);
        outputs.sail_input_power[i] = 2.0 * value;
    }

    let measurements: Vec<ControllerInput> = (0..MAX_NR_SAILS).map(|i| ControllerInput {
        angle_of_attack: 0.01 * (i + 1) as f64,
        velocity: (i + 1) as f64,
        apparent_wind_direction: -0.01 * (i + 1) as f64,
        current_internal_state: 3.0 * (i + 1) as f64,
        ..Default::default()
    }).collect();

    outputs.set_measurements(&measurements, true);

    let mut fmu = Outputs::default();

    crate::write_fmu_outputs!(fmu, outputs);

    assert_eq!([fmu.force_x, fmu.force_y, fmu.force_z], [1.0, 2.0, 3.0]);
    assert_eq!([fmu.moment_x, fmu.moment_y, fmu.moment_z], [4.0, 5.0, 6.0]);
    assert_eq!(fmu.input_power, 7.0);

    assert_eq!([fmu.force_sail_1_x, fmu.force_sail_1_y, fmu.force_sail_1_z], [1.0, 10.0, 100.0]);
    assert_eq!(
        [fmu.moment_sail_10_x, fmu.moment_sail_10_y, fmu.moment_sail_10_z],
        [-10.0, -100.0, -1000.0]
    );
    assert_eq!(fmu.force_sail_7_z, 700.0);
    assert_eq!(fmu.input_power_sail_4, 8.0);
    assert!((fmu.angle_of_attack_measurement_5 - 0.05_f64.to_degrees()).abs() < 1e-12);
    assert_eq!(fmu.velocity_measurement_10, 10.0);
    assert!((fmu.apparent_wind_direction_measurement_2 + 0.02_f64.to_degrees()).abs() < 1e-12);
    assert_eq!(fmu.controller_section_models_internal_state_3, 9.0);

    // Fewer measurements than sails give zero for the rest, and zero forces are zero everywhere
    outputs.set_measurements(&measurements[0..1], false);
    outputs.set_zero_forces();

    crate::write_fmu_outputs!(fmu, outputs);

    assert_eq!(fmu.angle_of_attack_measurement_1, 0.01);
    assert_eq!(fmu.angle_of_attack_measurement_2, 0.0);
    assert_eq!(fmu.velocity_measurement_10, 0.0);
    assert_eq!(fmu.force_sail_7_z, 0.0);
    assert_eq!(fmu.input_power, 0.0);
    assert_eq!(fmu.force_x, 0.0);
}

#[test]
fn errors_from_the_guarded_function_and_panics_give_error_codes() {
    assert!(error_codes::run_guarded(10, || Ok(())).is_ok());

    let error = error_codes::run_guarded(10, || Err(error_codes::FmuError::new(3, "invalid")))
        .unwrap_err();

    assert_eq!(error.code, 3);

    let error = error_codes::run_guarded(11, || panic!("test panic")).unwrap_err();

    assert_eq!(error.code, 11);
    assert!(error.message.contains("test panic"), "{}", error.message);
}

#[test]
fn the_parameters_path_defaults_to_the_resources() {
    let resources = Path::new("resources");

    assert_eq!(parameters_path("", resources), resources.join("parameters.json"));
    assert_eq!(parameters_path("other.json", resources), Path::new("other.json"));
}

#[test]
fn missing_parameters_file_gives_an_io_error() {
    let error = read_parameters::<serde_json::Value>(Path::new("this_file_does_not_exist.json"))
        .unwrap_err();

    assert_eq!(error.code, 1);
    assert!(error.message.contains("this_file_does_not_exist.json"));
}

/// A sail model with the given number of wings and the given simulation settings, as JSON
fn sail_models_json(nr_sails: usize, simulation_settings: serde_json::Value) -> serde_json::Value {
    let wing = serde_json::json!({
        "section_points": [{"x": 0.0, "y": 0.0, "z": 5.0}, {"x": 0.0, "y": 0.0, "z": 35.0}],
        "chord_vectors": [{"x": 8.0, "y": 0.0, "z": 0.0}, {"x": 8.0, "y": 0.0, "z": 0.0}],
        "section_model": {"SingleElementFoil": {}},
    });

    serde_json::json!({
        "lifting_line_simulation": {
            "line_force_model": {
                "wing_builders": vec![wing; nr_sails],
                "nr_sections": 8,
            },
            "simulation_settings": simulation_settings,
        }
    })
}

#[test]
fn sail_models_are_built_in_both_modes() {
    let quasi_steady: SailModels = serde_json::from_value(
        serde_json::Value::Array(vec![
            sail_models_json(2, serde_json::json!({"QuasiSteady": {}})),
            sail_models_json(1, serde_json::json!({"QuasiSteady": {}})),
        ])
    ).unwrap();

    let steady = quasi_steady.build::<Steady>().unwrap();
    let dynamic = quasi_steady.build::<Dynamic>().unwrap();

    assert_eq!(steady.len(), 2);
    assert_eq!(dynamic[0].get_number_of_sails(), 2);
    assert_eq!(dynamic[1].get_number_of_sails(), 1);

    assert_eq!(sail_model_template(&steady, 1).unwrap().get_number_of_sails(), 1);

    for index in [-1, 2] {
        assert_eq!(
            sail_model_template(&steady, index).unwrap_err().code,
            error_codes::INVALID_SAIL_MODEL_INDEX
        );
    }
}

#[test]
fn invalid_sail_models_give_errors() {
    let dynamic_wake: SailModels = serde_json::from_value(
        sail_models_json(1, serde_json::json!({"Dynamic": {}}))
    ).unwrap();

    // A dynamic wake can not be used in a steady simulation
    assert_eq!(dynamic_wake.build::<Steady>().unwrap_err().code, 3);
    assert!(dynamic_wake.build::<Dynamic>().is_ok());

    let too_many_sails: SailModels = serde_json::from_value(
        sail_models_json(MAX_NR_SAILS + 1, serde_json::json!({"QuasiSteady": {}}))
    ).unwrap();

    assert_eq!(too_many_sails.build::<Dynamic>().unwrap_err().code, error_codes::TOO_MANY_SAILS);

    let empty = serde_json::from_value::<SailModels>(serde_json::json!([]));

    assert!(empty.is_err());
}
