// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! **Temporary** reference harness of the FMU for the motion rework (see `plans/motion_rework.md`,
//! step 0 and "Verification", and `reference_data/motion_rework/README.md` in this crate).
//!
//! The cases are FMU inputs per time step, and the outputs are stored in the same neutral format
//! as the reference data of the stormbird crate. The FMU is driven by calling its functions
//! directly on the struct, as in the other tests of the FMU. The reference is compared in step 11
//! of the plan, when the FMU gets its new parameters; until then, this test must pass in all steps
//! where the FMU is not changed deliberately.
//!
//! The cases were made for the steady state mode of the single lifting line FMU, before it was
//! split into a steady and a dynamic FMU (`plans/simulation_mode.md`, step 1f). The adapter maps
//! the old parameters and inputs to the steady FMU (see [`prepare_parameters`], [`LegacyInputs`]
//! and [`record`]).

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use serde::{Serialize, Deserialize};
use serde_json::Value;

use super::*;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct FmuCase {
    name: String,
    #[allow(dead_code)]
    description: String,
    /// Set in all sail models by the adapter
    rotation_type: String,
    /// The FMU parameters file, without `rotation_type` in the line force models
    parameters: Value,
    steps: Vec<FmuStep>,
    #[allow(dead_code)]
    expected_changes: Vec<Value>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct FmuStep {
    time: f64,
    time_step: f64,
    /// Inputs that are set before the step. The other inputs keep their values.
    inputs: BTreeMap<String, f64>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct StepOutput {
    time: f64,
    values: BTreeMap<String, Vec<Vec<f64>>>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct CaseOutput {
    case: String,
    format_version: usize,
    outputs: BTreeMap<String, Vec<StepOutput>>,
}

const FORMAT_VERSION: usize = 1;
const OUTPUT_SYSTEMS: [&str; 2] = ["Body", "Global"];
const RELATIVE_TOLERANCE: f64 = 1e-9;
const ZERO_TOLERANCE: f64 = 1e-12;

/// Series of the reference that the steady FMU does not give, as it has no motion
const NOT_OUTPUTS_OF_THE_STEADY_FMU: [&str; 2] = [
    "calculated_motion_velocity_linear",
    "calculated_motion_velocity_angular",
];

fn data_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("reference_data/motion_rework")
}

fn read_cases() -> Vec<FmuCase> {
    let mut paths: Vec<PathBuf> = std::fs::read_dir(data_dir().join("cases"))
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|ext| ext == "json"))
        .collect();

    paths.sort();

    let cases: Vec<FmuCase> = paths.iter()
        .map(|path| serde_json::from_str(&std::fs::read_to_string(path).unwrap())
            .unwrap_or_else(|e| panic!("Could not parse {}: {}", path.display(), e)))
        .collect();

    match std::env::var("MOTION_REWORK_CASES") {
        Ok(names) if !names.trim().is_empty() => {
            let names: Vec<&str> = names.split(',').map(|name| name.trim()).collect();
            cases.into_iter().filter(|case| names.contains(&case.name.as_str())).collect()
        },
        _ => cases,
    }
}

/// The inputs of the old FMU that the steady FMU does not have. They are kept until the end of each
/// step, where they are mapped to the inputs of the steady FMU.
#[derive(Debug, Clone, Default)]
struct LegacyInputs {
    /// The translation, which must be zero, as the steady FMU has no translation input
    translation: [f64; 3],
    /// The linear motion velocity, which was the ship velocity (the reference frame velocity) in
    /// world axes in the steady state mode of the old FMU
    velocity_linear: [f64; 3],
    /// The angular motion velocity, which was not used in the steady state mode
    velocity_angular: [f64; 3],
}

fn set_input(fmu: &mut StormbirdLiftingLineSteady, legacy: &mut LegacyInputs, name: &str, value: f64) {
    match name {
        "wind_velocity" => fmu.wind_velocity = value,
        "wind_direction_coming_from" => fmu.wind_direction_coming_from = value,
        "translation_x" => legacy.translation[0] = value,
        "translation_y" => legacy.translation[1] = value,
        "translation_z" => legacy.translation[2] = value,
        "rotation_x" => fmu.rotation_x = value,
        "rotation_y" => fmu.rotation_y = value,
        "rotation_z" => fmu.rotation_z = value,
        "motion_velocity_linear_x" => legacy.velocity_linear[0] = value,
        "motion_velocity_linear_y" => legacy.velocity_linear[1] = value,
        "motion_velocity_linear_z" => legacy.velocity_linear[2] = value,
        "motion_velocity_angular_x" => legacy.velocity_angular[0] = value,
        "motion_velocity_angular_y" => legacy.velocity_angular[1] = value,
        "motion_velocity_angular_z" => legacy.velocity_angular[2] = value,
        "local_wing_angle_1" => fmu.local_wing_angle_1 = value,
        "local_wing_angle_2" => fmu.local_wing_angle_2 = value,
        "section_models_internal_state_1" => fmu.section_models_internal_state_1 = value,
        "section_models_internal_state_2" => fmu.section_models_internal_state_2 = value,
        "controller_loading" => fmu.controller_loading = value,
        "sail_model_index" => fmu.sail_model_index = value as i32,
        _ => panic!("Unknown FMU input in the case: {}", name),
    }
}

/// Maps the inputs of the old FMU that the steady FMU does not have to the `ship_speed` input.
///
/// The old FMU used the linear motion velocity as the ship velocity, in world axes. The steady FMU
/// takes a ship speed along the direction of the ship, which follows the pose. The ship speed is
/// the projection of the old velocity onto the direction of the ship at the pose of the inputs,
/// and the mapping is checked to be exact, i.e., that the old velocity has no other component. The
/// translation and the angular velocity were not used in the old steady state mode, and must be
/// zero.
fn map_legacy_inputs(fmu: &mut StormbirdLiftingLineSteady, legacy: &LegacyInputs, angles_in_degrees: bool) {
    assert_eq!(legacy.translation, [0.0; 3], "The steady FMU has no translation input");
    assert_eq!(legacy.velocity_angular, [0.0; 3], "The steady FMU has no angular velocity input");

    let mut model = fmu.sail_model.clone().expect("The sail model is set up");

    let angle = |value: f64| inputs::input_angle(angles_in_degrees, value);

    let rotation_type = model.lifting_line_simulation.line_force_model.rotation_type;

    model.set_pose(PoseInput::from_euler_angles(
        SpatialVector::default(),
        SpatialVector::new(angle(fmu.rotation_x), angle(fmu.rotation_y), angle(fmu.rotation_z)),
        rotation_type,
    ));

    let direction = model.ship_direction().raw();
    let velocity = SpatialVector::from(legacy.velocity_linear);

    let ship_speed = velocity.dot(direction);

    assert!(
        (velocity - ship_speed * direction).length() <= 1e-12 * (1.0 + velocity.length()),
        "The ship velocity {:?} is not along the direction of the ship {:?}", velocity, direction
    );

    fmu.ship_speed = ship_speed;
}

/// Sets the rotation type in all sail models, and maps the parameters of the steady state mode of
/// the old FMU to the steady FMU
fn prepare_parameters(case: &FmuCase) -> Value {
    let mut parameters = case.parameters.clone();

    let set = |model: &mut Value| {
        let line_force_model = model["lifting_line_simulation"]["line_force_model"]
            .as_object_mut()
            .unwrap();

        line_force_model.insert("rotation_type".into(), Value::String(case.rotation_type.clone()));
    };

    match &mut parameters["sail_model"] {
        Value::Array(models) => models.iter_mut().for_each(set),
        model => set(model),
    }

    // The old FMU had a steady state mode, which is the steady FMU, and optimized the loading with
    // `steady_state_optimize_loading`, which is `optimize_loading` in the steady FMU
    let parameters_map = parameters.as_object_mut().unwrap();

    assert_eq!(
        parameters_map.remove("steady_state"), Some(Value::Bool(true)),
        "The cases of the steady FMU must use the steady state mode of the old FMU"
    );

    if let Some(optimize) = parameters_map.remove("steady_state_optimize_loading") {
        parameters_map.insert("optimize_loading".into(), optimize);
    }

    parameters
}

/// The outputs of one time step, for each output coordinate system in `OUTPUT_SYSTEMS`
type StepOutputs = [StepOutput; 2];

/// Records the outputs of the FMU for both output coordinate systems of the reference. The steady
/// FMU gives the forces and moments in the body frame (`Body`), with the moments about the body
/// origin. The `Global` outputs are converted from them with the pose of the active sail model,
/// which has no translation: `F_W = R F_B` and `M_W = R M_B`. The other outputs do not depend on
/// the output coordinate system.
fn record(fmu: &StormbirdLiftingLineSteady, time: f64) -> StepOutputs {
    let body = record_outputs(fmu, time);

    let pose = fmu.sail_model.as_ref()
        .map(|model| model.lifting_line_simulation.line_force_model.pose)
        .unwrap_or_else(stormbird::common_utils::frames::Pose::identity);

    assert_eq!(pose.translation().raw(), SpatialVector::default());

    let to_world = |v: &[f64]| -> Vec<f64> {
        pose.apply_vector(
            stormath::frame::FrameVector::<stormbird::common_utils::frames::Body>::from_raw(
                SpatialVector::from([v[0], v[1], v[2]])
            )
        ).raw().0.to_vec()
    };

    let mut world = body.clone();

    for name in ["force", "moment", "force_sail", "moment_sail"] {
        let converted: Vec<Vec<f64>> = body.values[name].iter().map(|v| to_world(v)).collect();

        world.values.insert(name.to_string(), converted);
    }

    OUTPUT_SYSTEMS.map(|system| match system {
        "Body" => body.clone(),
        "Global" => world.clone(),
        _ => unreachable!(),
    })
}

/// Records the outputs of the FMU, as they are given by the FMU
fn record_outputs(fmu: &StormbirdLiftingLineSteady, time: f64) -> StepOutput {
    let mut values = BTreeMap::new();

    let mut insert = |name: &str, entries: Vec<Vec<f64>>| {
        values.insert(name.to_string(), entries);
    };

    insert("force", vec![vec![fmu.force_x, fmu.force_y, fmu.force_z]]);
    insert("moment", vec![vec![fmu.moment_x, fmu.moment_y, fmu.moment_z]]);
    insert("force_sail", vec![
        vec![fmu.force_sail_1_x, fmu.force_sail_1_y, fmu.force_sail_1_z],
        vec![fmu.force_sail_2_x, fmu.force_sail_2_y, fmu.force_sail_2_z],
    ]);
    insert("moment_sail", vec![
        vec![fmu.moment_sail_1_x, fmu.moment_sail_1_y, fmu.moment_sail_1_z],
        vec![fmu.moment_sail_2_x, fmu.moment_sail_2_y, fmu.moment_sail_2_z],
    ]);
    insert("input_power", vec![
        vec![fmu.input_power], vec![fmu.input_power_sail_1], vec![fmu.input_power_sail_2],
    ]);
    insert("angle_of_attack_measurement", vec![
        vec![fmu.angle_of_attack_measurement_1], vec![fmu.angle_of_attack_measurement_2],
    ]);
    insert("velocity_measurement", vec![
        vec![fmu.velocity_measurement_1], vec![fmu.velocity_measurement_2],
    ]);
    insert("apparent_wind_direction_measurement", vec![
        vec![fmu.apparent_wind_direction_measurement_1],
        vec![fmu.apparent_wind_direction_measurement_2],
    ]);
    insert("controller_section_models_internal_state", vec![
        vec![fmu.controller_section_models_internal_state_1],
        vec![fmu.controller_section_models_internal_state_2],
    ]);
    insert("error_code", vec![vec![fmu.error_code as f64]]);
    insert("active_sail_model_index", vec![vec![fmu.active_sail_model_index as f64]]);

    StepOutput { time, values }
}

/// Runs a case, and returns the outputs of each time step for both output coordinate systems
fn run_case(case: &FmuCase) -> Vec<StepOutputs> {
    let folder = std::env::temp_dir()
        .join("stormbird_lifting_line_steady_fmu_motion_rework")
        .join(&case.name);

    std::fs::create_dir_all(&folder).unwrap();

    let parameters_path = folder.join("parameters.json");

    std::fs::write(&parameters_path, prepare_parameters(case).to_string()).unwrap();

    let angles_in_degrees = case.parameters["angles_in_degrees"].as_bool().unwrap_or(false);

    let mut fmu = StormbirdLiftingLineSteady {
        parameters_path: parameters_path.to_string_lossy().to_string(),
        ..Default::default()
    };

    let mut legacy = LegacyInputs::default();

    // The inputs of the first step are set before the initialization, as an importer would do. The
    // ship speed is set after the initialization, as the mapping needs the sail model.
    for (name, value) in &case.steps[0].inputs {
        set_input(&mut fmu, &mut legacy, name, *value);
    }

    fmu.exit_initialization_mode();

    assert_eq!(fmu.error_code, 0, "Error in the FMU in case {}", case.name);

    let mut outputs = Vec::with_capacity(case.steps.len());

    for step in &case.steps {
        for (name, value) in &step.inputs {
            set_input(&mut fmu, &mut legacy, name, *value);
        }

        map_legacy_inputs(&mut fmu, &legacy, angles_in_degrees);

        fmu.do_step(step.time, step.time_step);

        assert_eq!(fmu.error_code, 0, "Error in the FMU in case {}", case.name);

        outputs.push(record(&fmu, step.time));
    }

    outputs
}

fn run_case_all_outputs(case: &FmuCase) -> CaseOutput {
    let mut output = CaseOutput {
        case: case.name.clone(),
        format_version: FORMAT_VERSION,
        ..Default::default()
    };

    let steps = run_case(case);

    for (i_system, system) in OUTPUT_SYSTEMS.iter().enumerate() {
        output.outputs.insert(
            system.to_string(),
            steps.iter().map(|outputs| outputs[i_system].clone()).collect()
        );
    }

    output
}

fn reference_path(name: &str) -> PathBuf {
    data_dir().join("reference").join(format!("{}.json", name))
}

fn magnitude(entry: &[f64]) -> f64 {
    entry.iter().map(|v| v * v).sum::<f64>().sqrt()
}

/// Group of each series, for the scale in the comparison (see the stormbird harness)
fn group_of(name: &str) -> &'static str {
    match name {
        "force" | "force_sail" => "force",
        "moment" | "moment_sail" => "moment",
        "input_power" => "power",
        "angle_of_attack_measurement" | "apparent_wind_direction_measurement" => "angle",
        "velocity_measurement" | "calculated_motion_velocity_linear" => "velocity",
        "calculated_motion_velocity_angular" => "angular_velocity",
        "controller_section_models_internal_state" => "internal_state",
        "error_code" | "active_sail_model_index" => "integer",
        _ => panic!("Unknown series {}", name),
    }
}

fn compare(reference: &CaseOutput, new: &CaseOutput) -> Vec<String> {
    let mut errors = Vec::new();

    for (system, reference_steps) in &reference.outputs {
        let new_steps = &new.outputs[system];

        assert_eq!(new_steps.len(), reference_steps.len());

        let mut scale: BTreeMap<&str, f64> = BTreeMap::new();

        for step in reference_steps {
            for (name, entries) in &step.values {
                let value = scale.entry(group_of(name)).or_insert(0.0);

                for entry in entries {
                    *value = value.max(magnitude(entry));
                }
            }
        }

        // The angular velocity can be round-off in the reference; its scale is not allowed to be
        // smaller than a typical velocity divided by a typical length of 10 m
        let velocity_scale = scale.get("velocity").copied().unwrap_or(0.0);
        if let Some(value) = scale.get_mut("angular_velocity") {
            *value = value.max(velocity_scale / 10.0);
        }

        for (i_step, (reference_step, new_step)) in reference_steps.iter().zip(new_steps).enumerate() {
            for (name, reference_entries) in &reference_step.values {
                // The steady FMU has no motion outputs. They were zero in the steady state mode of
                // the old FMU, which is checked, so that no information is lost
                if NOT_OUTPUTS_OF_THE_STEADY_FMU.contains(&name.as_str()) {
                    if reference_entries.iter().flatten().any(|value| *value != 0.0) {
                        errors.push(format!(
                            "{} ({}): {} is not zero in the reference in step {}",
                            reference.case, system, name, i_step
                        ));
                    }

                    continue;
                }

                let new_entries = &new_step.values[name];

                let group_scale = scale[group_of(name)];

                let tolerance = if group_scale > 0.0 {
                    RELATIVE_TOLERANCE * group_scale
                } else {
                    ZERO_TOLERANCE
                };

                for (reference_entry, new_entry) in reference_entries.iter().zip(new_entries) {
                    let difference: Vec<f64> = reference_entry.iter()
                        .zip(new_entry)
                        .map(|(a, b)| a - b)
                        .collect();

                    let difference = magnitude(&difference);

                    if !(difference <= tolerance) {
                        errors.push(format!(
                            "{} ({}): {} differs by {:e} in step {}, tolerance {:e}",
                            reference.case, system, name, difference, i_step, tolerance
                        ));
                    }
                }
            }
        }
    }

    errors
}

#[test]
fn fmu_motion_rework_reference_matches() {
    let cases = read_cases();

    assert!(!cases.is_empty());

    let mut errors = Vec::new();

    for case in &cases {
        let output = run_case_all_outputs(case);

        if let Ok(dir) = std::env::var("MOTION_REWORK_OUTPUT_DIR") {
            std::fs::create_dir_all(&dir).unwrap();
            std::fs::write(
                PathBuf::from(&dir).join(format!("{}.json", case.name)),
                serde_json::to_string(&output).unwrap()
            ).unwrap();
        }

        let reference: CaseOutput = serde_json::from_str(
            &std::fs::read_to_string(reference_path(&case.name)).unwrap()
        ).unwrap();

        assert_eq!(reference.format_version, FORMAT_VERSION);

        errors.extend(compare(&reference, &output));
    }

    assert!(errors.is_empty(), "{} differences:\n{}", errors.len(), errors.join("\n"));
}

#[test]
#[ignore]
/// Generates the FMU reference data. Run with
/// `cargo test --release generate_fmu_motion_rework_reference -- --ignored`, only at the tagged
/// commit, or for the cases of a bug fix (recorded in the manifest), see the README.
fn generate_fmu_motion_rework_reference() {
    std::fs::create_dir_all(data_dir().join("reference")).unwrap();

    for case in read_cases() {
        let output = run_case_all_outputs(&case);

        let mut content = serde_json::to_string(&output).unwrap();
        content.push('\n');

        std::fs::write(reference_path(&case.name), content).unwrap();
    }
}

#[test]
#[ignore]
/// Checks that the cases are well-conditioned, so that a change in the order of the operations
/// can not give differences above the tolerance: the wind velocity is perturbed by a relative
/// `1e-7` (about the round-off of single precision), and the largest relative change in the
/// outputs must be below `1e-3`, i.e., an amplification of at most `1e4`. With double precision
/// round-off (`1e-16`), the differences are then far below the tolerance of `1e-9`. Run with
/// `cargo test --release fmu_motion_rework_cases_are_well_conditioned -- --ignored --nocapture`.
fn fmu_motion_rework_cases_are_well_conditioned() {
    let perturbation = 1e-7;

    let mut errors = Vec::new();

    for case in read_cases() {
        let mut perturbed = case.clone();

        for step in perturbed.steps.iter_mut() {
            if let Some(velocity) = step.inputs.get_mut("wind_velocity") {
                *velocity *= 1.0 + perturbation;
            }
        }

        let reference = run_case_all_outputs(&case);
        let output = run_case_all_outputs(&perturbed);

        // The largest relative change, found by bisection on the tolerance of the comparison
        let mut largest_change: f64 = 0.0;

        for exponent in (1..=12).rev() {
            let relative_tolerance = 10f64.powi(-exponent);

            if compare_with_tolerance(&reference, &output, relative_tolerance).is_empty() {
                largest_change = relative_tolerance;
                break;
            }
        }

        println!("{}: relative change below {:e}", case.name, largest_change);

        if largest_change == 0.0 || largest_change > 1e-3 {
            errors.push(format!("{}: relative change above 1e-3", case.name));
        }
    }

    assert!(errors.is_empty(), "{}", errors.join("\n"));
}

fn compare_with_tolerance(reference: &CaseOutput, new: &CaseOutput, relative_tolerance: f64) -> Vec<String> {
    let mut errors = Vec::new();

    for (system, reference_steps) in &reference.outputs {
        let new_steps = &new.outputs[system];

        let mut scale: BTreeMap<&str, f64> = BTreeMap::new();

        for step in reference_steps {
            for (name, entries) in &step.values {
                let value = scale.entry(group_of(name)).or_insert(0.0);
                for entry in entries {
                    *value = value.max(magnitude(entry));
                }
            }
        }

        for (reference_step, new_step) in reference_steps.iter().zip(new_steps) {
            for (name, reference_entries) in &reference_step.values {
                if NOT_OUTPUTS_OF_THE_STEADY_FMU.contains(&name.as_str()) {
                    continue;
                }

                let group_scale = scale[group_of(name)].max(1e-300);

                for (a, b) in reference_entries.iter().zip(&new_step.values[name]) {
                    let difference: Vec<f64> = a.iter().zip(b).map(|(x, y)| x - y).collect();

                    if !(magnitude(&difference) <= relative_tolerance * group_scale) {
                        errors.push(name.clone());
                    }
                }
            }
        }
    }

    errors
}
