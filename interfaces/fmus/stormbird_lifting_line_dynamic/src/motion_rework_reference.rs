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

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use serde::{Serialize, Deserialize};
use serde_json::Value;

use stormath::rotation::{Quaternion, RotationType};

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

/// Outputs in the reference files that the FMU does not have anymore, and that are therefore not
/// compared: the linear velocity from finite differences was removed in step 1g of
/// `plans/simulation_mode.md`, together with the translation input.
const REMOVED_OUTPUTS: [&str; 1] = ["calculated_motion_velocity_linear"];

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

fn set_input(fmu: &mut StormbirdLiftingLineDynamic, name: &str, value: f64) {
    match name {
        "wind_velocity" => fmu.wind_velocity = value,
        "wind_direction_coming_from" => fmu.wind_direction_coming_from = value,
        "rotation_x" => fmu.rotation_x = value,
        "rotation_y" => fmu.rotation_y = value,
        "rotation_z" => fmu.rotation_z = value,
        "motion_velocity_linear_x" => fmu.motion_velocity_linear_x = value,
        "motion_velocity_linear_y" => fmu.motion_velocity_linear_y = value,
        "motion_velocity_linear_z" => fmu.motion_velocity_linear_z = value,
        "motion_velocity_angular_x" => fmu.motion_velocity_angular_x = value,
        "motion_velocity_angular_y" => fmu.motion_velocity_angular_y = value,
        "motion_velocity_angular_z" => fmu.motion_velocity_angular_z = value,
        "local_wing_angle_1" => fmu.local_wing_angle_1 = value,
        "local_wing_angle_2" => fmu.local_wing_angle_2 = value,
        "section_models_internal_state_1" => fmu.section_models_internal_state_1 = value,
        "section_models_internal_state_2" => fmu.section_models_internal_state_2 = value,
        "controller_loading" => fmu.controller_loading = value,
        "sail_model_index" => fmu.sail_model_index = value as i32,
        _ => panic!("Unknown FMU input in the case: {}", name),
    }
}

/// The motion inputs of the cases, which are the inputs of the FMU before step 1g of
/// `plans/simulation_mode.md`
const LEGACY_MOTION_INPUTS: [&str; 12] = [
    "translation_x", "translation_y", "translation_z",
    "rotation_x", "rotation_y", "rotation_z",
    "motion_velocity_linear_x", "motion_velocity_linear_y", "motion_velocity_linear_z",
    "motion_velocity_angular_x", "motion_velocity_angular_y", "motion_velocity_angular_z",
];

/// Maps the motion inputs of the cases, from before step 1g of `plans/simulation_mode.md`, to the
/// body-fixed motion inputs of the FMU.
///
/// The old FMU had the translation as input, and the linear velocity of the sails, in world axes,
/// was one of:
///
/// - Finite differences of the translation, `(t_n − t_{n−1}) / h_n` (zero in the first step),
///   plus the reference frame velocity, if `use_motion_velocity` was false
/// - The linear velocity input, if `use_motion_velocity` was true, in world axes, or in body axes
///   if `motion_velocity_in_body_fixed_frame` was true
/// - With `use_motion_velocity_linear_as_freestream`, the linear velocity input (in the axes
///   above) was the reference frame velocity, and the linear velocity of the sails was the finite
///   difference of the translation plus the reference frame velocity
///
/// This velocity is given to the FMU in body axes, `v_B = R_nᵀ v_W`, with the rotation from the
/// rotation input. A given angular velocity is mapped in the same way. The translation itself can
/// not be given to the FMU anymore, so cases with translation change in the position of the sails
/// (e.g., the height above the water, for the wind profile) and in the wake, and so do cases with a
/// vertical reference frame velocity, which the FMU now leaves out of the reference frame velocity.
/// With the input filters, the old FMU filtered the translation rather than the velocity. These
/// changes are recorded in the manifest.
struct LegacyMotion {
    angles_in_degrees: bool,
    rotation_type: RotationType,
    use_motion_velocity: bool,
    motion_velocity_in_body_fixed_frame: bool,
    use_motion_velocity_linear_as_freestream: bool,
    /// The current values of the old inputs, which keep their values until they are set again
    inputs: BTreeMap<String, f64>,
    /// The time and translation of the previous step
    previous: Option<(f64, SpatialVector)>,
}

impl LegacyMotion {
    fn new(case: &FmuCase) -> Self {
        let flag = |name: &str| case.parameters.get(name)
            .map(|value| value.as_bool().unwrap())
            .unwrap_or(false);

        Self {
            angles_in_degrees: flag("angles_in_degrees"),
            rotation_type: serde_json::from_value(Value::String(case.rotation_type.clone())).unwrap(),
            use_motion_velocity: flag("use_motion_velocity"),
            motion_velocity_in_body_fixed_frame: flag("motion_velocity_in_body_fixed_frame"),
            use_motion_velocity_linear_as_freestream: flag("use_motion_velocity_linear_as_freestream"),
            inputs: BTreeMap::new(),
            previous: None,
        }
    }

    fn vector(&self, name: &str) -> SpatialVector {
        let value = |axis: &str| self.inputs.get(&format!("{}_{}", name, axis)).copied().unwrap_or(0.0);

        SpatialVector::new(value("x"), value("y"), value("z"))
    }

    /// Stores the old inputs of a step, and returns the new motion inputs. Only used once per
    /// step, as the finite differences use the previous step.
    fn map_step(&mut self, time: f64, step_inputs: &BTreeMap<String, f64>) -> BTreeMap<String, f64> {
        for (name, value) in step_inputs {
            if LEGACY_MOTION_INPUTS.contains(&name.as_str()) {
                self.inputs.insert(name.clone(), *value);
            }
        }

        let rotation_input = self.vector("rotation");

        let rotation = if self.angles_in_degrees {
            SpatialVector::new(
                rotation_input[0].to_radians(),
                rotation_input[1].to_radians(),
                rotation_input[2].to_radians(),
            )
        } else {
            rotation_input
        };

        let quaternion = Quaternion::from_euler_angles(rotation, self.rotation_type);

        let to_world = |velocity: SpatialVector| quaternion.rotate_vector(velocity);
        let to_body = |velocity: SpatialVector| quaternion.inverse().rotate_vector(velocity);

        let translation = self.vector("translation");

        let translation_velocity = match self.previous.replace((time, translation)) {
            Some((previous_time, previous_translation)) => {
                assert!(time > previous_time, "The times of the cases must increase");

                (translation - previous_translation) / (time - previous_time)
            },
            None => SpatialVector::default(),
        };

        let velocity_input_to_world = |velocity: SpatialVector| if self.motion_velocity_in_body_fixed_frame {
            to_world(velocity)
        } else {
            velocity
        };

        let reference_frame_velocity = if self.use_motion_velocity_linear_as_freestream {
            velocity_input_to_world(self.vector("motion_velocity_linear"))
        } else {
            SpatialVector::default()
        };

        let linear_velocity = if self.use_motion_velocity && !self.use_motion_velocity_linear_as_freestream {
            velocity_input_to_world(self.vector("motion_velocity_linear"))
        } else {
            translation_velocity + reference_frame_velocity
        };

        let angular_velocity = velocity_input_to_world(self.vector("motion_velocity_angular"));

        let mut mapped = BTreeMap::new();

        let mut insert = |name: &str, value: SpatialVector| {
            for (i, axis) in ["x", "y", "z"].iter().enumerate() {
                mapped.insert(format!("{}_{}", name, axis), value[i]);
            }
        };

        insert("rotation", rotation_input);
        insert("motion_velocity_linear", to_body(linear_velocity));
        insert("motion_velocity_angular", to_body(angular_velocity));

        mapped
    }
}

/// Sets the rotation type in all sail models, and removes the parameters of the old motion inputs
fn prepare_parameters(case: &FmuCase) -> Value {
    let mut parameters = case.parameters.clone();

    let object = parameters.as_object_mut().unwrap();

    object.remove("motion_velocity_in_body_fixed_frame");
    object.remove("use_motion_velocity_linear_as_freestream");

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

    parameters
}

/// The outputs of one time step, for each output coordinate system in `OUTPUT_SYSTEMS`
type StepOutputs = [StepOutput; 2];

/// Records the outputs of the FMU for both output coordinate systems of the reference. Since step
/// 1g of `plans/simulation_mode.md`, the FMU gives the forces and moments in the body frame, with
/// the moments about the body origin, which are compared with the `Body` reference directly. The
/// `Global` outputs are converted from them with the pose of the active sail model:
/// `F_W = R F_B` and `M_W = R M_B + t × F_W`. The calculated angular velocity is also in body axes
/// since step 1g, while the reference has it in world axes (in both systems), so it is converted
/// with `ω_W = R ω_B`. The other outputs do not depend on the output coordinate system.
fn record(fmu: &StormbirdLiftingLineDynamic, time: f64) -> StepOutputs {
    let mut body = record_outputs(fmu, time);

    let pose = fmu.sail_model.as_ref()
        .map(|model| model.lifting_line_simulation.line_force_model.pose)
        .unwrap_or_else(stormbird::common_utils::frames::Pose::identity);

    let to_world = |v: &[f64]| -> SpatialVector {
        pose.apply_vector(
            FrameVector::<stormbird::common_utils::frames::Body>::from_raw(
                SpatialVector::from([v[0], v[1], v[2]])
            )
        ).raw()
    };

    let translation = pose.translation().raw();

    let angular_velocity: Vec<Vec<f64>> = body.values["calculated_motion_velocity_angular"].iter()
        .map(|v| to_world(v).0.to_vec())
        .collect();

    body.values.insert("calculated_motion_velocity_angular".to_string(), angular_velocity);

    let mut world = body.clone();

    for (force_name, moment_name) in [("force", "moment"), ("force_sail", "moment_sail")] {
        let forces = &body.values[force_name];
        let moments = &body.values[moment_name];

        let world_forces: Vec<SpatialVector> = forces.iter().map(|force| to_world(force)).collect();

        let world_moments: Vec<Vec<f64>> = moments.iter().zip(&world_forces).map(|(moment, force)| {
            (to_world(moment) + translation.cross(*force)).0.to_vec()
        }).collect();

        world.values.insert(
            force_name.to_string(),
            world_forces.iter().map(|force| force.0.to_vec()).collect()
        );
        world.values.insert(moment_name.to_string(), world_moments);
    }

    OUTPUT_SYSTEMS.map(|system| match system {
        "Body" => body.clone(),
        "Global" => world.clone(),
        _ => unreachable!(),
    })
}

/// Records the outputs of the FMU, as they are given by the FMU
fn record_outputs(fmu: &StormbirdLiftingLineDynamic, time: f64) -> StepOutput {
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
    insert("calculated_motion_velocity_angular", vec![vec![
        fmu.calculated_motion_velocity_angular_x,
        fmu.calculated_motion_velocity_angular_y,
        fmu.calculated_motion_velocity_angular_z,
    ]]);
    insert("error_code", vec![vec![fmu.error_code as f64]]);
    insert("active_sail_model_index", vec![vec![fmu.active_sail_model_index as f64]]);

    StepOutput { time, values }
}

/// Runs a case, and returns the outputs of each time step for both output coordinate systems
fn run_case(case: &FmuCase) -> Vec<StepOutputs> {
    let folder = std::env::temp_dir()
        .join("stormbird_lifting_line_dynamic_fmu_motion_rework")
        .join(&case.name);

    std::fs::create_dir_all(&folder).unwrap();

    let parameters_path = folder.join("parameters.json");

    std::fs::write(&parameters_path, prepare_parameters(case).to_string()).unwrap();

    let mut fmu = StormbirdLiftingLineDynamic {
        parameters_path: parameters_path.to_string_lossy().to_string(),
        ..Default::default()
    };

    let mut legacy_motion = LegacyMotion::new(case);

    let step_inputs: Vec<BTreeMap<String, f64>> = case.steps.iter().map(|step| {
        let mut inputs: BTreeMap<String, f64> = step.inputs.iter()
            .filter(|(name, _)| !LEGACY_MOTION_INPUTS.contains(&name.as_str()))
            .map(|(name, value)| (name.clone(), *value))
            .collect();

        inputs.extend(legacy_motion.map_step(step.time, &step.inputs));

        inputs
    }).collect();

    // The inputs of the first step are set before the initialization, as an importer would do
    for (name, value) in &step_inputs[0] {
        set_input(&mut fmu, name, *value);
    }

    fmu.exit_initialization_mode();

    let mut outputs = Vec::with_capacity(case.steps.len());

    for (step, inputs) in case.steps.iter().zip(&step_inputs) {
        for (name, value) in inputs {
            set_input(&mut fmu, name, *value);
        }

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
                if REMOVED_OUTPUTS.contains(&name.as_str()) {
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
                if REMOVED_OUTPUTS.contains(&name.as_str()) {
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
