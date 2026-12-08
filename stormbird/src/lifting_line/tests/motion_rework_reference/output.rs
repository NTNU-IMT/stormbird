// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The neutral output format of the reference data, and the comparison with tolerances. See
//! `reference_data/motion_rework/README.md`.
//!
//! The format is deliberately independent of `SimulationResult`, which changes during the motion
//! rework: each time step is a map from the name of a series to a list of entries, where each entry
//! is a list of numbers (three for vectors, one for scalars).

use std::collections::BTreeMap;

use serde::{Serialize, Deserialize};

/// Version of the format, stored in the files
pub const FORMAT_VERSION: usize = 1;

/// The names of the two output coordinate systems, as used in the files
pub const OUTPUT_SYSTEMS: [&str; 2] = ["Body", "Global"];

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The values of one time step
pub struct StepOutput {
    pub time: f64,
    pub values: BTreeMap<String, Vec<Vec<f64>>>,
}

impl StepOutput {
    pub fn new(time: f64) -> Self {
        Self { time, values: BTreeMap::new() }
    }

    pub fn insert(&mut self, name: &str, entries: Vec<Vec<f64>>) {
        let old = self.values.insert(name.to_string(), entries);

        assert!(old.is_none(), "The series {} is inserted twice", name);
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The reference output of a case, for both output coordinate systems
pub struct CaseOutput {
    pub case: String,
    pub format_version: usize,
    /// Output coordinate system ("Body" or "Global") to the values of each time step
    pub outputs: BTreeMap<String, Vec<StepOutput>>,
}

impl CaseOutput {
    pub fn from_file(path: &std::path::Path) -> Self {
        let content = std::fs::read_to_string(path)
            .unwrap_or_else(|e| panic!("Could not read {}: {}", path.display(), e));

        serde_json::from_str(&content)
            .unwrap_or_else(|e| panic!("Could not parse {}: {}", path.display(), e))
    }

    pub fn write_to_file(&self, path: &std::path::Path) {
        let mut content = serde_json::to_string(self).unwrap();
        content.push('\n');

        std::fs::write(path, content)
            .unwrap_or_else(|e| panic!("Could not write {}: {}", path.display(), e));
    }
}

/// The group of a series. The scale of a series in the comparison is the largest magnitude in
/// any series of the same group in the same case and output coordinate system, so that a component
/// that is zero, or close to zero, in the reference is compared against the scale of the related
/// quantities, rather than against round-off.
pub fn group_of(name: &str) -> &'static str {
    match name {
        "force_total" | "force_circulatory" | "force_viscous_lift" | "force_sectional_drag" |
        "force_added_mass" => "force",
        "sectional_force_total" => "sectional_force",
        "moment_total" | "moment_gyroscopic" => "moment",
        "circulation" => "circulation",
        "angles_of_attack" | "local_wing_angles" | "pose_rotation" => "angle",
        "felt_velocity" | "solver_input_velocity_world" | "motion_velocity_linear_world" => "velocity",
        "motion_velocity_angular_world" => "angular_velocity",
        "acceleration" => "acceleration",
        "ctrl_points_world" | "pose_translation" => "position",
        "input_power" => "power",
        "internal_state" => "internal_state",
        _ => panic!("Unknown series: {}", name),
    }
}

/// Lower limits for the scale of groups that are derived quantities, which can be zero in exact
/// arithmetic, and therefore only round-off in the reference, e.g., the flow acceleration in cases
/// without motion, or the angular velocity in cases without rotation. Round-off in such a group
/// is of the order of the round-off in the quantities it is computed from, so the scale is not
/// allowed to be smaller than:
///
/// - acceleration: the velocity scale divided by the smallest time step,
/// - angular velocity: the velocity scale divided by the position scale.
fn apply_scale_floors(group_scale: &mut BTreeMap<&str, f64>, steps: &[StepOutput]) {
    let velocity_scale = group_scale.get("velocity").copied().unwrap_or(0.0);
    let position_scale = group_scale.get("position").copied().unwrap_or(0.0);

    let min_time_step = steps.windows(2)
        .map(|pair| pair[1].time - pair[0].time)
        .filter(|dt| *dt > 0.0)
        .fold(f64::INFINITY, f64::min);

    if let Some(scale) = group_scale.get_mut("acceleration") {
        if min_time_step.is_finite() {
            *scale = scale.max(velocity_scale / min_time_step);
        }
    }

    if let Some(scale) = group_scale.get_mut("angular_velocity") {
        if position_scale > 0.0 {
            *scale = scale.max(velocity_scale / position_scale);
        }
    }
}

/// Series that only depend on the motion input and the geometry, and not on the solver
pub fn is_motion_series(name: &str) -> bool {
    matches!(
        name,
        "pose_translation" | "pose_rotation" | "motion_velocity_linear_world" |
        "motion_velocity_angular_world" | "ctrl_points_world" | "solver_input_velocity_world"
    )
}

/// Magnitude of an entry: the length for vectors, the absolute value for scalars
fn magnitude(entry: &[f64]) -> f64 {
    entry.iter().map(|v| v * v).sum::<f64>().sqrt()
}

/// Compares the output of a case with the reference. Returns a description of every series that
/// differs by more than the tolerance.
///
/// For each series, the largest difference (magnitude of the difference of each entry, over all
/// time steps) must be below `relative_tolerance(name)` times the scale of the group of the series
/// (see [`group_of`]). Groups that are zero in the reference are compared with the absolute
/// tolerance `zero_tolerance`.
pub fn compare(
    reference: &CaseOutput,
    new: &CaseOutput,
    relative_tolerance: &dyn Fn(&str) -> f64,
    zero_tolerance: f64,
) -> Vec<String> {
    let mut errors = Vec::new();

    for (system, reference_steps) in &reference.outputs {
        let Some(new_steps) = new.outputs.get(system) else {
            errors.push(format!("{}: missing output {}", reference.case, system));
            continue;
        };

        if new_steps.len() != reference_steps.len() {
            errors.push(format!(
                "{} ({}): {} time steps, the reference has {}",
                reference.case, system, new_steps.len(), reference_steps.len()
            ));
            continue;
        }

        // Scale of each group in the reference
        let mut group_scale: BTreeMap<&str, f64> = BTreeMap::new();

        for step in reference_steps {
            for (name, entries) in &step.values {
                let scale = group_scale.entry(group_of(name)).or_insert(0.0);

                for entry in entries {
                    *scale = scale.max(magnitude(entry));
                }
            }
        }

        apply_scale_floors(&mut group_scale, reference_steps);

        // Largest difference of each series, with the time step where it occurs
        let mut max_difference: BTreeMap<&str, (f64, usize)> = BTreeMap::new();

        for (i_step, (reference_step, new_step)) in reference_steps.iter().zip(new_steps).enumerate() {
            // The time is an input, so it only differs by the conversion to single precision
            if (reference_step.time - new_step.time).abs() > 1e-6 * reference_step.time.abs().max(1.0) {
                errors.push(format!(
                    "{} ({}): time {} in step {}, the reference has {}",
                    reference.case, system, new_step.time, i_step, reference_step.time
                ));
            }

            for (name, reference_entries) in &reference_step.values {
                let Some(new_entries) = new_step.values.get(name) else {
                    errors.push(format!(
                        "{} ({}): missing series {} in step {}", reference.case, system, name, i_step
                    ));
                    continue;
                };

                if new_entries.len() != reference_entries.len() {
                    errors.push(format!(
                        "{} ({}): series {} has {} entries in step {}, the reference has {}",
                        reference.case, system, name, new_entries.len(), i_step,
                        reference_entries.len()
                    ));
                    continue;
                }

                for (reference_entry, new_entry) in reference_entries.iter().zip(new_entries) {
                    let difference: Vec<f64> = reference_entry.iter()
                        .zip(new_entry)
                        .map(|(a, b)| a - b)
                        .collect();

                    let difference = if reference_entry.len() == new_entry.len() {
                        magnitude(&difference)
                    } else {
                        f64::INFINITY
                    };

                    let current = max_difference.entry(name.as_str()).or_insert((0.0, i_step));

                    // NaN must also give a failure
                    if !(difference <= current.0) {
                        *current = (difference, i_step);
                    }
                }
            }
        }

        for (name, (difference, i_step)) in max_difference {
            let scale = group_scale[group_of(name)];

            let tolerance = if scale > 0.0 {
                relative_tolerance(name) * scale
            } else {
                zero_tolerance
            };

            if !(difference <= tolerance) {
                errors.push(format!(
                    "{} ({}): series {} differs by {:e} in step {}, tolerance {:e} (scale of the \
                    group {}: {:e})",
                    reference.case, system, name, difference, i_step, tolerance, group_of(name),
                    scale
                ));
            }
        }
    }

    errors
}
