// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The format of the case files. See `reference_data/motion_rework/README.md`.
//!
//! The format only uses plain numbers and JSON values, and does not depend on the types of the
//! library, so that it does not change when the API changes during the motion rework. The motion
//! is described with the semantics of the new motion input (see `plans/motion_rework.md`).

use std::path::{Path, PathBuf};

use serde::Deserialize;
use serde_json::Value;

/// Three components, always in `f64` in the files
pub type Vec3 = [f64; 3];

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
/// A reference case
pub struct Case {
    pub name: String,
    pub description: String,
    pub kind: CaseKind,
    /// The rotation type of the Euler angles in the poses, as the name of a `RotationType` variant
    pub rotation_type: String,
    /// The reference frame velocity before the first step (world axes)
    pub initial_reference_frame_velocity: Vec3,
    /// The builder of the model, as JSON: a `SimulationBuilder` for `Simulation` cases and a
    /// `CompleteSailModelBuilder` for `CompleteSailModel` cases. The rotation type and the output
    /// coordinate system are not given here, but set by the adapter.
    pub setup: Value,
    pub steps: Vec<Step>,
    /// The bug fixes that are expected to change the results of this case. Documentation only.
    pub expected_changes: Vec<ExpectedChange>,
    /// The air velocity relative to the ground (true wind). Only used by `Simulation` cases.
    #[serde(default)]
    pub freestream: Option<Freestream>,
    /// The wind condition for `CompleteSailModel` cases, unless given in the step
    #[serde(default)]
    pub wind_condition: Option<WindConditionInput>,
    /// Whether the case is compared with single precision. False for cases that are
    /// ill-conditioned in single precision by design, e.g., rotations close to a half turn.
    #[serde(default = "default_true")]
    pub single_precision_check: bool,
}

fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub enum CaseKind {
    /// A lifting line `Simulation`, with the freestream given by the case
    Simulation,
    /// A `CompleteSailModel`, with the freestream from the wind environment
    CompleteSailModel,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExpectedChange {
    pub bug: usize,
    pub step: usize,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
/// One time step
pub struct Step {
    pub time: f64,
    pub time_step: f64,
    /// The motion of this time step. `None` means that no motion is set, i.e., no motion relative
    /// to the reference frame, with the pose and the reference frame velocity kept.
    pub motion: Option<MotionInput>,
    /// New local wing angles, set before the step
    #[serde(default)]
    pub local_wing_angles: Option<Vec<f64>>,
    /// New internal states, set before the step
    #[serde(default)]
    pub internal_states: Option<Vec<f64>>,
    /// What to run for `CompleteSailModel` cases
    #[serde(default)]
    pub action: Option<Action>,
    /// Overrides the wind condition of the case in this step
    #[serde(default)]
    pub wind_condition: Option<WindConditionInput>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
/// The motion input of a time step, with the semantics of `MotionInput` in the plan
pub struct MotionInput {
    /// Translation of the pose, relative to the reference frame
    pub translation: Vec3,
    /// Euler angles of the pose, around the x, y and z axes, applied as given by the rotation
    /// type of the case
    pub rotation: Vec3,
    pub body_velocity: BodyVelocityInput,
    /// New reference frame velocity (world axes). `None` keeps the current value.
    pub reference_frame_velocity: Option<Vec3>,
}

#[derive(Debug, Clone, Deserialize)]
pub enum BodyVelocityInput {
    /// No motion relative to the reference frame
    Static,
    /// Velocities from the change in pose since the previous step
    FiniteDifference,
    /// Total velocities (relative to the ground), in the given frame
    Given {
        linear: Vec3,
        angular: Vec3,
        frame: VelocityFrame,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub enum VelocityFrame {
    Body,
    World,
}

#[derive(Debug, Clone, Deserialize)]
/// The air velocity relative to the ground, as a function of the world position
pub enum Freestream {
    Uniform(Vec3),
    /// `velocity * (z / reference_height)^exponent`, and zero for z <= 0
    PowerLaw {
        velocity: Vec3,
        reference_height: f64,
        exponent: f64,
    },
}

impl Freestream {
    pub fn velocity_at(&self, point: Vec3) -> Vec3 {
        match self {
            Freestream::Uniform(velocity) => *velocity,
            Freestream::PowerLaw { velocity, reference_height, exponent } => {
                let factor = if point[2] > 0.0 {
                    (point[2] / reference_height).powf(*exponent)
                } else {
                    0.0
                };

                [velocity[0] * factor, velocity[1] * factor, velocity[2] * factor]
            }
        }
    }
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
/// A constant wind condition, with the default variation with height of `WindCondition`
pub struct WindConditionInput {
    pub direction_coming_from: f64,
    pub velocity: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub enum Action {
    /// A time step of the lifting line simulation, with the freestream from the wind environment,
    /// and an optional controller update
    DoStep { controller: Option<ControllerUpdate> },
    /// `simulate_steady_state_condition` with the given loading
    SteadyState { loading: f64 },
    /// `simulate_optimal_steady_state_condition` with the given maximum loading
    OptimalSteadyState { max_loading: f64 },
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ControllerUpdate {
    pub source: ControllerSource,
    pub loading: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
pub enum ControllerSource {
    /// Updated from the freestream, before the time step
    Freestream,
    /// Updated from the result of the time step, after it
    SimulationResult,
}

/// The folder with the case files, the reference data and the manifest
pub fn data_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("src/lifting_line/tests/reference_data/motion_rework")
}

/// Reads all case files, sorted by name
pub fn read_all_cases() -> Vec<Case> {
    let cases_dir = data_dir().join("cases");

    let mut paths: Vec<PathBuf> = std::fs::read_dir(&cases_dir)
        .unwrap_or_else(|e| panic!("Could not read {}: {}", cases_dir.display(), e))
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|ext| ext == "json"))
        .collect();

    paths.sort();

    paths.iter().map(|path| {
        let content = std::fs::read_to_string(path).unwrap();

        let case: Case = serde_json::from_str(&content)
            .unwrap_or_else(|e| panic!("Could not parse {}: {}", path.display(), e));

        assert_eq!(
            path.file_stem().unwrap().to_str().unwrap(), case.name,
            "The file name must be the name of the case"
        );

        case
    }).collect()
}
