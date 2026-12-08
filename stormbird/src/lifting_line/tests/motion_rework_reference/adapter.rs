// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The test adapter, which turns a case into calls to the API of the library, and the results into
//! the neutral output format.
//!
//! **This is the only part of the reference harness that is rewritten when the API changes.** This
//! version uses the motion input of the motion rework (step 4), with the semantics of the case files
//! passed through unchanged for `Simulation` cases: the true wind as the freestream, and the pose,
//! the body velocity and the reference frame velocity `U_ref` as a `MotionInput`.
//!
//! The complete sail model keeps the ship velocity in the freestream until step 8 of the rework, so
//! `CompleteSailModel` cases use the same mapping as the step 0 adapter: `U_ref` is the ship velocity
//! vector of the complete sail model (and the reference frame velocity of the simulation stays
//! zero), and `Given` velocities are converted to world axes with the new pose, minus `U_ref`.

use stormath::spatial_vector::SpatialVector;
use stormath::rotation::RotationType;
use stormath::type_aliases::Float;
use stormath::consts::PI;
use stormath::frame::{FrameVector, RigidBodyVelocity};

use serde_json::Value;

use crate::common_utils::motion as lib_motion;
use crate::common_utils::results::simulation::SimulationResult;
use crate::lifting_line::complete_sail_model::CompleteSailModel;
use crate::lifting_line::simulation::Simulation;
use crate::lifting_line::simulation_builder::SimulationBuilder;
use crate::wind::wind_condition::WindCondition;

use super::case::*;
use super::output::*;

fn to_vector(v: Vec3) -> SpatialVector {
    SpatialVector::from([v[0] as Float, v[1] as Float, v[2] as Float])
}

fn from_vector(v: SpatialVector) -> Vec<f64> {
    vec![v[0] as f64, v[1] as f64, v[2] as f64]
}

fn vectors(values: &[SpatialVector]) -> Vec<Vec<f64>> {
    values.iter().map(|v| from_vector(*v)).collect()
}

fn scalars(values: &[Float]) -> Vec<Vec<f64>> {
    values.iter().map(|v| vec![*v as f64]).collect()
}

/// Sets the rotation type in the line force model builder
fn prepare_line_force_model_setup(line_force_model: &mut Value, case: &Case) {
    let object = line_force_model.as_object_mut().expect("The line force model must be an object");

    object.insert("rotation_type".to_string(), Value::String(case.rotation_type.clone()));
}

fn rotation_type(case: &Case) -> RotationType {
    serde_json::from_value(Value::String(case.rotation_type.clone())).unwrap()
}

/// The Euler angles of the initial pose in the line force model builder
fn initial_rotation(line_force_model: &Value) -> SpatialVector {
    line_force_model.get("rotation")
        .map(|value| serde_json::from_value(value.clone()).unwrap())
        .unwrap_or_default()
}

/// How the motion of the case is given to the library
#[derive(Debug, Clone, Copy, PartialEq)]
enum MotionMapping {
    /// The case semantics, unchanged (`Simulation` cases)
    Direct,
    /// `U_ref` as the ship velocity in the freestream (`CompleteSailModel` cases, until step 8)
    ShipVelocityInFreestream,
}

/// The state of the case that the adapter keeps track of between the steps
struct CaseState {
    /// The current reference frame velocity of the case (world axes)
    reference_frame_velocity: SpatialVector,
    /// The Euler angles of the last pose given in the case, used to report the angles of the pose
    /// in the same form
    input_rotation: SpatialVector,
}

/// Applies the wing inputs and the motion of a step
fn apply_step_inputs(
    simulation: &mut Simulation,
    case: &Case,
    step: &Step,
    state: &mut CaseState,
    mapping: MotionMapping,
) {
    if let Some(angles) = &step.local_wing_angles {
        let angles: Vec<Float> = angles.iter().map(|v| *v as Float).collect();
        simulation.line_force_model.set_local_wing_angles(&angles);
    }

    if let Some(states) = &step.internal_states {
        let states: Vec<Float> = states.iter().map(|v| *v as Float).collect();
        simulation.line_force_model.set_internal_state(&states);
    }

    let Some(motion) = &step.motion else {
        return;
    };

    if let Some(velocity) = motion.reference_frame_velocity {
        state.reference_frame_velocity = to_vector(velocity);
    }

    state.input_rotation = to_vector(motion.rotation);

    let pose = lib_motion::PoseInput::from_euler_angles(
        to_vector(motion.translation),
        to_vector(motion.rotation),
        rotation_type(case),
    );

    let body_velocity = match &motion.body_velocity {
        BodyVelocityInput::Static => lib_motion::BodyVelocityInput::Static,
        BodyVelocityInput::FiniteDifference => lib_motion::BodyVelocityInput::FiniteDifference,
        BodyVelocityInput::Given { linear, angular, frame } => {
            let (linear, angular) = (to_vector(*linear), to_vector(*angular));

            let velocity = match frame {
                VelocityFrame::Body => lib_motion::VelocityInput::Body(RigidBodyVelocity {
                    linear: FrameVector::from_raw(linear),
                    angular: FrameVector::from_raw(angular),
                }),
                VelocityFrame::World => lib_motion::VelocityInput::World(RigidBodyVelocity {
                    linear: FrameVector::from_raw(linear),
                    angular: FrameVector::from_raw(angular),
                }),
            };

            let velocity = match mapping {
                MotionMapping::Direct => velocity,
                MotionMapping::ShipVelocityInFreestream => {
                    // The total velocity minus the ship velocity, in world axes
                    let world = velocity.in_body_axes(&pose.pose()).rotated(&pose.pose());

                    lib_motion::VelocityInput::World(RigidBodyVelocity {
                        linear: world.linear - FrameVector::from_raw(state.reference_frame_velocity),
                        angular: world.angular,
                    })
                },
            };

            lib_motion::BodyVelocityInput::Given(velocity)
        },
    };

    let reference_frame_velocity = match mapping {
        MotionMapping::Direct => motion.reference_frame_velocity
            .map(|velocity| FrameVector::from_raw(to_vector(velocity))),
        MotionMapping::ShipVelocityInFreestream => None,
    };

    simulation.set_motion(lib_motion::MotionInput {
        pose,
        body_velocity,
        reference_frame_velocity,
    }).unwrap();
}

/// The angle closest to the reference angle that is equal to the given angle, up to whole turns
fn closest_equivalent_angle(angle: Float, reference: Float) -> Float {
    angle + 2.0 * PI * ((reference - angle) / (2.0 * PI)).round()
}

/// The outputs of one time step, for each output coordinate system
type StepOutputs = [StepOutput; 2];

/// Converts a result, in the body frame, to the neutral output format, for both output coordinate
/// systems: `Body` directly, and `Global` from the result converted with `to_world` (step 6 of the
/// motion rework removed the output coordinate system of the line force model)
fn record(body_result: &SimulationResult, simulation: &Simulation, state: &CaseState) -> StepOutputs {
    let world_result = body_result.to_world();

    OUTPUT_SYSTEMS.map(|system| {
        let result = match system {
            "Body" => body_result,
            "Global" => &world_result,
            _ => unreachable!(),
        };

        record_in_frame(result, &world_result, simulation, state)
    })
}

/// Converts a result in the frame of the output coordinate system to the neutral output format.
/// `world_result` is the same result in the world frame, for the series that are in world axes in
/// both outputs.
fn record_in_frame(
    result: &SimulationResult,
    world_result: &SimulationResult,
    simulation: &Simulation,
    state: &CaseState,
) -> StepOutput {
    let line_force_model = &simulation.line_force_model;

    let mut output = StepOutput::new(result.time as f64);

    let integrated = |f: &dyn Fn(&crate::common_utils::forces_and_moments::IntegratedValues) -> SpatialVector| {
        result.integrated_forces.iter().map(|v| from_vector(f(v))).collect::<Vec<_>>()
    };

    output.insert("force_total", integrated(&|v| v.total));
    output.insert("force_circulatory", integrated(&|v| v.circulatory));
    output.insert("force_viscous_lift", integrated(&|v| v.viscous_lift));
    output.insert("force_sectional_drag", integrated(&|v| v.sectional_drag));
    output.insert("force_added_mass", integrated(&|v| v.added_mass));

    output.insert(
        "moment_total",
        result.integrated_moments.iter().map(|v| from_vector(v.total)).collect()
    );
    output.insert(
        "moment_gyroscopic",
        result.integrated_moments.iter().map(|v| from_vector(v.gyroscopic)).collect()
    );

    output.insert("sectional_force_total", vectors(&result.sectional_forces.total));
    output.insert("circulation", scalars(&result.force_input.circulation_strength));
    output.insert("angles_of_attack", scalars(&result.force_input.angles_of_attack));
    output.insert("felt_velocity", vectors(&result.force_input.velocity));
    output.insert("acceleration", vectors(&result.force_input.acceleration));
    // The control points and the solver input velocity are in world axes in both outputs
    output.insert(
        "solver_input_velocity_world",
        vectors(&world_result.solver_input_ctrl_points_velocity)
    );
    output.insert("ctrl_points_world", vectors(&world_result.ctrl_points));
    output.insert("input_power", scalars(&result.input_power));

    output.insert("local_wing_angles", scalars(&line_force_model.local_wing_angles));
    output.insert("internal_state", scalars(&line_force_model.internal_state_representative_values()));

    let motion = &result.motion;

    // The Euler angles of the pose, in the same form as the input of the case
    let rotation = SpatialVector::from(std::array::from_fn(|i| {
        closest_equivalent_angle(motion.euler_angles[i], state.input_rotation[i])
    }));

    output.insert("pose_translation", vec![from_vector(motion.pose.translation().raw())]);
    output.insert("pose_rotation", vec![from_vector(rotation)]);
    output.insert(
        "motion_velocity_linear_world",
        vec![from_vector(motion.linear_velocity_relative_to_reference_frame().raw())]
    );
    output.insert(
        "motion_velocity_angular_world",
        vec![from_vector(motion.angular_velocity_world().raw())]
    );

    output
}

/// Runs a case, and returns the outputs of each time step for both output coordinate systems
fn run_case(case: &Case) -> Vec<StepOutputs> {
    let _ = rotation_type(case); // Checks that the rotation type is valid

    match case.kind {
        CaseKind::Simulation => run_simulation_case(case),
        CaseKind::CompleteSailModel => run_complete_sail_model_case(case),
    }
}

fn run_simulation_case(case: &Case) -> Vec<StepOutputs> {
    let mut setup = case.setup.clone();
    prepare_line_force_model_setup(&mut setup["line_force_model"], case);

    setup.as_object_mut().unwrap().insert(
        "reference_frame_velocity".to_string(),
        serde_json::to_value(to_vector(case.initial_reference_frame_velocity)).unwrap()
    );

    let mut simulation = SimulationBuilder::new_from_string(&setup.to_string())
        .unwrap_or_else(|e| panic!("Could not build the case {}: {:?}", case.name, e))
        .build()
        .unwrap_or_else(|e| panic!("Could not build the case {}: {:?}", case.name, e));

    let freestream = case.freestream.as_ref().expect("Simulation cases must have a freestream");

    let mut state = CaseState {
        reference_frame_velocity: to_vector(case.initial_reference_frame_velocity),
        input_rotation: initial_rotation(&setup["line_force_model"]),
    };

    let mut outputs = Vec::with_capacity(case.steps.len());

    for step in &case.steps {
        apply_step_inputs(&mut simulation, case, step, &mut state, MotionMapping::Direct);

        let freestream_velocity: Vec<SpatialVector> = simulation.get_freestream_velocity_points()
            .iter()
            .map(|point| {
                let point = [point[0] as f64, point[1] as f64, point[2] as f64];

                to_vector(freestream.velocity_at(point))
            })
            .collect();

        let result = simulation.do_step(
            step.time as Float,
            step.time_step as Float,
            &freestream_velocity
        );

        outputs.push(record(&result, &simulation, &state));
    }

    outputs
}

fn run_complete_sail_model_case(case: &Case) -> Vec<StepOutputs> {
    let mut setup = case.setup.clone();
    prepare_line_force_model_setup(&mut setup["lifting_line_simulation"]["line_force_model"], case);

    let mut model = CompleteSailModel::new_from_string(&setup.to_string())
        .unwrap_or_else(|e| panic!("Could not build the case {}: {:?}", case.name, e));

    let mut state = CaseState {
        reference_frame_velocity: to_vector(case.initial_reference_frame_velocity),
        input_rotation: initial_rotation(&setup["lifting_line_simulation"]["line_force_model"]),
    };

    let mut outputs = Vec::with_capacity(case.steps.len());

    for step in &case.steps {
        apply_step_inputs(
            &mut model.lifting_line_simulation,
            case,
            step,
            &mut state,
            MotionMapping::ShipVelocityInFreestream,
        );

        let wind = step.wind_condition.or(case.wind_condition)
            .expect("Complete sail model cases must have a wind condition");

        let wind_condition = WindCondition::new_constant(
            wind.direction_coming_from as Float,
            wind.velocity as Float
        );

        let time = step.time as Float;
        let time_step = step.time_step as Float;

        let action = step.action.as_ref().expect("Complete sail model steps must have an action");

        let reference_frame_velocity = state.reference_frame_velocity;

        let result = match action {
            Action::DoStep { controller } => {
                let freestream_velocity = model.freestream_velocity_with_ship_velocity_vector(
                    &wind_condition,
                    reference_frame_velocity,
                    time,
                    time_step,
                );

                if let Some(update) = controller {
                    if update.source == ControllerSource::Freestream {
                        model.apply_controller_based_on_freestream(
                            time, time_step, update.loading as Float, &freestream_velocity
                        );
                    }
                }

                let result = model.lifting_line_simulation.do_step(
                    time,
                    time_step,
                    &freestream_velocity
                );

                if let Some(update) = controller {
                    if update.source == ControllerSource::SimulationResult {
                        model.apply_controller_based_on_simulation_result(
                            time, time_step, update.loading as Float, &result
                        );
                    }
                }

                result
            },
            Action::SteadyState { loading } => {
                model.simulate_steady_state_condition_with_ship_velocity_vector(
                    &wind_condition,
                    reference_frame_velocity,
                    *loading as Float
                )
            },
            Action::OptimalSteadyState { max_loading } => {
                model.simulate_optimal_steady_state_condition_with_ship_velocity_vector(
                    &wind_condition,
                    reference_frame_velocity,
                    *max_loading as Float
                )
            },
        };

        outputs.push(record(&result, &model.lifting_line_simulation, &state));
    }

    outputs
}

/// Runs a case, with the outputs for both output coordinate systems
pub fn run_case_all_outputs(case: &Case) -> CaseOutput {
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
