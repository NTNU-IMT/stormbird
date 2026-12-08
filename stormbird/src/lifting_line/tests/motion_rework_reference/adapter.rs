// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The test adapter, which turns a case into calls to the API of the library, and the results into
//! the neutral output format.
//!
//! **This is the only part of the reference harness that is rewritten when the API changes.** This
//! version uses the API from before the motion rework (step 0), i.e., the motion setters on the
//! `LineForceModel` and `RigidBodyMotion`, with the ship velocity given as part of the freestream.
//!
//! How the motion semantics of the case files (the new `MotionInput`) are mapped to the old API:
//!
//! - The reference frame velocity `U_ref` is subtracted from the freestream at all points, i.e.,
//!   it is given as a ship velocity in the freestream, and the motion velocities are relative to
//!   the reference frame. For the complete sail model, it is the ship velocity vector.
//! - `Static`: the pose is set, and the motion velocities are zero.
//! - `FiniteDifference`: the finite difference setter of the line force model.
//! - `Given`: the pose is set, the velocities are converted to world axes with the new pose, and
//!   `U_ref` is subtracted from the linear velocity, as the given velocity is the total velocity.
//! - No motion: the pose is kept, and the motion velocities are set to zero (the old API would
//!   otherwise keep the velocities of the previous step).

use stormath::spatial_vector::SpatialVector;
use stormath::spatial_vector::transformations::RotationType;
use stormath::type_aliases::Float;

use serde_json::Value;

use crate::common_utils::results::simulation::SimulationResult;
use crate::lifting_line::complete_sail_model::CompleteSailModel;
use crate::lifting_line::simulation_builder::SimulationBuilder;
use crate::line_force_model::LineForceModel;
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

/// Sets the rotation type and the output coordinate system in the line force model builder
fn prepare_line_force_model_setup(line_force_model: &mut Value, case: &Case, output_system: &str) {
    let object = line_force_model.as_object_mut().expect("The line force model must be an object");

    object.insert("rotation_type".to_string(), Value::String(case.rotation_type.clone()));
    object.insert("output_coordinate_system".to_string(), Value::String(output_system.to_string()));
}

fn rotation_type(case: &Case) -> RotationType {
    serde_json::from_value(Value::String(case.rotation_type.clone())).unwrap()
}

/// Applies the wing inputs and the motion of a step, and updates the reference frame velocity
fn apply_step_inputs(
    line_force_model: &mut LineForceModel,
    step: &Step,
    reference_frame_velocity: &mut SpatialVector,
) {
    if let Some(angles) = &step.local_wing_angles {
        let angles: Vec<Float> = angles.iter().map(|v| *v as Float).collect();
        line_force_model.set_local_wing_angles(&angles);
    }

    if let Some(states) = &step.internal_states {
        let states: Vec<Float> = states.iter().map(|v| *v as Float).collect();
        line_force_model.set_internal_state(&states);
    }

    let Some(motion) = &step.motion else {
        line_force_model.rigid_body_motion.velocity_linear = SpatialVector::default();
        line_force_model.rigid_body_motion.velocity_angular = SpatialVector::default();
        line_force_model.update_global_data_representations();

        return;
    };

    if let Some(velocity) = motion.reference_frame_velocity {
        *reference_frame_velocity = to_vector(velocity);
    }

    let translation = to_vector(motion.translation);
    let rotation = to_vector(motion.rotation);

    match &motion.body_velocity {
        BodyVelocityInput::Static => {
            line_force_model.set_translation_and_rotation(translation, rotation);
            line_force_model.rigid_body_motion.velocity_linear = SpatialVector::default();
            line_force_model.rigid_body_motion.velocity_angular = SpatialVector::default();
        },
        BodyVelocityInput::FiniteDifference => {
            line_force_model.set_translation_and_rotation_with_finite_difference_for_the_velocity(
                step.time_step as Float,
                translation,
                rotation
            );
        },
        BodyVelocityInput::Given { linear, angular, frame } => {
            line_force_model.set_translation_and_rotation(translation, rotation);

            let motion = &mut line_force_model.rigid_body_motion;

            let (linear, angular) = match frame {
                VelocityFrame::World => (to_vector(*linear), to_vector(*angular)),
                VelocityFrame::Body => (
                    motion.vector_from_body_fixed_to_global_coordinate_system(to_vector(*linear)),
                    motion.vector_from_body_fixed_to_global_coordinate_system(to_vector(*angular)),
                ),
            };

            motion.velocity_linear = linear - *reference_frame_velocity;
            motion.velocity_angular = angular;
        },
    }
}

/// Converts a result to the neutral output format
fn record(result: &SimulationResult, line_force_model: &LineForceModel) -> StepOutput {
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
    output.insert("solver_input_velocity_world", vectors(&result.solver_input_ctrl_points_velocity));
    output.insert("ctrl_points_world", vectors(&result.ctrl_points));
    output.insert("input_power", scalars(&result.input_power));

    output.insert("local_wing_angles", scalars(&line_force_model.local_wing_angles));
    output.insert("internal_state", scalars(&line_force_model.internal_state_representative_values()));

    let motion = &result.rigid_body_motion;

    output.insert("pose_translation", vec![from_vector(motion.translation)]);
    output.insert("pose_rotation", vec![from_vector(motion.rotation)]);
    output.insert("motion_velocity_linear_world", vec![from_vector(motion.velocity_linear)]);
    output.insert("motion_velocity_angular_world", vec![from_vector(motion.velocity_angular)]);

    output
}

/// Runs a case with the given output coordinate system ("Body" or "Global")
pub fn run_case(case: &Case, output_system: &str) -> Vec<StepOutput> {
    let _ = rotation_type(case); // Checks that the rotation type is valid

    match case.kind {
        CaseKind::Simulation => run_simulation_case(case, output_system),
        CaseKind::CompleteSailModel => run_complete_sail_model_case(case, output_system),
    }
}

fn run_simulation_case(case: &Case, output_system: &str) -> Vec<StepOutput> {
    let mut setup = case.setup.clone();
    prepare_line_force_model_setup(&mut setup["line_force_model"], case, output_system);

    let mut simulation = SimulationBuilder::new_from_string(&setup.to_string())
        .unwrap_or_else(|e| panic!("Could not build the case {}: {:?}", case.name, e))
        .build()
        .unwrap_or_else(|e| panic!("Could not build the case {}: {:?}", case.name, e));

    let freestream = case.freestream.as_ref().expect("Simulation cases must have a freestream");

    let mut reference_frame_velocity = to_vector(case.initial_reference_frame_velocity);

    let mut outputs = Vec::with_capacity(case.steps.len());

    for step in &case.steps {
        apply_step_inputs(&mut simulation.line_force_model, step, &mut reference_frame_velocity);

        let freestream_velocity: Vec<SpatialVector> = simulation.get_freestream_velocity_points()
            .iter()
            .map(|point| {
                let point = [point[0] as f64, point[1] as f64, point[2] as f64];

                to_vector(freestream.velocity_at(point)) - reference_frame_velocity
            })
            .collect();

        let result = simulation.do_step(
            step.time as Float,
            step.time_step as Float,
            &freestream_velocity
        );

        outputs.push(record(&result, &simulation.line_force_model));
    }

    outputs
}

fn run_complete_sail_model_case(case: &Case, output_system: &str) -> Vec<StepOutput> {
    let mut setup = case.setup.clone();
    prepare_line_force_model_setup(
        &mut setup["lifting_line_simulation"]["line_force_model"], case, output_system
    );

    let mut model = CompleteSailModel::new_from_string(&setup.to_string())
        .unwrap_or_else(|e| panic!("Could not build the case {}: {:?}", case.name, e));

    let mut reference_frame_velocity = to_vector(case.initial_reference_frame_velocity);

    let mut outputs = Vec::with_capacity(case.steps.len());

    for step in &case.steps {
        apply_step_inputs(
            &mut model.lifting_line_simulation.line_force_model,
            step,
            &mut reference_frame_velocity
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

        let result = match action {
            Action::DoStep { controller } => {
                let freestream_velocity = model.freestream_velocity_with_ship_velocity_vector(
                    &wind_condition,
                    reference_frame_velocity,
                    time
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

        outputs.push(record(&result, &model.lifting_line_simulation.line_force_model));
    }

    outputs
}

/// Runs a case with both output coordinate systems
pub fn run_case_all_outputs(case: &Case) -> CaseOutput {
    let mut output = CaseOutput {
        case: case.name.clone(),
        format_version: FORMAT_VERSION,
        ..Default::default()
    };

    for system in OUTPUT_SYSTEMS {
        output.outputs.insert(system.to_string(), run_case(case, system));
    }

    output
}
