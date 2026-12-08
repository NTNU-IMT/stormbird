// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the dynamic stall model in actuator line simulations

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;

use crate::line_force_model::builder::LineForceModelBuilder;
use crate::line_force_model::builder::single_wing::WingBuilder;
use crate::section_models::SectionModel;
use crate::section_models::foil::Foil;
use crate::section_models::dynamic_stall::DynamicStallModelBuilder;
use crate::test_utils::tolerance;

use super::ActuatorLine;
use super::builder::ActuatorLineBuilder;
use super::solver::SolverSettings;

const VELOCITY: Float = 10.0;
const TIME_STEP: Float = 0.01;
const MAX_ANGLE_DEG: Float = 35.0;
const NR_TIME_STEPS: usize = 40;

/// An actuator line model of a single wing, without damping of the circulation, so that the result
/// in each call to `do_step` only depends on the velocity and the state of the dynamic stall model
fn actuator_line(dynamic_stall: Option<DynamicStallModelBuilder>) -> ActuatorLine {
    let mut line_force_model = LineForceModelBuilder::new(10);

    line_force_model.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 5.0]),
        ],
        chord_vectors: vec![
            SpatialVector::from([1.0, 0.0, 0.0]),
            SpatialVector::from([1.0, 0.0, 0.0]),
        ],
        section_model: SectionModel::SingleElementFoil(Foil::default()),
        dynamic_stall,
        ..Default::default()
    });

    ActuatorLineBuilder {
        solver_settings: SolverSettings { damping_factor: 1.0 },
        ..ActuatorLineBuilder::new(line_force_model)
    }.build().unwrap()
}

/// Ramps the wing angle linearly from zero to the max angle, with a constant velocity at the
/// control points, and calls `do_step` the given number of times in each time step, as in a CFD
/// solver with outer iterations. Returns the lift and the amount of stall on the first line element
/// at each time step.
fn ramp(actuator_line: &mut ActuatorLine, nr_iterations_per_step: usize) -> (Vec<Float>, Vec<Float>) {
    let max_angle = Float::to_radians(MAX_ANGLE_DEG);

    let mut lift = Vec::with_capacity(NR_TIME_STEPS);
    let mut amount_of_stall = Vec::with_capacity(NR_TIME_STEPS);

    for i in 0..NR_TIME_STEPS {
        let time = i as Float * TIME_STEP;

        let wing_angle = max_angle * (i as Float / (NR_TIME_STEPS - 1) as Float);

        actuator_line.line_force_model.set_local_wing_angles(&[wing_angle]);

        actuator_line.ctrl_points_velocity = vec![
            SpatialVector::from([VELOCITY, 0.0, 0.0]);
            actuator_line.line_force_model.nr_span_lines()
        ];

        for _ in 0..nr_iterations_per_step {
            actuator_line.do_step(time, TIME_STEP);
        }

        let result = actuator_line.simulation_result.as_ref().unwrap();

        lift.push(result.integrated_forces_sum()[1].abs());
        amount_of_stall.push(result.force_input.amount_of_stall[0]);
    }

    (lift, amount_of_stall)
}

fn assert_all_close(a: &[Float], b: &[Float]) {
    for (a, b) in a.iter().zip(b.iter()) {
        assert!(
            (a - b).abs() <= tolerance(1e-9, 1e-5) * a.abs().max(1.0),
            "Different values: {} != {}", a, b
        );
    }
}

#[test]
fn outer_iterations_do_not_change_the_dynamic_stall_state() {
    let (lift_single, stall_single) = ramp(
        &mut actuator_line(Some(DynamicStallModelBuilder::default())), 1
    );
    let (lift_multiple, stall_multiple) = ramp(
        &mut actuator_line(Some(DynamicStallModelBuilder::default())), 4
    );

    assert_all_close(&lift_single, &lift_multiple);
    assert_all_close(&stall_single, &stall_multiple);
}

#[test]
fn zero_time_constants_give_the_same_result_as_without_dynamic_stall() {
    let (lift_static, stall_static) = ramp(&mut actuator_line(None), 1);
    let (lift_dynamic, stall_dynamic) = ramp(
        &mut actuator_line(Some(DynamicStallModelBuilder {
            pressure_time_constant: Some(0.0),
            separation_time_constant: Some(0.0),
            vortex_time_constant: Some(0.0),
            ..Default::default()
        })),
        1
    );

    assert_all_close(&lift_static, &lift_dynamic);
    assert_all_close(&stall_static, &stall_dynamic);
}

#[test]
fn dynamic_stall_increases_the_max_lift_during_a_fast_ramp() {
    let (lift_static, _) = ramp(&mut actuator_line(None), 1);
    let (lift_dynamic, _) = ramp(&mut actuator_line(Some(DynamicStallModelBuilder::default())), 1);

    let max_lift_static = lift_static.iter().cloned().fold(0.0, Float::max);
    let max_lift_dynamic = lift_dynamic.iter().cloned().fold(0.0, Float::max);

    assert!(
        max_lift_dynamic > 1.05 * max_lift_static,
        "The dynamic stall model does not increase the max lift. Static = {}, dynamic = {}",
        max_lift_static, max_lift_dynamic
    );
}

#[test]
fn amount_of_stall_in_the_result_is_the_one_used_for_the_forces() {
    let mut actuator_line_static = actuator_line(None);
    let mut actuator_line_dynamic = actuator_line(Some(DynamicStallModelBuilder::default()));

    let (_, stall_static) = ramp(&mut actuator_line_static, 1);
    let (_, stall_dynamic) = ramp(&mut actuator_line_dynamic, 1);

    // Without dynamic stall, the amount of stall is the static value from the foil model
    let result = actuator_line_static.simulation_result.as_ref().unwrap();

    let foil = Foil::default();

    for (angle_of_attack, amount_of_stall) in result.force_input.angles_of_attack.iter()
        .zip(result.force_input.amount_of_stall.iter())
    {
        assert_eq!(*amount_of_stall, foil.amount_of_stall(*angle_of_attack));
    }

    // The foil is stalled at the end of the ramp, but the dynamic amount of stall is lagging
    let last_index = NR_TIME_STEPS - 1;

    assert!(stall_static[last_index] > 0.5);
    assert!(
        stall_dynamic[last_index] < stall_static[last_index],
        "The dynamic amount of stall is not lagging. Static = {}, dynamic = {}",
        stall_static[last_index], stall_dynamic[last_index]
    );
}

#[test]
fn invalid_settings_give_errors() {
    let mut builder = LineForceModelBuilder::new(10);
    builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 10.0]),
        ],
        chord_vectors: vec![SpatialVector::from([2.0, 0.0, 0.0]); 2],
        section_model: SectionModel::SingleElementFoil(Foil::default()),
        ..Default::default()
    });

    assert!(ActuatorLineBuilder {
        write_iterations_full_result: 0,
        ..ActuatorLineBuilder::new(builder.clone())
    }.build().is_err());

    // The extrapolation of the end velocities needs at least three line elements on each wing
    let mut builder_with_two_sections = builder.clone();
    builder_with_two_sections.nr_sections = 2;

    let mut extrapolating_builder = ActuatorLineBuilder::new(builder_with_two_sections);
    extrapolating_builder.sampling_settings.extrapolate_end_velocities = true;

    assert!(extrapolating_builder.build().is_err());

    builder.local_wing_angles = vec![0.0, 0.0];

    assert!(ActuatorLineBuilder::new(builder).build().is_err());

    assert!(ActuatorLine::new_from_string("not json").is_err());
    assert!(ActuatorLine::new_from_file("this_file_does_not_exist.json").is_err());
}

#[test]
/// The wake points of a dynamic lifting line correction are available after the first call to
/// `do_step`, only move in the first call of each time step, and can be given sampled velocities
fn dynamic_correction_wake_points_through_the_actuator_line() {
    use super::corrections::lifting_line::{
        LiftingLineCorrectionBuilder,
        CorrectionWakeBuilder,
        DynamicCorrectionWakeBuilder,
    };

    let mut line_force_model = LineForceModelBuilder::new(10);

    line_force_model.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 5.0]),
        ],
        chord_vectors: vec![SpatialVector::from([1.0, 0.0, 0.0]); 2],
        section_model: SectionModel::SingleElementFoil(Foil::default()),
        ..Default::default()
    });

    let mut actuator_line = ActuatorLineBuilder {
        lifting_line_correction: Some(LiftingLineCorrectionBuilder {
            wake: CorrectionWakeBuilder::Dynamic(DynamicCorrectionWakeBuilder {
                nr_panels_per_line_element: 20,
                ..Default::default()
            }),
            ..Default::default()
        }),
        ..ActuatorLineBuilder::new(line_force_model)
    }.build().unwrap();

    let angle = Float::to_radians(5.0);
    let velocity = VELOCITY * SpatialVector::from([angle.cos(), angle.sin(), 0.0]);

    actuator_line.ctrl_points_velocity = vec![velocity; actuator_line.line_force_model.nr_span_lines()];

    assert_eq!(actuator_line.nr_wake_points_to_sample(), 0);
    assert!(actuator_line.correction_wake_as_vtk(false).is_none());

    actuator_line.do_step(0.0, TIME_STEP);

    let nr_wake_points = actuator_line.nr_wake_points_to_sample();

    assert_eq!(nr_wake_points, 11 * 21);

    let mut points = actuator_line.wake_points_to_sample().to_vec();

    for time_step_index in 1..5 {
        let time = time_step_index as Float * TIME_STEP;

        // A sideways component that changes in each time step, so that the wake moves
        let wake_point_velocity = velocity + SpatialVector::from([0.0, 0.5 * time_step_index as Float, 0.0]);

        actuator_line.set_wake_points_velocity(&vec![wake_point_velocity; nr_wake_points]);

        // Outer iterations
        for _ in 0..3 {
            actuator_line.do_step(time, TIME_STEP);
        }

        let new_points = actuator_line.wake_points_to_sample().to_vec();

        assert_ne!(points, new_points);

        actuator_line.do_step(time, TIME_STEP);

        assert_eq!(new_points, actuator_line.wake_points_to_sample());

        points = new_points;
    }

    let circulation = &actuator_line.simulation_result.as_ref().unwrap().force_input.circulation_strength;

    assert!(circulation.iter().all(|value| value.is_finite() && *value != 0.0));

    // The wake can be written to a file
    let file_path = std::env::temp_dir().join(format!("stormbird_correction_wake_{}.vtk", std::process::id()));

    assert!(actuator_line.write_correction_wake_to_vtk_file(&file_path, true).unwrap());

    let content = std::fs::read(&file_path).unwrap();
    std::fs::remove_file(&file_path).unwrap();

    assert_eq!(Some(content), actuator_line.correction_wake_as_vtk(true));
}

#[test]
/// The relative projection weight, which is compared with the weight limits, is one at the control
/// points, and does not depend on the size of the wing, unlike the projection weight itself
fn relative_projection_weight_does_not_depend_on_the_size() {
    let relative_weights: Vec<Float> = [1.0, 20.0].iter().map(|&scale: &Float| {
        let mut line_force_model = LineForceModelBuilder::new(10);

        line_force_model.add_wing(WingBuilder {
            section_points: vec![
                SpatialVector::from([0.0, 0.0, 0.0]),
                SpatialVector::from([0.0, 0.0, 5.0 * scale]),
            ],
            chord_vectors: vec![SpatialVector::from([scale, 0.0, 0.0]); 2],
            section_model: SectionModel::SingleElementFoil(Foil::default()),
            ..Default::default()
        });

        let actuator_line = ActuatorLineBuilder::new(line_force_model).build().unwrap();

        let line_index = 3;
        let ctrl_point = actuator_line.line_force_model.world_geometry.span_lines[line_index].ctrl_point().raw();

        let (index_at_ctrl_point, weight_at_ctrl_point) =
            actuator_line.dominating_line_element_and_weight_at_point(ctrl_point);

        assert_eq!(index_at_ctrl_point, line_index);
        assert!(
            (actuator_line.relative_projection_weight(line_index, weight_at_ctrl_point) - 1.0).abs()
                < tolerance(1e-12, 1e-5)
        );

        // Half a chord downstream of the control point
        let point = ctrl_point + SpatialVector::from([0.5 * scale, 0.0, 0.0]);

        let (index, weight) = actuator_line.dominating_line_element_and_weight_at_point(point);

        actuator_line.relative_projection_weight(index, weight)
    }).collect();

    assert!(relative_weights[0] > 0.0 && relative_weights[0] < 1.0);
    assert!((relative_weights[0] - relative_weights[1]).abs() < tolerance(1e-12, 1e-5));
}

#[test]
/// Unknown fields give errors, and the widths of the Gaussian projection have default values, so
/// that one of them can be given alone
fn projection_settings_from_json() {
    use super::projection::ProjectionSettings;

    let settings: ProjectionSettings = serde_json::from_str(
        r#"{"projection_function": {"chord_factor": 0.3}}"#
    ).unwrap();

    assert_eq!(settings.projection_function.chord_factor, 0.3);
    assert_eq!(settings.projection_function.thickness_factor, 0.4);

    assert!(serde_json::from_str::<ProjectionSettings>(
        r#"{"projection_function": {"chord_facter": 0.3}}"#
    ).is_err());
}

/// An actuator line model of a single foil with a fixed pose from the builder, without damping of
/// the circulation
fn actuator_line_with_pose(
    translation: SpatialVector,
    rotation: SpatialVector,
    realign_sectional_forces: bool,
) -> ActuatorLine {
    use super::projection::ProjectionSettings;

    let mut line_force_model = LineForceModelBuilder::new(10);

    line_force_model.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 5.0]),
        ],
        chord_vectors: vec![SpatialVector::from([1.0, 0.0, 0.0]); 2],
        section_model: SectionModel::SingleElementFoil(Foil::default()),
        ..Default::default()
    });

    line_force_model.translation = translation;
    line_force_model.rotation = rotation;

    ActuatorLineBuilder {
        solver_settings: SolverSettings { damping_factor: 1.0 },
        projection_settings: ProjectionSettings {
            realign_sectional_forces,
            project_sectional_drag: true,
            ..Default::default()
        },
        ..ActuatorLineBuilder::new(line_force_model)
    }.build().unwrap()
}

fn assert_vectors_close(a: &[SpatialVector], b: &[SpatialVector], scale: Float) {
    assert_eq!(a.len(), b.len());

    for (a, b) in a.iter().zip(b.iter()) {
        assert!(
            (*a - *b).length() <= tolerance(1e-9, 1e-4) * scale,
            "Different vectors: {:?} != {:?}", a, b
        );
    }
}

#[test]
/// Bug fix 10 (motion rework): the forces that are projected onto the CFD grid are in the world
/// frame, also when the pose from the builder is rotated. Without realignment, the projected forces
/// equal the circulatory and drag forces of the result converted to the world frame. With and
/// without realignment, a rotated and translated pose with the sampled velocity rotated in the same
/// way gives the same circulation, and projected forces that are the forces of the identity pose
/// rotated with the pose.
fn projected_forces_are_in_the_world_frame() {
    use crate::common_utils::frames::{Body, Pose};
    use stormath::frame::FrameVector;
    use stormath::rotation::RotationType;

    let translation = SpatialVector::from([10.0, -4.0, 2.0]);
    let rotation = SpatialVector::from([
        Float::to_radians(15.0), Float::to_radians(-10.0), Float::to_radians(120.0)
    ]);

    let pose = Pose::from_euler_angles(
        FrameVector::from_raw(translation), rotation, RotationType::default()
    );

    let angle = Float::to_radians(6.0);
    let body_velocity = VELOCITY * SpatialVector::from([angle.cos(), angle.sin(), 0.0]);
    let world_velocity = pose.apply_vector(FrameVector::<Body>::from_raw(body_velocity)).raw();

    let rotate = |vectors: &[SpatialVector]| -> Vec<SpatialVector> {
        vectors.iter().map(|&v| pose.apply_vector(FrameVector::<Body>::from_raw(v)).raw()).collect()
    };

    for realign_sectional_forces in [false, true] {
        let mut reference = actuator_line_with_pose(
            SpatialVector::default(), SpatialVector::default(), realign_sectional_forces
        );
        let mut rotated = actuator_line_with_pose(translation, rotation, realign_sectional_forces);

        let nr_span_lines = reference.line_force_model.nr_span_lines();

        reference.ctrl_points_velocity = vec![body_velocity; nr_span_lines];
        rotated.ctrl_points_velocity = vec![world_velocity; nr_span_lines];

        reference.do_step(0.0, TIME_STEP);
        rotated.do_step(0.0, TIME_STEP);

        let reference_result = reference.simulation_result.as_ref().unwrap();
        let rotated_result = rotated.simulation_result.as_ref().unwrap();

        let force_scale = reference_result.sectional_forces.circulatory.iter()
            .map(|f| f.length()).fold(0.0, Float::max);

        assert!(force_scale > 0.0);
        assert!(reference_result.sectional_forces.sectional_drag.iter().all(|f| f.length() > 0.0));

        assert_all_close(
            &reference_result.force_input.circulation_strength,
            &rotated_result.force_input.circulation_strength,
        );

        assert_vectors_close(
            &rotated.sectional_lift_forces_to_project,
            &rotate(&reference.sectional_lift_forces_to_project),
            force_scale,
        );
        assert_vectors_close(
            &rotated.sectional_drag_forces_to_project,
            &rotate(&reference.sectional_drag_forces_to_project),
            force_scale,
        );

        if !realign_sectional_forces {
            let world_result = rotated.world_simulation_result().unwrap();

            assert_vectors_close(
                &rotated.sectional_lift_forces_to_project,
                &world_result.sectional_forces.circulatory,
                force_scale,
            );
            assert_vectors_close(
                &rotated.sectional_drag_forces_to_project,
                &world_result.sectional_forces.sectional_drag,
                force_scale,
            );

            // The body-frame forces are not the same as the projected forces, so the test would
            // fail if the body-frame forces were projected
            assert!(
                (rotated.sectional_lift_forces_to_project[0] -
                    rotated_result.sectional_forces.circulatory[0]).length() > 0.1 * force_scale
            );
        }
    }
}
