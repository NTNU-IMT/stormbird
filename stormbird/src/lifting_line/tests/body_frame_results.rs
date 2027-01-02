// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the body-frame solvers and results, and of the conversion of the results to the world
//! frame.

use stormath::frame::{FramePoint, FrameVector, RigidTransform};
use stormath::rotation::{Quaternion, RotationType};
use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;

use crate::common_utils::frames::{Pose, World};
use crate::common_utils::motion::*;
use crate::common_utils::results::simulation::{SimulationResult, ResultFrame};
use crate::lifting_line::simulation_builder::{
    DynamicSettings, QuasiSteadySettings, SimulationBuilder, SimulationSettings,
};
use crate::line_force_model::added_mass::AddedMass;
use crate::test_utils::tolerance;

use super::test_setup::RectangularWing;

const ROTATION_TYPE: RotationType = RotationType::XYZ;
const TIME_STEP: Float = 0.1;
const NR_STEPS: usize = 8;

#[derive(Debug, Clone, Copy)]
enum WakeType {
    QuasiSteady,
    Dynamic,
}

const WAKE_TYPES: [WakeType; 2] = [WakeType::QuasiSteady, WakeType::Dynamic];

/// A single wing with added mass, so that the acceleration is also checked
fn builder(wake_type: WakeType, initial_pose: &[Float; 6]) -> SimulationBuilder {
    let mut line_force_model = RectangularWing {
        nr_strips: 6,
        ..Default::default()
    }.build();

    line_force_model.wing_builders[0].added_mass = AddedMass {
        normal_coefficient: 1.0,
        chordwise_coefficient: 0.3,
    };

    line_force_model.rotation_type = ROTATION_TYPE;
    line_force_model.translation = SpatialVector::new(initial_pose[0], initial_pose[1], initial_pose[2]);
    line_force_model.rotation = SpatialVector::new(initial_pose[3], initial_pose[4], initial_pose[5]);

    let settings = match wake_type {
        WakeType::QuasiSteady => SimulationSettings::QuasiSteady(QuasiSteadySettings::default()),
        WakeType::Dynamic => {
            let mut settings = DynamicSettings::default();
            settings.wake.nr_panels_per_line_element = 20;

            SimulationSettings::Dynamic(settings)
        }
    };

    SimulationBuilder::new(line_force_model, settings)
}

/// The pose of the body in a time step: roll, pitch and heading oscillations, and a translation
fn pose_at(time: Float) -> Pose {
    Pose::from_euler_angles(
        FrameVector::new(0.4 * time, -0.2 * (2.0 * time).sin(), 0.1 * time.cos()),
        SpatialVector::new(0.2 * (1.5 * time).sin(), -0.1 * (1.1 * time).cos(), 0.3 + 0.2 * time),
        ROTATION_TYPE,
    )
}

/// The result of a time step, and the control points of the world snapshot of the line force model
/// after the step
struct StepResult {
    result: SimulationResult,
    world_ctrl_points: Vec<SpatialVector>,
}

/// Runs the case, with the pose of each time step transformed with `setup_rotation`, and the wind
/// rotated with the same rotation
fn run(wake_type: WakeType, setup_rotation: &RigidTransform<World, World>) -> Vec<SimulationResult> {
    run_with_snapshots(wake_type, setup_rotation).into_iter().map(|step| step.result).collect()
}

fn run_with_snapshots(
    wake_type: WakeType,
    setup_rotation: &RigidTransform<World, World>,
) -> Vec<StepResult> {
    let initial_pose = pose_at(-TIME_STEP).then(setup_rotation);

    let translation = initial_pose.translation().raw();
    let angles = initial_pose.euler_angles(ROTATION_TYPE);

    let mut simulation = builder(
        wake_type,
        &[translation[0], translation[1], translation[2], angles[0], angles[1], angles[2]],
    ).build().unwrap();

    let wind = setup_rotation.apply_vector(FrameVector::<World>::new(8.0, 0.5, 0.3)).raw();

    (0..NR_STEPS).map(|i_step| {
        let time = i_step as Float * TIME_STEP;

        simulation.set_motion(MotionInput::finite_difference(
            PoseInput::Pose(pose_at(time).then(setup_rotation))
        )).unwrap();

        let freestream = vec![wind; simulation.get_freestream_velocity_points().len()];

        let result = simulation.do_step(time, TIME_STEP, &freestream, FrameVector::zero());

        let world_ctrl_points = FramePoint::slice_as_raw(
            &simulation.line_force_model.world_geometry.ctrl_points
        ).to_vec();

        StepResult { result, world_ctrl_points }
    }).collect()
}

/// Asserts that two lists of vectors are equal, relative to the largest magnitude in the expected
/// values
fn assert_vectors_close(actual: &[SpatialVector], expected: &[SpatialVector], name: &str) {
    assert_eq!(actual.len(), expected.len(), "{}: different lengths", name);

    let scale = expected.iter().map(|v| v.length()).fold(1e-12, Float::max);

    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        let error = (*a - *e).length();

        // In single precision, the solvers amplify the round-off in the rotated geometry, so the
        // check is a sanity check only
        assert!(
            error <= tolerance(1e-10, 2e-3) * scale,
            "{} [{}]: {:?}, expected {:?} (relative error {:e})", name, i, a, e, error / scale
        );
    }
}

fn assert_scalars_close(actual: &[Float], expected: &[Float], name: &str) {
    let actual: Vec<SpatialVector> = actual.iter().map(|v| SpatialVector::new(*v, 0.0, 0.0)).collect();
    let expected: Vec<SpatialVector> = expected.iter().map(|v| SpatialVector::new(*v, 0.0, 0.0)).collect();

    assert_vectors_close(&actual, &expected, name);
}

/// Compares all the fields of two results that depend on the frame, and the scalars
fn assert_results_close(actual: &SimulationResult, expected: &SimulationResult, case: &str) {
    let name = |field: &str| format!("{}: {}", case, field);

    assert_vectors_close(&actual.ctrl_points, &expected.ctrl_points, &name("ctrl_points"));
    assert_vectors_close(
        &actual.solver_input_ctrl_points_velocity,
        &expected.solver_input_ctrl_points_velocity,
        &name("solver_input_ctrl_points_velocity")
    );
    assert_vectors_close(&actual.force_input.velocity, &expected.force_input.velocity, &name("velocity"));
    assert_vectors_close(
        &actual.force_input.acceleration, &expected.force_input.acceleration, &name("acceleration")
    );
    assert_vectors_close(
        &[actual.force_input.rotation_velocity],
        &[expected.force_input.rotation_velocity],
        &name("rotation_velocity")
    );
    assert_scalars_close(
        &actual.force_input.circulation_strength,
        &expected.force_input.circulation_strength,
        &name("circulation_strength")
    );
    assert_scalars_close(
        &actual.force_input.angles_of_attack,
        &expected.force_input.angles_of_attack,
        &name("angles_of_attack")
    );

    let forces = |result: &SimulationResult| {
        let f = &result.sectional_forces;

        [&f.circulatory, &f.viscous_lift, &f.sectional_drag, &f.added_mass, &f.total]
            .iter().flat_map(|v| v.iter().copied()).collect::<Vec<_>>()
    };

    assert_vectors_close(&forces(actual), &forces(expected), &name("sectional forces"));

    let integrated = |values: &[crate::common_utils::forces_and_moments::IntegratedValues]| {
        values.iter().flat_map(|v| [
            v.circulatory, v.viscous_lift, v.sectional_drag, v.added_mass, v.gyroscopic, v.total
        ]).collect::<Vec<_>>()
    };

    assert_vectors_close(
        &integrated(&actual.integrated_forces),
        &integrated(&expected.integrated_forces),
        &name("integrated forces")
    );
    assert_vectors_close(
        &integrated(&actual.integrated_moments),
        &integrated(&expected.integrated_moments),
        &name("integrated moments")
    );
}

#[test]
/// The results are in the body frame, and `to_world` transforms the control points with the pose
/// of the result, which gives the world snapshot of the line force model (built from the body
/// geometry in another place, with `LineGeometry::transformed`)
fn world_result_has_the_control_points_of_the_world_snapshot() {
    for wake_type in WAKE_TYPES {
        let steps = run_with_snapshots(wake_type, &RigidTransform::identity());

        for (i_step, step) in steps.iter().enumerate() {
            let case = format!("{:?}, step {}", wake_type, i_step);

            let body_ctrl_points = FramePoint::slice_as_raw(
                &step.result.motion.pose.inverse().apply_points(
                    FramePoint::<World>::slice_from_raw(&step.world_ctrl_points)
                )
            ).to_vec();

            assert_vectors_close(
                &step.result.ctrl_points, &body_ctrl_points, &format!("{}: body", case)
            );

            assert_vectors_close(
                &step.result.to_world().ctrl_points,
                &step.world_ctrl_points,
                &format!("{}: world", case)
            );
        }

        // The acceleration is only non-zero after the history is filled, so check that the case
        // actually has added mass forces
        let last = &steps.last().unwrap().result;
        assert!(last.integrated_forces[0].added_mass.length() > 0.0);
    }
}

#[test]
/// The moments in the world frame are about the world origin: the sum of the control points in
/// the world frame crossed with the forces in the world frame
fn world_moments_are_about_the_world_origin() {
    for wake_type in WAKE_TYPES {
        let results = run(wake_type, &RigidTransform::identity());

        for result in &results {
            let world = result.to_world();

            let expected: SpatialVector = world.ctrl_points.iter()
                .zip(&world.sectional_forces.total)
                .map(|(point, force)| point.cross(*force))
                .sum();

            assert_vectors_close(
                &[world.integrated_moments[0].total],
                &[expected],
                &format!("{:?}: world moment", wake_type)
            );

            // The body moments are about the body origin
            let expected_body: SpatialVector = result.ctrl_points.iter()
                .zip(&result.sectional_forces.total)
                .map(|(point, force)| point.cross(*force))
                .sum();

            assert_vectors_close(
                &[result.integrated_moments[0].total],
                &[expected_body],
                &format!("{:?}: body moment", wake_type)
            );
        }
    }
}

#[test]
/// Rotating the whole setup, i.e., the pose of the body and the wind, around the world origin
/// gives the same body-frame results. Checks the body-frame solvers, the frozen wake rotated to
/// body axes, and the flow acceleration, for both wake types.
fn rotating_the_whole_setup_gives_the_same_body_results() {
    let setup_rotation = RigidTransform::<World, World>::from_quaternion(
        FrameVector::zero(),
        Quaternion::from_euler_angles(SpatialVector::new(0.4, -0.3, 1.1), ROTATION_TYPE),
    );

    for wake_type in WAKE_TYPES {
        let reference = run(wake_type, &RigidTransform::identity());
        let rotated = run(wake_type, &setup_rotation);

        for (i_step, (rotated, reference)) in rotated.iter().zip(&reference).enumerate() {
            assert_results_close(rotated, reference, &format!("{:?}, step {}", wake_type, i_step));
        }
    }
}

#[test]
/// The results from the simulations are in the body frame, and `to_world` marks the result as
/// being in the world frame. A result in the world frame is not converted again, and the frame is
/// kept when the result is written to JSON. A result written without the frame, by versions before
/// 0.15.0, is read as a body-frame result.
fn the_frame_of_the_result_is_stored() {
    let results = run(WakeType::QuasiSteady, &RigidTransform::identity());
    let result = results.last().unwrap();

    assert_eq!(result.frame, ResultFrame::Body);

    let world = result.to_world();

    assert_eq!(world.frame, ResultFrame::World);

    let world_twice = world.to_world();

    assert_eq!(world_twice.frame, ResultFrame::World);
    assert_eq!(world_twice.ctrl_points, world.ctrl_points);
    assert_eq!(world_twice.integrated_moments[0].total, world.integrated_moments[0].total);

    let world_json = serde_json::to_string(&world).unwrap();
    let world_read: SimulationResult = serde_json::from_str(&world_json).unwrap();

    assert_eq!(world_read.frame, ResultFrame::World);

    let mut old_json: serde_json::Value = serde_json::to_value(result).unwrap();
    old_json.as_object_mut().unwrap().remove("frame").unwrap();

    let old_read: SimulationResult = serde_json::from_value(old_json).unwrap();

    assert_eq!(old_read.frame, ResultFrame::Body);
}
