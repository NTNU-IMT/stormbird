// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the motion input of the simulation, and of the motion consistency residual (see
//! `plans/motion_rework.md`, "Motion input" and "Reference frame velocity").

use stormath::consts::PI;
use stormath::frame::{FrameVector, RigidBodyVelocity};
use stormath::rotation::{Quaternion, RotationType};
use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;

use crate::common_utils::frames::{Body, Pose, World};
use crate::common_utils::motion::*;
use crate::lifting_line::kinematics::KinematicsTracker;
use crate::lifting_line::simulation::Simulation;
use crate::common_utils::simulation_mode::{Dynamic, Steady};
use crate::lifting_line::simulation_builder::{
    DynamicSettings, QuasiSteadySettings, SimulationBuilder, SimulationSettings,
};
use crate::lifting_line::singularity_elements::symmetry_condition::SymmetryCondition;
use crate::lifting_line::solvers::{QuasiSteadySolverBuilder, iterative::QuasiSteadyIterativeBuilder};
use crate::test_utils::tolerance;

use super::test_setup::RectangularWing;

const ROTATION_TYPE: RotationType = RotationType::XYZ;

fn builder() -> SimulationBuilder {
    let wing = RectangularWing {
        nr_strips: 6,
        ..Default::default()
    }.build();

    SimulationBuilder::new(wing, SimulationSettings::QuasiSteady(QuasiSteadySettings::default()))
}

fn simulation() -> Simulation<Dynamic> {
    builder().build().unwrap()
}

fn world(x: Float, y: Float, z: Float) -> FrameVector<World> {
    FrameVector::new(x, y, z)
}

fn pose_input(translation: [Float; 3], rotation: [Float; 3]) -> PoseInput {
    PoseInput::from_euler_angles(
        SpatialVector::from(translation), SpatialVector::from(rotation), ROTATION_TYPE
    )
}

/// The true wind at all the freestream points
fn freestream(simulation: &Simulation<Dynamic>) -> Vec<SpatialVector> {
    vec![SpatialVector::new(8.0, 0.5, 0.0); simulation.get_freestream_velocity_points().len()]
}

fn step(simulation: &mut Simulation<Dynamic>, time: Float, time_step: Float) -> AppliedMotion {
    let freestream = freestream(simulation);

    simulation.do_step(time, time_step, &freestream).motion
}

fn assert_vector_close<F: stormath::frame::Frame>(
    value: FrameVector<F>,
    expected: FrameVector<F>,
    absolute_tolerance: Float,
    message: &str,
) {
    assert!(
        (value - expected).length() <= absolute_tolerance,
        "{}: {:?}, expected {:?}", message, value, expected
    );
}

#[test]
/// A time step without `set_motion` keeps the pose with no motion relative to the reference frame,
/// and a following finite difference is taken against the last pose
fn step_without_motion_keeps_the_pose() {
    let mut simulation = simulation();
    let tol = tolerance(1e-12, 1e-5);

    simulation.set_motion(MotionInput::finite_difference(pose_input([1.0, 0.0, 0.0], [0.0; 3]))).unwrap();
    let motion = step(&mut simulation, 0.0, 0.5);

    assert_vector_close(motion.linear_velocity_relative_to_reference_frame(), world(2.0, 0.0, 0.0), tol, "first step");

    let motion = step(&mut simulation, 0.5, 0.5);

    assert_vector_close(motion.pose.translation(), world(1.0, 0.0, 0.0), tol, "pose without motion");
    assert_vector_close(motion.linear_velocity_relative_to_reference_frame(), world(0.0, 0.0, 0.0), tol, "velocity without motion");
    assert_vector_close(motion.angular_velocity_world(), world(0.0, 0.0, 0.0), tol, "angular velocity without motion");

    simulation.set_motion(MotionInput::finite_difference(pose_input([2.0, 0.0, 0.0], [0.0; 3]))).unwrap();
    let motion = step(&mut simulation, 0.75, 0.25);

    assert_vector_close(motion.linear_velocity_relative_to_reference_frame(), world(4.0, 0.0, 0.0), tol, "finite difference after a step without motion");
}

#[test]
/// Calling `set_motion` again before a time step replaces the earlier value
fn repeated_set_motion_replaces_the_earlier_value() {
    let mut simulation = simulation();
    let tol = tolerance(1e-12, 1e-5);

    simulation.set_motion(MotionInput::finite_difference(pose_input([5.0, 0.0, 0.0], [0.0; 3]))).unwrap();
    simulation.set_motion(MotionInput::static_pose(pose_input([1.0, 0.0, 0.0], [0.0; 3]))).unwrap();

    let motion = step(&mut simulation, 0.0, 0.5);

    assert_vector_close(motion.pose.translation(), world(1.0, 0.0, 0.0), tol, "pose");
    assert_vector_close(motion.linear_velocity_relative_to_reference_frame(), world(0.0, 0.0, 0.0), tol, "static velocity");

    // A static first step followed by a finite difference: the difference is taken against the
    // static pose, not the builder pose
    simulation.set_motion(MotionInput::finite_difference(pose_input([1.5, 0.0, 0.0], [0.0; 3]))).unwrap();
    let motion = step(&mut simulation, 0.5, 0.5);

    assert_vector_close(motion.linear_velocity_relative_to_reference_frame(), world(1.0, 0.0, 0.0), tol, "finite difference after static");
}

#[test]
/// The freestream points are at the pose of the pending motion input
fn freestream_points_follow_the_pending_pose() {
    let mut simulation = simulation();

    let points_before = simulation.get_freestream_velocity_points();

    simulation.set_motion(MotionInput::static_pose(pose_input([1.0, 2.0, 3.0], [0.0; 3]))).unwrap();

    let points_after = simulation.get_freestream_velocity_points();

    for (before, after) in points_before.iter().zip(&points_after) {
        assert!((*after - *before - SpatialVector::new(1.0, 2.0, 3.0)).length() < tolerance(1e-12, 1e-5));
    }
}

#[test]
/// The reference frame velocity from the builder is used until it is set again, and a value set
/// with `Some` is kept in later steps with `None` and in steps without `set_motion`
fn reference_frame_velocity_persists() {
    let heading = 0.5;
    let initial_velocity = world(-3.0, 0.0, 0.0);

    let mut builder = builder();
    builder.reference_frame_velocity = initial_velocity;
    builder.line_force_model.rotation = SpatialVector::new(0.0, 0.0, heading);

    let mut simulation = builder.build().unwrap();
    let tol = tolerance(1e-12, 1e-5);

    // No motion: the body moves with the reference frame
    let motion = step(&mut simulation, 0.0, 0.1);

    assert_vector_close(motion.reference_frame_velocity, initial_velocity, tol, "initial value");
    assert_vector_close(motion.linear_velocity_world(), initial_velocity, tol, "body velocity without motion");

    let new_velocity = world(-4.0, 1.0, 0.0);

    simulation.set_motion(
        MotionInput::static_pose(pose_input([0.0; 3], [0.0, 0.0, heading]))
            .with_reference_frame_velocity(new_velocity)
    ).unwrap();

    // Not used before the time step
    assert_vector_close(simulation.reference_frame_velocity(), initial_velocity, tol, "before the step");

    let motion = step(&mut simulation, 0.1, 0.1);
    assert_vector_close(motion.reference_frame_velocity, new_velocity, tol, "set with Some");

    simulation.set_motion(MotionInput::finite_difference(pose_input([0.0; 3], [0.0, 0.0, heading]))).unwrap();
    let motion = step(&mut simulation, 0.2, 0.1);
    assert_vector_close(motion.reference_frame_velocity, new_velocity, tol, "kept with None");
    assert_vector_close(motion.linear_velocity_world(), new_velocity, tol, "finite difference with a fixed pose");

    let motion = step(&mut simulation, 0.3, 0.1);
    assert_vector_close(motion.reference_frame_velocity, new_velocity, tol, "kept without set_motion");
    assert_vector_close(simulation.reference_frame_velocity(), new_velocity, tol, "state after the step");
}

#[test]
/// A reference frame velocity with a component normal to the symmetry plane gives an error, both
/// in the builder and in the motion input
fn reference_frame_velocity_normal_to_the_symmetry_plane_is_an_error() {
    let mut settings = DynamicSettings::default();
    settings.wake.symmetry_condition = SymmetryCondition::Z;

    let wing = RectangularWing { nr_strips: 6, ..Default::default() }.build();

    let mut builder = SimulationBuilder::new(wing, SimulationSettings::Dynamic(settings));

    builder.reference_frame_velocity = world(-5.0, 0.0, 0.1);
    assert!(builder.build::<Dynamic>().is_err());

    builder.reference_frame_velocity = world(-5.0, 1.0, 0.0);
    let mut simulation = builder.build().unwrap();

    let motion = MotionInput::static_pose(pose_input([0.0; 3], [0.0; 3]));

    assert!(simulation.set_motion(motion.with_reference_frame_velocity(world(0.0, 0.0, 1.0))).is_err());
    assert!(simulation.set_motion(motion.with_reference_frame_velocity(world(2.0, 3.0, 0.0))).is_ok());

    // The quasi-steady wake has the same check
    let mut settings = QuasiSteadySettings::default();
    settings.wake.symmetry_condition = SymmetryCondition::Y;

    let wing = RectangularWing { nr_strips: 6, ..Default::default() }.build();
    let mut simulation = SimulationBuilder::new(wing, SimulationSettings::QuasiSteady(settings))
        .build().unwrap();

    assert!(simulation.set_motion(motion.with_reference_frame_velocity(world(0.0, 1.0, 0.0))).is_err());
}

#[test]
/// `Static` input with a reference frame velocity gives the same felt velocity and forces as the
/// corresponding `Given` input without it
fn static_with_reference_frame_velocity_equals_given_velocity() {
    let heading = [0.05, -0.02, 0.6];
    let velocity = world(-5.0, 1.0, 0.0);

    let mut simulation_static = simulation();
    let mut simulation_given = simulation();

    simulation_static.set_motion(
        MotionInput::static_pose(pose_input([0.0; 3], heading)).with_reference_frame_velocity(velocity)
    ).unwrap();

    simulation_given.set_motion(MotionInput::given(
        pose_input([0.0; 3], heading),
        VelocityInput::World(RigidBodyVelocity { linear: velocity, angular: FrameVector::zero() }),
    )).unwrap();

    let freestream = freestream(&simulation_static);

    let result_static = simulation_static.do_step(0.0, 0.1, &freestream);
    let result_given = simulation_given.do_step(0.0, 0.1, &freestream);

    let scale = result_static.integrated_forces_sum().length();

    assert!(
        (result_static.integrated_forces_sum() - result_given.integrated_forces_sum()).length() <
            tolerance(1e-10, 1e-4) * scale
    );

    for (a, b) in result_static.force_input.velocity.iter().zip(&result_given.force_input.velocity) {
        assert!((*a - *b).length() < tolerance(1e-10, 1e-4) * a.length());
    }
}

#[test]
/// The preview of the motion does not change the state, and gives the motion of the next step
fn motion_preview_matches_the_step() {
    let mut simulation = simulation();

    simulation.set_motion(MotionInput::finite_difference(pose_input([0.3, 0.1, 0.0], [0.1, 0.0, 0.4]))).unwrap();

    let preview = simulation.motion_preview(0.2);
    let preview_again = simulation.motion_preview(0.2);

    assert_eq!(preview, preview_again);

    let motion = step(&mut simulation, 0.0, 0.2);

    assert_eq!(preview, motion);
}

#[test]
/// The motion can be carried over to a new simulation, so that the finite differences stay
/// continuous
fn motion_continues_in_a_new_simulation() {
    let mut first = simulation();
    let tol = tolerance(1e-12, 1e-5);

    first.set_motion(MotionInput::finite_difference(pose_input([1.0, 0.0, 0.0], [0.0; 3]))).unwrap();
    step(&mut first, 0.0, 0.5);

    let mut second = simulation();
    second.continue_motion_from(&first);

    assert_vector_close(second.line_force_model.pose.translation(), world(1.0, 0.0, 0.0), tol, "pose");

    second.set_motion(MotionInput::finite_difference(pose_input([1.5, 0.0, 0.0], [0.0; 3]))).unwrap();
    let motion = step(&mut second, 0.5, 0.5);

    assert_vector_close(motion.linear_velocity_relative_to_reference_frame(), world(1.0, 0.0, 0.0), tol, "velocity");
}

#[test]
/// A steady solve has no time history: after a change of the pose and the wing angles, the body
/// is at rest relative to the reference frame, with the given reference frame velocity, and the
/// wing angle rates are zero
fn steady_solve_uses_no_history() {
    let mut simulation = builder().build::<Steady>().unwrap();
    let tol = tolerance(1e-12, 1e-5);

    simulation.line_force_model.set_local_wing_angles(&[0.3]);
    simulation.set_pose(pose_input([1.0, 0.0, 0.0], [0.2, 0.0, 0.0]));

    let freestream = vec![
        SpatialVector::new(8.0, 0.5, 0.0); simulation.get_freestream_velocity_points().len()
    ];

    let reference_frame_velocity = world(-2.0, 0.0, 0.0);

    let motion = simulation.solve(&freestream, reference_frame_velocity).motion;

    assert_vector_close(motion.linear_velocity_relative_to_reference_frame(), world(0.0, 0.0, 0.0), tol, "linear velocity");
    assert_vector_close(motion.angular_velocity_world(), world(0.0, 0.0, 0.0), tol, "angular velocity");
    assert_vector_close(motion.reference_frame_velocity, reference_frame_velocity, tol, "reference frame velocity");
    assert_vector_close(motion.pose.translation(), world(1.0, 0.0, 0.0), tol, "translation");
    assert_eq!(motion.wing_angle_rates, vec![0.0]);
}

#[test]
/// A steady simulation can only use the quasi-steady wake: building it with dynamic settings is an
/// error, while the same settings can be built in the dynamic mode. The freestream velocity of a
/// steady simulation is only needed at the control points.
fn steady_simulation_requires_quasi_steady_wake() {
    let mut dynamic_builder = builder();
    dynamic_builder.simulation_settings = SimulationSettings::Dynamic(DynamicSettings::default());

    assert!(dynamic_builder.build::<Steady>().is_err());
    assert!(dynamic_builder.build::<Dynamic>().is_ok());

    let steady = builder().build::<Steady>().unwrap();

    assert_eq!(
        steady.get_freestream_velocity_points().len(),
        steady.line_force_model.nr_span_lines()
    );
}

#[test]
/// A steady solve does not depend on earlier calls: with the iterative solver, which used the
/// previous solution as the initial solution before, a solve after another condition gives exactly
/// the same result as the first solve of the same condition
fn steady_solve_is_repeatable() {
    let mut iterative_builder = builder();
    iterative_builder.simulation_settings = SimulationSettings::QuasiSteady(QuasiSteadySettings {
        solver: QuasiSteadySolverBuilder::Iterative(QuasiSteadyIterativeBuilder {
            max_iterations_per_time_step: 5,
            ..Default::default()
        }),
        ..Default::default()
    });

    let mut simulation = iterative_builder.build::<Steady>().unwrap();

    let nr_points = simulation.get_freestream_velocity_points().len();
    let wind = vec![SpatialVector::new(8.0, 0.5, 0.0); nr_points];
    let other_wind = vec![SpatialVector::new(2.0, 6.0, 0.0); nr_points];
    let reference_frame_velocity = world(-2.0, 0.0, 0.0);

    let first = simulation.solve(&wind, reference_frame_velocity);
    let _ = simulation.solve(&other_wind, reference_frame_velocity);
    let repeated = simulation.solve(&wind, reference_frame_velocity);

    assert_eq!(first.integrated_forces_sum(), repeated.integrated_forces_sum());
    assert_eq!(first.force_input.circulation_strength, repeated.force_input.circulation_strength);
}

// ------------------------------------------------------------------------------------------------
// Motion consistency residual, tested on the tracker directly
// ------------------------------------------------------------------------------------------------

/// Runs `Given` input through a tracker, and returns the residual of each step
fn residuals(
    initial_pose: Pose,
    steps: &[(Pose, RigidBodyVelocity<Body>, FrameVector<World>)],
    time_step: Float,
) -> Vec<MotionConsistencyResidual> {
    let mut tracker = KinematicsTracker::new(initial_pose, &[]);

    steps.iter().map(|(pose, velocity, reference_frame_velocity)| {
        let motion = tracker.resolve(
            Some(&BodyVelocityInput::Given(VelocityInput::Body(*velocity))),
            *pose,
            ROTATION_TYPE,
            *reference_frame_velocity,
            &[],
            time_step,
        );

        let residual = motion.consistency_residual;

        tracker.commit_motion(motion, &[]);

        residual
    }).collect()
}

fn pose(translation: FrameVector<World>, rotation: Quaternion) -> Pose {
    Pose::from_quaternion(translation, rotation)
}

fn max_residual(residuals: &[MotionConsistencyResidual]) -> (Float, Float) {
    residuals.iter().fold((0.0, 0.0), |(linear, angular), residual| {
        (linear.max(residual.linear.length()), angular.max(residual.angular.length()))
    })
}

#[test]
/// A constant velocity relative to the reference frame, with a rotated pose and a reference frame
/// velocity, gives a residual of zero to round-off
fn residual_is_zero_for_constant_linear_velocity() {
    let time_step = 0.1;
    let rotation = Quaternion::from_euler_angles(SpatialVector::new(0.1, -0.05, 0.7), ROTATION_TYPE);
    let relative_velocity = world(3.0, -1.0, 0.5);
    let reference_frame_velocity = world(-5.0, 2.0, 0.0);

    let start = world(10.0, -3.0, 1.0);

    let to_body = pose(FrameVector::zero(), rotation).inverse();

    let steps: Vec<_> = (1..10).map(|n| (
        pose(start + relative_velocity * (n as Float * time_step), rotation),
        RigidBodyVelocity {
            linear: to_body.apply_vector(relative_velocity + reference_frame_velocity),
            angular: FrameVector::zero(),
        },
        reference_frame_velocity,
    )).collect();

    let (linear, angular) = max_residual(&residuals(pose(start, rotation), &steps, time_step));

    assert!(linear < tolerance(1e-12, 1e-4), "linear residual: {}", linear);
    assert!(angular < tolerance(1e-12, 1e-4), "angular residual: {}", angular);
}

#[test]
/// A constant body angular velocity gives a residual of zero to round-off, also for rotations close
/// to a half turn per time step, about several signed axes
fn residual_is_zero_for_constant_angular_velocity() {
    let time_step = 0.1;
    let initial_rotation = Quaternion::from_euler_angles(SpatialVector::new(0.2, 0.1, -1.0), ROTATION_TYPE);

    let axes = [
        SpatialVector::new(1.0, 0.0, 0.0),
        SpatialVector::new(0.0, -1.0, 0.0),
        SpatialVector::new(-0.3, 0.8, -0.52).normalize(),
    ];

    for axis in axes {
        for angle_per_step in [0.05, 1.5, PI - 1e-3] {
            let angular_velocity: FrameVector<Body> = FrameVector::from_raw(axis * (angle_per_step / time_step));

            let steps: Vec<_> = (1..6).map(|n| (
                pose(
                    FrameVector::zero(),
                    initial_rotation * Quaternion::from_rotation_vector(
                        angular_velocity.raw() * (n as Float * time_step)
                    ),
                ),
                RigidBodyVelocity { linear: FrameVector::zero(), angular: angular_velocity },
                FrameVector::zero(),
            )).collect();

            let (linear, angular) = max_residual(
                &residuals(pose(FrameVector::zero(), initial_rotation), &steps, time_step)
            );

            let scale = angular_velocity.length();

            assert!(linear < tolerance(1e-12, 1e-4), "linear residual: {}", linear);
            assert!(
                angular < tolerance(1e-10, 1e-4) * scale,
                "angular residual {} for axis {:?} and angle {}", angular, axis, angle_per_step
            );
        }
    }
}

#[test]
/// A reference frame velocity that varies in time, with consistent pose input, gives a residual of
/// zero to round-off
fn residual_is_zero_for_time_varying_reference_frame_velocity() {
    let time_step = 0.2;
    let rotation = Quaternion::from_euler_angles(SpatialVector::new(0.0, 0.0, 0.4), ROTATION_TYPE);
    let relative_velocity = world(0.4, 0.0, -0.1);

    let to_body = pose(FrameVector::zero(), rotation).inverse();

    let steps: Vec<_> = (1..10).map(|n| {
        let n = n as Float;
        let reference_frame_velocity = world(5.0 + 0.3 * n, -0.2 * n * n, 0.0);

        (
            pose(relative_velocity * (n * time_step), rotation),
            RigidBodyVelocity {
                linear: to_body.apply_vector(relative_velocity + reference_frame_velocity),
                angular: FrameVector::zero(),
            },
            reference_frame_velocity,
        )
    }).collect();

    let (linear, angular) = max_residual(
        &residuals(pose(FrameVector::zero(), rotation), &steps, time_step)
    );

    assert!(linear < tolerance(1e-12, 1e-4), "linear residual: {}", linear);
    assert!(angular < tolerance(1e-12, 1e-4), "angular residual: {}", angular);
}

/// Heave and roll with the same frequency, with consistent analytical velocities. Returns the
/// largest linear and angular residual, after the first step.
fn oscillating_residual(time_step: Float) -> (Float, Float) {
    let heave_amplitude = 0.8;
    let roll_amplitude = 0.15;
    let frequency = 2.0 * PI / 6.0;
    let heading = 0.9;

    let pose_at = |time: Float| {
        Pose::from_euler_angles(
            world(0.0, 0.0, heave_amplitude * (frequency * time).sin()),
            SpatialVector::new(roll_amplitude * (frequency * time).sin(), 0.0, heading),
            ROTATION_TYPE,
        )
    };

    let nr_steps = (6.0 / time_step).round() as usize;

    let steps: Vec<_> = (1..=nr_steps).map(|n| {
        let time = n as Float * time_step;
        let pose = pose_at(time);

        let heave_velocity = world(0.0, 0.0, heave_amplitude * frequency * (frequency * time).cos());
        let roll_rate = roll_amplitude * frequency * (frequency * time).cos();

        (
            pose,
            RigidBodyVelocity {
                linear: pose.inverse().apply_vector(heave_velocity),
                // Roll is the last rotation applied, around the body x-axis
                angular: FrameVector::new(roll_rate, 0.0, 0.0),
            },
            FrameVector::zero(),
        )
    }).collect();

    max_residual(&residuals(pose_at(0.0), &steps, time_step)[1..])
}

#[test]
/// Consistent oscillating input shows second-order convergence of the residual: halving the time
/// step reduces it by about a factor of four
fn residual_converges_with_second_order_for_oscillating_motion() {
    let time_step = tolerance(0.1, 0.2);

    let (linear_coarse, angular_coarse) = oscillating_residual(time_step);
    let (linear_fine, angular_fine) = oscillating_residual(0.5 * time_step);

    let linear_ratio = linear_coarse / linear_fine;
    let angular_ratio = angular_coarse / angular_fine;

    assert!((3.5..4.5).contains(&linear_ratio), "linear ratio: {}", linear_ratio);
    assert!((3.5..4.5).contains(&angular_ratio), "angular ratio: {}", angular_ratio);
}

#[test]
/// The residual recovers known errors in the input
fn residual_recovers_injected_errors() {
    let time_step = 0.1;
    let heading = Quaternion::from_euler_angles(SpatialVector::new(0.0, 0.0, 1.0), ROTATION_TYPE);
    let tol = tolerance(1e-10, 1e-4);

    // The ship velocity is given as body velocity, with a fixed translation and no reference frame
    // velocity: the residual is minus the body velocity
    let ship_velocity: FrameVector<Body> = FrameVector::new(-6.0, 0.0, 0.0);

    let steps: Vec<_> = (1..5).map(|_| (
        pose(FrameVector::zero(), heading),
        RigidBodyVelocity { linear: ship_velocity, angular: FrameVector::zero() },
        FrameVector::zero(),
    )).collect();

    for residual in residuals(pose(FrameVector::zero(), heading), &steps, time_step) {
        assert_vector_close(residual.linear, -ship_velocity, tol * 6.0, "missing reference frame velocity");
    }

    // Heave counted twice: in the translation and in the reference frame velocity, while the given
    // velocity is the total. The residual is the heave velocity from the change in translation.
    let heave_velocity = 0.7;

    let steps: Vec<_> = (1..5).map(|n| (
        pose(world(0.0, 0.0, heave_velocity * n as Float * time_step), heading),
        RigidBodyVelocity {
            linear: FrameVector::from_raw(
                heading.inverse().rotate_vector(SpatialVector::new(0.0, 0.0, heave_velocity))
            ),
            angular: FrameVector::zero(),
        },
        world(0.0, 0.0, heave_velocity),
    )).collect();

    for residual in residuals(pose(FrameVector::zero(), heading), &steps, time_step) {
        assert_vector_close(residual.linear, FrameVector::new(0.0, 0.0, heave_velocity), tol, "heave counted twice");
    }

    // The angular velocity in world axes given as body axes, for a roll motion with a heading
    let roll_rate = 0.2;
    let true_angular_velocity: FrameVector<Body> = FrameVector::new(roll_rate, 0.0, 0.0);

    let mut steps = Vec::new();
    let mut given = Vec::new();

    for n in 1..5 {
        let pose = pose(
            FrameVector::zero(),
            heading * Quaternion::from_rotation_vector(true_angular_velocity.raw() * (n as Float * time_step)),
        );

        let wrong: FrameVector<Body> = FrameVector::from_raw(pose.apply_vector(true_angular_velocity).raw());

        given.push(wrong);
        steps.push((pose, RigidBodyVelocity { linear: FrameVector::zero(), angular: wrong }, FrameVector::zero()));
    }

    for (n, residual) in residuals(pose(FrameVector::zero(), heading), &steps, time_step).iter().enumerate() {
        let previous = if n == 0 { given[0] } else { given[n - 1] };

        let expected = true_angular_velocity - 0.5 * (given[n] + previous);

        assert_vector_close(residual.angular, expected, tol, "angular velocity in the wrong frame");
        assert!(residual.angular.length() > 0.1 * roll_rate);
    }
}
