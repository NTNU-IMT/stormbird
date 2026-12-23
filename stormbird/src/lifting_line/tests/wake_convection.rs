// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the convection of the dynamic wake with the freestream (bug fix 3 in
//! `plans/motion_rework.md`): each freestream sample must move the wake point it was sampled at,
//! with the reference frame velocity of the same time step.

use stormath::frame::FrameVector;
use stormath::rotation::RotationType;
use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;

use crate::common_utils::motion::*;
use crate::lifting_line::simulation::Simulation;
use crate::common_utils::simulation_mode::Dynamic;
use crate::lifting_line::simulation_builder::{DynamicSettings, SimulationBuilder, SimulationSettings};
use crate::lifting_line::wake::WakeData;
use crate::common_utils::results::simulation::SimulationResult;
use crate::test_utils::tolerance;

use super::test_setup::RectangularWing;

const ROTATION_TYPE: RotationType = RotationType::XYZ;
const TIME_STEP: Float = 0.1;

/// Wind that varies with the height, as a power law, relative to the ground
fn wind(point: SpatialVector) -> SpatialVector {
    let height = point[2].max(0.0);

    SpatialVector::new(1.0, 4.0, 0.0) * (height / 10.0).powf(0.11)
}

fn freestream(simulation: &Simulation<Dynamic>) -> Vec<SpatialVector> {
    simulation.get_freestream_velocity_points().iter().map(|point| wind(*point)).collect()
}

/// A wing that is placed above the water plane, with a dynamic wake that only moves with the
/// freestream (no induced velocities on the wake, and no damping)
fn simulation(initial_translation: SpatialVector, initial_rotation: SpatialVector, reference_frame_velocity: SpatialVector) -> Simulation<Dynamic> {
    let mut line_force_model = RectangularWing {
        nr_strips: 5,
        ..Default::default()
    }.build();

    line_force_model.rotation_type = ROTATION_TYPE;
    line_force_model.translation = initial_translation;
    line_force_model.rotation = initial_rotation;

    // The wing goes from z = 0 to z = 5, so it is moved up to have height-varying wind along it
    for wing in line_force_model.wing_builders.iter_mut() {
        for point in wing.section_points.iter_mut() {
            point[2] += 4.0;
        }
    }

    let mut settings = DynamicSettings::default();
    settings.wake.nr_panels_per_line_element = 15;

    let mut builder = SimulationBuilder::new(line_force_model, SimulationSettings::Dynamic(settings));
    builder.reference_frame_velocity = FrameVector::from_raw(reference_frame_velocity);

    builder.build().unwrap()
}

fn dynamic_wake_points(simulation: &Simulation<Dynamic>) -> Vec<SpatialVector> {
    match &simulation.wake_data {
        WakeData::Dynamic(wake) => wake.points.clone(),
        WakeData::QuasiSteady(_) => panic!("The wake must be dynamic"),
    }
}

#[test]
/// Bug fix 3: in height-varying wind with heave, the freestream at the wake points is sampled at
/// the positions of the points before the time step, and each sample moves the point it was
/// sampled at: `p_new[i] = p_old[i − 1] + h (u_air(p_old[i − 1]) − U_ref)`. Before the fix, the
/// samples were stored after the points were moved, so each sample moved another point.
fn wake_points_are_moved_with_the_freestream_at_their_own_position() {
    let reference_frame_velocity = SpatialVector::new(-3.0, 0.0, 0.0);

    let heave = |time: Float| SpatialVector::new(0.0, 0.0, 1.5 * (2.0 * time).sin());

    let mut simulation = simulation(heave(-TIME_STEP), SpatialVector::default(), reference_frame_velocity);

    let nr_ctrl_points = simulation.line_force_model.nr_span_lines();

    let indices = match &simulation.wake_data {
        WakeData::Dynamic(wake) => wake.indices.clone(),
        WakeData::QuasiSteady(_) => unreachable!(),
    };

    for i_step in 0..12 {
        let time = i_step as Float * TIME_STEP;

        simulation.set_motion(MotionInput::finite_difference(PoseInput::from_euler_angles(
            heave(time), SpatialVector::default(), ROTATION_TYPE
        ))).unwrap();

        let points_before = simulation.get_freestream_velocity_points()[nr_ctrl_points..].to_vec();
        let freestream = freestream(&simulation);

        simulation.do_step(time, TIME_STEP, &freestream);

        // The first step builds the wake from the initialization instead
        if i_step == 0 {
            continue;
        }

        let points_after = dynamic_wake_points(&simulation);

        // The rows that are moved with the stored velocity: all except the wing, the first free
        // row and the last row
        for i_stream in 2..indices.nr_points_per_line_element - 1 {
            for i_span in 0..indices.nr_points_along_span {
                let previous = indices.point_index(i_stream - 1, i_span);
                let current = indices.point_index(i_stream, i_span);

                let expected = points_before[previous] +
                    TIME_STEP * (wind(points_before[previous]) - reference_frame_velocity);

                let error = (points_after[current] - expected).length();

                assert!(
                    error < tolerance(1e-12, 1e-4) * expected.length().max(1.0),
                    "step {}, point ({}, {}): {:?}, expected {:?}",
                    i_step, i_stream, i_span, points_after[current], expected
                );
            }
        }
    }
}

/// Yaw rate around the vertical axis, with the ship velocity along the heading
const YAW_RATE: Float = 0.25;
const SHIP_SPEED: Float = 5.0;

fn heading(time: Float) -> Float {
    YAW_RATE * time
}

/// The ship velocity in world axes, along the heading
fn ship_velocity(time: Float) -> SpatialVector {
    SpatialVector::new(-SHIP_SPEED * heading(time).cos(), -SHIP_SPEED * heading(time).sin(), 0.0)
}

fn rotation(time: Float) -> SpatialVector {
    SpatialVector::new(0.0, 0.0, heading(time))
}

/// The ship velocity as a time-varying reference frame velocity, with a fixed translation
fn run_with_reference_frame_velocity(nr_steps: usize) -> Vec<SimulationResult> {
    let mut simulation = simulation(
        SpatialVector::default(), rotation(-TIME_STEP), ship_velocity(-TIME_STEP)
    );

    (0..nr_steps).map(|i_step| {
        let time = i_step as Float * TIME_STEP;

        simulation.set_motion(
            MotionInput::finite_difference(PoseInput::from_euler_angles(
                SpatialVector::default(), rotation(time), ROTATION_TYPE
            )).with_reference_frame_velocity(FrameVector::from_raw(ship_velocity(time)))
        ).unwrap();

        let freestream = freestream(&simulation);

        simulation.do_step(time, TIME_STEP, &freestream)
    }).collect()
}

/// The same motion as a translation relative to the ground, with a zero reference frame velocity.
/// The translation over a time step is the ship velocity of the step times the time step, so that
/// the finite difference gives the same velocity as the other description.
fn run_with_translation(nr_steps: usize) -> Vec<SimulationResult> {
    let mut simulation = simulation(SpatialVector::default(), rotation(-TIME_STEP), SpatialVector::default());

    let mut translation = SpatialVector::default();

    (0..nr_steps).map(|i_step| {
        let time = i_step as Float * TIME_STEP;

        translation += TIME_STEP * ship_velocity(time);

        simulation.set_motion(MotionInput::finite_difference(PoseInput::from_euler_angles(
            translation, rotation(time), ROTATION_TYPE
        ))).unwrap();

        let freestream = freestream(&simulation);

        simulation.do_step(time, TIME_STEP, &freestream)
    }).collect()
}

#[test]
/// A ship velocity that changes in time (here, it follows the heading in a turn) can be given as
/// a time-varying reference frame velocity, or as a translation relative to the ground. The two
/// descriptions must give the same body-frame results, also with a dynamic wake in height-varying
/// wind. This requires that the wake is moved over a time step with the reference frame velocity
/// of the same step, as the finite difference velocity is, and with the wind sampled at the
/// positions of the wake points. Before bug fix 3, the wake was moved with the freestream and the
/// reference frame velocity of the previous time step.
fn time_varying_reference_frame_velocity_is_equivalent_to_translation() {
    let nr_steps = 30;

    let with_reference_frame_velocity = run_with_reference_frame_velocity(nr_steps);
    let with_translation = run_with_translation(nr_steps);

    for (i_step, (a, b)) in with_reference_frame_velocity.iter().zip(&with_translation).enumerate() {
        // The forces only depend on the motion relative to the air, so the body-frame results must
        // be the same
        let force_a = a.integrated_forces[0].total;
        let force_b = b.integrated_forces[0].total;

        let error = (force_a - force_b).length();

        assert!(
            error < tolerance(1e-9, 1e-3) * force_b.length(),
            "step {}: force {:?} with the reference frame velocity, {:?} with the translation",
            i_step, force_a, force_b
        );

        for (circulation_a, circulation_b) in a.force_input.circulation_strength.iter()
            .zip(&b.force_input.circulation_strength)
        {
            assert!(
                (circulation_a - circulation_b).abs() < tolerance(1e-9, 1e-3) * circulation_b.abs().max(1e-3),
                "step {}: circulation {} with the reference frame velocity, {} with the translation",
                i_step, circulation_a, circulation_b
            );
        }
    }
}

#[test]
/// A ship with a constant velocity can be described without any motion input: the ship velocity as
/// the initial reference frame velocity in the builder, the heading in the builder pose, and the
/// true wind as the freestream. This must give the same results as the same case given as the
/// apparent wind (the true wind minus the ship velocity) with a zero reference frame velocity, and
/// the same dynamic wake relative to the ship, as both describe the same flow in a frame that
/// moves with the ship (see "Reference frame velocity" in `plans/motion_rework.md`).
fn constant_ship_velocity_from_the_builder_equals_the_apparent_wind() {
    let heading: Float = 0.4;
    let ship_velocity = SpatialVector::new(-SHIP_SPEED * heading.cos(), -SHIP_SPEED * heading.sin(), 0.0);
    let rotation = SpatialVector::new(0.0, 0.0, heading);

    let mut with_reference_frame_velocity = simulation(SpatialVector::default(), rotation, ship_velocity);
    let mut with_apparent_wind = simulation(SpatialVector::default(), rotation, SpatialVector::default());

    let tol = tolerance(1e-9, 1e-3);

    for i_step in 0..20 {
        let time = i_step as Float * TIME_STEP;

        // No `set_motion`: the body moves with the reference frame
        let true_wind = freestream(&with_reference_frame_velocity);
        let apparent_wind: Vec<SpatialVector> = freestream(&with_apparent_wind).iter()
            .map(|velocity| *velocity - ship_velocity)
            .collect();

        let a = with_reference_frame_velocity.do_step(time, TIME_STEP, &true_wind);
        let b = with_apparent_wind.do_step(time, TIME_STEP, &apparent_wind);

        // The felt velocity includes the ship velocity in both cases
        let velocity_a = a.motion.linear_velocity_world();
        assert!(
            (velocity_a - FrameVector::from_raw(ship_velocity)).length() < tol * SHIP_SPEED,
            "step {}: body velocity {:?}, expected the ship velocity {:?}", i_step, velocity_a, ship_velocity
        );

        let force_a = a.integrated_forces[0].total;
        let force_b = b.integrated_forces[0].total;

        assert!(
            (force_a - force_b).length() < tol * force_b.length(),
            "step {}: force {:?} with the reference frame velocity, {:?} with the apparent wind",
            i_step, force_a, force_b
        );

        for (circulation_a, circulation_b) in a.force_input.circulation_strength.iter()
            .zip(&b.force_input.circulation_strength)
        {
            assert!(
                (circulation_a - circulation_b).abs() < tol * circulation_b.abs().max(1e-3),
                "step {}: circulation {} with the reference frame velocity, {} with the apparent wind",
                i_step, circulation_a, circulation_b
            );
        }

        // The wake points are relative to the reference frame, which moves with the ship in both
        // cases
        let points_a = dynamic_wake_points(&with_reference_frame_velocity);
        let points_b = dynamic_wake_points(&with_apparent_wind);

        assert_eq!(points_a.len(), points_b.len());

        for (point_a, point_b) in points_a.iter().zip(&points_b) {
            assert!(
                (*point_a - *point_b).length() < tol * point_b.length().max(1.0),
                "step {}: wake point {:?} with the reference frame velocity, {:?} with the apparent wind",
                i_step, point_a, point_b
            );
        }
    }
}
