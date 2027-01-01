// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use crate::lifting_line::prelude::*;
use crate::lifting_line::wake::dynamic_wake::builder::DynamicWakeBuilder;
use crate::lifting_line::wake::dynamic_wake::settings::FirstWakePointsDirection;
use crate::lifting_line::wake::dynamic_wake::DynamicWake;
use crate::line_force_model::LineForceModel;
use crate::common_utils::motion::AppliedMotion;
use crate::common_utils::frames::World;

use stormath::frame::FrameVector;

use stormath::type_aliases::Float;

#[test]
/// Tests that the wake built before the first time step has the length given by the
/// `initial_relative_wake_length`, for a chord length different from 1.0.
///
/// The wake is built along the chord direction. The first and last panels have fixed lengths, given
/// by the `first_panel_relative_length` and `last_panel_relative_length`, while the panels in
/// between each have the length initial_relative_wake_length * chord_length / nr_panels.
fn initial_wake_length_follows_chord_length() {
    let chord_length = 2.5;
    let nr_panels: usize = 10;

    let chord_vector = SpatialVector::from([chord_length, 0.0, 0.0]);

    let mut line_force_model_builder = LineForceModelBuilder::new(4);

    line_force_model_builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 10.0]),
        ],
        chord_vectors: vec![chord_vector, chord_vector],
        ..Default::default()
    });

    let line_force_model = line_force_model_builder.build().unwrap();

    let wake_builder = DynamicWakeBuilder {
        nr_panels_per_line_element: nr_panels,
        ..Default::default()
    };

    let wake = wake_builder.build(&line_force_model).unwrap();

    let middle_panels_length = wake_builder.initial_relative_wake_length * chord_length *
        (nr_panels - 2) as Float / nr_panels as Float;

    let expected_wake_length = wake_builder.first_panel_relative_length * chord_length +
        middle_panels_length +
        wake_builder.last_panel_relative_length * chord_length;

    for i_span in 0..wake.indices.nr_points_along_span {
        let first_point = wake.points[wake.indices.point_index(0, i_span)];
        let last_point = wake.points[wake.indices.point_index(nr_panels, i_span)];

        let wake_length = (last_point - first_point).length();

        assert!(
            (wake_length - expected_wake_length).abs() < 1e-6 * expected_wake_length,
            "Wake length {} is different from the expected length {}",
            wake_length,
            expected_wake_length
        );
    }
}

const CHORD_LENGTH: Float = 2.0;
const TIME_STEP: Float = 0.2;
const CIRCULATION_STRENGTH: Float = 3.0;

/// A single rectangular wing along the z axis, with the chord along the x axis
fn wing() -> LineForceModel {
    let chord_vector = SpatialVector::from([CHORD_LENGTH, 0.0, 0.0]);

    let mut line_force_model_builder = LineForceModelBuilder::new(4);

    line_force_model_builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 10.0]),
        ],
        chord_vectors: vec![chord_vector, chord_vector],
        ..Default::default()
    });

    line_force_model_builder.build().unwrap()
}

fn at_rest(line_force_model: &LineForceModel) -> AppliedMotion {
    AppliedMotion::at_rest(
        line_force_model.pose,
        line_force_model.rotation_type,
        Default::default(),
        line_force_model.nr_wings(),
    )
}

fn felt_velocity(
    line_force_model: &LineForceModel,
    velocity: SpatialVector
) -> Vec<FrameVector<World>> {
    vec![FrameVector::<World>::from_raw(velocity); line_force_model.nr_span_lines()]
}

/// Initializes the wake with the given velocity and the constant time step
fn initialize(wake: &mut DynamicWake, line_force_model: &LineForceModel, velocity: SpatialVector) {
    wake.initialize_with_velocity_and_time_step(
        line_force_model,
        velocity,
        &felt_velocity(line_force_model, velocity),
        TIME_STEP,
        &at_rest(line_force_model),
    );
}

/// One time step with a constant velocity and circulation strength on the wing
fn time_step(wake: &mut DynamicWake, line_force_model: &LineForceModel, velocity: SpatialVector) {
    let circulation_strength = vec![CIRCULATION_STRENGTH; line_force_model.nr_span_lines()];

    wake.set_freestream_velocity_at_points(&vec![velocity; wake.points.len()]);
    wake.update_before_solving(
        TIME_STEP,
        line_force_model,
        &felt_velocity(line_force_model, velocity),
        &at_rest(line_force_model),
    );
    wake.update_after_solving(&circulation_strength);
}

fn assert_points_are_equal(actual: &[SpatialVector], expected: &[SpatialVector], label: &str) {
    assert_eq!(actual.len(), expected.len());

    for (index, (actual, expected)) in actual.iter().zip(expected.iter()).enumerate() {
        assert!(
            (*actual - *expected).length() < 1e-5,
            "{label}: point {index} is {actual:?}, but should be {expected:?}"
        );
    }
}

/// Asserts that the two wakes have the same points, strengths, stored velocities and number of
/// completed time steps
fn assert_wakes_are_equal(actual: &DynamicWake, expected: &DynamicWake, label: &str) {
    assert_points_are_equal(&actual.points, &expected.points, &format!("{label}, points"));
    assert_eq!(actual.strengths, expected.strengths, "{label}, strengths");

    let velocity = |wake: &DynamicWake| -> Vec<SpatialVector> {
        (0..wake.points.len()).map(|i| wake.velocity_at_point(i)).collect()
    };

    assert_points_are_equal(&velocity(actual), &velocity(expected), &format!("{label}, velocity"));
    assert_eq!(
        actual.number_of_time_steps_completed,
        expected.number_of_time_steps_completed,
        "{label}, number of completed time steps"
    );
}

#[test]
/// The wake shape from the initialization is complete and the same for all shape damping factors:
/// the first panel has the length first_panel_relative_length * chord length in the direction of
/// the velocity, the streamed rows are the velocity times the time step apart, and the last panel
/// has the length last_panel_relative_length * chord length.
fn initial_wake_shape_does_not_depend_on_the_shape_damping() {
    let line_force_model = wing();
    let nr_panels = 10;

    // The velocity is not along the chord, so that the initialized wake is different from the wake
    // built along the chord direction
    let velocity = SpatialVector::from([0.0, 8.0, 0.0]);
    let direction = velocity.normalize();

    for shape_damping_factor in [0.0, 0.9, 1.0] {
        let wake_builder = DynamicWakeBuilder {
            nr_panels_per_line_element: nr_panels,
            shape_damping_factor,
            ..Default::default()
        };

        let mut wake = wake_builder.build(&line_force_model).unwrap();

        initialize(&mut wake, &line_force_model, velocity);

        for i_span in 0..wake.indices.nr_points_along_span {
            let span_point = line_force_model.world_geometry.span_points[i_span].raw();

            let mut expected = vec![
                span_point,
                span_point + direction * wake_builder.first_panel_relative_length * CHORD_LENGTH,
            ];

            for _ in 2..nr_panels {
                expected.push(*expected.last().unwrap() + velocity * TIME_STEP);
            }

            expected.push(
                *expected.last().unwrap() +
                direction * wake_builder.last_panel_relative_length * CHORD_LENGTH
            );

            let actual: Vec<SpatialVector> = (0..=nr_panels)
                .map(|i_stream| wake.points[wake.indices.point_index(i_stream, i_span)])
                .collect();

            assert_points_are_equal(
                &actual,
                &expected,
                &format!("shape damping factor {shape_damping_factor}, span point {i_span}")
            );
        }
    }
}

#[test]
/// With a shape damping factor of 1.0, the wake points are fixed in space after the
/// initialization.
fn fully_damped_wake_points_are_fixed_after_the_initialization() {
    let line_force_model = wing();
    let velocity = SpatialVector::from([0.0, 8.0, 0.0]);

    let mut wake = DynamicWakeBuilder {
        nr_panels_per_line_element: 10,
        shape_damping_factor: 1.0,
        ..Default::default()
    }.build(&line_force_model).unwrap();

    initialize(&mut wake, &line_force_model, velocity);

    let initial_points = wake.points.clone();

    for i_time_step in 0..5 {
        time_step(&mut wake, &line_force_model, velocity);

        assert_points_are_equal(
            &wake.points, &initial_points, &format!("time step {i_time_step}")
        );
    }
}

/// Compares a wake that is restarted after many time steps, with a new direction of the velocity,
/// with a new wake that is initialized with the same velocity. The wakes must be equal after the
/// initialization, and in the following time steps.
fn compare_restarted_and_new_wake(wake_builder: &DynamicWakeBuilder) {
    let line_force_model = wing();

    let velocity_before_restart = SpatialVector::from([8.0, 0.0, 0.0]);
    let velocity = SpatialVector::from([0.0, 8.0, 0.0]);

    let mut restarted_wake = wake_builder.build(&line_force_model).unwrap();

    for _ in 0..20 {
        time_step(&mut restarted_wake, &line_force_model, velocity_before_restart);
    }

    initialize(&mut restarted_wake, &line_force_model, velocity);

    let mut new_wake = wake_builder.build(&line_force_model).unwrap();

    initialize(&mut new_wake, &line_force_model, velocity);

    assert_wakes_are_equal(&restarted_wake, &new_wake, "after the initialization");

    for i_time_step in 0..5 {
        time_step(&mut restarted_wake, &line_force_model, velocity);
        time_step(&mut new_wake, &line_force_model, velocity);

        assert_wakes_are_equal(
            &restarted_wake, &new_wake, &format!("time step {i_time_step} after the initialization")
        );
    }
}

#[test]
/// A restarted wake with shape damping is equal to a new wake, as the damping is not used in the
/// initialization
fn restarted_wake_with_shape_damping_is_equal_to_a_new_wake() {
    for shape_damping_factor in [0.0, 0.9] {
        compare_restarted_and_new_wake(&DynamicWakeBuilder {
            nr_panels_per_line_element: 10,
            shape_damping_factor,
            ..Default::default()
        });
    }
}

#[test]
/// A restarted wake with induced velocities at the wake points is equal to a new wake, in the first
/// time steps after the restart, where the induced velocities at the wake points are not yet used.
fn restarted_wake_with_induced_velocities_is_equal_to_a_new_wake() {
    for first_wake_points_direction in [
        FirstWakePointsDirection::Freestream,
        FirstWakePointsDirection::ActualVelocity,
    ] {
        compare_restarted_and_new_wake(&DynamicWakeBuilder {
            nr_panels_per_line_element: 10,
            ratio_of_wake_affected_by_induced_velocities: 0.5,
            first_wake_points_direction,
            ..Default::default()
        });
    }
}

#[test]
/// The shape damping factor must be between 0.0 and 1.0
fn invalid_shape_damping_factor_is_an_error() {
    let line_force_model = wing();

    for shape_damping_factor in [-0.1, 1.1, Float::NAN] {
        let result = DynamicWakeBuilder {
            nr_panels_per_line_element: 10,
            shape_damping_factor,
            ..Default::default()
        }.build(&line_force_model);

        assert!(result.is_err(), "shape damping factor {shape_damping_factor}");
    }

    for shape_damping_factor in [0.0, 0.5, 1.0] {
        let result = DynamicWakeBuilder {
            nr_panels_per_line_element: 10,
            shape_damping_factor,
            ..Default::default()
        }.build(&line_force_model);

        assert!(result.is_ok(), "shape damping factor {shape_damping_factor}");
    }
}
