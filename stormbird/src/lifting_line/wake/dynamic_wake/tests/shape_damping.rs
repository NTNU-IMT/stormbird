// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the shape damping of the dynamic wake, which damps the changes in the induced velocities
//! that move the wake points

use crate::lifting_line::prelude::*;
use crate::lifting_line::wake::dynamic_wake::builder::DynamicWakeBuilder;
use crate::lifting_line::wake::dynamic_wake::DynamicWake;

use stormath::type_aliases::Float;

use super::initialization::{TIME_STEP, assert_points_are_equal, initialize, time_step, wing};

fn wake(shape_damping_factor: Float) -> (DynamicWake, LineForceModel) {
    let line_force_model = wing();

    let mut wake = DynamicWakeBuilder {
        nr_panels_per_line_element: 10,
        ratio_of_wake_affected_by_induced_velocities: 1.0,
        shape_damping_factor,
        ..Default::default()
    }.build(&line_force_model).unwrap();

    initialize(&mut wake, &line_force_model, velocity());

    (wake, line_force_model)
}


/// The constant freestream velocity, along the chord
fn velocity() -> SpatialVector {
    SpatialVector::new(5.0, 0.0, 0.0)
}

fn stored_velocity(wake: &DynamicWake) -> Vec<SpatialVector> {
    (0..wake.points.len()).map(|i| wake.velocity_at_point(i)).collect()
}

#[test]
/// The first induced velocities at the wake points are stored with the weight one minus the
/// damping factor, as the stored value before them is zero. They are computed at the end of the
/// fourth time step. The wake points are the same with and without damping until then, so the
/// computed induced velocities are the same.
fn first_induced_velocities_are_damped() {
    let shape_damping_factor = 0.75;

    let (mut damped_wake, line_force_model) = wake(shape_damping_factor);
    let (mut undamped_wake, _) = wake(0.0);

    for _ in 0..4 {
        time_step(&mut damped_wake, &line_force_model, velocity());
        time_step(&mut undamped_wake, &line_force_model, velocity());

        assert_points_are_equal(&damped_wake.points, &undamped_wake.points, "points");
    }

    let induced_velocity = |wake: &DynamicWake| wake.induced_velocity_at_points.clone();

    assert!(induced_velocity(&undamped_wake).iter().any(|velocity| velocity.length() > 1e-3));

    let expected: Vec<SpatialVector> = induced_velocity(&undamped_wake).iter()
        .map(|velocity| (1.0 - shape_damping_factor) * *velocity)
        .collect();

    assert_points_are_equal(&induced_velocity(&damped_wake), &expected, "induced velocity");
}

#[test]
/// The damping only changes how the wake shape develops, not the converged shape
fn converged_wake_shape_does_not_depend_on_the_shape_damping() {
    let run = |shape_damping_factor: Float| {
        let (mut wake, line_force_model) = wake(shape_damping_factor);

        for _ in 0..300 {
            time_step(&mut wake, &line_force_model, velocity());
        }

        let points = wake.points.clone();

        time_step(&mut wake, &line_force_model, velocity());

        // The wake shape is converged
        assert_points_are_equal(&wake.points, &points, "points in the last two time steps");

        (wake.points.clone(), stored_velocity(&wake))
    };

    let (undamped_points, undamped_velocity) = run(0.0);
    let (damped_points, damped_velocity) = run(0.5);

    // The induced velocities deform the wake
    assert!(undamped_velocity.iter().any(|stored| (*stored - velocity()).length() > 1e-3));

    assert_points_are_equal(&damped_points, &undamped_points, "points");
    assert_points_are_equal(&damped_velocity, &undamped_velocity, "velocity");
}

#[test]
/// With a shape damping factor of 1.0, the induced velocities never move the wake points, so the
/// initialized wake is not changed in a constant freestream
fn fully_damped_wake_is_not_moved_by_the_induced_velocities() {
    let (mut wake, line_force_model) = wake(1.0);

    let initial_points = wake.points.clone();

    for i_time_step in 0..10 {
        time_step(&mut wake, &line_force_model, velocity());

        assert_points_are_equal(&wake.points, &initial_points, &format!("time step {i_time_step}"));
    }
}

#[test]
/// A change in the freestream is used directly, also with damping: the wake is moved with the new
/// freestream in the first time step after the change
fn freestream_is_not_damped() {
    let (mut wake, line_force_model) = wake(1.0);

    let new_velocity = SpatialVector::from([3.0, 4.0, 0.0]);

    let points_before = wake.points.clone();

    time_step(&mut wake, &line_force_model, new_velocity);

    let nr_points_along_span = wake.indices.nr_points_along_span;

    for i_stream in 2..wake.indices.nr_panels_per_line_element {
        for i_span in 0..nr_points_along_span {
            let expected = points_before[wake.indices.point_index(i_stream - 1, i_span)] +
                TIME_STEP * new_velocity;

            let actual = wake.points[wake.indices.point_index(i_stream, i_span)];

            assert!(
                (actual - expected).length() < 1e-5,
                "row {i_stream}, span point {i_span}: {actual:?}, expected {expected:?}"
            );
        }
    }
}
