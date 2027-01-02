// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of which wake points get induced velocities in the stored velocity, and which points are
//! moved with them

use std::ops::Range;

use crate::lifting_line::prelude::*;
use crate::lifting_line::wake::dynamic_wake::builder::DynamicWakeBuilder;
use crate::lifting_line::wake::dynamic_wake::settings::{
    FirstWakePointsDirection,
    WakeIndices,
    points_with_induced_velocities,
    points_moved_with_induced_velocities,
};
use crate::lifting_line::wake::dynamic_wake::DynamicWake;

use super::initialization::{TIME_STEP, initialize, time_step, wing};

use stormath::type_aliases::Float;

const NR_POINTS_ALONG_SPAN: usize = 5;

fn indices(nr_panels_per_line_element: usize) -> WakeIndices {
    WakeIndices {
        nr_points_along_span: NR_POINTS_ALONG_SPAN,
        nr_panels_along_span: NR_POINTS_ALONG_SPAN - 1,
        nr_panels_per_line_element,
        nr_points_per_line_element: nr_panels_per_line_element + 1,
    }
}

/// The range of flat point indices for the given range of rows
fn rows(rows: Range<usize>) -> Range<usize> {
    rows.start * NR_POINTS_ALONG_SPAN..rows.end * NR_POINTS_ALONG_SPAN
}

#[test]
fn points_with_induced_velocities_for_each_setting() {
    use FirstWakePointsDirection::*;

    let cases = [
        // No induced velocities, unless the first row follows the actual velocity
        (40, 0.0, Freestream, rows(0..0)),
        (40, 0.0, Chord, rows(0..0)),
        (40, 0.0, ActualVelocity, rows(0..2)),
        // The fraction of the streamed rows 1..=N-2
        (40, 0.25, Freestream, rows(1..11)),
        (40, 0.25, ActualVelocity, rows(0..11)),
        (40, 1.0, Freestream, rows(1..39)),
        (40, 2.0, Chord, rows(1..39)),
        (40, -1.0, Freestream, rows(0..0)),
        // A small ratio still includes the first streamed row
        (40, 0.01, Freestream, rows(1..2)),
        // With two panels, no rows are streamed
        (2, 1.0, Freestream, rows(0..0)),
        (2, 1.0, ActualVelocity, rows(0..2)),
    ];

    for (nr_panels, ratio, direction, expected) in cases {
        assert_eq!(
            points_with_induced_velocities(&indices(nr_panels), ratio, direction),
            expected,
            "{nr_panels} panels, ratio {ratio}, {direction:?}"
        );
    }
}

/// The stored velocity at the wake points after a few time steps with a constant circulation and
/// freestream velocity
fn stored_velocity(
    ratio_of_wake_affected_by_induced_velocities: Float,
    first_wake_points_direction: FirstWakePointsDirection,
) -> (Vec<SpatialVector>, SpatialVector, usize) {
    let mut line_force_model_builder = LineForceModelBuilder::new(4);

    line_force_model_builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 10.0]),
        ],
        chord_vectors: vec![SpatialVector::from([2.0, 0.0, 0.0]); 2],
        ..Default::default()
    });

    let line_force_model = line_force_model_builder.build().unwrap();

    let mut wake = DynamicWakeBuilder {
        nr_panels_per_line_element: 10,
        ratio_of_wake_affected_by_induced_velocities,
        first_wake_points_direction,
        ..Default::default()
    }.build(&line_force_model).unwrap();

    let freestream = SpatialVector::from([5.0, 0.0, 0.0]);
    let wake_points_freestream = vec![freestream; wake.points.len()];
    let ctrl_points_freestream = vec![
        stormath::frame::FrameVector::<crate::common_utils::frames::World>::from_raw(freestream);
        line_force_model.nr_span_lines()
    ];
    let circulation_strength = vec![3.0; line_force_model.nr_span_lines()];

    let motion = AppliedMotion::at_rest(
        line_force_model.pose,
        line_force_model.rotation_type,
        Default::default(),
        line_force_model.nr_wings(),
    );

    for _ in 0..5 {
        wake.set_freestream_velocity_at_points(&wake_points_freestream);
        wake.update_before_solving(
            0.2, &line_force_model, &ctrl_points_freestream, &motion
        );
        wake.update_after_solving(&circulation_strength);
    }

    let velocity_at_points = (0..wake.points.len()).map(|i| wake.velocity_at_point(i)).collect();

    (velocity_at_points, freestream, wake.indices.nr_points_along_span)
}

#[test]
/// The induced velocities are added to the stored velocity at exactly the points given by
/// `points_with_induced_velocities`, and nowhere else
fn induced_velocities_are_only_stored_where_they_are_used() {
    use FirstWakePointsDirection::*;

    for (ratio, direction, nr_rows_with_induced_velocities) in [
        (0.0, Freestream, 0..0),
        (0.0, ActualVelocity, 0..2),
        (0.5, Freestream, 1..5),
    ] {
        let (velocity, freestream, nr_points_along_span) = stored_velocity(ratio, direction);

        for (index, velocity) in velocity.iter().enumerate() {
            let row = index / nr_points_along_span;

            if nr_rows_with_induced_velocities.contains(&row) {
                assert_ne!(*velocity, freestream, "{direction:?}, ratio {ratio}, row {row}");
            } else {
                assert_eq!(*velocity, freestream, "{direction:?}, ratio {ratio}, row {row}");
            }
        }
    }
}

#[test]
/// The points where the stored induced velocity moves the next row only depend on the ratio, not
/// on the direction of the first wake points
fn points_moved_with_induced_velocities_for_each_ratio() {
    let cases = [
        (40, 0.0, rows(0..0)),
        (40, 0.25, rows(1..11)),
        (40, 1.0, rows(1..39)),
        (40, 2.0, rows(1..39)),
        (40, -1.0, rows(0..0)),
        (40, 0.01, rows(1..2)),
        (2, 1.0, rows(0..0)),
    ];

    for (nr_panels, ratio, expected) in cases {
        assert_eq!(
            points_moved_with_induced_velocities(&indices(nr_panels), ratio),
            expected,
            "{nr_panels} panels, ratio {ratio}"
        );
    }
}

/// A wake with the `ActualVelocity` direction and no damping, after the startup time steps, so
/// that the stored velocities include the induced velocities
fn wake_with_actual_velocity_direction(
    ratio_of_wake_affected_by_induced_velocities: Float,
) -> (DynamicWake, LineForceModel, SpatialVector) {
    let line_force_model = wing();
    let freestream = SpatialVector::from([5.0, 0.0, 0.0]);

    let mut wake = DynamicWakeBuilder {
        nr_panels_per_line_element: 10,
        ratio_of_wake_affected_by_induced_velocities,
        first_wake_points_direction: FirstWakePointsDirection::ActualVelocity,
        ..Default::default()
    }.build(&line_force_model).unwrap();

    initialize(&mut wake, &line_force_model, freestream);

    for _ in 0..6 {
        time_step(&mut wake, &line_force_model, freestream);
    }

    (wake, line_force_model, freestream)
}

#[test]
/// With the `ActualVelocity` direction and a zero ratio, the induced velocities at the wing and the
/// first free row are only used for the direction of the first panels: the second free row is
/// moved from the first free row with the freestream alone. With a ratio that covers the first
/// free row, the induced velocity there also moves the second free row.
fn induced_velocities_for_the_first_panel_direction_do_not_move_the_streamed_points() {
    for ratio in [0.0, 0.5] {
        let (mut wake, line_force_model, freestream) = wake_with_actual_velocity_direction(ratio);

        let nr_points_along_span = wake.indices.nr_points_along_span;

        let points_before = wake.points.clone();
        let induced_before = wake.induced_velocity_at_points.clone();

        time_step(&mut wake, &line_force_model, freestream);

        for i_span in 0..nr_points_along_span {
            let wing_point = wake.points[wake.indices.point_index(0, i_span)];
            let first_free_point = wake.points[wake.indices.point_index(1, i_span)];

            // The first panels follow the actual velocity, with the induced velocities
            let first_panel_direction = (first_free_point - wing_point).normalize();

            assert!(
                first_panel_direction.cross(freestream.normalize()).length() > 1e-3,
                "ratio {ratio}, span point {i_span}: the first panel follows the freestream"
            );

            let previous_index = wake.indices.point_index(1, i_span);

            assert!(
                induced_before[previous_index].length() > 1e-3,
                "ratio {ratio}, span point {i_span}: no induced velocity at the first free row"
            );

            let expected_induced = if ratio > 0.0 {
                induced_before[previous_index]
            } else {
                SpatialVector::default()
            };

            let expected = points_before[previous_index] +
                TIME_STEP * (freestream + expected_induced);

            let actual = wake.points[wake.indices.point_index(2, i_span)];

            assert!(
                (actual - expected).length() < 1e-5,
                "ratio {ratio}, span point {i_span}: second free row {actual:?}, expected {expected:?}"
            );
        }
    }
}
