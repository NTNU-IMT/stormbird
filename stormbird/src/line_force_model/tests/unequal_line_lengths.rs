// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the line force model with line elements of different lengths

use super::*;

use stormath::type_aliases::Float;

use crate::controller::measurements::SpanwiseMeasurementBuilder;
use crate::line_force_model::corrections::circulation::prescribed::PrescribedCirculation;
use crate::line_force_model::geometry::span_point_values_from_ctrl_point_values;

#[test]
/// The values at the span points are interpolated linearly along the span, with the lengths of the
/// line elements: for the span points 0, 1 and 4 and the value `u(z) = z`, the control point values
/// are 0.5 and 2.5, and the value at the shared span point is 1, not the average 1.5
fn span_point_values_are_interpolated_with_the_line_lengths() {
    let lengths = [1.0, 3.0];
    let ctrl_point_values = [0.5, 2.5];

    let values = span_point_values_from_ctrl_point_values(&[0..2], &lengths, &ctrl_point_values, false);
    assert_eq!(values, vec![0.5, 1.0, 2.5]);

    // Linear extrapolation to the ends of the wing
    let values = span_point_values_from_ctrl_point_values(&[0..2], &lengths, &ctrl_point_values, true);
    assert_eq!(values, vec![0.0, 1.0, 4.0]);

    // Equal lengths give the average, and the wings are not mixed
    let values = span_point_values_from_ctrl_point_values(
        &[0..2, 2..4], &[2.0; 4], &[1.0, 3.0, 10.0, 20.0], false
    );
    assert_eq!(values, vec![1.0, 2.0, 3.0, 10.0, 15.0, 20.0]);

    let values = span_point_values_from_ctrl_point_values(
        &[0..2, 2..4], &[2.0; 4], &[1.0, 3.0, 10.0, 20.0], true
    );
    assert_eq!(values, vec![0.0, 2.0, 4.0, 5.0, 15.0, 25.0]);

    // A wing with a single line element gets the value of its control point at both ends
    let values = span_point_values_from_ctrl_point_values(&[0..1, 1..3], &[1.0, 1.0, 3.0], &[7.0, 0.5, 2.5], true);
    assert_eq!(values, vec![7.0, 7.0, 0.0, 1.0, 4.0]);

    // Also between two other wings, without using the values of the other wings
    let values = span_point_values_from_ctrl_point_values(
        &[0..2, 2..3, 3..5], &[1.0, 3.0, 2.0, 2.0, 2.0], &[0.5, 2.5, 7.0, 1.0, 3.0], true
    );
    assert_eq!(values, vec![0.0, 1.0, 4.0, 7.0, 7.0, 0.0, 2.0, 4.0]);
}

/// A straight wing along the z axis, with the section points at z = 0, 1 and 10, so that the line
/// elements have the lengths 1, 3, 3 and 3, and a chord that varies linearly along the span
fn wing_with_unequal_line_lengths() -> LineForceModel {
    let mut builder = LineForceModelBuilder::new(3);

    builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::new(0.0, 0.0, 0.0),
            SpatialVector::new(0.0, 0.0, 1.0),
            SpatialVector::new(0.0, 0.0, 10.0),
        ],
        chord_vectors: vec![
            SpatialVector::new(2.0, 0.0, 0.0),
            SpatialVector::new(1.9, 0.0, 0.0),
            SpatialVector::new(1.0, 0.0, 0.0),
        ],
        section_model: SectionModel::SingleElementFoil(Foil::default()),
        ..Default::default()
    });

    builder.build().unwrap()
}

#[test]
/// A rotational velocity `ω × x` is linear along a straight wing, so the values interpolated from
/// the control points to the inner span points are exact, also where the lengths of the line
/// elements change. The same holds for the chord vectors, which vary linearly along the span.
fn linear_values_are_exact_at_the_span_points() {
    let model = wing_with_unequal_line_lengths();

    let lengths: Vec<Float> = model.body_geometry.span_lines.iter().map(|line| line.length()).collect();

    for (length, expected) in lengths.iter().zip([1.0, 3.0, 3.0, 3.0]) {
        assert!((length - expected).abs() < 1e-6, "lengths {:?}", lengths);
    }

    let angular_velocity = SpatialVector::new(0.3, -0.2, 0.1);
    let rotational_velocity = |point: SpatialVector| angular_velocity.cross(point);

    let ctrl_point_velocity: Vec<SpatialVector> = model.body_geometry.ctrl_points.iter()
        .map(|point| rotational_velocity(point.raw()))
        .collect();

    let span_point_velocity = model.span_point_values_from_ctrl_point_values(&ctrl_point_velocity, true);

    for (point, velocity) in model.body_geometry.span_points.iter().zip(&span_point_velocity) {
        let expected = rotational_velocity(point.raw());

        assert!(
            (*velocity - expected).length() < 1e-5,
            "span point {:?}: velocity {:?}, expected {:?}", point, velocity, expected
        );
    }

    // The chord is linear in z, from 2.0 at z = 0 to 1.9 at z = 1 and 1.0 at z = 10
    let chord_at = |z: Float| if z <= 1.0 { 2.0 - 0.1 * z } else { 1.9 - 0.1 * (z - 1.0) };

    let inner_span_points = 1..model.body_geometry.span_points.len() - 1;

    for i in inner_span_points {
        let z = model.body_geometry.span_points[i].raw()[2];
        let chord = model.body_geometry.chord_vectors_at_span_points[i].raw()[0];

        // The chord is only linear on each segment, so the span point at z = 1 is between two
        // control points on different segments, where the interpolation is not exact
        if (z - 1.0).abs() > 1e-6 {
            assert!((chord - chord_at(z)).abs() < 1e-5, "z = {z}: chord {chord}, expected {}", chord_at(z));
        }
    }
}

#[test]
/// The spanwise measurement of the controller is the average over the span, weighted with the
/// lengths of the line elements: the mean of the height of the control points over the whole wing
/// is the middle of the wing
fn spanwise_measurement_is_weighted_with_the_line_lengths() {
    let model = wing_with_unequal_line_lengths();

    let measurement = SpanwiseMeasurementBuilder {
        non_dim_start_location: -0.5,
        non_dim_end_location: 0.5,
    }.build(&model).unwrap();

    let heights: Vec<Float> = model.body_geometry.ctrl_points.iter().map(|point| point.raw()[2]).collect();

    let measured = measurement.measure_float_values(&heights, model.wing_indices.clone());

    assert!((measured[0] - 5.0).abs() < 1e-5, "measured {:?}", measured);
}

#[test]
/// The prescribed circulation keeps the span integral of the circulation divided by the velocity
/// from the raw circulation, also when the line elements have different lengths
fn prescribed_circulation_keeps_the_span_integral() {
    let model = wing_with_unequal_line_lengths();

    let nr_span_lines = model.nr_span_lines();

    let velocity: Vec<SpatialVector> = (0..nr_span_lines)
        .map(|i| SpatialVector::new(10.0, 1.0 + 0.2 * i as Float, 0.0))
        .collect();

    let angles_of_attack = model.angles_of_attack(&velocity);
    let internal_states = vec![0.0; nr_span_lines];

    let raw = model.circulation_strength_raw(&angles_of_attack, &internal_states, &velocity, None);

    let prescribed = model.circulation_strength_prescribed(
        &angles_of_attack, &internal_states, &velocity, &PrescribedCirculation::default(), None
    );

    let span_integral = |circulation: &[Float]| -> Float {
        circulation.iter().zip(&velocity).zip(&model.body_geometry.span_lines)
            .map(|((gamma, u), line)| gamma / u.length() * line.length())
            .sum()
    };

    let expected = span_integral(&raw);

    assert!(expected.abs() > 1e-3);
    assert!(
        (span_integral(&prescribed) - expected).abs() < 1e-5 * expected.abs(),
        "span integral {}, expected {}", span_integral(&prescribed), expected
    );
}

#[test]
/// The mean chord length is the area divided by the span. The chord length `c(z) = 2 − 0.1 z` on
/// the wing from z = 0 to z = 10 gives the area 15 and the mean chord 1.5. The plain average of the
/// chord lengths of the four line elements would be 1.575. The dynamic wake uses the same length
/// as its representative chord length.
fn average_chord_length_is_the_area_divided_by_the_span() {
    let model = wing_with_unequal_line_lengths();

    let tolerance = crate::test_utils::tolerance(1e-12, 1e-6);

    assert!((model.average_chord_length() - 1.5).abs() < tolerance, "{}", model.average_chord_length());

    let wake = crate::lifting_line::wake::dynamic_wake::builder::DynamicWakeBuilder::default()
        .build(&model)
        .unwrap();

    assert!((wake.representative_chord_length - 1.5).abs() < tolerance);
}
