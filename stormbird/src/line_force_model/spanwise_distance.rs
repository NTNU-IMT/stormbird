// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The spanwise distance of the control points from the center of each wing, in the different
//! forms that the calculations use.

use std::ops::Range;

use stormath::type_aliases::Float;

use crate::common_utils::frames::Body;

use super::span_line::SpanLine;

#[derive(Debug, Clone, Default)]
/// The spanwise distance from the center of each wing to each control point, with one value per
/// line element in each vector.
///
/// The distance is measured along the span lines of the reference geometry, i.e., before the
/// local wing angles and the pose are applied. As these only rotate and move each wing as a rigid
/// body, the distances do not change during a simulation, and are computed once, when the line
/// force model is built.
pub struct SpanwiseDistances {
    /// The spanwise distance from the center of each wing for each control point
    pub dimensional: Vec<Float>,
    /// The non-dimensional spanwise distance from the center of each wing for each control point
    pub non_dimensional: Vec<Float>,
    /// Effective values for the ctrl point spanwise distance when applying prescribed circulation
    pub circulation_model: Vec<Float>,
}

impl SpanwiseDistances {
    /// Computes the spanwise distances from the reference span lines of all wings, the indices of
    /// the line elements of each wing, and whether each wing has non-zero circulation at its ends
    /// (see [`LineForceModel::non_zero_circulation_at_ends`](super::LineForceModel::non_zero_circulation_at_ends)).
    pub fn new(
        reference_span_lines: &[SpanLine<Body>],
        wing_indices: &[Range<usize>],
        non_zero_circulation_at_ends: &[[bool; 2]],
    ) -> Self {
        let nr_span_lines = reference_span_lines.len();

        let mut dimensional = Vec::with_capacity(nr_span_lines);
        let mut non_dimensional = Vec::with_capacity(nr_span_lines);
        let mut circulation_model = Vec::with_capacity(nr_span_lines);

        for (wing_index, wing_range) in wing_indices.iter().enumerate() {
            let start_point = reference_span_lines[wing_range.start].start_point;

            let mut previous_point = start_point;
            let mut previous_distance = 0.0;

            let mut current_wing_span_distance: Vec<Float> = Vec::new();

            for i in wing_range.clone() {
                let line = &reference_span_lines[i];

                let increase_in_distance = line.ctrl_point().distance(previous_point);
                previous_point = line.ctrl_point();

                current_wing_span_distance.push(previous_distance + increase_in_distance);

                previous_distance += increase_in_distance;
            }

            let end_point = reference_span_lines[wing_range.clone().last().unwrap()].end_point;

            let total_distance =
                current_wing_span_distance.last().unwrap() + end_point.distance(previous_point);

            for &span_distance in &current_wing_span_distance {
                let relative_distance = span_distance / total_distance;

                let value = relative_distance - 0.5;

                dimensional.push(span_distance - 0.5 * total_distance);
                non_dimensional.push(value);

                circulation_model.push(
                    match non_zero_circulation_at_ends[wing_index] {
                        [true, true] => value, // TODO: consider if this case should behave differently. Not clear how it should be handled....
                        [true, false] => (value + 0.5) / 2.0,
                        [false, true] => (value - 0.5) / 2.0,
                        [false, false] => value
                    }
                );
            }
        }

        Self {
            dimensional,
            non_dimensional,
            circulation_model,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use stormath::frame::FramePoint;

    /// A straight wing along the z-axis, at the given x-coordinate, with equal line elements of
    /// unit length
    fn straight_wing(x: Float, nr_sections: usize) -> Vec<SpanLine<Body>> {
        (0..nr_sections).map(|i| SpanLine {
            start_point: FramePoint::new(x, 0.0, i as Float),
            end_point: FramePoint::new(x, 0.0, (i + 1) as Float),
        }).collect()
    }

    fn assert_close(actual: &[Float], expected: &[Float]) {
        assert_eq!(actual.len(), expected.len());

        for (a, e) in actual.iter().zip(expected) {
            assert!((a - e).abs() < 1e-6, "actual {:?}, expected {:?}", actual, expected);
        }
    }

    #[test]
    fn distances_of_two_wings_with_different_end_conditions() {
        let mut span_lines = straight_wing(0.0, 4);
        span_lines.extend(straight_wing(10.0, 4));

        let distances = SpanwiseDistances::new(
            &span_lines,
            &[0..4, 4..8],
            &[[true, false], [false, true]],
        );

        // Control points at 0.5, 1.5, 2.5 and 3.5 on wings with a span of 4
        let dimensional = [-1.5, -0.5, 0.5, 1.5];
        let non_dimensional = [-0.375, -0.125, 0.125, 0.375];

        assert_close(&distances.dimensional, &[dimensional, dimensional].concat());
        assert_close(&distances.non_dimensional, &[non_dimensional, non_dimensional].concat());

        // Non-zero circulation at the start of the first wing and at the end of the second
        let first_wing: Vec<Float> = non_dimensional.iter().map(|v| (v + 0.5) / 2.0).collect();
        let second_wing: Vec<Float> = non_dimensional.iter().map(|v| (v - 0.5) / 2.0).collect();

        assert_close(&distances.circulation_model, &[first_wing, second_wing].concat());
    }

    #[test]
    fn circulation_model_is_unchanged_with_equal_end_conditions() {
        let span_lines = straight_wing(0.0, 3);

        for ends in [[false, false], [true, true]] {
            let distances = SpanwiseDistances::new(&span_lines, &[0..3], &[ends]);

            assert_eq!(distances.circulation_model, distances.non_dimensional);
        }
    }
}
