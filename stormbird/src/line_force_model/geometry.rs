// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The geometry of the line elements in one frame, and the rotation axis of each wing.
//!
//! The line force model holds the geometry at three levels:
//!
//! 1. The *reference geometry*, as given by the builder, which never changes.
//! 2. The *body geometry*, which is the reference geometry with the local wing angles applied, in
//!    the [`Body`] frame. It only changes when the wing angles change. The forces are computed
//!    from this geometry.
//! 3. The *world snapshot*, which is the body geometry transformed with the pose of the body to the
//!    [`World`](crate::common_utils::frames::World) frame. It is used by everything that works in the world frame, e.g., the wakes,
//!    the sampling of the freestream, and the CFD interfaces.
//!
//! Both the body geometry and the world snapshot are a [`LineGeometry`], which is built from the
//! span lines and chord vectors with [`LineGeometry::new`], so that the derived values (control
//! points, span points and chord vectors at the span points) are always computed in the same way.

use std::ops::Range;

use serde::{Serialize, Deserialize};

use stormath::{
    frame::{Frame, FramePoint, FrameVector, RigidTransform},
    rotation::Quaternion,
    type_aliases::Float,
};

use crate::common_utils::frames::Body;
use crate::error::Error;

use super::span_line::SpanLine;

#[derive(Debug, Clone, PartialEq)]
/// The geometry of all line elements in a line force model, in the frame `F`.
///
/// Built with [`LineGeometry::new`], so that the derived fields are consistent with the span lines
/// and the chord vectors.
pub struct LineGeometry<F: Frame> {
    /// The span line of each line element
    pub span_lines: Vec<SpanLine<F>>,
    /// The chord vector of each line element, i.e., both the direction and the length of the chord
    pub chord_vectors: Vec<FrameVector<F>>,
    /// The control point of each line element, i.e., the mid point of the span line
    pub ctrl_points: Vec<FramePoint<F>>,
    /// The end points of the span lines of each wing. Each wing has one more span point than line
    /// elements, see [`LineForceModel::line_element_index_from_span_point_index`](super::LineForceModel::line_element_index_from_span_point_index).
    pub span_points: Vec<FramePoint<F>>,
    /// The chord vectors at the span points, interpolated from the chord vectors at the control
    /// points, and equal to the closest chord vector at the ends of each wing
    pub chord_vectors_at_span_points: Vec<FrameVector<F>>,
}

impl<F: Frame> Default for LineGeometry<F> {
    fn default() -> Self {
        Self {
            span_lines: Vec::new(),
            chord_vectors: Vec::new(),
            ctrl_points: Vec::new(),
            span_points: Vec::new(),
            chord_vectors_at_span_points: Vec::new(),
        }
    }
}

impl<F: Frame> LineGeometry<F> {
    /// Builds the geometry from the span lines and chord vectors of all line elements, and the
    /// indices of the line elements of each wing.
    pub fn new(
        span_lines: Vec<SpanLine<F>>,
        chord_vectors: Vec<FrameVector<F>>,
        wing_indices: &[Range<usize>],
    ) -> Self {
        assert_eq!(
            span_lines.len(), chord_vectors.len(),
            "There must be one chord vector for each span line"
        );

        let ctrl_points = span_lines.iter().map(|line| line.ctrl_point()).collect();

        let mut span_points = Vec::with_capacity(span_lines.len() + wing_indices.len());

        for wing in wing_indices {
            for line in &span_lines[wing.clone()] {
                span_points.push(line.start_point);
            }

            span_points.push(span_lines[wing.end - 1].end_point);
        }

        let span_line_lengths: Vec<Float> = span_lines.iter().map(|line| line.length()).collect();

        let chord_vectors_at_span_points = span_point_values_from_ctrl_point_values(
            wing_indices, &span_line_lengths, &chord_vectors, false
        );

        Self {
            span_lines,
            chord_vectors,
            ctrl_points,
            span_points,
            chord_vectors_at_span_points,
        }
    }

    /// Returns the geometry transformed to the frame `To`. The span lines and chord vectors are
    /// transformed, and the derived values are computed from them with [`LineGeometry::new`].
    pub fn transformed<To: Frame>(
        &self,
        transform: &RigidTransform<F, To>,
        wing_indices: &[Range<usize>],
    ) -> LineGeometry<To> {
        let end_points: Vec<FramePoint<F>> = self.span_lines.iter()
            .flat_map(|line| line.as_array())
            .collect();

        let end_points = transform.apply_points(&end_points);

        let span_lines = end_points.chunks_exact(2)
            .map(|points| SpanLine { start_point: points[0], end_point: points[1] })
            .collect();

        let chord_vectors = transform.apply_vectors(&self.chord_vectors);

        LineGeometry::new(span_lines, chord_vectors, wing_indices)
    }

    /// The number of line elements
    pub fn len(&self) -> usize {
        self.span_lines.len()
    }

    /// True if there are no line elements
    pub fn is_empty(&self) -> bool {
        self.span_lines.is_empty()
    }

    /// Removes the component along the span line of each line element from the velocity at the
    /// control points, with the velocity in the same frame as the geometry
    pub fn remove_span_velocity(&self, velocity: &[FrameVector<F>]) -> Vec<FrameVector<F>> {
        velocity.iter().zip(&self.span_lines).map(|(velocity, line)| {
            let velocity = velocity.raw();

            FrameVector::from_raw(velocity - velocity.project(line.relative_vector().raw()))
        }).collect()
    }
}

/// Maps the values at the control points to the values at the span points using linear
/// interpolation along the span, for the wings given by `wing_indices`.
///
/// The control point of each line element is at its middle, so the span point between two line
/// elements with the lengths `L1` and `L2` is `L1 / 2` from the first control point and `L2 / 2`
/// from the second. The interpolated value is therefore `u1 + (u2 - u1) L1 / (L1 + L2)`, which is
/// the average of the two values when the lengths are equal.
///
/// The returned vector has one entry for each span point, i.e., one more than the number of line
/// elements for each wing. The values at the ends of each wing are either extrapolated linearly
/// from the two closest control points, or equal to the closest control point value. A wing with a
/// single line element gets the value of its control point at both ends.
///
/// # Arguments
/// * `wing_indices` - the indices of the line elements of each wing
/// * `span_line_lengths` - the length of each line element
/// * `ctrl_point_values` - the value at the control point of each line element
/// * `extrapolate_ends` - whether the values at the ends of each wing are extrapolated
pub fn span_point_values_from_ctrl_point_values<T>(
    wing_indices: &[Range<usize>],
    span_line_lengths: &[Float],
    ctrl_point_values: &[T],
    extrapolate_ends: bool,
) -> Vec<T>
where
    T: std::ops::Add<T, Output = T>
        + std::ops::Sub<T, Output = T>
        + std::ops::Mul<Float, Output = T>
        + Copy,
{
    assert_eq!(
        span_line_lengths.len(), ctrl_point_values.len(),
        "There must be one length for each control point value"
    );

    // The relative distance from the control point `i` to the span point between the line elements
    // `i` and `j`, relative to the distance between their control points
    let relative_distance = |i: usize, j: usize| -> Float {
        span_line_lengths[i] / (span_line_lengths[i] + span_line_lengths[j])
    };

    // The value at the end of a wing, beyond the control point `i`, from the control points `i` and
    // its neighbour `j`
    let end_value = |i: usize, j: usize| -> T {
        let value = ctrl_point_values[i];

        if extrapolate_ends && i != j {
            value + (value - ctrl_point_values[j]) * relative_distance(i, j)
        } else {
            value
        }
    };

    let mut span_point_values: Vec<T> =
        Vec::with_capacity(ctrl_point_values.len() + wing_indices.len());

    for wing in wing_indices {
        let first_index = wing.start;
        let last_index = wing.end - 1;

        span_point_values.push(end_value(first_index, (first_index + 1).min(last_index)));

        for i in first_index..last_index {
            let value = ctrl_point_values[i] +
                (ctrl_point_values[i + 1] - ctrl_point_values[i]) * relative_distance(i, i + 1);

            span_point_values.push(value);
        }

        span_point_values.push(end_value(last_index, last_index.saturating_sub(1).max(first_index)));
    }

    span_point_values
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The axis that a wing is rotated around by its local wing angle, in the body frame, before any
/// wing angle is applied.
///
/// The positive direction of the wing angle follows the right-hand rule around the direction.
pub struct WingRotationAxis {
    /// A point on the axis
    pub point: FramePoint<Body>,
    /// The direction of the axis. Normalized when the line force model is built.
    pub direction: FrameVector<Body>,
}

impl WingRotationAxis {
    /// The default axis of a wing: through the start point of the first span line, along the
    /// direction of the first span line. For a straight wing, this is the span axis of the wing.
    pub fn default_for_span_lines(span_lines: &[SpanLine<Body>]) -> Self {
        let first_line = span_lines.first()
            .expect("A wing must have at least one span line");

        Self {
            point: first_line.start_point,
            direction: first_line.direction(),
        }
    }

    /// Checks that the point and the direction are finite, and that the direction has a finite,
    /// non-zero length. The length is checked as computed, so that a direction with huge or tiny
    /// components, where the squared length overflows or underflows, is also rejected, rather than
    /// normalized to a zero vector.
    pub fn check(&self) -> Result<(), Error> {
        let point = self.point.raw();
        let direction = self.direction.raw();

        let is_finite = |values: [Float; 3]| values.iter().all(|value| value.is_finite());

        if !is_finite([point[0], point[1], point[2]]) {
            return Err(Error::invalid_input(format!(
                "The point of the wing rotation axis must be finite, but is {:?}", point
            )));
        }

        let length = direction.length();

        if !is_finite([direction[0], direction[1], direction[2]]) || !(length > 0.0 && length.is_finite()) {
            return Err(Error::invalid_input(format!(
                "The direction of the wing rotation axis must be finite and have a non-zero \
                length, but is {:?}", direction
            )));
        }

        Ok(())
    }

    /// Returns the axis with a direction of unit length
    pub fn normalized(&self) -> Self {
        Self {
            point: self.point,
            direction: self.direction.normalize(),
        }
    }

    /// The rotation of a wing by the local wing angle `angle` around this axis, as a transform
    /// within the body frame, `x' = p + R (x − p)`, with `p` the point of the axis and `R` the
    /// rotation by the angle around the direction (right-hand rule). Points on the axis are not
    /// moved, and vectors are only rotated.
    pub fn wing_angle_transform(&self, angle: Float) -> RigidTransform<Body, Body> {
        let rotation = Quaternion::from_axis_angle(self.direction.raw(), angle);

        let point = self.point.vector_from_origin();
        let rotated_point = FrameVector::from_raw(rotation.rotate_vector(point.raw()));

        RigidTransform::from_quaternion(point - rotated_point, rotation)
    }
}

