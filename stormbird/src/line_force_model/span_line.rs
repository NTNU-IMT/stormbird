// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The SpanLine struct, used to represent a line segment of a wing span.

use serde::{Serialize, Deserialize};

use stormath::{
    frame::{Frame, FramePoint, FrameVector, RigidTransform},
    type_aliases::Float
};


#[derive(Debug, Clone)]
/// Struct that represents spatial coordinates in a coordinate system that is oriented along the 
/// chord line, span line and thickness direction of a line segment.
pub struct LineCoordinates {
    /// Coordinate along the chord line
    pub chord: Float,
    /// Coordinate in the thickness direction
    pub thickness: Float,
    /// Coordinate along the span line
    pub span: Float,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(bound = "")]
/// A line segment of a wing span, with the points given in the frame `F`
pub struct SpanLine<F: Frame> {
    /// The start point of the line
    pub start_point: FramePoint<F>,
    /// The end point of the line
    pub end_point: FramePoint<F>
}

impl<F: Frame> SpanLine<F> {
    /// Returns the vector from the start point to the end point
    pub fn relative_vector(&self) -> FrameVector<F> {
        self.end_point - self.start_point
    }

    /// Returns the length of the line
    pub fn length(&self) -> Float {
        self.relative_vector().length()
    }

    /// Returns the unit vector pointing from the start point to the end point
    pub fn direction(&self) -> FrameVector<F> {
        self.relative_vector().normalize()
    }

    /// Returns the start and end points as an array
    pub fn as_array(&self) -> [FramePoint<F>; 2] {
        [self.start_point, self.end_point]
    }

    /// Return the control point of the line segment, which corresponds to the average point along 
    /// the line segment. 
    pub fn ctrl_point(&self) -> FramePoint<F> {
        FramePoint::from_raw(0.5 * (self.start_point.raw() + self.end_point.raw()))
    }

    /// Returns the line with both points transformed to the frame `To`
    pub fn transformed<To: Frame>(&self, transform: &RigidTransform<F, To>) -> SpanLine<To> {
        SpanLine {
            start_point: transform.apply_point(self.start_point),
            end_point: transform.apply_point(self.end_point),
        }
    }

    /// Returns the shortest distance from the line segment to a point
    pub fn distance(&self, point: FramePoint<F>) -> Float {
        let relative_vector = self.relative_vector().raw();
        let start_to_point  = (point - self.start_point).raw();
        let end_to_point    = (point - self.end_point).raw();

        if start_to_point.dot(relative_vector) <= 0.0 {
            start_to_point.length()
        } else if end_to_point.dot(relative_vector) >= 0.0 {
            end_to_point.length()
        } else {
            relative_vector.cross(start_to_point).length() / relative_vector.length()
        }
    }

    /// Computes the line coordinates of the input point, based on the geometry of Self, and an 
    /// input chord vector.
    /// 
    /// The chord and span direction is given directly by Self and the input. The thickness 
    /// direction is assumed to be normal to the two other directions.
    pub fn line_coordinates(
        &self, 
        point: FramePoint<F>, 
        chord_vector: FrameVector<F>
    ) -> LineCoordinates {
        let translated_point = point - self.ctrl_point();

        let span_direction      = self.direction();
        let chord_direction     = chord_vector.normalize();
        let thickness_direction = span_direction.cross(chord_direction);

        LineCoordinates {
            chord:     translated_point.dot(chord_direction),
            thickness: translated_point.dot(thickness_direction),
            span:      translated_point.dot(span_direction)
        }
    }
}
