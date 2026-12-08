// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Functionality to empirically correct an input velocity to account for disturbances in the flow,
//! such as disturbances due to the deck or superstructure on a ship.
//!
//! The empirical model consists of two correction variables: a factor that can be used to adjust the
//! effective velocity at different line segments, and an angle that can be used to rotate the
//! effective velocity. The factors themselves must come from some external source. Typically, they
//! are either set directly from an analysis of the velocity field over a ship without any sails
//! present, or tuned based on force measurements of sails on a real ship.
//!
//! The corrections describe the disturbance from the ship, so they are defined relative to the
//! ship, i.e., in the body frame: the heights, the axis of the angle corrections, and the apparent
//! wind direction that is used to look them up are all measured in body axes.

use serde::{Serialize, Deserialize};

use stormath::type_aliases::Float;
use stormath::spatial_vector::SpatialVector;
use stormath::interpolation::linear_interpolation;
use stormath::rotation::Quaternion;

use std::ops::Range;

use crate::error::Error;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Structure that stores inflow correction data for multiple sails for a single apparent wind
/// direction, as a function of a scalar height value. The correction consists of both magnitude
/// corrections and angle corrections.
pub struct InflowCorrectionsSingleDirection {
    /// The height values where the corrections are given, in increasing order for each sail
    pub height_values: Vec<Float>,
    /// Factors multiplied with the velocity magnitude at each height
    pub magnitude_corrections: Vec<Float>,
    /// Angles, in radians, that the velocity is rotated around the up direction at each height
    pub angle_corrections: Vec<Float>,
    /// The indices of the correction values that belong to each sail
    pub wing_indices: Vec<Range<usize>>,
}

impl InflowCorrectionsSingleDirection {
    /// Returns the corrected velocity for a single sail at the given height
    pub fn correct_velocity_single_sail(
        &self,
        wing_index: usize,
        height: Float,
        velocity: SpatialVector,
        up_direction: SpatialVector,
    ) -> SpatialVector {
        let range = self.wing_indices[wing_index].clone();

        let magnitude_correction = linear_interpolation(
            height,
            &self.height_values[range.clone()],
            &self.magnitude_corrections[range.clone()]
        );

        let angle_correction = linear_interpolation(
            height,
            &self.height_values[range.clone()],
            &self.angle_corrections[range.clone()]
        );

        magnitude_correction *
            Quaternion::from_axis_angle(up_direction, angle_correction).rotate_vector(velocity)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Inflow corrections, for a set of apparent wind directions.
///
/// All directions and heights are in the body frame, i.e., relative to the ship:
///
/// - The *up direction* of the corrections is the opposite of the `rotation_axis`. The height of a
///   point is its position along the up direction, measured on the reference geometry of the wings
///   (before any motion and wing angles), relative to the body origin. The angle corrections
///   rotate the velocity around the up direction.
/// - The apparent wind direction that the corrections are looked up with is measured from the
///   `reference_direction`, around the `rotation_axis`, on the felt translational velocity of the
///   sails, i.e., the air velocity minus the linear velocity of the body, in body axes. It is
///   interpolated for each sail from the control points of the sail, at the
///   `apparent_wind_reference_height`.
pub struct InflowCorrections {
    /// The apparent wind directions where corrections are given, in increasing order
    pub apparent_wind_directions: Vec<Float>,
    /// The corrections for each apparent wind direction
    pub corrections: Vec<InflowCorrectionsSingleDirection>,
    /// The direction, in body axes, where the apparent wind direction is zero. The default is
    /// `(1, 0, 0)`, so that a head wind on a ship that sails in the negative x-direction has an
    /// apparent wind direction of zero.
    #[serde(default = "InflowCorrections::default_reference_direction")]
    pub reference_direction: SpatialVector,
    /// The axis, in body axes, that the apparent wind direction is measured around. The opposite
    /// direction is the up direction of the corrections. The default is `(0, 0, -1)`, so that the
    /// direction is measured clockwise seen from above, and the up direction is `(0, 0, 1)`.
    #[serde(default = "InflowCorrections::default_rotation_axis")]
    pub rotation_axis: SpatialVector,
    /// The height, along the up direction of the corrections, where the apparent wind direction is
    /// measured. The default is 10 meters.
    #[serde(default = "InflowCorrections::default_apparent_wind_reference_height")]
    pub apparent_wind_reference_height: Float,
}

impl InflowCorrections {
    fn default_reference_direction() -> SpatialVector {SpatialVector::new(1.0, 0.0, 0.0)}
    fn default_rotation_axis() -> SpatialVector {SpatialVector::new(0.0, 0.0, -1.0)}
    fn default_apparent_wind_reference_height() -> Float {10.0}

    /// Checks that the directions are valid
    pub fn check(&self) -> Result<(), Error> {
        for (name, vector) in [
            ("reference_direction", self.reference_direction),
            ("rotation_axis", self.rotation_axis)
        ] {
            let length = vector.length();

            if !length.is_finite() || length == 0.0 {
                return Err(Error::invalid_input(format!(
                    "The {} of the inflow corrections must be a finite vector with a length larger \
                     than zero, but is {:?}",
                    name, vector
                )));
            }
        }

        if self.apparent_wind_directions.len() != self.corrections.len() ||
            self.apparent_wind_directions.is_empty()
        {
            return Err(Error::invalid_input(format!(
                "The inflow corrections must have one set of corrections for each apparent wind \
                 direction, and at least one, but there are {} directions and {} sets",
                self.apparent_wind_directions.len(), self.corrections.len()
            )));
        }

        Ok(())
    }

    /// The up direction of the corrections, in body axes, i.e., the opposite of the rotation axis
    pub fn up_direction(&self) -> SpatialVector {
        -self.rotation_axis.normalize()
    }

    /// The height of each point along the up direction, for points in body axes
    pub fn heights(&self, points: &[SpatialVector]) -> Vec<Float> {
        let up_direction = self.up_direction();

        points.iter().map(|point| point.dot(up_direction)).collect()
    }

    /// The apparent wind direction of a velocity in body axes, measured from the reference
    /// direction around the rotation axis
    pub fn apparent_wind_direction(&self, velocity: SpatialVector) -> Float {
        self.reference_direction.signed_angle_between(velocity, self.rotation_axis)
    }

    /// The apparent wind direction for each wing, from the velocity at the control points of the
    /// wing interpolated linearly in height to the `apparent_wind_reference_height`. Outside the
    /// heights of the control points, the closest control point is used.
    ///
    /// # Arguments
    /// * `velocity` - the felt translational velocity at the control points, in body axes
    /// * `heights` - the height of each control point, see [`heights`](Self::heights)
    /// * `wing_indices` - the control points of each wing
    pub fn apparent_wind_directions_for_wings(
        &self,
        velocity: &[SpatialVector],
        heights: &[Float],
        wing_indices: &[Range<usize>],
    ) -> Vec<Float> {
        wing_indices.iter().map(|range| {
            let mut indices: Vec<usize> = range.clone().collect();

            indices.sort_by(|a, b| heights[*a].total_cmp(&heights[*b]));

            let wing_heights: Vec<Float> = indices.iter().map(|&i| heights[i]).collect();
            let wing_velocity: Vec<SpatialVector> = indices.iter().map(|&i| velocity[i]).collect();

            let reference_velocity = linear_interpolation(
                self.apparent_wind_reference_height,
                &wing_heights,
                &wing_velocity,
            );

            self.apparent_wind_direction(reference_velocity)
        }).collect()
    }

    /// Returns the corrected velocity for a single sail at the given height, interpolated between the
    /// corrections for the closest apparent wind directions
    pub fn correct_velocity_single_sail(
        &self,
        wing_index: usize,
        apparent_wind_direction: Float,
        height: Float,
        velocity: SpatialVector,
    ) -> SpatialVector {
        let up_direction = self.up_direction();

        let corrected_velocities: Vec<SpatialVector> = self.corrections.iter()
            .map(|corrections| corrections.correct_velocity_single_sail(
                wing_index,
                height,
                velocity,
                up_direction
            ))
            .collect();

        linear_interpolation(
            apparent_wind_direction,
            &self.apparent_wind_directions,
            &corrected_velocities
        )
    }

    /// Corrects the felt translational velocity at the control points of all wings, in place.
    ///
    /// # Arguments
    /// * `velocity` - the felt translational velocity at the control points, in body axes
    /// * `reference_ctrl_points` - the control points of the reference geometry, in body axes,
    ///   which give the heights
    /// * `wing_indices` - the control points of each wing
    pub fn correct_velocity(
        &self,
        velocity: &mut [SpatialVector],
        reference_ctrl_points: &[SpatialVector],
        wing_indices: &[Range<usize>],
    ) {
        let heights = self.heights(reference_ctrl_points);

        let directions = self.apparent_wind_directions_for_wings(velocity, &heights, wing_indices);

        for (wing_index, range) in wing_indices.iter().enumerate() {
            for i in range.clone() {
                velocity[i] = self.correct_velocity_single_sail(
                    wing_index,
                    directions[wing_index],
                    heights[i],
                    velocity[i],
                );
            }
        }
    }
}

#[cfg(test)]
// The ranges are the control points of a single wing
#[allow(clippy::single_range_in_vec_init)]
mod tests {
    use super::*;

    fn constant_corrections(magnitude: Float, angle: Float) -> InflowCorrections {
        InflowCorrections {
            apparent_wind_directions: vec![0.0],
            corrections: vec![InflowCorrectionsSingleDirection {
                height_values: vec![0.0],
                magnitude_corrections: vec![magnitude],
                angle_corrections: vec![angle],
                wing_indices: vec![0..1],
            }],
            reference_direction: InflowCorrections::default_reference_direction(),
            rotation_axis: InflowCorrections::default_rotation_axis(),
            apparent_wind_reference_height: 10.0,
        }
    }

    #[test]
    fn defaults_are_read_from_json() {
        let json = r#"{
            "apparent_wind_directions": [0.0],
            "corrections": [{
                "height_values": [0.0],
                "magnitude_corrections": [1.0],
                "angle_corrections": [0.0],
                "wing_indices": [{"start": 0, "end": 1}]
            }]
        }"#;

        let corrections: InflowCorrections = serde_json::from_str(json).unwrap();

        assert_eq!(corrections.reference_direction, SpatialVector::new(1.0, 0.0, 0.0));
        assert_eq!(corrections.rotation_axis, SpatialVector::new(0.0, 0.0, -1.0));
        assert_eq!(corrections.apparent_wind_reference_height, 10.0);
        assert_eq!(corrections.up_direction(), SpatialVector::new(0.0, 0.0, 1.0));
        assert!(corrections.check().is_ok());
    }

    #[test]
    fn angle_correction_rotates_around_the_up_direction() {
        let corrections = constant_corrections(2.0, Float::to_radians(90.0));

        let corrected = corrections.correct_velocity_single_sail(
            0, 0.0, 5.0, SpatialVector::new(1.0, 0.0, 0.0)
        );

        // Right-hand rule around (0, 0, 1)
        assert!((corrected - SpatialVector::new(0.0, 2.0, 0.0)).length() < 1e-6);
    }

    #[test]
    fn apparent_wind_direction_is_interpolated_at_the_reference_height() {
        let corrections = constant_corrections(1.0, 0.0);

        // Control points in decreasing order of height, with the velocity turning with height
        let heights = vec![20.0, 0.0];
        let velocity = vec![SpatialVector::new(0.0, -1.0, 0.0), SpatialVector::new(1.0, 0.0, 0.0)];

        let directions = corrections.apparent_wind_directions_for_wings(&velocity, &heights, &[0..2]);

        // At 10 m, the velocity is (0.5, -0.5, 0), i.e., 45 degrees clockwise seen from above
        assert!((directions[0] - Float::to_radians(45.0)).abs() < 1e-6);

        // Outside the heights, the closest point is used
        let high = InflowCorrections { apparent_wind_reference_height: 30.0, ..corrections.clone() };
        let directions = high.apparent_wind_directions_for_wings(&velocity, &heights, &[0..2]);

        assert!((directions[0] - Float::to_radians(90.0)).abs() < 1e-6);
    }

    #[test]
    fn invalid_directions_give_errors() {
        let corrections = InflowCorrections {
            rotation_axis: SpatialVector::default(),
            ..constant_corrections(1.0, 0.0)
        };

        assert!(corrections.check().is_err());
    }
}
