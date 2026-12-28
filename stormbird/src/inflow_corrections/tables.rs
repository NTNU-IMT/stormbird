// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The tabulated correction values for a single apparent wind direction.

use std::ops::Range;

use serde::{Serialize, Deserialize};

use stormath::type_aliases::Float;
use stormath::interpolation::linear_interpolation;

use crate::error::Error;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Inflow correction data for multiple sails for a single apparent wind direction, as a function
/// of the height. The correction consists of a magnitude factor and an angle.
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
    /// The magnitude factor and the angle for a single sail at the given height, interpolated
    /// linearly in height. Outside the given heights, the closest value is used.
    pub fn values(&self, wing_index: usize, height: Float) -> (Float, Float) {
        let range = self.wing_indices[wing_index].clone();

        let heights = &self.height_values[range.clone()];

        (
            linear_interpolation(height, heights, &self.magnitude_corrections[range.clone()]),
            linear_interpolation(height, heights, &self.angle_corrections[range]),
        )
    }

    /// Checks that the data is consistent, for a model with `nr_wings` sails
    pub fn check(&self, nr_wings: usize) -> Result<(), Error> {
        let nr_values = self.height_values.len();

        if self.magnitude_corrections.len() != nr_values || self.angle_corrections.len() != nr_values {
            return Err(Error::invalid_input(format!(
                "The inflow corrections must have the same number of height values ({}), magnitude \
                 corrections ({}) and angle corrections ({})",
                nr_values, self.magnitude_corrections.len(), self.angle_corrections.len()
            )));
        }

        if self.wing_indices.len() != nr_wings {
            return Err(Error::invalid_input(format!(
                "The inflow corrections must have values for each of the {} sails, but have values \
                 for {}",
                nr_wings, self.wing_indices.len()
            )));
        }

        for (wing_index, range) in self.wing_indices.iter().enumerate() {
            if range.is_empty() || range.end > nr_values {
                return Err(Error::invalid_input(format!(
                    "The inflow correction values of sail {} ({:?}) must be a non-empty range \
                     within the {} values",
                    wing_index, range, nr_values
                )));
            }

            let heights = &self.height_values[range.clone()];

            if heights.windows(2).any(|pair| pair[1] <= pair[0]) {
                return Err(Error::invalid_input(format!(
                    "The height values of the inflow corrections of sail {} must be in increasing \
                     order, but are {:?}",
                    wing_index, heights
                )));
            }
        }

        let all_finite = self.height_values.iter()
            .chain(&self.magnitude_corrections)
            .chain(&self.angle_corrections)
            .all(|value| value.is_finite());

        if !all_finite {
            return Err(Error::invalid_input(
                "The values of the inflow corrections must be finite"
            ));
        }

        Ok(())
    }
}
