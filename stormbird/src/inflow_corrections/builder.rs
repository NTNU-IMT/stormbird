// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The input to the inflow corrections, e.g., from JSON.

use serde::{Serialize, Deserialize};

use stormath::type_aliases::Float;
use stormath::spatial_vector::SpatialVector;
use stormath::frame::FrameVector;

use crate::common_utils::frames::Pose;
use crate::error::Error;

use super::InflowCorrections;
use super::tables::InflowCorrectionsSingleDirection;
use super::weight::WeightFunction;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The input to the [`InflowCorrections`], for a set of apparent wind directions. See the
/// [module documentation](super) for the definitions.
pub struct InflowCorrectionsBuilder {
    /// The apparent wind directions where corrections are given, in increasing order
    pub apparent_wind_directions: Vec<Float>,
    /// The corrections for each apparent wind direction
    pub corrections: Vec<InflowCorrectionsSingleDirection>,
    /// The width of the region around each sail where the corrections are applied, in meters,
    /// see the [`weight_function`](Self::weight_function)
    pub width: Float,
    /// The function that gives the weight of the corrections of a sail from the distance to the
    /// sail. The default is a Gaussian.
    #[serde(default)]
    pub weight_function: WeightFunction,
    /// The direction, in the frame of the corrections, where the apparent wind direction is zero.
    /// The default is `(1, 0, 0)`, so that a head wind on a ship that sails in the negative
    /// x-direction has an apparent wind direction of zero.
    #[serde(default = "InflowCorrectionsBuilder::default_reference_direction")]
    pub reference_direction: SpatialVector,
    /// The axis, in the frame of the corrections, that the apparent wind direction is measured
    /// around. The opposite direction is the up direction of the corrections. The default is
    /// `(0, 0, -1)`, so that the direction is measured clockwise seen from above, and the up
    /// direction is `(0, 0, 1)`.
    #[serde(default = "InflowCorrectionsBuilder::default_rotation_axis")]
    pub rotation_axis: SpatialVector,
    /// The height, along the up direction of the corrections, where the apparent wind direction of
    /// each sail is measured. The default is 10 meters.
    #[serde(default = "InflowCorrectionsBuilder::default_apparent_wind_reference_height")]
    pub apparent_wind_reference_height: Float,
}

impl InflowCorrectionsBuilder {
    /// The default reference direction, `(1, 0, 0)`
    pub fn default_reference_direction() -> SpatialVector {SpatialVector::new(1.0, 0.0, 0.0)}
    /// The default rotation axis, `(0, 0, -1)`
    pub fn default_rotation_axis() -> SpatialVector {SpatialVector::new(0.0, 0.0, -1.0)}
    /// The default apparent wind reference height, 10 meters
    pub fn default_apparent_wind_reference_height() -> Float {10.0}

    /// Creates a builder from a JSON string
    pub fn new_from_string(setup_string: &str) -> Result<Self, Error> {
        Ok(serde_json::from_str(setup_string)?)
    }

    /// Checks the input, for a model with `nr_wings` sails
    pub fn check(&self, nr_wings: usize) -> Result<(), Error> {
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

        if self.reference_direction.cross(self.rotation_axis).length() <= 1e-6 *
            self.reference_direction.length() * self.rotation_axis.length()
        {
            return Err(Error::invalid_input(format!(
                "The reference_direction ({:?}) of the inflow corrections can not be parallel to the \
                 rotation_axis ({:?})",
                self.reference_direction, self.rotation_axis
            )));
        }

        if !(self.width.is_finite() && self.width > 0.0) {
            return Err(Error::invalid_input(format!(
                "The width of the inflow corrections must be finite and larger than zero, but is {}",
                self.width
            )));
        }

        if !self.apparent_wind_reference_height.is_finite() {
            return Err(Error::invalid_input(
                "The apparent_wind_reference_height of the inflow corrections must be finite"
            ));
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

        if self.apparent_wind_directions.windows(2).any(|pair| pair[1] <= pair[0]) ||
            self.apparent_wind_directions.iter().any(|direction| !direction.is_finite())
        {
            return Err(Error::invalid_input(format!(
                "The apparent wind directions of the inflow corrections must be finite and in \
                 increasing order, but are {:?}",
                self.apparent_wind_directions
            )));
        }

        for corrections in &self.corrections {
            corrections.check(nr_wings)?;
        }

        Ok(())
    }

    /// Builds the inflow corrections for a set of sails, each given by its span lines.
    ///
    /// The structure does not depend on any other part of the library. In the complete sail
    /// model, the span lines are the reference span lines of the line force model, i.e., in the
    /// body frame, before the local wing angles.
    ///
    /// # Arguments
    /// * `wing_span_lines` - the start and end point of each span line of each sail, in the frame
    ///   of the corrections. The control points are the mid points of the span lines.
    ///
    /// # Errors
    /// If the input is not valid, see [`check`](Self::check), or if a sail has no span lines.
    pub fn build(&self, wing_span_lines: &[Vec<[SpatialVector; 2]>]) -> Result<InflowCorrections, Error> {
        let nr_wings = wing_span_lines.len();

        self.check(nr_wings)?;

        if wing_span_lines.iter().any(|lines| lines.is_empty()) {
            return Err(Error::invalid_input(
                "Each sail of the inflow corrections must have at least one span line"
            ));
        }

        let mut corrections = InflowCorrections {
            apparent_wind_directions: self.apparent_wind_directions.clone(),
            corrections: self.corrections.clone(),
            width: self.width,
            weight_function: self.weight_function,
            reference_direction: self.reference_direction,
            rotation_axis: self.rotation_axis,
            apparent_wind_reference_height: self.apparent_wind_reference_height,
            wing_span_lines: wing_span_lines.to_vec(),
            pose: Pose::identity(),
            linear_velocity: FrameVector::zero(),
            wing_apparent_wind_directions: vec![0.0; nr_wings],
            wing_direction_brackets: Vec::new(),
        };

        corrections.update_direction_brackets();

        Ok(corrections)
    }
}
