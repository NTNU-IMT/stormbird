// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Model for the gyroscopic moment from a spinning wing, i.e., a rotor sail.

use serde::{Serialize, Deserialize};

use stormath::type_aliases::Float;
use stormath::consts::TAU;
use stormath::spatial_vector::SpatialVector;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Model of the gyroscopic moment from a rotor sail, due to the spin of the rotor combined with the
/// rotation of the ship, for instance in roll or pitch.
///
/// The rotational speed of the rotor is assumed to be much larger than the rotational velocity of
/// the ship. The angular momentum of the rotor is then L = I * omega_rotor * e, where e is the span
/// direction, and the moment from the rotor on its supports is L x omega_axis, where omega_axis is
/// the angular velocity of the spin axis: the angular velocity of the body, plus the rate of the
/// local wing angle around the wing rotation axis, which is zero for a rotor sail with the default
/// axis along the span. The moment of inertia is distributed along the span in proportion to the
/// length of each line element. Virtual line elements are not included.
///
/// Only used together with the rotating cylinder section model, where the internal state of the
/// wing is the revolutions per second of the rotor. The moment of inertia is zero by default, and
/// the model is therefore not used.
pub struct GyroscopicMoment {
    #[serde(default)]
    /// The total moment of inertia of the rotor about its axis of rotation, in kg m^2.
    pub moment_of_inertia: Float,
}

impl GyroscopicMoment {
    /// Returns true if the moment of inertia is different from zero
    pub fn is_active(&self) -> bool {
        self.moment_of_inertia != 0.0
    }

    /// Calculates the gyroscopic moment from a part of the rotor.
    ///
    /// # Arguments
    /// * `span_fraction` - the fraction of the rotor span that the part represents
    /// * `revolutions_per_second` - the rotational speed of the rotor
    /// * `span_direction` - the direction of the axis of rotation of the rotor
    /// * `rotation_velocity` - the angular velocity of the spin axis of the rotor
    pub fn moment(
        &self,
        span_fraction: Float,
        revolutions_per_second: Float,
        span_direction: SpatialVector,
        rotation_velocity: SpatialVector,
    ) -> SpatialVector {
        let angular_momentum = span_fraction * self.moment_of_inertia *
            TAU * revolutions_per_second * span_direction;

        angular_momentum.cross(rotation_velocity)
    }
}
