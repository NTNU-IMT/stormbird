// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The spatial weight of the corrections of a sail, as a function of the distance to the sail.

use serde::{Serialize, Deserialize};

use stormath::type_aliases::Float;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(deny_unknown_fields)]
/// The function that gives the weight of the corrections of a sail from the distance `d` to the
/// span line of the sail, with a `width` in meters. Both functions are one at the span line, and
/// go smoothly to zero away from it.
pub enum WeightFunction {
    #[default]
    /// A Gaussian, `exp(−d² / (2 width²))`, i.e., the width is the standard deviation. Smooth
    /// everywhere, but never exactly zero, so the corrections of the other sails change the values
    /// at the control points of a sail very slightly (`exp(−s² / (2 width²))` for a distance `s`
    /// between the sails).
    Gaussian,
    /// The Wendland C² function, `(1 − r)⁴ (4r + 1)` for `r = d / width < 1`, and zero outside,
    /// i.e., the width is the radius where the weight becomes zero. Twice continuously
    /// differentiable, and gives exactly the tabulated values at the control points when the sails
    /// are further apart than the width.
    Wendland,
}

impl WeightFunction {
    /// The weight at the distance `distance` from the span line, for the given width
    pub fn weight(&self, distance: Float, width: Float) -> Float {
        match self {
            Self::Gaussian => {
                let r = distance / width;

                (-0.5 * r * r).exp()
            },
            Self::Wendland => {
                let r = distance / width;

                if r >= 1.0 {
                    0.0
                } else {
                    (1.0 - r).powi(4) * (4.0 * r + 1.0)
                }
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn weights_are_one_at_the_line_and_go_to_zero() {
        for function in [WeightFunction::Gaussian, WeightFunction::Wendland] {
            assert_eq!(function.weight(0.0, 2.0), 1.0);
            assert!(function.weight(20.0, 2.0) < 1e-10);

            let mut previous = 1.0;

            for i in 1..20 {
                let weight = function.weight(0.1 * i as Float, 2.0);

                assert!(weight < previous, "{:?} is not decreasing", function);

                previous = weight;
            }
        }

        assert!((WeightFunction::Gaussian.weight(2.0, 2.0) - (-0.5 as Float).exp()).abs() < 1e-12);
        assert_eq!(WeightFunction::Wendland.weight(2.0, 2.0), 0.0);
    }
}
