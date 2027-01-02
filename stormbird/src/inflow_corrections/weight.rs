// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The spatial weight of the corrections of a sail, as a function of the distance to the sail.

use stormath::type_aliases::Float;

/// The weight of the corrections of a sail at the distance `distance` from its span lines: the
/// Wendland C² function, `(1 − r)⁴ (4r + 1)` for `r = distance / width < 1`, and zero outside.
///
/// The weight is one at the span lines, and goes smoothly (twice continuously differentiable) to
/// exactly zero at the distance `width`. The corrections therefore give exactly the tabulated
/// values at the control points of a sail when the other sails are at least the width away.
pub fn wendland_weight(distance: Float, width: Float) -> Float {
    let r = distance / width;

    if r >= 1.0 {
        0.0
    } else {
        (1.0 - r).powi(4) * (4.0 * r + 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn weight_is_one_at_the_line_and_zero_at_the_width() {
        assert_eq!(wendland_weight(0.0, 2.0), 1.0);
        assert_eq!(wendland_weight(2.0, 2.0), 0.0);
        assert_eq!(wendland_weight(20.0, 2.0), 0.0);

        let mut previous = 1.0;

        for i in 1..20 {
            let weight = wendland_weight(0.1 * i as Float, 2.0);

            assert!(weight < previous, "not decreasing at {}", i);

            previous = weight;
        }

        // Zero slope at the line and at the width
        let h = 1e-4;
        assert!((wendland_weight(h, 2.0) - 1.0).abs() < 1e-6);
        assert!(wendland_weight(2.0 - h, 2.0) < 1e-10);
    }
}
