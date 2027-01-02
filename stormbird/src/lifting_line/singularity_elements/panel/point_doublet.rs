// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The point doublet model of a panel, which is used as the far-field model.

use stormath::type_aliases::Float;

#[inline(always)]
/// The velocity induced by a point doublet with unit strength, i.e., the far-field model of a
/// panel, written for the separate components of the vectors so that it can be used both for single
/// panels and in loops over many panels that the compiler can vectorize.
///
/// Based on the equations from:
/// <https://ntrs.nasa.gov/api/citations/19900004884/downloads/19900004884.pdf>, page 38
///
/// # Arguments
/// * `translated_point` - The point relative to the center of the panel
/// * `normal` - The unit normal of the panel
/// * `distance_squared` - The squared length of the `translated_point`
/// * `area_term` - The area of the panel divided by 4π
pub fn point_doublet_unit_velocity(
    translated_point: [Float; 3],
    normal: [Float; 3],
    distance_squared: Float,
    area_term: Float,
) -> [Float; 3] {
    let distance_pow_5 = distance_squared * distance_squared * distance_squared.sqrt();

    let normal_height = translated_point[0] * normal[0] +
        translated_point[1] * normal[1] +
        translated_point[2] * normal[2];

    let three_normal_height = 3.0 * normal_height;

    // One division for the scalar factor, rather than one division per vector component
    let factor = area_term / distance_pow_5;

    std::array::from_fn(|i| {
        factor * (three_normal_height * translated_point[i] - distance_squared * normal[i])
    })
}

#[inline(always)]
/// Returns the value if the condition is true, and zero otherwise, by a bitwise AND with a mask that
/// is either all ones or all zeros.
///
/// This is the same as `if condition { value } else { 0.0 }`, except that the value is always
/// computed. With an `if`, the compiler may move the computation of the value into a branch, which
/// prevents vectorization of the loop the function is used in. The value is replaced exactly, so
/// also a value that is infinite or NaN gives zero when the condition is false.
fn value_or_zero(condition: bool, value: Float) -> Float {
    #[cfg(feature = "single_precision")]
    let mask = (condition as u32).wrapping_neg();

    #[cfg(not(feature = "single_precision"))]
    let mask = (condition as u64).wrapping_neg();

    Float::from_bits(value.to_bits() & mask)
}

#[inline(always)]
/// The far-field velocity from a panel with the given strength and point doublet data, at the given
/// point, together with whether the panel must instead be computed as a full panel.
///
/// Returns zero velocity for panels that are too close to the point for the far-field model, and
/// for panels with zero strength. The far-field formula is still evaluated for those panels, and
/// then replaced with zero with `value_or_zero`, so that the function has no branches. The second
/// return value is true for panels with non-zero strength that are too close to the point, i.e.,
/// the panels that must be computed with the full vortex lines.
pub fn far_field_velocity_or_near(
    point: [Float; 3],
    center: [Float; 3],
    normal: [Float; 3],
    far_field_length_squared: Float,
    area_term: Float,
    strength: Float,
) -> ([Float; 3], bool) {
    let translated_point: [Float; 3] = std::array::from_fn(|i| point[i] - center[i]);

    let distance_squared = translated_point[0] * translated_point[0] +
        translated_point[1] * translated_point[1] +
        translated_point[2] * translated_point[2];

    let velocity = point_doublet_unit_velocity(
        translated_point, normal, distance_squared, area_term
    );

    let active = strength != 0.0;
    let near = distance_squared <= far_field_length_squared;
    let use_far_field = active & !near;

    (
        std::array::from_fn(|i| value_or_zero(use_far_field, strength * velocity[i])),
        active & near
    )
}
