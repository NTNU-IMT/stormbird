// Copyright (C) 2024, NTNU 
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use stormath::spatial_vector::SpatialVector;
use stormath::spatial_vector::geometry_functions;
use stormath::type_aliases::Float;
use stormath::consts::PI;

const FOUR_PI_INVERSE: Float = 1.0/ (4.0 * PI);

use super::vortex_line::VortexLine;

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
/// then replaced with zero with [`value_or_zero`], so that the function has no branches. The second return value is true for panels with non-zero
/// strength that are too close to the point, i.e., the panels that must be computed with the full
/// vortex lines.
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

#[derive(Clone, Copy, Debug, Default)]
/// The data of a [`Panel`] that is needed for the far-field model, where the panel is represented
/// as a point doublet, and for the check of whether the far-field model can be used.
pub struct PanelPointDoublet {
    center: SpatialVector,
    normal: SpatialVector,
    far_field_length_squared: Float,
    area_term: Float,
}

impl PanelPointDoublet {
    #[inline(always)]
    /// Returns true if the point is close enough to the panel that the induced velocity must be
    /// computed from the full vortex lines, rather than the far-field model
    pub fn necessary_with_full_vortex_line_computation(&self, ctrl_point: SpatialVector) -> bool {
        (ctrl_point - self.center).length_squared() <= self.far_field_length_squared
    }

    #[inline(always)]
    /// Returns the velocity induced by the panel with unit strength at the given point from the
    /// point doublet model, if the point is far enough from the panel for the far-field model to be
    /// used, and `None` otherwise. In that case, the velocity must be computed from the full panel.
    pub fn far_field_induced_velocity_with_unit_strength(
        &self,
        ctrl_point: SpatialVector
    ) -> Option<SpatialVector> {
        let translated_point = ctrl_point - self.center;
        let distance_squared = translated_point.length_squared();

        if distance_squared <= self.far_field_length_squared {
            None
        } else {
            Some(self.velocity_from_translated_point(translated_point, distance_squared))
        }
    }

    #[inline(always)]
    /// Simplified formulation for a panel, based on a point formulation, without any check of the
    /// distance to the panel. See [`point_doublet_unit_velocity`].
    pub fn induced_velocity_with_unit_strength(&self, ctrl_point: SpatialVector) -> SpatialVector {
        let translated_point = ctrl_point - self.center;

        self.velocity_from_translated_point(translated_point, translated_point.length_squared())
    }

    #[inline(always)]
    fn velocity_from_translated_point(
        &self,
        translated_point: SpatialVector,
        distance_squared: Float
    ) -> SpatialVector {
        let velocity = point_doublet_unit_velocity(
            [translated_point[0], translated_point[1], translated_point[2]],
            [self.normal[0], self.normal[1], self.normal[2]],
            distance_squared,
            self.area_term,
        );

        SpatialVector::new(velocity[0], velocity[1], velocity[2])
    }
}

#[derive(Clone, Debug, Default)]
/// The point doublet data of many panels, stored as a structure of arrays, i.e., one contiguous
/// array for each component of the data, with one value per panel.
///
/// This is the layout that allows the compiler to vectorize loops over the panels, as the values of
/// consecutive panels can be loaded directly into the lanes of a SIMD register. See
/// [`far_field_velocity_or_near`] for the calculation for each panel.
pub struct PointDoubletArrays {
    /// The x, y and z components of the center of each panel
    pub center: [Vec<Float>; 3],
    /// The x, y and z components of the unit normal of each panel
    pub normal: [Vec<Float>; 3],
    /// The squared distance from the center within which the full panel must be used
    pub far_field_length_squared: Vec<Float>,
    /// The area of each panel divided by 4π
    pub area_term: Vec<Float>,
}

impl PointDoubletArrays {
    /// Arrays for the given number of panels, with all values set to zero
    pub fn new(nr_panels: usize) -> Self {
        Self {
            center: std::array::from_fn(|_| vec![0.0; nr_panels]),
            normal: std::array::from_fn(|_| vec![0.0; nr_panels]),
            far_field_length_squared: vec![0.0; nr_panels],
            area_term: vec![0.0; nr_panels],
        }
    }

    /// The number of panels
    pub fn len(&self) -> usize {
        self.area_term.len()
    }

    /// Returns true if there are no panels
    pub fn is_empty(&self) -> bool {
        self.area_term.is_empty()
    }

    /// Sets the data of the panel with the given index
    pub fn set(&mut self, index: usize, point_doublet: &PanelPointDoublet) {
        for i in 0..3 {
            self.center[i][index] = point_doublet.center[i];
            self.normal[i][index] = point_doublet.normal[i];
        }

        self.far_field_length_squared[index] = point_doublet.far_field_length_squared;
        self.area_term[index] = point_doublet.area_term;
    }

    #[inline(always)]
    /// The far-field velocity from the panel with the given index, multiplied with the strength,
    /// and whether the panel must be computed as a full panel. See [`far_field_velocity_or_near`].
    pub fn far_field_velocity_or_near(
        &self,
        index: usize,
        point: [Float; 3],
        strength: Float,
    ) -> ([Float; 3], bool) {
        far_field_velocity_or_near(
            point,
            [self.center[0][index], self.center[1][index], self.center[2][index]],
            [self.normal[0][index], self.normal[1][index], self.normal[2][index]],
            self.far_field_length_squared[index],
            self.area_term[index],
            strength,
        )
    }
}

#[derive(Clone, Debug, Default)]
/// A quadrilateral vortex panel, made of four vortex lines along the edges
pub struct Panel {
    vortex_lines: [VortexLine; 4],
    viscous_core_length: Float,
    point_doublet: PanelPointDoublet,
}

impl Panel {
    /// Creates a panel from the four corner points
    pub fn new(
        points: [SpatialVector; 4],
        far_field_ratio: Float,
        viscous_core_length: Float,
    ) -> Self {
        let center = 0.25 * (points[0] + points[1] + points[2] + points[3]);
        let area = geometry_functions::area_of_quadrilateral(&points);
        let normal = geometry_functions::normal_of_quadrilateral(&points);

        let bound_vortex_length = (points[1] - points[0]).length();
        let stream_length = (points[2] - points[1]).length();

        // The point doublet model has no viscous core, so the far field must also start well
        // outside the core. The core term of the vortex lines differs from one by less than 0.1 %
        // at five core lengths.
        let representative_length = bound_vortex_length.max(stream_length).max(viscous_core_length);

        let far_field_length_squared = (representative_length * far_field_ratio).powi(2);

        let vortex_lines: [VortexLine; 4] = std::array::from_fn(
            |i_point| {
                let line_points = if i_point == points.len() - 1 {
                    [points[i_point], points[0]]
                } else {
                    [points[i_point], points[i_point + 1]]
                };

                VortexLine::new(line_points)
            }
        );

        Self {
            vortex_lines,
            viscous_core_length,
            point_doublet: PanelPointDoublet {
                center,
                normal,
                far_field_length_squared,
                area_term: area * FOUR_PI_INVERSE,
            },
        }
    }

    #[inline(always)]
    /// The data of the panel that is needed for the far-field model
    pub fn point_doublet(&self) -> PanelPointDoublet {
        self.point_doublet
    }

    #[inline(always)]
    /// Returns true if the point is close enough to the panel that the induced velocity must be
    /// computed from the full vortex lines, rather than the far-field model
    pub fn necessary_with_full_vortex_line_computation(&self, ctrl_point: SpatialVector) -> bool {
        self.point_doublet.necessary_with_full_vortex_line_computation(ctrl_point)
    }

    #[inline(always)]
    /// Calculates the velocity induced by the panel with unit strength at the given point. The full
    /// vortex line computation is used close to the panel, and a point doublet model far away.
    pub fn induced_velocity_with_unit_strength(&self, ctrl_point: SpatialVector) -> SpatialVector {
        match self.point_doublet.far_field_induced_velocity_with_unit_strength(ctrl_point) {
            Some(velocity) => velocity,
            None => self.induced_velocity_as_vortex_lines_with_unit_strength(ctrl_point),
        }
    }

    #[inline(always)]
    /// Simplified formulation for a panel, based on a point formulation.
    /// Based on the equations from:
    /// <https://ntrs.nasa.gov/api/citations/19900004884/downloads/19900004884.pdf>, page 38
    pub fn induced_velocity_as_point_doublet_with_unit_strength(
        &self,
        ctrl_point: SpatialVector
    ) -> SpatialVector {
        self.point_doublet.induced_velocity_with_unit_strength(ctrl_point)
    }

    #[inline(always)]
    /// Returns the velocity induced by the panel with unit strength, computed from the vortex lines
    /// along the edges
    pub fn induced_velocity_as_vortex_lines_with_unit_strength(
        &self, 
        ctrl_point: SpatialVector,
    ) -> SpatialVector {
        self.vortex_lines.iter().map(
            |line| line.induced_velocity_from_line_with_unit_strength(
                ctrl_point, 
                self.viscous_core_length
            )
        ).sum::<SpatialVector>()
    }
}
