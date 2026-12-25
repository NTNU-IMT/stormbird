// Copyright (C) 2024, NTNU 
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use stormath::spatial_vector::SpatialVector;
use stormath::spatial_vector::geometry_functions;
use stormath::type_aliases::Float;
use stormath::consts::PI;

const FOUR_PI_INVERSE: Float = 1.0/ (4.0 * PI);

use super::vortex_line::VortexLine;

#[derive(Clone, Copy, Debug, Default)]
/// The data of a [`Panel`] that is needed for the far-field model, where the panel is represented
/// as a point doublet, and for the check of whether the far-field model can be used.
///
/// It is kept as a separate, compact structure, so that the induced velocities from many panels
/// can be computed by looping over a contiguous array of only the data needed in the far field,
/// which is used for most of the panels.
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
    /// distance to the panel.
    /// Based on the equations from:
    /// <https://ntrs.nasa.gov/api/citations/19900004884/downloads/19900004884.pdf>, page 38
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
        let distance_pow_5 = distance_squared * distance_squared * distance_squared.sqrt();

        let normal_height = translated_point.dot(self.normal);

        // One division for the scalar factor, rather than one division per vector component
        let factor = self.area_term / distance_pow_5;

        factor * (3.0 * normal_height * translated_point - distance_squared * self.normal)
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
