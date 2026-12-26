// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The point doublet data of many panels, in a layout that allows vectorized loops over the panels.

use stormath::spatial_vector::SpatialVector;
use stormath::spatial_vector::geometry_functions;
use stormath::type_aliases::Float;

use super::FOUR_PI_INVERSE;
use super::point_doublet::far_field_velocity_or_near;

#[derive(Clone, Debug, Default)]
/// The point doublet data of many panels, i.e., the far-field model of the panels, together with
/// the distance from each panel within which the full model must be used instead.
///
/// The data is stored as a structure of arrays, i.e., one contiguous array for each component of
/// the data, with one value per panel. This is the layout that allows the compiler to vectorize
/// loops over the panels, as the values of consecutive panels can be loaded directly into the lanes
/// of a SIMD register. See [`far_field_velocity_or_near`] for the calculation for each panel.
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

    /// Sets the data of the panel with the given index, from the four corner points of the panel.
    ///
    /// # Arguments
    /// * `index` - The index of the panel
    /// * `points` - The corner points of the panel, in order around the panel, where the first edge
    ///   is the bound vortex and the second edge is along the stream
    /// * `far_field_ratio` - The distance from the panel where the far-field model starts, relative
    ///   to the size of the panel or the viscous core length, whichever is larger
    /// * `viscous_core_length` - The viscous core length of the panel
    pub fn set(
        &mut self,
        index: usize,
        points: [SpatialVector; 4],
        far_field_ratio: Float,
        viscous_core_length: Float,
    ) {
        let center = 0.25 * (points[0] + points[1] + points[2] + points[3]);
        let area = geometry_functions::area_of_quadrilateral(&points);
        let normal = geometry_functions::normal_of_quadrilateral(&points);

        let bound_vortex_length = (points[1] - points[0]).length();
        let stream_length = (points[2] - points[1]).length();

        // The point doublet model has no viscous core, so the far field must also start well
        // outside the core. The core term of the vortex lines differs from one by less than 0.1 %
        // at five core lengths.
        let representative_length = bound_vortex_length.max(stream_length).max(viscous_core_length);

        for i in 0..3 {
            self.center[i][index] = center[i];
            self.normal[i][index] = normal[i];
        }

        self.far_field_length_squared[index] = (representative_length * far_field_ratio).powi(2);
        self.area_term[index] = area * FOUR_PI_INVERSE;
    }

    #[inline(always)]
    /// Returns true if the point is close enough to the panel with the given index that the induced
    /// velocity must be computed from the full panel, rather than the far-field model
    pub fn necessary_with_full_vortex_line_computation(
        &self,
        index: usize,
        point: SpatialVector,
    ) -> bool {
        let translated_point: [Float; 3] = std::array::from_fn(|i| point[i] - self.center[i][index]);

        let distance_squared = translated_point[0] * translated_point[0] +
            translated_point[1] * translated_point[1] +
            translated_point[2] * translated_point[2];

        distance_squared <= self.far_field_length_squared[index]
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
