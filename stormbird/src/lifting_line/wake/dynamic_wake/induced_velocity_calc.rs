// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use super::*;

use stormath::matrix::Matrix;

#[cfg(feature = "parallel")]
use rayon::prelude::*;

/// Buffers that are reused for every point that the induced velocities are computed at, to avoid
/// allocations in the loop over the points. In parallel, each thread has its own.
#[derive(Default)]
struct PointBuffers {
    /// Flat indices of the panels that are too close to the point for the far-field model
    near_panels: Vec<usize>,
    /// Velocities at the mirrored point, per line element. Only used with a symmetry condition.
    mirrored_row: Vec<SpatialVector>,
}

/// This code block contains the logic for calculating the induced velocities from the wake panels.
///
/// The wake does not know which wing a point belongs to. Splitting the induced velocities into
/// self-induced and other-induced velocities is done in the
/// [`FrozenWake`](crate::lifting_line::wake::frozen_wake::FrozenWake), based on the velocities from
/// the panels shed from each line element, see
/// [`induced_velocities_from_free_wake_per_line_element`](Self::induced_velocities_from_free_wake_per_line_element).
///
/// The functions that compute the velocities from many panels at many points loop over the points
/// in the outer loop, which is the loop that is parallelized. For each point, all panels are first
/// visited with only the compact far-field data in
/// [`panels_as_point_doublets`](DynamicWake::panels_as_point_doublets), and the few panels that are
/// too close to the point for the far-field model are computed from the full
/// [`panels`](DynamicWake::panels) afterwards. The result is the same as summing
/// [`unit_strength_induced_velocity_from_panel_flat_index`](Self::unit_strength_induced_velocity_from_panel_flat_index)
/// over the panels, except for the order of the summation.
impl DynamicWake {
    /// Calculates the total induced velocities from all the panels in the wake
    ///
    /// # Arguments
    /// * `points` - The points at which the induced velocities are calculated
    pub fn induced_velocities(
        &self,
        points: &[SpatialVector],
    ) -> Vec<SpatialVector> {
        let induced_velocity = |near_panels: &mut Vec<usize>, point: &SpatialVector| {
            self.total_induced_velocity_at_point(*point, near_panels)
        };

        #[cfg(feature = "parallel")]
        let result = points.par_iter().map_init(Vec::new, induced_velocity).collect();

        #[cfg(not(feature = "parallel"))]
        let result = {
            let mut near_panels = Vec::new();

            points.iter().map(|point| induced_velocity(&mut near_panels, point)).collect()
        };

        result
    }

    /// Calculates the velocities induced by the free wake, i.e., all panels except the first row
    /// right behind the wings, separately for the panels shed from each line element.
    ///
    /// The result is written to `out`, where each row corresponds to a point and each column to a
    /// line element. That is, `out[[point_index, span_index]]` is the sum of the velocities induced
    /// at the point by all the free panels with the given span index. The total velocity at a point
    /// is the sum of its row.
    ///
    /// # Arguments
    /// * `points` - The points at which the induced velocities are calculated
    /// * `out` - Matrix with shape (points.len(), nr_panels_along_span), which is overwritten
    pub fn induced_velocities_from_free_wake_per_line_element(
        &self,
        points: &[SpatialVector],
        out: &mut Matrix<SpatialVector>,
    ) {
        let nr_cols = self.indices.nr_panels_along_span;

        assert_eq!(
            out.shape, [points.len(), nr_cols],
            "The output matrix must have one row per point and one column per line element"
        );

        let fill_row = |buffers: &mut PointBuffers, (row, point): (&mut [SpatialVector], &SpatialVector)| {
            self.free_wake_per_line_element_at_point(*point, row, buffers)
        };

        #[cfg(feature = "parallel")]
        out.data.par_chunks_mut(nr_cols)
            .zip(points.par_iter())
            .for_each_init(PointBuffers::default, fill_row);

        #[cfg(not(feature = "parallel"))]
        {
            let mut buffers = PointBuffers::default();

            for row_and_point in out.data.chunks_mut(nr_cols).zip(points) {
                fill_row(&mut buffers, row_and_point);
            }
        }
    }

    /// The total induced velocity at a single point from all the panels, including the symmetry
    /// condition
    fn total_induced_velocity_at_point(
        &self,
        point: SpatialVector,
        near_panels: &mut Vec<usize>,
    ) -> SpatialVector {
        let symmetry_condition = self.potential_theory_settings.symmetry_condition;

        let mut u_i = SpatialVector::default();

        self.add_induced_velocities_at_point(point, 0, near_panels, |_, velocity| u_i += velocity);

        // The symmetry correction is linear, so it can be applied to the sums rather than to the
        // velocity from each panel
        if let Some(point_mirrored) = symmetry_condition.mirrored_point(point) {
            let mut u_i_m = SpatialVector::default();

            self.add_induced_velocities_at_point(
                point_mirrored, 0, near_panels, |_, velocity| u_i_m += velocity
            );

            symmetry_condition.corrected_velocity(u_i, u_i_m)
        } else {
            u_i
        }
    }

    /// The velocities induced at a single point by the free panels, per line element, including the
    /// symmetry condition. The result is written to `row`, which has one value per line element.
    fn free_wake_per_line_element_at_point(
        &self,
        point: SpatialVector,
        row: &mut [SpatialVector],
        buffers: &mut PointBuffers,
    ) {
        let symmetry_condition = self.potential_theory_settings.symmetry_condition;

        row.fill(SpatialVector::default());

        self.add_induced_velocities_at_point(
            point, 1, &mut buffers.near_panels, |span_index, velocity| row[span_index] += velocity
        );

        // The symmetry correction is linear, so it can be applied to the sums for each line element
        // rather than to the velocity from each panel
        if let Some(point_mirrored) = symmetry_condition.mirrored_point(point) {
            let mirrored_row = &mut buffers.mirrored_row;

            mirrored_row.clear();
            mirrored_row.resize(row.len(), SpatialVector::default());

            self.add_induced_velocities_at_point(
                point_mirrored,
                1,
                &mut buffers.near_panels,
                |span_index, velocity| mirrored_row[span_index] += velocity
            );

            for (value, &mirrored_value) in row.iter_mut().zip(mirrored_row.iter()) {
                *value = symmetry_condition.corrected_velocity(*value, mirrored_value);
            }
        }
    }

    #[inline(always)]
    /// Computes the velocity induced at the point by each panel from the given streamwise row and
    /// downstream, multiplied with the strength of the panel, and passes it to `add` together with
    /// the span index of the panel. The symmetry condition is not included.
    ///
    /// All panels are first visited with only the point doublet data, which is stored contiguously
    /// and is enough for most panels. The panels that are too close to the point for the far-field
    /// model are collected in `near_panels`, and their velocity is computed from the full panel
    /// afterwards. Panels with zero strength are skipped.
    fn add_induced_velocities_at_point<F: FnMut(usize, SpatialVector)>(
        &self,
        point: SpatialVector,
        first_stream_index: usize,
        near_panels: &mut Vec<usize>,
        mut add: F,
    ) {
        let nr_cols = self.indices.nr_panels_along_span;
        let nr_panels = self.strengths.len();

        near_panels.clear();

        for row_start in (first_stream_index * nr_cols..nr_panels).step_by(nr_cols) {
            let row_end = row_start + nr_cols;

            let point_doublets = &self.panels_as_point_doublets[row_start..row_end];
            let strengths = &self.strengths[row_start..row_end];

            for (span_index, (point_doublet, &strength)) in point_doublets.iter().zip(strengths).enumerate() {
                if strength != 0.0 {
                    match point_doublet.far_field_induced_velocity_with_unit_strength(point) {
                        Some(velocity) => add(span_index, strength * velocity),
                        None => near_panels.push(row_start + span_index),
                    }
                }
            }
        }

        for &panel_index in near_panels.iter() {
            add(
                panel_index % nr_cols,
                self.strengths[panel_index] *
                self.panels[panel_index].induced_velocity_as_vortex_lines_with_unit_strength(point)
            );
        }
    }

    #[inline(always)]
    /// Calculates the induced velocity from a single panel at the input point with unit strength
    pub fn unit_strength_induced_velocity_from_panel(
        &self,
        stream_index: usize,
        span_index: usize,
        point: SpatialVector,
    ) -> SpatialVector {
        let flat_index = self.indices.panel_index(stream_index, span_index);

        self.unit_strength_induced_velocity_from_panel_flat_index(flat_index, point)
    }

    #[inline(always)]
    /// Calculates the induced velocity from a single panel at the input point with unit strength
    pub fn unit_strength_induced_velocity_from_panel_flat_index(
        &self,
        panel_index: usize,
        point: SpatialVector,
    ) -> SpatialVector {
        let u_i = self.panels[panel_index].induced_velocity_with_unit_strength(point);

        let point_mirrored = self.potential_theory_settings.symmetry_condition.mirrored_point(point);

        if let Some(point_mirrored) = point_mirrored {
            let u_i_m = self.panels[panel_index].induced_velocity_with_unit_strength(point_mirrored);

            self.potential_theory_settings.symmetry_condition.corrected_velocity(u_i, u_i_m)
        } else {
            u_i
        }
    }
}
