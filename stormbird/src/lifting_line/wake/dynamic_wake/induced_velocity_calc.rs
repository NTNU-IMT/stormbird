// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use super::*;

use stormath::matrix::Matrix;

use crate::lifting_line::singularity_elements::panel::{PointDoubletArrays, far_field_velocity_or_near};

#[cfg(feature = "parallel")]
use rayon::prelude::*;

/// The number of panels that are processed together in the far-field loops. The loop over the
/// lanes has a fixed length, so that the compiler can unroll and vectorize it. Eight lanes fill two
/// AVX2 registers, or four SSE2 registers, with double precision values, which also gives the CPU
/// several independent chains of operations to execute at the same time.
const LANES: usize = 8;

/// Buffers that are reused for every point that the induced velocities are computed at, to avoid
/// allocations in the loop over the points. In parallel, each thread has its own.
#[derive(Default)]
pub(super) struct PointBuffers {
    /// Ranges of flat panel indices that contain at least one panel that must be computed as a full
    /// panel, as it is too close to the point for the far-field model
    pub(super) near_chunks: Vec<Range<usize>>,
    /// The x, y and z components of the velocity at the point, per line element
    pub(super) per_line_element: [Vec<Float>; 3],
}

#[inline(always)]
/// The far-field velocities, multiplied with the strength, from the [`LANES`] panels starting at
/// the flat index `start`, as one array per component, and whether any of the panels must be
/// computed as a full panel. See
/// [`far_field_velocity_or_near`](crate::lifting_line::singularity_elements::panel::far_field_velocity_or_near).
///
/// The arrays are sliced to the length of the chunk before the loop over the lanes, so that there
/// are no bounds checks, and no branches, in the loop.
fn far_field_chunk(
    point_doublets: &PointDoubletArrays,
    strengths: &[Float],
    start: usize,
    point: [Float; 3],
) -> ([[Float; LANES]; 3], bool) {
    let range = start..start + LANES;

    let chunk = |values: &[Float]| -> [Float; LANES] {
        values[range.clone()].try_into().unwrap()
    };

    let center = [
        chunk(&point_doublets.center[0]),
        chunk(&point_doublets.center[1]),
        chunk(&point_doublets.center[2]),
    ];
    let normal = [
        chunk(&point_doublets.normal[0]),
        chunk(&point_doublets.normal[1]),
        chunk(&point_doublets.normal[2]),
    ];
    let far_field_length_squared = chunk(&point_doublets.far_field_length_squared);
    let area_term = chunk(&point_doublets.area_term);
    let strengths = chunk(strengths);

    let mut velocity = [[0.0; LANES]; 3];
    let mut any_near = false;

    for lane in 0..LANES {
        let (lane_velocity, near) = far_field_velocity_or_near(
            point,
            [center[0][lane], center[1][lane], center[2][lane]],
            [normal[0][lane], normal[1][lane], normal[2][lane]],
            far_field_length_squared[lane],
            area_term[lane],
            strengths[lane],
        );

        for i in 0..3 {
            velocity[i][lane] = lane_velocity[i];
        }

        any_near |= near;
    }

    (velocity, any_near)
}

#[cfg(target_arch = "x86_64")]
#[inline]
/// Returns true if the CPU supports AVX2 and FMA instructions, in which case the far-field loops
/// use a version of the kernels compiled for them. The result of the check is cached by the
/// standard library, so the check is cheap.
///
/// The results are the same, bit for bit, with and without these instructions: the order of the
/// summation is given by the code, and not by the width of the SIMD registers, and floating point
/// multiplications and additions are never fused automatically in Rust.
fn avx2_and_fma_are_available() -> bool {
    is_x86_feature_detected!("avx2") && is_x86_feature_detected!("fma")
}

#[inline(always)]
fn to_array(vector: SpatialVector) -> [Float; 3] {
    [vector[0], vector[1], vector[2]]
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
/// in the outer loop, which is the loop that is parallelized. For each point, the panels are visited
/// in two passes:
/// 1. All panels are visited with only the far-field data in
///    [`panels_as_point_doublets`](DynamicWake::panels_as_point_doublets), in chunks of `LANES`
///    panels. The loop over a chunk has no branches, so that it can be vectorized: the far-field
///    velocity is computed for all panels, and replaced with zero for the panels that are too close
///    to the point. The chunks that contain such panels are stored.
/// 2. The panels in the stored chunks that are too close to the point are computed from the
///    vortex lines along their edges, in [`panels_as_edges`](DynamicWake::panels_as_edges).
///
/// The result is the same as summing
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
        let induced_velocity = |buffers: &mut PointBuffers, point: &SpatialVector| {
            self.total_induced_velocity_at_point(*point, buffers)
        };

        #[cfg(feature = "parallel")]
        let result = points.par_iter().map_init(PointBuffers::default, induced_velocity).collect();

        #[cfg(not(feature = "parallel"))]
        let result = {
            let mut buffers = PointBuffers::default();

            points.iter().map(|point| induced_velocity(&mut buffers, point)).collect()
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
        buffers: &mut PointBuffers,
    ) -> SpatialVector {
        // The symmetry correction is linear, so it can be applied to the sums rather than to the
        // velocity from each panel
        let u_i = self.total_induced_velocity_without_symmetry(point, buffers);

        if let Some(plane) = self.symmetry.plane() {
            let u_i_m = self.total_induced_velocity_without_symmetry(plane.mirrored_point(point), buffers);

            plane.corrected_velocity(u_i, u_i_m)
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
        self.free_wake_per_line_element_without_symmetry(point, buffers);

        let [u_x, u_y, u_z] = &buffers.per_line_element;

        for (span_index, value) in row.iter_mut().enumerate() {
            *value = SpatialVector::new(u_x[span_index], u_y[span_index], u_z[span_index]);
        }

        // The symmetry correction is linear, so it can be applied to the sums for each line element
        // rather than to the velocity from each panel
        if let Some(plane) = self.symmetry.plane() {
            self.free_wake_per_line_element_without_symmetry(plane.mirrored_point(point), buffers);

            let [u_x, u_y, u_z] = &buffers.per_line_element;

            for (span_index, value) in row.iter_mut().enumerate() {
                let mirrored_value = SpatialVector::new(
                    u_x[span_index], u_y[span_index], u_z[span_index]
                );

                *value = plane.corrected_velocity(*value, mirrored_value);
            }
        }
    }

    /// The total velocity induced at the point by all panels, without the symmetry condition,
    /// using AVX2 and FMA instructions if the CPU supports them. See
    /// [`total_induced_velocity_kernel`](Self::total_induced_velocity_kernel).
    pub(super) fn total_induced_velocity_without_symmetry(
        &self,
        point: SpatialVector,
        buffers: &mut PointBuffers,
    ) -> SpatialVector {
        #[cfg(target_arch = "x86_64")]
        if avx2_and_fma_are_available() {
            // SAFETY: the CPU supports the target features of the function, as checked above
            return unsafe { self.total_induced_velocity_avx2(point, buffers) };
        }

        self.total_induced_velocity_kernel(point, buffers)
    }

    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2,fma")]
    /// The same as [`total_induced_velocity_kernel`](Self::total_induced_velocity_kernel), compiled
    /// with AVX2 and FMA instructions.
    ///
    /// # Safety
    /// The CPU must support AVX2 and FMA.
    unsafe fn total_induced_velocity_avx2(
        &self,
        point: SpatialVector,
        buffers: &mut PointBuffers,
    ) -> SpatialVector {
        self.total_induced_velocity_kernel(point, buffers)
    }

    #[inline(always)]
    /// The total velocity induced at the point by all panels, without the symmetry condition.
    ///
    /// The far-field velocities are summed in [`LANES`] separate partial sums, one for each lane,
    /// which are added together at the end. This allows the compiler to vectorize the sum.
    ///
    /// Always inlined, so that it is compiled with the target features of the function it is
    /// called from.
    pub(super) fn total_induced_velocity_kernel(
        &self,
        point: SpatialVector,
        buffers: &mut PointBuffers,
    ) -> SpatialVector {
        let point_array = to_array(point);
        let point_doublets = &self.panels_as_point_doublets;
        let near_chunks = &mut buffers.near_chunks;

        let nr_panels = self.strengths.len();
        let nr_full_chunks = nr_panels / LANES;

        near_chunks.clear();

        let mut partial_sums = [[0.0; LANES]; 3];

        for chunk_index in 0..nr_full_chunks {
            let start = chunk_index * LANES;

            let (velocity, any_near) = far_field_chunk(
                point_doublets, &self.strengths, start, point_array
            );

            for i in 0..3 {
                for lane in 0..LANES {
                    partial_sums[i][lane] += velocity[i][lane];
                }
            }

            if any_near {
                near_chunks.push(start..start + LANES);
            }
        }

        let remainder = nr_full_chunks * LANES..nr_panels;
        let mut remainder_has_near = false;

        for (lane, panel_index) in remainder.clone().enumerate() {
            let (velocity, near) = point_doublets.far_field_velocity_or_near(
                panel_index, point_array, self.strengths[panel_index]
            );

            for i in 0..3 {
                partial_sums[i][lane] += velocity[i];
            }

            remainder_has_near |= near;
        }

        if remainder_has_near {
            near_chunks.push(remainder);
        }

        let mut u_i = SpatialVector::new(
            partial_sums[0].iter().sum(),
            partial_sums[1].iter().sum(),
            partial_sums[2].iter().sum(),
        );

        self.for_each_near_panel(point, near_chunks, |_, velocity| u_i += velocity);

        u_i
    }

    /// The velocity induced at the point by the free panels, i.e., all rows except the first,
    /// separately for each line element, without the symmetry condition. The result is written to
    /// `buffers.per_line_element`.
    ///
    /// Each line element has its own sum, so the far-field loop is vectorized across the line
    /// elements of a row, without any change to the order of the summation.
    ///
    /// Uses AVX2 and FMA instructions if the CPU supports them. See
    /// [`free_wake_per_line_element_kernel`](Self::free_wake_per_line_element_kernel).
    pub(super) fn free_wake_per_line_element_without_symmetry(
        &self,
        point: SpatialVector,
        buffers: &mut PointBuffers,
    ) {
        #[cfg(target_arch = "x86_64")]
        if avx2_and_fma_are_available() {
            // SAFETY: the CPU supports the target features of the function, as checked above
            return unsafe { self.free_wake_per_line_element_avx2(point, buffers) };
        }

        self.free_wake_per_line_element_kernel(point, buffers)
    }

    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2,fma")]
    /// The same as
    /// [`free_wake_per_line_element_kernel`](Self::free_wake_per_line_element_kernel), compiled
    /// with AVX2 and FMA instructions.
    ///
    /// # Safety
    /// The CPU must support AVX2 and FMA.
    unsafe fn free_wake_per_line_element_avx2(
        &self,
        point: SpatialVector,
        buffers: &mut PointBuffers,
    ) {
        self.free_wake_per_line_element_kernel(point, buffers)
    }

    #[inline(always)]
    /// The kernel of
    /// [`free_wake_per_line_element_without_symmetry`](Self::free_wake_per_line_element_without_symmetry).
    /// Always inlined, so that it is compiled with the target features of the function it is
    /// called from.
    pub(super) fn free_wake_per_line_element_kernel(
        &self,
        point: SpatialVector,
        buffers: &mut PointBuffers,
    ) {
        let point_array = to_array(point);
        let point_doublets = &self.panels_as_point_doublets;

        let nr_cols = self.indices.nr_panels_along_span;
        let nr_panels = self.strengths.len();
        let nr_full_chunks = nr_cols / LANES;

        let PointBuffers { near_chunks, per_line_element } = buffers;

        near_chunks.clear();

        for values in per_line_element.iter_mut() {
            values.clear();
            values.resize(nr_cols, 0.0);
        }

        for row_start in (nr_cols..nr_panels).step_by(nr_cols) {
            for chunk_index in 0..nr_full_chunks {
                let first_col = chunk_index * LANES;
                let start = row_start + first_col;

                let (velocity, any_near) = far_field_chunk(
                    point_doublets, &self.strengths, start, point_array
                );

                for i in 0..3 {
                    let sums: &mut [Float; LANES] = (&mut per_line_element[i][first_col..first_col + LANES])
                        .try_into()
                        .unwrap();

                    for lane in 0..LANES {
                        sums[lane] += velocity[i][lane];
                    }
                }

                if any_near {
                    near_chunks.push(start..start + LANES);
                }
            }

            let remainder = row_start + nr_full_chunks * LANES..row_start + nr_cols;
            let mut remainder_has_near = false;

            for panel_index in remainder.clone() {
                let (velocity, near) = point_doublets.far_field_velocity_or_near(
                    panel_index, point_array, self.strengths[panel_index]
                );

                let span_index = panel_index - row_start;

                for i in 0..3 {
                    per_line_element[i][span_index] += velocity[i];
                }

                remainder_has_near |= near;
            }

            if remainder_has_near {
                near_chunks.push(remainder);
            }
        }

        self.for_each_near_panel(point, near_chunks, |panel_index, velocity| {
            let span_index = panel_index % nr_cols;

            for i in 0..3 {
                per_line_element[i][span_index] += velocity[i];
            }
        });
    }

    /// Computes the velocity, multiplied with the strength, from each panel in the given chunks
    /// that must be computed as a full panel, and passes it to `add` together with the flat index
    /// of the panel. The panels are found with the same test as in the far-field loop.
    ///
    /// Always inlined, so that it is compiled with the target features of the kernel it is called
    /// from.
    #[inline(always)]
    fn for_each_near_panel<F: FnMut(usize, SpatialVector)>(
        &self,
        point: SpatialVector,
        near_chunks: &[Range<usize>],
        mut add: F,
    ) {
        let point_array = to_array(point);

        for chunk in near_chunks {
            for panel_index in chunk.clone() {
                let strength = self.strengths[panel_index];

                let (_, near) = self.panels_as_point_doublets.far_field_velocity_or_near(
                    panel_index, point_array, strength
                );

                if near {
                    let velocity = self.panels_as_edges[panel_index].induced_velocity_with_unit_strength(
                        point_array,
                        self.panels_viscous_core_length[panel_index]
                    );

                    add(panel_index, strength * SpatialVector::from(velocity));
                }
            }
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
        self.unit_strength_induced_velocity_from_panel_with_mirrored_point(
            panel_index,
            point,
            self.symmetry.mirrored_point(point)
        )
    }

    #[inline(always)]
    /// The same as
    /// [`unit_strength_induced_velocity_from_panel_flat_index`](Self::unit_strength_induced_velocity_from_panel_flat_index),
    /// with the mirrored point from [`WakeSymmetry::mirrored_point`] given, so that it can be
    /// reused for many panels.
    pub fn unit_strength_induced_velocity_from_panel_with_mirrored_point(
        &self,
        panel_index: usize,
        point: SpatialVector,
        point_mirrored: SpatialVector,
    ) -> SpatialVector {
        let u_i = self.unit_strength_induced_velocity_without_symmetry(panel_index, point);

        if let Some(plane) = self.symmetry.plane() {
            let u_i_m = self.unit_strength_induced_velocity_without_symmetry(panel_index, point_mirrored);

            plane.corrected_velocity(u_i, u_i_m)
        } else {
            u_i
        }
    }

    #[inline(always)]
    /// The velocity induced by a single panel with unit strength at the point, without the
    /// symmetry condition. The far-field model is used if the point is far enough from the panel,
    /// and the full panel otherwise, with the same test as in the loops over many panels.
    fn unit_strength_induced_velocity_without_symmetry(
        &self,
        panel_index: usize,
        point: SpatialVector,
    ) -> SpatialVector {
        let point_array = to_array(point);

        // The test is done first, so that only one of the two models is computed
        let velocity = if self.panels_as_point_doublets.necessary_with_full_vortex_line_computation(
            panel_index, point
        ) {
            self.panels_as_edges[panel_index].induced_velocity_with_unit_strength(
                point_array,
                self.panels_viscous_core_length[panel_index]
            )
        } else {
            self.panels_as_point_doublets.far_field_velocity_or_near(
                panel_index, point_array, 1.0
            ).0
        };

        SpatialVector::from(velocity)
    }
}
