// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests that the induced velocities from many panels at many points are the same as the direct sum
//! of the velocity from each panel, computed with
//! [`unit_strength_induced_velocity_from_panel_flat_index`](DynamicWake::unit_strength_induced_velocity_from_panel_flat_index).
//! Only the order of the summation may differ, so the tolerance is close to the round-off error.

use crate::lifting_line::prelude::*;
use crate::lifting_line::wake::dynamic_wake::DynamicWake;
use crate::lifting_line::wake::dynamic_wake::builder::DynamicWakeBuilder;
use crate::lifting_line::wake::dynamic_wake::induced_velocity_calc::PointBuffers;
use crate::common_utils::frames::World;

use stormath::frame::{FramePoint, FrameVector};
use stormath::matrix::Matrix;
use stormath::type_aliases::Float;

use crate::test_utils::tolerance;

/// Two wings, with a wake where the induced velocities move the wake points, so that the wake is
/// not a flat sheet. The wings are close to the symmetry planes at y = 0 and z = 0, so that the
/// mirrored points are also close to some of the panels.
///
/// The panels are processed in chunks in the induced velocity calculations, so the number of
/// sections per wing is varied, to test both the case where the number of panels is a multiple of
/// the chunk size, and the case where there is a remainder.
fn wake_and_ctrl_points(
    symmetry_condition: SymmetryCondition,
    nr_sections: usize,
) -> (DynamicWake, Vec<SpatialVector>) {
    let mut line_force_model_builder = LineForceModelBuilder::new(nr_sections);

    for (x, y) in [(0.0, 0.5), (3.0, 2.0)] {
        line_force_model_builder.add_wing(WingBuilder {
            section_points: vec![
                SpatialVector::from([x, y, 0.3]),
                SpatialVector::from([x, y, 4.0]),
            ],
            chord_vectors: vec![SpatialVector::from([1.0, 0.0, 0.0]); 2],
            ..Default::default()
        });
    }

    let line_force_model = line_force_model_builder.build().unwrap();

    let mut wake = DynamicWakeBuilder {
        nr_panels_per_line_element: 15,
        ratio_of_wake_affected_by_induced_velocities: 1.0,
        symmetry_condition,
        ..Default::default()
    }.build(&line_force_model).unwrap();

    let freestream = SpatialVector::from([3.0, 0.5, 0.0]);
    let ctrl_points_freestream = vec![
        FrameVector::<World>::from_raw(freestream);
        line_force_model.nr_span_lines()
    ];

    // A varying circulation, so that each panel has a different strength
    let circulation_strength: Vec<Float> = (0..line_force_model.nr_span_lines())
        .map(|i| 1.0 + 0.3 * (i as Float).sin())
        .collect();

    let motion = AppliedMotion::at_rest(
        line_force_model.pose,
        line_force_model.rotation_type,
        Default::default(),
        line_force_model.nr_wings(),
    );

    for _ in 0..20 {
        wake.set_freestream_velocity_at_points(&vec![freestream; wake.points.len()]);
        wake.update_before_solving(0.2, &line_force_model, &ctrl_points_freestream, &motion);
        wake.update_after_solving(&circulation_strength);
    }

    let ctrl_points = FramePoint::slice_as_raw(&line_force_model.world_geometry.ctrl_points).to_vec();

    (wake, ctrl_points)
}

/// The velocity at the point from each panel, multiplied with the strength, as a matrix with one
/// row per stream index and one column per span index
fn velocity_from_each_panel(wake: &DynamicWake, point: SpatialVector) -> Vec<SpatialVector> {
    (0..wake.strengths.len()).map(|panel_index| {
        wake.strengths[panel_index] *
        wake.unit_strength_induced_velocity_from_panel_flat_index(panel_index, point)
    }).collect()
}

/// The tolerance for a sum of the given terms, based on the round-off error of the terms
fn sum_tolerance(terms: &[SpatialVector]) -> Float {
    let sum_of_lengths: Float = terms.iter().map(|term| term.length()).sum();

    tolerance(1e-12, 1e-5) * sum_of_lengths.max(1e-12)
}

fn check_wake(symmetry_condition: SymmetryCondition) {
    // 2 x 8 line elements and 240 panels, which are multiples of the chunk size, and 2 x 7 line
    // elements and 210 panels, which are not
    for nr_sections in [8, 7] {
        check_wake_with_sections(symmetry_condition, nr_sections);
    }
}

fn check_wake_with_sections(symmetry_condition: SymmetryCondition, nr_sections: usize) {
    let (wake, ctrl_points) = wake_and_ctrl_points(symmetry_condition, nr_sections);

    let nr_cols = wake.indices.nr_panels_along_span;

    let points: Vec<SpatialVector> = wake.points.iter().chain(&ctrl_points).copied().collect();

    // The total from all panels
    let total = wake.induced_velocities(&points);

    // The free panels, per line element
    let mut per_line_element = Matrix::new_default([points.len(), nr_cols]);
    wake.induced_velocities_from_free_wake_per_line_element(&points, &mut per_line_element);

    let mut nr_near_pairs = 0;

    for (point_index, &point) in points.iter().enumerate() {
        let terms = velocity_from_each_panel(&wake, point);

        nr_near_pairs += (0..wake.strengths.len()).filter(|&panel_index| {
            wake.panels_as_point_doublets.necessary_with_full_vortex_line_computation(panel_index, point)
        }).count();

        let reference_total: SpatialVector = terms.iter().copied().sum();

        let error = (total[point_index] - reference_total).length();

        assert!(
            error <= sum_tolerance(&terms),
            "{symmetry_condition:?}, point {point_index}: total {:?} vs reference {:?}",
            total[point_index], reference_total
        );

        for span_index in 0..nr_cols {
            let column_terms: Vec<SpatialVector> = terms.iter()
                .enumerate()
                .skip(nr_cols)
                .filter(|(panel_index, _)| panel_index % nr_cols == span_index)
                .map(|(_, &term)| term)
                .collect();

            let reference: SpatialVector = column_terms.iter().copied().sum();
            let value = per_line_element[[point_index, span_index]];

            assert!(
                (value - reference).length() <= sum_tolerance(&column_terms),
                "{symmetry_condition:?}, point {point_index}, span index {span_index}: {:?} vs \
                reference {:?}",
                value, reference
            );
        }
    }

    // The test must cover both the far field and the full panel computation
    let nr_pairs = points.len() * wake.strengths.len();

    assert!(
        nr_near_pairs > 0 && nr_near_pairs < nr_pairs,
        "{symmetry_condition:?}: {nr_near_pairs} of {nr_pairs} point-panel pairs are near"
    );
}

#[test]
fn induced_velocity_sums_without_symmetry() {
    check_wake(SymmetryCondition::NoSymmetry);
}

#[test]
fn induced_velocity_sums_with_symmetry() {
    check_wake(SymmetryCondition::X);
    check_wake(SymmetryCondition::Y);
    check_wake(SymmetryCondition::Z);
}

#[test]
/// A tilted plane, which does not go through the origin, below the wings
fn induced_velocity_sums_with_general_symmetry_plane() {
    check_wake(SymmetryCondition::Plane {
        point: SpatialVector::new(0.5, -0.3, 0.1),
        normal: SpatialVector::new(0.1, -0.05, 1.0),
        frame: SymmetryPlaneFrame::World,
    });
}

#[test]
/// The kernels are compiled both for the default target and with AVX2 and FMA instructions, which
/// are used when the CPU supports them. The results must be the same, bit for bit, as the order of
/// the operations is the same in both versions. On CPUs without AVX2 and FMA, both calls use the
/// default version, and the test is trivially true.
fn simd_versions_give_identical_results() {
    for nr_sections in [8, 7] {
        let (wake, ctrl_points) = wake_and_ctrl_points(SymmetryCondition::NoSymmetry, nr_sections);

        let points: Vec<SpatialVector> = wake.points.iter().chain(&ctrl_points).copied().collect();

        let mut buffers = PointBuffers::default();

        for &point in &points {
            // Dispatched, i.e., with AVX2 and FMA if available
            let total_dispatched = wake.total_induced_velocity_without_symmetry(point, &mut buffers);

            wake.free_wake_per_line_element_without_symmetry(point, &mut buffers);
            let per_line_element_dispatched = buffers.per_line_element.clone();

            // The kernel compiled for the default target
            let total_default = wake.total_induced_velocity_kernel(point, &mut buffers);

            wake.free_wake_per_line_element_kernel(point, &mut buffers);
            let per_line_element_default = buffers.per_line_element.clone();

            assert_eq!(total_dispatched, total_default, "Point {point:?}");
            assert_eq!(per_line_element_dispatched, per_line_element_default, "Point {point:?}");
        }
    }
}
