// Copyright (C) 2024, NTNU 
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use stormath::spatial_vector::{
    SpatialVector,
    geometry_functions,
};
use stormath::rotation::{Quaternion, RotationType};

use stormath::type_aliases::Float;

use super::super::panel::{PanelEdges, PointDoubletArrays};

#[test]
/// Tests that checks that the near and far field calculations are similar for a panel with unit 
/// strength.
fn compare_near_and_far_field() {
    // Set up a panel in a local coordinate system
    let panel_points_0 = [
        SpatialVector::from([0.0, 0.0, 0.0]),
        SpatialVector::from([1.0, 0.0, 0.0]),
        SpatialVector::from([1.0, 1.0, 0.0]),
        SpatialVector::from([0.0, 1.0, 0.0]),
    ];

    // Set a control point in the local coordinate system
    let ctrl_point_0 = SpatialVector::new(5.0, 2.0, 1.0);

    // Add some rotation to test a "arbitrary" oriented panel (the angles should not matter)
    let rotation = SpatialVector::new(
        Float::to_radians(45.0),
        Float::to_radians(-10.0),
        0.0,
    );

    let quaternion = Quaternion::from_euler_angles(rotation, RotationType::XYZ);

    let panel_points = panel_points_0.map(|point| quaternion.rotate_vector(point));

    let ctrl_point = quaternion.rotate_vector(ctrl_point_0);

    let panel_area = geometry_functions::area_of_quadrilateral(&panel_points);

    let edges = PanelEdges::new(panel_points);

    let mut point_doublet = PointDoubletArrays::new(1);
    point_doublet.set(0, panel_points, 3.0, 0.1);

    assert!(panel_area - 1.0 < 1e-10);

    // Compare velocity calculations
    let ctrl_point_array = [ctrl_point[0], ctrl_point[1], ctrl_point[2]];

    assert!(!point_doublet.necessary_with_full_vortex_line_computation(0, ctrl_point));

    let u_i_near = SpatialVector::from(
        edges.induced_velocity_with_unit_strength(ctrl_point_array, 0.1)
    );
    let u_i_far = SpatialVector::from(
        point_doublet.far_field_velocity_or_near(0, ctrl_point_array, 1.0).0
    );

    let difference = (u_i_near - u_i_far).length();

    dbg!(u_i_near);
    dbg!(u_i_far);
    dbg!(panel_area);

    let relative_error = difference / u_i_near.length();

    dbg!(relative_error);

    assert!(relative_error < 0.02);
}
#[test]
/// Tests that the velocity from the edges of a panel, where the four edges are computed together,
/// is the same as the sum of the velocities of the four edges computed one at the time as separate
/// vortex lines.
fn panel_edges_equal_separate_vortex_lines() {
    use super::super::vortex_line::VortexLine;

    let panel_points = [
        SpatialVector::from([0.0, 0.0, 0.0]),
        SpatialVector::from([1.2, 0.1, 0.0]),
        SpatialVector::from([1.3, 0.9, 0.2]),
        SpatialVector::from([-0.1, 1.0, 0.1]),
    ];

    let ctrl_points = [
        SpatialVector::from([0.5, 0.5, 0.0]),
        SpatialVector::from([0.6, 0.4, 0.3]),
        SpatialVector::from([0.0, 0.0, 0.0]),
        SpatialVector::from([0.6, 0.05, 0.0]),
        SpatialVector::from([-0.5, 2.0, -0.4]),
        SpatialVector::from([3.0, -1.0, 2.0]),
    ];

    for viscous_core_length in [0.0, 0.01, 0.1, 1.0] {
        let edges = PanelEdges::new(panel_points);

        for &ctrl_point in &ctrl_points {
            let velocity = edges.induced_velocity_with_unit_strength(
                [ctrl_point[0], ctrl_point[1], ctrl_point[2]],
                viscous_core_length
            );

            let reference: SpatialVector = (0..4).map(|i| {
                VortexLine::new([panel_points[i], panel_points[(i + 1) % 4]])
                    .induced_velocity_from_line_with_unit_strength(ctrl_point, viscous_core_length)
            }).sum();

            for i in 0..3 {
                let tolerance = 1e-14 * reference.length().max(1.0);

                assert!(
                    (velocity[i] - reference[i]).abs() <= tolerance,
                    "Core length {}, point {:?}: {:?} vs {:?}",
                    viscous_core_length, ctrl_point, velocity, reference
                );
            }
        }
    }
}
