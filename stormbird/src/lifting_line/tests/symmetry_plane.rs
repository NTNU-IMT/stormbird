// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of general symmetry planes in the wakes: no flow through a tilted plane that does not go
//! through the origin, for all the ways the induced velocities are calculated, and the same results
//! for the planes normal to the axes given as a general plane.

use stormath::frame::{FramePoint, FrameVector};
use stormath::matrix::Matrix;
use stormath::type_aliases::Float;

use crate::lifting_line::prelude::*;
use crate::lifting_line::wake::dynamic_wake::DynamicWake;
use crate::lifting_line::wake::dynamic_wake::builder::DynamicWakeBuilder;
use crate::lifting_line::wake::quasi_steady_wake::QuasiSteadyWake;
use crate::lifting_line::wake::settings::QuasiSteadyWakeSettings;
use crate::lifting_line::simulation_builder::{
    SimulationBuilder,
    SimulationSettings,
    QuasiSteadySettings,
    DynamicSettings,
};
use crate::common_utils::frames::World;
use crate::common_utils::simulation_mode::{Dynamic, Steady};

use crate::test_utils::tolerance;

use super::test_setup::RectangularWing;

/// A tilted plane below the wings, which does not go through the origin
fn tilted_plane_condition() -> SymmetryCondition {
    SymmetryCondition::Plane {
        point: SpatialVector::new(0.5, -0.3, 0.2),
        normal: SpatialVector::new(0.15, -0.1, 1.0),
        frame: SymmetryPlaneFrame::World,
    }
}

/// Two wings above the tilted plane, starting close to it, so that the mirrored points are also
/// close to some of the panels
fn line_force_model() -> LineForceModel {
    let mut line_force_model_builder = LineForceModelBuilder::new(6);

    for (x, y) in [(0.0, 0.5), (3.0, 2.0)] {
        line_force_model_builder.add_wing(WingBuilder {
            section_points: vec![
                SpatialVector::from([x, y, 0.8]),
                SpatialVector::from([x, y, 4.0]),
            ],
            chord_vectors: vec![SpatialVector::from([1.0, 0.0, 0.0]); 2],
            ..Default::default()
        });
    }

    line_force_model_builder.build().unwrap()
}

/// A varying circulation, so that each line element has a different strength
fn circulation_strength(nr_span_lines: usize) -> Vec<Float> {
    (0..nr_span_lines).map(|i| 1.0 + 0.3 * (i as Float).sin()).collect()
}

const FREESTREAM: [Float; 3] = [3.0, 0.5, 0.0];

/// A dynamic wake with the symmetry condition, where the wake points are moved by the induced
/// velocities, so that the wake is not a flat sheet
fn dynamic_wake(symmetry_condition: SymmetryCondition) -> (DynamicWake, LineForceModel) {
    let line_force_model = line_force_model();

    let mut wake = DynamicWakeBuilder {
        nr_panels_per_line_element: 15,
        ratio_of_wake_affected_by_induced_velocities: 1.0,
        symmetry_condition,
        ..Default::default()
    }.build(&line_force_model).unwrap();

    let freestream = SpatialVector::from(FREESTREAM);
    let ctrl_points_freestream = vec![
        FrameVector::<World>::from_raw(freestream);
        line_force_model.nr_span_lines()
    ];

    let circulation_strength = circulation_strength(line_force_model.nr_span_lines());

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

    (wake, line_force_model)
}

/// Points on the plane, below the wings and the wake
fn points_on_plane(plane: &SymmetryPlane) -> Vec<SpatialVector> {
    let mut points = Vec::new();

    for i in 0..12 {
        for j in 0..7 {
            let point = SpatialVector::new(-1.0 + 1.0 * i as Float, -1.0 + 0.7 * j as Float, 0.0);

            points.push(point - plane.normal() * plane.signed_distance(point));
        }
    }

    points
}

/// Checks that the velocities have no component along the normal, relative to the largest
/// velocity, and that the velocities are not all zero, so that the test is not trivially true
fn assert_no_normal_velocity(velocities: &[SpatialVector], normal: SpatialVector, label: &str) {
    let largest = velocities.iter().map(|velocity| velocity.length()).fold(0.0, Float::max);

    assert!(largest > 1e-6, "{label}: all velocities are zero");

    for velocity in velocities {
        let normal_velocity = velocity.dot(normal).abs();

        assert!(
            normal_velocity <= tolerance(1e-10, 2e-5) * largest,
            "{label}: normal velocity {normal_velocity} vs largest velocity {largest}"
        );
    }
}

#[test]
/// The dynamic wake gives no flow through a tilted plane, with the total velocity, the velocity
/// per line element from the free wake and the velocity from each panel
fn dynamic_wake_gives_no_flow_through_a_tilted_plane() {
    let (wake, _) = dynamic_wake(tilted_plane_condition());

    let plane = *wake.symmetry.plane().unwrap();
    let points = points_on_plane(&plane);

    // The wake must be on one side of the plane, for the test to be meaningful
    for &point in &wake.points {
        assert!(plane.signed_distance(point) > 0.0, "Wake point {point:?} is below the plane");
    }

    assert_no_normal_velocity(&wake.induced_velocities(&points), plane.normal(), "total");

    let nr_cols = wake.indices.nr_panels_along_span;
    let mut per_line_element = Matrix::new_default([points.len(), nr_cols]);
    wake.induced_velocities_from_free_wake_per_line_element(&points, &mut per_line_element);

    assert_no_normal_velocity(&per_line_element.data, plane.normal(), "per line element");

    for panel_index in [0, 3, nr_cols + 2, wake.strengths.len() - 1] {
        let velocities: Vec<SpatialVector> = points.iter()
            .map(|&point| wake.unit_strength_induced_velocity_from_panel_flat_index(panel_index, point))
            .collect();

        assert_no_normal_velocity(&velocities, plane.normal(), &format!("panel {panel_index}"));
    }
}

#[test]
/// The quasi-steady wake gives no flow through a tilted plane, both for the total velocity and the
/// velocity from each horseshoe vortex
fn quasi_steady_wake_gives_no_flow_through_a_tilted_plane() {
    let line_force_model = line_force_model();

    let mut wake = QuasiSteadyWake::new(
        QuasiSteadyWakeSettings {
            symmetry_condition: tilted_plane_condition(),
            ..Default::default()
        },
        &line_force_model.pose
    ).unwrap();

    let ctrl_points_freestream = vec![
        FrameVector::<World>::from_raw(SpatialVector::from(FREESTREAM));
        line_force_model.nr_span_lines()
    ];

    wake.update_geometry(&line_force_model, &ctrl_points_freestream);
    wake.update_strengths(&circulation_strength(line_force_model.nr_span_lines()));

    let plane = *wake.symmetry.plane().unwrap();

    // The wake is long, so the points are only checked close to the wings, where the trailing
    // vortices are still above the plane
    let points: Vec<SpatialVector> = points_on_plane(&plane).into_iter()
        .filter(|point| point[0] < 6.0)
        .collect();

    assert_no_normal_velocity(&wake.induced_velocities(&points), plane.normal(), "total");

    for vortex_index in 0..line_force_model.nr_span_lines() {
        let velocities: Vec<SpatialVector> = points.iter()
            .map(|&point| wake.unit_strength_induced_velocity(vortex_index, point))
            .collect();

        assert_no_normal_velocity(&velocities, plane.normal(), &format!("vortex {vortex_index}"));
    }
}

/// The plane at z = 0, given as a general plane
fn z_plane_as_general_plane() -> SymmetryCondition {
    SymmetryCondition::Plane {
        point: SpatialVector::new(0.0, 0.0, 0.0),
        normal: SpatialVector::new(0.0, 0.0, 1.0),
        frame: SymmetryPlaneFrame::World,
    }
}

fn rectangular_wing() -> LineForceModelBuilder {
    RectangularWing {
        angle_of_attack: Float::to_radians(5.0),
        nr_strips: 10,
        ..Default::default()
    }.build()
}

#[test]
/// The plane at z = 0 gives exactly the same results when it is given as a general plane
fn axis_plane_and_general_plane_give_identical_results() {
    let freestream = SpatialVector::from([1.2, 0.1, 0.0]);

    // Steady mode, quasi-steady wake
    let steady_forces = |symmetry_condition| {
        let mut sim = SimulationBuilder::new(
            rectangular_wing(),
            SimulationSettings::QuasiSteady(QuasiSteadySettings {
                wake: QuasiSteadyWakeSettings {
                    symmetry_condition,
                    ..Default::default()
                },
                ..Default::default()
            })
        ).build::<Steady>().unwrap();

        let nr_points = sim.get_freestream_velocity_points().len();

        sim.solve(&vec![freestream; nr_points], Default::default()).integrated_forces_sum()
    };

    assert_eq!(steady_forces(SymmetryCondition::Z), steady_forces(z_plane_as_general_plane()));

    // Dynamic mode, dynamic wake
    let dynamic_forces = |symmetry_condition| {
        let mut sim = SimulationBuilder::new(
            rectangular_wing(),
            SimulationSettings::Dynamic(DynamicSettings {
                wake: DynamicWakeBuilder {
                    symmetry_condition,
                    ratio_of_wake_affected_by_induced_velocities: 1.0,
                    nr_panels_per_line_element: 20,
                    ..Default::default()
                },
                ..Default::default()
            })
        ).build::<Dynamic>().unwrap();

        let nr_points = sim.get_freestream_velocity_points().len();

        let mut forces = Vec::new();

        for i in 0..5 {
            let result = sim.do_step(i as Float * 0.1, 0.1, &vec![freestream; nr_points]);

            forces.push(result.integrated_forces_sum());
        }

        forces
    };

    let forces_z = dynamic_forces(SymmetryCondition::Z);

    assert_eq!(forces_z, dynamic_forces(z_plane_as_general_plane()));

    // The symmetry plane must make a difference, for the test to be meaningful
    assert_ne!(forces_z, dynamic_forces(SymmetryCondition::NoSymmetry));
}

#[test]
/// The control points are above the plane, so the frozen wake of a simulation must give the same
/// velocity factors as the quasi-steady wake directly
fn frozen_wake_uses_the_general_plane() {
    let line_force_model = line_force_model();

    let mut wake = QuasiSteadyWake::new(
        QuasiSteadyWakeSettings {
            symmetry_condition: tilted_plane_condition(),
            ..Default::default()
        },
        &line_force_model.pose
    ).unwrap();

    let ctrl_points_freestream = vec![
        FrameVector::<World>::from_raw(SpatialVector::from(FREESTREAM));
        line_force_model.nr_span_lines()
    ];

    wake.update_geometry(&line_force_model, &ctrl_points_freestream);

    let ctrl_points = FramePoint::slice_as_raw(&line_force_model.world_geometry.ctrl_points);

    let mut frozen_wake = FrozenWake::initialize(line_force_model.wing_indices.clone());
    frozen_wake.update_from_quasi_steady_wake(ctrl_points, &wake);

    for (row_index, &ctrl_point) in ctrl_points.iter().enumerate() {
        for col_index in 0..line_force_model.nr_span_lines() {
            assert_eq!(
                frozen_wake.variable_velocity_factors[[row_index, col_index]],
                wake.unit_strength_induced_velocity(col_index, ctrl_point)
            );
        }
    }
}
