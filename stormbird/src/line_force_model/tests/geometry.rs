// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the body geometry, the world snapshot and the wing rotation axes.

use super::*;

use stormath::type_aliases::Float;
use stormath::frame::{FramePoint, FrameVector};
use stormath::spatial_vector::transformations::RotationType;

use crate::error::Error;
use crate::line_force_model::geometry::WingRotationAxis;
use crate::common_utils::frames::Pose;
use crate::lifting_line::simulation_builder::{
    SimulationBuilder,
    SimulationSettings,
    DynamicSettings,
};
use crate::test_utils::tolerance;

/// A straight vertical wing, a raked wing (straight but inclined, with a chord that is not normal
/// to the span) and a wing with a kink, in the same model
fn mixed_wings_builder() -> LineForceModelBuilder {
    let mut builder = LineForceModelBuilder::new(6);

    let foil = SectionModel::SingleElementFoil(Foil {
        cl_zero_angle: 0.3,
        ..Default::default()
    });

    builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::new(-20.0, 0.0, 5.0),
            SpatialVector::new(-20.0, 0.0, 35.0),
        ],
        chord_vectors: vec![SpatialVector::new(8.0, 0.0, 0.0); 2],
        section_model: foil.clone(),
        ..Default::default()
    });

    builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::new(0.0, 2.0, 5.0),
            SpatialVector::new(4.0, -1.0, 30.0),
        ],
        chord_vectors: vec![SpatialVector::new(7.0, 0.5, 0.0), SpatialVector::new(5.0, 0.3, 0.0)],
        section_model: foil.clone(),
        ..Default::default()
    });

    builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::new(20.0, 0.0, 5.0),
            SpatialVector::new(20.0, 0.0, 20.0),
            SpatialVector::new(23.0, 1.0, 32.0),
        ],
        chord_vectors: vec![SpatialVector::new(6.0, 0.0, 0.0); 3],
        section_model: foil,
        ..Default::default()
    });

    builder.local_wing_angles = vec![0.2, -0.35, 0.5];
    builder.rotation = SpatialVector::new(0.1, -0.05, 0.8);
    builder.translation = SpatialVector::new(3.0, -2.0, 1.0);
    builder.rotation_type = RotationType::ZYX;

    builder
}

/// The same builder, with the default rotation axis of each wing given explicitly
fn with_explicit_default_axes(builder: &LineForceModelBuilder) -> LineForceModelBuilder {
    let mut builder = builder.clone();

    for wing_builder in builder.wing_builders.iter_mut() {
        let first = wing_builder.section_points[0];
        let second = wing_builder.section_points[1];

        wing_builder.rotation_axis = Some(WingRotationAxis {
            point: FramePoint::from_raw(first),
            // Not normalized, to check that the builder normalizes it
            direction: FrameVector::from_raw(3.0 * (second - first)),
        });
    }

    builder
}

#[test]
/// The default axis goes through the start of the first span line, along its direction, which is
/// the axis that was computed from the first span line before the axis was stored
fn default_rotation_axis_is_the_first_span_line() {
    let model = mixed_wings_builder().build().unwrap();

    for wing_index in 0..model.nr_wings() {
        let first_line = model.reference_span_lines[model.wing_indices[wing_index].start];

        let axis = model.wing_rotation_axis(wing_index);

        assert_eq!(axis.point, first_line.start_point);
        assert_eq!(axis.direction, first_line.direction());
        assert!((axis.direction.length() - 1.0).abs() < tolerance(1e-12, 1e-6));
    }
}

#[test]
/// The body geometry with the default axes is the same as before the axes were stored: the chord
/// vectors are rotated around the direction of the first span line of each wing, and the span
/// lines are not moved. Checked for straight, raked and kinked wings in the same model.
fn default_rotation_axis_gives_the_same_body_geometry_as_before() {
    let model = mixed_wings_builder().build().unwrap();

    for wing_index in 0..model.nr_wings() {
        let wing_range = model.wing_indices[wing_index].clone();
        let first_line_vector = model.reference_span_lines[wing_range.start].relative_vector().raw();
        let angle = model.local_wing_angles[wing_index];

        for index in wing_range {
            let expected_chord = model.reference_chord_vectors[index].raw()
                .rotate_around_axis(angle, first_line_vector);

            let chord = model.body_geometry.chord_vectors[index].raw();

            assert!(
                (chord - expected_chord).length() < tolerance(1e-12, 1e-5),
                "chord: {:?}, expected: {:?}", chord, expected_chord
            );

            assert_eq!(model.body_geometry.span_lines[index], model.reference_span_lines[index]);
        }
    }
}

#[test]
/// Giving the default axis explicitly, with a direction that is not normalized, gives identical
/// geometry and simulation results
fn explicit_default_axis_gives_identical_results() {
    let builder = mixed_wings_builder();

    let model_default = builder.build().unwrap();
    let model_explicit = with_explicit_default_axes(&builder).build().unwrap();

    for wing_index in 0..model_default.nr_wings() {
        let default_axis = model_default.wing_rotation_axis(wing_index);
        let explicit_axis = model_explicit.wing_rotation_axis(wing_index);

        assert_eq!(default_axis.point, explicit_axis.point);
        assert!(
            (default_axis.direction - explicit_axis.direction).length() < tolerance(1e-15, 1e-7)
        );
    }

    let mut simulations = [builder, with_explicit_default_axes(&mixed_wings_builder())].map(
        |builder| SimulationBuilder::new(
            builder, SimulationSettings::Dynamic(DynamicSettings::default())
        ).build().unwrap()
    );

    let freestream = SpatialVector::new(-9.0, 3.0, 0.0);

    for step in 0..5 {
        let time_step = 0.25;
        let time = step as Float * time_step;

        let results = simulations.each_mut().map(|simulation| {
            let nr_points = simulation.get_freestream_velocity_points().len();

            simulation.do_step(time, time_step, &vec![freestream; nr_points])
        });

        let scale = results[0].integrated_forces.iter()
            .map(|force| force.total.length())
            .fold(0.0, Float::max);

        assert!(scale > 0.0);

        for (force_default, force_explicit) in results[0].integrated_forces.iter()
            .zip(&results[1].integrated_forces)
        {
            assert!(
                (force_default.total - force_explicit.total).length() < tolerance(1e-12, 1e-5) * scale,
                "default: {:?}, explicit: {:?}", force_default.total, force_explicit.total
            );
        }
    }
}

#[test]
/// The world snapshot is the body geometry transformed with the pose, compared with the
/// independent rotation in `SpatialVector::rotate`
fn world_snapshot_is_the_body_geometry_transformed_with_the_pose() {
    let builder = mixed_wings_builder();
    let model = builder.build().unwrap();

    let transform_point = |point: SpatialVector| {
        point.rotate(builder.rotation, builder.rotation_type) + builder.translation
    };

    let transform_vector = |vector: SpatialVector| {
        vector.rotate(builder.rotation, builder.rotation_type)
    };

    let body = &model.body_geometry;
    let world = &model.world_geometry;

    let tol = tolerance(1e-12, 1e-4);

    let close = |a: SpatialVector, b: SpatialVector| (a - b).length() < tol * (1.0 + b.length());

    for index in 0..model.nr_span_lines() {
        assert!(close(
            world.span_lines[index].start_point.raw(),
            transform_point(body.span_lines[index].start_point.raw())
        ));
        assert!(close(
            world.span_lines[index].end_point.raw(),
            transform_point(body.span_lines[index].end_point.raw())
        ));
        assert!(close(
            world.ctrl_points[index].raw(),
            transform_point(body.ctrl_points[index].raw())
        ));
        assert!(close(
            world.chord_vectors[index].raw(),
            transform_vector(body.chord_vectors[index].raw())
        ));
    }

    assert_eq!(world.span_points.len(), body.span_points.len());
    assert_eq!(world.span_points.len(), model.nr_span_lines() + model.nr_wings());

    for index in 0..body.span_points.len() {
        assert!(close(world.span_points[index].raw(), transform_point(body.span_points[index].raw())));
        assert!(close(
            world.chord_vectors_at_span_points[index].raw(),
            transform_vector(body.chord_vectors_at_span_points[index].raw())
        ));
    }
}

#[test]
/// Changing the pose only changes the world snapshot, while changing the wing angles changes both
/// the body geometry and the world snapshot
fn pose_changes_only_the_world_snapshot() {
    let mut model = mixed_wings_builder().build().unwrap();

    let body_before = model.body_geometry.clone();
    let world_before = model.world_geometry.clone();

    model.set_pose(Pose::from_euler_angles(
        FrameVector::new(1.0, 2.0, 3.0),
        SpatialVector::new(0.0, 0.2, -0.4),
        model.rotation_type,
    ));

    assert_eq!(model.body_geometry, body_before);
    assert_ne!(model.world_geometry, world_before);

    let world_after_pose = model.world_geometry.clone();

    model.set_local_wing_angles(&[0.0, 0.1, 0.2]);

    assert_ne!(model.body_geometry, body_before);
    assert_ne!(model.world_geometry, world_after_pose);
}

#[test]
/// The local wing angle rotates the chords around the direction of the stored axis, with the
/// right-hand rule. An axis with the opposite direction gives the opposite rotation.
fn chords_are_rotated_around_the_stored_axis_direction() {
    let angle: Float = 0.3;

    let chords_with_axis = |direction: SpatialVector| {
        let mut builder = LineForceModelBuilder::new(4);

        builder.add_wing(WingBuilder {
            section_points: vec![SpatialVector::new(0.0, 0.0, 0.0), SpatialVector::new(0.0, 0.0, 10.0)],
            chord_vectors: vec![SpatialVector::new(2.0, 0.0, 0.0); 2],
            section_model: SectionModel::SingleElementFoil(Foil::default()),
            rotation_axis: Some(WingRotationAxis {
                point: FramePoint::new(5.0, 0.0, 0.0),
                direction: FrameVector::from_raw(direction),
            }),
            ..Default::default()
        });

        builder.local_wing_angles = vec![angle];

        builder.build().unwrap().body_geometry.chord_vectors
    };

    let expected_positive = SpatialVector::new(2.0 * angle.cos(), 2.0 * angle.sin(), 0.0);
    let expected_negative = SpatialVector::new(2.0 * angle.cos(), -2.0 * angle.sin(), 0.0);

    for chord in chords_with_axis(SpatialVector::new(0.0, 0.0, 2.0)) {
        assert!((chord.raw() - expected_positive).length() < tolerance(1e-12, 1e-6));
    }

    for chord in chords_with_axis(SpatialVector::new(0.0, 0.0, -1.0)) {
        assert!((chord.raw() - expected_negative).length() < tolerance(1e-12, 1e-6));
    }
}

#[test]
fn invalid_rotation_axis_gives_an_error() {
    let invalid_axes = [
        WingRotationAxis {
            point: FramePoint::origin(),
            direction: FrameVector::zero(),
        },
        WingRotationAxis {
            point: FramePoint::origin(),
            direction: FrameVector::new(Float::NAN, 0.0, 1.0),
        },
        WingRotationAxis {
            point: FramePoint::new(0.0, Float::INFINITY, 0.0),
            direction: FrameVector::new(0.0, 0.0, 1.0),
        },
    ];

    for axis in invalid_axes {
        let mut builder = get_example_builder();

        builder.wing_builders[1].rotation_axis = Some(axis);

        assert!(
            matches!(builder.check_settings(), Err(Error::InvalidInput(_))),
            "Expected an error for the axis {:?}", axis
        );
        assert!(matches!(builder.build(), Err(Error::InvalidInput(_))));
    }
}

#[test]
fn rotation_axis_from_json() {
    let wing_json = |axis: &str| format!(r#"{{
        "section_points": [{{"x": 0.0, "y": 0.0, "z": 0.0}}, {{"x": 0.0, "y": 0.0, "z": 1.0}}],
        "chord_vectors": [{{"x": 1.0, "y": 0.0, "z": 0.0}}, {{"x": 1.0, "y": 0.0, "z": 0.0}}],
        "section_model": {{"SingleElementFoil": {{}}}}{}
    }}"#, axis);

    let without_axis: WingBuilder = serde_json::from_str(&wing_json("")).unwrap();

    assert!(without_axis.rotation_axis.is_none());

    let with_axis: WingBuilder = serde_json::from_str(&wing_json(
        r#", "rotation_axis": {"point": {"x": 0.5, "y": 0.0, "z": 0.0}, "direction": {"x": 0.0, "y": 0.0, "z": 2.0}}"#
    )).unwrap();

    assert_eq!(
        with_axis.rotation_axis,
        Some(WingRotationAxis {
            point: FramePoint::new(0.5, 0.0, 0.0),
            direction: FrameVector::new(0.0, 0.0, 2.0),
        })
    );

    // Both fields are required, and unknown fields are rejected
    for invalid_axis in [
        r#", "rotation_axis": {"point": {"x": 0.0, "y": 0.0, "z": 0.0}}"#,
        r#", "rotation_axis": {"point": {"x": 0.0, "y": 0.0, "z": 0.0}, "direction": {"x": 0.0, "y": 0.0, "z": 1.0}, "angle": 0.0}"#,
    ] {
        assert!(serde_json::from_str::<WingBuilder>(&wing_json(invalid_axis)).is_err());
    }
}
