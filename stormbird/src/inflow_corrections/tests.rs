// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

// The ranges are the values of a single wing
#![allow(clippy::single_range_in_vec_init)]

use super::*;

use stormath::consts::PI;

use crate::test_utils::tolerance;

/// Span lines of a vertical sail at the given x position, from 0 to 30 m, with three lines
fn sail_lines(x: Float) -> Vec<[SpatialVector; 2]> {
    (0..3)
        .map(|i| [
            SpatialVector::new(x, 0.0, 10.0 * i as Float),
            SpatialVector::new(x, 0.0, 10.0 * (i + 1) as Float),
        ])
        .collect()
}

/// Corrections with a magnitude and angle that vary with the height, for two directions
fn builder() -> InflowCorrectionsBuilder {
    let single_direction = |magnitude: Float, angle: Float| InflowCorrectionsSingleDirection {
        height_values: vec![0.0, 30.0],
        magnitude_corrections: vec![magnitude, 1.2 * magnitude],
        angle_corrections: vec![angle, 2.0 * angle],
        wing_indices: vec![0..2],
    };

    InflowCorrectionsBuilder {
        apparent_wind_directions: vec![0.0, 0.5 * PI],
        corrections: vec![single_direction(0.8, 0.05), single_direction(1.2, -0.1)],
        width: 3.0,
        reference_direction: InflowCorrectionsBuilder::default_reference_direction(),
        rotation_axis: InflowCorrectionsBuilder::default_rotation_axis(),
        apparent_wind_reference_height: InflowCorrectionsBuilder::default_apparent_wind_reference_height(),
    }
}

fn single_sail() -> InflowCorrections {
    builder().build(&[sail_lines(0.0)]).unwrap()
}

/// The corrected velocity from the tabulated values directly, as in the earlier implementation
/// that only corrected the control points
fn tabulated_correction(
    magnitude: Float,
    angle: Float,
    relative_velocity: SpatialVector
) -> SpatialVector {
    magnitude * Quaternion::from_axis_angle(SpatialVector::unit_z(), angle).rotate_vector(relative_velocity)
}

#[test]
fn defaults_are_read_from_json() {
    let json = r#"{
        "apparent_wind_directions": [0.0],
        "corrections": [{
            "height_values": [0.0],
            "magnitude_corrections": [1.0],
            "angle_corrections": [0.0],
            "wing_indices": [{"start": 0, "end": 1}]
        }],
        "width": 2.0
    }"#;

    let builder = InflowCorrectionsBuilder::new_from_string(json).unwrap();

    assert_eq!(builder.reference_direction, SpatialVector::new(1.0, 0.0, 0.0));
    assert_eq!(builder.rotation_axis, SpatialVector::new(0.0, 0.0, -1.0));
    assert_eq!(builder.apparent_wind_reference_height, 10.0);

    let corrections = builder.build(&[sail_lines(0.0)]).unwrap();

    assert_eq!(corrections.up_direction(), SpatialVector::new(0.0, 0.0, 1.0));
}

#[test]
fn invalid_input_gives_errors() {
    let lines = [sail_lines(0.0)];

    let mut invalid = builder();
    invalid.rotation_axis = SpatialVector::default();
    assert!(invalid.build(&lines).is_err());

    let mut invalid = builder();
    invalid.width = 0.0;
    assert!(invalid.build(&lines).is_err());

    let mut invalid = builder();
    invalid.apparent_wind_directions = vec![0.5 * PI, 0.0];
    assert!(invalid.build(&lines).is_err());

    let mut invalid = builder();
    invalid.corrections[1].height_values = vec![30.0, 0.0];
    assert!(invalid.build(&lines).is_err());

    // The data has one sail, but two are given
    assert!(builder().build(&[sail_lines(0.0), sail_lines(20.0)]).is_err());
}

#[test]
/// At the control points, the corrections are the tabulated values, applied to the air velocity
/// relative to the linear velocity
fn control_points_get_the_tabulated_values() {
    let mut corrections = single_sail();

    let linear_velocity = FrameVector::new(-5.0, 1.0, 0.0);
    let air_velocity = FrameVector::new(0.0, -8.0, 0.0);

    corrections.update(
        Pose::identity(),
        linear_velocity,
        &vec![air_velocity; corrections.nr_ctrl_points()],
    );

    // The relative velocity is (5, -9, 0), i.e., between the two tabulated directions
    let relative_velocity = (air_velocity - linear_velocity).raw();

    let direction = corrections.apparent_wind_direction(relative_velocity);

    assert!((corrections.wing_apparent_wind_directions()[0] - direction).abs() < tolerance(1e-12, 1e-5));

    let fraction = direction / (0.5 * PI);

    assert!(fraction > 0.0 && fraction < 1.0);

    for point in corrections.ctrl_points() {
        let height = point.raw()[2];
        let height_fraction = height / 30.0;

        let magnitude_lower = 0.8 * (1.0 + 0.2 * height_fraction);
        let magnitude_upper = 1.2 * (1.0 + 0.2 * height_fraction);
        let angle_lower = 0.05 * (1.0 + height_fraction);
        let angle_upper = -0.1 * (1.0 + height_fraction);

        let magnitude = magnitude_lower + fraction * (magnitude_upper - magnitude_lower);
        let angle = angle_lower + fraction * (angle_upper - angle_lower);

        let expected = linear_velocity.raw() + tabulated_correction(magnitude, angle, relative_velocity);

        let corrected = corrections.corrected_velocity(
            FramePoint::from_raw(point.raw()), air_velocity
        ).raw();

        assert!((corrected - expected).length() < tolerance(1e-12, 1e-5), "{:?} {:?}", corrected, expected);
    }
}

#[test]
fn angle_correction_rotates_around_the_up_direction() {
    let builder = InflowCorrectionsBuilder {
        apparent_wind_directions: vec![0.0],
        corrections: vec![InflowCorrectionsSingleDirection {
            height_values: vec![0.0],
            magnitude_corrections: vec![2.0],
            angle_corrections: vec![0.5 * PI],
            wing_indices: vec![0..1],
        }],
        ..builder()
    };

    let corrections = builder.build(&[sail_lines(0.0)]).unwrap();

    let corrected = corrections.corrected_velocity(
        FramePoint::new(0.0, 0.0, 5.0), FrameVector::new(1.0, 0.0, 0.0)
    );

    // Right-hand rule around (0, 0, 1)
    assert!((corrected.raw() - SpatialVector::new(0.0, 2.0, 0.0)).length() < tolerance(1e-12, 1e-5));
}

#[test]
fn apparent_wind_direction_is_interpolated_at_the_reference_height() {
    // A sail from 0 to 20 m, with the control points in decreasing order of height
    let lines = vec![
        [SpatialVector::new(0.0, 0.0, 30.0), SpatialVector::new(0.0, 0.0, 10.0)],
        [SpatialVector::new(0.0, 0.0, 10.0), SpatialVector::new(0.0, 0.0, -10.0)],
    ];

    let mut corrections = builder().build(&[lines.clone()]).unwrap();

    // The control points are at 20 m and 0 m, with the velocity turning with the height
    let velocity = vec![FrameVector::new(0.0, -1.0, 0.0), FrameVector::new(1.0, 0.0, 0.0)];

    corrections.update_apparent_wind_directions(&velocity);

    // At 10 m, the velocity is (0.5, -0.5, 0), i.e., 45 degrees clockwise seen from above
    assert!((corrections.wing_apparent_wind_directions()[0] - 0.25 * PI).abs() < tolerance(1e-12, 1e-5));

    // Outside the heights, the closest point is used
    let mut high = InflowCorrectionsBuilder {
        apparent_wind_reference_height: 30.0,
        ..builder()
    }.build(&[lines]).unwrap();

    high.update_apparent_wind_directions(&velocity);

    assert!((high.wing_apparent_wind_directions()[0] - 0.5 * PI).abs() < tolerance(1e-12, 1e-5));
}

#[test]
/// Away from the sail, the correction goes smoothly to no correction, which is reached at the
/// width
fn corrections_go_to_zero_away_from_the_sail() {
    let corrections = single_sail();

    let width = corrections.width;

    // Downstream from the middle of the sail, above the tip and below the root
    for (start, direction) in [
        (SpatialVector::new(0.0, 0.0, 15.0), SpatialVector::new(1.0, 0.0, 0.0)),
        (SpatialVector::new(0.0, 0.0, 30.0), SpatialVector::new(0.0, 0.0, 1.0)),
        (SpatialVector::new(0.0, 0.0, 0.0), SpatialVector::new(0.0, 0.0, -1.0)),
    ] {
        let mut previous_deviation = Float::INFINITY;

        for i in 0..=60 {
            let distance = 0.1 * i as Float;

            let point = FramePoint::from_raw(start + distance * direction);

            let (magnitude, angle) = corrections.local_correction(point);

            let deviation = (magnitude - 1.0).abs() + angle.abs();

            assert!(deviation <= previous_deviation + 1e-12, "not decreasing at {}", distance);

            if distance >= 1.001 * width {
                assert_eq!(deviation, 0.0, "not zero at {}", distance);
            } else if distance <= 0.999 * width {
                assert!(deviation > 0.0, "zero at {}", distance);
            }

            previous_deviation = deviation;
        }
    }

    // Away from the sail, the velocity is not changed at all
    let velocity = FrameVector::new(3.0, -7.0, 1.0);

    let far_away = corrections.corrected_velocity(FramePoint::new(200.0, 0.0, 15.0), velocity);

    assert!((far_away - velocity).length() < tolerance(1e-12, 1e-5));
}

/// Corrections for two sails, where the second has a large correction that is constant in height
fn two_sails(distance: Float) -> InflowCorrections {
    let mut two_sails_builder = builder();

    for corrections in &mut two_sails_builder.corrections {
        corrections.height_values = [corrections.height_values.clone(), corrections.height_values.clone()].concat();
        corrections.magnitude_corrections = [corrections.magnitude_corrections.clone(), vec![2.0, 2.0]].concat();
        corrections.angle_corrections = [corrections.angle_corrections.clone(), vec![0.3, 0.3]].concat();
        corrections.wing_indices = vec![0..2, 2..4];
    }

    two_sails_builder.build(&[sail_lines(0.0), sail_lines(distance)]).unwrap()
}

#[test]
/// The corrections are exactly the tabulated values at the control points of a sail when the
/// other sails are at least the width away, but not when they are closer
fn other_sails_change_the_control_points_only_when_closer_than_the_width() {
    let single = single_sail();

    let width = single.width;

    for (distance, exact) in [(4.0 * width, true), (width, true), (0.5 * width, false)] {
        let two_sails = two_sails(distance);

        for point in single.ctrl_points() {
            let (magnitude_single, angle_single) = single.local_correction(point);
            let (magnitude_two, angle_two) = two_sails.local_correction(point);

            let difference = (magnitude_single - magnitude_two).abs() + (angle_single - angle_two).abs();

            if exact {
                assert_eq!(difference, 0.0, "distance {}", distance);
            } else {
                assert!(difference > 0.01, "distance {}: {}", distance, difference);
            }
        }
    }
}

#[test]
/// The corrections follow the pose: moving and rotating the ship, the points and the velocity
/// together gives the same corrections relative to the ship
fn corrections_follow_the_pose() {
    let mut reference = single_sail();
    let mut moved = single_sail();

    let pose = Pose::from_quaternion(
        FrameVector::new(3.0, -2.0, 1.0),
        Quaternion::from_axis_angle(SpatialVector::new(0.3, 0.2, 1.0).normalize(), 0.7),
    );

    let linear_velocity = FrameVector::new(-5.0, 1.0, 0.5);
    let air_velocity = FrameVector::new(1.0, -8.0, 0.3);

    let nr_ctrl_points = reference.nr_ctrl_points();

    reference.update(Pose::identity(), linear_velocity, &vec![air_velocity; nr_ctrl_points]);

    let rotate = |vector: FrameVector<World>| FrameVector::<World>::from_raw(
        pose.apply_vector(FrameVector::<Body>::from_raw(vector.raw())).raw()
    );

    moved.update(pose, rotate(linear_velocity), &vec![rotate(air_velocity); nr_ctrl_points]);

    assert!(
        (reference.wing_apparent_wind_directions()[0] - moved.wing_apparent_wind_directions()[0]).abs() < tolerance(1e-12, 1e-5)
    );

    for point in [
        SpatialVector::new(0.0, 0.0, 15.0),
        SpatialVector::new(2.0, 1.0, 25.0),
        SpatialVector::new(-4.0, 0.5, 3.0),
    ] {
        let corrected_reference = reference.corrected_velocity(FramePoint::from_raw(point), air_velocity);

        let moved_point = pose.apply_point(FramePoint::from_raw(point));

        let corrected_moved = moved.corrected_velocity(
            FramePoint::from_raw(moved_point.raw()), rotate(air_velocity)
        );

        assert!((rotate(corrected_reference) - corrected_moved).length() < tolerance(1e-12, 1e-5));
    }
}

#[test]
/// The corrections act on the velocity relative to the linear motion, so an air velocity that is
/// the same as the linear velocity is not changed
fn velocity_equal_to_the_linear_velocity_is_not_changed() {
    let mut corrections = single_sail();

    let linear_velocity = FrameVector::new(-5.0, 1.0, 0.5);

    corrections.update(
        Pose::identity(),
        linear_velocity,
        &vec![FrameVector::new(2.0, -3.0, 0.0); corrections.nr_ctrl_points()],
    );

    let corrected = corrections.corrected_velocity(FramePoint::new(0.0, 0.0, 15.0), linear_velocity);

    assert!((corrected - linear_velocity).length() < tolerance(1e-12, 1e-5));
}

#[test]
/// The corrected field is continuous, also across the span lines and between the line segments
fn corrected_field_is_continuous() {
    let corrections = single_sail();

    let velocity = FrameVector::new(1.0, -8.0, 0.0);

    let step = 1e-3;

    for start in [
        SpatialVector::new(-1.0, 0.0, 10.0),
        SpatialVector::new(-1.0, 0.3, 30.0),
        SpatialVector::new(-1.0, 0.0, 0.0),
    ] {
        let mut previous = corrections.corrected_velocity(FramePoint::from_raw(start), velocity);

        for i in 1..=2000 {
            let point = start + SpatialVector::new(i as Float * step, 0.0, 0.0);

            let corrected = corrections.corrected_velocity(FramePoint::from_raw(point), velocity);

            // The gradient is bounded, so small steps give small changes
            assert!((corrected - previous).length() < 1e-2, "{:?}", point);

            previous = corrected;
        }
    }
}

/// The apparent wind direction and the correction values of the single sail for the given air
/// velocity at all control points, with the given pose and no linear velocity
fn direction_and_values(pose: Pose, air_velocity: FrameVector<World>) -> (Float, Vec<(Float, Float)>) {
    let mut corrections = single_sail();

    corrections.update(pose, FrameVector::zero(), &vec![air_velocity; corrections.nr_ctrl_points()]);

    let values = [0.0, 12.0, 30.0].iter()
        .map(|height| corrections.wing_values(0, *height))
        .collect();

    (corrections.wing_apparent_wind_directions()[0], values)
}

#[test]
/// The apparent wind direction is measured around the rotation axis, so a velocity along the axis,
/// e.g., from heel, pitch, heave or vertical gusts, changes neither the direction nor the
/// corrections (see `plans/astra_bug_search.md`, item 3)
fn velocity_along_the_rotation_axis_does_not_change_the_corrections() {
    let rolled = Pose::from_euler_angles(
        FrameVector::zero(),
        SpatialVector::new(0.15, -0.05, 0.6),
        stormath::rotation::RotationType::XYZ,
    );

    for pose in [Pose::identity(), rolled] {
        // The rotation axis of the corrections, in world axes
        let axis = pose.apply_vector(FrameVector::from_raw(
            InflowCorrectionsBuilder::default_rotation_axis()
        ));

        let horizontal = pose.apply_vector(FrameVector::new(8.0, -3.0, 0.0));

        let (direction, values) = direction_and_values(pose, horizontal);

        // Between the two tabulated directions, 0 and 90 degrees
        assert!((direction - (3.0 as Float).atan2(8.0)).abs() < tolerance(1e-12, 1e-5), "{}", direction);

        for axial in [-5.0, -0.5, 0.5, 5.0] {
            let (direction_with_axial, values_with_axial) =
                direction_and_values(pose, horizontal + axial * axis);

            assert!(
                (direction_with_axial - direction).abs() < tolerance(1e-12, 1e-5),
                "axial velocity {}: direction {}, expected {}", axial, direction_with_axial, direction
            );

            for (value, expected) in values_with_axial.iter().zip(&values) {
                assert!((value.0 - expected.0).abs() < tolerance(1e-12, 1e-5));
                assert!((value.1 - expected.1).abs() < tolerance(1e-12, 1e-5));
            }
        }
    }
}

#[test]
/// Close to head wind, a small lateral velocity of either sign gives a small direction of the same
/// sign, also with a vertical velocity. The full 3D angle would jump between ±26.6 degrees here.
fn small_lateral_velocity_gives_a_small_direction() {
    for lateral in [-1e-3, 1e-3] {
        let (direction, _) = direction_and_values(Pose::identity(), FrameVector::new(10.0, lateral, 5.0));

        // Right-hand rule around (0, 0, -1): a negative y-component gives a positive direction
        assert!(direction * lateral < 0.0, "lateral {}: direction {}", lateral, direction);
        assert!(direction.abs() < 2e-4, "lateral {}: direction {}", lateral, direction);
    }
}
