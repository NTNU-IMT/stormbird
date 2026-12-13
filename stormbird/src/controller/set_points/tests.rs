// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the set points: the change limits, the damping and the order of the two, in both modes

use super::*;

use crate::common_utils::simulation_mode::{Steady, Dynamic};
use crate::error::Error;

use crate::test_utils::tolerance;

// Wrapping the angle adds or subtracts 2 pi, which gives a round-off error of a few units in
// the last place in single precision
const TOLERANCE: Float = tolerance(1e-12, 1e-6);

#[test]
fn limit_angle_takes_the_shortest_way_across_pi() {
    let max_change = Float::to_radians(10.0);

    // From 179 to -179 degrees is a change of +2 degrees, which is below the limit
    let new_angle = limit_angle(Float::to_radians(179.0), Float::to_radians(-179.0), max_change);
    assert!((new_angle - Float::to_radians(-179.0)).abs() < TOLERANCE);

    // From 175 to -150 degrees is a change of +35 degrees, limited to +10 degrees, which
    // crosses pi and is wrapped to -175 degrees
    let new_angle = limit_angle(Float::to_radians(175.0), Float::to_radians(-150.0), max_change);
    assert!((new_angle - Float::to_radians(-175.0)).abs() < TOLERANCE);

    // The same in the negative direction
    let new_angle = limit_angle(Float::to_radians(-175.0), Float::to_radians(150.0), max_change);
    assert!((new_angle - Float::to_radians(175.0)).abs() < TOLERANCE);
}

#[test]
fn damp_angle_takes_the_shortest_way_across_pi() {
    // From 170 to -170 degrees is a change of +20 degrees, so half of it is 180 degrees
    let new_angle = damp_angle(Float::to_radians(170.0), Float::to_radians(-170.0), 0.5);
    assert!((new_angle.abs() - PI).abs() < TOLERANCE);

    // From 175 to -165 degrees is a change of +20 degrees, so half of it is -175 degrees
    let new_angle = damp_angle(Float::to_radians(175.0), Float::to_radians(-165.0), 0.5);
    assert!((new_angle - Float::to_radians(-175.0)).abs() < TOLERANCE);

    // Away from pi, the same as for a value
    let new_angle = damp_angle(0.2, 0.6, 0.25);
    assert!((new_angle - damp_value(0.2, 0.6, 0.25)).abs() < TOLERANCE);
    assert!((new_angle - 0.3).abs() < TOLERANCE);
}

fn damped_set_points(damping_factor: Option<Float>) -> ControllerSetPointsBuilder {
    ControllerSetPointsBuilder {
        apparent_wind_directions_data: vec![-PI, PI],
        angle_of_attack_data: Some(vec![0.0, 0.0]),
        internal_state_data: Some(vec![4.0, 4.0]),
        internal_state_set_point_type: InternalStateSetPointType::Wing,
        local_wing_angle_damping_factor: damping_factor,
        wing_internal_state_damping_factor: damping_factor,
        ..Default::default()
    }
}

fn line_force_model() -> LineForceModel {
    use crate::line_force_model::builder::LineForceModelBuilder;
    use crate::line_force_model::builder::single_wing::WingBuilder;
    use stormath::spatial_vector::SpatialVector;

    let mut builder = LineForceModelBuilder::new(2);

    builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 10.0]),
        ],
        chord_vectors: vec![SpatialVector::from([2.0, 0.0, 0.0]); 2],
        ..Default::default()
    });

    builder.build().unwrap()
}

fn input() -> ControllerInput {
    // Geometric controller with a zero angle of attack set point: the target local wing angle
    // is the apparent wind direction, 0.5, and the target internal state is 4.0
    ControllerInput {
        loading: 1.0,
        current_local_wing_angle: 0.1,
        current_internal_state: 2.0,
        apparent_wind_direction: 0.5,
        velocity: 10.0,
        ..Default::default()
    }
}

#[test]
/// The damping uses a part of the change towards the target, in both modes, and the target
/// is not damped
fn damping_factor_reduces_the_change_in_both_modes() {
    let model = line_force_model();
    let input = input();

    let steady = damped_set_points(Some(0.5)).build::<Steady>().unwrap();
    let dynamic = damped_set_points(Some(0.5)).build::<Dynamic>().unwrap();

    assert!((steady.target_local_wing_angle(&input) - 0.5).abs() < TOLERANCE);
    assert!((steady.target_internal_state(0, &model, &input) - 4.0).abs() < TOLERANCE);

    assert!((steady.get_local_wing_angle(&input) - 0.3).abs() < TOLERANCE);
    assert!((steady.get_internal_state(0, &model, &input) - 3.0).abs() < TOLERANCE);

    assert!((dynamic.get_local_wing_angle(&input, 0.1) - 0.3).abs() < TOLERANCE);
    assert!((dynamic.get_internal_state(0, &model, &input, 0.1) - 3.0).abs() < TOLERANCE);

    // Without damping, the full change is used
    let undamped = damped_set_points(None).build::<Steady>().unwrap();

    assert!((undamped.get_local_wing_angle(&input) - 0.5).abs() < TOLERANCE);
    assert!((undamped.get_internal_state(0, &model, &input) - 4.0).abs() < TOLERANCE);
}

#[test]
/// In the dynamic mode, the rate limit is applied to the damped change
fn rate_limit_is_applied_after_the_damping() {
    let model = line_force_model();
    let input = input();

    let builder = ControllerSetPointsBuilder {
        max_local_wing_angle_change_rate: Some(1.0),
        wing_internal_state_max_change_rate: Some(10.0),
        ..damped_set_points(Some(0.5))
    };

    let dynamic = builder.build::<Dynamic>().unwrap();

    // Damped changes: 0.2 for the angle and 1.0 for the internal state. With a time step of
    // 0.1, the angle is limited to a change of 0.1, while the internal state is not limited.
    assert!((dynamic.get_local_wing_angle(&input, 0.1) - 0.2).abs() < TOLERANCE);
    assert!((dynamic.get_internal_state(0, &model, &input, 0.1) - 3.0).abs() < TOLERANCE);
}

#[test]
fn damping_factor_must_be_larger_than_zero_and_at_most_one() {
    for factor in [0.0, -0.5, 1.5, Float::NAN] {
        for builder in [
            ControllerSetPointsBuilder {
                local_wing_angle_damping_factor: Some(factor),
                ..damped_set_points(None)
            },
            ControllerSetPointsBuilder {
                wing_internal_state_damping_factor: Some(factor),
                ..damped_set_points(None)
            },
        ] {
            assert!(matches!(builder.build::<Steady>(), Err(Error::InvalidInput(_))));
            assert!(matches!(builder.build::<Dynamic>(), Err(Error::InvalidInput(_))));
        }
    }

    assert!(damped_set_points(Some(1.0)).build::<Steady>().is_ok());
}

#[test]
fn limit_angle_is_the_same_as_limit_value_away_from_pi() {
    let max_change = Float::to_radians(10.0);

    for (old, new) in [(0.0, 5.0), (0.0, 30.0), (20.0, -40.0), (-90.0, -95.0)] {
        let old = Float::to_radians(old);
        let new = Float::to_radians(new);

        assert!((limit_angle(old, new, max_change) - limit_value(old, new, max_change)).abs() < TOLERANCE);
    }
}
