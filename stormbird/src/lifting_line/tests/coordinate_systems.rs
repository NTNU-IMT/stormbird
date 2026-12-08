// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Compare the result from different solvers

use crate::lifting_line::prelude::*;
use crate::lifting_line::simulation_builder::{
    SimulationBuilder,
    SimulationSettings,
    QuasiSteadySettings,
};

use super::test_setup::RectangularWing;

use stormath::type_aliases::Float;

#[test]
/// Test that checks that the body-frame result of a moved wing is the same as for a wing that is not
/// moved, and that the result converted to the world frame agrees with it.
fn coordinate_systems() {
    compare_coordinate_systems(Float::to_radians(2.0), false);
}

#[test]
/// Same as [`coordinate_systems`], but with the wing far into stall, so that the viscous lift is
/// a large part of the force. The viscous lift is computed as a separate force, which tests that
/// its direction is computed in the same coordinate system as the velocity.
fn coordinate_systems_in_stall() {
    compare_coordinate_systems(Float::to_radians(60.0), true);
}

/// Runs the same wing with no motion, and with a translation and rotation, and checks that the
/// forces, moments and felt velocities agree, both in the body frame and after converting the
/// result to the world frame with `to_world`. The world-frame values are transformed back with the
/// transposed rotation matrix around the x-axis, written out, as an independent reference.
fn compare_coordinate_systems(angle_of_attack: Float, check_viscous_lift: bool) {
    let aspect_ratio = 5.0;
    let cl_zero_angle = 1.2;

    // Note: adding rotation in any other axis than the x-axis affects the angle of attack, and will 
    // therefore make the comparison between the "fixed" and the moved forces fail.
    let rotation = SpatialVector::from([
        Float::to_radians(72.0),
        0.0,
        0.0
    ]);

    let translation = SpatialVector::from([100.0, 42.0, 10.0]);

    let model_builder_fixed = RectangularWing {
        aspect_ratio,
        cl_zero_angle,
        angle_of_attack,
        nr_strips: 32,
        ..Default::default()
    }.build();

    let mut model_builder_moved = model_builder_fixed.clone();
    model_builder_moved.translation = translation;
    model_builder_moved.rotation = rotation;

    let velocity = SpatialVector::from([1.2, 0.0, 0.0]);

    let time_step = 0.1;

    let steady_settings = QuasiSteadySettings::default();

    let mut sim_fixed = SimulationBuilder::new(
        model_builder_fixed.clone(),
        SimulationSettings::QuasiSteady(steady_settings.clone())
    ).build().unwrap();

    let mut sim_moved = SimulationBuilder::new(
        model_builder_moved.clone(),
        SimulationSettings::QuasiSteady(steady_settings.clone())
    ).build().unwrap();

    let velocity_points = sim_moved.get_freestream_velocity_points();

    let input_velocity = vec![velocity; velocity_points.len()];

    let mut result_fixed = SimulationResult::default();
    let mut result_body = SimulationResult::default();
    for _ in 0..10 {
        result_fixed = sim_fixed.do_step(
            0.0,
            time_step,
            &input_velocity
        );

        result_body = sim_moved.do_step(
            0.0,
            time_step,
            &input_velocity
        );
    }

    let result_world = result_body.to_world();

    let forces_fixed = result_fixed.integrated_forces_sum();
    let forces_world = result_world.integrated_forces_sum();
    let forces_body = result_body.integrated_forces_sum();

    let moments_fixed = result_fixed.integrated_moments_sum();
    let moments_world = result_world.integrated_moments_sum();
    let moments_body = result_body.integrated_moments_sum();

    // Rxᵀ v, i.e., the world vector in the body axes, for the rotation around the x-axis only
    let world_to_body = |vector: SpatialVector| {
        let (cos_angle, sin_angle) = (rotation[0].cos(), rotation[0].sin());

        SpatialVector::new(
            vector[0],
            cos_angle * vector[1] + sin_angle * vector[2],
            -sin_angle * vector[1] + cos_angle * vector[2],
        )
    };

    let forces_world_transformed = world_to_body(forces_world);

    // The world moments are about the world origin, and the body moments about the body origin,
    // which is at the translation
    let moment_world_transformed = world_to_body(moments_world - translation.cross(forces_world));

    let force_error_body = (forces_body - forces_fixed).length() / forces_fixed.length();
    let moment_error_body = (moments_body - moments_fixed).length() / moments_fixed.length();

    let force_error_world = (forces_world_transformed - forces_body).length() / forces_body.length();
    let moment_error_world = (moment_world_transformed - moments_body).length() / moments_body.length();

    dbg!(forces_fixed, forces_world, forces_body, forces_world_transformed);
    dbg!(moments_fixed, moments_world, moments_body, moment_world_transformed);

    assert!(force_error_body < 1.0e-4, "force_error_body: {}", force_error_body);
    assert!(moment_error_body < 1.0e-4, "moment_error_body: {}", moment_error_body);
    assert!(force_error_world < 1.0e-4, "force_error_world: {}", force_error_world);
    assert!(moment_error_world < 1.0e-4, "moment_error_world: {}", moment_error_world);

    if check_viscous_lift {
        let viscous_lift_fixed = result_fixed.integrated_forces[0].viscous_lift;

        assert!(
            viscous_lift_fixed.length() > 0.1 * forces_fixed.length(),
            "The viscous lift should be a significant part of the force in stall: {:?}, total {:?}",
            viscous_lift_fixed, forces_fixed
        );
    }

    // The felt velocity minus the rotational motion is returned in body axes, as it is used
    // together with the body geometry, e.g., in the measurements of the apparent wind direction
    // for the controller. There is no rotational motion here, so it is the felt velocity of the
    // body result.
    let felt_velocity_from_helper = result_body.felt_velocity_minus_rotational_motion();

    let felt_velocities = felt_velocity_from_helper.iter().zip(&result_body.force_input.velocity);

    for (i, (from_helper, expected)) in felt_velocities.enumerate() {
        let difference = (*from_helper - *expected).length();

        assert!(
            difference < 1.0e-6 * expected.length(),
            "Felt velocity at control point {}: from the helper {:?}, body result {:?}",
            i, from_helper, expected
        );
    }
}
