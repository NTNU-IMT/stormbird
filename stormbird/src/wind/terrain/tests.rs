// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use super::*;

use stormath::rotation::Quaternion;

use crate::wind::environment::WindEnvironment;
use crate::wind::wind_condition::WindCondition;
use crate::wind::wind_condition::velocity_variation::{VelocityVariation, power_model::PowerModel};
use crate::wind::wind_condition::discretized_spectrum::DiscretizedSpectrum;

fn tolerance(double_precision: Float, single_precision: Float) -> Float {
    if cfg!(feature = "single_precision") {
        single_precision
    } else {
        double_precision
    }
}

const NR_POINTS: usize = 65;
const SPACING: Float = 20.0;
const HILL_HEIGHT: Float = 20.0;
const HILL_WIDTH: Float = 100.0;

/// Half the size of the test grid, which is centered at the origin
fn half_size() -> Float {
    0.5 * (NR_POINTS - 1) as Float * SPACING
}

fn gaussian_hill(x: Float, y: Float) -> Float {
    HILL_HEIGHT * (-0.5 * (x * x + y * y) / (HILL_WIDTH * HILL_WIDTH)).exp()
}

/// The slope of the hill along the x axis
fn gaussian_hill_slope_x(x: Float, y: Float) -> Float {
    -x / (HILL_WIDTH * HILL_WIDTH) * gaussian_hill(x, y)
}

/// A Gaussian hill at the origin, on a grid centered at the origin
fn hill_builder() -> TerrainBuilder {
    let mut heights = Vec::with_capacity(NR_POINTS * NR_POINTS);

    for j in 0..NR_POINTS {
        for i in 0..NR_POINTS {
            heights.push(gaussian_hill(
                -half_size() + i as Float * SPACING,
                -half_size() + j as Float * SPACING
            ));
        }
    }

    let mut builder = TerrainBuilder::new(heights, NR_POINTS, NR_POINTS, SPACING);

    builder.x_start = -half_size();
    builder.y_start = -half_size();

    builder
}

fn environment_with_terrain(builder: &TerrainBuilder) -> WindEnvironment {
    WindEnvironment {
        terrain: Some(builder.build().unwrap()),
        ..Default::default()
    }
}

fn wind_from(direction_in_degrees: Float, velocity: Float) -> WindCondition {
    WindCondition::new_constant(direction_in_degrees.to_radians(), velocity)
}

#[test]
/// A sinusoidal terrain on a periodic grid has the exact solution `u = U a k cos(kx) e^{-kz}`,
/// `w = -U a k sin(kx) e^{-kz}`, for a wind along x, and no disturbance for a wind along the
/// crests.
fn periodic_sinusoid_matches_the_exact_solution() {
    let n = 64;
    let spacing = 10.0;
    let amplitude = 2.0;
    let k = 2.0 * PI * 3.0 / (n as Float * spacing);

    let mut spectrum: Vec<Complex> = (0..n * n).map(|index| {
        let x = (index % n) as Float * spacing;

        Complex::from_real(amplitude * (k * x).cos())
    }).collect();

    fft::fft_2d(&mut spectrum, n, n).unwrap();

    let wavenumbers = Wavenumbers::new(n, n, spacing);

    for height in [0.0, 15.0, 80.0] {
        let [x_wind, y_wind] = periodic_disturbance(&spectrum, &wavenumbers, height).unwrap();

        let decay = (-k * height).exp();

        for index in 0..n * n {
            let x = (index % n) as Float * spacing;

            let expected = [
                amplitude * k * (k * x).cos() * decay,
                0.0,
                -amplitude * k * (k * x).sin() * decay
            ];

            for component in 0..3 {
                assert!((x_wind[index][component] - expected[component]).abs() < tolerance(1e-13, 1e-6));
                assert!(y_wind[index][component].abs() < tolerance(1e-13, 1e-6));
            }
        }
    }
}

#[test]
/// At the ground, the vertical disturbance is the wind times the slope of the terrain, i.e., the
/// flow follows the terrain.
fn vertical_velocity_at_the_ground_follows_the_terrain() {
    let wind_velocity = 8.0;

    let environment = environment_with_terrain(&hill_builder());
    let condition = wind_from(0.0, wind_velocity);

    let terrain = environment.terrain.as_ref().unwrap();

    assert!(terrain.disturbance_scale() == 1.0);

    // Points on the grid, where there is no interpolation error
    for (x, y) in [(-160.0, 0.0), (-100.0, 40.0), (80.0, -60.0), (140.0, 140.0)] {
        let ground = environment.ground_height_at_location(SpatialVector::new(x, y, 0.0));

        // The hill is not exactly zero at the edges, which gives differences at the level of the
        // height at the edges
        assert!((ground - gaussian_hill(x, y)).abs() < tolerance(1e-7, 1e-4));

        let velocity = environment.steady_true_wind_velocity_vector_at_location(
            &condition,
            SpatialVector::new(x, y, ground)
        );

        let expected = wind_velocity * gaussian_hill_slope_x(x, y);

        assert!((velocity[2] - expected).abs() < tolerance(1e-7, 1e-4));
    }
}

#[test]
/// Basic properties of the flow over a hill: speed up at the top, symmetric speed up upstream and
/// downstream, upward flow upstream, and a disturbance that decays with the height.
fn flow_over_a_hill() {
    let wind_velocity = 10.0;

    let environment = environment_with_terrain(&hill_builder());
    let condition = wind_from(0.0, wind_velocity);

    let velocity_at = |x: Float, y: Float, height: Float| {
        let ground = environment.ground_height_at_location(SpatialVector::new(x, y, 0.0));

        environment.steady_true_wind_velocity_vector_at_location(
            &condition,
            SpatialVector::new(x, y, ground + height)
        )
    };

    // The wind blows along the positive x axis
    let top = velocity_at(0.0, 0.0, 0.0);

    assert!(top[0] > wind_velocity);
    assert!(top[1].abs() < tolerance(1e-9, 1e-4) && top[2].abs() < tolerance(1e-9, 1e-4));

    let upstream = velocity_at(-120.0, 30.0, 10.0);
    let downstream = velocity_at(120.0, 30.0, 10.0);

    assert!(upstream[2] > 0.0);
    assert!((upstream[0] - downstream[0]).abs() < tolerance(1e-9, 1e-4));
    assert!((upstream[1] + downstream[1]).abs() < tolerance(1e-9, 1e-4));
    assert!((upstream[2] + downstream[2]).abs() < tolerance(1e-9, 1e-4));

    let mut previous_speed_up = top[0] - wind_velocity;

    for height in [5.0, 25.0, 100.0, 400.0] {
        let speed_up = velocity_at(0.0, 0.0, height)[0] - wind_velocity;

        assert!(speed_up > 0.0 && speed_up < previous_speed_up);

        previous_speed_up = speed_up;
    }
}

#[test]
/// The disturbance for an axisymmetric hill rotates with the wind direction, which tests the
/// combination of the two unit solutions and the axes of the terrain.
fn disturbance_rotates_with_the_wind_direction() {
    let wind_velocity = 7.0;

    let environment = environment_with_terrain(&hill_builder());

    for direction in [90.0, -90.0, 180.0] {
        let rotation = Quaternion::from_axis_angle(
            environment.wind_rotation_axis,
            Float::to_radians(direction)
        );

        for location in [
            SpatialVector::new(-110.0, 35.0, 30.0),
            SpatialVector::new(60.0, -45.0, 18.0),
        ] {
            let reference = environment.steady_true_wind_velocity_vector_at_location(
                &wind_from(0.0, wind_velocity),
                location
            );

            let rotated = environment.steady_true_wind_velocity_vector_at_location(
                &wind_from(direction, wind_velocity),
                rotation.rotate_vector(location)
            );

            let expected = rotation.rotate_vector(reference);

            for component in 0..3 {
                assert!((rotated[component] - expected[component]).abs() < tolerance(1e-9, 1e-4));
            }
        }
    }
}

#[test]
/// A terrain that is flat at the water plane gives exactly the same wind as no terrain.
fn flat_terrain_gives_the_same_wind_as_no_terrain() {
    let builder = TerrainBuilder::new(vec![0.0; 16 * 12], 16, 12, 25.0);

    let without_terrain = WindEnvironment::default();
    let with_terrain = environment_with_terrain(&builder);

    let mut condition = WindCondition {
        velocity_variation: VelocityVariation::PowerModel(PowerModel::new_default(9.0)),
        ..wind_from(30.0, 0.0)
    };

    condition.parallel_gust = Some(DiscretizedSpectrum {
        frequencies: vec![0.1],
        amplitudes: vec![1.0],
        phases: vec![0.3],
    });

    condition.perpendicular_gust = condition.parallel_gust.clone();

    for location in [
        SpatialVector::new(10.0, 20.0, 5.0),
        SpatialVector::new(100.0, 200.0, 50.0),
        SpatialVector::new(-500.0, 20.0, 15.0),
    ] {
        assert_eq!(
            with_terrain.steady_true_wind_velocity_vector_at_location(&condition, location),
            without_terrain.steady_true_wind_velocity_vector_at_location(&condition, location)
        );

        assert_eq!(
            with_terrain.unsteady_true_wind_velocity_vector_at_location(&condition, location, 2.0),
            without_terrain.unsteady_true_wind_velocity_vector_at_location(&condition, location, 2.0)
        );
    }
}

#[test]
/// The gusts that are parallel and perpendicular to the wind are disturbed in the same way as a
/// steady wind of the same total velocity.
fn gusts_are_disturbed_as_a_steady_wind() {
    let environment = environment_with_terrain(&hill_builder());

    let gust = DiscretizedSpectrum {
        frequencies: vec![0.0],
        amplitudes: vec![1.0],
        phases: vec![0.5 * PI],
    };

    let mut condition = wind_from(0.0, 6.0);

    condition.perpendicular_gust = Some(gust);

    let location = SpatialVector::new(-80.0, 50.0, 25.0);

    let unsteady = environment.unsteady_true_wind_velocity_vector_at_location(
        &condition,
        location,
        0.0
    );

    // The gust is one along the cross product of the up direction and the wind direction, which is
    // the y axis for a wind along the x axis.
    let steady_equivalent = wind_from(
        -Float::atan2(1.0, 6.0).to_degrees(),
        Float::hypot(6.0, 1.0)
    );

    let steady = environment.steady_true_wind_velocity_vector_at_location(
        &steady_equivalent,
        location
    );

    for component in 0..3 {
        assert!((unsteady[component] - steady[component]).abs() < tolerance(1e-9, 1e-4));
    }
}

#[test]
fn no_disturbance_outside_the_grid() {
    let environment = environment_with_terrain(&hill_builder());
    let condition = wind_from(25.0, 10.0);

    let terrain = environment.terrain.as_ref().unwrap();

    // The hill has decayed to almost zero at the edges
    assert!(terrain.reference_height().abs() < 1e-6);

    let location = SpatialVector::new(half_size() + 1.0, 0.0, 20.0);

    assert_eq!(environment.ground_height_at_location(location), terrain.reference_height());

    let velocity = environment.steady_true_wind_velocity_vector_at_location(&condition, location);
    let expected = 10.0 * environment.true_wind_direction_vector(condition.direction_coming_from);

    assert_eq!(velocity, expected);

    // Also above the highest level
    let high_location = SpatialVector::new(0.0, 0.0, 2.0 * terrain.levels().last().unwrap());

    assert_eq!(
        environment.steady_true_wind_velocity_vector_at_location(&condition, high_location),
        expected
    );
}

#[test]
fn limits_on_the_disturbance() {
    let condition = wind_from(0.0, 10.0);
    let location = SpatialVector::new(-100.0, 20.0, 15.0);

    let free_environment = environment_with_terrain(&hill_builder());
    let free_terrain = free_environment.terrain.as_ref().unwrap();

    let free_disturbance = free_environment
        .steady_true_wind_velocity_vector_at_location(&condition, location) -
        SpatialVector::new(10.0, 0.0, 0.0);

    // The largest slope of the Gaussian hill is at one width from the top
    let expected_max_slope = HILL_HEIGHT / HILL_WIDTH * (-0.5 as Float).exp();

    assert!((free_terrain.max_terrain_slope() - expected_max_slope).abs() < 1e-3 * expected_max_slope);

    // The slope limit scales the whole disturbance
    let mut slope_limited_builder = hill_builder();
    slope_limited_builder.max_slope = Some(0.5 * expected_max_slope);

    let slope_limited_environment = environment_with_terrain(&slope_limited_builder);
    let scale = slope_limited_environment.terrain.as_ref().unwrap().disturbance_scale();

    assert!((scale - 0.5).abs() < 1e-3);

    let slope_limited_disturbance = slope_limited_environment
        .steady_true_wind_velocity_vector_at_location(&condition, location) -
        SpatialVector::new(10.0, 0.0, 0.0);

    for component in 0..3 {
        assert!(
            (slope_limited_disturbance[component] - scale * free_disturbance[component]).abs() <
            tolerance(1e-10, 1e-4)
        );
    }

    // The limit on the magnitude
    let max_relative_disturbance = 0.5 * free_disturbance.length() / 10.0;

    let mut magnitude_limited_builder = hill_builder();
    magnitude_limited_builder.max_relative_disturbance = Some(max_relative_disturbance);

    let magnitude_limited_disturbance = environment_with_terrain(&magnitude_limited_builder)
        .steady_true_wind_velocity_vector_at_location(&condition, location) -
        SpatialVector::new(10.0, 0.0, 0.0);

    assert!(
        (magnitude_limited_disturbance.length() - 10.0 * max_relative_disturbance).abs() <
        tolerance(1e-10, 1e-4)
    );
}

#[test]
fn smoothing_lowers_the_hill() {
    let mut builder = hill_builder();
    builder.smoothing_length = HILL_WIDTH;

    let terrain = builder.build().unwrap();

    // A Gaussian filter of a Gaussian hill gives a Gaussian hill with the widths added in
    // quadrature, and the same volume.
    let expected_top = HILL_HEIGHT * 0.5;

    assert!((terrain.ground_height(0.0, 0.0) - expected_top).abs() < 1e-3 * HILL_HEIGHT);
}

#[test]
fn serialization_uses_the_builder() {
    let mut builder = hill_builder();
    builder.max_slope = Some(0.1);

    let environment = environment_with_terrain(&builder);

    let json_string = serde_json::to_string(&environment).unwrap();
    let read_environment = WindEnvironment::from_json_string(&json_string).unwrap();

    let condition = wind_from(40.0, 10.0);
    let location = SpatialVector::new(-60.0, 80.0, 30.0);

    let read_velocity = read_environment.steady_true_wind_velocity_vector_at_location(
        &condition,
        location
    );
    let velocity = environment.steady_true_wind_velocity_vector_at_location(&condition, location);

    // The JSON numbers are not guaranteed to be read back exactly, so the comparison is at
    // round-off level
    for component in 0..3 {
        assert!((read_velocity[component] - velocity[component]).abs() < tolerance(1e-12, 1e-5));
    }

    // No terrain field without a terrain
    let json_without_terrain = serde_json::to_string(&WindEnvironment::default()).unwrap();

    assert!(!json_without_terrain.contains("terrain"));
}

#[test]
fn invalid_input_gives_errors() {
    assert!(TerrainBuilder::new(vec![0.0; 5], 2, 3, 1.0).build().is_err());
    assert!(TerrainBuilder::new(vec![0.0; 3], 1, 3, 1.0).build().is_err());
    assert!(TerrainBuilder::new(vec![0.0; 4], 2, 2, 0.0).build().is_err());
    assert!(TerrainBuilder::new(vec![0.0, 1.0, Float::NAN, 0.0], 2, 2, 1.0).build().is_err());

    let mut builder = TerrainBuilder::new(vec![0.0; 4], 2, 2, 1.0);
    builder.max_slope = Some(0.0);

    assert!(builder.build().is_err());

    let json_string = r#"{"terrain": {"heights": [0.0, 0.0, 0.0], "nr_points_x": 2, "nr_points_y": 2, "spacing": 1.0}}"#;

    assert!(WindEnvironment::from_json_string(json_string).is_err());
}
