// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the motion from changing local wing angles (see `plans/motion_rework.md`, "Wing
//! rotation axis and wing angle motion").
//!
//! A local wing angle that changes from one time step to the next rotates the wing around its
//! rotation axis (point `p_k` and direction `a_k`) with the wing angle rate `ω_k`, which gives the
//! velocity `ω_k a_k × (x − p_k)` at a point `x` on the wing, relative to the body. The felt
//! velocity is reduced by this velocity. The velocity is zero on the axis, i.e., at the control
//! points of a straight wing with the default axis.
//!
//! All the wings in these tests have vertical axes, so the velocity is written out with
//! `ẑ × d = (−d_y, d_x, 0)`, independently of the code that computes it.

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;
use stormath::consts::PI;
use stormath::frame::FrameVector;

use crate::common_utils::frames::World;
use crate::controller::builder::ControllerBuilder;
use crate::controller::measurements::SpanwiseMeasurementBuilder;
use crate::controller::set_points::ControllerSetPointsBuilder;
use crate::common_utils::simulation_mode::Dynamic;
use crate::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder;
use crate::lifting_line::simulation_builder::{
    SimulationBuilder,
    SimulationSettings,
    QuasiSteadySettings,
};
use crate::line_force_model::builder::LineForceModelBuilder;
use crate::line_force_model::builder::single_wing::WingBuilder;
use crate::line_force_model::geometry::WingRotationAxis;
use crate::line_force_model::added_mass::AddedMass;
use crate::section_models::SectionModel;
use crate::section_models::foil::Foil;
use crate::section_models::rotating_cylinder::RotatingCylinder;
use crate::wind::environment::WindEnvironment;
use crate::wind::wind_condition::WindCondition;
use crate::test_utils::tolerance;

/// The velocity `rate ẑ × (point − axis_point)` of a point on a wing that rotates around a vertical
/// axis through `axis_point`
fn velocity_around_vertical_axis(rate: Float, point: SpatialVector, axis_point: SpatialVector) -> SpatialVector {
    let d = point - axis_point;

    SpatialVector::new(-rate * d[1], rate * d[0], 0.0)
}

fn foil() -> SectionModel {
    SectionModel::SingleElementFoil(Foil {
        cl_zero_angle: 0.3,
        ..Default::default()
    })
}

/// Three wings with vertical rotation axes: a straight wing with the default axis, a wing with a
/// kink with the default axis, and a straight wing with an axis away from the wing. Returns the
/// builder and the point of the axis of each wing.
fn three_wings() -> (LineForceModelBuilder, [SpatialVector; 3]) {
    let mut builder = LineForceModelBuilder::new(6);

    builder.add_wing(WingBuilder {
        section_points: vec![SpatialVector::new(-20.0, 0.0, 5.0), SpatialVector::new(-20.0, 0.0, 35.0)],
        chord_vectors: vec![SpatialVector::new(6.0, 0.0, 0.0); 2],
        section_model: foil(),
        ..Default::default()
    });

    builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::new(0.0, 0.0, 5.0),
            SpatialVector::new(0.0, 0.0, 20.0),
            SpatialVector::new(3.0, 1.0, 32.0),
        ],
        chord_vectors: vec![SpatialVector::new(6.0, 0.0, 0.0); 3],
        section_model: foil(),
        ..Default::default()
    });

    let offset_axis_point = SpatialVector::new(24.0, 1.0, 0.0);

    builder.add_wing(WingBuilder {
        section_points: vec![SpatialVector::new(20.0, 0.0, 5.0), SpatialVector::new(20.0, 0.0, 35.0)],
        chord_vectors: vec![SpatialVector::new(6.0, 0.0, 0.0); 2],
        section_model: foil(),
        rotation_axis: Some(WingRotationAxis {
            point: stormath::frame::FramePoint::from_raw(offset_axis_point),
            direction: FrameVector::new(0.0, 0.0, 1.0),
        }),
        ..Default::default()
    });

    let axis_points = [
        SpatialVector::new(-20.0, 0.0, 5.0),
        SpatialVector::new(0.0, 0.0, 5.0),
        offset_axis_point,
    ];

    (builder, axis_points)
}

#[test]
/// A change of the local wing angles between two time steps gives the wing angle rates, and the
/// felt velocity at the control points and the span points is reduced by the velocity of the
/// points around the rotation axis of each wing. The straight wing with the default axis gets no
/// velocity at its control points, while the wing with a kink and the wing with an offset axis do.
/// The pose has a heading, so that the velocity is checked in body axes.
fn wing_angle_rate_gives_the_velocity_of_the_rotating_wings() {
    let (mut builder, axis_points) = three_wings();

    let heading: Float = 0.4;

    builder.local_wing_angles = vec![0.1, 0.2, -0.1];
    builder.rotation = SpatialVector::new(0.0, 0.0, heading);
    builder.translation = SpatialVector::new(3.0, -2.0, 0.0);

    let mut simulation = SimulationBuilder::new(
        builder, SimulationSettings::QuasiSteady(QuasiSteadySettings::default())
    ).build().unwrap();

    let time_step = 0.5;
    let new_wing_angles = [0.15, 0.3, -0.05];
    let expected_rates = [0.1, 0.2, 0.1];

    simulation.line_force_model.set_local_wing_angles(&new_wing_angles);

    let wind = SpatialVector::new(-8.0, 3.0, 0.0);

    // The wind in body axes, rotated by the heading in the opposite direction
    let (sin, cos) = heading.sin_cos();
    let wind_body = SpatialVector::new(cos * wind[0] + sin * wind[1], -sin * wind[0] + cos * wind[1], 0.0);

    let nr_points = simulation.get_freestream_velocity_points().len();

    let result = simulation.do_step(0.0, time_step, &vec![wind; nr_points], FrameVector::zero());

    let tol = tolerance(1e-12, 1e-5);

    for (rate, expected) in result.motion.wing_angle_rates.iter().zip(expected_rates) {
        assert!((rate - expected).abs() < tol, "rate: {}, expected: {}", rate, expected);
    }

    let model = &simulation.line_force_model;

    // Control points
    let mut largest_wing_velocity = [0.0 as Float; 3];

    for i in 0..model.nr_span_lines() {
        let wing_index = model.wing_index_from_global(i);

        let wing_velocity = velocity_around_vertical_axis(
            expected_rates[wing_index], result.ctrl_points[i], axis_points[wing_index]
        );

        let expected = wind_body - wing_velocity;

        let felt_velocity = result.solver_input_ctrl_points_velocity[i];

        assert!(
            (felt_velocity - expected).length() < tol * wind.length(),
            "wing {}, control point {}: felt velocity {:?}, expected {:?}",
            wing_index, i, felt_velocity, expected
        );

        largest_wing_velocity[wing_index] = largest_wing_velocity[wing_index].max(wing_velocity.length());
    }

    // The straight wing with the default axis has its control points on the axis
    assert!(largest_wing_velocity[0] < tol);
    assert!(largest_wing_velocity[1] > 0.1);
    assert!(largest_wing_velocity[2] > 0.1);

    // Span points, in still air, so that the felt velocity is only from the motion
    let span_points_felt_velocity = model.felt_span_points_freestream_velocity(
        &vec![FrameVector::<World>::zero(); model.body_geometry.span_points.len()],
        &result.motion,
    );

    let mut span_point_index = 0;

    for (wing_index, wing_range) in model.wing_indices.iter().enumerate() {
        for _ in 0..wing_range.len() + 1 {
            let expected = -velocity_around_vertical_axis(
                expected_rates[wing_index],
                model.body_geometry.span_points[span_point_index].raw(),
                axis_points[wing_index],
            );

            let felt_velocity = span_points_felt_velocity[span_point_index].raw();

            assert!(
                (felt_velocity - expected).length() < tol,
                "wing {}, span point {}: felt velocity {:?}, expected {:?}",
                wing_index, span_point_index, felt_velocity, expected
            );

            span_point_index += 1;
        }
    }
}

#[test]
/// Unchanged wing angles give zero wing angle rates, also when the wing angles are not zero, and
/// a step without a change after a step with a change gives zero rates again
fn unchanged_wing_angles_give_zero_rates() {
    let (mut builder, _) = three_wings();

    builder.local_wing_angles = vec![0.1, 0.2, -0.1];

    let mut simulation = SimulationBuilder::new(
        builder, SimulationSettings::QuasiSteady(QuasiSteadySettings::default())
    ).build().unwrap();

    let wind = SpatialVector::new(-8.0, 3.0, 0.0);
    let nr_points = simulation.get_freestream_velocity_points().len();
    let freestream = vec![wind; nr_points];

    let result = simulation.do_step(0.0, 0.5, &freestream, FrameVector::zero());
    assert_eq!(result.motion.wing_angle_rates, vec![0.0; 3]);

    simulation.line_force_model.set_local_wing_angles(&[0.1, 0.3, -0.1]);

    let result = simulation.do_step(0.5, 0.5, &freestream, FrameVector::zero());
    assert!(result.motion.wing_angle_rates[1] > 0.0);

    let result = simulation.do_step(1.0, 0.5, &freestream, FrameVector::zero());
    assert_eq!(result.motion.wing_angle_rates, vec![0.0; 3]);
}

#[test]
/// Wing angles that are set as initial values, with `set_initial_local_wing_angles`, give zero wing
/// angle rates in the first time step, and the same result as the same angles in the builder,
/// also for a kinked wing and a wing with an offset axis. A later change gives a wing angle rate
/// from the initial angles, unwrapped across ±π.
fn initial_wing_angles_give_zero_rates() {
    let initial_angles = [0.1, 0.2, (179.0 as Float).to_radians()];

    let build = |builder_angles: Vec<Float>| {
        let (mut builder, _) = three_wings();

        builder.local_wing_angles = builder_angles;

        SimulationBuilder::new(
            builder, SimulationSettings::QuasiSteady(QuasiSteadySettings::default())
        ).build().unwrap()
    };

    let mut with_builder_angles = build(initial_angles.to_vec());
    let mut with_initial_angles = build(Vec::new());

    with_initial_angles.set_initial_local_wing_angles(&initial_angles);

    let wind = SpatialVector::new(-8.0, 3.0, 0.0);
    let freestream = vec![wind; with_initial_angles.get_freestream_velocity_points().len()];

    let expected = with_builder_angles.do_step(0.0, TIME_STEP, &freestream, FrameVector::zero());
    let result = with_initial_angles.do_step(0.0, TIME_STEP, &freestream, FrameVector::zero());

    assert_eq!(result.motion.wing_angle_rates, vec![0.0; 3]);

    let force_error = (
        result.integrated_forces_sum() - expected.integrated_forces_sum()
    ).length();

    assert!(
        force_error <= tolerance(1e-12, 1e-5) * expected.integrated_forces_sum().length(),
        "force {:?}, expected {:?}", result.integrated_forces_sum(), expected.integrated_forces_sum()
    );

    // A change from 179° to −179° is a change of 2°, not −358°
    let new_angles = [0.1, 0.25, (-179.0 as Float).to_radians()];

    with_initial_angles.line_force_model.set_local_wing_angles(&new_angles);

    let result = with_initial_angles.do_step(TIME_STEP, TIME_STEP, &freestream, FrameVector::zero());

    let expected_rates = [0.0, 0.05 / TIME_STEP, (2.0 as Float).to_radians() / TIME_STEP];

    for (rate, expected_rate) in result.motion.wing_angle_rates.iter().zip(expected_rates) {
        assert!(
            (rate - expected_rate).abs() < tolerance(1e-9, 1e-4),
            "wing angle rates {:?}, expected {:?}", result.motion.wing_angle_rates, expected_rates
        );
    }

    // The rates are passed on to the force calculations, for the gyroscopic moment
    assert_eq!(result.force_input.wing_angle_rates, result.motion.wing_angle_rates);
}

// ------------------------------------------------------------------------------------------------
// Added mass on a wing that rotates around an offset axis
// ------------------------------------------------------------------------------------------------

/// The wing angle rate gives `Ω h = 1e-3` with double precision. With single precision, the
/// round-off in the felt velocity is amplified by `1 / (Ω h)` in the acceleration, so a larger rate
/// is used.
const WING_ANGLE_RATE: Float = tolerance(0.01, 0.1);
const TIME_STEP: Float = 0.1;
const DIAMETER: Float = 2.0;
const HEIGHT: Float = 10.0;
const NR_SECTIONS: usize = 8;
const ADDED_MASS_COEFFICIENT: Float = 1.0;
const NR_STEPS: usize = 12;

fn rotor_base() -> SpatialVector {
    SpatialVector::new(10.0, 4.0, 2.0)
}

/// The rotation axis of the rotor, away from the rotor
fn offset_axis_point() -> SpatialVector {
    SpatialVector::new(14.0, 1.0, 0.0)
}

#[test]
/// A rotor without spin (no circulation) on a body at rest, in calm air, with a local wing angle
/// that increases with a constant rate `Ω` around a vertical axis away from the rotor, so that the
/// sections move on circles around the axis with the velocity `V = Ω ẑ × (x − p)`.
///
/// The felt velocity is `u = −V`, and as in the steady turn (see `added_mass_steady_turn.rs`), the
/// flow acceleration following the moving control point is `a = Ω ẑ × u`, so the added mass force,
/// with `C_n = C_c = C`, is `F = −C m_ref (Ω ẑ × V)`. This checks that the acceleration of the
/// added mass includes the motion from the wing angle rate.
fn added_mass_on_a_wing_rotating_around_an_offset_axis() {
    let base = rotor_base();

    let mut builder = LineForceModelBuilder::new(NR_SECTIONS);

    builder.add_wing(WingBuilder {
        section_points: vec![base, base + SpatialVector::new(0.0, 0.0, HEIGHT)],
        chord_vectors: vec![SpatialVector::new(DIAMETER, 0.0, 0.0); 2],
        section_model: SectionModel::RotatingCylinder(RotatingCylinder::default()),
        added_mass: AddedMass {
            normal_coefficient: ADDED_MASS_COEFFICIENT,
            chordwise_coefficient: ADDED_MASS_COEFFICIENT,
        },
        rotation_axis: Some(WingRotationAxis {
            point: stormath::frame::FramePoint::from_raw(offset_axis_point()),
            direction: FrameVector::new(0.0, 0.0, 1.0),
        }),
        ..Default::default()
    });

    // No spin
    builder.internal_states = vec![0.0];

    let mut simulation = SimulationBuilder::new(
        builder, SimulationSettings::QuasiSteady(QuasiSteadySettings::default())
    ).build().unwrap();

    let reference_mass = 1.225 * PI * DIAMETER.powi(2) / 4.0 * HEIGHT / NR_SECTIONS as Float;

    // The truncation error of the second-order backward difference for a uniformly rotating
    // vector is (Ω h)² / 3 relative, see `added_mass_steady_turn.rs`
    let truncation_error_estimate = (WING_ANGLE_RATE * TIME_STEP).powi(2) / 3.0;
    let relative_tolerance = tolerance(2.0 * truncation_error_estimate, 1e-2);

    for step in 0..NR_STEPS {
        let time = step as Float * TIME_STEP;

        // The initial wing angle is zero, so the rate is the same in all steps
        simulation.line_force_model.set_local_wing_angles(
            &[WING_ANGLE_RATE * (step + 1) as Float * TIME_STEP]
        );

        // Calm air
        let freestream = vec![SpatialVector::default(); simulation.get_freestream_velocity_points().len()];

        let result = simulation.do_step(time, TIME_STEP, &freestream, FrameVector::zero());

        for i in 0..result.ctrl_points.len() {
            let section_velocity = velocity_around_vertical_axis(
                WING_ANGLE_RATE, result.ctrl_points[i], offset_axis_point()
            );

            assert!(
                (result.force_input.velocity[i] + section_velocity).length() <
                    tolerance(1e-9, 1e-5) * section_velocity.length(),
                "step {}: felt velocity {:?}, expected {:?}",
                step, result.force_input.velocity[i], -section_velocity
            );

            // The first two time steps have no history, and therefore zero acceleration
            if step < 2 {
                continue;
            }

            let expected = -ADDED_MASS_COEFFICIENT * reference_mass *
                velocity_around_vertical_axis(WING_ANGLE_RATE, section_velocity, SpatialVector::default());

            let added_mass = result.sectional_forces.added_mass[i];

            let error = (added_mass - expected).length() / expected.length();

            assert!(
                error < relative_tolerance,
                "step {}, element {}: added mass force {:?}, expected {:?}, relative error {:e}",
                step, i, added_mass, expected, error
            );
        }
    }
}

// ------------------------------------------------------------------------------------------------
// Controller with a rate limit
// ------------------------------------------------------------------------------------------------

#[test]
/// A controller with a limit on the change rate of the local wing angles, updated in every time
/// step, never gives a wing angle rate above the limit, as the limit is applied over the time since
/// the last update. The limit must be reached in some steps, so that the test is relevant.
fn controller_rate_limit_limits_the_wing_angle_rate() {
    let max_change_rate = Float::to_radians(5.0);

    let set_points = ControllerSetPointsBuilder {
        apparent_wind_directions_data: vec![-Float::to_radians(180.0), Float::to_radians(180.0)],
        angle_of_attack_data: Some(vec![Float::to_radians(10.0); 2]),
        max_local_wing_angle_change_rate: Some(max_change_rate),
        ..Default::default()
    };

    let (line_force_model, _) = three_wings();

    let mut model = CompleteSailModelBuilder {
        lifting_line_simulation: SimulationBuilder::new(
            line_force_model, SimulationSettings::QuasiSteady(QuasiSteadySettings::default())
        ),
        wind_environment: WindEnvironment::default(),
        controller: Some(ControllerBuilder {
            set_points: vec![set_points; 3],
            spanwise_measurement: SpanwiseMeasurementBuilder::default(),
            time_steps_between_updates: 1,
            start_time: 0.0,
            moving_average_window_size: None,
            use_input_velocity_for_apparent_wind_direction: false,
        }),
        settings: Default::default(),
        inflow_corrections: None,
    }.build::<Dynamic>().unwrap();

    let wind = WindCondition::new_constant(Float::to_radians(60.0), 8.0);
    let ship_speed = 5.0;
    let time_step = 0.25;

    let mut largest_rate: Float = 0.0;

    for step in 0..20 {
        let time = step as Float * time_step;

        model.apply_controller_based_on_wind_condition(time, time_step, &wind, ship_speed, 1.0);

        let result = model.do_step(time, time_step, &wind, ship_speed);

        for rate in &result.motion.wing_angle_rates {
            assert!(
                rate.abs() <= max_change_rate * (1.0 + tolerance(1e-9, 1e-5)),
                "step {}: wing angle rate {} above the limit {}", step, rate, max_change_rate
            );

            largest_rate = largest_rate.max(rate.abs());
        }
    }

    assert!(
        largest_rate > 0.99 * max_change_rate,
        "The rate limit is never reached: largest rate {}", largest_rate
    );
}

// ------------------------------------------------------------------------------------------------
// Other uses of the wing axis: controller measurement and gyroscopic moments
// ------------------------------------------------------------------------------------------------

#[test]
/// With a rotation axis that differs from the span direction, the apparent wind direction of the
/// controller is measured around the stored axis: setting the local wing angle to the measured
/// direction turns the chord into the direction of the velocity, in the plane normal to the axis.
/// The gyroscopic moments still use the span direction as the spin axis of the rotor.
fn controller_uses_the_stored_axis_and_gyroscopic_moments_use_the_span() {
    use crate::controller::measurements::apparent_wind_directions_around_wing_axes;
    use crate::line_force_model::gyroscopic_moment::GyroscopicMoment;

    let axis_direction = SpatialVector::new(0.3, -0.2, 1.0).normalize();
    let moment_of_inertia = 1000.0;
    let revolutions_per_second = 2.0;

    let mut builder = LineForceModelBuilder::new(4);

    builder.add_wing(WingBuilder {
        section_points: vec![SpatialVector::new(0.0, 0.0, 0.0), SpatialVector::new(0.0, 0.0, 10.0)],
        chord_vectors: vec![SpatialVector::new(2.0, 0.0, 0.0); 2],
        section_model: SectionModel::RotatingCylinder(RotatingCylinder::default()),
        gyroscopic_moment: GyroscopicMoment { moment_of_inertia },
        rotation_axis: Some(WingRotationAxis {
            point: stormath::frame::FramePoint::origin(),
            direction: FrameVector::from_raw(axis_direction),
        }),
        ..Default::default()
    });

    builder.internal_states = vec![revolutions_per_second];

    let mut model = builder.build().unwrap();

    let tol = tolerance(1e-10, 1e-4);

    // Controller measurement
    let velocity = SpatialVector::new(-3.0, 4.0, 0.5);

    let direction = apparent_wind_directions_around_wing_axes(
        &vec![velocity; model.nr_span_lines()], &model
    )[0];

    // The angle around the span direction (z) is different, so the test separates the two
    let direction_around_span = velocity[1].atan2(velocity[0]);

    assert!((direction - direction_around_span).abs() > 0.01);

    model.set_local_wing_angles(&[direction]);

    let chord_in_plane = model.body_geometry.chord_vectors[0].raw().project_on_plane(axis_direction);
    let velocity_in_plane = velocity.project_on_plane(axis_direction);

    assert!(
        chord_in_plane.normalize().cross(velocity_in_plane.normalize()).length() < tol &&
        chord_in_plane.dot(velocity_in_plane) > 0.0,
        "chord {:?} is not along the velocity {:?} in the plane normal to the axis",
        chord_in_plane, velocity_in_plane
    );

    // Gyroscopic moments, without a wing angle, so that the span is vertical
    model.set_local_wing_angles(&[0.0]);

    let angular_velocity = SpatialVector::new(0.1, -0.05, 0.02);

    let moment: SpatialVector = model.sectional_gyroscopic_moments(angular_velocity, &[]).iter()
        .fold(SpatialVector::default(), |sum, moment| sum + *moment);

    let angular_momentum = moment_of_inertia * 2.0 * PI * revolutions_per_second;

    let expected = angular_momentum * SpatialVector::new(0.0, 0.0, 1.0).cross(angular_velocity);
    let around_axis = angular_momentum * axis_direction.cross(angular_velocity);

    assert!((moment - expected).length() < tol * expected.length(), "{:?} {:?}", moment, expected);
    assert!((around_axis - expected).length() > 0.1 * expected.length());
}
