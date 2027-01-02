// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the inflow corrections in the complete sail model, which are applied to the freestream,
//! relative to the linear motion of the ship, so that they give the same result however the
//! velocity of the ship is given, and follow the heading of the ship.

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;

use stormath::frame::{FramePoint, FrameVector, RigidBodyVelocity};

use crate::common_utils::frames::Body;
use crate::common_utils::motion::{MotionInput, PoseInput, VelocityInput};
use crate::common_utils::simulation_mode::Dynamic;
use crate::lifting_line::complete_sail_model::CompleteSailModel;
use crate::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder;
use crate::lifting_line::simulation_builder::{
    SimulationBuilder, SimulationSettings, QuasiSteadySettings, DynamicSettings
};
use crate::lifting_line::solvers::{SolverBuilder, linearized::Linearized};
use crate::line_force_model::builder::LineForceModelBuilder;
use crate::line_force_model::builder::single_wing::WingBuilder;
use crate::section_models::SectionModel;
use crate::section_models::foil::Foil;
use crate::wind::environment::WindEnvironment;
use crate::inflow_corrections::InflowCorrectionsBuilder;
use crate::inflow_corrections::tables::InflowCorrectionsSingleDirection;
use crate::wind::wind_condition::WindCondition;
use crate::test_utils::tolerance;

const SHIP_SPEED: Float = 6.0;
const TIME_STEP: Float = 0.5;

/// Corrections that vary with the apparent wind direction and the height, for two sails
fn inflow_corrections() -> InflowCorrectionsBuilder {
    let single_direction = |magnitude: Float, angle: Float| InflowCorrectionsSingleDirection {
        height_values: vec![5.0, 35.0, 5.0, 35.0],
        magnitude_corrections: vec![magnitude, 1.1 * magnitude, 0.9 * magnitude, magnitude],
        angle_corrections: vec![
            Float::to_radians(angle), 0.0, Float::to_radians(-angle), Float::to_radians(2.0)
        ],
        wing_indices: vec![0..2, 2..4],
    };

    serde_json::from_value(serde_json::json!({
        "apparent_wind_directions": [-Float::to_radians(180.0), 0.0, Float::to_radians(180.0)],
        "corrections": [
            single_direction(0.6, -4.0),
            single_direction(1.3, 6.0),
            single_direction(0.6, -4.0),
        ],
        "width": 8.0,
    })).unwrap()
}

fn model() -> CompleteSailModel<Dynamic> {
    model_with_settings(linearized_settings())
}

fn model_with_settings(simulation_settings: SimulationSettings) -> CompleteSailModel<Dynamic> {
    let mut line_force_model = LineForceModelBuilder::new(8);

    for x in [-20.0, 20.0] {
        line_force_model.add_wing(WingBuilder {
            section_points: vec![
                SpatialVector::from([x, 0.0, 5.0]),
                SpatialVector::from([x, 0.0, 35.0]),
            ],
            chord_vectors: vec![SpatialVector::from([8.0, 0.0, 0.0]); 2],
            section_model: SectionModel::SingleElementFoil(Foil::default()),
            ..Default::default()
        });
    }

    let mut model = CompleteSailModelBuilder {
        lifting_line_simulation: SimulationBuilder::new(line_force_model, simulation_settings),
        wind_environment: WindEnvironment::default(),
        controller: None,
        inflow_corrections: Some(inflow_corrections()),
        settings: Default::default(),
    }.build().unwrap();

    model.set_local_wing_angles(&[Float::to_radians(-30.0), Float::to_radians(-25.0)]);

    model
}

fn wind_condition(direction: Float) -> WindCondition {
    WindCondition::new_constant(direction, 8.0)
}

fn relative_difference(a: SpatialVector, b: SpatialVector) -> Float {
    (a - b).length() / a.length().max(b.length())
}

/// Quasi-steady settings with the linearized solver, which converges in each time step, so that
/// the results do not depend on the history of the solver
fn linearized_settings() -> SimulationSettings {
    SimulationSettings::QuasiSteady(QuasiSteadySettings {
        solver: Some(SolverBuilder::Linearized(Linearized::default())),
        ..Default::default()
    })
}

#[test]
/// The ship velocity given as a ship speed (reference frame velocity), as a change in the
/// pose with finite difference velocities, and as part of an apparent wind with a fixed frame, all
/// give the same felt velocity, and must therefore give the same corrected forces
fn ship_velocity_given_in_different_ways_gives_the_same_corrected_forces() {
    let wind = wind_condition(Float::to_radians(50.0));

    // The ship speed
    let mut model_speed = model();

    let ship_velocity = model_speed.reference_frame_velocity_from_ship_speed(SHIP_SPEED).raw();

    let from_ship_speed = model_speed.do_step(0.0, TIME_STEP, &wind, SHIP_SPEED)
        .integrated_forces_sum();

    // A translation that changes with the ship velocity, and no ship speed
    let mut model_translation = model();

    let mut from_translation = SpatialVector::default();

    for step in 1..=2 {
        let time = step as Float * TIME_STEP;

        let rotation_type = model_translation.lifting_line_simulation.line_force_model.rotation_type;

        model_translation.set_motion(MotionInput::finite_difference(PoseInput::from_euler_angles(
            time * ship_velocity,
            SpatialVector::default(),
            rotation_type,
        ))).unwrap();

        from_translation = model_translation.do_step(time, TIME_STEP, &wind, 0.0)
            .integrated_forces_sum();
    }

    // The apparent wind as the freestream, with a fixed frame. The corrections are applied to the
    // freestream by the complete sail model, so they are applied here in the same way, for the
    // motion of the simulation, which is at rest
    let mut model_apparent_wind = model();

    let mut apparent_wind: Vec<SpatialVector> = model_apparent_wind.true_wind_velocity(&wind, 0.0)
        .iter()
        .map(|velocity| *velocity - ship_velocity)
        .collect();

    let motion = model_apparent_wind.lifting_line_simulation.motion_preview(TIME_STEP, FrameVector::zero());

    model_apparent_wind.apply_inflow_corrections(&mut apparent_wind, &motion);

    let from_apparent_wind = model_apparent_wind.lifting_line_simulation
        .do_step(0.0, TIME_STEP, &apparent_wind, FrameVector::zero())
        .integrated_forces_sum();

    assert!(from_ship_speed.length() > 0.0);

    for (name, force) in [("translation", from_translation), ("apparent wind", from_apparent_wind)] {
        assert!(
            relative_difference(from_ship_speed, force) < tolerance(1e-9, 1e-4),
            "ship speed: {:?}, {}: {:?}", from_ship_speed, name, force
        );
    }
}

#[test]
/// The corrections are defined relative to the ship, so rotating the ship (heading) and the
/// wind together, and moving the ship vertically, gives the same body-frame forces as the identity
/// pose
fn rotated_and_translated_ship_gives_the_same_corrected_forces() {
    let wind_direction = Float::to_radians(50.0);

    let mut identity_model = model();

    let identity_result = identity_model.do_step(0.0, TIME_STEP, &wind_condition(wind_direction), SHIP_SPEED);

    for heading in [Float::to_radians(40.0), Float::to_radians(-120.0)] {
        let mut rotated_model = model();

        let rotation_type = rotated_model.lifting_line_simulation.line_force_model.rotation_type;

        rotated_model.set_motion(MotionInput::static_pose(PoseInput::from_euler_angles(
            SpatialVector::new(3.0, -2.0, 4.0),
            SpatialVector::new(0.0, 0.0, heading),
            rotation_type,
        ))).unwrap();

        // The wind direction is measured clockwise seen from above, while a positive heading is
        // anti-clockwise, so the wind relative to the ship is unchanged with this direction
        let rotated_result = rotated_model.do_step(
            0.0, TIME_STEP, &wind_condition(wind_direction - heading), SHIP_SPEED
        );

        for wing_index in 0..2 {
            let identity_force = identity_result.integrated_forces[wing_index].total;
            let rotated_force = rotated_result.integrated_forces[wing_index].total;

            assert!(
                relative_difference(identity_force, rotated_force) < tolerance(1e-9, 1e-4),
                "heading: {}, wing: {}, identity: {:?}, rotated: {:?}",
                heading.to_degrees(), wing_index, identity_force, rotated_force
            );
        }
    }
}

#[test]
/// The corrections change the forces, so that the tests above are meaningful
fn corrections_change_the_forces() {
    let wind = wind_condition(Float::to_radians(50.0));

    let mut with_corrections = model();
    let mut without_corrections = model();

    without_corrections.inflow_corrections = None;

    let force_with = with_corrections.do_step(0.0, TIME_STEP, &wind, SHIP_SPEED).integrated_forces_sum();
    let force_without = without_corrections.do_step(0.0, TIME_STEP, &wind, SHIP_SPEED).integrated_forces_sum();

    assert!(relative_difference(force_with, force_without) > 0.05);
}

#[test]
/// All linear motion is corrected, however it is given: a heaving and swaying ship with finite
/// difference velocities gives the same corrected freestream as the same velocity given directly
fn linear_motion_is_corrected_however_it_is_given() {
    let wind = wind_condition(Float::to_radians(50.0));

    let linear_velocity = SpatialVector::new(0.0, 1.5, -0.8);
    let pose = |time: Float| PoseInput::from_euler_angles(
        time * linear_velocity, SpatialVector::default(), Default::default()
    );

    let mut model_finite_difference = model();
    let mut model_given = model();

    model_finite_difference.set_motion(MotionInput::static_pose(pose(0.0))).unwrap();
    model_finite_difference.do_step(0.0, TIME_STEP, &wind, SHIP_SPEED);
    model_finite_difference.set_motion(MotionInput::finite_difference(pose(TIME_STEP))).unwrap();

    let ship_velocity = model_given.reference_frame_velocity_from_ship_speed(SHIP_SPEED).raw();

    model_given.set_motion(MotionInput::given(
        pose(TIME_STEP),
        VelocityInput::Body(RigidBodyVelocity {
            linear: FrameVector::<Body>::from_raw(ship_velocity + linear_velocity),
            angular: FrameVector::zero(),
        })
    )).unwrap();

    let from_finite_difference = model_finite_difference.freestream_velocity(&wind, TIME_STEP, TIME_STEP, SHIP_SPEED);
    let from_given = model_given.freestream_velocity(&wind, TIME_STEP, TIME_STEP, SHIP_SPEED);

    let true_wind = model_given.true_wind_velocity(&wind, TIME_STEP);

    for ((finite_difference, given), true_wind) in from_finite_difference.iter().zip(&from_given).zip(&true_wind) {
        assert!((*finite_difference - *given).length() < tolerance(1e-9, 1e-4));
        assert!((*given - *true_wind).length() > 0.1);
    }

    // The heave and sway change the corrected freestream, as they are part of the corrected
    // relative velocity
    let mut model_without_motion = model();

    let without_motion = model_without_motion.freestream_velocity(&wind, TIME_STEP, TIME_STEP, SHIP_SPEED);

    assert!((without_motion[0] - from_given[0]).length() > 1e-3);
}

#[test]
/// The velocity from the rotation of the ship is not corrected: an angular velocity does not
/// change the corrected freestream
fn rotational_motion_is_not_corrected() {
    let wind = wind_condition(Float::to_radians(50.0));

    let pose = PoseInput::from_euler_angles(
        SpatialVector::default(), SpatialVector::new(0.1, 0.0, 0.0), Default::default()
    );

    let freestream = |angular_velocity: SpatialVector| {
        let mut model = model();

        let ship_velocity = model.reference_frame_velocity_from_ship_speed(SHIP_SPEED).raw();

        model.set_motion(MotionInput::given(
            pose,
            VelocityInput::World(RigidBodyVelocity {
                linear: FrameVector::from_raw(ship_velocity),
                angular: FrameVector::from_raw(angular_velocity),
            })
        )).unwrap();

        model.freestream_velocity(&wind, 0.0, TIME_STEP, SHIP_SPEED)
    };

    let without_rotation = freestream(SpatialVector::default());
    let with_rotation = freestream(SpatialVector::new(0.4, 0.1, 0.05));

    for (a, b) in without_rotation.iter().zip(&with_rotation) {
        assert!((*a - *b).length() < 1e-12);
    }
}

#[test]
/// With a dynamic wake, the corrections are applied at the wake points too, and go smoothly to the
/// true wind downstream, so that there is no jump between the control points and the wake
fn dynamic_wake_gets_a_smooth_correction() {
    let wind = wind_condition(Float::to_radians(50.0));

    let mut model = model_with_settings(SimulationSettings::Dynamic(DynamicSettings::default()));

    for step in 0..20 {
        model.do_step(step as Float * TIME_STEP, TIME_STEP, &wind, SHIP_SPEED);
    }

    let points = model.lifting_line_simulation.get_freestream_velocity_points();
    let true_wind = model.true_wind_velocity(&wind, 0.0);
    let corrected = model.freestream_velocity(&wind, 0.0, TIME_STEP, SHIP_SPEED);

    let nr_ctrl_points = model.lifting_line_simulation.line_force_model.nr_span_lines();

    assert!(points.len() > nr_ctrl_points);

    let corrections = model.inflow_corrections.as_ref().unwrap();

    let mut nr_corrected_wake_points = 0;

    for ((point, true_wind), corrected) in points.iter().zip(&true_wind).zip(&corrected).skip(nr_ctrl_points) {
        let weights = corrections.wing_weights(
            corrections.pose().inverse().apply_point(FramePoint::from_raw(*point))
        );

        let max_weight = weights.iter().cloned().fold(0.0, Float::max);

        let difference = (*corrected - *true_wind).length();

        // The change is bounded by the weight, as the corrections are at most 30 % and 6 degrees
        assert!(difference <= max_weight * 0.5 * true_wind.length().max(10.0) + 1e-9);

        if difference > 1e-3 {
            nr_corrected_wake_points += 1;
        }
    }

    assert!(nr_corrected_wake_points > 0);
}
