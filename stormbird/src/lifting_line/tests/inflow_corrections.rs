// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the inflow corrections in the complete sail model, which are applied to the felt
//! translational velocity, relative to the ship (bugs 6 and 11 in plans/motion_rework.md)

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;

use crate::common_utils::motion::{MotionInput, PoseInput};
use crate::common_utils::simulation_mode::Dynamic;
use crate::lifting_line::complete_sail_model::CompleteSailModel;
use crate::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder;
use crate::lifting_line::simulation_builder::{SimulationBuilder, SimulationSettings, QuasiSteadySettings};
use crate::lifting_line::solvers::{SolverBuilder, linearized::Linearized};
use crate::line_force_model::builder::LineForceModelBuilder;
use crate::line_force_model::builder::single_wing::WingBuilder;
use crate::section_models::SectionModel;
use crate::section_models::foil::Foil;
use crate::wind::environment::WindEnvironment;
use crate::wind::inflow_corrections::{InflowCorrections, InflowCorrectionsSingleDirection};
use crate::wind::wind_condition::WindCondition;
use crate::test_utils::tolerance;

const SHIP_SPEED: Float = 6.0;
const TIME_STEP: Float = 0.5;

/// Corrections that vary with the apparent wind direction and the height, for two sails
fn inflow_corrections() -> InflowCorrections {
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
    })).unwrap()
}

fn model() -> CompleteSailModel<Dynamic> {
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

    let wind_environment = WindEnvironment {
        inflow_corrections: Some(inflow_corrections()),
        ..Default::default()
    };

    let mut model = CompleteSailModelBuilder {
        lifting_line_simulation: SimulationBuilder::new(line_force_model, linearized_settings()),
        wind_environment,
        controller: None,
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
/// Bug 6: the ship velocity given as a ship speed (reference frame velocity), as a change in the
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

    // The apparent wind as the freestream, with a fixed frame
    let mut model_apparent_wind = model();

    let apparent_wind: Vec<SpatialVector> = model_apparent_wind.freestream_velocity(&wind, 0.0)
        .iter()
        .map(|velocity| *velocity - ship_velocity)
        .collect();

    let from_apparent_wind = model_apparent_wind.lifting_line_simulation
        .do_step(0.0, TIME_STEP, &apparent_wind)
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
/// Bug 11: the corrections are defined relative to the ship, so rotating the ship (heading) and the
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

    without_corrections.lifting_line_simulation.line_force_model.inflow_corrections = None;

    let force_with = with_corrections.do_step(0.0, TIME_STEP, &wind, SHIP_SPEED).integrated_forces_sum();
    let force_without = without_corrections.do_step(0.0, TIME_STEP, &wind, SHIP_SPEED).integrated_forces_sum();

    assert!(relative_difference(force_with, force_without) > 0.05);
}
