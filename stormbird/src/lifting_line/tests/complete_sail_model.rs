// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests of the complete sail model, with and without a controller

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;
use stormath::frame::FrameVector;

use crate::common_utils::motion::{BodyVelocityInput, MotionInput, PoseInput};
use crate::controller::input::ControllerInput;

use crate::controller::builder::ControllerBuilder;
use crate::controller::measurements::SpanwiseMeasurementBuilder;
use crate::controller::set_points::{ControllerSetPoints, InternalStateSetPointType};
use crate::lifting_line::complete_sail_model::CompleteSailModel;
use crate::lifting_line::complete_sail_model::builder::CompleteSailModelBuilder;
use crate::lifting_line::simulation_builder::{SimulationBuilder, SimulationSettings};
use crate::line_force_model::builder::LineForceModelBuilder;
use crate::line_force_model::builder::single_wing::WingBuilder;
use crate::line_force_model::added_mass::AddedMass;
use crate::section_models::SectionModel;
use crate::section_models::foil::Foil;
use crate::section_models::rotating_cylinder::RotatingCylinder;
use crate::wind::wind_condition::discretized_spectrum::DiscretizedSpectrum;
use crate::wind::environment::WindEnvironment;
use crate::wind::wind_condition::WindCondition;
use crate::test_utils::tolerance;

const SHIP_VELOCITY: Float = 6.0;

fn simulation_builder() -> SimulationBuilder {
    let mut line_force_model = LineForceModelBuilder::new(10);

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

    SimulationBuilder::new(line_force_model, SimulationSettings::default())
}

fn controller_builder() -> ControllerBuilder {
    let set_points = ControllerSetPoints {
        apparent_wind_directions_data: vec![-Float::to_radians(180.0), Float::to_radians(180.0)],
        angle_of_attack_data: Some(vec![Float::to_radians(10.0); 2]),
        ..Default::default()
    };

    ControllerBuilder {
        set_points: vec![set_points; 2],
        spanwise_measurement: SpanwiseMeasurementBuilder::default(),
        time_steps_between_updates: 1,
        start_time: 0.0,
        moving_average_window_size: None,
        use_input_velocity_for_apparent_wind_direction: false,
    }
}

fn model(controller: Option<ControllerBuilder>) -> CompleteSailModel {
    CompleteSailModelBuilder {
        lifting_line_simulation: simulation_builder(),
        wind_environment: WindEnvironment::default(),
        controller,
        settings: Default::default(),
    }.build().unwrap()
}

fn beam_wind() -> WindCondition {
    WindCondition::new_constant(Float::to_radians(90.0), 8.0)
}

#[test]
fn controller_and_wind_environment_are_optional_in_json() {
    let builder = CompleteSailModelBuilder {
        lifting_line_simulation: simulation_builder(),
        wind_environment: WindEnvironment::default(),
        controller: None,
        settings: Default::default(),
    };

    let mut json: serde_json::Value = serde_json::to_value(&builder).unwrap();

    let object = json.as_object_mut().unwrap();
    object.remove("controller");
    object.remove("wind_environment");
    object.remove("settings");

    let model = CompleteSailModel::new_from_string(&json.to_string()).unwrap();

    assert!(!model.has_controller());
}

#[test]
fn steady_state_without_controller_uses_the_given_wing_angles() {
    let mut model = model(None);

    let local_wing_angles = vec![Float::to_radians(5.0), Float::to_radians(-3.0)];

    model.set_local_wing_angles(&local_wing_angles);

    let result_low_loading = model.simulate_steady_state_condition(&beam_wind(), SHIP_VELOCITY, 0.2);
    let result_high_loading = model.simulate_steady_state_condition(&beam_wind(), SHIP_VELOCITY, 1.0);

    assert_eq!(model.lifting_line_simulation.line_force_model.local_wing_angles, local_wing_angles);

    // The loading has no effect without a controller
    let force_low = result_low_loading.integrated_forces_sum();
    let force_high = result_high_loading.integrated_forces_sum();

    assert!(force_low.length() > 0.0);
    assert!((force_low - force_high).length() < 1e-6 * force_low.length());

    let optimal = model.simulate_optimal_steady_state_condition(&beam_wind(), SHIP_VELOCITY, 1.0);

    assert!((optimal.integrated_forces_sum() - force_high).length() < 1e-6 * force_high.length());
}

#[test]
fn steady_state_with_controller_changes_the_wing_angles() {
    let mut model = model(Some(controller_builder()));

    model.simulate_steady_state_condition(&beam_wind(), SHIP_VELOCITY, 1.0);

    let local_wing_angles = &model.lifting_line_simulation.line_force_model.local_wing_angles;

    assert!(local_wing_angles.iter().all(|angle| angle.abs() > Float::to_radians(1.0)));
}

#[test]
fn flow_measurements_are_available_without_controller() {
    let mut model = model(None);

    let result = model.do_step(0.0, 1.0, &beam_wind(), SHIP_VELOCITY);

    let measurements = model.flow_measurements_from_simulation_result(1.0, &result);

    assert_eq!(measurements.len(), model.get_number_of_sails());
    assert!(measurements.iter().all(|measurement| measurement.velocity > 0.0));
}

#[test]
/// The freestream is the true wind only, and the ship speed becomes the reference frame velocity of
/// the simulation, along the heading of the ship
fn ship_speed_is_the_reference_frame_velocity() {
    let mut model = model(None);

    let no_wind = WindCondition::new_constant(0.0, 0.0);

    let freestream = model.freestream_velocity(&no_wind, 0.0);

    assert!(freestream.iter().all(|velocity| velocity.length() == 0.0));

    model.do_step(0.0, 0.1, &no_wind, SHIP_VELOCITY);

    // The default thrust direction is (-1, 0, 0), i.e., opposite of the default zero direction
    // vector, so the apparent wind from the ship velocity is along the zero direction vector
    let reference_frame_velocity = model.lifting_line_simulation.reference_frame_velocity().raw();

    assert!((reference_frame_velocity - SpatialVector::new(-SHIP_VELOCITY, 0.0, 0.0)).length() < 1e-12);
}

#[test]
/// The ship velocity follows the heading, but not the roll and the pitch
fn ship_velocity_is_horizontal_along_the_heading() {
    let mut model = model(None);

    let heading = Float::to_radians(30.0);

    model.set_motion(MotionInput::static_pose(PoseInput::from_euler_angles(
        SpatialVector::default(),
        SpatialVector::new(Float::to_radians(10.0), Float::to_radians(-8.0), heading),
        model.lifting_line_simulation.line_force_model.rotation_type,
    ))).unwrap();

    let reference_frame_velocity = model.reference_frame_velocity_from_ship_speed(SHIP_VELOCITY).raw();

    let expected = -SHIP_VELOCITY * SpatialVector::new(heading.cos(), heading.sin(), 0.0);

    assert!(
        (reference_frame_velocity - expected).length() < tolerance(1e-9, 1e-5),
        "U_ref: {:?}, expected: {:?}", reference_frame_velocity, expected
    );
    assert_eq!(reference_frame_velocity[2], 0.0);
}

#[test]
fn motion_input_with_a_reference_frame_velocity_is_an_error() {
    let mut model = model(None);

    let motion = MotionInput::static_pose(PoseInput::Pose(model.lifting_line_simulation.line_force_model.pose))
        .with_reference_frame_velocity(FrameVector::new(-5.0, 0.0, 0.0));

    assert!(model.set_motion(motion).is_err());
}

#[test]
/// A symmetry plane that is not normal to the up direction would be crossed by the ship velocity
fn symmetry_plane_must_be_normal_to_the_up_direction() {
    let mut builder = CompleteSailModelBuilder {
        lifting_line_simulation: simulation_builder(),
        wind_environment: WindEnvironment::default(),
        controller: None,
        settings: Default::default(),
    };

    let mut json: serde_json::Value = serde_json::to_value(&builder).unwrap();

    json["lifting_line_simulation"]["simulation_settings"]["QuasiSteady"]["wake"]["symmetry_condition"] =
        serde_json::Value::String("Z".to_string());

    assert!(CompleteSailModel::new_from_string(&json.to_string()).is_ok());

    json["lifting_line_simulation"]["simulation_settings"]["QuasiSteady"]["wake"]["symmetry_condition"] =
        serde_json::Value::String("Y".to_string());

    assert!(CompleteSailModel::new_from_string(&json.to_string()).is_err());

    builder.wind_environment.up_direction = SpatialVector::new(0.0, 0.0, -1.0);
    builder.wind_environment.wind_rotation_axis = SpatialVector::new(0.0, 0.0, 1.0);

    let mut json: serde_json::Value = serde_json::to_value(&builder).unwrap();

    json["lifting_line_simulation"]["simulation_settings"]["QuasiSteady"]["wake"]["symmetry_condition"] =
        serde_json::Value::String("Z".to_string());

    assert!(CompleteSailModel::new_from_string(&json.to_string()).is_ok());
}

fn relative_difference(a: SpatialVector, b: SpatialVector) -> Float {
    (a - b).length() / a.length().max(b.length())
}

#[test]
/// Settings that are only meaningful in the time domain should not affect the steady state, and
/// the result should not depend on earlier conditions
fn steady_state_is_independent_of_time_domain_settings_and_history() {
    let mut time_domain_controller = controller_builder();

    time_domain_controller.moving_average_window_size = Some(5);
    time_domain_controller.time_steps_between_updates = 3;
    time_domain_controller.start_time = 100.0;

    for set_points in time_domain_controller.set_points.iter_mut() {
        set_points.max_local_wing_angle_change_rate = Some(0.001);
    }

    let starboard_wind = WindCondition::new_constant(Float::to_radians(90.0), 8.0);
    let port_wind = WindCondition::new_constant(Float::to_radians(-90.0), 8.0);

    let reference = model(Some(controller_builder()))
        .simulate_steady_state_condition(&port_wind, SHIP_VELOCITY, 1.0)
        .integrated_forces_sum();

    let mut model_with_history = model(Some(time_domain_controller));

    model_with_history.simulate_steady_state_condition(&starboard_wind, SHIP_VELOCITY, 1.0);

    let with_history = model_with_history
        .simulate_steady_state_condition(&port_wind, SHIP_VELOCITY, 1.0)
        .integrated_forces_sum();

    assert!(
        relative_difference(reference, with_history) < 1e-6,
        "reference: {:?}, with history: {:?}", reference, with_history
    );

    // The controller state is not changed by the steady state simulations
    let controller = model_with_history.controller.as_ref().unwrap();

    assert_eq!(controller.time_step_index, 0);
}

#[test]
fn steady_state_neglects_gusts() {
    let mut gusty_wind = beam_wind();

    gusty_wind.parallel_gust = Some(DiscretizedSpectrum {
        frequencies: vec![0.3],
        amplitudes: vec![3.0],
        phases: vec![0.5],
    });

    let steady = model(Some(controller_builder()))
        .simulate_steady_state_condition(&beam_wind(), SHIP_VELOCITY, 1.0)
        .integrated_forces_sum();

    let with_gusts = model(Some(controller_builder()))
        .simulate_steady_state_condition(&gusty_wind, SHIP_VELOCITY, 1.0)
        .integrated_forces_sum();

    assert!(relative_difference(steady, with_gusts) < 1e-6);
}

#[test]
/// The returned steady state result should be consistent with the final settings of the sails,
/// also for rotor sails where the controller sets the internal state from the measured velocity
fn steady_state_result_matches_the_final_sail_settings() {
    let mut line_force_model = LineForceModelBuilder::new(10);

    for x in [-20.0, 20.0] {
        line_force_model.add_wing(WingBuilder {
            section_points: vec![
                SpatialVector::from([x, 0.0, 5.0]),
                SpatialVector::from([x, 0.0, 35.0]),
            ],
            chord_vectors: vec![SpatialVector::from([5.0, 0.0, 0.0]); 2],
            section_model: SectionModel::RotatingCylinder(RotatingCylinder::default()),
            ..Default::default()
        });
    }

    let set_points = ControllerSetPoints {
        apparent_wind_directions_data: vec![-Float::to_radians(180.0), Float::to_radians(180.0)],
        internal_state_data: Some(vec![3.0, 3.0]),
        internal_state_set_point_type: InternalStateSetPointType::SectionModel,
        ..Default::default()
    };

    let mut model = CompleteSailModelBuilder {
        lifting_line_simulation: SimulationBuilder::new(line_force_model, SimulationSettings::default()),
        wind_environment: WindEnvironment::default(),
        controller: Some(ControllerBuilder {
            set_points: vec![set_points; 2],
            ..controller_builder()
        }),
        settings: Default::default(),
    }.build().unwrap();

    let result = model.simulate_steady_state_condition(&beam_wind(), SHIP_VELOCITY, 1.0);

    let rerun = model.do_step(0.0, 1.0, &beam_wind(), SHIP_VELOCITY);

    assert!(
        relative_difference(result.integrated_forces_sum(), rerun.integrated_forces_sum()) < 1e-3,
        "result: {:?}, rerun: {:?}", result.integrated_forces_sum(), rerun.integrated_forces_sum()
    );
}

#[test]
/// Bug 7: the controller input from the freestream, before a time step, uses the motion of the
/// sails in that time step, so it is the same as the input measured on the felt freestream
/// velocity of the result of the time step. Before, the motion relative to the reference frame
/// (here, translation and rotation with finite differences) was left out of the freestream path.
fn controller_inputs_from_freestream_and_from_the_result_agree_with_motion() {
    let mut model = model(Some(controller_builder()));

    let rotation_type = model.lifting_line_simulation.line_force_model.rotation_type;

    let wind = beam_wind();
    let time_step = 0.5;
    let loading = 1.0;

    let mut largest_body_velocity: Float = 0.0;

    for step in 0..4 {
        let time = step as Float * time_step;

        model.set_motion(MotionInput {
            pose: PoseInput::from_euler_angles(
                SpatialVector::new(-2.0 * time, 1.0 * time, 0.3 * time),
                SpatialVector::new(0.05 * time, 0.0, Float::to_radians(5.0) * time),
                rotation_type,
            ),
            body_velocity: BodyVelocityInput::FiniteDifference,
            reference_frame_velocity: None,
        }).unwrap();

        let freestream = model.freestream_velocity(&wind, time);

        let from_freestream = model.controller_inputs_from_freestream(
            time_step, loading, SHIP_VELOCITY, &freestream
        );

        let result = model.do_step(time, time_step, &wind, SHIP_VELOCITY);

        let from_result = ControllerInput::new_from_velocity(
            loading,
            &model.lifting_line_simulation.line_force_model,
            &result.solver_input_ctrl_points_velocity,
            model.spanwise_measurement(),
        );

        let relative_body_velocity = result.motion.body_velocity.linear.raw() - model.lifting_line_simulation
            .line_force_model.pose.inverse()
            .apply_vector(result.motion.reference_frame_velocity).raw();

        largest_body_velocity = largest_body_velocity.max(relative_body_velocity.length());

        for (freestream_input, result_input) in from_freestream.iter().zip(from_result.iter()) {
            for (name, a, b) in [
                ("angle of attack", freestream_input.angle_of_attack, result_input.angle_of_attack),
                ("velocity", freestream_input.velocity, result_input.velocity),
                (
                    "apparent wind direction",
                    freestream_input.apparent_wind_direction,
                    result_input.apparent_wind_direction
                ),
            ] {
                assert!(
                    (a - b).abs() < tolerance(1e-10, 1e-4) * a.abs().max(1.0),
                    "step {}, {}: from freestream {}, from result {}", step, name, a, b
                );
            }
        }
    }

    // The motion relative to the ship must be large enough to matter
    assert!(largest_body_velocity > 1.0, "{}", largest_body_velocity);
}

#[test]
/// Bug 8: the thrust in the loading optimization is the body force along the body thrust
/// direction, so a ship with a heading, in a wind that is rotated with the same angle, gets the
/// same optimal result, in the body frame, as the identity pose. Before, the thrust was the world
/// force along the thrust direction, which does not follow the heading.
fn optimal_steady_state_is_independent_of_the_heading() {
    let wind_direction = -Float::to_radians(60.0);

    let mut identity_model = model(Some(controller_builder()));

    let identity_result = identity_model.simulate_optimal_steady_state_condition(
        &WindCondition::new_constant(wind_direction, 8.0), SHIP_VELOCITY, 1.0
    );

    // The sails must give thrust, so that the optimal loading is not the neutral position
    let identity_thrust = -identity_result.integrated_forces_sum()[0];

    assert!(identity_thrust > 0.0, "thrust: {}", identity_thrust);

    for heading in [Float::to_radians(40.0), Float::to_radians(120.0), Float::to_radians(-150.0)] {
        let mut rotated_model = model(Some(controller_builder()));

        rotated_model.set_motion(MotionInput::static_pose(PoseInput::from_euler_angles(
            SpatialVector::new(3.0, -2.0, 0.0),
            SpatialVector::new(0.0, 0.0, heading),
            rotated_model.lifting_line_simulation.line_force_model.rotation_type,
        ))).unwrap();

        // The wind direction is measured clockwise seen from above, while a positive heading is
        // anti-clockwise, so the wind relative to the ship is unchanged with this direction
        let rotated_result = rotated_model.simulate_optimal_steady_state_condition(
            &WindCondition::new_constant(wind_direction - heading, 8.0), SHIP_VELOCITY, 1.0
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

/// The default model without a controller, with added mass on both wings
fn model_with_added_mass() -> CompleteSailModel {
    let mut lifting_line_simulation = simulation_builder();

    for wing_builder in lifting_line_simulation.line_force_model.wing_builders.iter_mut() {
        wing_builder.added_mass = AddedMass {
            normal_coefficient: 1.0,
            chordwise_coefficient: 1.0,
        };
    }

    CompleteSailModelBuilder {
        lifting_line_simulation,
        wind_environment: WindEnvironment::default(),
        controller: None,
        settings: Default::default(),
    }.build().unwrap()
}

#[test]
/// Bug 9: steady-state calls neither use nor change the time history of the simulation. Repeated
/// steady-state calls with added mass, after a time history with motion, give the same results as
/// a fresh model (no added mass forces, as there is no acceleration), the kinematics tracker is
/// unchanged, and a pending motion input is kept, so that the following time step is the same as
/// without the steady-state calls. Before, the steady-state iterations were normal time steps,
/// which used and changed the history, and consumed the pending motion.
fn steady_state_calls_do_not_use_or_change_the_time_history() {
    let wind = |velocity: Float| WindCondition::new_constant(-Float::to_radians(60.0), velocity);

    let wind_velocities = [6.0, 8.0, 10.0];

    // Two models with the same time history of heave and pitch motion, where only one of them
    // gets the steady-state calls
    let mut model = model_with_added_mass();
    let mut reference_model = model_with_added_mass();

    let time_step = 0.5;

    let rotation_type = model.lifting_line_simulation.line_force_model.rotation_type;

    let motion = |step: usize| {
        let time = step as Float * time_step;

        MotionInput {
            pose: PoseInput::from_euler_angles(
                SpatialVector::new(0.0, 0.0, 0.5 * (0.8 * time).sin()),
                SpatialVector::new(0.0, 0.05 * (0.6 * time).sin(), 0.0),
                rotation_type,
            ),
            body_velocity: BodyVelocityInput::FiniteDifference,
            reference_frame_velocity: None,
        }
    };

    let nr_time_steps = 4;

    for step in 0..nr_time_steps {
        let time = step as Float * time_step;

        for simulation in [&mut model, &mut reference_model] {
            simulation.set_motion(motion(step)).unwrap();
            simulation.do_step(time, time_step, &wind(8.0), SHIP_VELOCITY);
        }
    }

    // The motion of the next time step is set before the steady-state calls
    model.set_motion(motion(nr_time_steps)).unwrap();
    reference_model.set_motion(motion(nr_time_steps)).unwrap();

    let tracker_before = format!("{:?}", model.lifting_line_simulation.kinematics);

    // Fresh models at the same pose, without any history
    let pose = model.lifting_line_simulation.line_force_model.pose;

    let fresh_results: Vec<_> = wind_velocities.iter().map(|velocity| {
        let mut fresh_model = model_with_added_mass();

        fresh_model.set_motion(MotionInput::static_pose(PoseInput::Pose(pose))).unwrap();

        fresh_model.simulate_steady_state_condition(&wind(*velocity), SHIP_VELOCITY, 1.0)
    }).collect();

    for (velocity, fresh_result) in wind_velocities.iter().zip(fresh_results.iter()) {
        let result = model.simulate_steady_state_condition(&wind(*velocity), SHIP_VELOCITY, 1.0);

        assert_eq!(format!("{:?}", model.lifting_line_simulation.kinematics), tracker_before);

        for wing_index in 0..2 {
            assert_eq!(result.integrated_forces[wing_index].added_mass, SpatialVector::default());

            let force = result.integrated_forces[wing_index].total;

            let fresh_force = fresh_result.integrated_forces[wing_index].total;

            assert!(
                relative_difference(force, fresh_force) < tolerance(1e-9, 1e-4),
                "wind velocity: {}, wing: {}, after history: {:?}, fresh: {:?}",
                velocity, wing_index, force, fresh_force
            );
        }
    }

    // The next time step uses the pending motion and the history, as without the steady-state
    // calls
    let time = nr_time_steps as Float * time_step;

    let result = model.do_step(time, time_step, &wind(8.0), SHIP_VELOCITY);
    let reference_result = reference_model.do_step(time, time_step, &wind(8.0), SHIP_VELOCITY);

    assert_ne!(reference_result.integrated_forces_sum(), SpatialVector::default());

    for wing_index in 0..2 {
        for (name, value, reference) in [
            (
                "total",
                result.integrated_forces[wing_index].total,
                reference_result.integrated_forces[wing_index].total
            ),
            (
                "added mass",
                result.integrated_forces[wing_index].added_mass,
                reference_result.integrated_forces[wing_index].added_mass
            ),
        ] {
            assert!(
                relative_difference(value, reference) < tolerance(1e-9, 1e-4),
                "wing: {}, {}: {:?}, without steady-state calls: {:?}",
                wing_index, name, value, reference
            );
        }
    }

    assert!(reference_result.integrated_forces[0].added_mass.length() > 0.0);
}
