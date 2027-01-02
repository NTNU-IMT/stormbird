// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests for the dynamic simulation capabilities of the lifting line module

use stormath::frame::FrameVector;
use crate::test_utils::tolerance;
use stormath::type_aliases::Float;
use stormath::consts::TAU;
use stormath::rotation::RotationType;

use crate::lifting_line::prelude::*;
use crate::lifting_line::simulation_builder::{ 
    SimulationBuilder,
    SimulationSettings,
    QuasiSteadySettings,
    DynamicSettings,
};

use super::test_setup::RectangularWing;
use super::elliptic_wing_theory::EllipticWingTheory;

#[test]
/// tests that a dynamic forward motion gives the same result as with steady inflow.
fn right_force_magnitude_with_steady_forward_motion() {
    let aspect_ratio = 5.0;
    let cl_zero_angle = 0.5;
    let angle_of_attack = 0.0;
    let cl_2d = cl_zero_angle + TAU * angle_of_attack;

    let theory = EllipticWingTheory {
        cl_2d,
        aspect_ratio
    };

    dbg!(theory.cl(), theory.cd());

    let wing_builder = RectangularWing {
        aspect_ratio,
        cl_zero_angle,
        angle_of_attack,
        negative_span_orientation: true,
        ..Default::default()
    }.build();

    let vel_magnitude = 5.2;

    let freestream_velocity = SpatialVector::from([vel_magnitude, 0.0, 0.0]);

    let steady_settings = QuasiSteadySettings::default();
    let dynamic_settings = DynamicSettings::default();

    let _sim_settings_steady = SimulationSettings::QuasiSteady(steady_settings.clone());
    let sim_settings_dynamic = SimulationSettings::Dynamic(dynamic_settings.clone());

    let mut sim_translation = SimulationBuilder::new (
        wing_builder.clone(),
        sim_settings_dynamic.clone(),
    ).build().unwrap();

    let mut sim_inflow = SimulationBuilder::new (
        wing_builder,
        sim_settings_dynamic.clone(),
    ).build().unwrap();

    let freestream_velocity_points = sim_inflow.get_freestream_velocity_points();
    let input_freestream_velocity = vec![freestream_velocity; freestream_velocity_points.len()];
    let input_freestream_velocity_translation = vec![SpatialVector::default(); freestream_velocity_points.len()];

    let force_factor = 0.5 * aspect_ratio * vel_magnitude.powi(2) * sim_translation.line_force_model.density;

    let time_step = 0.1;
    for i in 1..20 {
        
        let time = (i as Float) * time_step;
        
        let translation = SpatialVector::from([
            -vel_magnitude * time, 
            0.0, 
            0.0
        ]);

        sim_translation.set_motion(MotionInput::finite_difference(PoseInput::from_euler_angles(
            translation, SpatialVector::default(), RotationType::XYZ
        ))).unwrap();

        let result_translation = sim_translation.do_step(
            time, 
            time_step, 
            &input_freestream_velocity_translation,
            FrameVector::zero()
        );

        let result_inflow = sim_inflow.do_step(
            time, 
            time_step, 
            &input_freestream_velocity,
            FrameVector::zero()
        );
    
        let cl_translation = result_translation.integrated_forces_sum()[1] / force_factor;
        let cl_inflow = result_inflow.integrated_forces_sum()[1] / force_factor;

        let cl_difference = (cl_translation - cl_inflow).abs() / cl_inflow.abs();

        assert!(
            cl_difference < tolerance(1e-5, 1e-4),
            "The difference between the two simulations is too large. Difference = {}",
            cl_difference
        );

        dbg!(cl_translation, cl_inflow, cl_difference);
    }

}

#[test]
/// Tests whether a wing moving dynamically will create forces in the right direction. The forces
/// and moments from a motion should always oppose the motion. In other words, a symmetric wing that
/// move upwards should experience a downwards force and vice versa.
fn right_sign_of_the_force_when_translating() {
    let aspect_ratio = 5.0;
    let cl_zero_angle = 0.0;
    let angle_of_attack = 0.0;

    let wing_builder = RectangularWing {
        aspect_ratio,
        cl_zero_angle,
        angle_of_attack,
        negative_span_orientation: true,
        ..Default::default()
    }.build();

    let freestream_velocity = SpatialVector::from([1.2, 0.0, 0.0]);

    let vel_magnitude = (freestream_velocity).length();

    let time_step = 0.1;
    let period = 2.0;
    let frequency = TAU / period;

    let amplitude = 0.23;

    let mut sim = SimulationBuilder::new (
        wing_builder,
        SimulationSettings::QuasiSteady(QuasiSteadySettings::default()),
    ).build().unwrap();

    let freestream_velocity_points = sim.get_freestream_velocity_points();
    let input_freestream_velocity = vec![freestream_velocity; freestream_velocity_points.len()];

    let force_factor = 0.5 * aspect_ratio * vel_magnitude.powi(2) * sim.line_force_model.density;

    for i in 1..20 {
        
        let time: Float = (i as Float) * time_step;

        let translation_y = amplitude * (time * frequency).sin();

        let translation = SpatialVector::from([0.0, translation_y, 0.0]);
        let rotation = SpatialVector::from([0.0, 0.0, 0.0]);

        sim.set_motion(MotionInput::finite_difference(PoseInput::from_euler_angles(
            translation, rotation, RotationType::XYZ
        ))).unwrap();

        let result = sim.do_step(time, time_step, &input_freestream_velocity, FrameVector::zero());

        // The velocity used in the simulation, from finite differences of the translation
        let velocity_y = result.motion.linear_velocity_world()[1];
    
        let cl = result.integrated_forces_sum()[1] / force_factor;
    
        //dbg!(cl * velocity_y);
    
        assert!(
            cl * velocity_y <= 0.0,
            "Force in y direction is not opposing the motion. Cl = {}, velocity = {}",
            cl,
            velocity_y
        ); 
    }
}

#[test]
/// Tests whether a wing moving dynamically will create forces in the right direction. The forces
/// and moments from a motion should always oppose the motion. In other words, a symmetric wing that
/// move upwards should experience a downwards force and vice versa.
fn right_sign_of_the_moment_when_rotating() {
    let aspect_ratio: Float = 5.0;
    let cl_zero_angle = 0.0;
    let angle_of_attack = 0.0;

    let wing_builder = RectangularWing {
        aspect_ratio,
        cl_zero_angle,
        angle_of_attack,
        negative_span_orientation: true,
        ..Default::default()
    }.build();

    let freestream_velocity = SpatialVector::from([10.2, 0.0, 0.0]);

    let period = 2.0;
    let nr_time_steps_per_period = 20;
    let time_step = period / nr_time_steps_per_period as Float;

    let mut sim = SimulationBuilder::new (
        wing_builder,
        SimulationSettings::QuasiSteady(
            QuasiSteadySettings::default()
        ),
    ).build().unwrap();

    let frequency = TAU / period;

    let amplitude = Float::to_radians(5.0);

    let freestream_velocity_points = sim.get_freestream_velocity_points();
    let input_freestream_velocity = vec![freestream_velocity; freestream_velocity_points.len()];

    for i in 1..nr_time_steps_per_period {
        let time = (i as Float) * time_step;

        let rotation = SpatialVector::from([
            amplitude * (frequency * time).sin(),
            0.0,
            0.0,
        ]);

        sim.set_motion(MotionInput::finite_difference(PoseInput::from_euler_angles(
            SpatialVector::default(), rotation, RotationType::XYZ
        ))).unwrap();

        let result = sim.do_step(time, time_step, &input_freestream_velocity, FrameVector::zero());

        // The velocity used in the simulation, from finite differences of the rotation
        let rotation_vel_x = result.motion.angular_velocity_world()[0];
        
        let moment_in_x = result.integrated_moments_sum()[0];
    
        assert!(
            moment_in_x * rotation_vel_x <= 0.0, 
            "Moment in x direction is not opposing the motion. Moment = {}, rotation velocity = {}", 
            moment_in_x,
            rotation_vel_x
        );
    }
}