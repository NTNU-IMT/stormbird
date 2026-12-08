// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Added mass on a rotor sail on a ship in a steady turn in calm air (see
//! `plans/motion_rework.md`, "Flow acceleration for added mass").
//!
//! The ship yaws with a constant rate `Ω` about a vertical axis through the body origin, with a
//! constant forward velocity `U` along the body x-axis. The velocity of each section relative to
//! the ground, in body axes, is `V_B = v_B + Ω × x_B`, which is constant in body axes. The total
//! felt velocity `u_B` is therefore also constant in body axes, while the same velocity in world
//! axes, `R u_B`, rotates with `Ω`. The flow acceleration is the rate of change of the felt
//! velocity following the control point, in an inertial frame (definition A in the plan), which in
//! body axes is
//!
//! `a = Ω × u_B`, and the added mass force, with `C_n = C_c = C`, is `F = C m_ref (Ω × u_B)`,
//!
//! as `Ω × u_B` lies in the section plane, so that the projection removes nothing, and the chord
//! direction does not matter. A derivative of the body-frame components of the felt velocity
//! (definition B in the plan) would give zero.
//!
//! - Non-lifting (zero spin): no circulation, so `u_B = -V_B` and `F = -C m_ref (Ω × V_B)`, which
//!   is purely analytical.
//! - Lifting (with spin): `u_B` includes the induced velocities, and is taken from the result.
//!
//! The motion is given with a `Given` body velocity (the ship velocity and the yaw rate, in body
//! axes), with the heading in the pose, and the ship velocity as the reference frame velocity, so
//! that the translation stays fixed. The second-order backward difference of a vector that rotates
//! uniformly has a relative error of about `(Ω h)² / 3`, so `Ω h = 1e-3` is used.

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;
use stormath::consts::PI;
use stormath::frame::{FramePoint, FrameVector, RigidBodyVelocity};
use stormath::rotation::RotationType;

use crate::lifting_line::simulation_builder::{
    SimulationBuilder,
    SimulationSettings,
    QuasiSteadySettings,
};
use crate::line_force_model::builder::LineForceModelBuilder;
use crate::line_force_model::builder::single_wing::WingBuilder;
use crate::line_force_model::added_mass::AddedMass;
use crate::section_models::SectionModel;
use crate::section_models::rotating_cylinder::RotatingCylinder;
use crate::common_utils::forces_and_moments::CoordinateSystem;
use crate::common_utils::frames::World;
use crate::common_utils::motion::{MotionInput, PoseInput, VelocityInput};
use crate::test_utils::tolerance;

/// The yaw rate gives `Ω h = 1e-3` with double precision. With single precision, the round-off in
/// the felt velocity is amplified by `1 / (Ω h)` in the acceleration, so a larger rate is used.
const YAW_RATE: Float = tolerance(0.01, 0.1);
const TIME_STEP: Float = 0.1;
const SHIP_SPEED: Float = 5.0;
const DIAMETER: Float = 2.0;
const HEIGHT: Float = 10.0;
const NR_SECTIONS: usize = 8;
const ADDED_MASS_COEFFICIENT: Float = 1.0;
const NR_STEPS: usize = 12;

/// Position of the bottom of the rotor in body axes, away from the yaw axis, so that the yaw rate
/// gives a section velocity
fn rotor_base() -> SpatialVector {
    SpatialVector::from([10.0, 4.0, 2.0])
}

/// The velocity of the body origin relative to the ground, in body axes. The ship sails in the
/// negative x-direction.
fn body_velocity() -> SpatialVector {
    SpatialVector::from([-SHIP_SPEED, 0.0, 0.0])
}

fn yaw_rate_vector() -> SpatialVector {
    SpatialVector::from([0.0, 0.0, YAW_RATE])
}

/// Result of one time step, with all vectors in body axes
struct StepResult {
    ctrl_points: Vec<SpatialVector>,
    felt_velocity: Vec<SpatialVector>,
    added_mass: Vec<SpatialVector>,
}

/// Runs the steady turn with the given rotational speed of the rotor
fn run_steady_turn(
    revolutions_per_second: Float,
    output_coordinate_system: CoordinateSystem,
) -> Vec<StepResult> {
    let base = rotor_base();

    let mut line_force_model = LineForceModelBuilder::new(NR_SECTIONS);

    line_force_model.add_wing(WingBuilder {
        section_points: vec![base, base + SpatialVector::from([0.0, 0.0, HEIGHT])],
        chord_vectors: vec![SpatialVector::from([DIAMETER, 0.0, 0.0]); 2],
        section_model: SectionModel::RotatingCylinder(RotatingCylinder::default()),
        added_mass: AddedMass {
            normal_coefficient: ADDED_MASS_COEFFICIENT,
            chordwise_coefficient: ADDED_MASS_COEFFICIENT,
        },
        ..Default::default()
    });

    line_force_model.output_coordinate_system = output_coordinate_system;
    line_force_model.internal_states = vec![revolutions_per_second];

    let mut simulation = SimulationBuilder::new(
        line_force_model,
        SimulationSettings::QuasiSteady(QuasiSteadySettings::default())
    ).build().unwrap();

    let mut results = Vec::with_capacity(NR_STEPS);

    for i_step in 0..NR_STEPS {
        let time = i_step as Float * TIME_STEP;
        let heading = YAW_RATE * time;

        let rotation = SpatialVector::from([0.0, 0.0, heading]);

        let pose = PoseInput::from_euler_angles(SpatialVector::default(), rotation, RotationType::XYZ);

        // The ship velocity is the reference frame velocity, so that the translation of the pose
        // stays fixed
        let reference_frame_velocity = pose.pose().apply_vector(FrameVector::from_raw(body_velocity()));

        simulation.set_motion(
            MotionInput::given(
                pose,
                VelocityInput::Body(RigidBodyVelocity {
                    linear: FrameVector::from_raw(body_velocity()),
                    angular: FrameVector::from_raw(yaw_rate_vector()),
                })
            ).with_reference_frame_velocity(reference_frame_velocity)
        ).unwrap();

        // Calm air
        let freestream_velocity = vec![
            SpatialVector::default();
            simulation.get_freestream_velocity_points().len()
        ];

        let result = simulation.do_step(time, TIME_STEP, &freestream_velocity);

        let to_body_frame = result.motion.pose.inverse();

        let to_body = |vectors: &[SpatialVector]| -> Vec<SpatialVector> {
            vectors.iter().map(|v| match output_coordinate_system {
                CoordinateSystem::Body => *v,
                CoordinateSystem::Global => to_body_frame
                    .apply_vector(FrameVector::<World>::from_raw(*v)).raw(),
            }).collect()
        };

        let ctrl_points: Vec<SpatialVector> = result.ctrl_points.iter()
            .map(|point| match output_coordinate_system {
                CoordinateSystem::Body => *point,
                CoordinateSystem::Global => to_body_frame
                    .apply_point(FramePoint::<World>::from_raw(*point)).raw(),
            })
            .collect();

        results.push(StepResult {
            ctrl_points,
            felt_velocity: to_body(&result.force_input.velocity),
            added_mass: to_body(&result.sectional_forces.added_mass),
        });
    }

    results
}

/// Reference mass of each line element
fn reference_mass() -> Float {
    let density = 1.225;
    let span_length = HEIGHT / NR_SECTIONS as Float;

    density * PI * DIAMETER.powi(2) / 4.0 * span_length
}

/// The velocity of a point on the body relative to the ground, in body axes
fn section_velocity(point: SpatialVector) -> SpatialVector {
    body_velocity() + yaw_rate_vector().cross(point)
}

/// The first two time steps have no history, and therefore zero acceleration
const FIRST_CHECKED_STEP: usize = 2;

fn check(revolutions_per_second: Float, analytical_velocity: bool) {
    // The truncation error of the second-order backward difference for a uniformly rotating
    // vector is (Ω h)² / 3 relative (3.3e-7 with double precision, which is what the current code
    // gives). The tolerance is twice this estimate. With single precision, the round-off in the
    // felt velocity from the solver dominates.
    let truncation_error_estimate = (YAW_RATE * TIME_STEP).powi(2) / 3.0;
    let relative_tolerance = tolerance(2.0 * truncation_error_estimate, 1e-2);

    for output_coordinate_system in [CoordinateSystem::Body, CoordinateSystem::Global] {
        let results = run_steady_turn(revolutions_per_second, output_coordinate_system);

        for (i_step, step) in results.iter().enumerate().skip(FIRST_CHECKED_STEP) {
            for i in 0..step.ctrl_points.len() {
                let section_velocity = section_velocity(step.ctrl_points[i]);

                let velocity = if analytical_velocity {
                    // No circulation, so the felt velocity is the section velocity, reversed
                    let error = (step.felt_velocity[i] + section_velocity).length();

                    assert!(
                        error < tolerance(1e-9, 1e-5) * section_velocity.length(),
                        "Felt velocity {:?} is not equal to minus the section velocity {:?}",
                        step.felt_velocity[i], section_velocity
                    );

                    -section_velocity
                } else {
                    step.felt_velocity[i]
                };

                let expected = ADDED_MASS_COEFFICIENT * reference_mass() *
                    yaw_rate_vector().cross(velocity);

                let error = (step.added_mass[i] - expected).length() / expected.length();

                assert!(
                    error < relative_tolerance,
                    "{:?} output, step {}, element {}: added mass force {:?}, expected {:?}, \
                    relative error {:e}",
                    output_coordinate_system, i_step, i, step.added_mass[i], expected, error
                );
            }
        }
    }
}

#[test]
/// Zero spin: the added mass force must equal `-C m_ref (Ω × V_B)`, with `V_B` the section velocity
/// relative to the ground in body axes
fn added_mass_steady_turn_non_lifting() {
    check(0.0, true);
}

#[test]
/// With spin: the added mass force must equal `C m_ref (Ω × u_B)`, with `u_B` the total felt
/// velocity from the result, including the induced velocities
fn added_mass_steady_turn_lifting() {
    let results = run_steady_turn(1.0, CoordinateSystem::Body);

    // The rotor must actually lift, so that the induced velocities are part of the test
    let last = results.last().unwrap();

    let max_induced_velocity = last.felt_velocity.iter().zip(&last.ctrl_points)
        .map(|(velocity, point)| (*velocity + section_velocity(*point)).length())
        .fold(0.0, Float::max);

    assert!(max_induced_velocity > 0.1, "The induced velocities are too small: {}", max_induced_velocity);

    check(1.0, false);
}
