// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Added mass on a section whose span direction rotates in a steady flow with a spanwise
//! component (see `plans/astra_bug_search.md`, item 1).
//!
//! The flow acceleration is the rate of change of the felt velocity *in the section plane*, i.e.,
//! with the spanwise part removed before the time derivative, following the control point in a
//! non-rotating frame. With `P = I - s sᵀ`, `s` the unit span direction and `u` the felt velocity,
//! the acceleration in the section plane is
//!
//! `P d(Pu)/dt = P du/dt - (u · s) ds/dt`.
//!
//! The last term is the change of the cross-flow when the span tilts, which changes the added-mass
//! momentum of a slender section (`m P u`) even if neither the section nor the flow accelerates.
//! Differentiating the full felt velocity before the projection would remove it.
//!
//! Setup: a non-lifting rotor (zero spin) with a single line element, centered on the body origin,
//! in a constant air velocity `A` with a component along the span. The control point is at the
//! center of rotation, so it does not move, and `du/dt = 0`.
//!
//! - Pitch about the y-axis (span tilts): `ds/dt = ω × s`, so the acceleration is
//!   `-(A · s)(ω × s)`, e.g., `(-1, 0, 0)` m/s² for `A = (10, 0, 5)`, `s = (0, 0, 1)` and
//!   `ω = (0, 0.2, 0)`.
//! - Yaw about the z-axis (rotation around the span, so the span is fixed): zero acceleration.

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;
use stormath::consts::PI;
use stormath::frame::{FrameVector, RigidBodyVelocity};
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
use crate::common_utils::motion::{MotionInput, PoseInput, VelocityInput};
use crate::test_utils::tolerance;
use crate::lifting_line::solvers::{SolverBuilder, linearized::Linearized, iterative::IterativeBuilder};

const RATE: Float = 0.2;
const TIME_STEP: Float = 0.01;
const DIAMETER: Float = 2.0;
const HEIGHT: Float = 10.0;
const ADDED_MASS_COEFFICIENT: Float = 1.0;
const NR_STEPS: usize = 8;

/// The first two time steps have no history, and therefore zero acceleration
const FIRST_CHECKED_STEP: usize = 2;

fn air_velocity() -> SpatialVector {
    SpatialVector::from([10.0, 0.0, 5.0])
}

fn reference_mass() -> Float {
    1.225 * PI * DIAMETER.powi(2) / 4.0 * HEIGHT
}

/// Runs the rotation with the given unit axis (in body axes, equal to world axes for a rotation
/// about a single axis) and solver. Returns, for each time step, the added mass force and the
/// expected force, both in world axes.
fn run(axis: SpatialVector, solver: SolverBuilder) -> Vec<(SpatialVector, SpatialVector)> {
    let mut line_force_model = LineForceModelBuilder::new(1);

    line_force_model.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, -HEIGHT / 2.0]),
            SpatialVector::from([0.0, 0.0, HEIGHT / 2.0]),
        ],
        chord_vectors: vec![SpatialVector::from([DIAMETER, 0.0, 0.0]); 2],
        section_model: SectionModel::RotatingCylinder(RotatingCylinder::default()),
        added_mass: AddedMass {
            normal_coefficient: ADDED_MASS_COEFFICIENT,
            chordwise_coefficient: ADDED_MASS_COEFFICIENT,
        },
        ..Default::default()
    });

    // No spin, so no circulation and no induced velocities
    line_force_model.internal_states = vec![0.0];

    let mut simulation = SimulationBuilder::new(
        line_force_model,
        SimulationSettings::QuasiSteady(QuasiSteadySettings {
            solver: Some(solver),
            ..Default::default()
        })
    ).build().unwrap();

    let angular_velocity = RATE * axis;

    let mut results = Vec::with_capacity(NR_STEPS);

    for i_step in 0..NR_STEPS {
        let time = i_step as Float * TIME_STEP;

        let pose = PoseInput::from_euler_angles(
            SpatialVector::default(),
            RATE * time * axis,
            RotationType::XYZ,
        );

        simulation.set_motion(
            MotionInput::given(
                pose,
                VelocityInput::Body(RigidBodyVelocity {
                    linear: FrameVector::from_raw(SpatialVector::default()),
                    angular: FrameVector::from_raw(angular_velocity),
                })
            )
        ).unwrap();

        let freestream_velocity = vec![
            air_velocity();
            simulation.get_freestream_velocity_points().len()
        ];

        let result = simulation.do_step(
            time,
            TIME_STEP,
            &freestream_velocity,
            FrameVector::from_raw(SpatialVector::default()),
        );

        // The control point must be at the center of rotation for the expected value below
        assert!(result.ctrl_points[0].length() < tolerance(1e-12, 1e-6));

        let span_direction = pose.pose()
            .apply_vector(FrameVector::from_raw(SpatialVector::from([0.0, 0.0, 1.0])))
            .raw();

        let expected_acceleration = -air_velocity().dot(span_direction) *
            angular_velocity.cross(span_direction);

        let expected = ADDED_MASS_COEFFICIENT * reference_mass() * expected_acceleration;

        let added_mass = pose.pose()
            .apply_vector(FrameVector::from_raw(result.sectional_forces.added_mass[0]))
            .raw();

        results.push((added_mass, expected));
    }

    results
}

fn check(axis: SpatialVector, solver: SolverBuilder) {
    // Scale of the acceleration from the span tilt, used to make the error relative also when the
    // expected value is zero
    let force_scale = ADDED_MASS_COEFFICIENT * reference_mass() * RATE * air_velocity().length();

    // The truncation error of the second-order backward difference is of order (ω h)², and the
    // round-off in the felt velocity is amplified by 1 / (ω h) with single precision
    let relative_tolerance = tolerance(1e-4, 2e-2);

    for (i_step, (added_mass, expected)) in run(axis, solver).iter().enumerate().skip(FIRST_CHECKED_STEP) {
        let error = (*added_mass - *expected).length() / force_scale;

        assert!(
            error < relative_tolerance,
            "Step {}: added mass force {:?}, expected {:?}, relative error {:e}",
            i_step, added_mass, expected, error
        );
    }
}

fn linearized() -> SolverBuilder {
    SolverBuilder::Linearized(Linearized::default())
}

fn iterative() -> SolverBuilder {
    SolverBuilder::Iterative(IterativeBuilder::default())
}

fn pitch_axis() -> SpatialVector {
    SpatialVector::from([0.0, 1.0, 0.0])
}

fn yaw_axis() -> SpatialVector {
    SpatialVector::from([0.0, 0.0, 1.0])
}

#[test]
/// The span tilts, which changes the cross-flow and gives an added mass force
fn added_mass_span_tilt_linearized() {
    check(pitch_axis(), linearized());
}

#[test]
fn added_mass_span_tilt_iterative() {
    check(pitch_axis(), iterative());
}

#[test]
/// Rotation around the span: the span is fixed, so there is no acceleration at the center
fn added_mass_fixed_span_linearized() {
    check(yaw_axis(), linearized());
}

#[test]
fn added_mass_fixed_span_iterative() {
    check(yaw_axis(), iterative());
}
