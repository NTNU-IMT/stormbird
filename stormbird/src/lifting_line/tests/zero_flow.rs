// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Time steps without freestream velocity (calm air and no motion).
//!
//! The dynamic FMU runs the simulation also in calm air, so that the time history stays
//! continuous (see `plans/astra_bug_search.md`, item 2). The results must then stay finite, for
//! both solvers and both wake types, with dynamic stall and added mass, both when the calm period
//! is in the middle of a simulation and when the simulation starts in calm air.

use stormath::type_aliases::Float;
use stormath::frame::FrameVector;

use crate::lifting_line::prelude::*;
use crate::lifting_line::simulation::Simulation;
use crate::common_utils::simulation_mode::Dynamic;
use crate::lifting_line::simulation_builder::{
    SimulationBuilder,
    SimulationSettings,
    QuasiSteadySettings,
    DynamicSettings,
};
use crate::lifting_line::solvers::{SolverBuilder, linearized::Linearized};
use crate::section_models::dynamic_stall::DynamicStallModelBuilder;
use crate::section_models::rotating_cylinder::RotatingCylinder;
use crate::line_force_model::added_mass::AddedMass;

const TIME_STEP: Float = 0.1;

fn line_force_model(rotor: bool) -> LineForceModelBuilder {
    let mut builder = LineForceModelBuilder::new(10);

    builder.add_wing(WingBuilder {
        section_points: vec![
            SpatialVector::from([0.0, 0.0, 0.0]),
            SpatialVector::from([0.0, 0.0, 5.0]),
        ],
        chord_vectors: vec![SpatialVector::from([1.0, -0.1, 0.0]); 2],
        section_model: if rotor {
            SectionModel::RotatingCylinder(RotatingCylinder::default())
        } else {
            SectionModel::SingleElementFoil(Foil::default())
        },
        dynamic_stall: if rotor {
            None
        } else {
            Some(DynamicStallModelBuilder::default())
        },
        added_mass: AddedMass {
            normal_coefficient: 1.0,
            chordwise_coefficient: 1.0,
        },
        ..Default::default()
    });

    if rotor {
        // Spinning, so that the rotor lifts when there is flow
        builder.internal_states = vec![2.0];
    }

    builder
}

fn simulation(rotor: bool, dynamic_wake: bool, linearized: bool) -> Simulation<Dynamic> {
    let solver = if linearized {
        Some(SolverBuilder::Linearized(Linearized::default()))
    } else {
        None
    };

    let settings = if dynamic_wake {
        SimulationSettings::Dynamic(DynamicSettings { solver, ..Default::default() })
    } else {
        SimulationSettings::QuasiSteady(QuasiSteadySettings { solver, ..Default::default() })
    };

    SimulationBuilder::new(line_force_model(rotor), settings).build().unwrap()
}

fn check(wind_speeds: &[Float]) {
    for rotor in [false, true] {
        for dynamic_wake in [false, true] {
            for linearized in [false, true] {
                let mut simulation = simulation(rotor, dynamic_wake, linearized);

                for (i, wind_speed) in wind_speeds.iter().enumerate() {
                    let nr_points = simulation.get_freestream_velocity_points().len();

                    let result = simulation.do_step(
                        i as Float * TIME_STEP,
                        TIME_STEP,
                        &vec![SpatialVector::from([*wind_speed, 0.0, 0.0]); nr_points],
                        FrameVector::zero(),
                    );

                    let force = result.integrated_forces_sum();
                    let moment = result.integrated_moments_sum();

                    let is_finite = (0..3).all(|k| force[k].is_finite() && moment[k].is_finite()) &&
                        result.input_power_sum().is_finite() &&
                        result.force_input.circulation_strength.iter().all(|c| c.is_finite());

                    assert!(
                        is_finite,
                        "Step {} (rotor: {}, dynamic wake: {}, linearized: {}): force {:?}, moment {:?}",
                        i, rotor, dynamic_wake, linearized, force, moment
                    );
                }
            }
        }
    }
}

#[test]
fn calm_period_in_the_middle_of_a_simulation() {
    check(&[10.0, 10.0, 10.0, 0.0, 0.0, 0.0, 10.0, 10.0, 10.0]);
}

#[test]
fn simulation_that_starts_in_calm_air() {
    check(&[0.0, 0.0, 0.0, 10.0, 10.0, 10.0]);
}
