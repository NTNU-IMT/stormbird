// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Timing benchmark for the calculation of induced velocities in lifting line simulations.
//!
//! The benchmark is ignored by default, as it is only useful in release mode. Run it with:
//!
//! ```text
//! cargo test --release induced_velocity_benchmark -- --ignored --nocapture
//! cargo test --release --features parallel induced_velocity_benchmark -- --ignored --nocapture
//! ```
//!
//! Each timing is the minimum over a few repetitions, as the minimum is the least sensitive to
//! noise from other processes. A checksum of each result is printed next to the timing, so that
//! changes that are meant to only affect the speed can be checked for unchanged results. The
//! checksums are sums of many terms, so a change of the summation order may change the last few
//! digits, but not more.

use stormath::frame::FrameVector;
use stormath::frame::FramePoint;
use crate::lifting_line::prelude::*;

use crate::lifting_line::solvers::{
    SolverBuilder,
    iterative::IterativeBuilder,
};
use crate::lifting_line::simulation::Simulation;
use crate::lifting_line::wake::dynamic_wake::DynamicWake;
use crate::lifting_line::wake::settings::QuasiSteadyWakeSettings;
use crate::lifting_line::wake::dynamic_wake::settings::points_with_induced_velocities;
use crate::common_utils::simulation_mode::Dynamic;
use crate::common_utils::frames::Pose;
use crate::lifting_line::simulation_builder::{
    SimulationBuilder,
    SimulationSettings,
    QuasiSteadySettings,
    DynamicSettings,
};

use stormath::type_aliases::Float;

use std::hint::black_box;
use std::time::Instant;

const NR_WINGS: usize = 3;
const NR_STRIPS: usize = 40;

/// The factor on the far-field ratio for the case with an entangled wake
const ENTANGLED_FAR_FIELD_RATIO_FACTOR: Float = 4.0;

/// Three wing sails after each other, with enough distance between them to be a realistic case
fn line_force_model_builder() -> LineForceModelBuilder {
    let x_positions = [-5.0, 0.0, 5.0];
    let y_positions = [5.0, -5.0, 5.0];

    let span = 10.0;

    let mut line_force_model_builder = LineForceModelBuilder::new(NR_STRIPS);

    for i in 0..NR_WINGS {
        let wing_builder = WingBuilder {
            section_points: vec![
                SpatialVector::from([x_positions[i], y_positions[i], 10.0]),
                SpatialVector::from([x_positions[i], y_positions[i], 10.0 + span]),
            ],
            chord_vectors: vec![SpatialVector::from([1.0, 0.0, 0.0]); 2],
            section_model: SectionModel::SingleElementFoil(Foil {
                cl_zero_angle: 0.5,
                ..Default::default()
            }),
            non_zero_circulation_at_ends: [false, false],
            ..Default::default()
        };

        line_force_model_builder.add_wing(wing_builder);
    }

    line_force_model_builder
}

/// Runs the function the given number of times, and returns the minimum time per call in
/// microseconds. The minimum is used, as it is the least sensitive to noise from other processes.
fn min_time_per_call_us<F: FnMut()>(nr_repetitions: usize, nr_calls: usize, mut f: F) -> Float {
    let mut min_time = Float::MAX;

    for _ in 0..nr_repetitions {
        let start = Instant::now();

        for _ in 0..nr_calls {
            f();
        }

        let time = start.elapsed().as_secs_f64() as Float * 1e6 / nr_calls as Float;

        min_time = min_time.min(time);
    }

    min_time
}

fn run_time_steps(sim: &mut Simulation<Dynamic>, nr_time_steps: usize, time_step: Float) {
    let freestream_velocity = SpatialVector::from([8.0, 2.0, 0.0]);

    let nr_points = sim.get_freestream_velocity_points().len();
    let input_freestream_velocity = vec![freestream_velocity; nr_points];

    for i in 0..nr_time_steps {
        sim.do_step(i as Float * time_step, time_step, &input_freestream_velocity, FrameVector::zero());
    }
}

fn sum(vectors: &[SpatialVector]) -> SpatialVector {
    vectors.iter().copied().sum()
}

fn print_line(label: &str, time_us: Float, checksum: Option<SpatialVector>) {
    let checksum = match checksum {
        Some(c) => format!("   checksum [{:>+.9e}, {:>+.9e}, {:>+.9e}]", c[0], c[1], c[2]),
        None => String::new(),
    };

    println!("  {:<52} {:>14.3} us{}", label, time_us, checksum);
}

/// A copy of the wake with a symmetry plane at z = 0
fn wake_with_z_symmetry(wake: &DynamicWake) -> DynamicWake {
    let mut wake_symmetry = wake.clone();
    wake_symmetry.symmetry = WakeSymmetry::new(SymmetryCondition::Z, &Pose::identity()).unwrap();

    wake_symmetry
}

/// The wake points that get induced velocities when the whole free wake is affected by the
/// induced velocities, i.e., with `ratio_of_wake_affected_by_induced_velocities = 1.0`
fn free_wake_points(wake: &DynamicWake) -> Vec<SpatialVector> {
    let range = points_with_induced_velocities(
        &wake.indices,
        1.0,
        wake.settings.first_wake_points_direction
    );

    wake.points[range].to_vec()
}

/// The fraction of the point-panel pairs where the full panel must be used, rather than the
/// far-field model, counting only panels with non-zero strength
fn near_field_fraction(wake: &DynamicWake, points: &[SpatialVector]) -> Float {
    let active_panels: Vec<usize> = (0..wake.strengths.len())
        .filter(|&i| wake.strengths[i] != 0.0)
        .collect();

    let nr_near: usize = points.iter().map(|&point| {
        active_panels.iter()
            .filter(|&&i| wake.panels_as_point_doublets.necessary_with_full_vortex_line_computation(i, point))
            .count()
    }).sum();

    nr_near as Float / (points.len() * active_panels.len()) as Float
}

#[test]
#[ignore]
/// Times the parts of the lifting line simulation that depend on the induced velocity calculations
fn induced_velocity_benchmark() {
    let time_step = 0.05;

    // --------------------------- Dynamic simulation ----------------------------------------------
    let mut sim = SimulationBuilder::new(
        line_force_model_builder(),
        SimulationSettings::Dynamic(DynamicSettings::default())
    ).build().unwrap();

    // Warm up, so that the wake has non-zero strength everywhere
    run_time_steps(&mut sim, 120, time_step);

    let ctrl_points = FramePoint::slice_as_raw(&sim.line_force_model.world_geometry.ctrl_points).to_vec();
    let strengths = sim.dynamic_state.previous_circulation_strength.clone();

    let WakeData::Dynamic(wake) = sim.wake_data.clone() else {
        panic!("Expected a dynamic wake");
    };

    let mut frozen_wake = sim.frozen_wake.clone();

    // --- Frozen wake, i.e., induced velocities at the control points ---
    let t_matvec = min_time_per_call_us(5, 20_000, || {
        frozen_wake.update_induced_velocities_at_control_points(black_box(&strengths));
    });
    let checksum_matvec = sum(&frozen_wake.induced_velocities_at_control_points.total());

    let t_fixed = min_time_per_call_us(5, 20, || {
        frozen_wake.update_fixed_velocities(black_box(&ctrl_points), &wake);
    });
    let checksum_fixed = sum(&frozen_wake.fixed_velocities.total());

    let t_variable = min_time_per_call_us(5, 20, || {
        frozen_wake.update_variable_velocity_factors(black_box(&ctrl_points), &wake);
    });
    let checksum_variable = sum(&frozen_wake.variable_velocity_factors.data);

    // The same, with a symmetry plane
    let wake_symmetry = wake_with_z_symmetry(&wake);

    let t_fixed_symmetry = min_time_per_call_us(5, 20, || {
        frozen_wake.update_fixed_velocities(black_box(&ctrl_points), &wake_symmetry);
    });
    let checksum_fixed_symmetry = sum(&frozen_wake.fixed_velocities.total());

    let t_variable_symmetry = min_time_per_call_us(5, 20, || {
        frozen_wake.update_variable_velocity_factors(black_box(&ctrl_points), &wake_symmetry);
    });
    let checksum_variable_symmetry = sum(&frozen_wake.variable_velocity_factors.data);

    // --- Free wake, i.e., induced velocities at the wake points ---
    //
    // The warmed-up wake above is moved without induced velocities, which is the default. The
    // induced velocities at the points are computed from the panels in the same way, independent
    // of the ratio of the wake that is affected by them, so the cost is representative for a free
    // wake, without having to warm up a free wake simulation.
    let points = free_wake_points(&wake);

    let mut u_i_points = Vec::new();
    let t_points = min_time_per_call_us(3, 1, || {
        u_i_points = wake.induced_velocities(black_box(&points));
    });
    let checksum_points = sum(&u_i_points);

    let t_points_symmetry = min_time_per_call_us(3, 1, || {
        u_i_points = wake_symmetry.induced_velocities(black_box(&points));
    });
    let checksum_points_symmetry = sum(&u_i_points);

    // An entangled wake, where the near field takes a much larger part of the time. It is modelled
    // by a larger far-field ratio, so that many more point-panel pairs use the full panels.
    let mut wake_entangled = wake.clone();
    wake_entangled.settings.far_field_ratio *= ENTANGLED_FAR_FIELD_RATIO_FACTOR;
    wake_entangled.update_panel_data();

    let t_points_entangled = min_time_per_call_us(3, 1, || {
        u_i_points = wake_entangled.induced_velocities(black_box(&points));
    });
    let checksum_points_entangled = sum(&u_i_points);

    // --- Full time steps ---
    let t_dynamic_step = min_time_per_call_us(5, 1, || {
        run_time_steps(&mut sim, 10, time_step);
    }) / 10.0;

    // --------------------------- Quasi-steady simulation -----------------------------------------
    let mut sim_qs = SimulationBuilder::new(
        line_force_model_builder(),
        SimulationSettings::QuasiSteady(QuasiSteadySettings {
            solver: Some(SolverBuilder::Iterative(IterativeBuilder::default())),
            ..Default::default()
        })
    ).build().unwrap();

    run_time_steps(&mut sim_qs, 2, 1.0);

    let t_quasi_steady_step = min_time_per_call_us(5, 1, || {
        sim_qs.dynamic_state.previous_circulation_strength = vec![0.0; NR_WINGS * NR_STRIPS];

        run_time_steps(&mut sim_qs, 1, 1.0);
    });

    let mut sim_qs_symmetry = SimulationBuilder::new(
        line_force_model_builder(),
        SimulationSettings::QuasiSteady(QuasiSteadySettings {
            solver: Some(SolverBuilder::Iterative(IterativeBuilder::default())),
            wake: QuasiSteadyWakeSettings {
                symmetry_condition: SymmetryCondition::Z,
                ..Default::default()
            },
        })
    ).build().unwrap();

    run_time_steps(&mut sim_qs_symmetry, 2, 1.0);

    let t_quasi_steady_step_symmetry = min_time_per_call_us(5, 1, || {
        sim_qs_symmetry.dynamic_state.previous_circulation_strength = vec![0.0; NR_WINGS * NR_STRIPS];

        run_time_steps(&mut sim_qs_symmetry, 1, 1.0);
    });

    println!();
    println!(
        "Induced velocity benchmark: {} wings x {} strips, {} wake panels, {} free wake points, \
        parallel: {}",
        NR_WINGS, NR_STRIPS, wake.strengths.len(), points.len(), cfg!(feature = "parallel")
    );
    print_line("Frozen wake, induced velocities (per solver iteration)", t_matvec, Some(checksum_matvec));
    print_line("Frozen wake, fixed velocities (per time step)", t_fixed, Some(checksum_fixed));
    print_line("Frozen wake, variable factors (per time step)", t_variable, Some(checksum_variable));
    print_line("Frozen wake, fixed velocities, z-symmetry", t_fixed_symmetry, Some(checksum_fixed_symmetry));
    print_line("Frozen wake, variable factors, z-symmetry", t_variable_symmetry, Some(checksum_variable_symmetry));
    print_line("Wake points, induced velocities (per time step)", t_points, Some(checksum_points));
    print_line("Wake points, induced velocities, z-symmetry", t_points_symmetry, Some(checksum_points_symmetry));
    println!(
        "  Near-field fraction of point-panel pairs: control points {:.3} %, wake points {:.3} %",
        100.0 * near_field_fraction(&wake, &ctrl_points),
        100.0 * near_field_fraction(&wake, &points)
    );
    print_line(
        &format!("Wake points, far-field ratio x {}", ENTANGLED_FAR_FIELD_RATIO_FACTOR),
        t_points_entangled,
        Some(checksum_points_entangled)
    );
    println!(
        "  Near-field fraction of point-panel pairs, far-field ratio x {}: wake points {:.3} %",
        ENTANGLED_FAR_FIELD_RATIO_FACTOR,
        100.0 * near_field_fraction(&wake_entangled, &points)
    );
    print_line("Dynamic simulation, full time step", t_dynamic_step, None);
    print_line("Quasi-steady iterative simulation, full time step", t_quasi_steady_step, None);
    print_line("Quasi-steady iterative simulation, z-symmetry", t_quasi_steady_step_symmetry, None);
    println!();
}
