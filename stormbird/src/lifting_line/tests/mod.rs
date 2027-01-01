// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests for the lifting line functionality.

pub mod test_setup;
pub mod elliptic_wing_theory;

mod dynamic_simulation;
mod steady_simulation;
mod compare_models;
mod no_self_induced_velocity;
mod quasi_steady_wake;
mod coordinate_systems;
mod wing_sails_speed_test;
mod induced_velocity_benchmark;
mod induced_velocity_split;
mod linearized_solver;
mod dynamic_stall;
mod complete_sail_model;
mod motion_rework_reference;
mod added_mass_steady_turn;
mod added_mass_span_tilt;
mod zero_flow;
mod motion_input;
mod body_frame_results;
mod wake_convection;
mod inflow_corrections;
mod wing_angle_motion;
mod symmetry_plane;
