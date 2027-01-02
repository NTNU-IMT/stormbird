// Copyright (C) 2024, NTNU 
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Collection of structs used for multiple simulation methods, i.e., useful for both lifting line
//! and actuator line methods.

pub mod frames;
pub mod results;
pub mod forces_and_moments;
pub mod motion;
pub mod simulation_mode;

/// Re-exports of commonly used structures, to simplify imports
pub mod prelude {
    pub use super::frames::{Body, World, Pose};
    pub use super::results::solver::SolverResult;
    pub use super::results::simulation::{SimulationResult, ResultFrame};
    pub use super::forces_and_moments::*;
    pub use super::motion::{
        AppliedMotion, BodyVelocityInput, MotionConsistencyResidual, MotionInput, PoseInput,
        VelocityInput,
    };
    pub use super::simulation_mode::{SimulationMode, Steady, Dynamic, NotUsed};
}