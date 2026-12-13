// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Lifting line solvers

use serde::{Deserialize, Serialize};

//pub mod quasi_newton;
pub mod iterative;
/// The linearized lifting line solver
pub mod linearized;
pub mod velocity_corrections;

use iterative::{
    Iterative,
    IterativeBuilder,
};

use crate::common_utils::simulation_mode::SimulationMode;
use linearized::Linearized;

#[derive(Debug, Clone)]
/// The solver used to find the circulation strength in a lifting line simulation. Built from a
/// [`SolverBuilder`].
pub enum Solver {
    /// Iterative solver
    Iterative(Iterative),
    /// Linearized solver
    Linearized(Linearized)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Builder for the solver of a lifting line simulation
pub enum SolverBuilder {
    /// Iterative solver
    Iterative(IterativeBuilder),
    /// Linearized solver
    Linearized(Linearized)
}

impl SolverBuilder {
    /// Builds the solver in the given [simulation mode](crate::common_utils::simulation_mode),
    /// with the defaults of the mode for the fields of the iterative solver that are not set
    pub fn build<M: SimulationMode>(&self) -> Solver {
        match self {
            Self::Linearized(settings) => Solver::Linearized(settings.clone()),
            Self::Iterative(builder) => Solver::Iterative(builder.build::<M>()),
        }
    }
}

/// Re-exports of commonly used structures, to simplify imports
pub mod prelude {
    pub use super::{Solver, SolverBuilder};
}

