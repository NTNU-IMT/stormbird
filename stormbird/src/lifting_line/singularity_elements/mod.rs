// Copyright (C) 2024, NTNU 
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Implementation of the necessary singularity elements for the lifting line method. 

pub mod vortex_line;
/// Symmetry planes for the induced velocity calculations
pub mod symmetry_condition;
pub mod panel;
/// Horseshoe vortices
pub mod horseshoe_vortex;

/// Re-exports of commonly used structures, to simplify imports
pub mod prelude {
    pub use super::symmetry_condition::*;
    pub use super::panel::{PanelEdges, PointDoubletArrays};
}

#[cfg(test)]
mod tests;