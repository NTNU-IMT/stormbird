// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Quadrilateral vortex panels.
//!
//! A panel has two models, which are stored separately:
//! - The full model, with vortex lines along the four edges of the panel, which is used close to
//!   the panel. See [`PanelEdges`] (in `edges.rs`).
//! - The far-field model, where the panel is represented as a point doublet. The data of many
//!   panels is stored together in a [`PointDoubletArrays`] (in `point_doublet_arrays.rs`), which
//!   also gives the distance from each panel within which the full model must be used. The formulas
//!   are in `point_doublet.rs`.

mod edges;
mod point_doublet;
mod point_doublet_arrays;

pub use edges::PanelEdges;
pub use point_doublet::{point_doublet_unit_velocity, far_field_velocity_or_near};
pub use point_doublet_arrays::PointDoubletArrays;

use stormath::type_aliases::Float;
use stormath::consts::PI;

const FOUR_PI_INVERSE: Float = 1.0/ (4.0 * PI);
