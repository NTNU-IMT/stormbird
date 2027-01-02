
// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Collection of common mathematical utility functions.
//!
//! The library is developed in parallel to, and for, the
//! [Stormbird library](https://github.com/NTNU-IMT/stormbird). The functions available is closely
//! connected to what is needed here. However, the implementation of the functionality in this crate
//! is such that it may also be useful in other contexts. It is therefore kept as a separate crate.

pub mod interpolation;
pub mod integration;
pub mod smoothing;
pub mod statistics;
pub mod array_generation;
pub mod finite_difference;
pub mod spatial_vector;
pub mod transition_functions;
pub mod solvers;
pub mod matrix;
pub mod sparse_matrix;
pub mod optimize;
pub mod rotation;
pub mod frame;
pub mod error;
pub mod type_aliases;
pub mod consts;
pub mod complex;
pub mod fft;

#[cfg(test)]
mod test_utils;
