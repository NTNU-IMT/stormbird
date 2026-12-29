// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


//! Models for the wind, including different shapes for the atmospheric boundary layer, gust
//! spectrums, and (experimental) the disturbance from the terrain. Empirical corrections for the
//! disturbances from a ship are in [`inflow_corrections`](crate::inflow_corrections).

pub mod environment;
pub mod wind_condition;
pub mod terrain;
