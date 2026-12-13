// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Implementations of wake models used to calculate induced velocities in lifting line simulations

/// Dynamic wake, made of vortex panels that are shed from the wings
pub mod dynamic_wake;
pub mod quasi_steady_wake;
/// Re-exports of commonly used structures, to simplify imports
pub mod prelude;
/// Settings for the wake models
pub mod settings;
/// Frozen wake, used to compute induced velocities efficiently in the solvers
pub mod frozen_wake;
pub mod vtk;

use stormath::spatial_vector::SpatialVector;

use dynamic_wake::DynamicWake;
use quasi_steady_wake::QuasiSteadyWake;

use crate::line_force_model::LineForceModel;
use crate::lifting_line::singularity_elements::symmetry_condition::SymmetryCondition;
use crate::lifting_line::simulation_builder::SimulationSettings;

use crate::error::Error;

/// The wake model of a lifting line simulation, as seen by the parts of the simulation that are
/// the same in both [simulation modes](crate::common_utils::simulation_mode).
///
/// The wake type depends on the mode, see
/// [`SimulationMode::LiftingLineWake`](crate::common_utils::simulation_mode::SimulationMode::LiftingLineWake):
/// a steady simulation only has a [`QuasiSteadyWake`], while a dynamic simulation has a
/// [`WakeData`], with either a quasi-steady or a dynamic wake. How the wake is updated is not part
/// of this trait, as it differs between the modes.
pub trait WakeModel: Sized {
    /// Builds the wake from the simulation settings and the line force model
    ///
    /// # Errors
    /// If the settings ask for a wake that does not exist for this wake model, e.g., a dynamic wake
    /// in a steady simulation, or if the settings of the wake are not valid.
    fn from_settings(
        settings: &SimulationSettings,
        line_force_model: &LineForceModel,
    ) -> Result<Self, Error>;

    /// The symmetry condition of the wake
    fn symmetry_condition(&self) -> SymmetryCondition;

    /// The points of the wake where the freestream velocity must be given, i.e., the points that
    /// move with the flow. Empty for a quasi-steady wake.
    fn freestream_velocity_points(&self) -> &[SpatialVector];

    /// Calculates the induced velocities from the wake at the given points, based on the state of
    /// the wake at the last completed solution.
    fn induced_velocities(&self, points: &[SpatialVector]) -> Vec<SpatialVector>;

    /// Serialize the wake as a legacy VTK PolyData buffer, with the strength and viscous core
    /// length as cell data. See [`vtk::polygons_as_vtk`] for more on the format.
    fn wake_as_vtk(&self, binary: bool) -> Vec<u8>;
}

impl WakeModel for QuasiSteadyWake {
    /// Builds the quasi-steady wake.
    ///
    /// # Errors
    /// If the settings are for a dynamic wake. A steady simulation can only use the quasi-steady
    /// wake, as the dynamic wake is found by time stepping.
    fn from_settings(
        settings: &SimulationSettings,
        _line_force_model: &LineForceModel,
    ) -> Result<Self, Error> {
        match settings {
            SimulationSettings::QuasiSteady(settings) => Ok(QuasiSteadyWake::new(settings.wake.clone())),
            SimulationSettings::Dynamic(_) => Err(Error::InvalidInput(
                "A steady simulation can only use quasi-steady simulation settings, as the dynamic \
                wake is found by time stepping. Use quasi-steady settings, or a dynamic simulation \
                (time steps until the wake has converged)".to_string()
            )),
        }
    }

    fn symmetry_condition(&self) -> SymmetryCondition {
        self.settings.symmetry_condition
    }

    fn freestream_velocity_points(&self) -> &[SpatialVector] {
        &[]
    }

    fn induced_velocities(&self, points: &[SpatialVector]) -> Vec<SpatialVector> {
        QuasiSteadyWake::induced_velocities(self, points)
    }

    fn wake_as_vtk(&self, binary: bool) -> Vec<u8> {
        QuasiSteadyWake::wake_as_vtk(self, binary)
    }
}

#[derive(Clone, Debug)]
/// The wake model of a dynamic lifting line simulation, which can be either quasi-steady or
/// dynamic. A steady simulation only uses the [`QuasiSteadyWake`].
pub enum WakeData {
    /// Dynamic wake
    Dynamic(DynamicWake),
    /// Quasi-steady wake
    QuasiSteady(QuasiSteadyWake),
}

impl WakeModel for WakeData {
    /// Builds the wake of the type given by the settings
    ///
    /// # Errors
    /// If the settings of the dynamic wake are not valid.
    fn from_settings(
        settings: &SimulationSettings,
        line_force_model: &LineForceModel,
    ) -> Result<Self, Error> {
        Ok(match settings {
            SimulationSettings::Dynamic(settings) => {
                Self::Dynamic(settings.wake.build(line_force_model)?)
            },
            SimulationSettings::QuasiSteady(settings) => {
                Self::QuasiSteady(QuasiSteadyWake::new(settings.wake.clone()))
            },
        })
    }

    fn symmetry_condition(&self) -> SymmetryCondition {
        match self {
            Self::Dynamic(wake) => wake.potential_theory_settings.symmetry_condition,
            Self::QuasiSteady(wake) => wake.symmetry_condition(),
        }
    }

    fn freestream_velocity_points(&self) -> &[SpatialVector] {
        match self {
            Self::Dynamic(wake) => &wake.points,
            Self::QuasiSteady(wake) => wake.freestream_velocity_points(),
        }
    }

    fn induced_velocities(&self, points: &[SpatialVector]) -> Vec<SpatialVector> {
        match self {
            Self::Dynamic(wake) => wake.induced_velocities(points),
            Self::QuasiSteady(wake) => QuasiSteadyWake::induced_velocities(wake, points),
        }
    }

    fn wake_as_vtk(&self, binary: bool) -> Vec<u8> {
        match self {
            Self::Dynamic(wake) => wake.wake_as_vtk(binary),
            Self::QuasiSteady(wake) => QuasiSteadyWake::wake_as_vtk(wake, binary),
        }
    }
}
