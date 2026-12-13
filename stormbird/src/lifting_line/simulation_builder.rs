// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! A builder for the [Simulation] struct.

use serde::{Serialize, Deserialize};

use crate::lifting_line::prelude::*;
use crate::lifting_line::wake::{
    frozen_wake::FrozenWake,
    dynamic_wake::builder::DynamicWakeBuilder,
    WakeModel,
};

use crate::lifting_line::wake::settings::QuasiSteadyWakeSettings;
use crate::lifting_line::solvers::iterative::{IterativeBuilder, IterativeSolverDefaults};

use super::simulation::Simulation;

use crate::common_utils::simulation_mode::SimulationMode;

use stormath::frame::FrameVector;

use crate::error::Error;

#[derive(Debug, Serialize, Deserialize, Default, Clone)]
#[serde(deny_unknown_fields)]
/// Settings for a simulation with a quasi-steady wake.
pub struct QuasiSteadySettings {
    /// Builder for the solver. The default (`None`) depends on the simulation mode.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub solver: Option<SolverBuilder>,
    /// Settings for the quasi-steady wake
    #[serde(default)]
    pub wake: QuasiSteadyWakeSettings,
}

#[derive(Debug, Serialize, Deserialize, Default, Clone)]
#[serde(deny_unknown_fields)]
/// Settings for a simulation with a dynamic wake. Only used in the dynamic simulation mode.
pub struct DynamicSettings {
    /// Builder for the solver. The default (`None`) depends on the simulation mode.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub solver: Option<SolverBuilder>,
    /// Builder for the dynamic wake
    #[serde(default)]
    pub wake: DynamicWakeBuilder,
}


#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(deny_unknown_fields)]
/// The wake model of the simulation, together with the settings of the wake and the solver.
///
/// The variant chooses the *wake*, not the [simulation mode](crate::common_utils::simulation_mode),
/// which is chosen when the simulation is built. Both variants can be used in the dynamic mode,
/// while the steady mode can only use `QuasiSteady`.
pub enum SimulationSettings {
    /// Quasi-steady wake, made of horseshoe vortices aligned with the felt freestream in each
    /// solution
    QuasiSteady(QuasiSteadySettings),
    /// Dynamic wake, made of vortex panels that are shed from the wings and moved with the flow in
    /// each time step. Only in the dynamic mode.
    Dynamic(DynamicSettings),
}

impl Default for SimulationSettings {
    fn default() -> Self {
        SimulationSettings::QuasiSteady(QuasiSteadySettings::default())
    }
}

#[derive(Debug, Serialize, Deserialize, Clone)]
#[serde(deny_unknown_fields)]
/// Builder for the [Simulation] struct.
pub struct SimulationBuilder {
    /// Builder for the line force model
    pub line_force_model: LineForceModelBuilder,
    /// Settings that determine the type of simulation
    #[serde(default)]
    pub simulation_settings: SimulationSettings,
    /// The initial velocity of the reference frame (the world frame) relative to the ground, in
    /// world axes. Kept until it is changed by the motion input. For instance, the velocity of a
    /// ship with a constant velocity, where the heading is given by the initial pose of the line
    /// force model. Only used in the dynamic mode: a steady simulation takes the reference frame
    /// velocity as an argument to each solve. It is checked against the symmetry plane of the wake
    /// in both modes.
    #[serde(default)]
    pub reference_frame_velocity: FrameVector<World>,
}

impl SimulationBuilder {
    /// Creates a new builder from a line force model builder and simulation settings
    pub fn new(
        line_force_model: LineForceModelBuilder,
        simulation_settings: SimulationSettings,
    ) -> Self {
        SimulationBuilder {
            line_force_model,
            simulation_settings,
            reference_frame_velocity: FrameVector::zero(),
        }
    }

    /// Creates a new simulation builder by parsing the string as a JSON object. The parsing is
    /// done using the serde_json library.
    pub fn new_from_string(setup_string: &str) -> Result<Self, Error> {
        let builder = serde_json::from_str(setup_string)?;
        
        Ok(builder)
    }

    /// Creates a new simulation builder by reading the file at the given path and parsing the 
    /// content as a JSON object. The parsing is done using the [SimulationBuilder::new_from_string]
    /// method.
    pub fn new_from_file(file_path: &str) -> Result<Self, Error> {
        let string = std::fs::read_to_string(file_path)?;

        Self::new_from_string(&string)
    }

    /// Checks that the settings are consistent. At the moment, this checks the settings of the line
    /// force model, see [`LineForceModelBuilder::check_settings`], that dynamic stall models are
    /// only used together with a dynamic simulation, and the settings of the dynamic wake, if
    /// used, see [`DynamicWakeBuilder::settings_is_valid`].
    pub fn check_settings(&self) -> Result<(), Error> {
        self.line_force_model.check_settings()?;

        let has_dynamic_stall = self.line_force_model.wing_builders.iter()
            .any(|wing_builder| wing_builder.dynamic_stall.is_some());

        if has_dynamic_stall && matches!(self.simulation_settings, SimulationSettings::QuasiSteady(_)) {
            return Err(Error::InvalidInput(
                "The dynamic stall model can only be used together with dynamic simulation \
                settings, as it depends on the time history of the flow".to_string()
            ));
        }

        if let SimulationSettings::Dynamic(settings) = &self.simulation_settings {
            settings.wake.settings_is_valid()?;
        }

        self.symmetry_condition().check_reference_frame_velocity(self.reference_frame_velocity)?;

        Ok(())
    }

    /// The symmetry condition of the wake
    fn symmetry_condition(&self) -> SymmetryCondition {
        match &self.simulation_settings {
            SimulationSettings::Dynamic(settings) => settings.wake.symmetry_condition,
            SimulationSettings::QuasiSteady(settings) => settings.wake.symmetry_condition,
        }
    }

    /// Builds the [Simulation] struct based on the current state of the builder, in the given
    /// [simulation mode](crate::common_utils::simulation_mode), e.g., `build::<Steady>()` or
    /// `build::<Dynamic>()`. The builder itself does not depend on the mode.
    ///
    /// # Errors
    /// If the settings are not consistent, see [SimulationBuilder::check_settings], or if a
    /// steady simulation is built with dynamic simulation settings: a steady simulation can only
    /// use the quasi-steady wake, see
    /// [`LiftingLineWake`](crate::common_utils::simulation_mode::SimulationMode::LiftingLineWake).
    pub fn build<M: SimulationMode>(&self) -> Result<Simulation<M>, Error> {
        self.check_settings()?;

        let line_force_model = self.line_force_model.build()?;

        let wake_data = M::LiftingLineWake::from_settings(&self.simulation_settings, &line_force_model)?;

        let frozen_wake = FrozenWake::initialize(line_force_model.wing_indices.clone());

        // **Temporary**: the defaults of the solver depend on the wake type, as before the
        // builders with mode-dependent defaults. Replaced by the defaults of the mode in the
        // following commit.
        let (solver_builder, iterative_defaults) = match &self.simulation_settings {
            SimulationSettings::QuasiSteady(settings) => (
                settings.solver.clone().unwrap_or(SolverBuilder::Linearized(Default::default())),
                IterativeSolverDefaults {
                    max_iterations_per_time_step: 1000,
                    damping_factor: 0.04,
                    start_with_linearized_solution: false,
                },
            ),
            SimulationSettings::Dynamic(settings) => (
                settings.solver.clone().unwrap_or(SolverBuilder::Iterative(IterativeBuilder::default())),
                IterativeSolverDefaults {
                    max_iterations_per_time_step: 40,
                    damping_factor: 0.05,
                    start_with_linearized_solution: false,
                },
            ),
        };

        let solver = solver_builder.build_with_defaults(&iterative_defaults);

        Ok(Simulation::from_parts(
            line_force_model,
            self.reference_frame_velocity,
            wake_data,
            frozen_wake,
            solver,
        ))
    }
}