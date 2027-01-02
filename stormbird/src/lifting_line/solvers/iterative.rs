// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The iterative lifting line solver, together with its settings.

use serde::{Serialize, Deserialize};

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;
use stormath::frame::FrameVector;

use crate::line_force_model::prelude::*;
use crate::common_utils::prelude::*;
use crate::common_utils::frames::Body;
use crate::lifting_line::wake::prelude::*;
use crate::section_models::dynamic_stall::DynamicStallState;
use super::velocity_corrections::InducedVelocitySettings;

use super::linearized::{Linearized, InducedVelocityCorrectionMethod};

#[derive(Debug, Default, Copy, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The variable that is updated in each iteration of the iterative solver
pub enum VariableToUpdate {
    /// The circulation strength is updated directly, with damping
    #[default]
    CirculationStrength,
    /// The angles of attack are updated with damping, and the circulation strength is computed from
    /// the angles of attack
    AngleOfAttack
}

/// The defaults of the iterative solver that depend on the
/// [simulation mode](crate::common_utils::simulation_mode), i.e., the values that an
/// [`IterativeBuilder`] uses for the fields that are not set. The values of each mode are given
/// by [`ITERATIVE_SOLVER_DEFAULTS`](crate::common_utils::simulation_mode::SimulationMode::ITERATIVE_SOLVER_DEFAULTS).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IterativeSolverDefaults {
    /// Maximum number of iterations in each solution
    pub max_iterations_per_time_step: usize,
    /// Damping factor for the update of the variable in each iteration
    pub damping_factor: Float,
    /// Whether the iterations start from the solution of the linearized solver
    pub start_with_linearized_solution: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Builder for the [`Iterative`] solver.
///
/// The fields that are `None` get the defaults of the simulation mode when the solver is built,
/// see [`IterativeSolverDefaults`]. A value that is set is used in both modes. `None` is kept
/// when the builder is serialized, so that a setup file does not fix the defaults of one mode.
pub struct IterativeBuilder {
    /// Maximum number of iterations in each solution. Default: 1000 in the steady mode, 20 in the
    /// dynamic mode.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_iterations_per_time_step: Option<usize>,
    /// Damping factor for the update of the variable in each iteration. Default: 0.04 in the
    /// steady mode, 0.05 in the dynamic mode. The iterations only converge for a damping factor
    /// below a limit that decreases with the width of the strips relative to the chord.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damping_factor: Option<Float>,
    /// The solver stops when the average absolute residual is below this value (default 1e-4)
    #[serde(default="IterativeBuilder::default_residual_tolerance_absolute")]
    pub residual_tolerance_absolute: Float,
    /// The solver stops when the maximum change in the circulation strength is below this value
    /// (default 1e-6)
    #[serde(default="IterativeBuilder::default_strength_difference_tolerance")]
    pub strength_difference_tolerance: Float,
    /// How the induced velocities are used, including optional empirical corrections
    #[serde(default)]
    pub induced_velocities: InducedVelocitySettings,
    /// If true, the circulation corrections in the line force model are not applied during the
    /// iterations (default false)
    #[serde(default)]
    pub use_raw_circulation_during_iterations: bool,
    /// If true, the iterations start from the solution of the linearized solver. Default: true in
    /// the steady mode, false in the dynamic mode.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_with_linearized_solution: Option<bool>,
    /// Factor multiplied with the initial solution before the iterations start (default 1.0)
    #[serde(default="IterativeBuilder::default_one")]
    pub correction_factor_initial_solution: Float,
    /// The variable to update in each iteration
    #[serde(default)]
    pub variable_to_update: VariableToUpdate
}

impl IterativeBuilder {
    /// Default tolerance for the residual (1e-4)
    pub fn default_residual_tolerance_absolute() -> Float {1e-4}
    /// Default tolerance for the change in the circulation strength (1e-6)
    pub fn default_strength_difference_tolerance() -> Float {1e-6}
    /// Returns 1.0. Used as the default value for factors.
    pub fn default_one() -> Float {1.0}

    /// Builds the iterative solver in the given
    /// [simulation mode](crate::common_utils::simulation_mode), with the defaults of the mode for
    /// the fields that are not set
    pub fn build<M: SimulationMode>(&self) -> Iterative {
        let defaults = M::ITERATIVE_SOLVER_DEFAULTS;

        Iterative {
            max_iterations_per_time_step: self.max_iterations_per_time_step
                .unwrap_or(defaults.max_iterations_per_time_step),
            damping_factor: self.damping_factor.unwrap_or(defaults.damping_factor),
            residual_tolerance_absolute: self.residual_tolerance_absolute,
            strength_difference_tolerance: self.strength_difference_tolerance,
            induced_velocities: self.induced_velocities.clone(),
            use_raw_circulation_during_iterations: self.use_raw_circulation_during_iterations,
            start_with_linearized_solution: self.start_with_linearized_solution
                .unwrap_or(defaults.start_with_linearized_solution),
            correction_factor_initial_solution: self.correction_factor_initial_solution,
            variable_to_update: self.variable_to_update
        }
    }
}

impl Default for IterativeBuilder {
    fn default() -> Self {
        Self {
            max_iterations_per_time_step: None,
            damping_factor: None,
            residual_tolerance_absolute: Self::default_residual_tolerance_absolute(),
            strength_difference_tolerance: Self::default_strength_difference_tolerance(),
            induced_velocities: InducedVelocitySettings::default(),
            use_raw_circulation_during_iterations: false,
            start_with_linearized_solution: None,
            correction_factor_initial_solution: Self::default_one(),
            variable_to_update: VariableToUpdate::default()
        }
    }
}

#[derive(Debug, Clone)]
/// The iterative lifting line solver, which finds the circulation strength with a damped
/// fixed-point iteration. Built from an [`IterativeBuilder`], with all values set.
pub struct Iterative {
    /// Maximum number of iterations in each solution
    pub max_iterations_per_time_step: usize,
    /// Damping factor for the update of the variable in each iteration
    pub damping_factor: Float,
    /// The solver stops when the average absolute residual is below this value
    pub residual_tolerance_absolute: Float,
    /// The solver stops when the maximum change in the circulation strength is below this value
    pub strength_difference_tolerance: Float,
    /// How the induced velocities are used, including optional empirical corrections
    pub induced_velocities: InducedVelocitySettings,
    /// If true, the circulation corrections in the line force model are not applied during the
    /// iterations
    pub use_raw_circulation_during_iterations: bool,
    /// If true, the iterations start from the solution of the linearized solver
    pub start_with_linearized_solution: bool,
    /// Factor multiplied with the initial solution before the iterations start
    pub correction_factor_initial_solution: Float,
    /// The variable to update in each iteration
    pub variable_to_update: VariableToUpdate
}

impl Iterative {
    /// Solves for the circulation strength, starting from the initial solution.
    ///
    /// The solver works in the body frame: the felt freestream velocity must be in body axes, and
    /// the frozen wake must be rotated to body axes, see [`FrozenWake::rotate_to_body_axes`]. The
    /// velocities in the result are in body axes.
    ///
    /// The state of the dynamic stall models, `dynamic_stall`, is used in the force coefficients,
    /// in time-domain simulations. `None` gives the static values, e.g., in a steady simulation.
    pub fn solve(
        &self,
        line_force_model: &LineForceModel,
        felt_ctrl_points_freestream: &[FrameVector<Body>],
        frozen_wake: &mut FrozenWake,
        initial_solution: &[Float],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> SolverResult {
        let felt_ctrl_points_freestream = FrameVector::slice_as_raw(felt_ctrl_points_freestream);

        let mut circulation_strength = self.initialize_circulation(
            line_force_model,
            felt_ctrl_points_freestream,
            frozen_wake,
            initial_solution,
            dynamic_stall,
        );

        let mut ctrl_points_velocity = self.calculate_ctrl_point_velocity(
            line_force_model, 
            felt_ctrl_points_freestream, 
            frozen_wake, 
            &circulation_strength
        );
        
        let mut angles_of_attack = line_force_model.angles_of_attack(&ctrl_points_velocity);

        let mut iterations = 0;
        let mut converged = false;
        let mut residual = 0.0;
        while iterations < self.max_iterations_per_time_step && !converged {
            iterations += 1;

            ctrl_points_velocity = self.calculate_ctrl_point_velocity(
                line_force_model, 
                felt_ctrl_points_freestream, 
                frozen_wake, 
                &circulation_strength
            );

            match self.variable_to_update {
                VariableToUpdate::CirculationStrength => {
                    (converged, residual) = self.update_circulation_strength(
                        line_force_model, 
                        &ctrl_points_velocity, 
                        &mut circulation_strength,
                        &mut angles_of_attack,
                        dynamic_stall,
                    );
                },
                VariableToUpdate::AngleOfAttack => {
                    (converged, residual) = self.update_angle_of_attack(
                        line_force_model, 
                        &ctrl_points_velocity, 
                        &mut circulation_strength,
                        &mut angles_of_attack,
                        dynamic_stall,
                    );
                }
            }
            
        }

        SolverResult {
            input_ctrl_points_velocity: felt_ctrl_points_freestream.to_vec(),
            circulation_strength,
            output_ctrl_points_velocity: ctrl_points_velocity,
            iterations,
            residual
        }
    }

    fn update_circulation_strength(
        &self,
        line_force_model: &LineForceModel,
        ctrl_points_velocity: &[SpatialVector],
        circulation_strength: &mut [Float],
        angles_of_attack: &mut [Float],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> (bool, Float) {
        let nr_ctrl_points = line_force_model.nr_span_lines();

        let new_angles_of_attack = line_force_model.angles_of_attack(ctrl_points_velocity);

        let nr_angles = angles_of_attack.len();

        angles_of_attack.copy_from_slice(&new_angles_of_attack[..nr_angles]);

        let internal_states = line_force_model.section_models_internal_state(ctrl_points_velocity);

        let new_estimated_strength = if self.use_raw_circulation_during_iterations {
            line_force_model.circulation_strength_raw(
                angles_of_attack,
                &internal_states,
                ctrl_points_velocity,
                dynamic_stall,
            )
        } else {
            line_force_model.circulation_strength(
                angles_of_attack,
                &internal_states,
                ctrl_points_velocity,
                dynamic_stall,
            )
        };

        let mut max_strength_difference = 0.0;

        for i in 0..nr_ctrl_points {
            let strength_difference = new_estimated_strength[i] - circulation_strength[i];

            let absolute_strength_difference = strength_difference.abs();

            if absolute_strength_difference > max_strength_difference {
                max_strength_difference = absolute_strength_difference;
            }

            circulation_strength[i] += self.damping_factor * strength_difference;
        }

        let residual = line_force_model.average_residual_absolute(
            circulation_strength,
            angles_of_attack,
            &internal_states,
            ctrl_points_velocity,
            dynamic_stall,
        );

        let mut converged = false;

        if residual < self.residual_tolerance_absolute {
            converged = true;
        }

        if max_strength_difference < self.strength_difference_tolerance {
            converged = true;
        }

        (converged, residual)
    }

    fn update_angle_of_attack(
        &self,
        line_force_model: &LineForceModel,
        ctrl_points_velocity: &[SpatialVector],
        circulation_strength: &mut [Float],
        angles_of_attack: &mut [Float],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> (bool, Float) {
        let nr_ctrl_points = line_force_model.nr_span_lines();

        let new_angles_of_attack = line_force_model.angles_of_attack(ctrl_points_velocity);

        for i in 0..nr_ctrl_points {
            let angle_difference = new_angles_of_attack[i] - angles_of_attack[i];
            angles_of_attack[i] += self.damping_factor * angle_difference;
        }

        let internal_states = line_force_model.section_models_internal_state(ctrl_points_velocity);

        let new_estimated_strength = if self.use_raw_circulation_during_iterations {
            line_force_model.circulation_strength_raw(
                angles_of_attack,
                &internal_states,
                ctrl_points_velocity,
                dynamic_stall,
            )
        } else {
            line_force_model.circulation_strength(
                angles_of_attack,
                &internal_states,
                ctrl_points_velocity,
                dynamic_stall,
            )
        };

        let mut max_strength_difference = 0.0;

        for i in 0..nr_ctrl_points {
            let strength_difference = new_estimated_strength[i] - circulation_strength[i];

            let absolute_strength_difference = strength_difference.abs();

            if absolute_strength_difference > max_strength_difference {
                max_strength_difference = absolute_strength_difference;
            }

            circulation_strength[i] = new_estimated_strength[i];
        }

        let residual = line_force_model.average_residual_absolute(
            circulation_strength,
            angles_of_attack,
            &internal_states,
            ctrl_points_velocity,
            dynamic_stall,
        );

        let mut converged = false;

        if residual < self.residual_tolerance_absolute {
            converged = false;
        }

        if max_strength_difference < self.strength_difference_tolerance {
            converged = false;
        }

        (converged, residual)
    }

    /// Create an initial estimate of the circulation strength at the first iteration
    fn initialize_circulation(
        &self,
        line_force_model: &LineForceModel,
        felt_ctrl_points_freestream: &[SpatialVector],
        frozen_wake: &mut FrozenWake,
        initial_solution: &[Float],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {
        let mut circulation_strength: Vec<Float> = initial_solution.to_vec();
        
        if (self.correction_factor_initial_solution - 1.0).abs() > Float::MIN_POSITIVE {
            for strength in circulation_strength.iter_mut() {
                *strength *= self.correction_factor_initial_solution;
            }
        }

        if self.start_with_linearized_solution {
            // The full correction gives the same initial solution as in earlier versions, which
            // models tuned with the iterative solver depend on. The corrections of the velocities
            // are not used for the initial solution, but the self-induced velocities are neglected
            // if they are neglected in the iterations.
            let linearized_solver = Linearized {
                induced_velocity_correction_method: InducedVelocityCorrectionMethod::FullCorrection,
                induced_velocities: InducedVelocitySettings {
                    neglect_self_induced_velocities:
                        self.induced_velocities.neglect_self_induced_velocities,
                    ..Default::default()
                },
                ..Default::default()
            };

            let linearized_result = linearized_solver.solve(
                line_force_model,
                FrameVector::slice_from_raw(felt_ctrl_points_freestream),
                frozen_wake,
                dynamic_stall,
            );

            circulation_strength = linearized_result.circulation_strength;
        }

        circulation_strength
    }

    /// Calculates the ctrl point velocity from the given circulation strength
    fn calculate_ctrl_point_velocity(
        &self,
        line_force_model: &LineForceModel,
        felt_ctrl_points_freestream: &[SpatialVector],
        frozen_wake: &mut FrozenWake,
        circulation_strength: &[Float],
    ) -> Vec<SpatialVector> {
        frozen_wake.update_induced_velocities_at_control_points(
            circulation_strength
        );

        let ctrl_points_velocity = self.induced_velocities.ctrl_points_velocity(
            felt_ctrl_points_freestream,
            &frozen_wake.induced_velocities_at_control_points
        );

        line_force_model.remove_span_velocity(&ctrl_points_velocity)
    }

    
}
