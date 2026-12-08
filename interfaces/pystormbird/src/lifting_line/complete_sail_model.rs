// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Interface to a complete simulation model for sails

use pyo3::prelude::*;
use crate::error::to_py_err;

use stormbird::lifting_line::complete_sail_model::CompleteSailModel as CompleteSailModelRust;
use stormath::spatial_vector::SpatialVector;

use crate::wind::wind_condition::WindCondition;

use crate::result_structs::{SimulationResult, SingleSailResult};

use crate::wind::environment::WindEnvironment;
use crate::span_varying_internal_state;

#[pyclass]
pub struct CompleteSailModel {
    data: CompleteSailModelRust
}

#[pymethods]
impl CompleteSailModel {
    #[new]
    pub fn new(setup_string: String) -> PyResult<Self> {
        let data = CompleteSailModelRust::new_from_string(&setup_string).map_err(
            |e| to_py_err("Failed to create complete sail model from string", e)
        )?;

        Ok(Self { data })
    }

    /// The number of sails in the model
    pub fn get_number_of_sails(&self) -> usize {
        self.data.get_number_of_sails()
    }

    /// Runs multiple steady state simulations with different controller loadings, and returns the
    /// result with the highest effective power. That is, the power delivered by the thrust, minus
    /// the power that is used by the sails. The number of loadings that are tested is defined by
    /// the model settings.
    #[pyo3(signature=(
        *,
        wind_condition,
        ship_velocity,
        max_loading
    ))]
    pub fn simulate_optimal_steady_state_condition(
        &mut self,
        wind_condition: WindCondition,
        ship_velocity: f64,
        max_loading: f64
    ) -> SimulationResult {
        let result_rs = self.data.simulate_optimal_steady_state_condition(
            &wind_condition.data,
            ship_velocity,
            max_loading
        );

        SimulationResult {
            data: result_rs
        }
    }

    /// Applies the controller and simulates a single steady state condition
    #[pyo3(signature=(
        *,
        wind_condition,
        ship_velocity,
        controller_loading
    ))]
    pub fn simulate_steady_state_condition(
        &mut self,
        wind_condition: WindCondition,
        ship_velocity: f64,
        controller_loading: f64
    ) -> SimulationResult {
        let result_rs = self.data.simulate_steady_state_condition(
            &wind_condition.data,
            ship_velocity,
            controller_loading
        );

        SimulationResult {
            data: result_rs
        }
    }

    /// Same as `simulate_steady_state_condition`, but the result is simplified to the total force
    /// and moment and the input power for each sail.
    #[pyo3(signature=(
        *,
        wind_condition,
        ship_velocity,
        controller_loading
    ))]
    pub fn simulate_steady_state_condition_simple_output(
        &mut self,
        wind_condition: WindCondition,
        ship_velocity: f64,
        controller_loading: f64
    ) -> Vec<SingleSailResult> {
        let results_rs = self.data.simulate_steady_state_condition_simple_output(
            &wind_condition.data,
            ship_velocity,
            controller_loading
        );

        results_rs.into_iter().map(
            |result| SingleSailResult { data: result }
        ).collect()
    }

    /// Same as `simulate_optimal_steady_state_condition`, but the result is simplified to the
    /// total force and moment and the input power for each sail.
    #[pyo3(signature=(
        *,
        wind_condition,
        ship_velocity,
        max_loading
    ))]
    pub fn simulate_optimal_steady_state_condition_simple_output(
        &mut self,
        wind_condition: WindCondition,
        ship_velocity: f64,
        max_loading: f64
    ) -> Vec<SingleSailResult> {
        let results_rs = self.data.simulate_optimal_steady_state_condition_simple_output(
            &wind_condition.data,
            ship_velocity,
            max_loading
        );

        results_rs.into_iter().map(
            |result| SingleSailResult { data: result }
        ).collect()
    }

    #[pyo3(signature=(
        *,
        time,
        time_step,
        wind_condition,
        ship_velocity,
        controller_loading
    ))]
    pub fn apply_controller_based_on_wind_condition(
        &mut self,
        time: f64,
        time_step: f64,
        wind_condition: WindCondition,
        ship_velocity: f64,
        controller_loading: f64
    ) {
        self.data.apply_controller_based_on_wind_condition(
            time,
            time_step,
            &wind_condition.data,
            ship_velocity,
            controller_loading
        );
    }

    /// The freestream velocity at all the points where it is needed by the simulation. That is,
    /// the apparent wind, including the effect of the ship velocity and inflow corrections.
    ///
    /// The `time_step` is the time step of the next `do_step`. It is only used when the motion of
    /// the sails is set with finite difference velocities, to compute the velocity of the sails,
    /// which is part of the apparent wind direction used for the inflow corrections.
    #[pyo3(signature=(
        *,
        wind_condition,
        ship_velocity,
        time,
        time_step
    ))]
    pub fn freestream_velocity(
        &self,
        wind_condition: WindCondition,
        ship_velocity: f64,
        time: f64,
        time_step: f64
    ) -> Vec<[f64; 3]> {
        let freestream_velocity = self.data.freestream_velocity(
            &wind_condition.data,
            ship_velocity,
            time,
            time_step
        );

        freestream_velocity.iter().map(|v| v.0).collect()
    }

    #[pyo3(signature=(
        *,
        time,
        time_step,
        loading,
        freestream_velocity
    ))]
    pub fn apply_controller_based_on_freestream(
        &mut self,
        time: f64,
        time_step: f64,
        loading: f64,
        freestream_velocity: Vec<[f64; 3]>
    ) {
        let freestream_velocity_rs: Vec<SpatialVector> = freestream_velocity.iter().map(
            |v| SpatialVector::from(*v)
        ).collect();

        self.data.apply_controller_based_on_freestream(
            time,
            time_step,
            loading,
            &freestream_velocity_rs
        );
    }

    #[pyo3(signature=(
        *,
        time,
        time_step,
        loading,
        simulation_result
    ))]
    pub fn apply_controller_based_on_simulation_result(
        &mut self,
        time: f64,
        time_step: f64,
        loading: f64,
        simulation_result: SimulationResult
    ) {
        self.data.apply_controller_based_on_simulation_result(
            time,
            time_step,
            loading,
            &simulation_result.data
        );
    }

    #[pyo3(signature=(
        *,
        time,
        time_step,
        wind_condition,
        ship_velocity
    ))]
    pub fn do_step(
        &mut self,
        time: f64,
        time_step: f64,
        wind_condition: WindCondition,
        ship_velocity: f64
    ) -> SimulationResult {

        let result_rs = self.data.do_step(
            time,
            time_step,
            &wind_condition.data,
            ship_velocity
        );

        SimulationResult {
            data: result_rs
        }
    }

    #[pyo3(signature=(
        *,
        end_time,
        time_step,
        wind_condition,
        ship_velocity
    ))]
    pub fn do_multiple_steps(
        &mut self,
        end_time: f64,
        time_step: f64,
        wind_condition: WindCondition,
        ship_velocity: f64
    ) -> Vec<SimulationResult> {

        let results_rs = self.data.do_multiple_steps(
            end_time,
            time_step,
            &wind_condition.data,
            ship_velocity
        );

        let mut out = Vec::with_capacity(results_rs.len());

        for i in 0..results_rs.len() {
            out.push(
                SimulationResult {
                    data: results_rs[i].clone()
                }
            )
        }

        out
    }

    /// True if the model has a controller
    pub fn has_controller(&self) -> bool {
        self.data.has_controller()
    }

    /// The velocity vector of the ship for the given ship velocity. The ship is assumed to move in
    /// the opposite direction of the `zero_direction_vector` in the wind environment.
    pub fn ship_velocity_vector(&self, ship_velocity: f64) -> [f64; 3] {
        self.data.ship_velocity_vector(ship_velocity).0
    }

    /// Same as `simulate_steady_state_condition`, but with the velocity of the ship given as a
    /// vector
    #[pyo3(signature=(
        *,
        wind_condition,
        ship_velocity_vector,
        controller_loading
    ))]
    pub fn simulate_steady_state_condition_with_ship_velocity_vector(
        &mut self,
        wind_condition: WindCondition,
        ship_velocity_vector: [f64; 3],
        controller_loading: f64
    ) -> SimulationResult {
        let result_rs = self.data.simulate_steady_state_condition_with_ship_velocity_vector(
            &wind_condition.data,
            SpatialVector::from(ship_velocity_vector),
            controller_loading
        );

        SimulationResult {
            data: result_rs
        }
    }

    /// Same as `simulate_optimal_steady_state_condition`, but with the velocity of the ship given
    /// as a vector. The delivered power is the thrust times the component of the ship velocity
    /// along the thrust direction in the settings.
    #[pyo3(signature=(
        *,
        wind_condition,
        ship_velocity_vector,
        max_loading
    ))]
    pub fn simulate_optimal_steady_state_condition_with_ship_velocity_vector(
        &mut self,
        wind_condition: WindCondition,
        ship_velocity_vector: [f64; 3],
        max_loading: f64
    ) -> SimulationResult {
        let result_rs = self.data.simulate_optimal_steady_state_condition_with_ship_velocity_vector(
            &wind_condition.data,
            SpatialVector::from(ship_velocity_vector),
            max_loading
        );

        SimulationResult {
            data: result_rs
        }
    }

    /// Same as `freestream_velocity`, but with the velocity of the ship given as a vector
    #[pyo3(signature=(
        *,
        wind_condition,
        ship_velocity_vector,
        time,
        time_step
    ))]
    pub fn freestream_velocity_with_ship_velocity_vector(
        &self,
        wind_condition: WindCondition,
        ship_velocity_vector: [f64; 3],
        time: f64,
        time_step: f64
    ) -> Vec<[f64; 3]> {
        let freestream_velocity = self.data.freestream_velocity_with_ship_velocity_vector(
            &wind_condition.data,
            SpatialVector::from(ship_velocity_vector),
            time,
            time_step
        );

        freestream_velocity.iter().map(|v| v.0).collect()
    }

    /// Same as `do_step`, but with the velocity of the ship given as a vector
    #[pyo3(signature=(
        *,
        time,
        time_step,
        wind_condition,
        ship_velocity_vector
    ))]
    pub fn do_step_with_ship_velocity_vector(
        &mut self,
        time: f64,
        time_step: f64,
        wind_condition: WindCondition,
        ship_velocity_vector: [f64; 3]
    ) -> SimulationResult {
        let result_rs = self.data.do_step_with_ship_velocity_vector(
            time,
            time_step,
            &wind_condition.data,
            SpatialVector::from(ship_velocity_vector)
        );

        SimulationResult {
            data: result_rs
        }
    }

    pub fn internal_state(&self) -> Vec<f64> {
        self.data.lifting_line_simulation.line_force_model.internal_state_representative_values()
    }

    pub fn local_wing_angles(&self) -> Vec<f64> {
        self.data.lifting_line_simulation.line_force_model.local_wing_angles.clone()
    }

    pub fn set_local_wing_angles(&mut self, local_wing_angles: Vec<f64>) {
        self.data.set_local_wing_angles(&local_wing_angles);
    }

    pub fn set_internal_state(&mut self, internal_state: Vec<f64>) {
        self.data.set_internal_state(&internal_state);
    }

    /// Sets an internal state for a wing that is linearly interpolated between non-dimensional
    /// span locations, running from -0.5 to 0.5.
    pub fn set_internal_state_linear(
        &mut self,
        wing_index: usize,
        locations: Vec<f64>,
        values: Vec<f64>
    ) -> PyResult<()> {
        span_varying_internal_state::set_internal_state_linear(
            &mut self.data.lifting_line_simulation.line_force_model, wing_index, locations, values
        )
    }

    /// Sets an internal state for a wing that is constant within zones along the span. The zones
    /// are defined by their boundaries, given as non-dimensional span locations, with one more
    /// boundary than values.
    pub fn set_internal_state_piecewise_constant(
        &mut self,
        wing_index: usize,
        boundaries: Vec<f64>,
        values: Vec<f64>
    ) -> PyResult<()> {
        span_varying_internal_state::set_internal_state_piecewise_constant(
            &mut self.data.lifting_line_simulation.line_force_model, wing_index, boundaries, values
        )
    }

    pub fn get_wind_environment(&self) -> WindEnvironment {
        WindEnvironment{
            data: self.data.wind_environment.clone()
        }
    }
}
