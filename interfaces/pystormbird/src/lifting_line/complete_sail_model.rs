// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Interface to a complete simulation model for sails

use pyo3::prelude::*;
use crate::error::to_py_err;

use stormbird::lifting_line::complete_sail_model::CompleteSailModel as CompleteSailModelRust;
use stormath::spatial_vector::SpatialVector;
use stormath::frame::FrameVector;

use super::simulation::motion_input_from_python;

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

    /// The freestream velocity at all the points where it is needed by the simulation, in the
    /// global coordinate system. This is the true wind only. The velocity of the ship and the
    /// motion of the sails are added by the simulation itself, as is the effect of the inflow
    /// corrections.
    #[pyo3(signature=(
        *,
        wind_condition,
        time
    ))]
    pub fn freestream_velocity(
        &self,
        wind_condition: WindCondition,
        time: f64,
    ) -> Vec<[f64; 3]> {
        let freestream_velocity = self.data.freestream_velocity(
            &wind_condition.data,
            time,
        );

        freestream_velocity.iter().map(|v| v.0).collect()
    }

    /// Applies the controller based on a freestream velocity, e.g., from `freestream_velocity`.
    /// The `ship_velocity` is the speed of the ship, which gives the velocity of the reference
    /// frame used for the apparent wind.
    #[pyo3(signature=(
        *,
        time,
        time_step,
        loading,
        ship_velocity,
        freestream_velocity
    ))]
    pub fn apply_controller_based_on_freestream(
        &mut self,
        time: f64,
        time_step: f64,
        loading: f64,
        ship_velocity: f64,
        freestream_velocity: Vec<[f64; 3]>
    ) {
        let freestream_velocity_rs: Vec<SpatialVector> = freestream_velocity.iter().map(
            |v| SpatialVector::from(*v)
        ).collect();

        self.data.apply_controller_based_on_freestream(
            time,
            time_step,
            loading,
            ship_velocity,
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

    #[pyo3(signature=(
        translation,
        rotation,
        *,
        body_velocity = "static",
        velocity_linear = None,
        velocity_angular = None,
        velocity_in_body_frame = true,
    ))]
    /// Sets the motion of the sails for the next time step, with the same arguments as
    /// `Simulation.set_motion`. The velocity of the ship is not part of the motion, as it is given
    /// by the ship velocity in each call to the model. Given linear velocities are therefore the
    /// velocities relative to the moving ship.
    pub fn set_motion(
        &mut self,
        translation: [f64; 3],
        rotation: [f64; 3],
        body_velocity: &str,
        velocity_linear: Option<[f64; 3]>,
        velocity_angular: Option<[f64; 3]>,
        velocity_in_body_frame: bool,
    ) -> PyResult<()> {
        let motion = motion_input_from_python(
            translation,
            rotation,
            body_velocity,
            velocity_linear,
            velocity_angular,
            velocity_in_body_frame,
            None,
            self.data.lifting_line_simulation.line_force_model.rotation_type,
        )?;

        self.data.set_motion(motion).map_err(
            |e| to_py_err("Failed to set the motion", e)
        )
    }

    /// The velocity of the reference frame, in the global coordinate system, for the given ship
    /// velocity. The ship moves along the thrust direction in the settings, rotated with the
    /// current pose and projected onto the horizontal plane.
    pub fn reference_frame_velocity_from_ship_speed(&self, ship_velocity: f64) -> [f64; 3] {
        self.data.reference_frame_velocity_from_ship_speed(ship_velocity).raw().0
    }

    /// Same as `simulate_steady_state_condition`, but with the velocity of the reference frame
    /// given as a vector in the global coordinate system.
    #[pyo3(signature=(
        *,
        wind_condition,
        reference_frame_velocity,
        controller_loading
    ))]
    pub fn simulate_steady_state_condition_with_reference_frame_velocity(
        &mut self,
        wind_condition: WindCondition,
        reference_frame_velocity: [f64; 3],
        controller_loading: f64
    ) -> SimulationResult {
        let result_rs = self.data.simulate_steady_state_condition_with_reference_frame_velocity(
            &wind_condition.data,
            FrameVector::from_raw(SpatialVector::from(reference_frame_velocity)),
            controller_loading
        );

        SimulationResult {
            data: result_rs
        }
    }

    /// Same as `simulate_optimal_steady_state_condition`, but with the velocity of the reference
    /// frame given as a vector in the global coordinate system. The delivered power is the thrust
    /// times the component of the velocity along the thrust direction.
    #[pyo3(signature=(
        *,
        wind_condition,
        reference_frame_velocity,
        max_loading
    ))]
    pub fn simulate_optimal_steady_state_condition_with_reference_frame_velocity(
        &mut self,
        wind_condition: WindCondition,
        reference_frame_velocity: [f64; 3],
        max_loading: f64
    ) -> SimulationResult {
        let result_rs = self.data.simulate_optimal_steady_state_condition_with_reference_frame_velocity(
            &wind_condition.data,
            FrameVector::from_raw(SpatialVector::from(reference_frame_velocity)),
            max_loading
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
