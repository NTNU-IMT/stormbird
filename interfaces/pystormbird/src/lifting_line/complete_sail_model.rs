// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Interface to a complete simulation model for sails, with one class per simulation mode:
//! `CompleteSailModelSteady` for steady-state conditions, and `CompleteSailModelDynamic` for
//! time-domain simulations. The methods that are the same in both modes are generated for both
//! classes by the `complete_sail_model_class` macro.

use pyo3::prelude::*;
use crate::error::to_py_err;

use stormbird::lifting_line::complete_sail_model::CompleteSailModel as CompleteSailModelRust;
use stormbird::common_utils::simulation_mode::{Steady, Dynamic};
use stormbird::common_utils::motion::PoseInput;
use stormath::spatial_vector::SpatialVector;
use stormath::frame::FrameVector;

use super::simulation::motion_input_from_python;

use crate::wind::wind_condition::WindCondition;

use crate::result_structs::{SimulationResult, SingleSailResult};

use crate::wind::environment::WindEnvironment;
use crate::inflow_corrections::InflowCorrections;
use crate::span_varying_internal_state;

/// Defines a Python class for the complete sail model in one simulation mode, with the methods
/// that are shared by both modes, and the methods given for that mode.
///
/// PyO3 allows only one `#[pymethods]` block per class (without the `multiple-pymethods`
/// feature), so the shared methods and the mode-specific methods are generated in the same block.
macro_rules! complete_sail_model_class {
    (
        $(#[$class_attribute:meta])*
        $name:ident, $mode:ty,
        { $($mode_methods:tt)* }
    ) => {
        $(#[$class_attribute])*
        #[pyclass]
        pub struct $name {
            data: CompleteSailModelRust<$mode>
        }

        #[pymethods]
        impl $name {
            #[new]
            pub fn new(setup_string: String) -> PyResult<Self> {
                let data = CompleteSailModelRust::<$mode>::new_from_string(&setup_string).map_err(
                    |e| to_py_err("Failed to create complete sail model from string", e)
                )?;

                Ok(Self { data })
            }

            /// The number of sails in the model
            pub fn get_number_of_sails(&self) -> usize {
                self.data.get_number_of_sails()
            }

            /// True if the model has a controller
            pub fn has_controller(&self) -> bool {
                self.data.has_controller()
            }

            /// The true wind, i.e., the air velocity relative to the ground, at all the points where
            /// the freestream velocity is needed by the simulation, in the global coordinate system,
            /// without the inflow corrections. See `freestream_velocity` for the freestream that the
            /// simulation uses.
            #[pyo3(signature=(
                *,
                wind_condition,
                time
            ))]
            pub fn true_wind_velocity(
                &self,
                wind_condition: WindCondition,
                time: f64,
            ) -> Vec<[f64; 3]> {
                self.data.true_wind_velocity(&wind_condition.data, time)
                    .iter().map(|v| v.0).collect()
            }

            #[getter]
            /// A copy of the inflow corrections of the model, if any, with the state of the last
            /// freestream, e.g., to look at the correction field with `correction_at`
            pub fn inflow_corrections(&self) -> Option<InflowCorrections> {
                self.data.inflow_corrections.clone().map(|data| InflowCorrections { data })
            }

            /// The velocity of the reference frame, in the global coordinate system, for the given
            /// ship velocity. The ship moves along the thrust direction in the settings, rotated
            /// with the current pose and projected onto the horizontal plane.
            pub fn reference_frame_velocity_from_ship_speed(&self, ship_velocity: f64) -> [f64; 3] {
                self.data.reference_frame_velocity_from_ship_speed(ship_velocity).raw().0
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

            /// Sets an internal state for a wing that is linearly interpolated between
            /// non-dimensional span locations, running from -0.5 to 0.5.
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

            /// Sets an internal state for a wing that is constant within zones along the span. The
            /// zones are defined by their boundaries, given as non-dimensional span locations, with
            /// one more boundary than values.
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

            $($mode_methods)*
        }
    };
}

complete_sail_model_class!(
    /// The complete sail model in the steady mode, for steady-state conditions: the ship is at a
    /// fixed pose, and moves with a constant speed, without any time history.
    CompleteSailModelSteady, Steady,
    {
        /// Sets the pose of the ship, e.g., the heading and the heel, which is used by the
        /// following simulations. The pose is given by the translation and the rotation as Euler
        /// angles, with the rotation type of the model, and is relative to a reference frame that
        /// moves with the ship velocity of each simulation.
        pub fn set_pose(&mut self, translation: [f64; 3], rotation: [f64; 3]) {
            let pose = PoseInput::from_euler_angles(
                SpatialVector::from(translation),
                SpatialVector::from(rotation),
                self.data.lifting_line_simulation.line_force_model.rotation_type,
            );

            self.data.set_pose(pose);
        }

        /// The freestream velocity of a steady simulation, at all the points where it is needed by
        /// the simulation, in the global coordinate system: the steady part of the true wind
        /// (without gusts), with the inflow corrections, if any, applied for the ship at rest
        /// relative to the reference frame, which moves with the ship velocity. This is the
        /// freestream that `simulate` uses with the same ship velocity.
        #[pyo3(signature=(
            *,
            wind_condition,
            ship_velocity
        ))]
        pub fn freestream_velocity(
            &mut self,
            wind_condition: WindCondition,
            ship_velocity: f64,
        ) -> Vec<[f64; 3]> {
            self.data.freestream_velocity(&wind_condition.data, ship_velocity)
                .iter().map(|v| v.0).collect()
        }

        /// Applies the controller and simulates a single steady state condition
        #[pyo3(signature=(
            *,
            wind_condition,
            ship_velocity,
            controller_loading
        ))]
        pub fn simulate(
            &mut self,
            wind_condition: WindCondition,
            ship_velocity: f64,
            controller_loading: f64
        ) -> SimulationResult {
            let result_rs = self.data.simulate(
                &wind_condition.data,
                ship_velocity,
                controller_loading
            );

            SimulationResult {
                data: result_rs
            }
        }

        /// Runs multiple steady state simulations with different controller loadings, and returns
        /// the result with the highest effective power. That is, the power delivered by the
        /// thrust, minus the power that is used by the sails. The number of loadings that are
        /// tested is defined by the model settings.
        #[pyo3(signature=(
            *,
            wind_condition,
            ship_velocity,
            max_loading
        ))]
        pub fn simulate_optimal(
            &mut self,
            wind_condition: WindCondition,
            ship_velocity: f64,
            max_loading: f64
        ) -> SimulationResult {
            let result_rs = self.data.simulate_optimal(
                &wind_condition.data,
                ship_velocity,
                max_loading
            );

            SimulationResult {
                data: result_rs
            }
        }

        /// Same as `simulate`, but the result is simplified to the total force and moment and the
        /// input power for each sail.
        #[pyo3(signature=(
            *,
            wind_condition,
            ship_velocity,
            controller_loading
        ))]
        pub fn simulate_simple_output(
            &mut self,
            wind_condition: WindCondition,
            ship_velocity: f64,
            controller_loading: f64
        ) -> Vec<SingleSailResult> {
            let results_rs = self.data.simulate_simple_output(
                &wind_condition.data,
                ship_velocity,
                controller_loading
            );

            results_rs.into_iter().map(
                |result| SingleSailResult { data: result }
            ).collect()
        }

        /// Same as `simulate_optimal`, but the result is simplified to the total force and moment
        /// and the input power for each sail.
        #[pyo3(signature=(
            *,
            wind_condition,
            ship_velocity,
            max_loading
        ))]
        pub fn simulate_optimal_simple_output(
            &mut self,
            wind_condition: WindCondition,
            ship_velocity: f64,
            max_loading: f64
        ) -> Vec<SingleSailResult> {
            let results_rs = self.data.simulate_optimal_simple_output(
                &wind_condition.data,
                ship_velocity,
                max_loading
            );

            results_rs.into_iter().map(
                |result| SingleSailResult { data: result }
            ).collect()
        }

        /// Same as `simulate`, but with the velocity of the reference frame given as a vector in
        /// the global coordinate system.
        #[pyo3(signature=(
            *,
            wind_condition,
            reference_frame_velocity,
            controller_loading
        ))]
        pub fn simulate_with_reference_frame_velocity(
            &mut self,
            wind_condition: WindCondition,
            reference_frame_velocity: [f64; 3],
            controller_loading: f64
        ) -> SimulationResult {
            let result_rs = self.data.simulate_with_reference_frame_velocity(
                &wind_condition.data,
                FrameVector::from_raw(SpatialVector::from(reference_frame_velocity)),
                controller_loading
            );

            SimulationResult {
                data: result_rs
            }
        }

        /// Same as `simulate_optimal`, but with the velocity of the reference frame given as a
        /// vector in the global coordinate system. The delivered power is the thrust times the
        /// component of the velocity along the thrust direction.
        #[pyo3(signature=(
            *,
            wind_condition,
            reference_frame_velocity,
            max_loading
        ))]
        pub fn simulate_optimal_with_reference_frame_velocity(
            &mut self,
            wind_condition: WindCondition,
            reference_frame_velocity: [f64; 3],
            max_loading: f64
        ) -> SimulationResult {
            let result_rs = self.data.simulate_optimal_with_reference_frame_velocity(
                &wind_condition.data,
                FrameVector::from_raw(SpatialVector::from(reference_frame_velocity)),
                max_loading
            );

            SimulationResult {
                data: result_rs
            }
        }
    }
);

complete_sail_model_class!(
    /// The complete sail model in the dynamic mode, for time-domain simulations, also with
    /// quasi-steady models.
    CompleteSailModelDynamic, Dynamic,
    {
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
        /// `SimulationDynamic.set_motion`, except for the reference frame velocity, which is set
        /// from the ship velocity in each call to the model. The pose is therefore relative to a
        /// reference frame that moves with the ship. Given velocities are still the total
        /// velocities of the ship relative to the ground, so the linear velocity must include the
        /// ship velocity.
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

        /// The freestream velocity for the next time step, at all the points where it is needed by
        /// the simulation, in the global coordinate system: the true wind at the given time, with
        /// the inflow corrections, if any, applied with the motion that the next time step will
        /// use (the motion from `set_motion`, with the ship velocity, over the time step). This is
        /// the freestream that `do_step` uses with the same arguments, e.g., for
        /// `apply_controller_based_on_freestream`.
        #[pyo3(signature=(
            *,
            wind_condition,
            time,
            time_step,
            ship_velocity
        ))]
        pub fn freestream_velocity(
            &mut self,
            wind_condition: WindCondition,
            time: f64,
            time_step: f64,
            ship_velocity: f64,
        ) -> Vec<[f64; 3]> {
            self.data.freestream_velocity(&wind_condition.data, time, time_step, ship_velocity)
                .iter().map(|v| v.0).collect()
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

            results_rs.into_iter().map(
                |result| SimulationResult { data: result }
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

        /// Applies the controller based on a freestream velocity, e.g., from
        /// `freestream_velocity`. The `ship_velocity` is the speed of the ship, which gives the
        /// velocity of the reference frame used for the apparent wind.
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
    }
);
