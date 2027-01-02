// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use pyo3::prelude::*;
use pyo3::types::PyType;
use stormbird::error::Error;

use crate::error::to_py_err;

use stormbird::common_utils::results::simulation::SimulationResult as SimulationResultRust;
use stormbird::common_utils::results::simplfied::SingleSailResult as SingleSailResultRust;
use stormbird::common_utils::forces_and_moments::SectionalForces as SectionalForcesRust;
use stormbird::common_utils::forces_and_moments::IntegratedValues as IntegratedValuesRust;
use stormbird::common_utils::forces_and_moments::SectionalForcesInput as SectionalForcesInputRust;
use stormbird::common_utils::motion::AppliedMotion as AppliedMotionRust;

#[pyclass(from_py_object)]
#[derive(Clone)]
pub struct SectionalForcesInput {
    pub data: SectionalForcesInputRust
}

#[pymethods]
impl SectionalForcesInput {
    #[getter]
    pub fn circulation_strength(&self) -> Vec<f64> {
        self.data.circulation_strength.clone()
    }

    #[getter]
    pub fn velocity(&self) -> Vec<[f64; 3]> {
        self.data.velocity.iter().map(|v| v.0).collect()
    }

    #[getter]
    pub fn angles_of_attack(&self) -> Vec<f64> {
        self.data.angles_of_attack.clone()
    }

    #[getter]
    /// The internal state given to the section model on each line element
    pub fn section_models_internal_state(&self) -> Vec<f64> {
        self.data.section_models_internal_state.clone()
    }

    #[getter]
    /// The amount of stall used for the lift and drag on each line element. This is the dynamic
    /// amount of stall for wings with a dynamic stall model, and zero for section models that are
    /// not built on the foil model.
    pub fn amount_of_stall(&self) -> Vec<f64> {
        self.data.amount_of_stall.clone()
    }

    #[getter]
    pub fn acceleration(&self) -> Vec<[f64; 3]> {
        self.data.acceleration.iter().map(|v| v.0).collect()
    }

    #[getter]
    pub fn rotation_velocity(&self) -> [f64; 3] {
        self.data.rotation_velocity.0
    }
}

#[pyclass(from_py_object)]
#[derive(Clone)]
pub struct SectionalForces {
    pub data: SectionalForcesRust
}

#[pymethods]
impl SectionalForces {
    #[getter]
    pub fn circulatory(&self) -> Vec<[f64; 3]> {
        self.data.circulatory.iter().map(|v| v.0).collect()
    }

    #[getter]
    pub fn sectional_drag(&self) -> Vec<[f64; 3]> {
        self.data.sectional_drag.iter().map(|v| v.0).collect()
    }

    #[getter]
    pub fn added_mass(&self) -> Vec<[f64; 3]> {
        self.data.added_mass.iter().map(|v| v.0).collect()
    }

    #[getter]
    pub fn gyroscopic_moment(&self) -> Vec<[f64; 3]> {
        self.data.gyroscopic_moment.iter().map(|v| v.0).collect()
    }

    #[getter]
    pub fn total(&self) -> Vec<[f64; 3]> {
        self.data.total.iter().map(|v| v.0).collect()
    }
}

#[pyclass(from_py_object)]
#[derive(Clone)]
pub struct IntegratedValues {
    pub data: IntegratedValuesRust
}

#[pymethods]
impl IntegratedValues {
    #[getter]
    pub fn circulatory(&self) -> [f64; 3] {
        self.data.circulatory.0
    }

    #[getter]
    pub fn sectional_drag(&self) -> [f64; 3] {
        self.data.sectional_drag.0
    }

    #[getter]
    pub fn added_mass(&self) -> [f64; 3] {
        self.data.added_mass.0
    }

    #[getter]
    pub fn gyroscopic(&self) -> [f64; 3] {
        self.data.gyroscopic.0
    }

    #[getter]
    pub fn total(&self) -> [f64; 3] {
        self.data.total.0
    }
}

#[pyclass(from_py_object)]
#[derive(Clone)]
/// The motion of the body that was used in a time step: the pose, the total velocity of the body,
/// the velocity of the reference frame, the motion consistency residual and the wing angle rates.
pub struct AppliedMotion {
    pub data: AppliedMotionRust
}

#[pymethods]
impl AppliedMotion {
    #[getter]
    /// The translation of the pose, i.e., the position of the body origin relative to the
    /// reference frame, in world axes
    pub fn translation(&self) -> [f64; 3] {
        self.data.pose.translation().raw().0
    }

    #[getter]
    /// The rotation of the pose, as a unit quaternion `[w, x, y, z]`, from body axes to world axes
    pub fn rotation(&self) -> [f64; 4] {
        self.data.pose.rotation().components()
    }

    #[getter]
    /// The Euler angles of the pose, with the rotation type of the model. They are computed from
    /// the rotation, so angles outside the standard ranges come back in an equivalent form.
    pub fn euler_angles(&self) -> [f64; 3] {
        self.data.euler_angles.0
    }

    #[getter]
    /// The rotation type of the Euler angles, e.g., `"XYZ"`
    pub fn rotation_type(&self) -> String {
        format!("{:?}", self.data.rotation_type)
    }

    #[getter]
    /// The total linear velocity of the body origin, relative to the ground, in body axes, i.e.,
    /// (u, v, w)
    pub fn velocity_linear(&self) -> [f64; 3] {
        self.data.body_velocity.linear.raw().0
    }

    #[getter]
    /// The angular velocity of the body, in body axes, i.e., (p, q, r)
    pub fn velocity_angular(&self) -> [f64; 3] {
        self.data.body_velocity.angular.raw().0
    }

    #[getter]
    /// The velocity of the reference frame relative to the ground, in world axes
    pub fn reference_frame_velocity(&self) -> [f64; 3] {
        self.data.reference_frame_velocity.raw().0
    }

    #[getter]
    /// The linear part of the motion consistency residual, in body axes (m/s). Zero unless the
    /// velocities are given directly.
    pub fn consistency_residual_linear(&self) -> [f64; 3] {
        self.data.consistency_residual.linear.raw().0
    }

    #[getter]
    /// The angular part of the motion consistency residual, in body axes (rad/s). Zero unless the
    /// velocities are given directly.
    pub fn consistency_residual_angular(&self) -> [f64; 3] {
        self.data.consistency_residual.angular.raw().0
    }

    #[getter]
    /// The rate of change of the local wing angle of each wing (rad/s)
    pub fn wing_angle_rates(&self) -> Vec<f64> {
        self.data.wing_angle_rates.clone()
    }

    /// The total linear velocity of the body origin, relative to the ground, in world axes
    pub fn velocity_linear_world(&self) -> [f64; 3] {
        self.data.linear_velocity_world().raw().0
    }

    /// The angular velocity of the body, in world axes
    pub fn velocity_angular_world(&self) -> [f64; 3] {
        self.data.angular_velocity_world().raw().0
    }

    fn __str__(&self) -> String {
        format!("{:?}", self.data)
    }
}

#[pyclass(from_py_object)]
#[derive(Clone)]
pub struct SimulationResult {
    pub data: SimulationResultRust
}

#[pymethods]
impl SimulationResult {
    #[classmethod]
    pub fn from_json_file(_cls: &Bound<'_, PyType>, file_path: String) -> PyResult<SimulationResult> {
        let data = SimulationResultRust::from_json(&file_path).map_err(|e| {
            Self::read_file_error(&file_path, e)
        })?;

        Ok(SimulationResult { data })
    }
    
    #[classmethod]
    pub fn result_history_from_file(_cls: &Bound<'_, PyType>, file_path: String) -> PyResult<Vec<SimulationResult>> {
        let rust_vector = SimulationResultRust::result_history_from_file(&file_path).map_err(|e| {
            Self::read_file_error(&file_path, e)
        })?;

        Ok(rust_vector.iter().map(|v| SimulationResult { data: v.clone() }).collect())
    }

    #[getter]
    /// The time of the result. Zero for a steady result.
    pub fn time(&self) -> f64 {
        self.data.time
    }

    #[getter]
    /// The motion of the body that was used in the time step
    pub fn motion(&self) -> AppliedMotion {
        AppliedMotion { data: self.data.motion.clone() }
    }

    #[getter]
    /// The frame of the result, "Body" or "World". The results from the simulations are in the
    /// body frame, and `to_world` returns a result in the world frame.
    pub fn frame(&self) -> String {
        self.data.frame.to_string()
    }

    #[getter]
    pub fn ctrl_points(&self) -> Vec<[f64; 3]> {
        self.data.ctrl_points.iter().map(|v| v.0).collect()
    }

    #[getter]
    pub fn force_input(&self) -> SectionalForcesInput {
        SectionalForcesInput { data: self.data.force_input.clone() }
    }

    #[getter]
    pub fn sectional_forces(&self) -> SectionalForces {
        SectionalForces { data: self.data.sectional_forces.clone() }
    }

    #[getter]
    pub fn integrated_forces(&self) -> Vec<IntegratedValues> {
        self.data.integrated_forces.iter().map(|v| IntegratedValues { data: v.clone() }).collect()
    }

    #[getter]
    pub fn integrated_moments(&self) -> Vec<IntegratedValues> {
        self.data.integrated_moments.iter().map(|v| IntegratedValues { data: v.clone() }).collect()
    }

    #[getter]
    pub fn input_power(&self) -> Vec<f64> {
        self.data.input_power.clone()
    }

    #[getter]
    pub fn iterations(&self) -> usize {
        self.data.iterations
    }

    #[getter]
    pub fn residual(&self) -> f64 {
        self.data.residual
    }
    
    #[getter]
    pub fn wing_indices(&self) -> Vec<[usize; 2]> {
        let mut out = Vec::with_capacity(self.data.nr_of_wings());
        
        for i in 0..self.data.nr_of_wings() {
            out.push(
                [self.data.wing_indices[i].start, self.data.wing_indices[i].end]
            )
        }
        
        out
    }

    fn __str__(&self) -> String {
        format!("{:?}", self.data)
    }

    pub fn integrated_forces_sum(&self) -> [f64; 3] {
        self.data.integrated_forces_sum().0
    }

    pub fn integrated_moments_sum(&self) -> [f64; 3] {
        self.data.integrated_moments_sum().0
    }

    pub fn input_power_sum(&self) -> f64 {
        self.data.input_power.iter().sum()
    }

    /// The result converted to the world frame, with the pose of the body in the result: vectors
    /// are rotated, the control points are transformed, and the moments are moved from the body
    /// origin to the world origin. A result that is already in the world frame is returned
    /// unchanged.
    pub fn to_world(&self) -> SimulationResult {
        SimulationResult { data: self.data.to_world() }
    }
}

impl SimulationResult {
    /// Converts an error from reading a result file to a Python error. Errors from reading the
    /// file become an OSError, while errors from parsing the content become a ValueError.
    fn read_file_error(file_path: &str, error: Error) -> PyErr {
        to_py_err(&format!("Failed to read simulation result from file {}", file_path), error)
    }
}

/// Simplified result for a single sail: the total force and moment, and the input power
#[pyclass(from_py_object)]
#[derive(Clone)]
pub struct SingleSailResult {
    pub data: SingleSailResultRust
}

#[pymethods]
impl SingleSailResult {
    #[getter]
    pub fn force(&self) -> [f64; 3] {
        self.data.force.0
    }

    #[getter]
    pub fn moment(&self) -> [f64; 3] {
        self.data.moment.0
    }

    #[getter]
    pub fn input_power(&self) -> f64 {
        self.data.input_power
    }

    fn __str__(&self) -> String {
        format!("{:?}", self.data)
    }
}
