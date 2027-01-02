// Copyright (C) 2024, NTNU 
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use stormbird::wind::{
    environment::WindEnvironment as WindEnvironmentRust,
};

use stormath::spatial_vector::SpatialVector;

use pyo3::prelude::*;
use crate::error::to_py_err;

use super::wind_condition::WindCondition;

#[pyclass(from_py_object)]
#[derive(Clone)]
pub struct WindEnvironment {
    pub data: WindEnvironmentRust
}

#[pymethods]
impl WindEnvironment {
    #[new]
    pub fn new(setup_string: String) -> PyResult<Self> {
        let data = WindEnvironmentRust::from_json_string(&setup_string).map_err(
            |e| to_py_err("Failed to create wind environment from string", e)
        )?;

        Ok(Self { data })
    }
    
    #[pyo3(signature=(
        *,
        condition,
        location,
    ))]
    pub fn steady_true_wind_velocity_at_location(
        &self, 
        condition: WindCondition,
        location: [f64; 3]
    ) -> f64 {
        let location_internal = SpatialVector::from(location);
        
        self.data.steady_true_wind_velocity_at_location(&condition.data, location_internal)
    }
    
    #[pyo3(signature=(
        *,
        condition,
        location,
    ))]
    pub fn steady_true_wind_velocity_vector_at_location(
        &self, 
        condition: WindCondition,
        location: [f64; 3]
    ) -> [f64; 3] {
        let location_internal = SpatialVector::from(location);
        
        self.data.steady_true_wind_velocity_vector_at_location(&condition.data, location_internal).0
    }
    
    #[pyo3(signature=(
        *,
        condition,
        location,
        time
    ))]
    pub fn unsteady_true_wind_velocity_vector_at_location(
        &self, 
        condition: WindCondition,
        location: [f64; 3],
        time: f64
    ) -> [f64; 3] {
        let location_internal = SpatialVector::from(location);
        
        self.data.unsteady_true_wind_velocity_vector_at_location(&condition.data, location_internal, time).0
    }
    
    #[pyo3(signature=(
        *,
        condition,
        location,
        linear_velocity
    ))]
    pub fn steady_apparent_wind_velocity_vector_at_location(
        &self, 
        condition: WindCondition,
        location: [f64; 3],
        linear_velocity: [f64; 3]
    ) -> [f64; 3] {        
        let location_internal = SpatialVector::from(location);
        let linear_velocity_internal = SpatialVector::from(linear_velocity);
        
        self.data.steady_apparent_wind_velocity_vector_at_location(
            &condition.data, 
            location_internal,
            linear_velocity_internal
        ).0
    }
    
    #[pyo3(signature=(
        *,
        condition,
        location,
        linear_velocity,
        time
    ))]
    pub fn unsteady_apparent_wind_velocity_vector_at_location(
        &self, 
        condition: WindCondition,
        location: [f64; 3],
        linear_velocity: [f64; 3],
        time: f64
    ) -> [f64; 3] {        
        let location_internal = SpatialVector::from(location);
        let linear_velocity_internal = SpatialVector::from(linear_velocity);
        
        self.data.unsteady_apparent_wind_velocity_vector_at_location(
            &condition.data, 
            location_internal,
            linear_velocity_internal,
            time
        ).0
    }
    
    #[pyo3(signature=(
        *,
        condition,
        linear_velocity,
        height = 10.0
    ))]
    pub fn apparent_wind_direction_from_condition_and_linear_velocity(
        &self,
        condition: WindCondition,
        linear_velocity: [f64; 3],
        height: f64
    ) -> f64 {
        
        let linear_velocity_internal = SpatialVector::from(linear_velocity);
        
        self.data.apparent_wind_direction_from_condition_and_linear_velocity(
            &condition.data,
            linear_velocity_internal,
            height
        )
    }
}
