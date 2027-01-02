// Copyright (C) 2024, NTNU 
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use pyo3::prelude::*;
use crate::error::to_py_err;
use stormbird::common_utils::frames::World;

use stormath::spatial_vector::SpatialVector;
use stormath::frame::FrameVector;
use stormbird::line_force_model::builder::LineForceModelBuilder;

use stormbird::line_force_model::LineForceModel as LineForceModelRust;


#[pyclass(from_py_object)]
#[derive(Clone)]
pub struct LineForceModel {
    pub data: LineForceModelRust,
}

impl LineForceModel {
    /// Rotates velocities from world axes to the body axes of the line force model, with the pose
    /// of the model
    fn body_velocity(&self, velocity: &[[f64; 3]]) -> Vec<SpatialVector> {
        let world_velocity: Vec<SpatialVector> = velocity.iter().map(|v| SpatialVector::from(*v)).collect();

        let body_velocity = self.data.pose.inverse()
            .apply_vectors(FrameVector::<World>::slice_from_raw(&world_velocity));

        FrameVector::slice_as_raw(&body_velocity).to_vec()
    }
}

#[pymethods]
impl LineForceModel {
    #[new]
    pub fn new(json_string: String) -> PyResult<Self> {
        let builder = LineForceModelBuilder::new_from_string(&json_string).map_err(
            |e| to_py_err("Failed to create line force model from string", e)
        )?;

        let data = builder.build().map_err(
            |e| to_py_err("Invalid settings for the line force model", e)
        )?;

        Ok(Self { data })
    }

    /// The circulation strength from the angles of attack and the velocity at the control points,
    /// in world axes
    pub fn circulation_strength(
        &self, 
        angles_of_attack: Vec<f64>, 
        velocity: Vec<[f64; 3]>
    ) -> Vec<f64> {
        let rust_velocity = self.body_velocity(&velocity);
        
        let internal_states = self.data.section_models_internal_state(&rust_velocity);

        // A line force model on its own has no state of the dynamic stall models, so the static
        // values are used
        self.data.circulation_strength(&angles_of_attack, &internal_states, &rust_velocity, None)
    }

    /// The angle of attack at each control point, from the velocity at the control points, in
    /// world axes
    pub fn angles_of_attack(&self, velocity: Vec<[f64; 3]>) -> Vec<f64> {
        let rust_velocity = self.body_velocity(&velocity);
        
        self.data.angles_of_attack(&rust_velocity)
    }

    #[getter]
    pub fn ctrl_points(&self) -> Vec<[f64; 3]> {
        self.data.world_geometry.ctrl_points.iter().map(|v| v.raw().0).collect()
    }
    
    #[getter]
    /// The span lines of each sail as given by the builder, in the body frame, before the local
    /// wing angles, as a list per sail of `[start, end]` pairs
    pub fn reference_span_lines(&self) -> Vec<Vec<[[f64; 3]; 2]>> {
        self.data.wing_indices.iter()
            .map(|range| self.data.reference_span_lines[range.clone()].iter()
                .map(|line| [line.start_point.raw().0, line.end_point.raw().0])
                .collect()
            )
            .collect()
    }

    #[getter]
    /// The translation of the current pose of the body, i.e., the body origin in the world frame
    pub fn pose_translation(&self) -> [f64; 3] {
        self.data.pose.translation().raw().0
    }

    #[getter]
    /// The rotation of the current pose of the body, as a unit quaternion `[w, x, y, z]` from body
    /// axes to world axes
    pub fn pose_rotation(&self) -> [f64; 4] {
        self.data.pose.rotation().components()
    }

    #[getter]
    pub fn wing_indices(&self) -> Vec<[usize; 2]> {
        self.data.wing_indices.iter().map(|v| [v.start, v.end]).collect()
    }

    #[getter]
    pub fn ctrl_point_spanwise_distance_non_dimensional(&self) -> Vec<f64> {
        self.data.ctrl_point_spanwise_distances.non_dimensional.clone()
    }
}

#[pymodule]
pub fn line_force_model(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<LineForceModel>()?;
    Ok(())
}
