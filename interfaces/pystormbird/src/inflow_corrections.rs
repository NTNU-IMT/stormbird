// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Interface to the inflow corrections: an empirical correction of a velocity field around a set
//! of sails, for the disturbances from a ship. See the `inflow_corrections` module in Stormbird.

use pyo3::prelude::*;
use pyo3::exceptions::PyValueError;

use stormath::spatial_vector::SpatialVector;
use stormath::frame::{FramePoint, FrameVector};
use stormath::rotation::Quaternion;

use stormbird::inflow_corrections::{
    InflowCorrections as InflowCorrectionsRust,
    InflowCorrectionsBuilder,
};
use stormbird::common_utils::frames::Pose;

use crate::error::to_py_err;
use crate::line_force_model::LineForceModel;
use crate::result_structs::AppliedMotion;

#[pyclass(skip_from_py_object)]
#[derive(Clone)]
/// Empirical corrections of a velocity field around a set of sails, for the disturbances from a
/// ship, e.g., from the deck and the superstructure.
///
/// The corrections are defined in a frame that follows the ship, with a pose and a linear velocity
/// that must be set before the velocity is corrected, and act on the air velocity relative to the
/// linear velocity of the ship. The tabulated correction of each sail is applied at its control
/// points, and goes smoothly to no correction away from the sail, with a weight that depends on the
/// distance to the span lines of the sail.
///
/// The structure is independent of the simulations: the pose and the velocity are not synchronized
/// automatically. In the complete sail model, this is done in each step. When the corrections are
/// used with a simulation directly, the typical use for each step is:
///
/// 1. `update_from_motion(motion, ctrl_points_air_velocity)`, with the motion of the step (e.g.,
///    `SimulationDynamic.motion_preview(time_step, reference_frame_velocity)`) and the
///    uncorrected air velocity at the control points, i.e., the first points of
///    `get_freestream_velocity_points`,
/// 2. `correct_velocity(points, air_velocity)` for all the freestream points, and give the result
///    to the simulation.
pub struct InflowCorrections {
    pub data: InflowCorrectionsRust,
}

fn vectors(values: &[[f64; 3]]) -> Vec<SpatialVector> {
    values.iter().map(|value| SpatialVector::from(*value)).collect()
}

#[pymethods]
impl InflowCorrections {
    #[new]
    /// Creates the inflow corrections from a JSON string, with the same format as the
    /// `inflow_corrections` of a complete sail model, for a set of sails given by their span lines.
    ///
    /// Args:
    ///     setup_string: the JSON string with the corrections.
    ///     wing_span_lines: the start and end point of each span line of each sail, in the frame of
    ///         the corrections (the body frame of the ship), as a list per sail of
    ///         `[start, end]` pairs. The control points are the mid points of the span lines.
    pub fn new(setup_string: String, wing_span_lines: Vec<Vec<[[f64; 3]; 2]>>) -> PyResult<Self> {
        let builder = InflowCorrectionsBuilder::new_from_string(&setup_string).map_err(
            |e| to_py_err("Failed to read the inflow corrections", e)
        )?;

        let wing_span_lines: Vec<Vec<[SpatialVector; 2]>> = wing_span_lines.iter()
            .map(|lines| lines.iter()
                .map(|[start, end]| [SpatialVector::from(*start), SpatialVector::from(*end)])
                .collect()
            )
            .collect();

        let data = builder.build(&wing_span_lines).map_err(
            |e| to_py_err("Invalid inflow corrections", e)
        )?;

        Ok(Self { data })
    }

    #[staticmethod]
    /// Creates the inflow corrections for the reference span lines of a line force model, i.e., in
    /// the body frame, before the local wing angles, as in the complete sail model. The pose is
    /// set to the pose of the line force model.
    pub fn from_line_force_model(
        setup_string: String,
        line_force_model: &LineForceModel,
    ) -> PyResult<Self> {
        let mut corrections = Self::new(setup_string, line_force_model.reference_span_lines())?;

        corrections.data.set_pose(line_force_model.data.pose);

        Ok(corrections)
    }

    #[getter]
    pub fn nr_wings(&self) -> usize {
        self.data.nr_wings()
    }

    #[getter]
    pub fn nr_ctrl_points(&self) -> usize {
        self.data.nr_ctrl_points()
    }

    #[getter]
    /// The control points of all sails, in the frame of the corrections
    pub fn ctrl_points(&self) -> Vec<[f64; 3]> {
        self.data.ctrl_points().iter().map(|point| point.raw().0).collect()
    }

    #[getter]
    /// The up direction of the corrections, in the frame of the corrections
    pub fn up_direction(&self) -> [f64; 3] {
        self.data.up_direction().0
    }

    #[getter]
    /// The translation of the pose of the corrections, in the world frame
    pub fn pose_translation(&self) -> [f64; 3] {
        self.data.pose().translation().raw().0
    }

    #[getter]
    /// The rotation of the pose of the corrections, as a unit quaternion `[w, x, y, z]`
    pub fn pose_rotation(&self) -> [f64; 4] {
        self.data.pose().rotation().components()
    }

    /// Sets the pose of the frame of the corrections, i.e., of the ship, as the translation of the
    /// origin in the world frame and the rotation as a unit quaternion `[w, x, y, z]` from the
    /// frame of the corrections to the world frame, e.g., `AppliedMotion.translation` and
    /// `AppliedMotion.rotation`, or `LineForceModel.pose_translation` and
    /// `LineForceModel.pose_rotation`.
    pub fn set_pose(&mut self, translation: [f64; 3], rotation: [f64; 4]) -> PyResult<()> {
        let rotation = Quaternion::from_components(rotation[0], rotation[1], rotation[2], rotation[3])
            .map_err(|e| PyValueError::new_err(format!("Invalid rotation: {:?}", e)))?;

        self.data.set_pose(Pose::from_quaternion(
            FrameVector::from_raw(SpatialVector::from(translation)),
            rotation,
        ));

        Ok(())
    }

    #[getter]
    /// The linear velocity of the ship, relative to the ground, in world axes
    pub fn linear_velocity(&self) -> [f64; 3] {
        self.data.linear_velocity().raw().0
    }

    /// Sets the total linear velocity of the ship (the origin of the frame of the corrections),
    /// relative to the ground, in world axes. The corrections act on the air velocity minus this
    /// velocity.
    pub fn set_linear_velocity(&mut self, linear_velocity: [f64; 3]) {
        self.data.set_linear_velocity(FrameVector::from_raw(SpatialVector::from(linear_velocity)));
    }

    #[getter]
    /// The current apparent wind direction of each sail, in radians
    pub fn wing_apparent_wind_directions(&self) -> Vec<f64> {
        self.data.wing_apparent_wind_directions().to_vec()
    }

    /// Updates the apparent wind direction of each sail from the uncorrected air velocity at the
    /// control points, in world axes, with the current pose and linear velocity
    pub fn update_apparent_wind_directions(&mut self, ctrl_points_air_velocity: Vec<[f64; 3]>) -> PyResult<()> {
        self.check_nr_ctrl_points(ctrl_points_air_velocity.len())?;

        self.data.update_apparent_wind_directions(
            FrameVector::slice_from_raw(&vectors(&ctrl_points_air_velocity))
        );

        Ok(())
    }

    /// Sets the apparent wind direction of each sail directly, in radians
    pub fn set_wing_apparent_wind_directions(&mut self, directions: Vec<f64>) -> PyResult<()> {
        if directions.len() != self.data.nr_wings() {
            return Err(PyValueError::new_err(format!(
                "There must be one direction for each of the {} sails, but there are {}",
                self.data.nr_wings(), directions.len()
            )));
        }

        self.data.set_wing_apparent_wind_directions(&directions);

        Ok(())
    }

    /// Sets the pose and the linear velocity from the motion of a time step, i.e., the pose and
    /// the total linear velocity of the body, and updates the apparent wind directions from the
    /// uncorrected air velocity at the control points, in world axes. This is the same as the
    /// complete sail model does in each step.
    pub fn update_from_motion(
        &mut self,
        motion: &AppliedMotion,
        ctrl_points_air_velocity: Vec<[f64; 3]>,
    ) -> PyResult<()> {
        self.check_nr_ctrl_points(ctrl_points_air_velocity.len())?;

        let pose = motion.data.pose;

        self.data.update(
            pose,
            pose.apply_vector(motion.data.body_velocity.linear),
            FrameVector::slice_from_raw(&vectors(&ctrl_points_air_velocity)),
        );

        Ok(())
    }

    /// The magnitude factor and the angle (radians) of the correction at a point in the world
    /// frame
    pub fn correction_at(&self, point: [f64; 3]) -> (f64, f64) {
        self.data.correction_at(FramePoint::from_raw(SpatialVector::from(point)))
    }

    /// The corrected air velocity at a set of points, with the current pose, linear velocity and
    /// apparent wind directions.
    ///
    /// Args:
    ///     points: the points, in the world frame
    ///     air_velocity: the uncorrected air velocity relative to the ground at the points, in
    ///         world axes
    pub fn correct_velocity(
        &self,
        points: Vec<[f64; 3]>,
        air_velocity: Vec<[f64; 3]>,
    ) -> PyResult<Vec<[f64; 3]>> {
        if points.len() != air_velocity.len() {
            return Err(PyValueError::new_err(format!(
                "There must be one velocity for each point, but there are {} points and {} \
                 velocities",
                points.len(), air_velocity.len()
            )));
        }

        let points = vectors(&points);
        let mut velocity = vectors(&air_velocity);

        self.data.correct_velocity(
            FramePoint::slice_from_raw(&points),
            FrameVector::slice_from_raw_mut(&mut velocity),
        );

        Ok(velocity.iter().map(|v| v.0).collect())
    }
}

impl InflowCorrections {
    fn check_nr_ctrl_points(&self, nr_velocities: usize) -> PyResult<()> {
        if nr_velocities != self.data.nr_ctrl_points() {
            return Err(PyValueError::new_err(format!(
                "There must be one velocity for each of the {} control points, but there are {}",
                self.data.nr_ctrl_points(), nr_velocities
            )));
        }

        Ok(())
    }
}

#[pymodule]
pub fn inflow_corrections(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<InflowCorrections>()?;

    Ok(())
}
