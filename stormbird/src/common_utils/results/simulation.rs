// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)


use std::ops::Range;

use stormath::{
    type_aliases::Float,
    spatial_vector::SpatialVector,
};
use serde::{Serialize, Deserialize};

use crate::error::Error;

use crate::common_utils::forces_and_moments::{
    IntegratedValues,
    SectionalForces,
    SectionalForcesInput
};

use crate::common_utils::results::simplfied::SingleSailResult;
use crate::common_utils::motion::AppliedMotion;

#[derive(Default, Debug, Clone, Serialize, Deserialize)]
/// Structures used to return results from simulations. 
///
/// # Frames
/// The results from the simulations are always in the body frame, with the moments about the body
/// origin. All vectors and points are then in body axes. A result can be converted to the world
/// frame with [`to_world`](SimulationResult::to_world), e.g., for output. The
/// [`frame`](SimulationResult::frame) of the result tells which frame it is in, also when the
/// result is read from a file. The other methods of a result assume that it is in the body frame,
/// so a converted result should only be used for output. The
/// [`motion`](SimulationResult::motion) is the same in both frames.
pub struct SimulationResult {
    /// The time of the result
    pub time: Float,
    /// The control points of the line force model
    pub ctrl_points: Vec<SpatialVector>,
    /// The felt freestream velocity at the control points, i.e., the velocity used as input to the
    /// solver, without the induced velocities
    pub solver_input_ctrl_points_velocity: Vec<SpatialVector>,
    /// The input used to compute the sectional forces
    pub force_input: SectionalForcesInput,
    /// The forces on each line element
    pub sectional_forces: SectionalForces,
    /// The forces integrated over each wing
    pub integrated_forces: Vec<IntegratedValues>,
    /// The moments integrated over each wing
    pub integrated_moments: Vec<IntegratedValues>,
    /// The input power to each wing
    pub input_power: Vec<Float>,
    /// The number of iterations used by the solver
    pub iterations: usize,
    /// The residual of the final solution
    pub residual: Float,
    /// The indices of the line elements belonging to each wing
    pub wing_indices: Vec<Range<usize>>,
    /// The motion of the body that was used in the time step
    pub motion: AppliedMotion,
    /// The frame that the points, vectors and moments of the result are in. Results without this
    /// field, e.g., written by versions before 0.15.0, are read as body-frame results, also when
    /// they are in the world frame (as the actuator line results with the old default output).
    #[serde(default)]
    pub frame: ResultFrame,
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
/// The frame of a [`SimulationResult`]
pub enum ResultFrame {
    /// The body frame, with the moments about the body origin. All results from the simulations
    /// are in this frame.
    #[default]
    Body,
    /// The world frame, with the moments about the world origin, as returned by
    /// [`SimulationResult::to_world`]
    World,
}

impl std::fmt::Display for ResultFrame {
    /// The name of the frame, the same as in the serialized result
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ResultFrame::Body => write!(f, "Body"),
            ResultFrame::World => write!(f, "World"),
        }
    }
}

impl SimulationResult {
    /// Reads a history of results, stored as a JSON array, from a file
    pub fn result_history_from_file(file_path: &str) -> Result<Vec<SimulationResult>, Error> {
        let file = std::fs::File::open(file_path)?;

        let reader = std::io::BufReader::new(file);

        let serde_res = serde_json::from_reader(reader)?;

        Ok(serde_res)
    }
    
    /// Reads a single result, stored as JSON, from a file
    pub fn from_json(file_path: &str) -> Result<SimulationResult, Error> {
        let string = std::fs::read_to_string(file_path)?;
        
        let serde_res = serde_json::from_str(&string)?;
        
        Ok(serde_res)
    }

    /// Returns the sum of the total integrated forces on all wings
    pub fn integrated_forces_sum(&self) -> SpatialVector {
        let mut sum = SpatialVector::default();

        for i in 0..self.integrated_forces.len() {
            sum += self.integrated_forces[i].total;
        }
        
        sum
    }

    /// Returns the sum of the total integrated moments on all wings
    pub fn integrated_moments_sum(&self) -> SpatialVector {
        let mut sum = SpatialVector::default();

        for i in 0..self.integrated_moments.len() {
            sum += self.integrated_moments[i].total;
        }
        
        sum
    }
    
    /// Returns the sum of the input power to all wings
    pub fn input_power_sum(&self) -> Float {
        let mut sum = 0.0;
        
        for i in 0..self.input_power.len() {
            sum += self.input_power[i];
        }
        
        sum
    }

    /// Writes the result to a file as JSON
    pub fn write_to_file(&self, file_path: &str) -> std::io::Result<()> {
        let file = std::fs::File::create(file_path)?;
        let writer = std::io::BufWriter::new(file);

        serde_json::to_writer(writer, self)?;

        Ok(())
    }

    /// Returns the number of line elements
    pub fn nr_span_lines(&self) -> usize {
        self.ctrl_points.len()
    }

    /// Returns the number of wings
    pub fn nr_of_wings(&self) -> usize {
        self.integrated_forces.len()
    }

    /// Returns the angles of attack on the line elements of the given wing
    pub fn angles_of_attack_for_wing(&self, wing_index: usize) -> Vec<Float> {
        let mut angles_of_attack = Vec::new();

        for i in self.wing_indices[wing_index].start..self.wing_indices[wing_index].end {
            angles_of_attack.push(self.force_input.angles_of_attack[i]);
        }

        angles_of_attack
    }

    /// Returns the total felt velocity at each control point (including the induced velocities),
    /// but with the velocity due to the rotation of the body removed, in body axes.
    ///
    /// The result must be in the body frame.
    pub fn felt_velocity_minus_rotational_motion(&self) -> Vec<SpatialVector> {
        self.velocity_minus_rotational_motion(&self.force_input.velocity)
    }

    /// Returns the felt freestream velocity at each control point (the input to the solver), but
    /// with the velocity due to the rotation of the body removed, in body axes.
    ///
    /// The result must be in the body frame.
    pub fn felt_input_velocity_minus_rotational_motion(&self) -> Vec<SpatialVector> {
        self.velocity_minus_rotational_motion(&self.solver_input_ctrl_points_velocity)
    }

    /// Adds the velocity of each control point due to the rotation of the body to the given felt
    /// velocity at the control points, all in body axes. The velocity from the wing angle rates
    /// (the rotation of the wings relative to the body) is not removed; it is zero at the control
    /// points of straight wings with the default rotation axis.
    fn velocity_minus_rotational_motion(&self, velocity: &[SpatialVector]) -> Vec<SpatialVector> {
        let angular_velocity = self.motion.body_velocity.angular.raw();

        velocity.iter().zip(&self.ctrl_points)
            .map(|(velocity, point)| *velocity + angular_velocity.cross(*point))
            .collect()
    }

    /// Converts the result to the world frame, with the pose of the body in the
    /// [`motion`](SimulationResult::motion) of the result:
    ///
    /// - vectors (velocities, accelerations, forces, the angular velocity and the gyroscopic
    ///   moments) are rotated with the pose, `R v`,
    /// - the control points are transformed with the pose, `R x + t`,
    /// - the integrated moments are moved from the body origin to the world origin,
    ///   `R M + t × R F`, where `F` is the integrated force of the same kind.
    ///
    /// Scalars (circulation, angles of attack, internal states, power) and the motion are not
    /// changed.
    ///
    /// The [`frame`](SimulationResult::frame) of the returned result is
    /// [`World`](ResultFrame::World). A result that is already in the world frame is returned
    /// unchanged. The returned result must not be used where a body-frame result is expected (e.g.,
    /// as controller input).
    ///
    /// **Note**: the pose is the position of the body relative to the reference frame, so the
    /// world frame is the reference frame, which may move relative to the ground.
    pub fn to_world(&self) -> SimulationResult {
        if self.frame == ResultFrame::World {
            return self.clone();
        }

        let pose = self.motion.pose;
        let rotation = pose.rotation_matrix();
        let translation = pose.translation().raw();

        let rotate = |v: &SpatialVector| rotation.apply(*v);
        let rotate_all = |values: &[SpatialVector]| values.iter().map(rotate).collect::<Vec<_>>();

        let mut result = self.clone();

        result.ctrl_points = self.ctrl_points.iter()
            .map(|point| rotation.apply(*point) + translation)
            .collect();

        result.solver_input_ctrl_points_velocity = rotate_all(&self.solver_input_ctrl_points_velocity);

        result.force_input.velocity = rotate_all(&self.force_input.velocity);
        result.force_input.acceleration = rotate_all(&self.force_input.acceleration);
        result.force_input.rotation_velocity = rotate(&self.force_input.rotation_velocity);

        let forces = &self.sectional_forces;

        result.sectional_forces = SectionalForces {
            circulatory: rotate_all(&forces.circulatory),
            viscous_lift: rotate_all(&forces.viscous_lift),
            sectional_drag: rotate_all(&forces.sectional_drag),
            added_mass: rotate_all(&forces.added_mass),
            gyroscopic_moment: rotate_all(&forces.gyroscopic_moment),
            total: rotate_all(&forces.total),
        };

        result.integrated_forces = self.integrated_forces.iter()
            .map(|values| values.map(|v| rotate(&v)))
            .collect();

        result.integrated_moments = self.integrated_moments.iter()
            .zip(&result.integrated_forces)
            .map(|(moments, world_forces)| {
                let rotated = moments.map(|v| rotate(&v));

                IntegratedValues {
                    circulatory: rotated.circulatory + translation.cross(world_forces.circulatory),
                    viscous_lift: rotated.viscous_lift + translation.cross(world_forces.viscous_lift),
                    sectional_drag: rotated.sectional_drag + 
                        translation.cross(world_forces.sectional_drag),
                    added_mass: rotated.added_mass + translation.cross(world_forces.added_mass),
                    gyroscopic: rotated.gyroscopic,
                    total: rotated.total + translation.cross(world_forces.total),
                }
            })
            .collect();

        result.frame = ResultFrame::World;

        result
    }
    
    /// Returns the simplified results, with the total force, moment and input power for each wing
    pub fn as_simplified(&self) -> Vec<SingleSailResult> {
        let nr_wings = self.nr_of_wings();
        
        let mut out: Vec<SingleSailResult> = Vec::with_capacity(nr_wings);
        
        for i in 0..nr_wings {
            out.push(
                SingleSailResult {
                    force: self.integrated_forces[i].total,
                    moment: self.integrated_moments[i].total,
                    input_power: self.input_power[i]
                }
            )
        }
        
        out
    }

    /// Returns a header and a data string for a CSV file, with the time and the total forces and
    /// moments on each wing
    pub fn as_reduced_flatten_csv_string(&self) -> (String, String) {
        let mut header = String::new();
        let mut data = String::new();

        header.push_str("time,");
        data.push_str(&format!("{}, ", self.time));

        for wing_index in 0..self.nr_of_wings() {
            header.push_str(&format!("force_{}.x,", wing_index));
            header.push_str(&format!("force_{}.y,", wing_index));
            header.push_str(&format!("force_{}.z,", wing_index));

            header.push_str(&format!("moment_{}.x,", wing_index));
            header.push_str(&format!("moment_{}.y,", wing_index));

            if wing_index == self.nr_of_wings() - 1 {
                header.push_str(&format!("moment_{}.z", wing_index));
            } else {
                header.push_str(&format!("moment_{}.z,", wing_index));
            }

            data.push_str(&format!("{},", self.integrated_forces[wing_index].total[0]));
            data.push_str(&format!("{},", self.integrated_forces[wing_index].total[1]));
            data.push_str(&format!("{},", self.integrated_forces[wing_index].total[2]));

            data.push_str(&format!("{},", self.integrated_moments[wing_index].total[0]));
            data.push_str(&format!("{},", self.integrated_moments[wing_index].total[1]));

            if wing_index == self.nr_of_wings() - 1 {
                data.push_str(&format!("{}", self.integrated_moments[wing_index].total[2]));
            } else {
                data.push_str(&format!("{},", self.integrated_moments[wing_index].total[2]));
            }
        }

        (header, data)
    }
}
