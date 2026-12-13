// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Functionality for representing wings as "line objects", without any assumptions about how
//! lift-induced velocities are estimated. In other words, this part is common for all methods
//! available in the library, and therefore the foundation of all simulations.

use std::ops::Range;

use stormath::{
    type_aliases::Float,
    spatial_vector::SpatialVector,
    rotation::RotationType,
    statistics::mean, 
    interpolation::linear_interpolation,
    frame::{FramePoint, FrameVector},
};

pub mod builder;
pub mod data_access;
pub mod data_update;
pub mod force_calculations;
pub mod value_mapping;
pub mod span_line;
/// The geometry of the line elements in one frame, and the rotation axis of each wing
pub mod geometry;
/// Models for the input power needed to drive a wind propulsion device
pub mod input_power;
/// The internal state of a wing, which can be constant or vary along the span
pub mod wing_internal_state;
/// Model for the added mass forces on a wing
pub mod added_mass;
/// Model for the gyroscopic moment from a rotor sail
pub mod gyroscopic_moment;

pub mod corrections;
/// Re-exports of commonly used structures, to simplify imports
pub mod prelude;

#[cfg(test)]
mod tests;

use crate::common_utils::prelude::*;
use crate::section_models::SectionModel;
use crate::section_models::dynamic_stall::{DynamicStallParameters, DynamicStallState};
use wing_internal_state::{WingInternalState, SpanVariation, InternalCompartments};
use crate::controller::output::ControllerOutput;

use corrections::{
    circulation::CirculationCorrection,
    angle_of_attack::AngleOfAttackCorrection,
    force::ForceCorrection,
};
use added_mass::AddedMass;
use gyroscopic_moment::GyroscopicMoment;
use builder::single_wing::SingleWing;
use span_line::*;
use geometry::{LineGeometry, WingRotationAxis};
use crate::common_utils::frames::{Body, World, Pose};

use force_calculations::ForceCalculationSettings;

use input_power::InputPowerModel;
use crate::wind::inflow_corrections::InflowCorrections;

#[derive(Clone, Debug)]
/// The struct holds variables for a model that calculate the forces on wings, under the assumption
/// that they can be represented as a set of line elements. The intended use is in lifting line and
/// actuator line simulations.
pub struct LineForceModel {
    /// The span lines of all wings as given by the builder, in the body frame, before the local wing
    /// angles are applied. Each have its own start and end point, to allow for uncoupled analysis.
    /// Never changed after the model is built.
    pub reference_span_lines: Vec<SpanLine<Body>>,
    /// The chord vectors of all line elements as given by the builder, in the body frame, before
    /// the local wing angles are applied. The vectors represent both the chord length and the
    /// direction of the chord. Never changed after the model is built.
    pub reference_chord_vectors: Vec<FrameVector<Body>>,
    /// The axis that each wing is rotated around by the local wing angle, in the body frame. Set
    /// by the builder, and never changed after the model is built.
    pub wing_rotation_axes: Vec<WingRotationAxis>,
    /// The length of the chord vectors, stored as it is needed for several calculations
    pub chord_lengths: Vec<Float>,
    /// A vector with booleans that indicate whether each span line is "virtual" or "real". A virtual 
    /// line segment is predominantly used to effectively increase the aspect ratio, without having to
    /// add more line segments in the force calculation
    pub line_segment_is_virtual: Vec<bool>,
    /// Two dimensional models for lift and drag coefficients for each wing in the model
    pub section_models: Vec<SectionModel>,
    /// Indices used to sort different wings from each other.
    pub wing_indices: Vec<Range<usize>>,
    /// A vector that contains booleans that indicate whether the circulation should be zero at the
    /// ends or not. The variables are mainly used when using corrections for the circulation 
    /// distribution. The vector is structured as follows:
    /// - The first index is the wing index
    /// - The second index is the end index, where 0 means that start of the wing and 1 means the
    ///   end
    /// - When the boolean is true, it is a warning to any correction method that it is not 
    ///   correct to assume zero circulation at that end.
    pub non_zero_circulation_at_ends: Vec<[bool; 2]>,
    /// Density used in force calculations
    pub density: Float,
    /// Optional correction that can be applied to the estimated circulation strength.
    pub circulation_correction: CirculationCorrection,
    /// Optional correction for the angle of attack
    pub angle_of_attack_correction: AngleOfAttackCorrection,
    /// The current pose of the body, i.e., the transform from the body frame to the world frame.
    /// Changed with [`set_pose`](LineForceModel::set_pose), which also updates the world snapshot.
    pub pose: Pose,
    /// The order of the rotations for the Euler angles of the pose, in the input and the output
    pub rotation_type: RotationType,
    /// Vector that stores the internal state of each wing, which can be constant or vary along the
    /// span
    pub internal_state: Vec<WingInternalState>,
    /// The division of the internal volume of each wing into sealed compartments. Only used by
    /// section models with an internal flow model.
    pub internal_compartments: Vec<InternalCompartments>,
    /// Vector used to store local angles for each wing. The angle rotates the whole wing around its
    /// [rotation axis](LineForceModel::wing_rotation_axes), by default the span axis. The typical
    /// example is changing the angle of attack on a wing sail due to changing apparent wind
    /// conditions.
    pub local_wing_angles: Vec<Float>,
    /// The geometry in the body frame, i.e., the reference geometry with each wing rotated by its
    /// local wing angle around its [rotation axis](LineForceModel::wing_rotation_axes).
    pub body_geometry: LineGeometry<Body>,
    /// Snapshot of the geometry in the world frame, i.e., the body geometry transformed with the
    /// current pose of the body. Built by
    /// [`update_world_geometry`](LineForceModel::update_world_geometry).
    pub world_geometry: LineGeometry<World>,
    /// The spanwise distance from the center of each wing for each control point
    pub ctrl_point_spanwise_distance: Vec<Float>,
    /// The non-dimensional spanwise distance from the center of each wing for each control point
    pub ctrl_point_spanwise_distance_non_dimensional: Vec<Float>,
    /// Effective values for the ctrl point spanwise distance when applying prescribed circulation
    pub ctrl_point_spanwise_distance_circulation_model: Vec<Float>,
    /// Models for estimating the input power for the sails
    pub input_power_models: Vec<InputPowerModel>,
    /// Empirical corrections of the forces on each wing
    pub force_corrections: Vec<ForceCorrection>,
    /// Models for the added mass forces on each wing
    pub added_mass: Vec<AddedMass>,
    /// Models for the gyroscopic moment from each wing. Only used for rotor sails.
    pub gyroscopic_moments: Vec<GyroscopicMoment>,
    /// Optional parameters of the dynamic stall model for each wing. The memory effects for each
    /// line segment are not part of the line force model, but a separate [`DynamicStallState`],
    /// which is owned by the structures that step in time, and given explicitly to the force
    /// calculations. Only used in time-domain simulations.
    pub dynamic_stall_parameters: Vec<Option<DynamicStallParameters>>,
    /// Settings for the force calculation
    pub force_calculation_settings: ForceCalculationSettings,
    /// Optional empirical corrections of the inflow to the wings, due to disturbances from the
    /// ship. Applied to the felt translational velocity at the control points, see
    /// [`felt_ctrl_points_freestream_velocity`](LineForceModel::felt_ctrl_points_freestream_velocity).
    /// Not part of the builder: set by the complete sail model from its wind environment.
    pub inflow_corrections: Option<InflowCorrections>,
}

impl Default for LineForceModel {
    fn default() -> Self {
        Self::new(Self::default_density())
    }
}

impl LineForceModel {
    /// Default density for air at sea level in kg/m^3
    pub fn default_density() -> Float {
        1.225
    }

    /// Creates a new empty line force model. Wings can be added using the 
    /// [LineForceModel::add_wing] function.
    pub fn new(density: Float) -> LineForceModel {
        Self {
            reference_span_lines: Vec::new(),
            reference_chord_vectors: Vec::new(),
            wing_rotation_axes: Vec::new(),
            chord_lengths: Vec::new(),
            line_segment_is_virtual: Vec::new(),
            section_models: Vec::new(),
            wing_indices: Vec::new(),
            pose: Pose::identity(),
            rotation_type: RotationType::default(),
            internal_state: Vec::new(),
            internal_compartments: Vec::new(),
            local_wing_angles: Vec::new(),
            non_zero_circulation_at_ends: Vec::new(),
            density,
            circulation_correction: Default::default(),
            angle_of_attack_correction: Default::default(),
            body_geometry: LineGeometry::default(),
            world_geometry: LineGeometry::default(),
            ctrl_point_spanwise_distance: Vec::new(),
            ctrl_point_spanwise_distance_non_dimensional: Vec::new(),
            ctrl_point_spanwise_distance_circulation_model: Vec::new(),
            input_power_models: Vec::new(),
            force_corrections: Vec::new(),
            added_mass: Vec::new(),
            gyroscopic_moments: Vec::new(),
            dynamic_stall_parameters: Vec::new(),
            force_calculation_settings: ForceCalculationSettings::default(),
            inflow_corrections: None,
        }
    }

    /// Adds a new wing to the complete model. This involves appending the span lines, chord vectors,
    /// and section models to the existing vectors, and adding the indices of the new wing to the
    /// wing indices vector.
    pub fn add_wing(&mut self, wing: &SingleWing) {
        let start_index = if self.reference_span_lines.is_empty() {
            0
        } else {
            self.wing_indices.last().unwrap().end
        };

        let end_index = start_index + wing.span_lines.len();

        self.wing_indices.push(Range {
            start: start_index,
            end: end_index,
        });

        self.reference_span_lines.extend_from_slice(&wing.span_lines);
        self.reference_chord_vectors.extend_from_slice(&wing.chord_vectors);
        self.wing_rotation_axes.push(wing.rotation_axis);

        for chord_length in &wing.chord_lengths {
            self.chord_lengths.push(*chord_length);
        }

        for is_virtual in &wing.line_segment_is_virtual {
            self.line_segment_is_virtual.push(*is_virtual);
        }

        self.section_models.push(wing.section_model.clone());

        self.local_wing_angles.push(0.0);
        self.internal_state.push(WingInternalState::default());
        self.internal_compartments.push(wing.internal_compartments.clone());
        self.non_zero_circulation_at_ends.push(wing.non_zero_circulation_at_ends);

        self.input_power_models.push(wing.input_power_model.clone());
        self.force_corrections.push(wing.force_correction.clone());
        self.added_mass.push(wing.added_mass.clone());
        self.gyroscopic_moments.push(wing.gyroscopic_moment.clone());
        self.dynamic_stall_parameters.push(wing.dynamic_stall_parameters.clone());

        self.update_body_geometry();
    }

    /// Returns the global index of the line element that corresponds to the input span point index. 
    /// The span point index refers to an end point of the span lines. That means that each wing 
    /// have one more span points than there is line elements, as both the first and last point of 
    /// the wing is included. 
    /// 
    /// Each span point is mapped to the line element it is the start point of. The exception is the
    /// last span point of each wing, which is mapped to the last line element of that wing, as it is
    /// only the end point of a line element.
    ///
    /// Panics if the span point index is not part of any wing.
    pub fn line_element_index_from_span_point_index(&self, span_point_index: usize) -> usize {
        let mut first_span_point_index = 0;

        for wing_indices in &self.wing_indices {
            let nr_line_elements = wing_indices.len();
            let nr_span_points = nr_line_elements + 1;

            if span_point_index < first_span_point_index + nr_span_points {
                let local_span_point_index = span_point_index - first_span_point_index;

                return wing_indices.start + local_span_point_index.min(nr_line_elements - 1);
            }

            first_span_point_index += nr_span_points;
        }

        panic!("Line element index not found. The span point index is not part of any wing")
    }

    /// The average chord length of all line elements in the model
    pub fn average_chord_length(&self) -> Float {
        self.chord_lengths.iter().sum::<Float>() / self.chord_lengths.len() as Float
    }

    /// Finds the wing index from the global index of a line element.
    pub fn wing_index_from_global(&self, global_index: usize) -> usize {
        for (wing_index, wing_indices) in self.wing_indices.iter().enumerate() {
            if wing_indices.contains(&global_index) {
                return wing_index;
            }
        }

        panic!("Wing index not found. The global index is not part of any wing")
    }

    /// Returns the local index of a single wing. For instance, the first line element of each wing
    /// will have a local index of 0, etc. This function is primarily used to map a global index to
    /// a local index used as input to sectional model where the properties vary for each line
    /// element.
    pub fn local_index_from_global(&self, global_index: usize) -> usize {
        for wing_indices in &self.wing_indices {
            if wing_indices.contains(&global_index) {
                return global_index - wing_indices.start;
            }
        }

        panic!("Local index not found. The global index is not part of any wing")
    }

    /// Removes the velocity in the span direction from the velocity at each control point, in body
    /// axes. For velocities in world axes, use
    /// [`LineGeometry::remove_span_velocity`] on the world snapshot.
    pub fn remove_span_velocity(&self, velocity: &[SpatialVector]) -> Vec<SpatialVector> {
        let velocity = self.body_geometry.remove_span_velocity(
            FrameVector::<Body>::slice_from_raw(velocity)
        );

        FrameVector::slice_as_raw(&velocity).to_vec()
    }

    /// Removes the velocity in the span direction from velocity vectors at the span points. The
    /// span direction at each span point is taken from the line element given by
    /// [LineForceModel::line_element_index_from_span_point_index].
    pub fn remove_span_velocity_at_span_points(
        &self,
        span_points_velocity: &[SpatialVector],
    ) -> Vec<SpatialVector> {
        span_points_velocity
            .iter()
            .enumerate()
            .map(|(span_point_index, vel)| {
                let line_index = self.line_element_index_from_span_point_index(span_point_index);

                let span_velocity = vel.project(
                    self.world_geometry.span_lines[line_index].relative_vector().raw()
                );

                *vel - span_velocity
            })
            .collect()
    }
    
    /// Shorthand for quickly calculating the typical force factor used when presenting
    /// non-dimensional forces from a simulation (i.e., lift and drag coefficients)
    pub fn total_force_factor(&self, freestream_velocity: Float) -> Float {
        0.5 * self.density * freestream_velocity.powi(2) * self.total_projected_area()
    }
}
