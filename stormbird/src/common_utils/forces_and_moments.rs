// Copyright (C) 2024, NTNU 
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Various sectional forces from simulations.
//!
//! All vectors are in the body frame, and the moments are about the body origin, see
//! [`SimulationResult`](crate::common_utils::results::simulation::SimulationResult) for how they
//! are converted to the world frame.

use crate::line_force_model::LineForceModel;
use crate::section_models::dynamic_stall::DynamicStallSegmentState;

use stormath::spatial_vector::SpatialVector;
use stormath::frame::FramePoint;
use stormath::type_aliases::Float;

use serde::{Deserialize, Serialize};

#[derive(Default, Debug, Clone, Serialize, Deserialize)]
/// Integrated values representing either forces or moments.
///
/// The gyroscopic effect is a pure moment, so the `gyroscopic` field is always zero for the
/// integrated forces.
pub struct IntegratedValues {
    /// Value due to the circulatory forces
    pub circulatory: SpatialVector,
    /// Value due to the viscous lift forces
    pub viscous_lift: SpatialVector,
    /// Value due to the sectional drag forces
    pub sectional_drag: SpatialVector,
    /// Value due to the added mass forces
    pub added_mass: SpatialVector,
    /// Value due to the gyroscopic effect
    pub gyroscopic: SpatialVector,
    /// Total value
    pub total: SpatialVector,
}

#[derive(Default, Debug, Clone, Serialize, Deserialize)]
/// Input data to calculate sectional forces.
pub struct SectionalForcesInput {
    /// Circulation strength of each line element
    pub circulation_strength: Vec<Float>,
    /// The *felt* velocity at each control point, meaning the velocity of the fluid from the 
    /// perspective of the wings, **not** the velocity of the wings themselves.  
    pub velocity: Vec<SpatialVector>,
    /// The estimated angle of attack at each control point.
    pub angles_of_attack: Vec<Float>,
    /// The internal state as it should be supplied to the sectional forces. I.e., with any 
    /// conversion from the wing internal state applied.
    pub section_models_internal_state: Vec<Float>,
    /// The amount of stall used for the lift and drag at each control point, between 0 (no stall)
    /// and 1 (full stall). This is the dynamic amount of stall for wings with a dynamic stall
    /// model, the static value from the foil model otherwise, and zero for section models that are
    /// not built on the foil model.
    #[serde(default)]
    pub amount_of_stall: Vec<Float>,
    /// The state of the dynamic stall model on each line element at this time step, evaluated from
    /// the state of the last completed time step. Used for the force coefficients, and committed
    /// as the new state when the time step is completed, see
    /// [`update_dynamic_stall_state`](LineForceModel::update_dynamic_stall_state). `None` for
    /// wings without a dynamic stall model. The vector is empty when the forces are computed
    /// without a dynamic stall state, e.g., in a steady simulation, which gives the static values.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub dynamic_stall_states: Vec<Option<DynamicStallSegmentState>>,
    /// The *felt* acceleration at each control point, meaning the acceleration of the fluid from 
    /// the perspective of the wings, **not** the acceleration of the wings themselves.
    pub acceleration: Vec<SpatialVector>,
    /// The angular velocity of the body, in body axes. Used for the gyroscopic moment of rotor
    /// sails.
    pub rotation_velocity: SpatialVector,
    /// The rate of change of the local wing angle of each wing (rad/s), around its rotation axis.
    /// Used, together with the angular velocity of the body, for the gyroscopic moment of rotor
    /// sails, where it only matters if the rotation axis is not along the span. Empty gives zero
    /// rates.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub wing_angle_rates: Vec<Float>,
}

#[derive(Default, Debug, Clone, Serialize, Deserialize)]
/// Structures used to store sectional forces from simulations.
pub struct SectionalForces {
    /// Forces due to the circulation on a line element. Computed from the lift part of the 
    /// sectional model.
    pub circulatory: Vec<SpatialVector>,
    /// Viscous lift forces, such as lift forces after stall
    pub viscous_lift: Vec<SpatialVector>,
    /// Forces due to the two dimensional drag on a line element. 
    /// 
    /// **Note**: this is often the viscous drag, but not always. It can also include three- 
    /// dimensional effects on the drag, if the model is executed with a simplified approach, for 
    /// instance when neglecting the *self-induced* velocities.
    pub sectional_drag: Vec<SpatialVector>,
    /// Added mass forces on the line element.
    pub added_mass: Vec<SpatialVector>,
    /// Gyroscopic moment from the line element. This is a pure moment, and is therefore not
    /// included in the total force, but is added directly to the integrated moments.
    #[serde(default)]
    pub gyroscopic_moment: Vec<SpatialVector>,
    /// Total forces
    pub total: Vec<SpatialVector>,
}

impl IntegratedValues {
    /// Applies the function to each of the values, e.g., to rotate them to another frame
    pub fn map(&self, f: impl Fn(SpatialVector) -> SpatialVector) -> Self {
        Self {
            circulatory: f(self.circulatory),
            viscous_lift: f(self.viscous_lift),
            sectional_drag: f(self.sectional_drag),
            added_mass: f(self.added_mass),
            gyroscopic: f(self.gyroscopic),
            total: f(self.total),
        }
    }
}

impl SectionalForces {
    /// Computes the total force on each line element, as the sum of the circulatory, viscous lift,
    /// sectional drag and added mass forces
    pub fn compute_total(&mut self) {
        self.total = self.circulatory.clone();
        
        for i in 0..self.total.len() {
            self.total[i] += self.viscous_lift[i];
            self.total[i] += self.sectional_drag[i];
            self.total[i] += self.added_mass[i];
        }
    }

    /// Calculates the moment contribution from each line element, about the body origin.
    /// 
    /// The moments are calculated as the cross product of the control point in the body frame and
    /// the sectional force, which must be in body axes.
    pub fn sectional_moments(
        line_force_model: &LineForceModel, 
        sectional_forces: &[SpatialVector], 
    ) -> Vec<SpatialVector> {
        let ctrl_points = FramePoint::slice_as_raw(&line_force_model.body_geometry.ctrl_points);

        (0..ctrl_points.len()).map(
            |index| {
                ctrl_points[index].cross(sectional_forces[index])
            }
        ).collect()
    }

    /// Integrates the sectional forces over each wing. Virtual line elements are not included.
    pub fn integrate_forces(&self, line_force_model: &LineForceModel) -> Vec<IntegratedValues> {
        let mut integrated_values: Vec<IntegratedValues> = Vec::new();

        for wing_indices in &line_force_model.wing_indices {
            let mut wing_result = IntegratedValues::default();

            for i in wing_indices.start..wing_indices.end {
                if !line_force_model.line_segment_is_virtual[i] {
                    wing_result.circulatory += self.circulatory[i];
                    wing_result.viscous_lift += self.viscous_lift[i];
                    wing_result.sectional_drag += self.sectional_drag[i];
                    wing_result.added_mass += self.added_mass[i];
                    wing_result.total += self.total[i];
                }
            }

            integrated_values.push(wing_result);
        }

        integrated_values
    }

    /// Integrates the moments from the sectional forces over each wing, including the gyroscopic
    /// moments.
    pub fn integrate_moments(&self, line_force_model: &LineForceModel) -> Vec<IntegratedValues> {
        let sectional_circulatory_moments = Self::sectional_moments(line_force_model, &self.circulatory);
        let sectional_viscous_lift_moments = Self::sectional_moments(line_force_model, &self.viscous_lift);
        let sectional_drag_moments = Self::sectional_moments(line_force_model, &self.sectional_drag);
        let sectional_added_mass_moments = Self::sectional_moments(line_force_model, &self.added_mass);

        let sectional_total_moments = Self::sectional_moments(line_force_model, &self.total);

        let mut integrated_values: Vec<IntegratedValues> = Vec::new();

        for wing_indices in &line_force_model.wing_indices {
            let mut wing_result = IntegratedValues::default();

            for i in wing_indices.start..wing_indices.end {
                if !line_force_model.line_segment_is_virtual[i] {
                    wing_result.circulatory += sectional_circulatory_moments[i];
                    wing_result.viscous_lift += sectional_viscous_lift_moments[i];
                    wing_result.sectional_drag += sectional_drag_moments[i];
                    wing_result.added_mass += sectional_added_mass_moments[i];
                    wing_result.total += sectional_total_moments[i];

                    if let Some(gyroscopic_moment) = self.gyroscopic_moment.get(i) {
                        wing_result.gyroscopic += *gyroscopic_moment;
                        wing_result.total += *gyroscopic_moment;
                    }
                }
            }

            integrated_values.push(wing_result);
        }
        
        integrated_values
    }
}
