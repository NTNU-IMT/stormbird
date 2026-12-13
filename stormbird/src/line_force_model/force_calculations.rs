// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! An implementation block for the [line force model](LineForceModel) that contains the functions 
//! that calculates the forces on line elements and on the wings. 
//! 
//! These are generally used as the last step in a simulation method using the line force model.
//!
//! The force coefficients depend on the state of the dynamic stall models, if any, which is not
//! part of the line force model. The functions that are used while solving for the circulation
//! take it as an explicit argument, `dynamic_stall: Option<&DynamicStallState>`, given by the
//! structures that step in time. `None` gives the static values, e.g., in a steady simulation.
//! The state is evaluated once when the [input to the sectional forces](SectionalForcesInput) is
//! computed, and the evaluated states are stored in the input. The force coefficients are
//! therefore computed from the effects of the dynamic stall models on each line element, as a
//! slice of [`DynamicStallInput`], and the sectional forces only depend on their input.
//! 
//! # Available methods
//! The methods available in this implementation block are:
//! - [`felt_freestream_velocity`](LineForceModel::felt_freestream_velocity)
//! - [`felt_ctrl_points_freestream_velocity`](LineForceModel::felt_ctrl_points_freestream_velocity)
//! - [`felt_span_points_freestream_velocity`](LineForceModel::felt_span_points_freestream_velocity)
//! - [`angles_of_attack`](LineForceModel::angles_of_attack)
//! - [`section_models_internal_state`](LineForceModel::section_models_internal_state)
//! - [`wing_segment_flow_conditions`](LineForceModel::wing_segment_flow_conditions)
//! - [`wing_dynamic_stall_states`](LineForceModel::wing_dynamic_stall_states)
//! - [`dynamic_stall_segment_states`](LineForceModel::dynamic_stall_segment_states)
//! - [`dynamic_stall_inputs_from_segment_states`](LineForceModel::dynamic_stall_inputs_from_segment_states)
//! - [`dynamic_stall_inputs`](LineForceModel::dynamic_stall_inputs)
//! - [`dynamic_internal_states`](LineForceModel::dynamic_internal_states)
//! - [`amounts_of_stall`](LineForceModel::amounts_of_stall)
//! - [`lift_coefficients_pre_and_post_stall`](LineForceModel::lift_coefficients_pre_and_post_stall)
//! - [`lift_coefficients_for_circulation`](LineForceModel::lift_coefficients_for_circulation)
//! - [`lift_coefficients_linear`](LineForceModel::lift_coefficients_linear)
//! - [`lift_coefficients_derivatives`](LineForceModel::lift_coefficients_derivatives)
//! - [`circulation_strength`](LineForceModel::circulation_strength)
//! - [`circulation_strength_raw`](LineForceModel::circulation_strength_raw)
//! - [`viscous_drag_coefficients`](LineForceModel::viscous_drag_coefficients)
//! - [`sectional_force_input`](LineForceModel::sectional_force_input)
//! - [`sectional_forces`](LineForceModel::sectional_forces)
//! - [`sectional_circulatory_forces`](LineForceModel::sectional_circulatory_forces)
//! - [`viscous_lift_forces`](LineForceModel::viscous_lift_forces)
//! - [`sectional_drag_forces`](LineForceModel::sectional_drag_forces)
//! - [`sectional_added_mass_force`](LineForceModel::sectional_added_mass_force)
//! - [`sectional_gyroscopic_moments`](LineForceModel::sectional_gyroscopic_moments)
//! - [`lift_coefficient_from_circulation`](LineForceModel::lift_coefficient_from_circulation)
//! - [`residual`](LineForceModel::residual)
//! - [`residual_absolute`](LineForceModel::residual_absolute)
//! - [`average_residual_absolute`](LineForceModel::average_residual_absolute)
//! - [`input_power`](LineForceModel::input_power)
//! - [`section_models_power`](LineForceModel::section_models_power)
//! - [`calculate_simulation_result`](LineForceModel::calculate_simulation_result)

use crate::section_models::SegmentFlowConditions;
use crate::section_models::dynamic_stall::{DynamicStallSegmentState, DynamicStallInput, DynamicStallState};

use super::*;

use serde::{Serialize, Deserialize};

use stormath::consts::MIN_POSITIVE;


#[derive(Debug, Default, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Settings for the force calculations
pub struct ForceCalculationSettings {
    /// If true, the viscous lift is included in the circulation, rather than added as a separate
    /// viscous lift force
    #[serde(default)]
    pub include_viscous_lift_in_the_circulation: bool
}

impl LineForceModel {
    /// The *felt freestream velocity* at points on the wings, i.e., the air velocity felt by the
    /// points from the freestream and the motion, *without* the induced velocities. This is the only
    /// definition of the felt freestream velocity, see the
    /// [motion module](crate::common_utils::motion). For a point `x_B` on wing `k`:
    ///
    /// ```text
    /// u_felt_B = Rᵀ u_air_W(x_W) − v_B − ω_B × x_B − ω_k a_k × (x_B − p_k)
    /// ```
    ///
    /// where the last term is the velocity from the wing angle rate `ω_k`, around the rotation
    /// axis of the wing (point `p_k`, direction `a_k`), see
    /// [`rotational_motion_velocity`](LineForceModel::rotational_motion_velocity).
    ///
    /// # Arguments
    /// * `points` - the points, in the body frame
    /// * `wing_indices` - the index of the wing that each point is on
    /// * `air_velocity` - the air velocity relative to the ground (the true wind) at each point, in
    ///   world axes
    /// * `motion` - the motion of the time step, with the total velocity of the body in body axes,
    ///   and the wing angle rates
    pub fn felt_freestream_velocity(
        &self,
        points: &[FramePoint<Body>],
        wing_indices: &[usize],
        air_velocity: &[FrameVector<World>],
        motion: &AppliedMotion,
    ) -> Vec<FrameVector<Body>> {
        let to_body = self.pose.inverse().rotation_matrix();

        points.iter().zip(wing_indices).zip(air_velocity).map(|((point, wing_index), air)| {
            FrameVector::from_raw(to_body.apply(air.raw())) -
                motion.body_velocity.linear -
                self.rotational_motion_velocity(*point, *wing_index, motion)
        }).collect()
    }

    /// The velocity of a point on a wing, relative to the ground, from the rotation of the body and
    /// the rotation of the wing by its wing angle rate, in body axes:
    ///
    /// ```text
    /// ω_B × x_B + ω_k a_k × (x_B − p_k)
    /// ```
    ///
    /// The second term is zero for points on the rotation axis of the wing, e.g., at the control
    /// points of a straight wing with the default axis.
    ///
    /// # Panics
    /// If the motion does not have one wing angle rate per wing.
    pub fn rotational_motion_velocity(
        &self,
        point: FramePoint<Body>,
        wing_index: usize,
        motion: &AppliedMotion,
    ) -> FrameVector<Body> {
        assert_eq!(
            motion.wing_angle_rates.len(), self.nr_wings(),
            "The motion must have one wing angle rate per wing"
        );

        let axis = &self.wing_rotation_axes[wing_index];

        let wing_angular_velocity = motion.wing_angle_rates[wing_index] * axis.direction;

        motion.body_velocity.angular.cross(point.vector_from_origin()) +
            wing_angular_velocity.cross(point - axis.point)
    }

    /// The index of the wing of each control point
    fn ctrl_points_wing_indices(&self) -> Vec<usize> {
        (0..self.nr_span_lines()).map(|index| self.wing_index_from_global(index)).collect()
    }

    /// The felt freestream velocity at the control points, from the air velocity at the control
    /// points. This is the velocity that the solver, the controller and the inflow checks use.
    ///
    /// It is the [felt freestream velocity](LineForceModel::felt_freestream_velocity), with the
    /// [inflow corrections](LineForceModel::inflow_corrections), if any, applied to the
    /// translational part, before the velocity from the rotation of the body and the wings is
    /// subtracted:
    ///
    /// ```text
    /// u_felt_B = C(Rᵀ u_air_W − v_B) − ω_B × x_B − ω_k a_k × (x_B − p_k)
    /// ```
    ///
    /// The corrections model the disturbance from the ship, so they are looked up with the
    /// apparent wind direction of the translational part, relative to the ship (see
    /// [`InflowCorrections`]).
    ///
    /// # Arguments
    /// * `air_velocity` - the air velocity relative to the ground (the true wind) at each control
    ///   point, in world axes
    /// * `motion` - the motion of the time step, with the total velocity of the body in body axes,
    ///   and the wing angle rates
    pub fn felt_ctrl_points_freestream_velocity(
        &self,
        air_velocity: &[FrameVector<World>],
        motion: &AppliedMotion,
    ) -> Vec<FrameVector<Body>> {
        let wing_indices = self.ctrl_points_wing_indices();

        let Some(inflow_corrections) = &self.inflow_corrections else {
            return self.felt_freestream_velocity(
                &self.body_geometry.ctrl_points, &wing_indices, air_velocity, motion
            );
        };

        let to_body = self.pose.inverse().rotation_matrix();

        let mut translational_velocity: Vec<SpatialVector> = air_velocity.iter()
            .map(|air| to_body.apply(air.raw()) - motion.body_velocity.linear.raw())
            .collect();

        // The heights are measured on the reference geometry, so that they do not depend on the
        // motion or the wing angles
        let reference_ctrl_points: Vec<SpatialVector> = self.reference_span_lines.iter()
            .map(|line| line.ctrl_point().raw())
            .collect();

        inflow_corrections.correct_velocity(
            &mut translational_velocity,
            &reference_ctrl_points,
            &self.wing_indices,
        );

        translational_velocity.iter()
            .zip(&self.body_geometry.ctrl_points)
            .zip(wing_indices)
            .map(|((velocity, point), wing_index)| {
                FrameVector::from_raw(*velocity) -
                    self.rotational_motion_velocity(*point, wing_index, motion)
            })
            .collect()
    }

    /// The [felt freestream velocity](LineForceModel::felt_freestream_velocity) at the span
    /// points, from the air velocity at the span points. The inflow corrections are not applied,
    /// as they are defined at the control points.
    pub fn felt_span_points_freestream_velocity(
        &self,
        air_velocity: &[FrameVector<World>],
        motion: &AppliedMotion,
    ) -> Vec<FrameVector<Body>> {
        let wing_indices: Vec<usize> = (0..self.body_geometry.span_points.len())
            .map(|index| self.wing_index_from_global(
                self.line_element_index_from_span_point_index(index)
            ))
            .collect();

        self.felt_freestream_velocity(
            &self.body_geometry.span_points, &wing_indices, air_velocity, motion
        )
    }

    /// Return the angle of attack at each control point.
    ///
    /// The angle is defined as the rotation from the chord vector to the velocity vector, using the
    /// span line as the axis of rotation, with right handed positive rotation. The velocity and the
    /// chord vector are projected onto the plane normal to the span line first, so that a velocity
    /// component along the span, or a chord vector that is not normal to the span line, does not
    /// change the angle of attack. The angle is zero if there is no velocity normal to the span
    /// line.
    ///
    /// # Arguments
    /// * `velocity` - the velocity vector at each control point, in body axes
    pub fn angles_of_attack(&self, velocity: &[SpatialVector]) -> Vec<Float> {
        let geometry = &self.body_geometry;

        let angles_of_attack = (0..velocity.len()).map(|index| {
            let span_direction = geometry.span_lines[index].direction().raw();

            let velocity_in_section_plane = velocity[index].project_on_plane(span_direction);

            // The chord vector is projected as well, so that a chord that is not normal to the
            // span line, e.g., a horizontal chord on a raked span line, is measured in the same
            // plane as the velocity
            let chord_in_section_plane = geometry.chord_vectors[index].raw()
                .project_on_plane(span_direction);

            if velocity_in_section_plane.length() > MIN_POSITIVE {
                chord_in_section_plane.signed_angle_between(
                    velocity_in_section_plane,
                    span_direction
                )
            } else {
                0.0
            }
        }).collect();

        match &self.angle_of_attack_correction {
            AngleOfAttackCorrection::None => angles_of_attack,
        }
    }

    /// Returns the internal state as it should be supplied to the section models. Calculated from
    /// the internal state set on each wing, and potentially from the local flow velocity, with the
    /// appropriate conversion.
    ///
    /// # Arguments
    /// * `velocity` - the velocity at each control point, in body axes
    pub fn section_models_internal_state(&self, velocity: &[SpatialVector]) -> Vec<Float> {
        let angles_of_attack = self.angles_of_attack(velocity);

        let velocity_magnitudes: Vec<Float> = velocity.iter().map(|velocity| velocity.length()).collect();

        let mut internal_states: Vec<Float> = Vec::with_capacity(self.nr_span_lines());

        for wing_index in 0..self.nr_wings() {
            let segments = self.wing_segment_flow_conditions(
                wing_index, &angles_of_attack, &velocity_magnitudes
            );

            internal_states.extend(self.section_models[wing_index].section_internal_states(
                &self.internal_state[wing_index],
                &segments,
                &self.internal_compartments[wing_index],
                self.density
            ));
        }

        internal_states
    }

    /// Returns the flow conditions and geometry of each segment of a wing, as used by the section
    /// models when converting the wing internal state and computing the power.
    ///
    /// # Arguments
    /// * `wing_index` - the index of the wing
    /// * `angles_of_attack` - the angle of attack at all control points in the model
    /// * `velocity_magnitudes` - the velocity magnitude at all control points in the model
    pub fn wing_segment_flow_conditions(
        &self,
        wing_index: usize,
        angles_of_attack: &[Float],
        velocity_magnitudes: &[Float],
    ) -> Vec<SegmentFlowConditions> {
        let compartments = &self.internal_compartments[wing_index];

        self.wing_indices[wing_index].clone().map(|section_index| {
            let span_length = self.body_geometry.span_lines[section_index].length();
            let non_dim_span_location = self.ctrl_point_spanwise_distance_non_dimensional[section_index];

            SegmentFlowConditions {
                angle_of_attack: angles_of_attack[section_index],
                velocity: velocity_magnitudes[section_index],
                area: self.chord_lengths[section_index] * span_length,
                span_length,
                non_dim_span_location,
                is_virtual: self.line_segment_is_virtual[section_index],
                compartment_index: compartments.index_of(non_dim_span_location),
            }
        }).collect()
    }

    /// Evaluates the dynamic stall model on all line elements of a wing, if the wing has a dynamic
    /// stall model. Returns the state of the dynamic stall model at the current time step, for each
    /// line element on the wing. The evaluation is based on the state from the last completed time
    /// step, and does not change the state.
    ///
    /// Returns `None` if the wing does not have a dynamic stall model.
    ///
    /// # Arguments
    /// * `wing_index` - the index of the wing
    /// * `angles_of_attack` - the angle of attack at all control points in the model
    /// * `internal_states` - the internal state of the section model at all control points in the
    ///   model
    /// * `velocity` - the velocity vector at all control points in the model
    /// * `dynamic_stall` - the state of the dynamic stall models, from the last completed time step
    pub fn wing_dynamic_stall_states(
        &self,
        wing_index: usize,
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: &DynamicStallState,
    ) -> Option<Vec<DynamicStallSegmentState>> {
        let parameters = self.dynamic_stall_parameters[wing_index].as_ref()?;

        let section_model = &self.section_models[wing_index];

        let wing_indices = self.wing_indices[wing_index].clone();

        Some(wing_indices.map(|index| {
            parameters.evaluate(
                dynamic_stall,
                index,
                section_model,
                angles_of_attack[index],
                internal_states[index],
                velocity[index].length(),
                self.chord_lengths[index]
            )
        }).collect())
    }

    /// Evaluates the dynamic stall models on all line elements, based on the state from the last
    /// completed time step. The state is not changed. The result is stored in the
    /// [input to the sectional forces](SectionalForcesInput::dynamic_stall_states).
    ///
    /// Returns `None` for line elements on wings without a dynamic stall model, and an empty
    /// vector when there is no state.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `velocity` - the velocity vector at each control point
    /// * `dynamic_stall` - the state of the dynamic stall models, in time-domain simulations.
    ///   `None` gives the static values, e.g., in a steady simulation.
    pub fn dynamic_stall_segment_states(
        &self,
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Option<DynamicStallSegmentState>> {
        let Some(dynamic_stall) = dynamic_stall else {
            return Vec::new();
        };

        let mut segment_states = vec![None; self.nr_span_lines()];

        for (wing_index, wing_indices) in self.wing_indices.iter().enumerate() {
            if let Some(states) = self.wing_dynamic_stall_states(
                wing_index, angles_of_attack, internal_states, velocity, dynamic_stall
            ) {
                for (index, state) in wing_indices.clone().zip(states) {
                    segment_states[index] = Some(state);
                }
            }
        }

        segment_states
    }

    /// Returns the effects of the dynamic stall models that enter the force coefficients on each
    /// line element, from states that are already evaluated, see
    /// [`dynamic_stall_segment_states`](LineForceModel::dynamic_stall_segment_states). Line
    /// elements without a state, and all line elements when `segment_states` is empty, use the
    /// [steady input](DynamicStallInput::steady).
    pub fn dynamic_stall_inputs_from_segment_states(
        &self,
        segment_states: &[Option<DynamicStallSegmentState>],
    ) -> Vec<DynamicStallInput> {
        if segment_states.is_empty() {
            return vec![DynamicStallInput::steady(); self.nr_span_lines()];
        }

        segment_states.iter().map(
            |state| state.as_ref().map_or_else(DynamicStallInput::steady, |state| state.input())
        ).collect()
    }

    /// Returns the effects of the dynamic stall models that enter the force coefficients on each
    /// line element: the lagged internal state, the dynamic amount of stall and the vortex lift.
    /// Wings without a dynamic stall model, and all wings when there is no state, use the
    /// [steady input](DynamicStallInput::steady), i.e., the instantaneous internal state, the
    /// static amount of stall from the section model and no vortex lift.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `velocity` - the velocity vector at each control point
    /// * `dynamic_stall` - the state of the dynamic stall models, in time-domain simulations.
    ///   `None` gives the static values, e.g., in a steady simulation.
    pub fn dynamic_stall_inputs(
        &self,
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<DynamicStallInput> {
        let segment_states = self.dynamic_stall_segment_states(
            angles_of_attack, internal_states, velocity, dynamic_stall
        );

        self.dynamic_stall_inputs_from_segment_states(&segment_states)
    }

    /// Returns the internal state to use for the force coefficients on each line element. This is
    /// the lagged internal state for wings with a dynamic stall model, and the instantaneous
    /// internal state otherwise. The power should always be computed from the instantaneous
    /// internal state.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `velocity` - the velocity vector at each control point
    /// * `dynamic_stall` - the state of the dynamic stall models, in time-domain simulations.
    ///   `None` gives the static values, e.g., in a steady simulation.
    pub fn dynamic_internal_states(
        &self,
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {
        if !self.has_dynamic_stall() {
            return internal_states.to_vec();
        }

        self.dynamic_stall_inputs(angles_of_attack, internal_states, velocity, dynamic_stall).iter()
            .zip(internal_states)
            .map(|(input, internal_state)| input.internal_state.unwrap_or(*internal_state))
            .collect()
    }

    /// Returns the amount of stall that is used for the lift and drag on each line element. This
    /// is the dynamic amount of stall for wings with a dynamic stall model, and the static value
    /// from the foil model otherwise. Section models that are not built on the foil model have no
    /// amount of stall, and get the value zero.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `dynamic_stall_inputs` - the effects of the dynamic stall models on each line element, see
    ///   [`dynamic_stall_inputs`](LineForceModel::dynamic_stall_inputs)
    pub fn amounts_of_stall(
        &self,
        angles_of_attack: &[Float],
        internal_states: &[Float],
        dynamic_stall_inputs: &[DynamicStallInput],
    ) -> Vec<Float> {
        (0..self.nr_span_lines()).map(
            |index| {
                let wing_index = self.wing_index_from_global(index);

                let input = &dynamic_stall_inputs[index];

                let internal_state = input.internal_state.unwrap_or(internal_states[index]);

                match self.section_models[wing_index].foil(internal_state) {
                    Some(foil) => input.amount_of_stall.unwrap_or_else(
                        || foil.amount_of_stall(angles_of_attack[index])
                    ),
                    None => 0.0
                }
            }
        ).collect()
    }

    /// Returns the pre-stall lift coefficient, reduced by the amount of stall, and the post-stall
    /// lift coefficient, weighted by the amount of stall, on each line element. For wings with a
    /// dynamic stall model, the lagged internal state and the dynamic amount of stall are used, and
    /// the lift from the leading edge vortex is included in the post-stall lift.
    ///
    /// The lift is computed from the section model, with the internal state and the amount of
    /// stall from the dynamic stall models, and the vortex lift is added to the post-stall part.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `dynamic_stall_inputs` - the effects of the dynamic stall models on each line element, see
    ///   [`dynamic_stall_inputs`](LineForceModel::dynamic_stall_inputs)
    ///
    /// # Returns
    /// A tuple with the pre-stall and the post-stall lift coefficients, in that order.
    pub fn lift_coefficients_pre_and_post_stall(
        &self,
        angles_of_attack: &[Float],
        internal_states: &[Float],
        dynamic_stall_inputs: &[DynamicStallInput],
    ) -> (Vec<Float>, Vec<Float>) {
        let nr_span_lines = self.nr_span_lines();

        let mut cl_pre_stall = vec![0.0; nr_span_lines];
        let mut cl_post_stall = vec![0.0; nr_span_lines];

        for (wing_index, wing_indices) in self.wing_indices.iter().enumerate() {
            let section_model = &self.section_models[wing_index];

            for index in wing_indices.clone() {
                let input = &dynamic_stall_inputs[index];

                let (cl_pre, cl_post) = section_model.lift_coefficients_pre_and_post_stall(
                    angles_of_attack[index],
                    input.internal_state.unwrap_or(internal_states[index]),
                    input.amount_of_stall
                );

                cl_pre_stall[index] = cl_pre;
                cl_post_stall[index] = cl_post + input.vortex_lift;
            }
        }

        (cl_pre_stall, cl_post_stall)
    }

    /// Returns the lift coefficient on each line element that the circulation strength should
    /// correspond to. This is the pre-stall lift coefficient, plus the post-stall lift coefficient
    /// if the viscous lift is included in the circulation.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `velocity` - the velocity vector at each control point. Only used by the dynamic stall
    ///   model.
    /// * `dynamic_stall` - the state of the dynamic stall models, in time-domain simulations.
    ///   `None` gives the static values, e.g., in a steady simulation.
    pub fn lift_coefficients_for_circulation(
        &self,
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {
        let dynamic_stall_inputs = self.dynamic_stall_inputs(
            angles_of_attack,
            internal_states,
            velocity,
            dynamic_stall,
        );

        let (mut cl, cl_viscous) = self.lift_coefficients_pre_and_post_stall(
            angles_of_attack,
            internal_states,
            &dynamic_stall_inputs,
        );

        if self.force_calculation_settings.include_viscous_lift_in_the_circulation {
            for i in 0..cl.len() {
                cl[i] += cl_viscous[i];
            }
        }

        cl
    }

    /// Returns the local lift coefficient on each line element, but linearized. Primarily used when
    /// setting up equation systems for the lifting line theory
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    pub fn lift_coefficients_linear(
        &self, 
        angles_of_attack: &[Float],
        internal_states: &[Float]
    ) -> Vec<Float> {
        (0..self.nr_span_lines()).map(
            |index| {
                let wing_index  = self.wing_index_from_global(index);

                self.section_models[wing_index].lift_coefficient_linear(
                    angles_of_attack[index], 
                    internal_states[index]
                )
            }
        ).collect()
    }

    /// Returns the initial slope of the linear lift coefficient on each line element
    pub fn lift_coefficients_derivatives(&self, internal_states: &[Float]) -> Vec<Float> {
        (0..self.nr_span_lines()).map(
            |index| {
                let wing_index = self.wing_index_from_global(index);

                self.section_models[wing_index].lift_coefficient_derivative(internal_states[index])
            }
        ).collect()
    }

    /// Returns the circulation strength, with the circulation correction of the line force model
    /// applied, if any.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `velocity` - the velocity vector at each control point
    /// * `dynamic_stall` - the state of the dynamic stall models, in time-domain simulations.
    ///   `None` gives the static values, e.g., in a steady simulation.
    pub fn circulation_strength(
        &self, 
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {
        match &self.circulation_correction {
            CirculationCorrection::None => self.circulation_strength_raw(
                angles_of_attack, 
                internal_states,
                velocity,
                dynamic_stall,
            ),
            CirculationCorrection::Prescribed(prescribed_circulation) =>
                self.circulation_strength_prescribed(
                    angles_of_attack,
                    internal_states,
                    velocity,
                    prescribed_circulation,
                    dynamic_stall,
                ),
            CirculationCorrection::Smoothing(circulation_smoothing) => {
                self.circulation_strength_smoothed(
                    angles_of_attack,
                    internal_states,
                    velocity,
                    circulation_smoothing,
                    dynamic_stall,
                )
            }
        }
    }

    /// Returns the circulation strength on each line based on the lifting line equation.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `velocity` - the velocity vector at each control point
    /// * `dynamic_stall` - the state of the dynamic stall models, in time-domain simulations.
    ///   `None` gives the static values, e.g., in a steady simulation.
    /// 
    /// # Definitions
    /// The circulation strength is defined to be negative with a positive cl
    pub fn circulation_strength_raw(
        &self, 
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {
        let cl = self.lift_coefficients_for_circulation(
            angles_of_attack,
            internal_states,
            velocity,
            dynamic_stall,
        );

        (0..velocity.len()).map(|index| {
            -0.5 * self.chord_lengths[index] * velocity[index].length() * cl[index]
        }).collect()
    }

    /// Returns the viscous drag coefficient on each line element, based on the section model. For
    /// wings with a dynamic stall model, the lagged internal state and the dynamic amount of stall
    /// are used.
    ///
    /// # Arguments
    /// * `angles_of_attack` - the angle of attack at each control point
    /// * `internal_states` - the internal state of the section model at each control point
    /// * `dynamic_stall_inputs` - the effects of the dynamic stall models on each line element, see
    ///   [`dynamic_stall_inputs`](LineForceModel::dynamic_stall_inputs)
    pub fn viscous_drag_coefficients(
        &self,
        angles_of_attack: &[Float],
        internal_states: &[Float],
        dynamic_stall_inputs: &[DynamicStallInput],
    ) -> Vec<Float> {
        (0..self.nr_span_lines()).map(
            |index| {
                let wing_index  = self.wing_index_from_global(index);

                let input = &dynamic_stall_inputs[index];

                self.section_models[wing_index].drag_coefficient(
                    angles_of_attack[index],
                    input.internal_state.unwrap_or(internal_states[index]),
                    input.amount_of_stall
                )
            }
        ).collect()
    }

    /// Computes the input to the sectional force calculations from the result of a solver, in the
    /// body frame.
    ///
    /// # Arguments
    /// * `solver_result` - the result of the solver, with the velocities in body axes
    /// * `ctrl_point_acceleration` - the acceleration of the flow at the control points, in body
    ///   axes
    /// * `motion` - the motion of the body in the time step, which gives the angular velocity of
    ///   the body for the gyroscopic moments
    /// * `dynamic_stall` - the state of the dynamic stall models from the last completed time step,
    ///   in time-domain simulations. It is evaluated here, and the result is stored in the input.
    ///   `None` gives the static values, e.g., in a steady simulation.
    pub fn sectional_force_input(
        &self, 
        solver_result: &SolverResult,
        ctrl_point_acceleration: &[FrameVector<Body>],
        motion: &AppliedMotion,
        dynamic_stall: Option<&DynamicStallState>,
    ) -> SectionalForcesInput {
        let velocity = solver_result.output_ctrl_points_velocity.clone();

        let angles_of_attack = self.angles_of_attack(&velocity);

        let section_models_internal_state = self.section_models_internal_state(&velocity);

        let dynamic_stall_states = self.dynamic_stall_segment_states(
            &angles_of_attack,
            &section_models_internal_state,
            &velocity,
            dynamic_stall,
        );

        let amount_of_stall = self.amounts_of_stall(
            &angles_of_attack,
            &section_models_internal_state,
            &self.dynamic_stall_inputs_from_segment_states(&dynamic_stall_states),
        );

        SectionalForcesInput {
            circulation_strength: solver_result.circulation_strength.clone(),
            velocity,
            angles_of_attack,
            section_models_internal_state,
            amount_of_stall,
            dynamic_stall_states,
            acceleration: FrameVector::slice_as_raw(ctrl_point_acceleration).to_vec(),
            rotation_velocity: motion.body_velocity.angular.raw(),
        }
    }

    /// Calculates the forces on each line element, together with the gyroscopic moments, in the
    /// body frame. The input must be in the body frame, see
    /// [`sectional_force_input`](LineForceModel::sectional_force_input). The effects of the
    /// dynamic stall models are taken from the
    /// [states in the input](SectionalForcesInput::dynamic_stall_states).
    pub fn sectional_forces(&self, input: &SectionalForcesInput) -> SectionalForces {
        let dynamic_stall_inputs = self.dynamic_stall_inputs_from_segment_states(
            &input.dynamic_stall_states
        );

        let circulatory = self.sectional_circulatory_forces(
            &input.circulation_strength, 
            &input.velocity
        );

        let viscous_lift = self.viscous_lift_forces(
            &input.angles_of_attack, 
            &input.section_models_internal_state, 
            &input.velocity,
            &dynamic_stall_inputs,
        );

        let mut sectional_drag = self.sectional_drag_forces(
            &input.angles_of_attack, 
            &input.section_models_internal_state, 
            &input.velocity,
            &dynamic_stall_inputs,
        );

        self.apply_force_corrections(
            &circulatory,
            &viscous_lift,
            &input.velocity,
            &mut sectional_drag
        );

        let mut sectional_forces = SectionalForces {
            circulatory,
            viscous_lift,
            sectional_drag,
            added_mass: self.sectional_added_mass_force(&input.acceleration),
            gyroscopic_moment: self.sectional_gyroscopic_moments(input.rotation_velocity),
            total: vec![SpatialVector::default(); self.nr_span_lines()],
        };

        sectional_forces.compute_total();

        sectional_forces
    }

    /// Calculates the forces on each line element due to the circulatory forces (i.e., 
    /// sectional lift).
    /// 
    /// The magnitude of the force is the circulatory strength multiplied with the velocity,  
    /// density, and line segment length. The direction is defined by cross product between the 
    /// velocity and span lines. E.g., if the velocity is in the positive x direction, and the span 
    /// lines points in the positive z direction, a positive circulation strength will give a force 
    /// in the negative y-direction.
    ///
    /// The velocity must be in body axes, and the forces are in body axes.
    pub fn sectional_circulatory_forces(
        &self, 
        strength: &[Float], 
        velocity: &[SpatialVector]
    ) -> Vec<SpatialVector> {
        let span_line_vectors = self.body_span_line_vectors();

        (0..self.nr_span_lines()).map(
            |index| {
                if velocity[index].length() == 0.0 {
                    SpatialVector::default()
                } else {
                    strength[index] * 
                    velocity[index].cross(span_line_vectors[index]) * 
                    self.density
                }
            }
        ).collect()
    }

    /// Computes the viscous lift forces on each line element, i.e., the post-stall lift. Zero if the
    /// viscous lift is included in the circulation. The velocity must be in body axes, and the
    /// forces are in body axes.
    ///
    /// The effects of the dynamic stall models, `dynamic_stall_inputs`, are used in the force
    /// coefficients, see [`dynamic_stall_inputs`](LineForceModel::dynamic_stall_inputs).
    pub fn viscous_lift_forces(
        &self, 
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall_inputs: &[DynamicStallInput],
    ) -> Vec<SpatialVector> {
        if self.force_calculation_settings.include_viscous_lift_in_the_circulation {
            vec![SpatialVector::default(); self.nr_span_lines()]
        } else {
            let (_, cl_viscous) = self.lift_coefficients_pre_and_post_stall(
                angles_of_attack,
                internal_states,
                dynamic_stall_inputs,
            );
    
            let span_line_vectors = self.body_span_line_vectors();

            (0..self.nr_span_lines()).map(
                |index| {
                    let lift_direction = span_line_vectors[index].cross(velocity[index]).normalize();
    
                    let lift_area = self.chord_lengths[index] * self.body_geometry.span_lines[index].length();
    
                    let force_factor = 0.5 * lift_area * self.density * velocity[index].length_squared();
    
                    lift_direction * cl_viscous[index] * force_factor
                }
            ).collect()
        }
    }

    /// Calculates the forces on each line element due to the sectional drag model. This is most
    /// often the viscous drag, but it can also include other physical effects if that is included
    /// in the sectional drag model. The drag from the [force corrections](ForceCorrection) is not
    /// included, but is added in [`apply_force_corrections`](LineForceModel::apply_force_corrections).
    ///
    /// The effects of the dynamic stall models, `dynamic_stall_inputs`, are used in the force
    /// coefficients, see [`dynamic_stall_inputs`](LineForceModel::dynamic_stall_inputs).
    pub fn sectional_drag_forces(
        &self, 
        angles_of_attack: &[Float], 
        internal_states: &[Float], 
        velocity: &[SpatialVector],
        dynamic_stall_inputs: &[DynamicStallInput],
    ) -> Vec<SpatialVector> {
        let cd = self.viscous_drag_coefficients(angles_of_attack, internal_states, dynamic_stall_inputs);

        (0..self.nr_span_lines()).map(
            |index| {
                let drag_direction = velocity[index].normalize();

                let drag_area = self.chord_lengths[index] * self.body_geometry.span_lines[index].length();

                let force_factor = 0.5 * drag_area * self.density * velocity[index].length_squared();

                drag_direction * cd[index] * force_factor
            }
        ).collect()
    }

    /// Calculates the added mass force on each line element due to the flow acceleration at each
    /// control point, using the [added mass model](AddedMass) of each wing.
    ///
    /// **Note**: At the moment, this function only calculates the added mass due to the point
    /// acceleration. However, according to, for instance, Theodorsen, the added mass should also
    /// depend on the angular velocity and angular acceleration of the wing. Although these effects
    /// are expected to be small, it should be included in the future. This would, however, require
    /// more information about the motion of the wing to be included as arguments.
    ///
    /// # Argument
    /// * `acceleration` - the acceleration of the flow at each control point, in body axes. That is,
    ///   if the only velocity is due to the motion of the wings, the acceleration will be opposite
    ///   to the motion of the wings.
    pub fn sectional_added_mass_force(
        &self, 
        acceleration: &[SpatialVector],
    ) -> Vec<SpatialVector> {
        let geometry = &self.body_geometry;

        let mut forces = vec![SpatialVector::default(); self.nr_span_lines()];

        for (wing_index, wing_indices) in self.wing_indices.iter().enumerate() {
            let added_mass = &self.added_mass[wing_index];

            if !added_mass.is_active() {
                continue;
            }

            for index in wing_indices.clone() {
                let span_line = &geometry.span_lines[index];

                forces[index] = added_mass.force(
                    self.density,
                    geometry.chord_vectors[index].raw(),
                    span_line.direction().raw(),
                    span_line.length(),
                    acceleration[index]
                );
            }
        }

        forces
    }

    /// Calculates the gyroscopic moment from each line element, using the
    /// [gyroscopic moment model](GyroscopicMoment) of each wing. This is only relevant for rotor
    /// sails, where the internal state of the wing is the revolutions per second of the rotor.
    ///
    /// The moment of inertia of a wing is distributed over the line elements in proportion to their
    /// length. Virtual line elements get no moment.
    ///
    /// # Arguments
    /// * `rotation_velocity` - the angular velocity of the body, in body axes. The moments are in
    ///   body axes.
    pub fn sectional_gyroscopic_moments(
        &self, 
        rotation_velocity: SpatialVector
    ) -> Vec<SpatialVector> {
        let span_line_vectors = self.body_span_line_vectors();

        let mut moments = vec![SpatialVector::default(); self.nr_span_lines()];

        for (wing_index, wing_indices) in self.wing_indices.iter().enumerate() {
            let gyroscopic_moment = &self.gyroscopic_moments[wing_index];

            if !gyroscopic_moment.is_active() {
                continue;
            }

            let real_indices = || wing_indices.clone().filter(|&i| !self.line_segment_is_virtual[i]);

            let span: Float = real_indices().map(|i| span_line_vectors[i].length()).sum();

            if span == 0.0 {
                continue;
            }

            for i in real_indices() {
                let revolutions_per_second = self.internal_state[wing_index].value_at(
                    self.ctrl_point_spanwise_distance_non_dimensional[i]
                );

                moments[i] = gyroscopic_moment.moment(
                    span_line_vectors[i].length() / span,
                    revolutions_per_second,
                    span_line_vectors[i].normalize(),
                    rotation_velocity
                );
            }
        }

        moments
    }

    /// Calculates the lift coefficient on each line element based on the given circulation and
    /// velocity.
    ///
    /// The velocity must be in body axes, as it is in all the solvers.
    pub fn lift_coefficient_from_circulation(
        &self,
        strength: &[Float],
        velocity: &[SpatialVector]
    ) -> Vec<Float> {
        (0..self.nr_span_lines()).map(|i_span| {
            // The magnitude of the circulatory force, as in `sectional_circulatory_forces`
            let force = strength[i_span] * self.density *
                velocity[i_span].cross(self.body_geometry.span_lines[i_span].relative_vector().raw()).length();

            let sign = -strength[i_span].signum();

            let lift_area = self.chord_lengths[i_span] * self.body_geometry.span_lines[i_span].length();

            let force_factor = 0.5 * lift_area * self.density * velocity[i_span].length_squared();

            if force_factor == 0.0 {
                return 0.0;
            }

            force.abs() * sign / force_factor
        }).collect()
    }

    /// Returns the difference between the lift coefficient from the circulation and the lift
    /// coefficient from the section models, on each line element. The lift coefficient from the
    /// section models is the same as the one used to compute the circulation strength, see
    /// [`lift_coefficients_for_circulation`](LineForceModel::lift_coefficients_for_circulation).
    ///
    /// The state of the dynamic stall models, `dynamic_stall`, is used in the force coefficients,
    /// in time-domain simulations. `None` gives the static values, e.g., in a steady simulation.
    pub fn residual(
        &self, 
        strength: &[Float], 
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {
        let cl_gamma = self.lift_coefficient_from_circulation(strength, velocity);
        
        let cl_direct = self.lift_coefficients_for_circulation(
            angles_of_attack, 
            internal_states,
            velocity,
            dynamic_stall,
        );

        (0..self.nr_span_lines()).map(|i_span| {
            cl_gamma[i_span] - cl_direct[i_span]
        }).collect()
    }

    /// Returns the absolute value of the residual on each line element
    ///
    /// The state of the dynamic stall models, `dynamic_stall`, is used in the force coefficients,
    /// in time-domain simulations. `None` gives the static values, e.g., in a steady simulation.
    pub fn residual_absolute(
        &self, 
        strength: &[Float], 
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Vec<Float> {
        self.residual(strength, angles_of_attack, internal_states, velocity, dynamic_stall)
            .iter().map(|r| r.abs()).collect()
    }

    /// Returns the mean of the absolute value of the residual over all line elements
    ///
    /// The state of the dynamic stall models, `dynamic_stall`, is used in the force coefficients,
    /// in time-domain simulations. `None` gives the static values, e.g., in a steady simulation.
    pub fn average_residual_absolute(
        &self, 
        strength: &[Float], 
        angles_of_attack: &[Float],
        internal_states: &[Float],
        velocity: &[SpatialVector],
        dynamic_stall: Option<&DynamicStallState>,
    ) -> Float {
        let residuals = self.residual_absolute(strength, angles_of_attack, internal_states, velocity, dynamic_stall);

        residuals.iter().sum::<Float>() / residuals.len() as Float
    }


    /// Calculates the input power based on the models specified for each wing and the local 
    /// geometry and velocity
    pub fn input_power(&self, force_input: &SectionalForcesInput) -> Vec<Float> {
        let nr_wings = self.nr_wings();

        let span_lengths = self.span_lengths();

        let mut out = vec![0.0; nr_wings];

        for wing_index in 0..nr_wings {
            let power_model = &self.input_power_models[wing_index];

            out[wing_index] += power_model.input_power(
                &self.internal_state[wing_index],
                span_lengths[wing_index],
                || self.section_models_power(wing_index, force_input)
            );
        }

        out
    }

    /// Calculates the power for a wing from the section model. For most section models, this is
    /// the power coefficient integrated over the wing: P = sum(c_P * 0.5 * density * A * U^3). See
    /// [`SectionModel::wing_power`] for more.
    pub fn section_models_power(&self, wing_index: usize, force_input: &SectionalForcesInput) -> Float {
        let wing_range = self.wing_indices[wing_index].clone();

        let velocity_magnitudes: Vec<Float> = force_input.velocity.iter()
            .map(|velocity| velocity.length())
            .collect();

        let segments = self.wing_segment_flow_conditions(
            wing_index, &force_input.angles_of_attack, &velocity_magnitudes
        );

        self.section_models[wing_index].wing_power(
            &self.internal_state[wing_index],
            &segments,
            &self.internal_compartments[wing_index],
            &force_input.section_models_internal_state[wing_range],
            self.density
        )
    }

    /// Computes the full simulation result, including sectional and integrated forces and moments,
    /// from the result of a solver.
    ///
    /// The result is in the body frame, with the moments about the body origin. It can be converted
    /// to the world frame with [`SimulationResult::to_world`].
    ///
    /// # Arguments
    /// * `solver_result` - the result of the solver, with the velocities in body axes
    /// * `ctrl_point_acceleration` - the acceleration of the flow at the control points, in body
    ///   axes
    /// * `time` - the time of the result
    /// * `motion` - the motion of the body in the time step
    /// * `dynamic_stall` - the state of the dynamic stall models from the last completed time step,
    ///   in time-domain simulations. `None` gives the static values, e.g., in a steady simulation.
    ///   See [`sectional_force_input`](LineForceModel::sectional_force_input).
    pub fn calculate_simulation_result(
        &self, 
        solver_result: &SolverResult,
        ctrl_point_acceleration: &[FrameVector<Body>],
        time: Float,
        motion: &AppliedMotion,
        dynamic_stall: Option<&DynamicStallState>,
    ) -> SimulationResult {
        let force_input = self.sectional_force_input(
            solver_result, ctrl_point_acceleration, motion, dynamic_stall
        );

        let ctrl_points = FramePoint::slice_as_raw(&self.body_geometry.ctrl_points).to_vec();
        let sectional_forces   = self.sectional_forces(&force_input);
        let integrated_forces = sectional_forces.integrate_forces(self);
        let integrated_moments = sectional_forces.integrate_moments(self);

        let input_power = self.input_power(&force_input);

        SimulationResult {
            time,
            ctrl_points,
            solver_input_ctrl_points_velocity: solver_result.input_ctrl_points_velocity.clone(),
            force_input,
            sectional_forces,
            integrated_forces,
            integrated_moments,
            input_power,
            iterations: solver_result.iterations,
            residual: solver_result.residual,
            wing_indices: self.wing_indices.clone(),
            motion: motion.clone(),
        }
    }

    /// The vector from the start to the end point of each span line in the body frame, as raw
    /// vectors, for the force calculations
    fn body_span_line_vectors(&self) -> Vec<SpatialVector> {
        self.body_geometry.span_lines.iter().map(|line| line.relative_vector().raw()).collect()
    }
}
