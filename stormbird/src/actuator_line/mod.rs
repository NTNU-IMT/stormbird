// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Implementation of actuator line functionality.

use stormath::frame::{FramePoint, FrameVector};
use crate::common_utils::frames::{Body, World};
use std::fs;
use std::path::Path;

/// Projection of the forces from the line elements onto the CFD grid
pub mod projection;
/// Sampling of the velocity from the CFD grid
pub mod sampling;
/// Builder for the actuator line model
pub mod builder;
/// Settings for the actuator line solver
pub mod solver;
/// Corrections of the velocity and circulation in actuator line simulations
pub mod corrections;
/// Damping of the flow along the span
pub mod spanflow_damper;

#[cfg(test)]
mod tests;

use stormath::smoothing::gaussian::gaussian_kernel;

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;
use crate::line_force_model::LineForceModel;
use crate::section_models::dynamic_stall::DynamicStallState;

use crate::common_utils::prelude::*;
use crate::controller::prelude::*;

use crate::io_utils;
use crate::error::Error;

use projection::ProjectionSettings;
use sampling::SamplingSettings;
use builder::ActuatorLineBuilder;
use solver::SolverSettings;

use spanflow_damper::SpanflowDamper;

use corrections::{
    lifting_line::LiftingLineCorrection,
    tip_loss::{TipLossCorrection, TipLossApplication},
};

/// The motion of the line force model in an actuator line simulation.
///
/// The actuator line has no motion input: the body is at rest at the pose from the builder, which
/// places the sails in the CFD domain, so the velocity sampled from the CFD solver is the felt
/// velocity. Motion of the sails is not supported yet.
pub(crate) fn motion_at_rest(line_force_model: &LineForceModel) -> AppliedMotion {
    AppliedMotion::at_rest(
        line_force_model.pose,
        line_force_model.rotation_type,
        FrameVector::zero(),
        line_force_model.nr_wings(),
    )
}

#[derive(Debug, Clone)]
/// Structure for representing an actuator line model.
///
/// The sails are fixed at the pose from the builder (no motion). The values that are exchanged
/// with the CFD solver (sampled velocities, points, and the forces to project) are in the world
/// frame, i.e., the frame of the CFD solver, while the forces and the circulation are computed in
/// the body frame of the line force model, and the [`simulation_result`](Self::simulation_result)
/// is in the body frame.
pub struct ActuatorLine {
    /// The line force model used to compute forces on each line segment as a function of the local
    /// velocity.
    pub line_force_model: LineForceModel,
    /// Settings that determine how the forces are projected in a CFD simulation
    pub projection_settings: ProjectionSettings,
    /// Settings for the solver
    pub solver_settings: SolverSettings,
    /// Settings for the velocity sampling
    pub sampling_settings: SamplingSettings,
    /// Optional controller that sets the local wing angles and internal states during the simulation
    pub controller: Option<Controller<Dynamic>>,
    /// The state of the dynamic stall models, i.e., the memory effects for each line segment, if
    /// any of the wings have a dynamic stall model. The parameters of the models are in the line
    /// force model.
    pub dynamic_stall: Option<DynamicStallState>,
    /// The time to start solving
    pub start_time: Float,
    /// The current iteration of the simulation
    pub current_iteration: usize,
    /// The number of iterations between each time a full simulation result is written to file
    pub write_iterations_full_result: usize,
    /// Vector to store interpolated velocity values for each control point, in the world frame
    pub ctrl_points_velocity: Vec<SpatialVector>,
    /// Results from the model, in the body frame of the line force model. See
    /// [`world_simulation_result`](ActuatorLine::world_simulation_result) for the result in the
    /// world frame, i.e., the frame of the CFD solver.
    pub simulation_result: Option<SimulationResult>,
    /// The circulation strength that the projected forces are computed from. Equal to the
    /// circulation in the simulation result, unless the tip loss correction is only applied to the
    /// projected forces.
    pub projected_circulation_strength: Vec<Float>,
    /// Lift forces that are projected back to the CFD domain, in the world frame
    pub sectional_lift_forces_to_project: Vec<SpatialVector>,
    /// Drag forces that are projected back to the CFD domain, in the world frame
    pub sectional_drag_forces_to_project: Vec<SpatialVector>,
    /// Corrections based on the lifting line model
    pub lifting_line_correction: Option<LiftingLineCorrection>,
    /// Empirical tip loss correction of the circulation strength
    pub tip_loss_correction: Option<TipLossCorrection>,
    /// Optional model to dampen spanwise flow at the control points
    pub spanflow_damper: Option<SpanflowDamper> 
}

impl ActuatorLine {
    /// Loads a file containing settings for an actuator line builder, and constructs a new model
    /// based on this data.
    pub fn new_from_file<P: AsRef<Path>>(file_path: P) -> Result<Self, Error> {
        let read_file_result = fs::read_to_string(file_path)?;

        Self::new_from_string(&read_file_result)
    }

    /// Constructs a new model from a string containing settings for an actuator line builder.
    pub fn new_from_string(builder_string: &str) -> Result<Self, Error> {
        let builder: ActuatorLineBuilder = serde_json::from_str(builder_string)?;

        builder.build()
    }

    /// Function used to query the actuator line model for the weighted velocity integral term for
    /// a given cell. This is used when estimating the velocity at control points using the integral
    /// method.
    pub fn get_weighted_velocity_sampling_integral_terms_for_cell(
        &self,
        line_index: usize,
        velocity: SpatialVector,
        cell_center: SpatialVector,
        cell_volume: Float
    ) -> (SpatialVector, Float) {
        let span_line = self.line_force_model.world_geometry.span_lines[line_index];
        let chord_vector = self.line_force_model.world_geometry.chord_vectors[line_index].raw();

        let projection_value_org = self.projection_settings.projection_value_at_point(
            cell_center, chord_vector, &span_line, [false, false]
        );

        let projection_value = if projection_value_org > 0.0 {
            let line_coordinates = span_line.line_coordinates(
                FramePoint::from_raw(cell_center), FrameVector::from_raw(chord_vector)
            );

            let span_projection = if self.sampling_settings.neglect_span_projection {
                1.0
            } else {
                let span_smoothing_length = self.sampling_settings.span_projection_factor * 
                    span_line.length();

                gaussian_kernel(
                    line_coordinates.span,
                    0.0,
                    span_smoothing_length
                )
            };

            projection_value_org * span_projection
        } else {
            0.0
        };

        let denominator = cell_volume * projection_value;
        let numerator = velocity * denominator;

        (numerator, denominator)
    }


    /// Function to be executed at each time step in the CFD simulation.
    ///
    /// It solves for the circulation strength and computes the simulation result based on the
    /// current estimate of the control point velocities.
    ///
    /// The function can be called several times per time step, e.g., in each outer iteration of
    /// the CFD solver. The time is used to detect when a new time step starts. The state of the
    /// dynamic stall models, if any, is then updated with the last result from the previous time
    /// step, so that it is only updated once per time step.
    pub fn do_step(&mut self, time: Float, time_step: Float){
        if time >= self.start_time {
            self.update_dynamic_stall_state(time, time_step);

            let solver_result = self.solve(time, time_step);

            let ctrl_point_acceleration = vec![
                FrameVector::<Body>::zero();
                self.line_force_model.nr_span_lines()
            ];

            let motion = motion_at_rest(&self.line_force_model);

            let simulation_result = self.line_force_model.calculate_simulation_result(
                &solver_result,
                &ctrl_point_acceleration,
                time,
                &motion,
                self.dynamic_stall.as_ref(),
            );
            
            //self.line_force_model.update_flow_derivatives(&result);

            self.simulation_result = Some(simulation_result);
            
            self.update_sectional_forces_to_project();
        }

        self.current_iteration += 1;
    }

    /// Updates the dynamic stall models, if any, at the start of a call to
    /// [`do_step`](ActuatorLine::do_step).
    ///
    /// If the time is larger than the time of the last simulation result, a new time step has
    /// started, and the state is updated with the evaluated states in the force input from the
    /// last result. The time step is then set for the new time step. Calls with the same time as
    /// the last result, e.g., from outer iterations in the CFD solver, are evaluated from the same
    /// state.
    fn update_dynamic_stall_state(&mut self, time: Float, time_step: Float) {
        let Some(dynamic_stall) = &mut self.dynamic_stall else {
            return;
        };

        if let Some(simulation_result) = &self.simulation_result {
            if time > simulation_result.time {
                self.line_force_model.update_dynamic_stall_state(
                    dynamic_stall,
                    &simulation_result.force_input
                );
            }
        }

        dynamic_stall.set_time_step(time_step);
    }

    /// Function to update the controller in the model, if the controller is present. The input is
    /// measured on the last simulation result, so the new settings are first used in the next time
    /// step, and `time_step` should be the length of that step, which the change rates of the
    /// controller are limited over.
    pub fn update_controller(&mut self, time: Float, time_step: Float) -> bool {
        if time >= self.start_time {
            let controller_output = if let Some(controller) = &mut self.controller {
                let simulation_result = self.simulation_result.as_ref().expect(
                    "The controller in the actuator line model can only be updated after the first                     call to do_step, as it depends on the simulation result"
                );

                let inputs = ControllerInput::new_from_simulation_result(
                    1.0,
                    &self.line_force_model,
                    simulation_result,
                    &controller.spanwise_measurement,
                    false
                );

                controller.update(time, time_step, &inputs, &self.line_force_model)
            } else {
                None
            };

            let mut need_update = false;

            if let Some(controller_output) = controller_output {
                self.line_force_model.set_controller_output(&controller_output);

                need_update = true;

                ControllerOutput::write_to_csv_file(
                    &controller_output, 
                    "postProcessing/controller_output.csv"
                );
            }

            need_update
        } else {
            false
        }
    }

    /// The circulation strength from the last simulation result, both the circulation that the
    /// forces on the wings are computed from and the circulation that the projected forces are
    /// computed from. Zero before the first time step.
    fn last_circulation_strengths(&self) -> (Vec<Float>, Vec<Float>) {
        if let Some(result) = &self.simulation_result {
            (
                result.force_input.circulation_strength.clone(),
                self.projected_circulation_strength.clone()
            )
        } else {
            let zero_strength = vec![0.0; self.line_force_model.nr_span_lines()];

            (zero_strength.clone(), zero_strength)
        }
    }

    /// Updates the wake model of the lifting line correction, if present, based on the current
    /// sampled velocity at the control points and the circulation from the last simulation result.
    /// Called at the start of each call to [`solve`](ActuatorLine::solve).
    pub fn update_lifting_line_correction(&mut self, time: Float, time_step: Float) {
        if self.lifting_line_correction.is_none() {
            return;
        }

        let (last_circulation_strength, last_projected_circulation_strength) =
            self.last_circulation_strengths();

        if let Some(lifting_line_correction) = &mut self.lifting_line_correction {
            lifting_line_correction.update(
                &self.line_force_model,
                &self.ctrl_points_velocity,
                &last_circulation_strength,
                &last_projected_circulation_strength,
                time,
                time_step
            );
        }
    }

    /// The points in the wake of the lifting line correction where the velocity must be sampled
    /// from the CFD flow field. Empty unless the correction uses a dynamic wake, and before the
    /// first call to [`do_step`](Self::do_step).
    pub fn wake_points_to_sample(&self) -> &[SpatialVector] {
        if let Some(lifting_line_correction) = &self.lifting_line_correction {
            lifting_line_correction.wake_points_to_sample()
        } else {
            &[]
        }
    }

    /// The wake of the lifting line correction as a legacy VTK PolyData buffer, with the
    /// circulation from the last simulation result. See
    /// [`LiftingLineCorrection::wake_as_vtk`] for the content. None if there is no correction, if
    /// the correction uses the straight wake, which has no panels, or before the first call to
    /// [`do_step`](Self::do_step).
    pub fn correction_wake_as_vtk(&self, binary: bool) -> Option<Vec<u8>> {
        let lifting_line_correction = self.lifting_line_correction.as_ref()?;

        let (last_circulation_strength, last_projected_circulation_strength) =
            self.last_circulation_strengths();

        lifting_line_correction.wake_as_vtk(
            &last_circulation_strength,
            &last_projected_circulation_strength,
            binary
        )
    }

    /// Writes the wake of the lifting line correction to a legacy VTK file, see
    /// [`correction_wake_as_vtk`](Self::correction_wake_as_vtk). Returns false, without writing a
    /// file, if there is no wake to export.
    ///
    /// # Errors
    /// If the file can not be written.
    pub fn write_correction_wake_to_vtk_file<P: AsRef<Path>>(
        &self,
        file_path: P,
        binary: bool
    ) -> Result<bool, Error> {
        let Some(content) = self.correction_wake_as_vtk(binary) else {
            return Ok(false);
        };

        std::fs::write(file_path, content)?;

        Ok(true)
    }

    /// The number of points in [`wake_points_to_sample`](Self::wake_points_to_sample)
    pub fn nr_wake_points_to_sample(&self) -> usize {
        self.wake_points_to_sample().len()
    }

    /// Sets the sampled velocity at the wake point with the given index, see
    /// [`wake_points_to_sample`](Self::wake_points_to_sample). Values that are not finite, e.g.,
    /// from points outside the CFD domain, are ignored, so that the previous value is kept.
    ///
    /// # Panics
    /// If there is no dynamic correction wake, or the index is out of bounds.
    pub fn set_wake_point_velocity_at_index(&mut self, index: usize, velocity: SpatialVector) {
        let lifting_line_correction = self.lifting_line_correction.as_mut().expect(
            "Wake point velocities can only be set with a lifting line correction"
        );

        lifting_line_correction.set_wake_point_velocity(index, velocity);
    }

    /// Sets the sampled velocity at all the wake points, see
    /// [`set_wake_point_velocity_at_index`](Self::set_wake_point_velocity_at_index).
    ///
    /// # Panics
    /// If the number of velocities is different from the number of wake points.
    pub fn set_wake_points_velocity(&mut self, velocity: &[SpatialVector]) {
        assert_eq!(
            velocity.len(),
            self.nr_wake_points_to_sample(),
            "The number of velocities must be equal to the number of wake points to sample"
        );

        for (index, &velocity) in velocity.iter().enumerate() {
            self.set_wake_point_velocity_at_index(index, velocity);
        }
    }

    /// Computes a corrected velocity at the control points, based on the sampling settings, and,
    /// if present, the lifting line correction. The wake model of the lifting line correction must
    /// be updated first, see [`update_lifting_line_correction`](Self::update_lifting_line_correction).
    pub fn corrected_ctrl_points_velocity(&self, time: Float) -> Vec<SpatialVector> {
        let mut corrected_velocity = if self.sampling_settings.remove_span_velocity {
            let velocity = self.line_force_model.world_geometry.remove_span_velocity(
                FrameVector::<World>::slice_from_raw(&self.ctrl_points_velocity)
            );

            FrameVector::slice_as_raw(&velocity).to_vec()
        } else {
            self.ctrl_points_velocity.clone()
        };

        if let Some(lifting_line_correction) = &self.lifting_line_correction {
            let (last_circulation_strength, last_projected_circulation_strength) =
                self.last_circulation_strengths();

            let ll_velocity_correction = lifting_line_correction.velocity_correction(
                &self.line_force_model,
                &self.ctrl_points_velocity,
                &last_circulation_strength,
                &last_projected_circulation_strength,
                time - self.start_time
            );

            for i in 0..corrected_velocity.len() {
                corrected_velocity[i] += ll_velocity_correction[i];
            }
        }

        for velocity in corrected_velocity.iter_mut() {
            *velocity *= self.sampling_settings.correction_factor;
        }

        if self.sampling_settings.extrapolate_end_velocities {
            for wing_index in 0..self.line_force_model.nr_wings() {
                let first_line_index = self.line_force_model.wing_indices[wing_index].start;
                let second_line_index = first_line_index + 1;
                let third_line_index = second_line_index + 1;

                let last_line_index = self.line_force_model.wing_indices[wing_index].end - 1;
                let second_to_last_line_index = last_line_index - 1;
                let third_to_last_line_index = second_to_last_line_index - 1;

                let first_delta_velocity =
                    corrected_velocity[second_line_index] -
                    corrected_velocity[third_line_index];
                let last_delta_velocity =
                    corrected_velocity[second_to_last_line_index] -
                    corrected_velocity[third_to_last_line_index];

                corrected_velocity[first_line_index] =
                    corrected_velocity[second_line_index] +
                    first_delta_velocity;
                corrected_velocity[last_line_index] =
                    corrected_velocity[second_to_last_line_index] +
                    last_delta_velocity;
            }
        }

        corrected_velocity
    }

    /// Takes the estimated velocity at the control points as input and calculates a simulation
    /// result from the line force model.
    ///
    /// The sampled velocities are in the world frame (the frame of the CFD solver), while the
    /// circulation and the forces are computed in the body frame of the line force model, so the
    /// velocities are rotated to body axes first. The velocities in the result are in body axes.
    pub fn solve(&mut self, time: Float, time_step: Float) -> SolverResult {
        self.update_lifting_line_correction(time, time_step);

        let corrected_ctrl_points_velocity = self.vectors_in_body_axes(
            &self.corrected_ctrl_points_velocity(time)
        );

        let angles_of_attack = self.line_force_model.angles_of_attack(
            &corrected_ctrl_points_velocity
        );

        let internal_states = self.line_force_model.section_models_internal_state(
            &corrected_ctrl_points_velocity
        );

        let mut new_estimated_circulation_strength = self.line_force_model.circulation_strength(
            &angles_of_attack,
            &internal_states,
            &corrected_ctrl_points_velocity,
            self.dynamic_stall.as_ref(),
        );

        if let Some(tip_loss_correction) = &self.tip_loss_correction {
            if tip_loss_correction.application == TipLossApplication::Circulation {
                tip_loss_correction.apply(&mut new_estimated_circulation_strength, &self.line_force_model);
            }
        }

        let previous_strength = if let Some(simulation_result) = &self.simulation_result {
            simulation_result.force_input.circulation_strength.clone()
        } else {
            vec![0.0; self.line_force_model.nr_span_lines()]
        };

        let mut circulation_strength = Vec::with_capacity(new_estimated_circulation_strength.len());
        for i in 0..new_estimated_circulation_strength.len() {
            let strength_difference = new_estimated_circulation_strength[i] - previous_strength[i];

            circulation_strength.push(
                previous_strength[i] + self.solver_settings.damping_factor * strength_difference
            );
        }

        // The tip loss correction of the projected forces is applied after the damping, so that
        // the damping only acts on the uncorrected circulation
        self.projected_circulation_strength = circulation_strength.clone();

        if let Some(tip_loss_correction) = &self.tip_loss_correction {
            if tip_loss_correction.application == TipLossApplication::ProjectedForces {
                tip_loss_correction.apply(
                    &mut self.projected_circulation_strength,
                    &self.line_force_model
                );
            }
        }

        let residual = self.line_force_model.average_residual_absolute(
            &circulation_strength,
            &angles_of_attack,
            &internal_states,
            &corrected_ctrl_points_velocity,
            self.dynamic_stall.as_ref(),
        );

        SolverResult {
            input_ctrl_points_velocity: self.vectors_in_body_axes(&self.ctrl_points_velocity),
            circulation_strength,
            output_ctrl_points_velocity: corrected_ctrl_points_velocity,
            iterations: 1,
            residual,
        }
    }

    /// Rotates vectors from world axes, i.e., the axes of the CFD solver, to the body axes of the
    /// line force model
    fn vectors_in_body_axes(&self, vectors: &[SpatialVector]) -> Vec<SpatialVector> {
        let body_vectors = self.line_force_model.pose.inverse()
            .apply_vectors(FrameVector::<World>::slice_from_raw(vectors));

        FrameVector::slice_as_raw(&body_vectors).to_vec()
    }

    /// The last simulation result converted to the world frame, i.e., the frame of the CFD solver,
    /// with the moments about the world origin. None if there are no results yet.
    pub fn world_simulation_result(&self) -> Option<SimulationResult> {
        self.simulation_result.as_ref().map(|result| result.to_world())
    }

    /// Writes the resulting values from the line force model to a file, in the world frame, see
    /// [`world_simulation_result`](ActuatorLine::world_simulation_result). Does nothing if there
    /// are no results yet.
    ///
    /// # Errors
    /// If the folders or files can not be created or written to.
    pub fn write_results(&self, folder_path: &str) -> Result<(), Error> {
        if let Some(simulation_result) = &self.world_simulation_result() {
            let overall_folder_path = Path::new(folder_path);

            io_utils::folder_management::ensure_folder_exists(overall_folder_path)?;

            let (header, data) = simulation_result.as_reduced_flatten_csv_string();

            let force_file_path = overall_folder_path.join("stormbird_forces.csv");

            io_utils::csv_data::create_or_append_header_and_data_strings_file(
                &force_file_path.to_string_lossy(),
                &header,
                &data
            )?;

            if self.current_iteration % self.write_iterations_full_result == 0 {
                let result_folder_path = overall_folder_path.join("stormbird_full_results");
                io_utils::folder_management::ensure_folder_exists(&result_folder_path)?;

                let json_string = serde_json::to_string_pretty(&simulation_result)?;

                let result_file_path = result_folder_path.join(
                    format!("full_results_{}.json", self.current_iteration)
                );

                io_utils::write_text_to_file(&result_file_path.to_string_lossy(), &json_string)?;
            }
        }

        Ok(())
    }
    
    /// Updates the lift and drag forces that are projected onto the CFD grid, based on the latest
    /// simulation result and the projection settings
    pub fn update_sectional_forces_to_project(&mut self) {
        let nr_span_lines = self.line_force_model.nr_span_lines();
        let ctrl_points_velocity = &self.ctrl_points_velocity; //self.corrected_ctrl_points_velocity(time);
        
        if let Some(simulation_result) = &self.simulation_result {
            // Same as the circulatory forces in the simulation result, but computed from the
            // projected circulation. The forces are computed in the body frame, as the simulation
            // result, and are rotated to the world frame, i.e., the frame of the CFD solver, before
            // they are projected.
            let pose = simulation_result.motion.pose;

            let body_circulatory_forces = self.line_force_model.sectional_circulatory_forces(
                &self.projected_circulation_strength,
                &simulation_result.force_input.velocity
            );

            let circulatory_forces = pose.apply_vectors(
                FrameVector::<Body>::slice_from_raw(&body_circulatory_forces)
            );

            let sectional_drag_forces = pose.apply_vectors(
                FrameVector::<Body>::slice_from_raw(&simulation_result.sectional_forces.sectional_drag)
            );

            let circulatory_forces = FrameVector::slice_as_raw(&circulatory_forces);

            for (line_index, &circulatory_force) in circulatory_forces.iter().enumerate().take(nr_span_lines) {
                let mut lift_force = circulatory_force;
                let mut drag_force = SpatialVector::default();
                
                if self.projection_settings.project_sectional_drag {
                    drag_force = sectional_drag_forces[line_index].raw();
                }
                
                if self.projection_settings.realign_sectional_forces {
                    let line = self.line_force_model.world_geometry.span_lines[line_index];
                    
                    
                    let velocity = ctrl_points_velocity[line_index];
    
                    let lift_direction = line
                        .relative_vector()
                        .raw()
                        .cross(velocity)
                        .normalize();
                    
                    let drag_direction = velocity.normalize();

                    let lift_dot = lift_direction.dot(lift_force);

                    let lift_sign = if lift_dot >= 0.0 {1.0} else {-1.0};
                    
                    lift_force = lift_force.length() * lift_direction * lift_sign;
                    drag_force = drag_force.length() * drag_direction;
                }
                
                self.sectional_lift_forces_to_project[line_index] = lift_force;
                self.sectional_drag_forces_to_project[line_index] = drag_force;
            }
        } else {
            self.sectional_lift_forces_to_project = vec![SpatialVector::default(); nr_span_lines];
            self.sectional_drag_forces_to_project = vec![SpatialVector::default(); nr_span_lines];
        }
    }

    /// Returns the force to be projected, based on the line index
    ///
    /// # Arguments
    /// * `line_index` - The index of the line segment for which the force is to be projected.
    /// * `velocity` - The velocity vector at the control point of the cell where the force is to be
    ///   projected.
    pub fn force_to_project_at_cell(
        &self,
        line_index: usize,
        velocity: SpatialVector
    ) -> SpatialVector {
        let lift_force = self.sectional_lift_forces_to_project[line_index];
        let drag_force = self.sectional_drag_forces_to_project[line_index];

        if self.projection_settings.realign_to_local_velocity_at_each_cell {
            let line = self.line_force_model.world_geometry.span_lines[line_index];

            let lift_direction = line
                .relative_vector()
                .raw()
                .cross(velocity)
                .normalize();

            let drag_direction = velocity.normalize();

            lift_force.length() * lift_direction + drag_force.length() * drag_direction
        } else {
            lift_force + drag_force
        }
    }

    /// Returns the force used to damp the flow along the span on the given line element, or zero if
    /// no span flow damper is used
    pub fn spanwise_damping_flow(
        &self,
        line_index: usize,
        velocity: SpatialVector
    ) -> SpatialVector {
        if let Some(spanflow_damper) = &self.spanflow_damper {
            spanflow_damper.get_sectional_force(
                self.line_force_model.chord_lengths[line_index], 
                self.line_force_model.world_geometry.span_lines[line_index], 
                velocity, 
                self.line_force_model.density
            )
        } else {
            SpatialVector::default()
        }
    }

    /// Computes the body force weights for each line element at a given point in space.
    pub fn line_segments_projection_weights_at_point(&self, point: SpatialVector) -> Vec<Float> {
        let span_lines = &self.line_force_model.world_geometry.span_lines;
        let chord_vectors = &self.line_force_model.world_geometry.chord_vectors;

        let mut projection_values = Vec::with_capacity(self.line_force_model.nr_span_lines());

        for i in 0..self.line_force_model.nr_span_lines() {
            projection_values.push(
                self.projection_settings.projection_value_at_point(
                    point,
                    chord_vectors[i].raw(),
                    &span_lines[i],
                    self.is_at_wing_ends(i)
                )
            );
        }

        projection_values
    }

    /// Whether the line element is the first and/or the last line element on its wing
    fn is_at_wing_ends(&self, line_index: usize) -> [bool; 2] {
        let wing_index = self.line_force_model.wing_index_from_global(line_index);
        let wing_range = &self.line_force_model.wing_indices[wing_index];

        [line_index == wing_range.start, line_index == wing_range.end - 1]
    }

    /// The largest value of the projection weight of a line element, which is at its control point
    pub fn peak_projection_weight(&self, line_index: usize) -> Float {
        let span_line = &self.line_force_model.world_geometry.span_lines[line_index];

        self.projection_settings.projection_value_at_point(
            span_line.ctrl_point().raw(),
            self.line_force_model.world_geometry.chord_vectors[line_index].raw(),
            span_line,
            self.is_at_wing_ends(line_index)
        )
    }

    /// The projection weight of a line element, relative to its peak value, see
    /// [`peak_projection_weight`](Self::peak_projection_weight). This is the value that is compared
    /// with the `weight_limit` in the sampling and projection settings, so that the limit does not
    /// depend on the size of the line elements.
    pub fn relative_projection_weight(&self, line_index: usize, weight: Float) -> Float {
        let peak_weight = self.peak_projection_weight(line_index);

        if peak_weight > 0.0 {
            weight / peak_weight
        } else {
            0.0
        }
    }

    /// Computes the sum of the projection weights for all line elements at a given point in space.
    pub fn summed_projection_weights_at_point(&self, point: SpatialVector) -> Float {
        self.line_segments_projection_weights_at_point(point).iter().sum()
    }

    /// Checks which line element is dominating at a given point in space, together with its own
    /// projection weight, by comparing the projection weights of each line element.
    ///
    /// Only the dominating element's own weight is returned (not the sum over all line
    /// elements), since only that element's force is ever projected at this point. Near a kink
    /// between two line elements, both may have a non-negligible weight there; using the sum
    /// would scale the dominating element's force by weight that actually belongs to its
    /// neighbor.
    pub fn dominating_line_element_and_weight_at_point(&self, point: SpatialVector) -> (usize, Float) {
        let projection_weights = self.line_segments_projection_weights_at_point(point);

        let mut max_weight = -1.0;
        let mut max_index = self.line_force_model.nr_span_lines();

        for (i, weight) in projection_weights.iter().enumerate() {
            if *weight > max_weight {
                max_weight = *weight;
                max_index = i;
            }
        }

        if max_index == self.line_force_model.nr_span_lines() {
            panic!("No dominating line element found!");
        }

        (max_index, max_weight)
    }

    /// Checks which line element is dominating at a given point in space by comparing the
    /// projection weights of each line element.
    pub fn dominating_line_element_index_at_point(&self, point: SpatialVector) -> usize {
        self.dominating_line_element_and_weight_at_point(point).0
    }
}
