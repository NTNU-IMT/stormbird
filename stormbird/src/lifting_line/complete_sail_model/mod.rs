// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The complete sail model combines a lifting line simulation with other functionality necessary
//! for modeling a sail as a *complete unit*.
//!
//! The model has a [simulation mode](crate::common_utils::simulation_mode), chosen when it is
//! built, e.g., `builder.build::<Steady>()`:
//!
//! - `CompleteSailModel<Steady>`: steady-state conditions, see the steady methods in
//!   [`steady`], e.g., [`simulate`](CompleteSailModel::simulate).
//! - `CompleteSailModel<Dynamic>`: time-domain simulations, see the dynamic methods in
//!   [`dynamic`], e.g., [`do_step`](CompleteSailModel::do_step).
//!
//! The methods that are the same in both modes are defined for any mode in this module.

/// Builder for the complete sail model
pub mod builder;
/// Settings for the complete sail model
pub mod settings;
/// The methods of the complete sail model in the steady mode
pub mod steady;
/// The methods of the complete sail model in the dynamic mode
pub mod dynamic;

use std::marker::PhantomData;

use stormath::frame::{FramePoint, FrameVector};
use crate::common_utils::frames::{Body, World};
use crate::common_utils::motion::AppliedMotion;
use crate::common_utils::simulation_mode::SimulationMode;
use crate::lifting_line::simulation::Simulation as LiftingLineSimulation;

use crate::wind::{
    environment::WindEnvironment,
    wind_condition::WindCondition
};

use crate::controller::{
    Controller,
    input::ControllerInput,
    measurements::SpanwiseMeasurement,
};
use crate::line_force_model::LineForceModel;
use crate::inflow_corrections::InflowCorrections;

use crate::common_utils::results::simulation::SimulationResult;

use builder::CompleteSailModelBuilder;
use settings::CompleteSailModelSettings;

use stormath::{
    type_aliases::Float,
    spatial_vector::SpatialVector,
};
use crate::error::Error;
use crate::line_force_model::wing_internal_state::WingInternalState;

#[derive(Debug, Clone)]
/// Collection of the necessary functionality to simulate a *complete sail system* using the lifting
/// line model. This means combining a lifting line model of the sails with a model of the wind
/// environment, optional empirical corrections of the inflow for the disturbances from the ship,
/// and an optional control system that adjust the control parameters of the sails based on the
/// wind conditions.
///
/// The parts only communicate through the velocity: the freestream that is given to the lifting
/// line simulation is the true wind from the wind environment, corrected with the inflow
/// corrections, see [`apply_inflow_corrections`](Self::apply_inflow_corrections).
///
/// The type parameter is the [simulation mode](crate::common_utils::simulation_mode): the steady
/// methods are only available for `CompleteSailModel<Steady>`, and the time-domain methods only for
/// `CompleteSailModel<Dynamic>`. See the [module documentation](self).
pub struct CompleteSailModel<M: SimulationMode> {
    /// The lifting line simulation of the sails
    pub lifting_line_simulation: LiftingLineSimulation<M>,
    /// The model of the wind environment
    pub wind_environment: WindEnvironment,
    /// Optional control system for the sails. Without a controller, the sails are operated with the
    /// local wing angles and internal states that are set directly on the model, and the controller
    /// loading has no effect.
    pub controller: Option<Controller<M>>,
    /// Optional empirical corrections of the inflow to the sails, for the disturbances from the
    /// ship. They always follow the pose of the line force model, and are applied to the freestream
    /// at all freestream points, see [`apply_inflow_corrections`](Self::apply_inflow_corrections).
    pub inflow_corrections: Option<InflowCorrections>,
    /// Settings that are specific to the complete sail model
    pub settings: CompleteSailModelSettings,
    /// Spanwise measurement used for the flow measurements when there is no controller
    default_spanwise_measurement: SpanwiseMeasurement,
    /// The simulation mode of the model
    _mode: PhantomData<M>,
}

impl<M: SimulationMode> CompleteSailModel<M> {
    /// Generate a model from an input json string
    pub fn new_from_string(setup_string: &str) -> Result<Self, Error> {
        let builder = CompleteSailModelBuilder::new_from_string(setup_string)?;

        builder.build()
    }

    /// Query the model for the number of sails
    pub fn get_number_of_sails(&self) -> usize {
        self.lifting_line_simulation.line_force_model.nr_wings()
    }

    /// Returns true if the model has a controller
    pub fn has_controller(&self) -> bool {
        self.controller.is_some()
    }

    /// Returns the spanwise measurement used to measure the flow conditions on the sails. This is
    /// the measurement of the controller, if there is one, and a default measurement otherwise.
    pub fn spanwise_measurement(&self) -> &SpanwiseMeasurement {
        match &self.controller {
            Some(controller) => &controller.spanwise_measurement,
            None => &self.default_spanwise_measurement,
        }
    }

    /// The direction that the ship moves in, in world axes, for the current pose: the horizontal
    /// part of the `thrust_direction` in the settings (body axes), i.e., the thrust direction
    /// rotated with the pose and projected onto the plane normal to the `up_direction` of the wind
    /// environment, with unit length. The ship velocity therefore follows the heading, but not the
    /// roll and the pitch.
    ///
    /// # Panics
    /// If the thrust direction is vertical in the current pose, as the ship then has no direction
    /// to move in.
    pub fn ship_direction(&self) -> FrameVector<World> {
        let thrust_direction = FrameVector::<Body>::from_raw(self.settings.thrust_direction);

        let world_thrust_direction = self.lifting_line_simulation.line_force_model.pose
            .apply_vector(thrust_direction).raw().normalize();

        let horizontal_direction = world_thrust_direction.project_on_plane(
            self.wind_environment.up_direction.normalize()
        );

        assert!(
            horizontal_direction.length() > 1e-6,
            "The thrust direction is vertical in the current pose, so the direction of the ship \
             velocity is not defined"
        );

        FrameVector::from_raw(horizontal_direction.normalize())
    }

    /// The reference frame velocity that corresponds to a ship speed: the speed along the
    /// [direction of the ship](Self::ship_direction), in world axes. This is the velocity of the
    /// frame that the pose of the ship is given relative to.
    pub fn reference_frame_velocity_from_ship_speed(&self, ship_speed: Float) -> FrameVector<World> {
        if ship_speed == 0.0 {
            return FrameVector::zero();
        }

        ship_speed * self.ship_direction()
    }

    /// The felt freestream velocity at the control points, in body axes, from the air velocity at
    /// the freestream points (world axes) and the motion
    fn felt_ctrl_points_velocity(
        line_force_model: &LineForceModel,
        freestream_velocity: &[SpatialVector],
        motion: &AppliedMotion,
    ) -> Vec<SpatialVector> {
        let nr_ctrl_points = line_force_model.nr_span_lines();

        let felt_velocity = line_force_model.felt_ctrl_points_freestream_velocity(
            FrameVector::slice_from_raw(&freestream_velocity[0..nr_ctrl_points]),
            motion,
        );

        FrameVector::slice_as_raw(&felt_velocity).to_vec()
    }

    /// Returns the true wind, i.e., the air velocity relative to the ground, in world axes, at the
    /// freestream velocity points of the lifting line simulation (see
    /// [`get_freestream_velocity_points`](LiftingLineSimulation::get_freestream_velocity_points)),
    /// from the given wind condition, without the inflow corrections. The freestream that is given
    /// to the simulation is the true wind with the inflow corrections applied, see
    /// [`apply_inflow_corrections`](Self::apply_inflow_corrections), and the `freestream_velocity`
    /// methods of each mode.
    pub fn true_wind_velocity(
        &self,
        wind_condition: &WindCondition,
        time: Float,
    ) -> Vec<SpatialVector> {
        self.true_wind_velocity_internal(wind_condition, Some(time))
    }

    /// Returns the true wind, see [`true_wind_velocity`](Self::true_wind_velocity). If the time is
    /// `None`, only the steady part of the wind condition is used, i.e., without gusts.
    pub(super) fn true_wind_velocity_internal(
        &self,
        wind_condition: &WindCondition,
        time: Option<Float>,
    ) -> Vec<SpatialVector> {
        self.lifting_line_simulation.get_freestream_velocity_points().iter()
            .map(|&point| match time {
                Some(time) => self.wind_environment.unsteady_true_wind_velocity_vector_at_location(
                    wind_condition,
                    point,
                    time
                ),
                None => self.wind_environment.steady_true_wind_velocity_vector_at_location(
                    wind_condition,
                    point,
                ),
            })
            .collect()
    }

    /// Applies the inflow corrections, if any, to the air velocity at the freestream velocity
    /// points of the lifting line simulation, in place. Does nothing without inflow corrections.
    ///
    /// The corrections follow the pose of the motion, which is the pose of the line force model in
    /// the step that the freestream is for, and act on the air velocity relative to the total linear
    /// velocity of the body in the motion, however that velocity is given (the reference frame
    /// velocity, a changing translation, or a given body velocity). The velocity from the rotation
    /// of the body is not corrected. The apparent wind direction of each sail is updated from the
    /// uncorrected velocity at the control points.
    ///
    /// # Arguments
    /// * `freestream_velocity` - the air velocity relative to the ground, in world axes, at the
    ///   points of [`get_freestream_velocity_points`](LiftingLineSimulation::get_freestream_velocity_points)
    /// * `motion` - the motion of the step that the freestream is for
    ///
    /// # Panics
    /// If there is not one velocity for each freestream point.
    pub fn apply_inflow_corrections(
        &mut self,
        freestream_velocity: &mut [SpatialVector],
        motion: &AppliedMotion,
    ) {
        let Some(inflow_corrections) = &mut self.inflow_corrections else {
            return;
        };

        let points = self.lifting_line_simulation.get_freestream_velocity_points();

        assert_eq!(
            points.len(), freestream_velocity.len(),
            "The freestream velocity must be given at each freestream velocity point"
        );

        let nr_ctrl_points = self.lifting_line_simulation.line_force_model.nr_span_lines();

        let linear_velocity = motion.pose.apply_vector(motion.body_velocity.linear);

        inflow_corrections.update(
            motion.pose,
            linear_velocity,
            FrameVector::slice_from_raw(&freestream_velocity[0..nr_ctrl_points]),
        );

        inflow_corrections.correct_velocity(
            FramePoint::slice_from_raw(&points),
            FrameVector::slice_from_raw_mut(freestream_velocity),
        );
    }

    /// Returns the flow conditions measured on each sail for the given simulation result, in the
    /// form of controller input. The measurements use the spanwise measurement of the controller,
    /// if there is one, and a default measurement otherwise, see
    /// [`spanwise_measurement`](Self::spanwise_measurement). This makes it possible to get the
    /// measured flow conditions also when there is no controller.
    pub fn flow_measurements_from_simulation_result(
        &self,
        loading: Float,
        simulation_result: &SimulationResult
    ) -> Vec<ControllerInput> {
        let use_input_velocity_for_apparent_wind_direction = self.controller.as_ref()
            .is_some_and(|controller| controller.use_input_velocity_for_apparent_wind_direction);

        ControllerInput::new_from_simulation_result(
            loading,
            &self.lifting_line_simulation.line_force_model,
            simulation_result,
            self.spanwise_measurement(),
            use_input_velocity_for_apparent_wind_direction
        )
    }

    /// Sets the local wing angles of the sails
    pub fn set_local_wing_angles(&mut self, local_wing_angles: &[Float]) {
        self.lifting_line_simulation
            .line_force_model
            .set_local_wing_angles(local_wing_angles);
    }

    /// Sets a constant internal state for each sail
    pub fn set_internal_state(&mut self, internal_state: &[Float]) {
        self.lifting_line_simulation
            .line_force_model
            .set_internal_state(internal_state);
    }

    /// Sets the internal state of a single wing, which can be constant or vary along the span.
    ///
    /// **Note**: if the controller is active, it sets a constant internal state for all wings when
    /// it updates, which overwrites the internal state set here.
    pub fn set_wing_internal_state(&mut self, wing_index: usize, internal_state: WingInternalState) {
        self.lifting_line_simulation
            .line_force_model
            .set_wing_internal_state(wing_index, internal_state);
    }
}
