// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html) 

use crate::error::Error;
use crate::line_force_model::LineForceModel;

use serde::{Deserialize, Serialize};

use super::{Controller, DynamicState};
use super::set_points::ControllerSetPointsBuilder;
use super::measurements::SpanwiseMeasurementBuilder;
use super::input_filter::ControllerInputFilter;

use crate::common_utils::simulation_mode::SimulationMode;

use stormath::type_aliases::Float;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Builder for the controller.
///
/// The builder does not depend on the
/// [simulation mode](crate::common_utils::simulation_mode): the same settings can be built in both
/// modes, with [`build`](Self::build). Settings that are only used in the dynamic mode are stated
/// in their documentation; they are allowed, but not used, in the steady mode.
pub struct ControllerBuilder {
    /// The set points for each sail
    pub set_points: Vec<ControllerSetPointsBuilder>,
    /// How to measure the representative flow conditions on the sails
    #[serde(default)]
    pub spanwise_measurement: SpanwiseMeasurementBuilder,
    /// The number of time steps between each update of the controller. Only used in the dynamic
    /// mode.
    #[serde(default = "ControllerBuilder::default_time_steps_between_updates")]
    pub time_steps_between_updates: usize,
    /// The time when the controller starts to be used. Only used in the dynamic mode.
    #[serde(default)]
    pub start_time: Float,
    /// Optional window size for a moving average of the measured input to the controller, given as
    /// the number of inputs to average over. The filter is only used if the window size is larger
    /// than zero. A new input is added to the average each time the controller is updated, also
    /// when it does not change the output. Only used in the dynamic mode.
    #[serde(default)]
    pub moving_average_window_size: Option<usize>,
    /// If true, the input velocity is used when measuring the apparent wind direction, rather than
    /// the velocity including induced velocities
    #[serde(default)]
    pub use_input_velocity_for_apparent_wind_direction: bool,
}

impl ControllerBuilder {
    /// Default number of time steps between each update (1)
    pub fn default_time_steps_between_updates() -> usize {1}

    /// Creates a builder from a JSON string
    pub fn from_json_string(json_string: &str) -> Result<Self, Error> {
        let serde_res = serde_json::from_str(json_string)?;

        Ok(serde_res)
    }

    /// Creates a builder from a JSON file
    pub fn from_json_file(file_path: &str) -> Result<Self, Error> {
        let json_string = std::fs::read_to_string(file_path)?;
        
        Self::from_json_string(&json_string)
    }

    /// Builds the controller for the given line force model, in the given
    /// [simulation mode](crate::common_utils::simulation_mode), e.g., `build::<Steady>(..)` or
    /// `build::<Dynamic>(..)`. The settings that are only used in the dynamic mode are not part of
    /// a steady controller.
    ///
    /// # Errors
    /// If `time_steps_between_updates` is zero, if the spanwise measurement is not valid, or if
    /// the set points are not valid, see [`ControllerSetPointsBuilder::build`]. The settings are
    /// checked in both modes.
    pub fn build<M: SimulationMode>(
        &self,
        line_force_model: &LineForceModel
    ) -> Result<Controller<M>, Error> {
        if self.time_steps_between_updates == 0 {
            return Err(Error::invalid_input(
                "time_steps_between_updates in the controller must be at least one"
            ));
        }

        let dynamic_state = M::dynamic_only(|| DynamicState {
            time_steps_between_updates: self.time_steps_between_updates,
            start_time: self.start_time,
            time_step_index: 0,
            active_time_since_last_output: 0.0,
            input_filters: match self.moving_average_window_size {
                Some(window_size) if window_size > 0 => Some(
                    vec![ControllerInputFilter::new(window_size); line_force_model.nr_wings()]
                ),
                _ => None,
            },
        });

        Ok(Controller {
            set_points: self.set_points.iter()
                .map(|set_points| set_points.build::<M>())
                .collect::<Result<_, _>>()?,
            spanwise_measurement: self.spanwise_measurement.build(line_force_model)?,
            use_input_velocity_for_apparent_wind_direction: self.use_input_velocity_for_apparent_wind_direction,
            dynamic_state,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::controller::input::ControllerInput;
    use crate::common_utils::simulation_mode::{Steady, Dynamic};
    use crate::line_force_model::builder::LineForceModelBuilder;
    use crate::line_force_model::builder::single_wing::WingBuilder;
    use crate::section_models::SectionModel;
    use crate::section_models::foil::Foil;
    use crate::test_utils::tolerance;

    use stormath::spatial_vector::SpatialVector;

    fn single_wing_model() -> LineForceModel {
        let chord_vector = SpatialVector::from([5.0, 0.0, 0.0]);

        let mut builder = LineForceModelBuilder::new(5);

        builder.add_wing(WingBuilder {
            section_points: vec![
                SpatialVector::from([0.0, 0.0, 0.0]),
                SpatialVector::from([0.0, 0.0, 30.0]),
            ],
            chord_vectors: vec![chord_vector, chord_vector],
            section_model: SectionModel::SingleElementFoil(Foil::default()),
            ..Default::default()
        });

        builder.build().unwrap()
    }

    fn controller_builder(moving_average_window_size: Option<usize>) -> ControllerBuilder {
        ControllerBuilder {
            set_points: vec![ControllerSetPointsBuilder {
                apparent_wind_directions_data: vec![-1.0, 1.0],
                angle_of_attack_data: Some(vec![0.0, 0.0]),
                use_effective_angle_of_attack: true,
                ..Default::default()
            }],
            spanwise_measurement: SpanwiseMeasurementBuilder::default(),
            time_steps_between_updates: 1,
            start_time: 0.0,
            moving_average_window_size,
            use_input_velocity_for_apparent_wind_direction: false,
        }
    }

    fn input(angle_of_attack: Float) -> ControllerInput {
        ControllerInput {
            angle_of_attack,
            velocity: 10.0,
            ..Default::default()
        }
    }

    #[test]
    fn zero_time_steps_between_updates_gives_an_error() {
        let model = single_wing_model();

        let builder = ControllerBuilder {
            time_steps_between_updates: 0,
            ..controller_builder(None)
        };

        assert!(matches!(builder.build::<Dynamic>(&model), Err(Error::InvalidInput(_))));
        assert!(matches!(builder.build::<Steady>(&model), Err(Error::InvalidInput(_))));
    }

    #[test]
    fn input_filters_are_only_used_with_a_positive_window_size() {
        let model = single_wing_model();

        let input_filters = |window_size| controller_builder(window_size)
            .build::<Dynamic>(&model).unwrap().dynamic_state.input_filters;

        assert!(input_filters(None).is_none());
        assert!(input_filters(Some(0)).is_none());

        let filters = input_filters(Some(3));

        assert_eq!(filters.map(|f| f.len()), Some(model.nr_wings()));
    }

    #[test]
    fn controller_uses_the_filtered_input() {
        let model = single_wing_model();
        let time_step = 0.1;

        // With a zero angle of attack set point, the effective angle of attack controller changes
        // the local wing angle by the measured angle of attack.
        let mut unfiltered = controller_builder(None).build::<Dynamic>(&model).unwrap();
        let mut filtered = controller_builder(Some(2)).build::<Dynamic>(&model).unwrap();

        for controller in [&mut unfiltered, &mut filtered] {
            controller.update(0.0, time_step, &[input(0.1)], &model);
        }

        let output_unfiltered = unfiltered.update(time_step, time_step, &[input(0.3)], &model).unwrap();
        let output_filtered = filtered.update(time_step, time_step, &[input(0.3)], &model).unwrap();

        let tol = tolerance(1e-12, 1e-6);

        assert!((output_unfiltered.local_wing_angles[0] - 0.3).abs() < tol);
        assert!((output_filtered.local_wing_angles[0] - 0.2).abs() < tol);
    }

    #[test]
    /// The output is only changed every `time_steps_between_updates` time step, so the change rate
    /// is limited over the time since the last update, and not a single time step
    fn rate_limit_uses_the_time_since_the_last_update() {
        let model = single_wing_model();
        let time_step = 0.1;
        let max_change_rate = 0.1;
        let nr_steps_between_updates = 10;

        let builder = ControllerBuilder {
            set_points: vec![ControllerSetPointsBuilder {
                max_local_wing_angle_change_rate: Some(max_change_rate),
                ..controller_builder(None).set_points[0].clone()
            }],
            time_steps_between_updates: nr_steps_between_updates,
            ..controller_builder(None)
        };

        let mut controller = builder.build::<Dynamic>(&model).unwrap();

        // A large angle of attack, so that the wing angle is always limited by the change rate
        let mut current_local_wing_angle = 0.0;
        let nr_time_steps = 10 * nr_steps_between_updates;

        for i in 0..nr_time_steps {
            let time = i as Float * time_step;

            let controller_input = ControllerInput {
                current_local_wing_angle,
                ..input(2.0)
            };

            if let Some(output) = controller.update(time, time_step, &[controller_input], &model) {
                current_local_wing_angle = output.local_wing_angles[0];
            }
        }

        // The first update, at t = 0, uses a single time step. The last update is at t = 9.0
        let last_update_time = (nr_time_steps - nr_steps_between_updates) as Float * time_step;
        let expected = max_change_rate * (time_step + last_update_time);

        assert!(
            (current_local_wing_angle - expected).abs() < tolerance(1e-9, 1e-5),
            "Local wing angle: {}, expected: {}", current_local_wing_angle, expected
        );
    }

    const MAX_CHANGE_RATE: Float = 0.2;

    /// A controller with a rate limit on both outputs, and a target that is always far away, so
    /// that every change is limited by the rate
    fn rate_limited_controller(time_steps_between_updates: usize, start_time: Float) -> Controller<Dynamic> {
        ControllerBuilder {
            set_points: vec![ControllerSetPointsBuilder {
                max_local_wing_angle_change_rate: Some(MAX_CHANGE_RATE),
                internal_state_data: Some(vec![1000.0, 1000.0]),
                wing_internal_state_max_change_rate: Some(MAX_CHANGE_RATE),
                ..controller_builder(None).set_points[0].clone()
            }],
            time_steps_between_updates,
            start_time,
            ..controller_builder(None)
        }.build::<Dynamic>(&single_wing_model()).unwrap()
    }

    /// Calls the controller with the given time and time step of each call, and returns, for each
    /// output, the change of the local wing angle and of the internal state
    fn rate_limited_changes(controller: &mut Controller<Dynamic>, calls: &[(Float, Float)]) -> Vec<(Float, Float)> {
        let model = single_wing_model();

        let mut current_local_wing_angle = 0.0;
        let mut current_internal_state = 0.0;

        let mut changes = Vec::new();

        for (time, time_step) in calls {
            let controller_input = ControllerInput {
                current_local_wing_angle,
                current_internal_state,
                loading: 1.0,
                ..input(2.0)
            };

            if let Some(output) = controller.update(*time, *time_step, &[controller_input], &model) {
                changes.push((
                    output.local_wing_angles[0] - current_local_wing_angle,
                    output.internal_states[0] - current_internal_state,
                ));

                current_local_wing_angle = output.local_wing_angles[0];
                current_internal_state = output.internal_states[0];
            }
        }

        changes
    }

    fn assert_changes(changes: &[(Float, Float)], expected_times: &[Float]) {
        assert_eq!(changes.len(), expected_times.len());

        for (i, (change, time)) in changes.iter().zip(expected_times).enumerate() {
            let expected = MAX_CHANGE_RATE * time;

            assert!(
                (change.0 - expected).abs() < tolerance(1e-12, 1e-6) &&
                (change.1 - expected).abs() < tolerance(1e-12, 1e-6),
                "Output {}: changes {:?}, expected {}", i, change, expected
            );
        }
    }

    #[test]
    /// An update after a time step passes the length of the next step, where the output is first
    /// used, so the change rate is limited over that step, also when the time step changes
    fn rate_limit_with_the_time_step_where_the_output_is_used() {
        let mut controller = rate_limited_controller(1, 0.0);

        // Communication steps of 1, 0.01 and 0.01 s, with the update at the start of each step
        let changes = rate_limited_changes(&mut controller, &[(0.0, 1.0), (1.0, 0.01), (1.01, 0.01)]);

        assert_changes(&changes, &[1.0, 0.01, 0.01]);

        // Increasing steps
        let mut controller = rate_limited_controller(1, 0.0);

        let changes = rate_limited_changes(&mut controller, &[(0.0, 0.01), (0.01, 0.5), (0.51, 2.0)]);

        assert_changes(&changes, &[0.01, 0.5, 2.0]);
    }

    #[test]
    /// An update before a time step passes the length of the step that ends at the time of the
    /// call, so the change rate is limited over the time since the last update, as before
    fn rate_limit_with_the_time_step_that_ends_at_the_update() {
        let mut controller = rate_limited_controller(1, 0.0);

        let changes = rate_limited_changes(
            &mut controller, &[(0.0, 0.5), (0.5, 0.5), (0.6, 0.1), (1.6, 1.0)]
        );

        assert_changes(&changes, &[0.5, 0.5, 0.1, 1.0]);
    }

    #[test]
    /// With several time steps between the updates, the output is held, and the change rate is
    /// limited over the sum of the time steps since the last output
    fn rate_limit_over_the_held_time_steps() {
        let mut controller = rate_limited_controller(2, 0.0);

        let time_steps = [0.1, 0.2, 0.3, 0.4, 0.5];

        let mut time = 0.0;

        let calls: Vec<(Float, Float)> = time_steps.iter().map(|time_step| {
            let call = (time, *time_step);

            time += time_step;

            call
        }).collect();

        let changes = rate_limited_changes(&mut controller, &calls);

        // Outputs at the calls 0, 2 and 4
        assert_changes(&changes, &[0.1, 0.2 + 0.3, 0.4 + 0.5]);
    }

    #[test]
    /// The output is held before the start time, and the time is not counted in the rate limit,
    /// so the first change after the start time is limited to a single time step
    fn rate_limit_after_the_start_time() {
        let time_step = 0.1;
        let start_time = 5.0;

        let mut controller = rate_limited_controller(1, start_time);

        let calls: Vec<(Float, Float)> = (0..60)
            .map(|i| (i as Float * time_step, time_step))
            .collect();

        let changes = rate_limited_changes(&mut controller, &calls);

        // The first call, and then every call from the start time, all limited to a single step.
        // The exact number of calls before the start time depends on the rounding of the times.
        assert!(changes.len() >= 10 && changes.len() <= 11, "number of outputs: {}", changes.len());

        assert_changes(&changes, &vec![time_step; changes.len()]);
    }

    #[test]
    /// A steady controller only contains the settings that it uses: the time-domain settings and
    /// state, and the change rate limits, are not part of it
    fn steady_controller_has_no_dynamic_state() {
        use crate::common_utils::simulation_mode::NotUsed;

        let model = single_wing_model();

        let builder = ControllerBuilder {
            set_points: vec![ControllerSetPointsBuilder {
                max_local_wing_angle_change_rate: Some(0.1),
                wing_internal_state_max_change_rate: Some(0.1),
                ..controller_builder(None).set_points[0].clone()
            }],
            ..controller_builder(Some(3))
        };

        let steady = builder.build::<Steady>(&model).unwrap();

        let _: NotUsed = steady.dynamic_state;
        let _: NotUsed = steady.set_points[0].rate_limits;

        let dynamic = builder.build::<Dynamic>(&model).unwrap();

        assert_eq!(dynamic.set_points[0].rate_limits.max_local_wing_angle, Some(0.1));
        assert!(dynamic.dynamic_state.input_filters.is_some());
    }

    #[test]
    /// Without rate limits and input filters, the first update of a dynamic controller gives the
    /// same output as a steady controller
    fn steady_output_is_the_first_dynamic_update_without_limits() {
        let model = single_wing_model();
        let builder = controller_builder(None);

        let steady = builder.build::<Steady>(&model).unwrap();
        let mut dynamic = builder.build::<Dynamic>(&model).unwrap();

        let inputs = [ControllerInput { current_local_wing_angle: 0.2, ..input(0.3) }];

        let steady_output = steady.output(&inputs, &model);
        let dynamic_output = dynamic.update(0.0, 0.1, &inputs, &model).unwrap();

        assert_eq!(steady_output.local_wing_angles, dynamic_output.local_wing_angles);
        assert_eq!(steady_output.internal_states, dynamic_output.internal_states);
        assert_eq!(steady.get_local_wing_angles(&inputs, &model), steady_output.local_wing_angles);
    }
}
