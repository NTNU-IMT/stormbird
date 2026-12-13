// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The outputs that are the same in both FMUs: forces, moments, input power and flow measurements,
//! in total and for each sail.
//!
//! The FMI variables are fields of each FMU structure, as `fmu_from_struct` needs them there. The
//! values are computed in [`FmuOutputs`], with arrays per sail, and copied into the fields with the
//! [`write_fmu_outputs`](crate::write_fmu_outputs) macro.

use stormath::spatial_vector::SpatialVector;

use stormbird::common_utils::results::simulation::SimulationResult;
use stormbird::controller::input::ControllerInput;

use crate::MAX_NR_SAILS;
use crate::inputs::output_angle;

#[derive(Debug, Default, Clone, Copy)]
/// The output values that are the same in both FMUs. Sails that are not in the model have zero
/// values.
pub struct FmuOutputs {
    /// The total force and moment on the sails
    pub force: SpatialVector,
    pub moment: SpatialVector,
    /// The force and moment on each sail
    pub sail_forces: [SpatialVector; MAX_NR_SAILS],
    pub sail_moments: [SpatialVector; MAX_NR_SAILS],
    /// The input power, in total and for each sail
    pub input_power: f64,
    pub sail_input_power: [f64; MAX_NR_SAILS],
    /// The flow measurements at each sail, with the angles in the output unit
    pub angles_of_attack: [f64; MAX_NR_SAILS],
    pub velocities: [f64; MAX_NR_SAILS],
    pub apparent_wind_directions: [f64; MAX_NR_SAILS],
    /// The current internal state of each sail, from the flow measurements
    pub internal_states: [f64; MAX_NR_SAILS],
}

impl FmuOutputs {
    /// Sets the forces, moments and input power to zero
    pub fn set_zero_forces(&mut self) {
        self.force = SpatialVector::default();
        self.moment = SpatialVector::default();
        self.sail_forces = [SpatialVector::default(); MAX_NR_SAILS];
        self.sail_moments = [SpatialVector::default(); MAX_NR_SAILS];
        self.input_power = 0.0;
        self.sail_input_power = [0.0; MAX_NR_SAILS];
    }

    /// Sets the forces, moments and input power from the result, in the frame of the result
    pub fn set_forces(&mut self, result: &SimulationResult) {
        self.set_zero_forces();

        self.force = result.integrated_forces_sum();
        self.moment = result.integrated_moments_sum();
        self.input_power = result.input_power_sum();

        for i in 0..result.nr_of_wings().min(MAX_NR_SAILS) {
            self.sail_forces[i] = result.integrated_forces[i].total;
            self.sail_moments[i] = result.integrated_moments[i].total;
            self.sail_input_power[i] = result.input_power[i];
        }
    }

    /// Sets the measured flow conditions and the current internal state for each sail. Sails
    /// without a measurement, including all sails if the slice is empty, get zero values.
    pub fn set_measurements(&mut self, flow_measurements: &[ControllerInput], angles_in_degrees: bool) {
        self.angles_of_attack = [0.0; MAX_NR_SAILS];
        self.velocities = [0.0; MAX_NR_SAILS];
        self.apparent_wind_directions = [0.0; MAX_NR_SAILS];
        self.internal_states = [0.0; MAX_NR_SAILS];

        for (i, measurement) in flow_measurements.iter().take(MAX_NR_SAILS).enumerate() {
            self.angles_of_attack[i] = output_angle(angles_in_degrees, measurement.angle_of_attack);
            self.velocities[i] = measurement.velocity;
            self.apparent_wind_directions[i] = output_angle(
                angles_in_degrees,
                measurement.apparent_wind_direction
            );
            self.internal_states[i] = measurement.current_internal_state;
        }
    }
}

#[macro_export]
#[doc(hidden)]
/// Copies the outputs of one sail into the fields of an FMU structure
macro_rules! write_sail_outputs {
    (
        $fmu:expr, $outputs:expr, $i:expr,
        $force_x:ident, $force_y:ident, $force_z:ident,
        $moment_x:ident, $moment_y:ident, $moment_z:ident,
        $input_power:ident, $angle_of_attack:ident, $velocity:ident,
        $apparent_wind_direction:ident, $internal_state:ident
    ) => {
        $fmu.$force_x = $outputs.sail_forces[$i][0];
        $fmu.$force_y = $outputs.sail_forces[$i][1];
        $fmu.$force_z = $outputs.sail_forces[$i][2];
        $fmu.$moment_x = $outputs.sail_moments[$i][0];
        $fmu.$moment_y = $outputs.sail_moments[$i][1];
        $fmu.$moment_z = $outputs.sail_moments[$i][2];
        $fmu.$input_power = $outputs.sail_input_power[$i];
        $fmu.$angle_of_attack = $outputs.angles_of_attack[$i];
        $fmu.$velocity = $outputs.velocities[$i];
        $fmu.$apparent_wind_direction = $outputs.apparent_wind_directions[$i];
        $fmu.$internal_state = $outputs.internal_states[$i];
    };
}

#[macro_export]
/// Copies an [`FmuOutputs`](crate::outputs::FmuOutputs) into the output fields of an FMU structure,
/// which must have the fields `force_x` ... `moment_z`, `force_sail_1_x` ... `moment_sail_10_z`,
/// `input_power`, `input_power_sail_1` ... `input_power_sail_10`, and the measurement fields
/// `angle_of_attack_measurement_N`, `velocity_measurement_N`,
/// `apparent_wind_direction_measurement_N` and `controller_section_models_internal_state_N`, for
/// `N` from 1 to 10.
macro_rules! write_fmu_outputs {
    ($fmu:expr, $outputs:expr) => {{
        let outputs: $crate::outputs::FmuOutputs = $outputs;

        $fmu.force_x = outputs.force[0];
        $fmu.force_y = outputs.force[1];
        $fmu.force_z = outputs.force[2];
        $fmu.moment_x = outputs.moment[0];
        $fmu.moment_y = outputs.moment[1];
        $fmu.moment_z = outputs.moment[2];
        $fmu.input_power = outputs.input_power;

        $crate::write_sail_outputs!($fmu, outputs, 0,
            force_sail_1_x, force_sail_1_y, force_sail_1_z,
            moment_sail_1_x, moment_sail_1_y, moment_sail_1_z,
            input_power_sail_1, angle_of_attack_measurement_1, velocity_measurement_1,
            apparent_wind_direction_measurement_1, controller_section_models_internal_state_1);
        $crate::write_sail_outputs!($fmu, outputs, 1,
            force_sail_2_x, force_sail_2_y, force_sail_2_z,
            moment_sail_2_x, moment_sail_2_y, moment_sail_2_z,
            input_power_sail_2, angle_of_attack_measurement_2, velocity_measurement_2,
            apparent_wind_direction_measurement_2, controller_section_models_internal_state_2);
        $crate::write_sail_outputs!($fmu, outputs, 2,
            force_sail_3_x, force_sail_3_y, force_sail_3_z,
            moment_sail_3_x, moment_sail_3_y, moment_sail_3_z,
            input_power_sail_3, angle_of_attack_measurement_3, velocity_measurement_3,
            apparent_wind_direction_measurement_3, controller_section_models_internal_state_3);
        $crate::write_sail_outputs!($fmu, outputs, 3,
            force_sail_4_x, force_sail_4_y, force_sail_4_z,
            moment_sail_4_x, moment_sail_4_y, moment_sail_4_z,
            input_power_sail_4, angle_of_attack_measurement_4, velocity_measurement_4,
            apparent_wind_direction_measurement_4, controller_section_models_internal_state_4);
        $crate::write_sail_outputs!($fmu, outputs, 4,
            force_sail_5_x, force_sail_5_y, force_sail_5_z,
            moment_sail_5_x, moment_sail_5_y, moment_sail_5_z,
            input_power_sail_5, angle_of_attack_measurement_5, velocity_measurement_5,
            apparent_wind_direction_measurement_5, controller_section_models_internal_state_5);
        $crate::write_sail_outputs!($fmu, outputs, 5,
            force_sail_6_x, force_sail_6_y, force_sail_6_z,
            moment_sail_6_x, moment_sail_6_y, moment_sail_6_z,
            input_power_sail_6, angle_of_attack_measurement_6, velocity_measurement_6,
            apparent_wind_direction_measurement_6, controller_section_models_internal_state_6);
        $crate::write_sail_outputs!($fmu, outputs, 6,
            force_sail_7_x, force_sail_7_y, force_sail_7_z,
            moment_sail_7_x, moment_sail_7_y, moment_sail_7_z,
            input_power_sail_7, angle_of_attack_measurement_7, velocity_measurement_7,
            apparent_wind_direction_measurement_7, controller_section_models_internal_state_7);
        $crate::write_sail_outputs!($fmu, outputs, 7,
            force_sail_8_x, force_sail_8_y, force_sail_8_z,
            moment_sail_8_x, moment_sail_8_y, moment_sail_8_z,
            input_power_sail_8, angle_of_attack_measurement_8, velocity_measurement_8,
            apparent_wind_direction_measurement_8, controller_section_models_internal_state_8);
        $crate::write_sail_outputs!($fmu, outputs, 8,
            force_sail_9_x, force_sail_9_y, force_sail_9_z,
            moment_sail_9_x, moment_sail_9_y, moment_sail_9_z,
            input_power_sail_9, angle_of_attack_measurement_9, velocity_measurement_9,
            apparent_wind_direction_measurement_9, controller_section_models_internal_state_9);
        $crate::write_sail_outputs!($fmu, outputs, 9,
            force_sail_10_x, force_sail_10_y, force_sail_10_z,
            moment_sail_10_x, moment_sail_10_y, moment_sail_10_z,
            input_power_sail_10, angle_of_attack_measurement_10, velocity_measurement_10,
            apparent_wind_direction_measurement_10, controller_section_models_internal_state_10);
    }};
}
