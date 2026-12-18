
use fmu_from_struct::prelude::*;
use serde::{Deserialize, Serialize};
use csv::Reader;
use stormath::interpolation::linear_interpolation;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct MotionRecord {
    time: f64,
    x_position: f64,
    y_position: f64,
    z_position: f64,
    x_rotation: f64,
    y_rotation: f64,
    z_rotation: f64,
    /// Optional velocities, which are zero if they are not in the file
    #[serde(default)]
    x_velocity: f64,
    #[serde(default)]
    y_velocity: f64,
    #[serde(default)]
    z_velocity: f64,
    #[serde(default)]
    x_angular_velocity: f64,
    #[serde(default)]
    y_angular_velocity: f64,
    #[serde(default)]
    z_angular_velocity: f64,
}

#[derive(Fmu, Debug, Clone, Default)]
#[fmu_from_struct(fmi_version = 2)]
pub struct TabulatedMotion {
    #[fmu_from_struct(parameter)]
    pub motion_file_path: String,
    #[fmu_from_struct(output)]
    pub x_position: f64,
    pub y_position: f64,
    pub z_position: f64,
    pub x_rotation: f64,
    pub y_rotation: f64,
    pub z_rotation: f64,
    pub x_velocity: f64,
    pub y_velocity: f64,
    pub z_velocity: f64,
    pub x_angular_velocity: f64,
    pub y_angular_velocity: f64,
    pub z_angular_velocity: f64,

    time_data: Vec<f64>,
    x_position_data: Vec<f64>,
    y_position_data: Vec<f64>,
    z_position_data: Vec<f64>,
    x_rotation_data: Vec<f64>,
    y_rotation_data: Vec<f64>,
    z_rotation_data: Vec<f64>,
    x_velocity_data: Vec<f64>,
    y_velocity_data: Vec<f64>,
    z_velocity_data: Vec<f64>,
    x_angular_velocity_data: Vec<f64>,
    y_angular_velocity_data: Vec<f64>,
    z_angular_velocity_data: Vec<f64>,
}

impl FmuFunctions for TabulatedMotion {
    fn exit_initialization_mode(&mut self) {
        let file = std::fs::File::open(&self.motion_file_path).unwrap();
        let mut reader = Reader::from_reader(file);

        for result in reader.deserialize() {
            let record: MotionRecord = result.unwrap();
            self.time_data.push(record.time);
            self.x_position_data.push(record.x_position);
            self.y_position_data.push(record.y_position);
            self.z_position_data.push(record.z_position);
            self.x_rotation_data.push(record.x_rotation);
            self.y_rotation_data.push(record.y_rotation);
            self.z_rotation_data.push(record.z_rotation);
            self.x_velocity_data.push(record.x_velocity);
            self.y_velocity_data.push(record.y_velocity);
            self.z_velocity_data.push(record.z_velocity);
            self.x_angular_velocity_data.push(record.x_angular_velocity);
            self.y_angular_velocity_data.push(record.y_angular_velocity);
            self.z_angular_velocity_data.push(record.z_angular_velocity);
        }

        // The outputs at the start time, which the other FMUs get in their first time step
        self.set_outputs(0.0);
    }

    /// Sets the outputs at the end of the step, i.e., at the time of the next communication point,
    /// so that the outputs and the time of the importer match
    fn do_step(&mut self, current_time: f64, time_step: f64) {
        self.set_outputs(current_time + time_step);
    }
}

impl TabulatedMotion {
    /// Sets the outputs to the values in the table, interpolated at the given time
    fn set_outputs(&mut self, current_time: f64) {
        self.x_position = linear_interpolation(current_time, &self.time_data, &self.x_position_data);
        self.y_position = linear_interpolation(current_time, &self.time_data, &self.y_position_data);
        self.z_position = linear_interpolation(current_time, &self.time_data, &self.z_position_data);
        self.x_rotation = linear_interpolation(current_time, &self.time_data, &self.x_rotation_data);
        self.y_rotation = linear_interpolation(current_time, &self.time_data, &self.y_rotation_data);
        self.z_rotation = linear_interpolation(current_time, &self.time_data, &self.z_rotation_data);
        self.x_velocity = linear_interpolation(current_time, &self.time_data, &self.x_velocity_data);
        self.y_velocity = linear_interpolation(current_time, &self.time_data, &self.y_velocity_data);
        self.z_velocity = linear_interpolation(current_time, &self.time_data, &self.z_velocity_data);
        self.x_angular_velocity = linear_interpolation(current_time, &self.time_data, &self.x_angular_velocity_data);
        self.y_angular_velocity = linear_interpolation(current_time, &self.time_data, &self.y_angular_velocity_data);
        self.z_angular_velocity = linear_interpolation(current_time, &self.time_data, &self.z_angular_velocity_data);
    }
}
