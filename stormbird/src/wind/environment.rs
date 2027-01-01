// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Functionality to represent the constant variables in a wind environment, and methods necessary 
//! to compute velocities in space.

use stormath::{
    type_aliases::Float,
    spatial_vector::SpatialVector,
    rotation::Quaternion,
};
use serde::{Serialize, Deserialize};
use serde_json;

use crate::error::Error;
use super::wind_condition::WindCondition;
use super::terrain::Terrain;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Structure used to represent a wind environment, meaning all settings for the wind that is 
/// assumed to be constant for a given model. Wind parameters that vary are given in 
/// [`crate::wind::wind_condition::WindCondition`]. The wind environment defines the definition of 
/// different *directions*, and can be used to generate velocity vectors for different locations, 
/// based on the input wind condition and linear velocity
pub struct WindEnvironment {
    #[serde(default="WindEnvironment::default_up_direction")]
    /// The up direction specifies which direction is considered to be up relative to the ocean or 
    /// ground. This vector is predominantly used to compute the height for any given point, which 
    /// are later used to get the true wind speed.  
    pub up_direction: SpatialVector,
    #[serde(default="WindEnvironment::default_wind_rotation_axis")]
    /// The axis that is used when rotating the wind vector based on the 
    /// wind direction. This is kept separate from the *up-direction* to allow for arbitrary 
    /// definitions of wind direction. The default is the negative z-axis, i.e., opposite of the
    /// default up direction, so that the wind direction is measured clockwise seen from above.
    pub wind_rotation_axis: SpatialVector,
    #[serde(default="WindEnvironment::default_zero_direction_vector")]
    /// The zero direction vector is the direction at which the true wind will point when the wind
    /// direction is zero. 
    pub zero_direction_vector: SpatialVector,
    #[serde(default)]
    /// The height of the water plane. Can be used to change the height that is used as input to 
    /// a model for the atmospheric boundary, for instance to allow the sails to be defined in a 
    /// different coordinate system than using the water plane as z=0.0
    pub water_plane_height: Float,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    /// **Experimental**: optional terrain under the wind, e.g., hills and mountains. With a
    /// terrain, the heights are measured from the ground, i.e., the terrain or the water plane,
    /// whichever is higher, and the horizontal part of the true wind is disturbed by the terrain.
    /// See [`crate::wind::terrain`].
    pub terrain: Option<Terrain>,
}

impl Default for WindEnvironment {
    fn default() -> Self {
        Self {
            up_direction: Self::default_up_direction(),
            wind_rotation_axis: Self::default_wind_rotation_axis(),
            zero_direction_vector: Self::default_zero_direction_vector(),
            water_plane_height: 0.0,
            terrain: None,
        }
    }
}

impl WindEnvironment {
    fn default_zero_direction_vector() -> SpatialVector {SpatialVector::from([1.0, 0.0, 0.0])}
    fn default_up_direction() -> SpatialVector {SpatialVector::from([0.0, 0.0, 1.0])}
    fn default_wind_rotation_axis() -> SpatialVector {SpatialVector::from([0.0, 0.0, -1.0])}

    /// Creates a wind environment from a JSON string
    pub fn from_json_string(json_string: &str) -> Result<Self, Error> {
        let serde_res = serde_json::from_str(json_string)?;

        Ok(serde_res)
    }

    /// Creates a wind environment from a JSON file
    pub fn from_json_file(file_path: &str) -> Result<Self, Error> {
        let json_string = std::fs::read_to_string(file_path)?;

        Self::from_json_string(&json_string)
    }
    
    #[inline(always)]
    /// Returns the height of the ground below the location, along the up direction: the water
    /// plane height, or, with a terrain, the height of the terrain or the water plane, whichever
    /// is higher.
    pub fn ground_height_at_location(&self, location: SpatialVector) -> Float {
        match &self.terrain {
            Some(terrain) => terrain
                .ground_height_at_location(location, self.up_direction)
                .max(self.water_plane_height),
            None => self.water_plane_height
        }
    }

    #[inline(always)]
    /// Returns the height from a given vector, based on the definitions on the up-direction and 
    /// water plane height given in the structure. With a terrain, the height is measured from the
    /// ground, see [`Self::ground_height_at_location`].
    pub fn height_from_location(&self, location: SpatialVector) -> Float {
        (
            location.dot(self.up_direction) - self.ground_height_at_location(location)
        ).max(0.0)
    }

    /// Returns the disturbance of the wind from the terrain at the location, for the given
    /// background wind and height above the ground. Zero without a terrain.
    fn terrain_disturbance(
        &self,
        location: SpatialVector,
        height: Float,
        background_velocity: SpatialVector
    ) -> SpatialVector {
        match &self.terrain {
            Some(terrain) => terrain.disturbance_at_location(
                location,
                self.up_direction,
                height,
                background_velocity
            ),
            None => SpatialVector::default()
        }
    }
    
    #[inline(always)]
    /// Returns the true wind direction as a vector
    pub fn true_wind_direction_vector(&self, direction_coming_from: Float) -> SpatialVector {
        Quaternion::from_axis_angle(self.wind_rotation_axis, direction_coming_from)
            .rotate_vector(self.zero_direction_vector)
    }

    /// Returns the steady part of the true wind conditions at the specified location
    pub fn steady_true_wind_velocity_at_location(
        &self,
        condition: &WindCondition,
        location: SpatialVector,
    ) -> Float {
        let height = self.height_from_location(location);

        condition.steady_true_wind_velocity_at_height(height)
    }

    /// Computes unsteady true wind that is parallel to the steady wind. 
    pub fn unsteady_parallel_true_wind_velocity_at_location(
        &self,
        condition: &WindCondition,
        location: SpatialVector,
        time: Float
    ) -> Float {
        let height = self.height_from_location(location);

        condition.unsteady_parallel_true_wind_velocity_at_height(height, time)
    }

    /// Returns the unsteady true wind vector at the location given as input. With a terrain, the
    /// parallel and perpendicular parts are disturbed by the terrain, but not the vertical gust.
    pub fn unsteady_true_wind_velocity_vector_at_location(
        &self,
        condition: &WindCondition,
        location: SpatialVector,
        time: Float
    ) -> SpatialVector {
        let height = self.height_from_location(location);

        let parallel_vel = condition.unsteady_parallel_true_wind_velocity_at_height(height, time);
        let parallel_dir = self.true_wind_direction_vector(condition.direction_coming_from);
        
        let perpendicular_vel = condition.unsteady_perpendicular_true_wind_velocity(time);
        let perpendicular_dir = self.up_direction.cross(parallel_dir);
        
        let vertical_dir = self.up_direction;
        let vertical_vel = condition.unsteady_vertical_true_wind_velocity(time);

        let horizontal_velocity = parallel_vel * parallel_dir + 
            perpendicular_vel * perpendicular_dir;

        horizontal_velocity + 
        self.terrain_disturbance(location, height, horizontal_velocity) +
        vertical_vel * vertical_dir
    }
    
    /// Returns the true wind vector at the location given as input, including the disturbance
    /// from the terrain, if any.
    pub fn steady_true_wind_velocity_vector_at_location(
        &self,
        condition: &WindCondition,
        location: SpatialVector,
    ) -> SpatialVector {
        let height = self.height_from_location(location);

        let parallel_vel = condition.steady_true_wind_velocity_at_height(height);
        let parallel_dir = self.true_wind_direction_vector(condition.direction_coming_from);

        let background_velocity = parallel_vel * parallel_dir;

        background_velocity + self.terrain_disturbance(location, height, background_velocity)
    }

    /// Returns the steady apparent wind vector at the supplied location: the steady true wind plus
    /// the `linear_velocity`.
    ///
    /// **Note on the sign**: the `linear_velocity` is the velocity that the motion of the ship
    /// *adds* to the true wind, i.e., *minus* the velocity of the ship, in world axes. This is the
    /// opposite of the linear velocity of the body in the motion of a simulation
    /// ([`RigidBodyVelocity`](stormath::frame::RigidBodyVelocity)) and the reference frame
    /// velocity, which are the actual velocity of the body, and are subtracted from the air
    /// velocity in the felt velocity. For a ship that sails with the speed `U` in the direction
    /// `d`, the `linear_velocity` is `-U d`, e.g., `(5, 0, 0)` for a ship with the velocity
    /// `(-5, 0, 0)`. The same definition is used by `linear_velocity_from_ship_velocity` in the
    /// `stormbird_setup` Python package.
    pub fn steady_apparent_wind_velocity_vector_at_location(
        &self,
        condition: &WindCondition,
        location: SpatialVector,
        linear_velocity: SpatialVector,
    ) -> SpatialVector {
        let true_wind = self.steady_true_wind_velocity_vector_at_location(
            condition, 
            location
        );
        
        true_wind + linear_velocity
    }

    /// Returns the unsteady apparent wind vector at the supplied location: the unsteady true wind
    /// plus the `linear_velocity`, which is *minus* the velocity of the ship, see
    /// [`steady_apparent_wind_velocity_vector_at_location`](WindEnvironment::steady_apparent_wind_velocity_vector_at_location).
    pub fn unsteady_apparent_wind_velocity_vector_at_location(
        &self,
        condition: &WindCondition,
        location: SpatialVector,
        linear_velocity: SpatialVector,
        time: Float
    ) -> SpatialVector {
        let true_wind = self.unsteady_true_wind_velocity_vector_at_location(
            condition, 
            location, 
            time
        );
        
        true_wind + linear_velocity
    }


    /// Computes the apparent wind direction, in the world frame, from the supplied condition and
    /// linear velocity, with the steady true wind at the given height above the water plane. The
    /// apparent wind is the true wind plus the `linear_velocity`, which is *minus* the velocity of
    /// the ship, see
    /// [`steady_apparent_wind_velocity_vector_at_location`](WindEnvironment::steady_apparent_wind_velocity_vector_at_location).
    /// The
    /// direction is measured from the `zero_direction_vector`, around the `wind_rotation_axis`,
    /// i.e., in the plane normal to the axis, so a vertical velocity does not change it. The true
    /// wind is the wind without the disturbance from a terrain.
    ///
    /// **Note**: this is the direction relative to the world axes. The
    /// [inflow corrections](crate::inflow_corrections::InflowCorrections) are looked up with a
    /// direction relative to the ship, in the body frame.
    pub fn apparent_wind_direction_from_condition_and_linear_velocity(
        &self,
        condition: &WindCondition,
        linear_velocity: SpatialVector,
        height: Float
    ) -> Float {
        let true_wind_vector = condition.steady_true_wind_velocity_at_height(height.max(0.0)) *
            self.true_wind_direction_vector(condition.direction_coming_from);
        
        let apparent_velocity_vector = true_wind_vector + linear_velocity;

        self.zero_direction_vector.signed_angle_around_axis(
            apparent_velocity_vector,
            self.wind_rotation_axis
        )
    }
}

 
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    /// Performs basic tests of the rotation logic. 
    /// 
    /// The "north wind" is assumed to be in the direction of the positive x-axis by default 
    /// (e.g., positive x axis points backwards)
    fn test_true_wind_velocity_vectors() {
        
        let wind_environment = WindEnvironment::default();
        let location = SpatialVector::new(0.0, 0.0, 10.0);

        let wind_velocity = 8.2;

        let head_wind_condition = WindCondition::new_constant(
            0.0, 
            wind_velocity
        );
        // The default wind rotation axis is opposite of the up direction, so that the wind
        // direction is measured clockwise seen from above, and a wind from starboard is positive
        let starboard_wind_condition = WindCondition::new_constant(
            Float::to_radians(90.0), 
            wind_velocity
        );

        let port_wind_condition = WindCondition::new_constant(
            Float::to_radians(-90.0), 
            wind_velocity
        );

        let tail_wind_condition = WindCondition::new_constant(
            Float::to_radians(180.0), 
            wind_velocity
        );

        let head_vector = wind_environment.steady_true_wind_velocity_vector_at_location(
            &head_wind_condition, location
        );

        let starboard_vector = wind_environment.steady_true_wind_velocity_vector_at_location(
            &starboard_wind_condition, location
        );

        let port_vector = wind_environment.steady_true_wind_velocity_vector_at_location(
            &port_wind_condition, location
        );

        let tail_vector = wind_environment.steady_true_wind_velocity_vector_at_location(
            &tail_wind_condition, location
        );

        dbg!(head_vector);
        dbg!(starboard_vector);
        dbg!(port_vector);
        dbg!(tail_vector);

        assert!(head_vector[0] > 0.0); // x-axis points backwards, so head wind should be positive in x
        assert!(tail_vector[0] < 0.0); // Opposite of above
        
        assert!(starboard_vector[1] < 0.0); // y-axis points towards right, so wind from starboard should be negative in y
        assert!(port_vector[1] > 0.0); // Opposite of above
    }

    #[test]
    /// The apparent wind direction is measured around the wind rotation axis, so a vertical linear
    /// velocity does not change it
    fn vertical_velocity_does_not_change_the_apparent_wind_direction() {
        let wind_environment = WindEnvironment::default();
        let condition = WindCondition::new_constant(Float::to_radians(30.0), 8.0);

        let horizontal = SpatialVector::new(-5.0, 1.0, 0.0);

        let direction = wind_environment.apparent_wind_direction_from_condition_and_linear_velocity(
            &condition, horizontal, 10.0
        );

        for vertical in [-3.0, 0.5, 3.0] {
            let with_vertical = wind_environment.apparent_wind_direction_from_condition_and_linear_velocity(
                &condition, horizontal + SpatialVector::new(0.0, 0.0, vertical), 10.0
            );

            assert!(
                (with_vertical - direction).abs() < 100.0 * Float::EPSILON,
                "vertical velocity {}: {} instead of {}", vertical, with_vertical, direction
            );
        }
    }

    #[test]
    /// The apparent wind helpers add the `linear_velocity` to the true wind, so with minus the
    /// velocity of the ship they give the felt freestream velocity of the lifting line model for a
    /// body that translates with that velocity, also with a crosswind
    fn apparent_wind_with_minus_the_ship_velocity_equals_the_felt_velocity() {
        use stormath::frame::FrameVector;
        use stormath::rotation::RotationType;
        use crate::common_utils::frames::{Pose, World};
        use crate::common_utils::motion::AppliedMotion;
        use crate::line_force_model::builder::LineForceModelBuilder;
        use crate::line_force_model::builder::single_wing::WingBuilder;

        let wind_environment = WindEnvironment::default();

        // Wind from starboard, i.e., a crosswind for a ship that sails in the negative x-direction
        let condition = WindCondition::new_constant(Float::to_radians(90.0), 8.0);
        let ship_velocity = SpatialVector::new(-5.0, 0.0, 0.0);

        let mut builder = LineForceModelBuilder::new(4);

        builder.add_wing(WingBuilder {
            section_points: vec![SpatialVector::new(0.0, 0.0, 5.0), SpatialVector::new(0.0, 0.0, 25.0)],
            chord_vectors: vec![SpatialVector::new(4.0, 0.0, 0.0); 2],
            ..Default::default()
        });

        let line_force_model = builder.build().unwrap();

        let mut motion = AppliedMotion::at_rest(
            Pose::identity(), RotationType::XYZ, FrameVector::zero(), line_force_model.nr_wings()
        );

        motion.body_velocity.linear = FrameVector::from_raw(ship_velocity);

        let ctrl_points: Vec<SpatialVector> = line_force_model.world_geometry.ctrl_points.iter()
            .map(|point| point.raw())
            .collect();

        let air_velocity: Vec<FrameVector<World>> = ctrl_points.iter()
            .map(|point| FrameVector::from_raw(
                wind_environment.steady_true_wind_velocity_vector_at_location(&condition, *point)
            ))
            .collect();

        let felt_velocity = line_force_model.felt_ctrl_points_freestream_velocity(
            &air_velocity, &motion
        );

        for (point, felt) in ctrl_points.iter().zip(&felt_velocity) {
            let steady = wind_environment.steady_apparent_wind_velocity_vector_at_location(
                &condition, *point, -ship_velocity
            );

            let unsteady = wind_environment.unsteady_apparent_wind_velocity_vector_at_location(
                &condition, *point, -ship_velocity, 3.0
            );

            assert!((steady - felt.raw()).length() < 1e-5, "{steady:?}, felt {felt:?}");
            assert!((unsteady - felt.raw()).length() < 1e-5, "{unsteady:?}, felt {felt:?}");

            // The crosswind gives a non-zero direction, with the ship speed in the magnitude
            assert!(steady[0] > 4.0 && steady[1].abs() > 1.0, "{steady:?}");

            let height = wind_environment.height_from_location(*point);

            let direction = wind_environment.apparent_wind_direction_from_condition_and_linear_velocity(
                &condition, -ship_velocity, height
            );

            let expected_direction = wind_environment.zero_direction_vector.signed_angle_around_axis(
                felt.raw(), wind_environment.wind_rotation_axis
            );

            assert!(
                (direction - expected_direction).abs() < 1e-5,
                "direction {direction}, expected {expected_direction}"
            );
        }
    }
}
