// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Empirical corrections of a velocity field, to account for disturbances in the flow, such as
//! the disturbances from the deck or the superstructure of a ship.
//!
//! The corrections consist of two variables for each sail: a factor that scales the velocity, and
//! an angle that rotates it around the up direction. The values must come from some external
//! source. Typically, they are either set from an analysis of the velocity field over a ship
//! without any sails present, or tuned from force measurements of sails on a real ship.
//!
//! The values are tabulated for each sail as functions of the height and the apparent wind
//! direction, and are extended to any point in space with a [weight](weight::wendland_weight) that
//! is one at the span line of the sail, and goes smoothly to exactly zero at the distance `width`
//! from it. The corrected velocity is therefore the same as the tabulated correction at the
//! control points of the sails, as long as the other sails are at least the width away, and goes
//! smoothly to the uncorrected velocity away from them, e.g., in the wake.
//!
//! # Frame and motion
//!
//! The corrections describe the disturbance from the ship, so they are defined in a frame that
//! follows the ship, called the *frame of the corrections* (the [`Body`] frame type), with a pose
//! that is set with [`set_pose`](InflowCorrections::set_pose). In the complete sail model, it is
//! always the pose of the line force model. The heights, the axis of the angle corrections and the
//! apparent wind direction are measured in this frame.
//!
//! The disturbance is caused by the flow relative to the ship, so the corrections act on the air
//! velocity relative to the **linear** motion of the ship: the air velocity minus the linear
//! velocity of the origin of the frame, relative to the ground, set with
//! [`set_linear_velocity`](InflowCorrections::set_linear_velocity). The velocity from the rotation
//! of the ship is not corrected. With the pose `x_W = R x + t` and the linear velocity `V` (world
//! axes):
//!
//! ```text
//! u_corrected(x_W) = V + R C(x) Rᵀ (u_air(x_W) − V)
//! C(x)             = m(x) Rot(up, α(x))
//! m(x)             = 1 + Σ_k w_k(x) (m_k(h(x), θ_k) − 1)
//! α(x)             = Σ_k w_k(x) α_k(h(x), θ_k)
//! ```
//!
//! where `x = Rᵀ(x_W − t)` is the point in the frame of the corrections, `h(x)` its height along
//! the up direction, `w_k(x)` the weight of sail `k` from the distance to its span lines, and
//! `m_k` and `α_k` the tabulated values of sail `k`, interpolated linearly in height and in the
//! apparent wind direction `θ_k` of the sail.
//!
//! # Apparent wind direction
//!
//! The apparent wind direction `θ_k` of each sail is measured from the `reference_direction`,
//! around the `rotation_axis`, on the air velocity relative to the linear motion, in the frame of
//! the corrections. It is interpolated linearly in height from the uncorrected air velocity at the
//! control points of the sail to the `apparent_wind_reference_height` (outside the heights of the
//! control points, the closest control point is used), and updated with
//! [`update_apparent_wind_directions`](InflowCorrections::update_apparent_wind_directions).
//!
//! # Usage
//!
//! For each evaluation of the velocity field, e.g., each time step:
//!
//! 1. set the pose and the linear velocity of the ship, for the time of the velocity field,
//! 2. update the apparent wind directions from the air velocity at the control points,
//! 3. correct the air velocity at the points of the field.
//!
//! [`update`](InflowCorrections::update) does the first two steps in one call.

/// The input to the inflow corrections
pub mod builder;
/// The tabulated values for a single apparent wind direction
pub mod tables;
/// The spatial weight of the corrections of a sail
pub mod weight;

#[cfg(test)]
mod tests;

use stormath::type_aliases::Float;
use stormath::spatial_vector::SpatialVector;
use stormath::frame::{FramePoint, FrameVector, RigidTransform};
use stormath::interpolation::{linear_interpolation, binary_search};
use stormath::rotation::Quaternion;

use crate::common_utils::frames::{Body, World, Pose};

use tables::InflowCorrectionsSingleDirection;
use weight::wendland_weight;

pub use builder::InflowCorrectionsBuilder;

#[derive(Debug, Clone, Copy, PartialEq)]
/// The two tabulated apparent wind directions that a direction is interpolated between, and the
/// fraction of the way from the lower to the upper one
struct DirectionBracket {
    lower: usize,
    upper: usize,
    fraction: Float,
}

#[derive(Debug, Clone)]
/// Empirical corrections of a velocity field around a set of sails. See the
/// [module documentation](self). Built with an [`InflowCorrectionsBuilder`].
pub struct InflowCorrections {
    /// The apparent wind directions where corrections are given, in increasing order
    pub apparent_wind_directions: Vec<Float>,
    /// The corrections for each apparent wind direction
    pub corrections: Vec<InflowCorrectionsSingleDirection>,
    /// The width of the region around each sail where the corrections are applied, in meters,
    /// i.e., the distance from the span lines where the weight becomes zero
    pub width: Float,
    /// The direction, in the frame of the corrections, where the apparent wind direction is zero
    pub reference_direction: SpatialVector,
    /// The axis, in the frame of the corrections, that the apparent wind direction is measured
    /// around. The opposite direction is the up direction of the corrections.
    pub rotation_axis: SpatialVector,
    /// The height, along the up direction, where the apparent wind direction of each sail is
    /// measured
    pub apparent_wind_reference_height: Float,
    /// The start and end point of each span line of each sail, in the frame of the corrections
    pub wing_span_lines: Vec<Vec<[SpatialVector; 2]>>,
    /// The pose of the frame of the corrections, i.e., the transform to the world frame
    pose: Pose,
    /// The linear velocity of the origin of the frame of the corrections, relative to the ground,
    /// in world axes
    linear_velocity: FrameVector<World>,
    /// The current apparent wind direction of each sail
    wing_apparent_wind_directions: Vec<Float>,
    /// The interpolation of the current apparent wind direction of each sail between the tabulated
    /// directions
    wing_direction_brackets: Vec<DirectionBracket>,
}

impl InflowCorrections {
    /// The number of sails
    pub fn nr_wings(&self) -> usize {
        self.wing_span_lines.len()
    }

    /// The total number of control points, i.e., span lines, of all sails
    pub fn nr_ctrl_points(&self) -> usize {
        self.wing_span_lines.iter().map(|lines| lines.len()).sum()
    }

    /// The control points of all sails, in the frame of the corrections, i.e., the mid points of
    /// the span lines, in the order of the sails
    pub fn ctrl_points(&self) -> Vec<FramePoint<Body>> {
        self.wing_span_lines.iter()
            .flatten()
            .map(|[start, end]| FramePoint::from_raw(0.5 * (*start + *end)))
            .collect()
    }

    /// The up direction of the corrections, in the frame of the corrections, i.e., the opposite of
    /// the rotation axis, with unit length
    pub fn up_direction(&self) -> SpatialVector {
        -self.rotation_axis.normalize()
    }

    /// The current pose of the frame of the corrections
    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Sets the pose of the frame of the corrections, i.e., the transform from the frame of the
    /// corrections to the world frame. In the complete sail model, this is the pose of the line
    /// force model.
    pub fn set_pose(&mut self, pose: Pose) {
        self.pose = pose;
    }

    /// The current linear velocity of the origin of the frame of the corrections, relative to the
    /// ground, in world axes
    pub fn linear_velocity(&self) -> FrameVector<World> {
        self.linear_velocity
    }

    /// Sets the linear velocity of the origin of the frame of the corrections, i.e., the total
    /// linear velocity of the ship, relative to the ground, in world axes. The corrections act on
    /// the air velocity minus this velocity.
    pub fn set_linear_velocity(&mut self, linear_velocity: FrameVector<World>) {
        self.linear_velocity = linear_velocity;
    }

    /// The current apparent wind direction of each sail, see
    /// [`update_apparent_wind_directions`](Self::update_apparent_wind_directions)
    pub fn wing_apparent_wind_directions(&self) -> &[Float] {
        &self.wing_apparent_wind_directions
    }

    /// The apparent wind direction of a velocity in the frame of the corrections, measured from the
    /// reference direction around the rotation axis. Both are projected onto the plane normal to
    /// the axis, so the velocity along the axis, e.g., from heel, pitch, heave or vertical gusts,
    /// does not change the direction.
    pub fn apparent_wind_direction(&self, velocity: SpatialVector) -> Float {
        self.reference_direction.signed_angle_around_axis(velocity, self.rotation_axis)
    }

    /// Sets the pose and the linear velocity, and updates the apparent wind directions from the
    /// air velocity at the control points, in one call.
    ///
    /// # Arguments
    /// * `pose` - see [`set_pose`](Self::set_pose)
    /// * `linear_velocity` - see [`set_linear_velocity`](Self::set_linear_velocity)
    /// * `ctrl_points_air_velocity` - see
    ///   [`update_apparent_wind_directions`](Self::update_apparent_wind_directions)
    pub fn update(
        &mut self,
        pose: Pose,
        linear_velocity: FrameVector<World>,
        ctrl_points_air_velocity: &[FrameVector<World>],
    ) {
        self.set_pose(pose);
        self.set_linear_velocity(linear_velocity);
        self.update_apparent_wind_directions(ctrl_points_air_velocity);
    }

    /// Updates the apparent wind direction of each sail from the uncorrected air velocity at the
    /// control points, with the current pose and linear velocity. See the
    /// [module documentation](self#apparent-wind-direction).
    ///
    /// # Arguments
    /// * `ctrl_points_air_velocity` - the air velocity relative to the ground at the control points
    ///   (see [`ctrl_points`](Self::ctrl_points)), in world axes
    ///
    /// # Panics
    /// If there is not one velocity for each control point.
    pub fn update_apparent_wind_directions(&mut self, ctrl_points_air_velocity: &[FrameVector<World>]) {
        assert_eq!(
            ctrl_points_air_velocity.len(), self.nr_ctrl_points(),
            "The inflow corrections need one velocity for each control point"
        );

        let to_local = self.pose.inverse();
        let up_direction = self.up_direction();

        let mut start = 0;

        let mut directions = Vec::with_capacity(self.nr_wings());

        for lines in &self.wing_span_lines {
            let mut points: Vec<(Float, SpatialVector)> = lines.iter()
                .zip(&ctrl_points_air_velocity[start..start + lines.len()])
                .map(|([line_start, line_end], air_velocity)| {
                    let height = (0.5 * (*line_start + *line_end)).dot(up_direction);

                    let relative_velocity = to_local
                        .apply_vector(*air_velocity - self.linear_velocity)
                        .raw();

                    (height, relative_velocity)
                })
                .collect();

            start += lines.len();

            points.sort_by(|a, b| a.0.total_cmp(&b.0));

            let heights: Vec<Float> = points.iter().map(|point| point.0).collect();
            let velocity: Vec<SpatialVector> = points.iter().map(|point| point.1).collect();

            let reference_velocity = linear_interpolation(
                self.apparent_wind_reference_height, &heights, &velocity
            );

            directions.push(self.apparent_wind_direction(reference_velocity));
        }

        self.wing_apparent_wind_directions = directions;

        self.update_direction_brackets();
    }

    /// Sets the apparent wind direction of each sail directly, e.g., from a measurement, instead of
    /// from the velocity at the control points
    ///
    /// # Panics
    /// If there is not one direction for each sail.
    pub fn set_wing_apparent_wind_directions(&mut self, directions: &[Float]) {
        assert_eq!(
            directions.len(), self.nr_wings(),
            "The inflow corrections need one apparent wind direction for each sail"
        );

        self.wing_apparent_wind_directions = directions.to_vec();

        self.update_direction_brackets();
    }

    /// Computes the interpolation of the current apparent wind directions between the tabulated
    /// directions. Outside the tabulated directions, the closest one is used.
    fn update_direction_brackets(&mut self) {
        let directions = &self.apparent_wind_directions;
        let last = directions.len() - 1;

        self.wing_direction_brackets = self.wing_apparent_wind_directions.iter()
            .map(|&direction| {
                if direction <= directions[0] {
                    DirectionBracket { lower: 0, upper: 0, fraction: 0.0 }
                } else if direction >= directions[last] {
                    DirectionBracket { lower: last, upper: last, fraction: 0.0 }
                } else {
                    let lower = binary_search(direction, directions).min(last - 1);
                    let upper = lower + 1;

                    let fraction = (direction - directions[lower]) /
                        (directions[upper] - directions[lower]);

                    DirectionBracket { lower, upper, fraction }
                }
            })
            .collect();
    }

    /// The tabulated magnitude factor and angle of a single sail at the given height, for the
    /// current apparent wind direction of the sail. The values are interpolated linearly in height
    /// and in the direction.
    pub fn wing_values(&self, wing_index: usize, height: Float) -> (Float, Float) {
        let bracket = self.wing_direction_brackets[wing_index];

        let (magnitude_lower, angle_lower) = self.corrections[bracket.lower].values(wing_index, height);

        if bracket.upper == bracket.lower {
            return (magnitude_lower, angle_lower);
        }

        let (magnitude_upper, angle_upper) = self.corrections[bracket.upper].values(wing_index, height);

        let s = bracket.fraction;

        (
            magnitude_lower + s * (magnitude_upper - magnitude_lower),
            angle_lower + s * (angle_upper - angle_lower),
        )
    }

    /// The weight of the corrections of each sail at a point in the frame of the corrections
    pub fn wing_weights(&self, point: FramePoint<Body>) -> Vec<Float> {
        self.wing_span_lines.iter()
            .map(|lines| {
                let distance = lines.iter()
                    .map(|[start, end]| distance_to_segment(point.raw(), *start, *end))
                    .fold(Float::INFINITY, Float::min);

                wendland_weight(distance, self.width)
            })
            .collect()
    }

    /// The magnitude factor and the angle of the correction at a point in the frame of the
    /// corrections, i.e., `m(x)` and `α(x)` in the [module documentation](self)
    pub fn local_correction(&self, point: FramePoint<Body>) -> (Float, Float) {
        let height = point.raw().dot(self.up_direction());

        let mut magnitude = 1.0;
        let mut angle = 0.0;

        for (wing_index, weight) in self.wing_weights(point).into_iter().enumerate() {
            if weight == 0.0 {
                continue;
            }

            let (wing_magnitude, wing_angle) = self.wing_values(wing_index, height);

            magnitude += weight * (wing_magnitude - 1.0);
            angle += weight * wing_angle;
        }

        (magnitude, angle)
    }

    /// The magnitude factor and the angle of the correction at a point in the world frame, with the
    /// current pose
    pub fn correction_at(&self, point: FramePoint<World>) -> (Float, Float) {
        self.local_correction(self.pose.inverse().apply_point(point))
    }

    /// The corrected air velocity at a single point, see [`correct_velocity`](Self::correct_velocity)
    pub fn corrected_velocity(
        &self,
        point: FramePoint<World>,
        air_velocity: FrameVector<World>,
    ) -> FrameVector<World> {
        self.corrected_velocity_with_inverse(&self.pose.inverse(), point, air_velocity)
    }

    /// Corrects the air velocity at a set of points, in place, with the current pose, linear
    /// velocity and apparent wind directions.
    ///
    /// # Arguments
    /// * `points` - the points, in the world frame
    /// * `air_velocity` - the air velocity relative to the ground at the points, in world axes
    ///
    /// # Panics
    /// If there is not one velocity for each point.
    pub fn correct_velocity(&self, points: &[FramePoint<World>], air_velocity: &mut [FrameVector<World>]) {
        assert_eq!(
            points.len(), air_velocity.len(),
            "The inflow corrections need one velocity for each point"
        );

        let to_local = self.pose.inverse();

        for (point, velocity) in points.iter().zip(air_velocity.iter_mut()) {
            *velocity = self.corrected_velocity_with_inverse(&to_local, *point, *velocity);
        }
    }

    /// The corrected velocity at a point, with the inverse of the pose given
    fn corrected_velocity_with_inverse(
        &self,
        to_local: &RigidTransform<World, Body>,
        point: FramePoint<World>,
        air_velocity: FrameVector<World>,
    ) -> FrameVector<World> {
        let (magnitude, angle) = self.local_correction(to_local.apply_point(point));

        if magnitude == 1.0 && angle == 0.0 {
            return air_velocity;
        }

        let relative_velocity = to_local.apply_vector(air_velocity - self.linear_velocity).raw();

        let corrected = magnitude *
            Quaternion::from_axis_angle(self.up_direction(), angle).rotate_vector(relative_velocity);

        self.linear_velocity + self.pose.apply_vector(FrameVector::from_raw(corrected))
    }
}

/// The distance from a point to the line segment between two points
fn distance_to_segment(point: SpatialVector, start: SpatialVector, end: SpatialVector) -> Float {
    let segment = end - start;
    let length_squared = segment.length_squared();

    let fraction = if length_squared > 0.0 {
        ((point - start).dot(segment) / length_squared).clamp(0.0, 1.0)
    } else {
        0.0
    };

    (point - (start + fraction * segment)).length()
}
