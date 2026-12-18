// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Moving average filters for the motion input of the FMU.

use std::collections::VecDeque;

use stormath::rotation::Quaternion;
use stormath::smoothing::moving_average::MovingAverage;
use stormath::spatial_vector::SpatialVector;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
/// The motion input of the FMU, in the units used by Stormbird, i.e., with angles in radians.
///
/// The rotation is the rotation of the ship, from the rotation input with the rotation type of the
/// active sail model. The heave is the displacement along the up direction, and the velocities are
/// in body axes.
pub struct MotionInput {
    pub rotation: Quaternion,
    pub heave: f64,
    pub velocity_linear: SpatialVector,
    pub velocity_angular: SpatialVector,
}

#[derive(Debug, Default, Clone)]
/// Moving average filter for rotations, which averages the rotations as quaternions, see
/// [`Quaternion::average`]. Unlike an average of Euler angles, this gives the expected average
/// also across ±180 degrees, e.g., for a heading, and when several angles change at the same time.
struct RotationFilter {
    window: VecDeque<Quaternion>,
    window_size: usize,
}

impl RotationFilter {
    fn new(window_size: usize) -> Self {
        Self {
            window: VecDeque::with_capacity(window_size),
            window_size,
        }
    }

    /// Adds a new rotation, and returns the average of the rotations in the window
    fn filter(&mut self, rotation: Quaternion) -> Quaternion {
        self.window.push_back(rotation);

        if self.window.len() > self.window_size {
            self.window.pop_front();
        }

        Quaternion::average(self.window.make_contiguous())
    }
}

#[derive(Debug, Default, Clone)]
/// Moving average filter for each component of a vector
struct VectorFilter {
    components: [MovingAverage; 3],
}

impl VectorFilter {
    fn new(window_size: usize) -> Self {
        Self {
            components: std::array::from_fn(|_| MovingAverage::new(window_size)),
        }
    }

    /// Adds a new value, and returns the average of the values in the window
    fn filter(&mut self, value: SpatialVector) -> SpatialVector {
        let mut average = SpatialVector::default();

        for (i, component) in self.components.iter_mut().enumerate() {
            component.add(value[i]);

            average[i] = component.get_average();
        }

        average
    }
}

#[derive(Debug, Default, Clone)]
/// Moving average filters for the motion input of the FMU.
///
/// The filters store their own history, so the input given to the filters is never changed. This
/// is important for the FMU, as the inputs of an FMU keep their value until they are set again by
/// the importer.
///
/// The rotations are averaged as quaternions, and the heave and the velocities component by
/// component. All the inputs are filtered with the same window, so that they have the same delay
/// and stay consistent with each other.
pub struct InputFilters {
    rotation: RotationFilter,
    heave: MovingAverage,
    velocity_linear: VectorFilter,
    velocity_angular: VectorFilter,
}

impl InputFilters {
    pub fn new(window_size: usize) -> Self {
        Self {
            rotation: RotationFilter::new(window_size),
            heave: MovingAverage::new(window_size),
            velocity_linear: VectorFilter::new(window_size),
            velocity_angular: VectorFilter::new(window_size),
        }
    }

    /// Adds a new raw input to the filters, and returns the filtered input.
    pub fn filter(&mut self, input: &MotionInput) -> MotionInput {
        self.heave.add(input.heave);

        MotionInput {
            rotation: self.rotation.filter(input.rotation),
            heave: self.heave.get_average(),
            velocity_linear: self.velocity_linear.filter(input.velocity_linear),
            velocity_angular: self.velocity_angular.filter(input.velocity_angular),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use stormath::rotation::RotationType;

    fn heading(degrees: f64) -> Quaternion {
        Quaternion::from_euler_angles(
            SpatialVector::new(0.0, 0.0, degrees.to_radians()), RotationType::XYZ
        )
    }

    #[test]
    fn heading_average_across_pi() {
        let mut filters = InputFilters::new(2);

        let input = |degrees: f64| MotionInput {
            rotation: heading(degrees),
            ..Default::default()
        };

        filters.filter(&input(179.0));

        let filtered = filters.filter(&input(-179.0));

        assert!(
            filtered.rotation.same_rotation(&heading(180.0), 1e-12),
            "filtered rotation: {:?}", filtered.rotation
        );
    }

    #[test]
    /// The rotation filter averages over the last rotations in the window only
    fn rotations_are_averaged_over_the_window() {
        let mut filters = InputFilters::new(2);

        let input = |degrees: f64| MotionInput {
            rotation: heading(degrees),
            ..Default::default()
        };

        assert!(filters.filter(&input(10.0)).rotation.same_rotation(&heading(10.0), 1e-12));
        assert!(filters.filter(&input(20.0)).rotation.same_rotation(&heading(15.0), 1e-12));
        assert!(filters.filter(&input(40.0)).rotation.same_rotation(&heading(30.0), 1e-12));
    }

    #[test]
    fn filters_average_over_the_window() {
        let mut filters = InputFilters::new(2);

        let input = |x: f64| MotionInput {
            heave: -x,
            velocity_linear: SpatialVector::new(x, 0.0, 0.0),
            velocity_angular: SpatialVector::new(0.0, x, 0.0),
            ..Default::default()
        };

        assert_eq!(filters.filter(&input(0.0)).velocity_linear[0], 0.0);
        assert_eq!(filters.filter(&input(2.0)).velocity_linear[0], 1.0);

        let filtered = filters.filter(&input(2.0));

        assert_eq!(filtered.velocity_linear[0], 2.0);
        assert_eq!(filtered.velocity_angular[1], 2.0);
        assert_eq!(filtered.heave, -2.0);
    }
}
