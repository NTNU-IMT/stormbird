// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Moving average filters for the motion input of the FMU.

use std::f64::consts::PI;

use stormath::smoothing::moving_average::MovingAverage;
use stormath::spatial_vector::SpatialVector;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
/// The motion input of the FMU, in the units used by Stormbird, i.e., with angles in radians.
///
/// The velocities are given in the coordinate system of the input, which is either the global or
/// the body fixed coordinate system, depending on the parameters of the FMU.
pub struct MotionInput {
    pub translation: SpatialVector,
    pub rotation: SpatialVector,
    pub velocity_linear: SpatialVector,
    pub velocity_angular: SpatialVector,
}

#[derive(Debug, Default, Clone, Copy)]
/// Converts a sequence of angles, which may jump between -pi and pi, into a continuous sequence.
///
/// The change from the previous angle is wrapped to the range from -pi to pi, and added to the
/// previous continuous angle. The continuous angle can therefore be outside of the range from -pi to
/// pi, e.g., close to 3 pi / 2 for a heading that has turned past pi. This assumes that the angle
/// changes less than pi between two samples.
pub struct AngleUnwrapper {
    previous_raw: Option<f64>,
    unwrapped: f64,
}

impl AngleUnwrapper {
    /// Returns the continuous version of the given angle, in radians, and stores it as the previous
    /// angle. Angles that are not finite are returned as they are, without changing the state, so
    /// that a single invalid input does not affect later samples.
    pub fn unwrap(&mut self, angle: f64) -> f64 {
        if !angle.is_finite() {
            return angle;
        }

        self.unwrapped = match self.previous_raw {
            Some(previous_raw) => self.unwrapped + wrapped_angle(angle - previous_raw),
            None => angle,
        };

        self.previous_raw = Some(angle);

        self.unwrapped
    }
}

/// Wraps the angle to the range from -pi to pi
fn wrapped_angle(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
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
/// The rotation angles are made continuous before they are averaged, so that, e.g., headings of
/// 179 and -179 degrees give an average close to 180 degrees, rather than zero. The average of each
/// angle is computed independently, which is a good approximation of the average orientation for
/// the short windows that the filter is intended for.
pub struct InputFilters {
    translation: VectorFilter,
    rotation: VectorFilter,
    rotation_unwrappers: [AngleUnwrapper; 3],
    velocity_linear: VectorFilter,
    velocity_angular: VectorFilter,
}

impl InputFilters {
    pub fn new(window_size: usize) -> Self {
        Self {
            translation: VectorFilter::new(window_size),
            rotation: VectorFilter::new(window_size),
            rotation_unwrappers: [AngleUnwrapper::default(); 3],
            velocity_linear: VectorFilter::new(window_size),
            velocity_angular: VectorFilter::new(window_size),
        }
    }

    /// Adds a new raw input to the filters, and returns the filtered input.
    pub fn filter(&mut self, input: &MotionInput) -> MotionInput {
        let mut continuous_rotation = input.rotation;

        for (i, unwrapper) in self.rotation_unwrappers.iter_mut().enumerate() {
            continuous_rotation[i] = unwrapper.unwrap(input.rotation[i]);
        }

        MotionInput {
            translation: self.translation.filter(input.translation),
            rotation: self.rotation.filter(continuous_rotation),
            velocity_linear: self.velocity_linear.filter(input.velocity_linear),
            velocity_angular: self.velocity_angular.filter(input.velocity_angular),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angles_are_unwrapped_across_pi() {
        let mut unwrapper = AngleUnwrapper::default();

        let degrees = [170.0, 179.0, -179.0, -170.0, 179.0, 10.0];
        let expected = [170.0, 179.0, 181.0, 190.0, 179.0, 10.0];

        for (angle, expected) in degrees.iter().zip(expected) {
            let unwrapped = unwrapper.unwrap(f64::to_radians(*angle));

            assert!(
                (unwrapped - f64::to_radians(expected)).abs() < 1e-12,
                "angle: {}, unwrapped: {}, expected: {}", angle, unwrapped.to_degrees(), expected
            );
        }
    }

    #[test]
    fn non_finite_angles_do_not_change_the_state() {
        let mut unwrapper = AngleUnwrapper::default();

        unwrapper.unwrap(f64::to_radians(179.0));

        assert!(unwrapper.unwrap(f64::NAN).is_nan());

        let unwrapped = unwrapper.unwrap(f64::to_radians(-179.0));

        assert!((unwrapped - f64::to_radians(181.0)).abs() < 1e-12);
    }

    #[test]
    fn heading_average_across_pi() {
        let mut filters = InputFilters::new(2);

        let input = |heading: f64| MotionInput {
            rotation: SpatialVector::new(0.0, 0.0, heading.to_radians()),
            ..Default::default()
        };

        filters.filter(&input(179.0));

        let filtered = filters.filter(&input(-179.0));

        assert!(
            (filtered.rotation[2] - PI).abs() < 1e-12,
            "filtered heading: {}", filtered.rotation[2].to_degrees()
        );
    }

    #[test]
    fn filters_average_over_the_window() {
        let mut filters = InputFilters::new(2);

        let input = |x: f64| MotionInput {
            translation: SpatialVector::new(x, 0.0, 0.0),
            velocity_linear: SpatialVector::new(0.0, x, 0.0),
            ..Default::default()
        };

        assert_eq!(filters.filter(&input(0.0)).translation[0], 0.0);
        assert_eq!(filters.filter(&input(2.0)).translation[0], 1.0);

        let filtered = filters.filter(&input(2.0));

        assert_eq!(filtered.translation[0], 2.0);
        assert_eq!(filtered.velocity_linear[1], 2.0);
    }
}
