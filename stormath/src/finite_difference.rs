// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Functions to perform finite difference calculations

use crate::type_aliases::Float;

/// Calculate the first order derivative on the data using first order finite difference scheme
/// 
/// # Arguments
/// * `data` - The data to calculate the derivative on. The last element in the array is the newest
///   data point, while the first is the oldest data point.
/// * `step_size` - The step size between the data points
pub fn first_derivative_first_order<T>(data: &[T; 2], step_size: Float) -> T 
where T: 
    std::ops::Mul<Float, Output = T> + 
    std::ops::Add<T, Output = T> + 
    std::ops::Sub<T, Output = T> + 
    std::ops::Div<Float, Output = T> +
    Copy
{
    (data[1] - data[0]) / step_size
}

/// Calculates the first order derivative based on the data using second order backwards finite 
/// difference scheme
/// 
/// # Arguments
/// * `data` - The data to calculate the derivative on. The last element in the array is the newest
///   data point, while the first is the oldest data point. Each point is assumed to be equally spaced
///   based on the step size
pub fn first_derivative_second_order_backward<T>(data: &[T; 3], step_size: Float) -> T 
where T: 
    std::ops::Mul<Float, Output = T> + 
    std::ops::Add<T, Output = T> + 
    std::ops::Sub<T, Output = T> + 
    std::ops::Div<Float, Output = T> +
    Copy
{
    (data[2] * 3.0 - data[1] * 4.0 + data[0]) / (2.0 * step_size)
}

/// Calculates the first order derivative at the newest data point with the second order backward
/// finite difference scheme for data points that are *not* equally spaced.
///
/// The scheme is the derivative of the second order polynomial through the three points. With
/// `h1 = t1 − t0` and `h2 = t2 − t1`:
///
/// ```text
/// f'(t2) ≈ (2 h2 + h1) / (h2 (h1 + h2)) f2 − (h1 + h2) / (h1 h2) f1 + h2 / (h1 (h1 + h2)) f0
/// ```
///
/// For equal step sizes, this is the same as [`first_derivative_second_order_backward`].
///
/// As the middle coefficient is the sum of the other two, the derivative is computed in the
/// equivalent form `c2 (f2 − f1) − c0 (f1 − f0)`, with the differences taken first. This gives
/// exactly zero for constant data, and avoids the round-off from subtracting large products of
/// nearly equal values, e.g., in single precision or with very different step sizes.
///
/// # Arguments
/// * `data` - The data to calculate the derivative on, `[f0, f1, f2]`. The last element is the
///   newest data point, while the first is the oldest data point.
/// * `step_sizes` - The step sizes between the data points, `[h1, h2]`, ordered as the data, i.e.,
///   the older step first. Both must be positive.
pub fn first_derivative_second_order_backward_non_uniform<T>(
    data: &[T; 3],
    step_sizes: [Float; 2],
) -> T
where T:
    std::ops::Mul<Float, Output = T> +
    std::ops::Add<T, Output = T> +
    std::ops::Sub<T, Output = T> +
    Copy
{
    let [h1, h2] = step_sizes;

    let coefficient_newest = (2.0 * h2 + h1) / (h2 * (h1 + h2));
    let coefficient_oldest = h2 / (h1 * (h1 + h2));

    (data[2] - data[1]) * coefficient_newest - (data[1] - data[0]) * coefficient_oldest
}

/// Calculates the double derivative based on the data using a backwards finite difference scheme.
/// 
/// Source: <https://en.wikipedia.org/wiki/Finite_difference>
/// 
/// # Arguments
/// * `data` - The data to calculate the derivative on. The last element in the array is the newest
///   data point, while the first is the oldest data point. Each point is assumed to be equally spaced
///   based on the step size
pub fn second_derivative_backward<T>(data: &[T; 3], step_size: Float) -> T 
where T: 
    std::ops::Mul<Float, Output = T> + 
    std::ops::Add<T, Output = T> + 
    std::ops::Sub<T, Output = T> + 
    std::ops::Div<Float, Output = T> +
    Copy
{
    (data[2] - data[1] * 2.0 + data[0]) / step_size.powi(2)
}

/// Calculates the spatial derivative of the data using central finite difference scheme on the 
/// interior points, and forward and backward finite difference on the end points.
pub fn derivative_spatial_arrays<T>(x_data: &[Float], y_data: &[T]) -> Vec<T> 
where T: 
    std::ops::Mul<Float, Output = T> + 
    std::ops::Add<T, Output = T> + 
    std::ops::Sub<T, Output = T> + 
    std::ops::Div<Float, Output = T> +
    std::default::Default +
    Copy
{   
    assert!(x_data.len() == y_data.len(), "The x and y data must have the same length");

    let mut result = Vec::with_capacity(x_data.len());

    for i in 0..x_data.len() {
        let (delta_x, delta_y) = if i == 0 {
            (
                x_data[1] - x_data[0], 
                y_data[1] - y_data[0]
            )
        } else if i == x_data.len() - 1 {
            (
                x_data[i] - x_data[i - 1], 
                y_data[i] - y_data[i - 1]
            )
        } else {
            (
                x_data[i + 1] - x_data[i - 1], 
                y_data[i + 1] - y_data[i - 1]
            )
        };

        if delta_x == 0.0 {
            result.push(T::default());
        } else {
            result.push(delta_y / delta_x);
        }
    }

    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn function(x: Float) -> Float {
        3.2 * x.powi(3) + 2.0 * x + 1.0
    }

    fn derivative(x: Float) -> Float {
        3.0 * 3.2 * x.powi(2) + 2.0
    }

    fn second_derivative(x: Float) -> Float {
        3.0 * 2.0 * 3.2 * x
    }

    #[test]
    fn test_derivatives() {
        // Large enough to keep the round-off error small, also with single precision
        let step_size = 0.004;
        let x0 = 0.85;

        let previous_x_values: [Float; 3] = [x0, x0 + step_size, x0 + 2.0 * step_size];

        // The backward differences approximate the derivatives at the newest data point
        let new_x_value = previous_x_values[2];
        
        let data: [Float; 3] = [
            function(previous_x_values[0]),
            function(previous_x_values[1]),
            function(previous_x_values[2]),
        ];

        let derivative_truth = derivative(new_x_value);
        let second_derivative_truth = second_derivative(new_x_value);

        let derivative_first_order = first_derivative_first_order(&[data[1], data[2]], step_size);
        let derivative_second_order = first_derivative_second_order_backward(&data, step_size);
        let second_derivative = second_derivative_backward(&data, step_size);

        dbg!(derivative_truth, derivative_first_order, derivative_second_order);
        dbg!(second_derivative_truth, second_derivative);

        let derivative_error_first_order = (derivative_truth - derivative_first_order).abs() / derivative_truth.abs();
        let derivative_error_second_order = (derivative_truth - derivative_second_order).abs() / derivative_truth.abs();
        let second_derivative_error = (second_derivative_truth - second_derivative).abs() / second_derivative_truth.abs();
        
        dbg!(derivative_error_first_order, derivative_error_second_order, second_derivative_error);

        let allowed_error = 0.01;
        assert!(derivative_error_first_order < allowed_error);
        assert!(derivative_error_second_order < allowed_error);
        assert!(second_derivative_error < allowed_error);
    }

    #[test]
    /// The non-uniform scheme is exact for second order polynomials, for any step sizes
    fn non_uniform_is_exact_for_quadratics() {
        let f = |t: Float| 1.5 - 2.0 * t + 0.7 * t * t;
        let df = |t: Float| -2.0 + 1.4 * t;

        for step_sizes in [[0.1, 0.1], [0.1, 0.03], [0.02, 0.5], [1.0, 2.0]] {
            let t2 = 0.8;
            let t1 = t2 - step_sizes[1];
            let t0 = t1 - step_sizes[0];

            let derivative = first_derivative_second_order_backward_non_uniform(
                &[f(t0), f(t1), f(t2)],
                step_sizes,
            );

            let tolerance = if cfg!(feature = "single_precision") { 1e-4 } else { 1e-12 };

            assert!(
                (derivative - df(t2)).abs() < tolerance,
                "step sizes {:?}: {} vs {}", step_sizes, derivative, df(t2)
            );
        }
    }

    #[test]
    /// Constant data gives exactly zero, also for very different step sizes and in single precision
    fn non_uniform_is_zero_for_constant_data() {
        use crate::spatial_vector::SpatialVector;

        let step_sizes = [[0.1, 0.1], [0.013, 0.007], [0.05, 0.001], [(2.0 as Float).powi(-24), 1.0]];

        for step_sizes in step_sizes {
            for value in [1.0, 10.0, 13.37, 21.3] {
                assert_eq!(first_derivative_second_order_backward_non_uniform(&[value; 3], step_sizes), 0.0);
            }

            let velocity = SpatialVector::new(13.37, -21.3, 0.7);

            assert_eq!(
                first_derivative_second_order_backward_non_uniform(&[velocity; 3], step_sizes),
                SpatialVector::default()
            );
        }
    }

    #[test]
    /// With equal step sizes, the non-uniform scheme is the uniform scheme. It also works for
    /// spatial vectors.
    fn non_uniform_with_equal_steps_is_the_uniform_scheme() {
        use crate::spatial_vector::SpatialVector;

        let data = [
            SpatialVector::new(1.0, 2.0, -0.5),
            SpatialVector::new(1.3, 1.9, -0.1),
            SpatialVector::new(1.4, 2.2, 0.6),
        ];

        let step_size = 0.05;

        let uniform = first_derivative_second_order_backward(&data, step_size);
        let non_uniform = first_derivative_second_order_backward_non_uniform(&data, [step_size, step_size]);

        let tolerance = if cfg!(feature = "single_precision") { 1e-4 } else { 1e-12 };

        assert!((uniform - non_uniform).length() < tolerance * uniform.length());
    }

    #[test]
    /// The error should be of second order: halving both step sizes reduces the error by about a
    /// factor four
    fn non_uniform_is_second_order() {
        let t2: Float = 0.85;

        let error = |scale: Float| {
            let step_sizes = [0.04 * scale, 0.1 * scale];
            let t1 = t2 - step_sizes[1];
            let t0 = t1 - step_sizes[0];

            let estimate = first_derivative_second_order_backward_non_uniform(
                &[function(t0), function(t1), function(t2)],
                step_sizes,
            );

            (estimate - derivative(t2)).abs()
        };

        let ratio = error(1.0) / error(0.5);

        assert!((ratio - 4.0).abs() < 0.3, "ratio: {}", ratio);
    }
}