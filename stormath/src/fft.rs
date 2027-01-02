// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Fast Fourier transforms, in one and two dimensions.
//!
//! The implementation is a simple iterative radix-2 Cooley–Tukey algorithm, so the length of the
//! data must be a power of two. Shorter data can be padded, e.g., to
//! [`usize::next_power_of_two`].
//!
//! The conventions are the same as in, e.g., numpy: the forward transform is
//!
//! `X_k = Σ_n x_n e^{-2πi kn/N}`
//!
//! without scaling, and the inverse transform is
//!
//! `x_n = (1/N) Σ_k X_k e^{+2πi kn/N}`
//!
//! so that the inverse of the forward transform gives the original data. The frequency of each
//! index is given by [`frequencies`].

use crate::type_aliases::Float;
use crate::consts::TAU;
use crate::complex::Complex;
use crate::error::Error;

/// Computes the forward discrete Fourier transform of the data, in place.
///
/// Returns an error if the length of the data is not a power of two. Empty data is not a power
/// of two.
pub fn fft(data: &mut [Complex]) -> Result<(), Error> {
    transform(data, false)
}

/// Computes the inverse discrete Fourier transform of the data, in place, including the scaling
/// with `1/N`.
///
/// Returns an error if the length of the data is not a power of two.
pub fn ifft(data: &mut [Complex]) -> Result<(), Error> {
    transform(data, true)?;

    let scale = 1.0 / data.len() as Float;

    for value in data.iter_mut() {
        *value *= scale;
    }

    Ok(())
}

/// Computes the forward two-dimensional Fourier transform, in place, of data stored in row-major
/// order, i.e., with the value of row `j` and column `i` at index `j * nr_columns + i`.
///
/// Returns an error if the number of rows or columns is not a power of two, or if the length of
/// the data is not `nr_rows * nr_columns`.
pub fn fft_2d(data: &mut [Complex], nr_rows: usize, nr_columns: usize) -> Result<(), Error> {
    transform_2d(data, nr_rows, nr_columns, false)
}

/// Computes the inverse two-dimensional Fourier transform, in place, including the scaling with
/// `1/(nr_rows nr_columns)`. The data layout is the same as for [`fft_2d`].
pub fn ifft_2d(data: &mut [Complex], nr_rows: usize, nr_columns: usize) -> Result<(), Error> {
    transform_2d(data, nr_rows, nr_columns, true)?;

    let scale = 1.0 / data.len() as Float;

    for value in data.iter_mut() {
        *value *= scale;
    }

    Ok(())
}

/// Returns the frequency of each index of a transform with `n` points and the given sample
/// spacing, in cycles per unit of the spacing, as `numpy.fft.fftfreq`: `[0, 1, ..., n/2 - 1,
/// -n/2, ..., -1] / (n spacing)` for even `n`, and `[0, 1, ..., (n - 1)/2, -(n - 1)/2, ..., -1] /
/// (n spacing)` for odd `n`. Multiply with 2π to get the angular frequency, or wavenumber.
pub fn frequencies(n: usize, spacing: Float) -> Vec<Float> {
    let scale = 1.0 / (n as Float * spacing);

    (0..n).map(|index| {
        let signed_index = if index <= (n - 1) / 2 {
            index as Float
        } else {
            index as Float - n as Float
        };

        signed_index * scale
    }).collect()
}

fn transform_2d(
    data: &mut [Complex],
    nr_rows: usize,
    nr_columns: usize,
    inverse: bool
) -> Result<(), Error> {
    if data.len() != nr_rows * nr_columns {
        return Err(Error::InvalidInput(format!(
            "the data has {} values, but {} rows and {} columns were given",
            data.len(), nr_rows, nr_columns
        )));
    }

    for row in data.chunks_exact_mut(nr_columns) {
        transform(row, inverse)?;
    }

    let mut column = vec![Complex::default(); nr_rows];

    for i in 0..nr_columns {
        for j in 0..nr_rows {
            column[j] = data[j * nr_columns + i];
        }

        transform(&mut column, inverse)?;

        for j in 0..nr_rows {
            data[j * nr_columns + i] = column[j];
        }
    }

    Ok(())
}

/// The unscaled transform, with the sign of the exponent given by `inverse`.
fn transform(data: &mut [Complex], inverse: bool) -> Result<(), Error> {
    let n = data.len();

    if !n.is_power_of_two() {
        return Err(Error::InvalidInput(format!(
            "the length of the data in a fast Fourier transform must be a power of two, not {}",
            n
        )));
    }

    if n == 1 {
        return Ok(());
    }

    // Bit reversal permutation
    let nr_bits = n.trailing_zeros();

    for index in 0..n {
        let reversed_index = index.reverse_bits() >> (usize::BITS - nr_bits);

        if reversed_index > index {
            data.swap(index, reversed_index);
        }
    }

    // The twiddle factors, e^{∓2πi k/n} for k < n/2, computed directly for each k so that the
    // round-off does not accumulate.
    let sign = if inverse { 1.0 } else { -1.0 };

    let twiddles: Vec<Complex> = (0..n / 2).map(|k| {
        Complex::from_angle(sign * TAU * k as Float / n as Float)
    }).collect();

    // Butterflies
    let mut length = 2;

    while length <= n {
        let half_length = length / 2;
        let twiddle_stride = n / length;

        for start in (0..n).step_by(length) {
            for k in 0..half_length {
                let even = data[start + k];
                let odd = data[start + k + half_length] * twiddles[k * twiddle_stride];

                data[start + k] = even + odd;
                data[start + k + half_length] = even - odd;
            }
        }

        length *= 2;
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_utils::tolerance;

    /// The definition of the discrete Fourier transform, evaluated directly.
    fn naive_dft(data: &[Complex]) -> Vec<Complex> {
        let n = data.len();

        (0..n).map(|k| {
            let mut sum = Complex::default();

            for (j, value) in data.iter().enumerate() {
                let angle = -TAU * ((k * j) % n) as Float / n as Float;

                sum += *value * Complex::from_angle(angle);
            }

            sum
        }).collect()
    }

    fn test_data(n: usize) -> Vec<Complex> {
        (0..n).map(|index| {
            let x = index as Float;

            Complex::new((0.7 * x).sin() + 0.1 * x, (1.3 * x).cos() - 0.05 * x * x)
        }).collect()
    }

    /// The largest difference between the values, relative to the largest value in `reference`
    fn relative_difference(values: &[Complex], reference: &[Complex]) -> Float {
        let scale = reference.iter().map(|value| value.abs()).fold(0.0, Float::max);

        values.iter()
            .zip(reference.iter())
            .map(|(a, b)| (*a - *b).abs())
            .fold(0.0, Float::max) / scale
    }

    #[test]
    fn matches_the_definition() {
        for n in [1, 2, 4, 8, 32, 64] {
            let data = test_data(n);

            let mut transformed = data.clone();
            fft(&mut transformed).unwrap();

            let expected = naive_dft(&data);

            assert!(relative_difference(&transformed, &expected) < tolerance(1e-13, 1e-5), "n = {}", n);
        }
    }

    #[test]
    fn inverse_gives_the_original_data() {
        let data = test_data(128);

        let mut values = data.clone();
        fft(&mut values).unwrap();
        ifft(&mut values).unwrap();

        assert!(relative_difference(&values, &data) < tolerance(1e-14, 1e-6));
    }

    #[test]
    fn single_harmonic_gives_a_single_peak() {
        let n = 16;
        let k = 3;

        let mut data: Vec<Complex> = (0..n).map(|j| {
            Complex::from_angle(TAU * (k * j) as Float / n as Float)
        }).collect();

        fft(&mut data).unwrap();

        for (index, value) in data.iter().enumerate() {
            let expected = if index == k { n as Float } else { 0.0 };

            let error = (*value - Complex::from_real(expected)).abs() / n as Float;

            assert!(error < tolerance(1e-14, 1e-6));
        }
    }

    #[test]
    fn two_dimensional_transform_matches_the_definition() {
        let nr_rows = 4;
        let nr_columns = 8;

        let data = test_data(nr_rows * nr_columns);

        let mut transformed = data.clone();
        fft_2d(&mut transformed, nr_rows, nr_columns).unwrap();

        let mut expected_values = vec![Complex::default(); nr_rows * nr_columns];

        for k_row in 0..nr_rows {
            for k_column in 0..nr_columns {
                let mut expected = Complex::default();

                for j in 0..nr_rows {
                    for i in 0..nr_columns {
                        let angle = -TAU * (
                            (k_row * j) as Float / nr_rows as Float +
                            (k_column * i) as Float / nr_columns as Float
                        );

                        expected += data[j * nr_columns + i] * Complex::from_angle(angle);
                    }
                }

                expected_values[k_row * nr_columns + k_column] = expected;
            }
        }

        assert!(relative_difference(&transformed, &expected_values) < tolerance(1e-13, 1e-5));

        ifft_2d(&mut transformed, nr_rows, nr_columns).unwrap();

        assert!(relative_difference(&transformed, &data) < tolerance(1e-14, 1e-6));
    }

    #[test]
    fn invalid_lengths_give_errors() {
        let mut data = test_data(6);

        assert!(fft(&mut data).is_err());
        assert!(fft(&mut []).is_err());
        assert!(fft_2d(&mut test_data(8), 2, 2).is_err());
        assert!(fft_2d(&mut test_data(6), 2, 3).is_err());
    }

    #[test]
    fn frequencies_follow_numpy() {
        assert_eq!(frequencies(4, 0.5), vec![0.0, 0.5, -1.0, -0.5]);
        assert_eq!(frequencies(5, 1.0), vec![0.0, 0.2, 0.4, -0.4, -0.2]);
    }
}
