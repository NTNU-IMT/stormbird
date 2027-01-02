// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! A minimal complex number type, with the arithmetic needed for the Fourier transforms in
//! [`crate::fft`].

use std::ops;

use crate::type_aliases::Float;

#[derive(Copy, Clone, Debug, Default, PartialEq)]
/// A complex number, `re + i im`
pub struct Complex {
    /// The real part
    pub re: Float,
    /// The imaginary part
    pub im: Float,
}

impl Complex {
    /// Creates a complex number from the real and imaginary parts
    #[inline]
    pub const fn new(re: Float, im: Float) -> Self {
        Self { re, im }
    }

    /// The imaginary unit, `i`
    pub const I: Self = Self::new(0.0, 1.0);

    /// Creates a complex number from a real number
    #[inline]
    pub const fn from_real(re: Float) -> Self {
        Self { re, im: 0.0 }
    }

    /// Returns `e^{i angle} = cos(angle) + i sin(angle)`
    #[inline]
    pub fn from_angle(angle: Float) -> Self {
        let (sin, cos) = angle.sin_cos();

        Self { re: cos, im: sin }
    }

    /// The complex conjugate
    #[inline]
    pub fn conj(self) -> Self {
        Self { re: self.re, im: -self.im }
    }

    /// The square of the absolute value
    #[inline]
    pub fn norm_squared(self) -> Float {
        self.re * self.re + self.im * self.im
    }

    /// The absolute value
    #[inline]
    pub fn abs(self) -> Float {
        self.re.hypot(self.im)
    }
}

impl From<Float> for Complex {
    #[inline]
    fn from(re: Float) -> Self {
        Self::from_real(re)
    }
}

impl ops::Add for Complex {
    type Output = Self;

    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self::new(self.re + rhs.re, self.im + rhs.im)
    }
}

impl ops::AddAssign for Complex {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        self.re += rhs.re;
        self.im += rhs.im;
    }
}

impl ops::Sub for Complex {
    type Output = Self;

    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.re - rhs.re, self.im - rhs.im)
    }
}

impl ops::SubAssign for Complex {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        self.re -= rhs.re;
        self.im -= rhs.im;
    }
}

impl ops::Neg for Complex {
    type Output = Self;

    #[inline]
    fn neg(self) -> Self {
        Self::new(-self.re, -self.im)
    }
}

impl ops::Mul for Complex {
    type Output = Self;

    #[inline]
    fn mul(self, rhs: Self) -> Self {
        Self::new(
            self.re * rhs.re - self.im * rhs.im,
            self.re * rhs.im + self.im * rhs.re,
        )
    }
}

impl ops::MulAssign for Complex {
    #[inline]
    fn mul_assign(&mut self, rhs: Self) {
        *self = *self * rhs;
    }
}

impl ops::Mul<Float> for Complex {
    type Output = Self;

    #[inline]
    fn mul(self, rhs: Float) -> Self {
        Self::new(self.re * rhs, self.im * rhs)
    }
}

impl ops::Mul<Complex> for Float {
    type Output = Complex;

    #[inline]
    fn mul(self, rhs: Complex) -> Complex {
        rhs * self
    }
}

impl ops::MulAssign<Float> for Complex {
    #[inline]
    fn mul_assign(&mut self, rhs: Float) {
        self.re *= rhs;
        self.im *= rhs;
    }
}

impl ops::Div<Float> for Complex {
    type Output = Self;

    #[inline]
    fn div(self, rhs: Float) -> Self {
        Self::new(self.re / rhs, self.im / rhs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arithmetic() {
        let a = Complex::new(1.0, 2.0);
        let b = Complex::new(-3.0, 0.5);

        assert_eq!(a + b, Complex::new(-2.0, 2.5));
        assert_eq!(a - b, Complex::new(4.0, 1.5));
        assert_eq!(a * b, Complex::new(-4.0, -5.5));
        assert_eq!(Complex::I * Complex::I, Complex::new(-1.0, 0.0));
        assert_eq!(a * a.conj(), Complex::from_real(a.norm_squared()));
        assert_eq!(2.0 * a, Complex::new(2.0, 4.0));
        assert_eq!(a / 2.0, Complex::new(0.5, 1.0));
    }
}
