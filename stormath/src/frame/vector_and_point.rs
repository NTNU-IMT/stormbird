// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Vectors and points tagged with a frame, and the arithmetic between them.
//!
//! The arithmetic follows the usual rules for points and vectors:
//! - vector ± vector = vector, vector * scalar = vector, −vector = vector,
//! - point − point = vector,
//! - point ± vector = point,
//! - dot and cross products only between vectors in the same frame.
//!
//! Points can not be added or scaled. Use [`FramePoint::lerp`] for interpolation between points,
//! e.g., the midpoint of a line, and [`FramePoint::vector_from_origin`] when the position vector is
//! needed, e.g., as a moment arm.

use std::iter;
use std::marker::PhantomData;
use std::ops;

use serde::{Deserialize, Serialize};

use crate::spatial_vector::SpatialVector;
use crate::type_aliases::Float;

use super::Frame;

#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
#[repr(transparent)]
#[serde(transparent, bound = "")]
/// A free vector (e.g., a direction, velocity or force) with components in the frame `F`.
///
/// It serializes exactly as a [`SpatialVector`]; the frame is not stored.
pub struct FrameVector<F: Frame>(SpatialVector, #[serde(skip)] PhantomData<F>);

#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
#[repr(transparent)]
#[serde(transparent, bound = "")]
/// A position in the frame `F`, i.e., relative to the origin of `F`, with components in the axes
/// of `F`.
///
/// It serializes exactly as a [`SpatialVector`]; the frame is not stored.
pub struct FramePoint<F: Frame>(SpatialVector, #[serde(skip)] PhantomData<F>);

impl<F: Frame> FrameVector<F> {
    /// Creates a vector from its components in the frame
    pub fn new(x: Float, y: Float, z: Float) -> Self {
        Self::from_raw(SpatialVector::new(x, y, z))
    }

    /// The zero vector
    pub fn zero() -> Self {
        Self::from_raw(SpatialVector::default())
    }

    #[inline(always)]
    /// States that the raw vector has components in the frame `F`
    pub fn from_raw(vector: SpatialVector) -> Self {
        Self(vector, PhantomData)
    }

    #[inline(always)]
    /// The components as a raw vector, without the frame
    pub fn raw(self) -> SpatialVector {
        self.0
    }

    #[inline(always)]
    /// The dot product
    pub fn dot(self, rhs: Self) -> Float {
        self.0.dot(rhs.0)
    }

    #[inline(always)]
    /// The cross product
    pub fn cross(self, rhs: Self) -> Self {
        Self::from_raw(self.0.cross(rhs.0))
    }

    #[inline(always)]
    /// The length of the vector
    pub fn length(self) -> Float {
        self.0.length()
    }

    #[inline(always)]
    /// The length of the vector squared
    pub fn length_squared(self) -> Float {
        self.0.length_squared()
    }

    #[inline(always)]
    /// The vector divided by its length. The zero vector is returned unchanged.
    pub fn normalize(self) -> Self {
        Self::from_raw(self.0.normalize())
    }
}

impl<F: Frame> FramePoint<F> {
    /// Creates a point from its coordinates in the frame
    pub fn new(x: Float, y: Float, z: Float) -> Self {
        Self::from_raw(SpatialVector::new(x, y, z))
    }

    /// The origin of the frame
    pub fn origin() -> Self {
        Self::from_raw(SpatialVector::default())
    }

    #[inline(always)]
    /// States that the raw vector is a position in the frame `F`
    pub fn from_raw(position: SpatialVector) -> Self {
        Self(position, PhantomData)
    }

    #[inline(always)]
    /// The coordinates as a raw vector, without the frame
    pub fn raw(self) -> SpatialVector {
        self.0
    }

    #[inline(always)]
    /// The position vector of the point, i.e., the vector from the origin of the frame to the point
    pub fn vector_from_origin(self) -> FrameVector<F> {
        FrameVector::from_raw(self.0)
    }

    #[inline(always)]
    /// Linear interpolation between two points: `a` for `s = 0` and `b` for `s = 1`. For instance,
    /// `s = 0.5` gives the midpoint.
    pub fn lerp(a: Self, b: Self, s: Float) -> Self {
        a + (b - a) * s
    }

    #[inline(always)]
    /// The distance between two points
    pub fn distance(self, other: Self) -> Float {
        (self - other).length()
    }
}

impl<F: Frame> Default for FrameVector<F> {
    /// The zero vector
    fn default() -> Self {
        Self::zero()
    }
}

impl<F: Frame> Default for FramePoint<F> {
    /// The origin
    fn default() -> Self {
        Self::origin()
    }
}

impl<F: Frame> ops::Index<usize> for FrameVector<F> {
    type Output = Float;

    fn index(&self, index: usize) -> &Float {
        &self.0[index]
    }
}

impl<F: Frame> ops::Index<usize> for FramePoint<F> {
    type Output = Float;

    fn index(&self, index: usize) -> &Float {
        &self.0[index]
    }
}

// ----------------------------- Vector arithmetic -----------------------------

impl<F: Frame> ops::Add for FrameVector<F> {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self::from_raw(self.0 + rhs.0)
    }
}

impl<F: Frame> ops::AddAssign for FrameVector<F> {
    fn add_assign(&mut self, rhs: Self) {
        self.0 += rhs.0;
    }
}

impl<F: Frame> ops::Sub for FrameVector<F> {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self::from_raw(self.0 - rhs.0)
    }
}

impl<F: Frame> ops::SubAssign for FrameVector<F> {
    fn sub_assign(&mut self, rhs: Self) {
        self.0 -= rhs.0;
    }
}

impl<F: Frame> ops::Neg for FrameVector<F> {
    type Output = Self;

    fn neg(self) -> Self {
        Self::from_raw(-self.0)
    }
}

impl<F: Frame> ops::Mul<Float> for FrameVector<F> {
    type Output = Self;

    fn mul(self, scalar: Float) -> Self {
        Self::from_raw(self.0 * scalar)
    }
}

impl<F: Frame> ops::Mul<FrameVector<F>> for Float {
    type Output = FrameVector<F>;

    fn mul(self, vector: FrameVector<F>) -> FrameVector<F> {
        FrameVector::from_raw(self * vector.0)
    }
}

impl<F: Frame> ops::MulAssign<Float> for FrameVector<F> {
    fn mul_assign(&mut self, scalar: Float) {
        self.0 *= scalar;
    }
}

impl<F: Frame> ops::Div<Float> for FrameVector<F> {
    type Output = Self;

    fn div(self, scalar: Float) -> Self {
        Self::from_raw(self.0 / scalar)
    }
}

impl<F: Frame> ops::DivAssign<Float> for FrameVector<F> {
    fn div_assign(&mut self, scalar: Float) {
        self.0 /= scalar;
    }
}

impl<F: Frame> iter::Sum for FrameVector<F> {
    fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
        Self::from_raw(iter.map(|vector| vector.0).sum())
    }
}

impl<'a, F: Frame> iter::Sum<&'a Self> for FrameVector<F> {
    fn sum<I: Iterator<Item = &'a Self>>(iter: I) -> Self {
        Self::from_raw(iter.map(|vector| vector.0).sum())
    }
}

// ----------------------------- Point arithmetic ------------------------------

impl<F: Frame> ops::Sub for FramePoint<F> {
    type Output = FrameVector<F>;

    /// The vector from `rhs` to `self`
    fn sub(self, rhs: Self) -> FrameVector<F> {
        FrameVector::from_raw(self.0 - rhs.0)
    }
}

impl<F: Frame> ops::Add<FrameVector<F>> for FramePoint<F> {
    type Output = Self;

    fn add(self, rhs: FrameVector<F>) -> Self {
        Self::from_raw(self.0 + rhs.0)
    }
}

impl<F: Frame> ops::AddAssign<FrameVector<F>> for FramePoint<F> {
    fn add_assign(&mut self, rhs: FrameVector<F>) {
        self.0 += rhs.0;
    }
}

impl<F: Frame> ops::Sub<FrameVector<F>> for FramePoint<F> {
    type Output = Self;

    fn sub(self, rhs: FrameVector<F>) -> Self {
        Self::from_raw(self.0 - rhs.0)
    }
}

impl<F: Frame> ops::SubAssign<FrameVector<F>> for FramePoint<F> {
    fn sub_assign(&mut self, rhs: FrameVector<F>) {
        self.0 -= rhs.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::frame::test_frames::Body;

    #[test]
    fn point_and_vector_arithmetic() {
        let a: FramePoint<Body> = FramePoint::new(1.0, 2.0, 3.0);
        let b: FramePoint<Body> = FramePoint::new(3.0, 2.0, -1.0);

        let a_to_b = b - a;

        assert_eq!(a_to_b, FrameVector::new(2.0, 0.0, -4.0));
        assert_eq!(a + a_to_b, b);
        assert_eq!(b - a_to_b, a);
        assert_eq!(FramePoint::lerp(a, b, 0.5), FramePoint::new(2.0, 2.0, 1.0));
        assert_eq!(a.distance(b), Float::sqrt(20.0));
        assert_eq!(a.vector_from_origin(), FrameVector::new(1.0, 2.0, 3.0));
        assert_eq!(FramePoint::<Body>::origin() + a.vector_from_origin(), a);

        let x: FrameVector<Body> = FrameVector::new(1.0, 0.0, 0.0);
        let y: FrameVector<Body> = FrameVector::new(0.0, 1.0, 0.0);

        assert_eq!(x.cross(y), FrameVector::new(0.0, 0.0, 1.0));
        assert_eq!(x.dot(y), 0.0);
        assert_eq!(2.0 * x - y, FrameVector::new(2.0, -1.0, 0.0));
        assert_eq!((x + y) / 2.0, FrameVector::new(0.5, 0.5, 0.0));
        assert_eq!(-x, x * -1.0);
        assert_eq!([x, y, x].iter().sum::<FrameVector<Body>>(), FrameVector::new(2.0, 1.0, 0.0));
        assert_eq!(y[1], 1.0);
    }

    #[test]
    /// The typed values serialize exactly as a `SpatialVector`
    fn serialization_is_unchanged() {
        let raw = SpatialVector::new(1.5, -2.0, 0.25);

        let raw_json = serde_json::to_string(&raw).unwrap();

        assert_eq!(serde_json::to_string(&FrameVector::<Body>::from_raw(raw)).unwrap(), raw_json);
        assert_eq!(serde_json::to_string(&FramePoint::<Body>::from_raw(raw)).unwrap(), raw_json);

        let vector: FrameVector<Body> = serde_json::from_str(&raw_json).unwrap();
        let point: FramePoint<Body> = serde_json::from_str(&raw_json).unwrap();

        assert_eq!(vector.raw(), raw);
        assert_eq!(point.raw(), raw);

        // Unknown fields are still rejected, as for SpatialVector
        assert!(serde_json::from_str::<FrameVector<Body>>(r#"{"x": 1.0, "y": 0.0, "z": 0.0, "w": 0.0}"#).is_err());
    }

    #[test]
    fn same_size_as_spatial_vector() {
        assert_eq!(std::mem::size_of::<FrameVector<Body>>(), std::mem::size_of::<SpatialVector>());
        assert_eq!(std::mem::size_of::<FramePoint<Body>>(), std::mem::size_of::<SpatialVector>());
    }
}
