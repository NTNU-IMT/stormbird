// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Conversion of slices between typed values and raw [`SpatialVector`]s, without copying.
//!
//! This is the only place in the library with `unsafe` code. It is sound because [`FrameVector`]
//! and [`FramePoint`] are `#[repr(transparent)]` wrappers around a `SpatialVector` (the only other
//! field is a zero-sized `PhantomData`), so they have exactly the same size, alignment and layout,
//! also with the `padded_spatial_vectors` feature.

use crate::spatial_vector::SpatialVector;

use super::{Frame, FramePoint, FrameVector};

/// Reinterprets a slice of `A` as a slice of `B`.
///
/// # Safety
/// `A` and `B` must have the same memory layout, i.e., one must be a `#[repr(transparent)]`
/// wrapper around the other, and every value of `A` must be a valid value of `B`.
unsafe fn cast_slice<A, B>(slice: &[A]) -> &[B] {
    debug_assert_eq!(std::mem::size_of::<A>(), std::mem::size_of::<B>());
    debug_assert_eq!(std::mem::align_of::<A>(), std::mem::align_of::<B>());

    // SAFETY: same layout (guaranteed by the caller), same length, and the lifetime is kept
    unsafe { std::slice::from_raw_parts(slice.as_ptr() as *const B, slice.len()) }
}

/// Mutable version of [`cast_slice`].
///
/// # Safety
/// Same as for [`cast_slice`], in both directions.
unsafe fn cast_slice_mut<A, B>(slice: &mut [A]) -> &mut [B] {
    debug_assert_eq!(std::mem::size_of::<A>(), std::mem::size_of::<B>());
    debug_assert_eq!(std::mem::align_of::<A>(), std::mem::align_of::<B>());

    // SAFETY: same layout (guaranteed by the caller), same length, and the exclusive borrow is kept
    unsafe { std::slice::from_raw_parts_mut(slice.as_mut_ptr() as *mut B, slice.len()) }
}

impl<F: Frame> FrameVector<F> {
    /// Views a slice of typed vectors as raw vectors, without copying
    pub fn slice_as_raw(vectors: &[Self]) -> &[SpatialVector] {
        // SAFETY: FrameVector is a transparent wrapper around SpatialVector
        unsafe { cast_slice(vectors) }
    }

    /// Views a slice of raw vectors as vectors in the frame `F`, without copying
    pub fn slice_from_raw(vectors: &[SpatialVector]) -> &[Self] {
        // SAFETY: FrameVector is a transparent wrapper around SpatialVector
        unsafe { cast_slice(vectors) }
    }

    /// Mutable version of [`slice_as_raw`](Self::slice_as_raw)
    pub fn slice_as_raw_mut(vectors: &mut [Self]) -> &mut [SpatialVector] {
        // SAFETY: FrameVector is a transparent wrapper around SpatialVector
        unsafe { cast_slice_mut(vectors) }
    }

    /// Mutable version of [`slice_from_raw`](Self::slice_from_raw)
    pub fn slice_from_raw_mut(vectors: &mut [SpatialVector]) -> &mut [Self] {
        // SAFETY: FrameVector is a transparent wrapper around SpatialVector
        unsafe { cast_slice_mut(vectors) }
    }
}

impl<F: Frame> FramePoint<F> {
    /// Views a slice of typed points as raw vectors, without copying
    pub fn slice_as_raw(points: &[Self]) -> &[SpatialVector] {
        // SAFETY: FramePoint is a transparent wrapper around SpatialVector
        unsafe { cast_slice(points) }
    }

    /// Views a slice of raw vectors as points in the frame `F`, without copying
    pub fn slice_from_raw(points: &[SpatialVector]) -> &[Self] {
        // SAFETY: FramePoint is a transparent wrapper around SpatialVector
        unsafe { cast_slice(points) }
    }

    /// Mutable version of [`slice_as_raw`](Self::slice_as_raw)
    pub fn slice_as_raw_mut(points: &mut [Self]) -> &mut [SpatialVector] {
        // SAFETY: FramePoint is a transparent wrapper around SpatialVector
        unsafe { cast_slice_mut(points) }
    }

    /// Mutable version of [`slice_from_raw`](Self::slice_from_raw)
    pub fn slice_from_raw_mut(points: &mut [SpatialVector]) -> &mut [Self] {
        // SAFETY: FramePoint is a transparent wrapper around SpatialVector
        unsafe { cast_slice_mut(points) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::frame::test_frames::Body;

    #[test]
    /// The conversions should give the same values at the same memory location, in both
    /// directions
    fn slices_are_converted_without_copying() {
        let mut raw = vec![
            SpatialVector::new(1.0, 2.0, 3.0),
            SpatialVector::new(-4.0, 5.0, 0.5),
            SpatialVector::new(0.0, -1.0, 2.0),
        ];

        let vectors = FrameVector::<Body>::slice_from_raw(&raw);

        assert_eq!(vectors.len(), raw.len());
        assert_eq!(vectors.as_ptr() as usize, raw.as_ptr() as usize);

        for (vector, raw_vector) in vectors.iter().zip(raw.iter()) {
            assert_eq!(vector.raw(), *raw_vector);
        }

        let back = FrameVector::slice_as_raw(vectors);

        assert_eq!(back, raw.as_slice());

        let points = FramePoint::<Body>::slice_from_raw(&raw);

        assert_eq!(points[1].raw(), raw[1]);
        assert_eq!(FramePoint::slice_as_raw(points), raw.as_slice());

        // Writing through the typed slice changes the raw data
        {
            let points_mut = FramePoint::<Body>::slice_from_raw_mut(&mut raw);

            points_mut[2] = FramePoint::new(7.0, 8.0, 9.0);
        }

        assert_eq!(raw[2], SpatialVector::new(7.0, 8.0, 9.0));

        let mut typed = vec![FrameVector::<Body>::new(1.0, 1.0, 1.0); 2];

        FrameVector::slice_as_raw_mut(&mut typed)[0] = SpatialVector::new(0.0, 0.0, 2.0);

        assert_eq!(typed[0], FrameVector::new(0.0, 0.0, 2.0));
    }
}
