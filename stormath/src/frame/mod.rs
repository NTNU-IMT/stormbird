// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Vectors, points and transforms that are tagged with the coordinate frame they are expressed in,
//! so that values from different frames can not be mixed by mistake.
//!
//! The frames themselves are zero-sized marker types that implement [`Frame`], and are declared by
//! the code that uses this module, as their meaning belongs to the application. For instance:
//!
//! ```
//! use stormath::frame::{Frame, FramePoint, FrameVector, RigidTransform};
//! use stormath::rotation::Quaternion;
//! use stormath::spatial_vector::SpatialVector;
//! use stormath::consts::PI;
//!
//! #[derive(Copy, Clone, Debug, PartialEq)]
//! struct Body;
//! #[derive(Copy, Clone, Debug, PartialEq)]
//! struct World;
//!
//! impl Frame for Body {}
//! impl Frame for World {}
//!
//! // The pose of the body: x_world = R x_body + t
//! let pose: RigidTransform<Body, World> = RigidTransform::from_quaternion(
//!     FrameVector::new(10.0, 0.0, 0.0),
//!     Quaternion::from_axis_angle(SpatialVector::unit_z(), 0.5 * PI),
//! );
//!
//! let point_in_body: FramePoint<Body> = FramePoint::new(1.0, 0.0, 0.0);
//! let point_in_world: FramePoint<World> = pose.apply_point(point_in_body);
//!
//! assert!((point_in_world.raw() - SpatialVector::new(10.0, 1.0, 0.0)).length() < 1e-6);
//! ```
//!
//! Values from different frames can not be combined:
//!
//! ```compile_fail
//! # use stormath::frame::{Frame, FrameVector};
//! # #[derive(Copy, Clone, Debug, PartialEq)] struct Body;
//! # #[derive(Copy, Clone, Debug, PartialEq)] struct World;
//! # impl Frame for Body {}
//! # impl Frame for World {}
//! let a: FrameVector<Body> = FrameVector::new(1.0, 0.0, 0.0);
//! let b: FrameVector<World> = FrameVector::new(1.0, 0.0, 0.0);
//! let c = a + b;
//! ```
//!
//! Points can not be added, only a vector can be added to a point:
//!
//! ```compile_fail
//! # use stormath::frame::{Frame, FramePoint};
//! # #[derive(Copy, Clone, Debug, PartialEq)] struct Body;
//! # impl Frame for Body {}
//! let a: FramePoint<Body> = FramePoint::new(1.0, 0.0, 0.0);
//! let b: FramePoint<Body> = FramePoint::new(1.0, 0.0, 0.0);
//! let c = a + b;
//! ```
//!
//! Transforms only compose when the frame in the middle matches:
//!
//! ```compile_fail
//! # use stormath::frame::{Frame, RigidTransform};
//! # #[derive(Copy, Clone, Debug, PartialEq)] struct A;
//! # #[derive(Copy, Clone, Debug, PartialEq)] struct B;
//! # #[derive(Copy, Clone, Debug, PartialEq)] struct C;
//! # impl Frame for A {}
//! # impl Frame for B {}
//! # impl Frame for C {}
//! let a_to_b: RigidTransform<A, B> = RigidTransform::identity();
//! let a_to_c: RigidTransform<A, C> = RigidTransform::identity();
//! let wrong = a_to_b.then(&a_to_c);
//! ```
//!
//! # Limitation
//! The types protect which *axes* the components of a value are given in, not what a motion is
//! measured *relative to*. A [`RigidTransform`] only rotates vectors, which is correct for forces,
//! directions and velocities that are measured relative to the same frame, but it is *not* a
//! transformation of velocities between frames that move relative to each other, which also needs
//! the `ω × r` and linear velocity terms (see [`RigidBodyVelocity`]).
//!
//! # Raw values
//! The typed values have the same memory layout as [`SpatialVector`](crate::spatial_vector::SpatialVector)
//! (`#[repr(transparent)]`). [`raw`](FrameVector::raw) and [`from_raw`](FrameVector::from_raw)
//! convert single values, and the functions in [`slices`] convert slices without copying, for
//! numerical code that works within a single frame on plain spatial vectors.

pub mod vector_and_point;
pub mod slices;
pub mod rigid_transform;
pub mod rigid_body_velocity;

pub use vector_and_point::{FramePoint, FrameVector};
pub use rigid_transform::RigidTransform;
pub use rigid_body_velocity::RigidBodyVelocity;

use std::fmt::Debug;

/// Marker trait for coordinate frames. Implemented by zero-sized marker structs, e.g.,
/// `#[derive(Copy, Clone, Debug, PartialEq)] struct Body;`.
///
/// The trait requires the traits that the typed values derive, so that they can be derived through
/// the `PhantomData<F>` field.
pub trait Frame: Copy + Clone + Debug + PartialEq {}

#[cfg(test)]
pub(crate) mod test_frames {
    use super::Frame;

    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct Body;
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct World;
    #[derive(Copy, Clone, Debug, PartialEq)]
    pub struct Other;

    impl Frame for Body {}
    impl Frame for World {}
    impl Frame for Other {}
}
