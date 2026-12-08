// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Rotations in three dimensions, represented with unit quaternions.
//!
//! The [`Quaternion`] is the canonical representation of a rotation. Euler angles are only
//! supported as a conversion to and from the quaternion (see [`Quaternion::from_euler_angles`]
//! and [`Quaternion::to_euler_angles`]), and the [`RotationMatrix`] is computed from the quaternion
//! when many vectors are to be rotated with the same rotation.
//!
//! # Conventions
//! - Rotations are *active*: a rotation moves a vector, `v' = R v`. The quaternion of a rotation by
//!   the angle θ around the unit axis n is `q = (cos(θ/2), sin(θ/2) n)`, and the vector is rotated
//!   as `v' = q v q*`, with the Hamilton product. This is the same convention as in, e.g.,
//!   nalgebra, glam, Eigen and scipy.
//! - Composition follows the rotation matrices: `q2 * q1` is the rotation `q1` followed by `q2`,
//!   i.e., the quaternion of `R2 R1`.
//! - Euler angles follow [`RotationType`]:
//!   the angles around the x, y and z axes, applied around the *fixed* axes in the order given by
//!   the rotation type, which is the same as
//!   [`SpatialVector::rotate`](crate::spatial_vector::SpatialVector::rotate).

pub mod quaternion;
pub mod euler_angles;
pub mod rotation_matrix;
pub mod rotation_type;

pub use quaternion::Quaternion;
pub use rotation_matrix::RotationMatrix;
pub use rotation_type::RotationType;
