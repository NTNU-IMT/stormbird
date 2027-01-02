// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The order of the rotations in a set of Euler angles.

use serde::{Deserialize, Serialize};

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Defines how the rotation angles in a rotation vector, [x, y, z], are applied.
///
/// The rotation vector always contains the angle around the x-axis, the angle around the y-axis
/// and the angle around the z-axis, in that order. The rotation type defines the order in which
/// the three rotations are applied. All rotations are around the *fixed* axes of the original
/// coordinate system (extrinsic rotations). For instance, `XYZ` first rotates around the x-axis,
/// then around the fixed y-axis, and finally around the fixed z-axis, which gives the rotation
/// matrix R = Rz Ry Rx.
///
/// A sequence of rotations around fixed axes is the same as the reversed sequence of rotations
/// around the rotated axes (intrinsic rotations). `XYZ` is therefore the same as a rotation around
/// the z-axis, then around the new y-axis, and then around the new x-axis, which is the yaw, pitch
/// and roll convention that is common for ships, when x points forward and z up or down.
///
/// See [`Quaternion::from_euler_angles`](super::Quaternion::from_euler_angles) and
/// [`Quaternion::to_euler_angles`](super::Quaternion::to_euler_angles) for the conversion to and
/// from a rotation.
pub enum RotationType {
    #[default]
    /// Rotation around the fixed x-axis, then the fixed y-axis, and then the fixed z-axis
    XYZ,
    /// Rotation around the fixed x-axis, then the fixed z-axis, and then the fixed y-axis
    XZY,
    /// Rotation around the fixed y-axis, then the fixed x-axis, and then the fixed z-axis
    YXZ,
    /// Rotation around the fixed y-axis, then the fixed z-axis, and then the fixed x-axis
    YZX,
    /// Rotation around the fixed z-axis, then the fixed x-axis, and then the fixed y-axis
    ZXY,
    /// Rotation around the fixed z-axis, then the fixed y-axis, and then the fixed x-axis
    ZYX,
}

impl RotationType {
    /// Returns the indices of the axes, where 0 is x, 1 is y and 2 is z, in the order the
    /// rotations are applied
    pub fn axis_order(self) -> [usize; 3] {
        match self {
            RotationType::XYZ => [0, 1, 2],
            RotationType::XZY => [0, 2, 1],
            RotationType::YXZ => [1, 0, 2],
            RotationType::YZX => [1, 2, 0],
            RotationType::ZXY => [2, 0, 1],
            RotationType::ZYX => [2, 1, 0],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_types_from_json() {
        let rotation_type: RotationType = serde_json::from_str("\"ZYX\"").unwrap();

        assert_eq!(rotation_type, RotationType::ZYX);
        assert!(serde_json::from_str::<RotationType>("\"YawPitchRoll\"").is_err());
    }
}
