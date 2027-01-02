"""
Copyright (C) 2027, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

Helpers for simulation results from Stormbird, as dictionaries, e.g., read from the JSON files
written by an actuator line simulation.

A result is either in the body frame, as the results from the lifting line simulations, or in the
world frame, as the results written by the actuator line. The frame is given by the `frame` field
of the result. A result without this field is taken to be in the body frame. Results written by
versions before 0.15.0 do not have the field, and the actuator line results from these versions
are in the world frame, with the old default output coordinate system, so they are not handled
correctly if the body is translated.
"""

from typing import Any, Literal

from .spatial_vector import SpatialVector


def result_frame(stormbird_result: dict[str, Any]) -> Literal["Body", "World"]:
    '''
    The frame of a simulation result, "Body" or "World". A result without the `frame` field is in
    the body frame.
    '''
    frame = stormbird_result.get("frame", "Body")

    if frame not in ("Body", "World"):
        raise ValueError(f"Unknown frame of the simulation result: {frame}")

    return frame


def result_pose(stormbird_result: dict[str, Any]) -> tuple[dict[str, float], SpatialVector]:
    '''
    The pose of the body in a simulation result, as the rotation quaternion, with the components
    `w`, `x`, `y` and `z`, and the translation. A result without a motion is at the identity pose.
    '''
    motion = stormbird_result.get("motion")

    if motion is None:
        return {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}, SpatialVector()

    pose = motion["pose"]

    return pose["rotation"], SpatialVector.from_dict(pose["translation"])


def body_ctrl_points(stormbird_result: dict[str, Any]) -> list[SpatialVector]:
    '''
    The control points of a simulation result in the body frame. The control points of a result in
    the world frame are transformed back with the inverse of the pose in the result.
    '''
    ctrl_points = _ctrl_points(stormbird_result)

    if result_frame(stormbird_result) == "Body":
        return ctrl_points

    rotation, translation = result_pose(stormbird_result)

    inverse_rotation = {
        "w": rotation["w"], "x": -rotation["x"], "y": -rotation["y"], "z": -rotation["z"]
    }

    return [_rotate(inverse_rotation, point - translation) for point in ctrl_points]


def world_ctrl_points(stormbird_result: dict[str, Any]) -> list[SpatialVector]:
    '''
    The control points of a simulation result in the world frame. The control points of a result in
    the body frame are transformed with the pose in the result.
    '''
    ctrl_points = _ctrl_points(stormbird_result)

    if result_frame(stormbird_result) == "World":
        return ctrl_points

    rotation, translation = result_pose(stormbird_result)

    return [_rotate(rotation, point) + translation for point in ctrl_points]


def _ctrl_points(stormbird_result: dict[str, Any]) -> list[SpatialVector]:
    return [SpatialVector.from_dict(point) for point in stormbird_result["ctrl_points"]]


def _rotate(rotation: dict[str, float], vector: SpatialVector) -> SpatialVector:
    '''
    Rotates a vector with a unit quaternion, q v q*, with the same form as in Stormbird:
    t = 2 u × v, v' = v + w t + u × t, where u is the vector part of the quaternion.
    '''
    u = SpatialVector(x=rotation["x"], y=rotation["y"], z=rotation["z"])

    t = u.cross(vector) * 2.0

    return vector + t * rotation["w"] + u.cross(t)
