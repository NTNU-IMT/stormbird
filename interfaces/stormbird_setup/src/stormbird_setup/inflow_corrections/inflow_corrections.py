"""
Copyright (C) 2024, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)
"""

from typing import Any

from pydantic import Field

from ..base_model import StormbirdSetupBaseModel
from ..spatial_vector import SpatialVector
from ..range import Range
from ..wind import WindEnvironment, WindCondition
from ..line_force_model import LineForceModelBuilder
from ..simulation_result import body_ctrl_points, result_pose


DEFAULT_WIDTH_IN_CHORD_LENGTHS = 2.0
"""
The default width of the inflow corrections, in mean chord lengths of the sails, see
`default_width`
"""


def default_width(line_force_model: LineForceModelBuilder) -> float:
    '''
    The default width of the inflow corrections for the sails in a line force model: two mean chord
    lengths, but not more than the smallest distance between the sails, so that the corrections are
    exactly the tabulated values at the control points, see `check_width`.
    '''
    width = DEFAULT_WIDTH_IN_CHORD_LENGTHS * line_force_model.mean_chord_length()

    distance = line_force_model.minimum_distance_between_wings()

    if distance is not None:
        width = min(width, distance)

    return width


def check_width(width: float, line_force_model: LineForceModelBuilder) -> None:
    '''
    Checks that the width of the inflow corrections is not larger than the smallest distance
    between the sails in a line force model. The corrections of a sail become zero at the width
    from the sail, so a smaller width gives exactly the tabulated corrections at the control points
    of each sail. With a larger width, the corrections of a sail also change the velocity at the
    control points of the sails close to it, which differs from the tabulated values.

    Raises a `ValueError` if the width is too large.
    '''
    distance = line_force_model.minimum_distance_between_wings()

    if distance is None:
        return

    if width > distance * (1.0 + 1e-9):
        raise ValueError(
            f"The width of the inflow corrections ({width} m) is larger than the smallest distance "
            f"between the sails ({distance} m), so the corrections of a sail would change the "
            "velocity at the control points of the sails close to it. Use a width that is at most "
            "the distance between the sails."
        )


class InflowCorrectionsSingleDirection(StormbirdSetupBaseModel):
    height_values: list[float]
    magnitude_corrections: list[float]
    angle_corrections: list[float]
    wing_indices: list[Range]

    @classmethod
    def from_simulation_result(
        cls,
        stormbird_result: dict[str, Any],
        wind_environment: WindEnvironment,
        wind_condition: WindCondition,
        ship_velocity: float = 0.0,
        thrust_direction: SpatialVector | None = None,
        rotation_axis: SpatialVector | None = None
    ) -> "InflowCorrectionsSingleDirection":
        '''
        Computes inflow corrections from velocity measurements at the control points, by comparing
        the measured velocity with the undisturbed apparent wind at the same locations. The typical
        use is a CFD simulation of a ship without sails, where an actuator line with the
        EffectiveWindSensor section model samples the velocity at the sail positions.

        The undisturbed apparent wind is computed from the wind environment, the wind condition and
        the ship velocity, so it should match the inflow conditions in the CFD simulation, including
        any variation with height. The ship sails along the horizontal part of the thrust
        direction, as in the complete sail model, see
        `WindEnvironment.linear_velocity_from_ship_velocity`.

        The corrections are in the body frame, as in Stormbird. The result must therefore be from a
        simulation where the body is not rotated (the identity rotation), so that the body axes are
        the same as the world axes. A translation of the body is allowed. The result can be in
        either the body or the world frame, see `stormbird_setup.simulation_result`.

        Only the part of the measured velocity that is normal to the up direction of the corrections
        is used. The magnitude correction is the ratio between the magnitude of this part and the
        magnitude of the undisturbed apparent wind, and the angle correction is the angle from the
        undisturbed apparent wind to the measured velocity, around the up direction. This is the
        same way as the corrections are applied in Stormbird. The wings do not need to be aligned
        with the flow.

        The corrections are given at the height of each control point, measured along the up
        direction of the corrections from the body origin. The apparent wind direction that the
        corrections belong to can be computed with `InflowCorrections.apparent_wind_direction`, from
        the undisturbed apparent wind at the `apparent_wind_reference_height`.

        Args:
            stormbird_result: a simulation result from Stormbird, as a dictionary, e.g., read from
                one of the full result files from an actuator line simulation, which are in the
                world frame.
            wind_environment: the wind environment
            wind_condition: the wind condition in the simulation
            ship_velocity: the ship velocity in the simulation
            thrust_direction: the thrust direction of the ship, in body axes. The default is
                `(-1, 0, 0)`, the same as in the complete sail model settings.
            rotation_axis: the rotation axis of the inflow corrections that the result is used
                for, in body axes, see `InflowCorrections.rotation_axis`. The up direction of the
                corrections is the opposite direction. The default is `(0, 0, -1)`.
        '''
        if thrust_direction is None:
            thrust_direction = SpatialVector(x=-1.0)

        if rotation_axis is None:
            rotation_axis = SpatialVector(z=-1.0)

        translation = _check_identity_rotation(stormbird_result)

        # With the identity rotation, the velocities are the same in both frames
        ctrl_points = body_ctrl_points(stormbird_result)

        measured_velocity = [
            SpatialVector.from_dict(velocity)
            for velocity in stormbird_result["solver_input_ctrl_points_velocity"]
        ]

        wing_indices = [
            Range(start = indices["start"], end = indices["end"])
            for indices in stormbird_result["wing_indices"]
        ]

        up_direction = rotation_axis.normalize() * -1.0

        linear_velocity = wind_environment.linear_velocity_from_ship_velocity(
            ship_velocity,
            thrust_direction = thrust_direction
        )

        height_values = []
        magnitude_corrections = []
        angle_corrections = []

        for ctrl_point, velocity in zip(ctrl_points, measured_velocity):
            # The same height as used when the corrections are applied in Stormbird
            height_values.append(ctrl_point.dot(up_direction))

            undisturbed_velocity = wind_environment.steady_apparent_wind_velocity_vector_at_location(
                wind_condition,
                ctrl_point + translation,
                linear_velocity
            )

            undisturbed_velocity = undisturbed_velocity - up_direction * undisturbed_velocity.dot(up_direction)

            horizontal_velocity = velocity - up_direction * velocity.dot(up_direction)

            if undisturbed_velocity.length() == 0.0:
                raise ValueError(
                    "The undisturbed apparent wind is zero at a control point, so the inflow "
                    "corrections can not be computed"
                )

            magnitude_corrections.append(
                horizontal_velocity.length() / undisturbed_velocity.length()
            )

            angle_corrections.append(
                undisturbed_velocity.signed_angle_between(horizontal_velocity, up_direction)
            )

        return cls(
            height_values = height_values,
            magnitude_corrections = magnitude_corrections,
            angle_corrections = angle_corrections,
            wing_indices = wing_indices
        )


def _check_identity_rotation(stormbird_result: dict[str, Any]) -> SpatialVector:
    '''
    Checks that the body in a simulation result is not rotated, and returns the translation of the
    body. A result without a motion is assumed to be at the identity pose.
    '''
    rotation, translation = result_pose(stormbird_result)

    # The identity rotation, with either sign of the quaternion
    if abs(abs(rotation["w"]) - 1.0) > 1e-9:
        raise ValueError(
            "The inflow corrections can only be computed from a result where the body is not "
            f"rotated, but the rotation of the body is {rotation}"
        )

    return translation


class InflowCorrections(StormbirdSetupBaseModel):
    '''
    Inflow corrections, for a set of apparent wind directions, in the body frame, i.e., relative
    to the ship. The tabulated corrections of each sail are applied at its control points, and go
    smoothly to no correction at the `width` from the sail. See the inflow corrections in Stormbird for the
    details.
    '''
    apparent_wind_directions: list[float]
    corrections: list[InflowCorrectionsSingleDirection]
    width: float | None = None
    """
    The width of the region around each sail where the corrections are applied, in meters, i.e.,
    the distance from the span lines of a sail where its corrections become zero. Required in
    Stormbird. When not set, the complete sail model builder sets it with `default_width`. The
    complete sail model builder also checks that it is not larger than the smallest distance
    between the sails, see `check_width`.
    """
    reference_direction: SpatialVector = Field(
        default_factory=lambda: SpatialVector(x=1.0)
    )
    """
    The direction, in body axes, where the apparent wind direction is zero. The default is
    `(1, 0, 0)`, so that a head wind on a ship that sails in the negative x-direction has an
    apparent wind direction of zero.
    """
    rotation_axis: SpatialVector = Field(
        default_factory=lambda: SpatialVector(z=-1.0)
    )
    """
    The axis, in body axes, that the apparent wind direction is measured around. The opposite
    direction is the up direction of the corrections, which is used for the heights and the angle
    corrections. The default is `(0, 0, -1)`, so that the direction is measured clockwise seen from
    above, and the up direction is `(0, 0, 1)`.
    """
    apparent_wind_reference_height: float = 10.0
    """
    The height, along the up direction of the corrections, where the apparent wind direction is
    measured. In Stormbird, the apparent wind direction is interpolated for each sail from the
    felt velocity at its control points.
    """

    def up_direction(self) -> SpatialVector:
        '''
        The up direction of the corrections, in body axes, i.e., the opposite of the rotation axis
        '''
        return self.rotation_axis.normalize() * -1.0

    def apparent_wind_direction(self, velocity: SpatialVector) -> float:
        '''
        The apparent wind direction of a felt velocity in body axes, i.e., the air velocity minus
        the velocity of the ship, measured from the reference direction around the rotation axis,
        i.e., in the plane normal to the axis, so the velocity along the axis does not change it.
        This is the direction that the corrections are looked up with.
        '''
        return self.reference_direction.signed_angle_around_axis(velocity, self.rotation_axis)
