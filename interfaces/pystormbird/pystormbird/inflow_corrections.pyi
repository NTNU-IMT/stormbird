"""Type stubs for pystormbird.inflow_corrections."""

from pystormbird import AppliedMotion
from .line_force_model import LineForceModel


class InflowCorrections:
    """
    Empirical corrections of a velocity field around a set of sails, for the disturbances from a
    ship, e.g., from the deck and the superstructure.

    The corrections are defined in a frame that follows the ship, with a pose and a linear
    velocity that must be set before the velocity is corrected, and act on the air velocity
    relative to the linear velocity of the ship (not the rotation). The tabulated correction of
    each sail is applied at its control points, and goes smoothly to no correction away from the
    sail, with a weight that depends on the distance to the span lines of the sail.

    The structure is independent of the simulations: the pose and the velocity are not
    synchronized automatically. In the complete sail model, this is done in each step. When the
    corrections are used with a simulation directly, the typical use for each step is:

    1. `update_from_motion(motion, ctrl_points_air_velocity)`, with the motion of the step (e.g.,
       `SimulationDynamic.motion_preview(time_step, reference_frame_velocity)`) and the
       uncorrected air velocity at the control points, i.e., the first points of
       `get_freestream_velocity_points`,
    2. `correct_velocity(points, air_velocity)` for all the freestream points, and give the result
       to the simulation.
    """

    def __init__(self, setup_string: str, wing_span_lines: list[list[list[list[float]]]]) -> None:
        """
        Creates the inflow corrections from a JSON string, with the same format as the
        `inflow_corrections` of a complete sail model, for a set of sails given by the start and
        end point of each span line of each sail, in the frame of the corrections (the body frame
        of the ship). The control points are the mid points of the span lines.
        """
        ...

    @staticmethod
    def from_line_force_model(setup_string: str, line_force_model: LineForceModel) -> "InflowCorrections":
        """
        Creates the inflow corrections for the reference span lines of a line force model, as in
        the complete sail model. The pose is set to the pose of the line force model.
        """
        ...

    @property
    def nr_wings(self) -> int: ...
    @property
    def nr_ctrl_points(self) -> int: ...
    @property
    def ctrl_points(self) -> list[list[float]]:
        """The control points of all sails, in the frame of the corrections."""
        ...
    @property
    def up_direction(self) -> list[float]:
        """The up direction of the corrections, in the frame of the corrections."""
        ...
    @property
    def pose_translation(self) -> list[float]: ...
    @property
    def pose_rotation(self) -> list[float]:
        """The rotation of the pose, as a unit quaternion `[w, x, y, z]`."""
        ...

    def set_pose(self, translation: list[float], rotation: list[float]) -> None:
        """
        Sets the pose of the frame of the corrections, i.e., of the ship: the translation of the
        origin in the world frame, and the rotation as a unit quaternion `[w, x, y, z]`, e.g.,
        `AppliedMotion.translation` and `AppliedMotion.rotation`, or
        `LineForceModel.pose_translation` and `LineForceModel.pose_rotation`.
        """
        ...

    @property
    def linear_velocity(self) -> list[float]: ...

    def set_linear_velocity(self, linear_velocity: list[float]) -> None:
        """
        Sets the total linear velocity of the ship, relative to the ground, in world axes. The
        corrections act on the air velocity minus this velocity.
        """
        ...

    @property
    def wing_apparent_wind_directions(self) -> list[float]:
        """The current apparent wind direction of each sail, in radians."""
        ...

    def update_apparent_wind_directions(self, ctrl_points_air_velocity: list[list[float]]) -> None:
        """
        Updates the apparent wind direction of each sail from the uncorrected air velocity at the
        control points, in world axes, with the current pose and linear velocity.
        """
        ...

    def set_wing_apparent_wind_directions(self, directions: list[float]) -> None:
        """Sets the apparent wind direction of each sail directly, in radians."""
        ...

    def update_from_motion(
        self, motion: AppliedMotion, ctrl_points_air_velocity: list[list[float]]
    ) -> None:
        """
        Sets the pose and the linear velocity from the motion of a time step, and updates the
        apparent wind directions from the uncorrected air velocity at the control points, in world
        axes, as the complete sail model does in each step.
        """
        ...

    def correction_at(self, point: list[float]) -> tuple[float, float]:
        """The magnitude factor and the angle (radians) of the correction at a point in the world
        frame."""
        ...

    def correct_velocity(
        self, points: list[list[float]], air_velocity: list[list[float]]
    ) -> list[list[float]]:
        """
        The corrected air velocity at a set of points in the world frame, from the uncorrected air
        velocity relative to the ground, in world axes, with the current pose, linear velocity and
        apparent wind directions.
        """
        ...
