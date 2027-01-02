"""Type stubs for pystormbird.line_force_model."""


class LineForceModel:
    def __init__(self, json_string: str) -> None: ...

    def circulation_strength(
        self, angles_of_attack: list[float], velocity: list[list[float]]
    ) -> list[float]:
        """The circulation strength from the angles of attack and the velocity at the control
        points, in world axes."""
        ...

    def angles_of_attack(self, velocity: list[list[float]]) -> list[float]:
        """The angle of attack at each control point, from the velocity at the control points, in
        world axes."""
        ...

    @property
    def ctrl_points(self) -> list[list[float]]: ...
    @property
    def reference_span_lines(self) -> list[list[list[list[float]]]]:
        """The span lines of each sail as given by the builder, in the body frame, before the
        local wing angles, as a list per sail of `[start, end]` pairs."""
        ...
    @property
    def pose_translation(self) -> list[float]:
        """The translation of the current pose of the body, in the world frame."""
        ...
    @property
    def pose_rotation(self) -> list[float]:
        """The rotation of the current pose of the body, as a unit quaternion `[w, x, y, z]`."""
        ...
    @property
    def wing_indices(self) -> list[list[int]]: ...
    @property
    def ctrl_point_spanwise_distance_non_dimensional(self) -> list[float]: ...
