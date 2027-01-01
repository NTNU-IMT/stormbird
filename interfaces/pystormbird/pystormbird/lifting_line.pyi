"""Type stubs for pystormbird.lifting_line."""

from typing import Literal

from pystormbird import AppliedMotion, SimulationResult, SingleSailResult
from .inflow_corrections import InflowCorrections
from .line_force_model import LineForceModel
from .wind import WindCondition, WindEnvironment


class SimulationSteady:
    """
    The lifting line simulation in the steady mode, for steady-state solutions: the sails are at a
    fixed pose, and move with a constant velocity, without any time history. Only quasi-steady
    simulation settings can be used; dynamic settings give an error when the simulation is built.
    """

    def __init__(self, setup_string: str) -> None: ...

    @property
    def line_force_model(self) -> LineForceModel: ...

    def set_local_wing_angles(self, local_wing_angles: list[float]) -> None: ...
    def internal_state(self) -> list[float]: ...
    def set_internal_state(self, internal_state: list[float]) -> None: ...
    def set_internal_state_linear(
        self, wing_index: int, locations: list[float], values: list[float]
    ) -> None: ...
    def set_internal_state_piecewise_constant(
        self, wing_index: int, boundaries: list[float], values: list[float]
    ) -> None: ...
    def get_freestream_velocity_points(self) -> list[list[float]]: ...
    def induced_velocities(self, points: list[list[float]]) -> list[list[float]]: ...
    def set_symmetry_condition(self, setup_string: str) -> None:
        """
        Replaces the symmetry condition of the wake, from a JSON string with the same format as the
        `symmetry_condition` in the wake settings, e.g., `'"Z"'`, `'"NoSymmetry"'` or
        `'{"Plane": {"point": {"x": 0, "y": 0, "z": 2}, "normal": {"x": 0, "y": 0, "z": 1}}}'`.
        With stormbird_setup: `json.dumps(symmetry_condition_value(condition))`.

        Can be called at any time, e.g., before each time step when the symmetry plane changes
        during a simulation. The condition replaces the old one completely, so a plane in the world
        frame stops a plane that followed the body. The plane is placed at the current pose, and is
        used from the next solution. The old condition is kept if the new one is not valid.
        """
        ...
    def symmetry_plane(self) -> tuple[list[float], list[float]] | None:
        """
        The current symmetry plane in the world frame (relative to the reference frame), as a point
        on the plane and the unit normal, or None if there is no symmetry.
        """
        ...
    def wake_as_vtk(self, binary: bool = True) -> bytes: ...
    def dynamic_wake_as_vtk(self, binary: bool = True) -> bytes:
        """Deprecated: use `wake_as_vtk`."""
        ...

    def set_pose(self, translation: list[float], rotation: list[float]) -> None:
        """Sets the pose of the sails, which is used by the following solutions.

        The pose is given by the translation and the rotation angles, in radians, with the rotation
        type of the line force model, and is applied at once.
        """
        ...

    def solve(
        self,
        *,
        freestream_velocity: list[list[float]],
        reference_frame_velocity: list[float] = ...,
    ) -> SimulationResult:
        """Solves for a steady-state condition.

        The sails are at rest relative to the reference frame, at the current pose, and move with
        `reference_frame_velocity`, e.g., the velocity of a ship (default zero).
        `freestream_velocity` is the air velocity relative to the ground (the true wind), at the
        points from `get_freestream_velocity_points`, i.e., the control points. A solution does not
        depend on earlier calls, and the time of the result is zero.
        """
        ...


class SimulationDynamic:
    """
    The lifting line simulation in the dynamic mode, for time-domain simulations, with a
    quasi-steady or a dynamic wake.
    """

    def __init__(self, setup_string: str) -> None: ...

    @property
    def line_force_model(self) -> LineForceModel: ...

    def set_motion(
        self,
        translation: list[float],
        rotation: list[float],
        *,
        body_velocity: Literal["static", "finite_difference", "given"] = "static",
        velocity_linear: list[float] | None = None,
        velocity_angular: list[float] | None = None,
        velocity_in_body_frame: bool = True,
    ) -> None:
        """Sets the motion of the sails for the next time step.

        The pose (translation and rotation angles, in radians) is applied at once, so that
        `get_freestream_velocity_points` returns the points at the new position. The velocities are
        applied in the next `do_step`, which also gives the time step for finite differences. A
        time step without a call to this method keeps the previous pose, with no velocity relative
        to the reference frame. Calling it more than once before a time step replaces the earlier
        values.

        `body_velocity` is "static" (no velocity relative to the reference frame),
        "finite_difference" (from the change in the pose since the previous time step) or "given".
        `velocity_linear` (the total velocity of the sails, including the reference frame
        velocity) and `velocity_angular` (the angular velocity vector) are required for "given",
        and not allowed otherwise. They are in the body fixed coordinate system if
        `velocity_in_body_frame` is True, e.g., (u, v, w) and (p, q, r) from a ship simulator, and
        converted with the rotation of the same call, and in the global coordinate system if it is
        False.

        The velocity of the reference frame is not part of the motion, but given to each
        `do_step`.
        """
        ...

    def motion_preview(
        self,
        time_step: float,
        reference_frame_velocity: list[float] = ...,
    ) -> AppliedMotion:
        """
        The motion that the next time step will have, with the given time step and reference frame
        velocity (default zero), without changing the state: the pending motion from `set_motion`,
        if any, with the velocities that `do_step` would find with the same arguments. E.g., to set
        the pose and the velocity of `InflowCorrections` that are applied to the freestream of the
        next time step, with `InflowCorrections.update_from_motion`.
        """
        ...

    def set_local_wing_angles(self, local_wing_angles: list[float]) -> None: ...
    def internal_state(self) -> list[float]: ...
    def set_internal_state(self, internal_state: list[float]) -> None: ...
    def set_internal_state_linear(
        self, wing_index: int, locations: list[float], values: list[float]
    ) -> None: ...
    def set_internal_state_piecewise_constant(
        self, wing_index: int, boundaries: list[float], values: list[float]
    ) -> None: ...
    def get_freestream_velocity_points(self) -> list[list[float]]: ...
    def induced_velocities(self, points: list[list[float]]) -> list[list[float]]: ...
    def set_symmetry_condition(self, setup_string: str) -> None:
        """
        Replaces the symmetry condition of the wake, from a JSON string with the same format as the
        `symmetry_condition` in the wake settings, e.g., `'"Z"'`, `'"NoSymmetry"'` or
        `'{"Plane": {"point": {"x": 0, "y": 0, "z": 2}, "normal": {"x": 0, "y": 0, "z": 1}}}'`.
        With stormbird_setup: `json.dumps(symmetry_condition_value(condition))`.

        Can be called at any time, e.g., before each time step when the symmetry plane changes
        during a simulation. The condition replaces the old one completely, so a plane in the world
        frame stops a plane that followed the body. The plane is placed at the current pose, and is
        used from the next solution. The old condition is kept if the new one is not valid.
        """
        ...
    def symmetry_plane(self) -> tuple[list[float], list[float]] | None:
        """
        The current symmetry plane in the world frame (relative to the reference frame), as a point
        on the plane and the unit normal, or None if there is no symmetry.
        """
        ...
    def wake_as_vtk(self, binary: bool = True) -> bytes: ...
    def dynamic_wake_as_vtk(self, binary: bool = True) -> bytes:
        """Deprecated: use `wake_as_vtk`."""
        ...

    def restart(self) -> None:
        """Restarts the simulation at the next time step.

        The wake is built again from the inflow of that step, the dynamic stall models and the
        solution of the previous time step are reset, and the history of the flow velocity starts
        again. The motion history is kept.
        """
        ...

    def do_step(
        self,
        *,
        time: float,
        time_step: float,
        freestream_velocity: list[list[float]],
        reference_frame_velocity: list[float] = ...,
    ) -> SimulationResult:
        """Steps the simulation forward in time by one time step.

        `freestream_velocity` is the air velocity relative to the ground (the true wind), in the
        global coordinate system, at the points from `get_freestream_velocity_points`.
        `reference_frame_velocity` is the velocity of the reference frame relative to the ground in
        this time step, e.g., the velocity of a ship (default zero, i.e., a frame fixed to the
        ground). It is not kept between the time steps, so it must be given in every call.
        """
        ...


class CompleteSailModelSteady:
    """
    The complete sail model in the steady mode, for steady-state conditions: the ship is at a
    fixed pose, and moves with a constant speed, without any time history.
    """

    def __init__(self, setup_string: str) -> None: ...

    def get_number_of_sails(self) -> int:
        """The number of sails in the model."""
        ...

    def has_controller(self) -> bool:
        """True if the model has a controller."""
        ...

    def true_wind_velocity(
        self,
        *,
        wind_condition: WindCondition,
        time: float
    ) -> list[list[float]]:
        """
        The true wind, i.e., the air velocity relative to the ground, at all the points where the
        freestream velocity is needed by the simulation, in the global coordinate system, without
        the inflow corrections. See `freestream_velocity` for the freestream that the simulation
        uses.
        """
        ...

    @property
    def inflow_corrections(self) -> InflowCorrections | None:
        """
        A copy of the inflow corrections of the model, if any, with the state of the last
        freestream, e.g., to look at the correction field with `correction_at`.
        """
        ...

    def freestream_velocity(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float
    ) -> list[list[float]]:
        """
        The freestream velocity of a steady simulation, at all the points where it is needed by
        the simulation, in the global coordinate system: the steady part of the true wind (without
        gusts), with the inflow corrections, if any, applied for the ship at rest relative to the
        reference frame, which moves with the ship velocity. This is the freestream that
        `simulate` uses with the same ship velocity.
        """
        ...

    def reference_frame_velocity_from_ship_speed(self, ship_velocity: float) -> list[float]:
        """
        The velocity of the reference frame, in the global coordinate system, for the given ship
        velocity. The ship moves along the thrust direction in the settings, rotated with the
        current pose and projected onto the horizontal plane.
        """
        ...

    def internal_state(self) -> list[float]: ...
    def local_wing_angles(self) -> list[float]: ...
    def set_local_wing_angles(self, local_wing_angles: list[float]) -> None: ...
    def set_internal_state(self, internal_state: list[float]) -> None: ...
    def set_internal_state_linear(
        self, wing_index: int, locations: list[float], values: list[float]
    ) -> None: ...
    def set_internal_state_piecewise_constant(
        self, wing_index: int, boundaries: list[float], values: list[float]
    ) -> None: ...
    def get_wind_environment(self) -> WindEnvironment: ...

    def set_pose(self, translation: list[float], rotation: list[float]) -> None:
        """
        Sets the pose of the ship, e.g., the heading and the heel, which is used by the following
        simulations. The pose is given by the translation and the rotation as Euler angles, with
        the rotation type of the model, and is relative to a reference frame that moves with the
        ship velocity of each simulation.
        """
        ...

    def simulate(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float,
        controller_loading: float
    ) -> SimulationResult:
        """Applies the controller and simulates a single steady state condition."""
        ...

    def simulate_optimal(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float,
        max_loading: float
    ) -> SimulationResult:
        """
        Runs multiple steady state simulations with different controller loadings, and returns the
        result with the highest effective power. That is, the power delivered by the thrust, minus
        the power that is used by the sails. The number of loadings that are tested is defined by
        the model settings.
        """
        ...

    def simulate_simple_output(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float,
        controller_loading: float
    ) -> list[SingleSailResult]:
        """
        Same as `simulate`, but the result is simplified to the total force and moment and the
        input power for each sail.
        """
        ...

    def simulate_optimal_simple_output(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float,
        max_loading: float
    ) -> list[SingleSailResult]:
        """
        Same as `simulate_optimal`, but the result is simplified to the total force and moment and
        the input power for each sail.
        """
        ...

    def simulate_with_reference_frame_velocity(
        self,
        *,
        wind_condition: WindCondition,
        reference_frame_velocity: list[float],
        controller_loading: float
    ) -> SimulationResult:
        """
        Same as `simulate`, but with the velocity of the reference frame given as a vector in the
        global coordinate system.
        """
        ...

    def simulate_optimal_with_reference_frame_velocity(
        self,
        *,
        wind_condition: WindCondition,
        reference_frame_velocity: list[float],
        max_loading: float
    ) -> SimulationResult:
        """
        Same as `simulate_optimal`, but with the velocity of the reference frame given as a vector
        in the global coordinate system. The delivered power is the thrust times the component of
        the velocity along the thrust direction.
        """
        ...


class CompleteSailModelDynamic:
    """
    The complete sail model in the dynamic mode, for time-domain simulations, also with
    quasi-steady models.
    """

    def __init__(self, setup_string: str) -> None: ...

    def get_number_of_sails(self) -> int:
        """The number of sails in the model."""
        ...

    def has_controller(self) -> bool:
        """True if the model has a controller."""
        ...

    def true_wind_velocity(
        self,
        *,
        wind_condition: WindCondition,
        time: float
    ) -> list[list[float]]:
        """
        The true wind, i.e., the air velocity relative to the ground, at all the points where the
        freestream velocity is needed by the simulation, in the global coordinate system, without
        the inflow corrections. See `freestream_velocity` for the freestream that the simulation
        uses.
        """
        ...

    @property
    def inflow_corrections(self) -> InflowCorrections | None:
        """
        A copy of the inflow corrections of the model, if any, with the state of the last
        freestream, e.g., to look at the correction field with `correction_at`.
        """
        ...

    def freestream_velocity(
        self,
        *,
        wind_condition: WindCondition,
        time: float,
        time_step: float,
        ship_velocity: float
    ) -> list[list[float]]:
        """
        The freestream velocity for the next time step, at all the points where it is needed by
        the simulation, in the global coordinate system: the true wind at the given time, with the
        inflow corrections, if any, applied with the motion that the next time step will use (the
        motion from `set_motion`, with the ship velocity, over the time step). This is the
        freestream that `do_step` uses with the same arguments, e.g., for
        `apply_controller_based_on_freestream`. The velocity of the ship and the motion of the
        sails are added by the simulation itself.
        """
        ...

    def reference_frame_velocity_from_ship_speed(self, ship_velocity: float) -> list[float]:
        """
        The velocity of the reference frame, in the global coordinate system, for the given ship
        velocity. The ship moves along the thrust direction in the settings, rotated with the
        current pose and projected onto the horizontal plane.
        """
        ...

    def internal_state(self) -> list[float]: ...
    def local_wing_angles(self) -> list[float]: ...
    def set_local_wing_angles(self, local_wing_angles: list[float]) -> None: ...
    def set_internal_state(self, internal_state: list[float]) -> None: ...
    def set_internal_state_linear(
        self, wing_index: int, locations: list[float], values: list[float]
    ) -> None: ...
    def set_internal_state_piecewise_constant(
        self, wing_index: int, boundaries: list[float], values: list[float]
    ) -> None: ...
    def get_wind_environment(self) -> WindEnvironment: ...

    def set_motion(
        self,
        translation: list[float],
        rotation: list[float],
        *,
        body_velocity: Literal["static", "finite_difference", "given"] = "static",
        velocity_linear: list[float] | None = None,
        velocity_angular: list[float] | None = None,
        velocity_in_body_frame: bool = True
    ) -> None:
        """
        Sets the motion of the sails for the next time step, with the same arguments as
        `SimulationDynamic.set_motion`. The reference frame velocity is set from the ship velocity
        in each call to the model. The pose is therefore relative to a reference
        frame that moves with the ship. Given velocities are still the total velocities of the ship
        relative to the ground, so the linear velocity must include the ship velocity.
        """
        ...

    def do_step(
        self,
        *,
        time: float,
        time_step: float,
        wind_condition: WindCondition,
        ship_velocity: float
    ) -> SimulationResult: ...

    def do_multiple_steps(
        self,
        *,
        end_time: float,
        time_step: float,
        wind_condition: WindCondition,
        ship_velocity: float
    ) -> list[SimulationResult]: ...

    def apply_controller_based_on_wind_condition(
        self,
        *,
        time: float,
        time_step: float,
        wind_condition: WindCondition,
        ship_velocity: float,
        controller_loading: float
    ) -> None: ...

    def apply_controller_based_on_freestream(
        self,
        *,
        time: float,
        time_step: float,
        loading: float,
        ship_velocity: float,
        freestream_velocity: list[list[float]]
    ) -> None:
        """
        Applies the controller based on a freestream velocity, e.g., from `freestream_velocity`.
        The `ship_velocity` is the speed of the ship, which gives the velocity of the reference
        frame used for the apparent wind. The new settings are used in the next `do_step`, and
        `time_step` is the length of that step, which the rate limits of the controller are applied
        over.
        """
        ...

    def apply_controller_based_on_simulation_result(
        self,
        *,
        time: float,
        time_step: float,
        loading: float,
        simulation_result: SimulationResult
    ) -> None:
        """
        Applies the controller based on the flow measured in a simulation result. The new settings
        are first used in the next time step, so `time_step` must be the length of the next step,
        which the rate limits of the controller are applied over.
        """
        ...
