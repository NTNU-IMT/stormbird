"""Type stubs for pystormbird.lifting_line."""

from typing import Literal

from pystormbird import SimulationResult, SingleSailResult
from .line_force_model import LineForceModel
from .wind import WindCondition, WindEnvironment


class Simulation:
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
        reference_frame_velocity: list[float] | None = None,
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

        `reference_frame_velocity` is the velocity of the reference frame, e.g., a constant ship
        velocity. The value is kept until it is changed, and None keeps the current value.
        """
        ...

    @property
    def reference_frame_velocity(self) -> list[float]:
        """The current velocity of the reference frame, in the global coordinate system.

        A new value given to `set_motion` is only used, and returned, from the next time step.
        """
        ...

    def reset_previous_circulation_strength(self) -> None: ...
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

    def do_step(
        self,
        *,
        time: float,
        time_step: float,
        freestream_velocity: list[list[float]]
    ) -> SimulationResult: ...

    def induced_velocities(self, points: list[list[float]]) -> list[list[float]]: ...
    def wake_as_vtk(self, binary: bool = True) -> bytes: ...
    def dynamic_wake_as_vtk(self, binary: bool = True) -> bytes:
        """Deprecated: use `wake_as_vtk`."""
        ...


class CompleteSailModel:
    def __init__(self, setup_string: str) -> None: ...

    def get_number_of_sails(self) -> int:
        """The number of sails in the model."""
        ...

    def simulate_optimal_steady_state_condition(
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

    def simulate_steady_state_condition(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float,
        controller_loading: float
    ) -> SimulationResult:
        """Applies the controller and simulates a single steady state condition."""
        ...

    def simulate_steady_state_condition_simple_output(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float,
        controller_loading: float
    ) -> list[SingleSailResult]:
        """
        Same as `simulate_steady_state_condition`, but the result is simplified to the total force
        and moment and the input power for each sail.
        """
        ...

    def simulate_optimal_steady_state_condition_simple_output(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float,
        max_loading: float
    ) -> list[SingleSailResult]:
        """
        Same as `simulate_optimal_steady_state_condition`, but the result is simplified to the
        total force and moment and the input power for each sail.
        """
        ...

    def apply_controller_based_on_wind_condition(
        self,
        *,
        time: float,
        time_step: float,
        wind_condition: WindCondition,
        ship_velocity: float,
        controller_loading: float
    ) -> None: ...

    def freestream_velocity(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity: float,
        time: float,
        time_step: float
    ) -> list[list[float]]:
        """
        The freestream velocity at all the points where it is needed by the simulation. That is,
        the apparent wind, including the effect of the ship velocity and inflow corrections.

        `time_step` is the time step of the next `do_step`. It is only used when the motion of the
        sails is set with finite difference velocities, to compute the velocity of the sails, which
        is part of the apparent wind direction used for the inflow corrections.
        """
        ...

    def apply_controller_based_on_freestream(
        self,
        *,
        time: float,
        time_step: float,
        loading: float,
        freestream_velocity: list[list[float]]
    ) -> None: ...

    def apply_controller_based_on_simulation_result(
        self,
        *,
        time: float,
        time_step: float,
        loading: float,
        simulation_result: SimulationResult
    ) -> None: ...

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

    def has_controller(self) -> bool:
        """True if the model has a controller."""
        ...

    def ship_velocity_vector(self, ship_velocity: float) -> list[float]:
        """
        The velocity vector of the ship for the given ship velocity. The ship is assumed to move in
        the opposite direction of the `zero_direction_vector` in the wind environment.
        """
        ...

    def simulate_steady_state_condition_with_ship_velocity_vector(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity_vector: list[float],
        controller_loading: float
    ) -> SimulationResult:
        """Same as `simulate_steady_state_condition`, but with the ship velocity as a vector."""
        ...

    def simulate_optimal_steady_state_condition_with_ship_velocity_vector(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity_vector: list[float],
        max_loading: float
    ) -> SimulationResult:
        """
        Same as `simulate_optimal_steady_state_condition`, but with the ship velocity as a vector.
        The delivered power is the thrust times the component of the ship velocity along the thrust
        direction in the settings.
        """
        ...

    def freestream_velocity_with_ship_velocity_vector(
        self,
        *,
        wind_condition: WindCondition,
        ship_velocity_vector: list[float],
        time: float,
        time_step: float
    ) -> list[list[float]]:
        """Same as `freestream_velocity`, but with the ship velocity as a vector."""
        ...

    def do_step_with_ship_velocity_vector(
        self,
        *,
        time: float,
        time_step: float,
        wind_condition: WindCondition,
        ship_velocity_vector: list[float]
    ) -> SimulationResult:
        """Same as `do_step`, but with the ship velocity as a vector."""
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
