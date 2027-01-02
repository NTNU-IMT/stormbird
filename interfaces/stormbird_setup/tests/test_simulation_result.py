"""
Copyright (C) 2027, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

Tests of the helpers for simulation results, and of the inflow corrections computed from a
simulation result, with the result in the body frame and in the world frame.
"""

import math
from typing import Any

import pytest

from stormbird_setup.spatial_vector import SpatialVector
from stormbird_setup.simulation_result import (
    body_ctrl_points,
    result_frame,
    world_ctrl_points,
)
from stormbird_setup.inflow_corrections.inflow_corrections import InflowCorrectionsSingleDirection
from stormbird_setup.wind import PowerModel, WindCondition, WindEnvironment


BODY_CTRL_POINTS = [
    SpatialVector(x=10.0, y=0.0, z=5.0),
    SpatialVector(x=10.0, y=0.0, z=15.0),
    SpatialVector(x=-20.0, y=2.0, z=5.0),
    SpatialVector(x=-20.0, y=2.0, z=15.0),
]

MEASURED_VELOCITY = [
    SpatialVector(x=-9.0, y=2.0, z=0.1),
    SpatialVector(x=-10.5, y=1.5, z=0.0),
    SpatialVector(x=-8.0, y=2.5, z=-0.2),
    SpatialVector(x=-11.0, y=1.0, z=0.3),
]

TRANSLATION = SpatialVector(x=3.0, y=-4.0, z=2.0)


def _as_dict(vector: SpatialVector) -> dict[str, float]:
    return {"x": vector.x, "y": vector.y, "z": vector.z}


def _result(
    ctrl_points: list[SpatialVector],
    rotation: dict[str, float],
    translation: SpatialVector,
    frame: str | None,
) -> dict[str, Any]:
    '''
    The fields of a simulation result that are used by the helpers and the inflow corrections, in
    the same format as the JSON files from Stormbird
    '''
    result: dict[str, Any] = {
        "ctrl_points": [_as_dict(point) for point in ctrl_points],
        "solver_input_ctrl_points_velocity": [_as_dict(v) for v in MEASURED_VELOCITY],
        "wing_indices": [{"start": 0, "end": 2}, {"start": 2, "end": 4}],
        "motion": {
            "pose": {
                "rotation": rotation,
                "translation": _as_dict(translation),
            },
        },
    }

    if frame is not None:
        result["frame"] = frame

    return result


IDENTITY = {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0}


def _rotation_around_axis(angle: float, axis: SpatialVector) -> dict[str, float]:
    axis = axis.normalize()
    s = math.sin(0.5 * angle)

    return {"w": math.cos(0.5 * angle), "x": s * axis.x, "y": s * axis.y, "z": s * axis.z}


def _assert_points_close(actual: list[SpatialVector], expected: list[SpatialVector]) -> None:
    assert len(actual) == len(expected)

    for a, e in zip(actual, expected):
        assert (a - e).length() < 1e-12 * max(1.0, e.length())


def test_a_result_without_the_frame_is_in_the_body_frame() -> None:
    result = _result(BODY_CTRL_POINTS, IDENTITY, TRANSLATION, None)

    assert result_frame(result) == "Body"

    _assert_points_close(body_ctrl_points(result), BODY_CTRL_POINTS)


def test_an_unknown_frame_is_an_error() -> None:
    result = _result(BODY_CTRL_POINTS, IDENTITY, TRANSLATION, "Ground")

    with pytest.raises(ValueError):
        result_frame(result)


def test_control_points_are_transformed_between_the_frames() -> None:
    '''
    The control points in the world frame are `R x + t`, with the pose of the result, and the body
    control points of a world result are the original body control points
    '''
    rotation = _rotation_around_axis(0.7, SpatialVector(x=0.2, y=-0.3, z=1.0))

    body_result = _result(BODY_CTRL_POINTS, rotation, TRANSLATION, "Body")

    world_points = world_ctrl_points(body_result)

    # A rotation around the z-axis of 90 degrees, as an independent check of the rotation
    quarter_turn = _result(
        BODY_CTRL_POINTS, _rotation_around_axis(0.5 * math.pi, SpatialVector(z=1.0)), TRANSLATION, "Body"
    )

    _assert_points_close(
        world_ctrl_points(quarter_turn),
        [SpatialVector(x=-p.y, y=p.x, z=p.z) + TRANSLATION for p in BODY_CTRL_POINTS]
    )

    world_result = _result(world_points, rotation, TRANSLATION, "World")

    assert result_frame(world_result) == "World"

    _assert_points_close(world_ctrl_points(world_result), world_points)
    _assert_points_close(body_ctrl_points(world_result), BODY_CTRL_POINTS)
    _assert_points_close(body_ctrl_points(body_result), BODY_CTRL_POINTS)


def _corrections(result: dict[str, Any]) -> InflowCorrectionsSingleDirection:
    wind_environment = WindEnvironment()

    # The wind varies with the height
    wind_condition = WindCondition(
        direction_coming_from = math.radians(30.0),
        velocity_variation = PowerModel(reference_velocity = 8.0),
    )

    return InflowCorrectionsSingleDirection.from_simulation_result(
        result,
        wind_environment,
        wind_condition,
        ship_velocity = 5.0,
    )


def test_inflow_corrections_are_the_same_in_the_body_and_the_world_frame() -> None:
    '''
    The inflow corrections from a result with a translated body are the same whether the result is
    in the body frame, or in the world frame, as the results written by the actuator line. The
    heights are measured from the body origin in both cases.
    '''
    body_result = _result(BODY_CTRL_POINTS, IDENTITY, TRANSLATION, "Body")
    old_body_result = _result(BODY_CTRL_POINTS, IDENTITY, TRANSLATION, None)

    world_result = _result(
        [point + TRANSLATION for point in BODY_CTRL_POINTS], IDENTITY, TRANSLATION, "World"
    )

    body_corrections = _corrections(body_result)

    assert body_corrections.height_values == pytest.approx([p.z for p in BODY_CTRL_POINTS])

    for other in (_corrections(world_result), _corrections(old_body_result)):
        assert other.height_values == pytest.approx(body_corrections.height_values)
        assert other.magnitude_corrections == pytest.approx(body_corrections.magnitude_corrections)
        assert other.angle_corrections == pytest.approx(body_corrections.angle_corrections)
        assert other.wing_indices == body_corrections.wing_indices

    # The undisturbed wind varies with the height, so the translation changes the corrections
    not_translated = _corrections(_result(BODY_CTRL_POINTS, IDENTITY, SpatialVector(), "Body"))

    assert not_translated.magnitude_corrections != pytest.approx(
        body_corrections.magnitude_corrections
    )


def test_a_rotated_body_is_an_error() -> None:
    rotation = _rotation_around_axis(0.1, SpatialVector(z=1.0))

    with pytest.raises(ValueError):
        _corrections(_result(BODY_CTRL_POINTS, rotation, TRANSLATION, "Body"))


def test_results_from_pystormbird_store_the_frame() -> None:
    '''
    The results from the lifting line simulations are in the body frame, and `to_world` gives a
    result in the world frame, which is not converted again
    '''
    pytest.importorskip("pystormbird")

    from pystormbird.lifting_line import SimulationSteady # type: ignore[import-untyped, unused-ignore]
    from stormbird_setup.line_force_model import LineForceModelBuilder, WingBuilder
    from stormbird_setup.section_models import SectionModel, Foil
    from stormbird_setup.lifting_line import SimulationBuilder, QuasiSteadySettings

    line_force_model = LineForceModelBuilder(nr_sections = 8)

    line_force_model.add_wing_builder(
        WingBuilder(
            section_points = [SpatialVector(z=2.0), SpatialVector(z=12.0)],
            chord_vectors = [SpatialVector(x=3.0), SpatialVector(x=3.0)],
            section_model = SectionModel(model = Foil()),
        )
    )

    setup = SimulationBuilder(
        line_force_model = line_force_model,
        simulation_settings = QuasiSteadySettings(),
    )

    simulation = SimulationSteady(setup.to_json_string())
    simulation.set_pose(TRANSLATION.as_list(), [0.0, 0.0, 0.3])

    freestream = [[8.0, 1.0, 0.0] for _ in simulation.get_freestream_velocity_points()]

    result = simulation.solve(freestream_velocity = freestream)

    world = result.to_world()

    assert result.frame == "Body"
    assert world.frame == "World"
    assert world.to_world().frame == "World"
    assert world.to_world().ctrl_points == world.ctrl_points
    assert world.ctrl_points != result.ctrl_points
