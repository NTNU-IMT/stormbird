"""
Generates the FMU case files of the steady FMU for the reference harness of the motion rework (see
`plans/motion_rework.md`, step 0 and "Verification", and `README.md` in this folder).

The two steady-state cases were made for the steady state mode of the single lifting line FMU, with
its parameters and inputs, before it was split into a steady and a dynamic FMU
(`plans/simulation_mode.md`, step 1f). This is the part of its case generator that made them; the
harness of the steady FMU maps them to the new parameters and inputs.

The case files are the source of truth. This script only documents how they were made. It reuses
the motion and model helpers of the stormbird case generator, and needs no external packages:

    python generate_fmu_cases.py
"""

import importlib.util
import json
import math
from pathlib import Path

HERE = Path(__file__).parent
CASES_DIR = HERE / "cases"

STORMBIRD_GENERATOR = (
    HERE.parents[4] / "stormbird" / "src" / "lifting_line" / "tests" / "reference_data" /
    "motion_rework" / "generate_cases.py"
)

spec = importlib.util.spec_from_file_location("generate_cases", STORMBIRD_GENERATOR)
g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)

CASES = []


def add_case(name, description, rotation_type, parameters, steps, expected_changes=None):
    CASES.append({
        "name": name,
        "description": description,
        "rotation_type": rotation_type,
        "parameters": parameters,
        "steps": steps,
        "expected_changes": expected_changes or [],
    })


def sail_model(lfm, settings, controller=True, corrections=False):
    return g.complete_sail_model(lfm, settings, inflow_corrections=corrections, with_controller=controller)


def steps_with_inputs(times, inputs_at):
    """`inputs_at(i, t)` gives the inputs that are set before step i. The FMU keeps the value of
    an input until it is set again"""
    steps = []
    for i, t in enumerate(times):
        time_step = times[1] - times[0] if i == 0 else times[i] - times[i - 1]
        steps.append({"time": t, "time_step": time_step, "inputs": inputs_at(i, t)})
    return steps


def pose_inputs(motion, t, degrees=False):
    translation, angles = motion.pose(t)
    if degrees:
        angles = [math.degrees(a) for a in angles]
    return {
        "translation_x": translation[0], "translation_y": translation[1], "translation_z": translation[2],
        "rotation_x": angles[0], "rotation_y": angles[1], "rotation_z": angles[2],
    }


def velocity_inputs(motion, t, rotation_type, frame, degrees=False):
    linear, angular = motion.total_velocities(t, rotation_type, frame)
    if degrees:
        angular = [math.degrees(a) for a in angular]
    return {
        "motion_velocity_linear_x": linear[0], "motion_velocity_linear_y": linear[1],
        "motion_velocity_linear_z": linear[2],
        "motion_velocity_angular_x": angular[0], "motion_velocity_angular_y": angular[1],
        "motion_velocity_angular_z": angular[2],
    }


WIND = {"wind_velocity": 8.0, "wind_direction_coming_from": math.radians(70.0)}
WIND_DEGREES = {"wind_velocity": 8.0, "wind_direction_coming_from": 70.0}

heading = math.radians(30.0)
ship_speed = 5.0

# Ship velocity along the heading as a translation, with roll and a heading
ship_motion = g.Motion(
    translation=(g.Sine(rate=-ship_speed * math.cos(heading)), g.Sine(rate=-ship_speed * math.sin(heading)), g.Sine(0.2, 2.5)),
    angles=(g.Sine(math.radians(4.0), 2.0), g.Sine(math.radians(1.5), 3.0, 0.5), g.Sine(offset=heading)),
)

# The same rotations, with the ship velocity as reference frame velocity and zero translation, as
# required by use_motion_velocity_linear_as_freestream in the current FMU (a translation would be
# counted twice: in the finite difference velocity of the sails and in the freestream)
oscillation_motion = g.Motion(
    translation=(g.ZERO, g.ZERO, g.ZERO),
    angles=(g.Sine(math.radians(4.0), 2.0), g.Sine(math.radians(1.5), 3.0, 0.5), g.Sine(offset=heading)),
    reference_frame_velocity=g.heading_velocity(ship_speed),
)

times = g.uniform_times(20, 0.1)


steady_pose = {
    "translation_x": 0.0, "translation_y": 0.0, "translation_z": 0.0,
    "rotation_x": math.radians(3.0), "rotation_y": 0.0, "rotation_z": math.radians(20.0),
    "motion_velocity_linear_x": -6.0 * math.cos(math.radians(20.0)),
    "motion_velocity_linear_y": -6.0 * math.sin(math.radians(20.0)),
    "motion_velocity_linear_z": 0.0,
}

for optimize, name, changes in [
    (False, "fmu_steady_state_rotated_pose", []),
    (True, "fmu_steady_state_optimize_loading_rotated_pose", [{"bug": 8, "step": 8}]),
]:
    add_case(
        name,
        "Steady-state mode" + (" with optimized loading" if optimize else "") + ", quasi-steady, two "
        "foils with controller, a pose with roll and a heading of 20 degrees, ship velocity from the "
        "linear velocity input in world axes, three wind conditions." + (
            " The optimal loading is expected to change with the thrust direction in the body "
            "frame." if optimize else ""),
        "XYZ",
        {
            "sail_model": sail_model(g.line_force_model(g.TWO_FOILS), g.quasi_steady()),
            "steady_state": True,
            "steady_state_optimize_loading": optimize,
        },
        steps_with_inputs([0.0, 1.0, 2.0], lambda i, t: {
            **[WIND, {"wind_direction_coming_from": math.radians(-60.0)},
               {"wind_velocity": 11.0, "wind_direction_coming_from": math.radians(140.0)}][i],
            "controller_loading": 1.0,
            **steady_pose,
        }),
        expected_changes=changes,
    )


def main():
    CASES_DIR.mkdir(exist_ok=True)

    for case in CASES:
        with open(CASES_DIR / f"{case['name']}.json", "w", newline="\n") as f:
            json.dump(case, f, indent=1)
            f.write("\n")

    print(f"Wrote {len(CASES)} FMU cases to {CASES_DIR}")


if __name__ == "__main__":
    main()
