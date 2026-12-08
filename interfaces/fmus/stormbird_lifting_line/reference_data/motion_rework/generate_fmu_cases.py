"""
Generates the FMU case files for the reference harness of the motion rework (see
`plans/motion_rework.md`, step 0 and "Verification", and `README.md` in this folder).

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

add_case(
    "fmu_finite_difference_ship_translation_controller",
    "Quasi-steady, two foils with controller, ship velocity as a translation along a 30 degree "
    "heading, roll, pitch and heave, finite difference velocities (first step Static, as always in "
    "the FMU), angles in radians.",
    "XYZ",
    {"sail_model": sail_model(g.line_force_model(g.TWO_FOILS), g.quasi_steady())},
    steps_with_inputs(times, lambda i, t: {
        **(WIND if i == 0 else {}),
        **({"local_wing_angle_1": 0.2, "local_wing_angle_2": 0.2} if i == 0 else {}),
        "controller_loading": 1.0,
        **pose_inputs(ship_motion, t),
    }),
)

add_case(
    "fmu_given_body_velocity_as_freestream_degrees",
    "Dynamic wake, two foils with controller, use_motion_velocity with body-fixed velocities "
    "(u, v, w and p, q, r), the linear velocity as freestream (zero translation), roll and pitch "
    "with a heading, angles in degrees.",
    "XYZ",
    {
        "sail_model": sail_model(g.line_force_model(g.TWO_FOILS), g.dynamic(g.LINEARIZED)),
        "angles_in_degrees": True,
        "use_motion_velocity": True,
        "motion_velocity_in_body_fixed_frame": True,
        "use_motion_velocity_linear_as_freestream": True,
    },
    steps_with_inputs(times, lambda i, t: {
        **(WIND_DEGREES if i == 0 else {}),
        **({"local_wing_angle_1": 12.0, "local_wing_angle_2": 12.0} if i == 0 else {}),
        "controller_loading": 1.0,
        **pose_inputs(oscillation_motion, t, degrees=True),
        **velocity_inputs(oscillation_motion, t, "XYZ", "Body", degrees=True),
    }),
)

add_case(
    "fmu_given_world_velocity",
    "Quasi-steady, two foils without controller, use_motion_velocity with world velocities, ship "
    "velocity as a translation along the heading, roll, pitch and heave, local wing angles from "
    "the input, changed once.",
    "XYZ",
    {
        "sail_model": sail_model(g.line_force_model(g.TWO_FOILS), g.quasi_steady(), controller=False),
        "use_motion_velocity": True,
    },
    steps_with_inputs(times, lambda i, t: {
        **(WIND if i == 0 else {}),
        **({"local_wing_angle_1": 0.2, "local_wing_angle_2": 0.15} if i == 0 else {}),
        **({"local_wing_angle_1": 0.25, "local_wing_angle_2": 0.2} if i == 10 else {}),
        **pose_inputs(ship_motion, t),
        **velocity_inputs(ship_motion, t, "XYZ", "World"),
    }),
)

across_pi_motion = g.Motion(
    translation=(g.Sine(rate=ship_speed), g.Sine(rate=0.3), g.ZERO),
    angles=(g.Sine(math.radians(3.0), 1.5), g.ZERO, g.Sine(offset=math.radians(175.0), rate=math.radians(10.0))),
)


def wrapped_pose_inputs(t):
    inputs = pose_inputs(across_pi_motion, t, degrees=True)
    # The heading input jumps from 180 to -180 degrees
    inputs["rotation_z"] = (inputs["rotation_z"] + 180.0) % 360.0 - 180.0
    return inputs


add_case(
    "fmu_moving_average_heading_across_pi",
    "Quasi-steady, two foils without controller, moving average filter with window 3, heading "
    "that crosses 180 degrees (the input jumps to -180), ship velocity as translation, finite "
    "difference velocities, angles in degrees, rotation type ZYX.",
    "ZYX",
    {
        "sail_model": sail_model(g.line_force_model(g.TWO_FOILS), g.quasi_steady(), controller=False),
        "angles_in_degrees": True,
        "input_moving_average_window_size": 3,
    },
    steps_with_inputs(times, lambda i, t: {
        **({"wind_velocity": 8.0, "wind_direction_coming_from": 120.0} if i == 0 else {}),
        **({"local_wing_angle_1": 10.0, "local_wing_angle_2": 10.0} if i == 0 else {}),
        **wrapped_pose_inputs(t),
    }),
)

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

add_case(
    "fmu_model_switch",
    "Two sail models (dynamic wake without controller, quasi-steady with controller), switching "
    "from the first to the second at step 8 and back at step 14, ship velocity as translation with "
    "roll and heading, finite difference velocities that must be continuous across the switch.",
    "XYZ",
    {
        "sail_model": [
            sail_model(g.line_force_model(g.TWO_FOILS), g.dynamic(g.LINEARIZED), controller=False),
            sail_model(g.line_force_model(g.TWO_FOILS), g.quasi_steady()),
        ],
    },
    steps_with_inputs(times, lambda i, t: {
        **(WIND if i == 0 else {}),
        **({"local_wing_angle_1": 0.2, "local_wing_angle_2": 0.2} if i == 0 else {}),
        **({"sail_model_index": 1} if i == 8 else {}),
        **({"sail_model_index": 0} if i == 14 else {}),
        "controller_loading": 1.0,
        **pose_inputs(ship_motion, t),
    }),
)

rotor_times = [0.0, 0.1, 0.25, 0.3, 0.4, 0.6, 0.65, 0.8, 1.0, 1.1, 1.15, 1.3, 1.5, 1.6, 1.8, 1.9]

add_case(
    "fmu_added_mass_variable_time_steps",
    "Quasi-steady, two rotor sails with added mass and gyroscopic moments, variable communication "
    "step sizes, ship velocity as translation with roll and heading, finite difference "
    "velocities.",
    "XYZ",
    {
        "sail_model": sail_model(
            g.line_force_model([
                g.straight_wing(-8.0, 0.0, 2.0, 12.0, 2.0, g.ROTOR, (1.0, 1.0), 2.0e4),
                g.straight_wing(8.0, 0.0, 2.0, 12.0, 2.0, g.ROTOR, (1.0, 1.0), 2.0e4),
            ]),
            g.quasi_steady(),
            controller=False,
        ),
    },
    steps_with_inputs(rotor_times, lambda i, t: {
        **(WIND if i == 0 else {}),
        **({"section_models_internal_state_1": 2.0, "section_models_internal_state_2": 2.0} if i == 0 else {}),
        **pose_inputs(ship_motion, t),
    }),
    expected_changes=[{"bug": 2, "step": 4}],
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
