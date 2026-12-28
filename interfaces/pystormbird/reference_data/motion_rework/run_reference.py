"""
Python (pystormbird) part of the reference harness of the motion rework (see
`plans/motion_rework.md`, step 0 and "Verification", and `README.md` in this folder).

Runs the cases of the stormbird harness through pystormbird, and writes or compares the outputs in
the neutral output format. This script is the Python test adapter: it is the only part that is
rewritten when the Python API changes.

    python -I run_reference.py generate     # writes reference/*.json (only at the tagged commit)
    python -I run_reference.py compare      # compares with reference/*.json

Run it with a Python where pystormbird is built from the local crates, and from a folder where the
`pystormbird` source folder is not on the path (`-I` makes sure that the folder of the script and the
current folder are not used for imports). Only plain Python and pystormbird are needed.
"""

import json
import math
import sys
from pathlib import Path

from pystormbird.lifting_line import SimulationDynamic, CompleteSailModelSteady, CompleteSailModelDynamic
from pystormbird.wind import WindCondition

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
CASES_DIR = REPO / "stormbird" / "src" / "lifting_line" / "tests" / "reference_data" / "motion_rework" / "cases"
REFERENCE_DIR = HERE / "reference"

FORMAT_VERSION = 1
OUTPUT_SYSTEMS = ["Body", "Global"]
RELATIVE_TOLERANCE = 1e-9
ZERO_TOLERANCE = 1e-12

# ------------------------------------------------------------------------------------------------
# Adapter (`SimulationDynamic.set_motion`, same mapping as adapter.rs in the stormbird harness)
# ------------------------------------------------------------------------------------------------


def runs_in_python(case):
    """Only complete sail model cases without any motion are run, as the mapping of the motion of
    the complete sail model cases is only implemented in the Rust adapter"""
    if case["kind"] == "Simulation":
        return True
    return all(step["motion"] is None and "local_wing_angles" not in step for step in case["steps"])


def prepare_setup(case):
    setup = json.loads(json.dumps(case["setup"]))
    lfm = setup["line_force_model"] if case["kind"] == "Simulation" else setup["lifting_line_simulation"]["line_force_model"]
    lfm["rotation_type"] = case["rotation_type"]
    if case["kind"] != "Simulation":
        move_inflow_corrections(setup)
    return json.dumps(setup)


def move_inflow_corrections(setup):
    """The inflow corrections were in the wind environment when the cases were made. Since the
    inflow corrections rework (`plans/inflow_corrections_rework.md`), they are a separate part of the
    complete sail model, with a width. A width of one chord (3 m) gives exactly the tabulated values
    at the control points, as the sails are 16 m apart. The same as in the Rust adapter."""
    wind_environment = setup.get("wind_environment")
    if not isinstance(wind_environment, dict) or "inflow_corrections" not in wind_environment:
        return
    inflow_corrections = wind_environment.pop("inflow_corrections")
    inflow_corrections["width"] = 3.0
    setup["inflow_corrections"] = inflow_corrections


def freestream_at(freestream, point):
    if "Uniform" in freestream:
        return list(freestream["Uniform"])
    p = freestream["PowerLaw"]
    factor = (point[2] / p["reference_height"]) ** p["exponent"] if point[2] > 0.0 else 0.0
    return [v * factor for v in p["velocity"]]


def apply_motion(simulation, step, reference_frame_velocity):
    """Applies the inputs of a step, and returns the reference frame velocity of the step. In the
    cases, it is kept until a step sets a new value, while the library takes it as an argument to
    each time step."""
    if "local_wing_angles" in step:
        simulation.set_local_wing_angles(step["local_wing_angles"])
    if "internal_states" in step:
        simulation.set_internal_state(step["internal_states"])

    motion = step["motion"]

    # A time step without motion keeps the previous pose, with no velocity relative to the
    # reference frame
    if motion is None:
        return reference_frame_velocity

    if motion["reference_frame_velocity"] is not None:
        reference_frame_velocity = motion["reference_frame_velocity"]

    body_velocity = motion["body_velocity"]
    velocity = {}

    if body_velocity == "Static":
        velocity["body_velocity"] = "static"
    elif body_velocity == "FiniteDifference":
        velocity["body_velocity"] = "finite_difference"
    else:
        given = body_velocity["Given"]
        velocity = {
            "body_velocity": "given",
            "velocity_linear": given["linear"],
            "velocity_angular": given["angular"],
            "velocity_in_body_frame": given["frame"] == "Body",
        }

    simulation.set_motion(
        motion["translation"],
        motion["rotation"],
        **velocity,
    )

    return reference_frame_velocity


def record(body_result, time, model=None):
    """The outputs of a time step for both output coordinate systems: `Body` from the result, which
    is always in the body frame, and `Global` from the result converted with `to_world`"""
    world_result = body_result.to_world()
    return {
        "Body": record_in_frame(body_result, world_result, time, model),
        "Global": record_in_frame(world_result, world_result, time, model),
    }


def record_in_frame(result, world_result, time, model):
    values = {}
    values["force_total"] = [list(v.total) for v in result.integrated_forces]
    values["force_circulatory"] = [list(v.circulatory) for v in result.integrated_forces]
    values["force_sectional_drag"] = [list(v.sectional_drag) for v in result.integrated_forces]
    values["force_added_mass"] = [list(v.added_mass) for v in result.integrated_forces]
    values["moment_total"] = [list(v.total) for v in result.integrated_moments]
    values["moment_gyroscopic"] = [list(v.gyroscopic) for v in result.integrated_moments]
    values["sectional_force_total"] = [list(v) for v in result.sectional_forces.total]
    values["circulation"] = [[v] for v in result.force_input.circulation_strength]
    values["angles_of_attack"] = [[v] for v in result.force_input.angles_of_attack]
    values["felt_velocity"] = [list(v) for v in result.force_input.velocity]
    values["acceleration"] = [list(v) for v in result.force_input.acceleration]
    # The control points are in world axes in both outputs
    values["ctrl_points_world"] = [list(v) for v in world_result.ctrl_points]
    values["input_power"] = [[v] for v in result.input_power]
    if model is not None:
        values["local_wing_angles"] = [[v] for v in model.local_wing_angles()]
        values["internal_state"] = [[v] for v in model.internal_state()]
    return {"time": time, "values": values}


def run_simulation_case(case):
    simulation = SimulationDynamic(prepare_setup(case))
    outputs = []

    reference_frame_velocity = case["initial_reference_frame_velocity"]

    for step in case["steps"]:
        reference_frame_velocity = apply_motion(simulation, step, reference_frame_velocity)

        # The freestream is the true wind, as the velocity of the reference frame is given
        # separately
        freestream = [
            freestream_at(case["freestream"], point)
            for point in simulation.get_freestream_velocity_points()
        ]

        result = simulation.do_step(
            time=step["time"],
            time_step=step["time_step"],
            freestream_velocity=freestream,
            reference_frame_velocity=reference_frame_velocity,
        )
        outputs.append(record(result, step["time"]))

    return outputs


def ship_speed(model, reference_frame_velocity, case_name):
    """The ship speed of a complete sail model case, from the velocity of the reference frame in
    the case, which must be along the direction of the ship (same as adapter.rs)"""
    length = sum(v**2 for v in reference_frame_velocity)**0.5
    if length == 0.0:
        return 0.0

    direction = model.reference_frame_velocity_from_ship_speed(1.0)
    speed = sum(u * d for u, d in zip(reference_frame_velocity, direction))
    error = sum((speed * d - u)**2 for u, d in zip(reference_frame_velocity, direction))**0.5

    if error > 1e-9 * length:
        raise ValueError(
            f"The reference frame velocity of the case {case_name}, {reference_frame_velocity}, is "
            f"not along the direction of the ship, {direction}"
        )

    return speed


def run_complete_sail_model_case(case):
    # The model is steady if all steps are steady-state calls, and dynamic if all steps are time
    # steps, as each class only has the methods of its mode
    is_time_step = ["DoStep" in step["action"] for step in case["steps"]]

    if all(is_time_step):
        model = CompleteSailModelDynamic(prepare_setup(case))
    elif not any(is_time_step):
        model = CompleteSailModelSteady(prepare_setup(case))
    else:
        raise ValueError(f"The case {case['name']} mixes time steps and steady-state calls")

    ship_velocity = ship_speed(model, case["initial_reference_frame_velocity"], case["name"])
    outputs = []

    for step in case["steps"]:
        if "internal_states" in step:
            model.set_internal_state(step["internal_states"])

        wind = step.get("wind_condition", case.get("wind_condition"))
        wind_condition = WindCondition.new_constant(
            direction_coming_from=wind["direction_coming_from"], velocity=wind["velocity"]
        )

        time, time_step = step["time"], step["time_step"]
        action = step["action"]

        if "DoStep" in action:
            controller = action["DoStep"]["controller"]

            if controller is not None and controller["source"] == "Freestream":
                freestream = model.freestream_velocity(wind_condition=wind_condition, time=time)
                model.apply_controller_based_on_freestream(
                    time=time, time_step=time_step, loading=controller["loading"],
                    ship_velocity=ship_velocity, freestream_velocity=freestream
                )

            result = model.do_step(
                time=time, time_step=time_step, wind_condition=wind_condition,
                ship_velocity=ship_velocity
            )

            if controller is not None and controller["source"] == "SimulationResult":
                model.apply_controller_based_on_simulation_result(
                    time=time, time_step=time_step, loading=controller["loading"],
                    simulation_result=result
                )
        elif "SteadyState" in action:
            result = model.simulate(
                wind_condition=wind_condition, ship_velocity=ship_velocity,
                controller_loading=action["SteadyState"]["loading"]
            )
        else:
            result = model.simulate_optimal(
                wind_condition=wind_condition, ship_velocity=ship_velocity,
                max_loading=action["OptimalSteadyState"]["max_loading"]
            )

        outputs.append(record(result, time, model))

    return outputs


def run_case(case):
    run = run_simulation_case if case["kind"] == "Simulation" else run_complete_sail_model_case
    steps = run(case)
    return {
        "case": case["name"],
        "format_version": FORMAT_VERSION,
        "outputs": {system: [step[system] for step in steps] for system in OUTPUT_SYSTEMS},
    }

# ------------------------------------------------------------------------------------------------
# Comparison (same rules as output.rs in the stormbird harness)
# ------------------------------------------------------------------------------------------------

GROUPS = {
    "force_total": "force", "force_circulatory": "force", "force_sectional_drag": "force",
    "force_added_mass": "force", "sectional_force_total": "sectional_force",
    "moment_total": "moment", "moment_gyroscopic": "moment", "circulation": "circulation",
    "angles_of_attack": "angle", "local_wing_angles": "angle", "felt_velocity": "velocity",
    "acceleration": "acceleration", "ctrl_points_world": "position", "input_power": "power",
    "internal_state": "internal_state",
}


def magnitude(entry):
    return math.sqrt(sum(v * v for v in entry))


def compare(reference, new):
    errors = []
    for system, reference_steps in reference["outputs"].items():
        new_steps = new["outputs"][system]
        if len(new_steps) != len(reference_steps):
            errors.append(f"{reference['case']} ({system}): wrong number of steps")
            continue

        scale = {}
        for step in reference_steps:
            for name, entries in step["values"].items():
                group = GROUPS[name]
                scale[group] = max([scale.get(group, 0.0)] + [magnitude(e) for e in entries])

        times = [step["time"] for step in reference_steps]
        min_dt = min([b - a for a, b in zip(times, times[1:]) if b - a > 0.0], default=None)
        if min_dt is not None and "acceleration" in scale:
            scale["acceleration"] = max(scale["acceleration"], scale.get("velocity", 0.0) / min_dt)

        for i_step, (reference_step, new_step) in enumerate(zip(reference_steps, new_steps)):
            for name, reference_entries in reference_step["values"].items():
                group_scale = scale[GROUPS[name]]
                tolerance = RELATIVE_TOLERANCE * group_scale if group_scale > 0.0 else ZERO_TOLERANCE
                for a, b in zip(reference_entries, new_step["values"][name]):
                    difference = magnitude([x - y for x, y in zip(a, b)])
                    if not difference <= tolerance:
                        errors.append(
                            f"{reference['case']} ({system}): {name} differs by {difference:e} in "
                            f"step {i_step}, tolerance {tolerance:e}"
                        )
    return errors


def read_cases():
    cases = [json.loads(path.read_text()) for path in sorted(CASES_DIR.glob("*.json"))]
    return [case for case in cases if runs_in_python(case)]


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "compare"

    if mode == "generate":
        REFERENCE_DIR.mkdir(exist_ok=True)
        for case in read_cases():
            with open(REFERENCE_DIR / f"{case['name']}.json", "w", newline="\n") as f:
                json.dump(run_case(case), f)
                f.write("\n")
        print(f"Generated the Python reference for {len(read_cases())} cases")
    elif mode == "compare":
        errors = []
        cases = read_cases()
        for case in cases:
            reference = json.loads((REFERENCE_DIR / f"{case['name']}.json").read_text())
            errors.extend(compare(reference, run_case(case)))
        if errors:
            print(f"{len(errors)} differences from the reference:")
            print("\n".join(errors))
            sys.exit(1)
        print(f"All {len(cases)} cases match the Python reference")
    else:
        raise ValueError(f"Unknown mode {mode}")


if __name__ == "__main__":
    main()
