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

from pystormbird.lifting_line import Simulation, CompleteSailModel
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
# Rotation helpers (the same convention as RotationType in stormath)
# ------------------------------------------------------------------------------------------------

AXIS_INDEX = {"X": 0, "Y": 1, "Z": 2}


def axis_rotation(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    if axis == "X":
        return [[1, 0, 0], [0, c, -s], [0, s, c]]
    if axis == "Y":
        return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rotation_matrix(angles, rotation_type):
    r = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    for axis in rotation_type:
        r = mat_mul(axis_rotation(axis, angles[AXIS_INDEX[axis]]), r)
    return r


def mat_t_vec(m, v):
    return [sum(m[j][i] * v[j] for j in range(3)) for i in range(3)]


def sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]

# ------------------------------------------------------------------------------------------------
# Adapter (API from before the motion rework, same mapping as adapter.rs in the stormbird harness)
# ------------------------------------------------------------------------------------------------


def runs_in_python(case):
    """The complete sail model has no motion setters in pystormbird, so only complete sail model
    cases without any motion are run"""
    if case["kind"] == "Simulation":
        return True
    return all(step["motion"] is None and "local_wing_angles" not in step for step in case["steps"])


def prepare_setup(case, output_system):
    setup = json.loads(json.dumps(case["setup"]))
    lfm = setup["line_force_model"] if case["kind"] == "Simulation" else setup["lifting_line_simulation"]["line_force_model"]
    lfm["rotation_type"] = case["rotation_type"]
    lfm["output_coordinate_system"] = output_system
    return json.dumps(setup)


def freestream_at(freestream, point):
    if "Uniform" in freestream:
        return list(freestream["Uniform"])
    p = freestream["PowerLaw"]
    factor = (point[2] / p["reference_height"]) ** p["exponent"] if point[2] > 0.0 else 0.0
    return [v * factor for v in p["velocity"]]


def apply_motion(simulation, step, state, rotation_type):
    if "local_wing_angles" in step:
        simulation.set_local_wing_angles(step["local_wing_angles"])
    if "internal_states" in step:
        simulation.set_internal_state(step["internal_states"])

    zero = [0.0, 0.0, 0.0]
    motion = step["motion"]

    if motion is None:
        simulation.set_velocity_linear(zero, in_body_fixed_frame=False)
        simulation.set_velocity_angular(zero, in_body_fixed_frame=False)
        return

    if motion["reference_frame_velocity"] is not None:
        state["u_ref"] = motion["reference_frame_velocity"]

    body_velocity = motion["body_velocity"]

    if body_velocity == "FiniteDifference":
        simulation.set_translation_and_rotation_with_finite_difference_for_the_velocity(
            step["time_step"], motion["translation"], motion["rotation"]
        )
        return

    simulation.set_translation_only(motion["translation"])
    simulation.set_rotation_only(motion["rotation"])

    if body_velocity == "Static":
        simulation.set_velocity_linear(zero, in_body_fixed_frame=False)
        simulation.set_velocity_angular(zero, in_body_fixed_frame=False)
        return

    given = body_velocity["Given"]

    if given["frame"] == "World":
        simulation.set_velocity_linear(sub(given["linear"], state["u_ref"]), in_body_fixed_frame=False)
        simulation.set_velocity_angular(given["angular"], in_body_fixed_frame=False)
    else:
        r = rotation_matrix(motion["rotation"], rotation_type)
        u_ref_body = mat_t_vec(r, state["u_ref"])
        simulation.set_velocity_linear(sub(given["linear"], u_ref_body), in_body_fixed_frame=True)
        simulation.set_velocity_angular(given["angular"], in_body_fixed_frame=True)


def record(result, time, model=None):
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
    values["ctrl_points_world"] = [list(v) for v in result.ctrl_points]
    values["input_power"] = [[v] for v in result.input_power]
    if model is not None:
        values["local_wing_angles"] = [[v] for v in model.local_wing_angles()]
        values["internal_state"] = [[v] for v in model.internal_state()]
    return {"time": time, "values": values}


def run_simulation_case(case, output_system):
    simulation = Simulation(prepare_setup(case, output_system))
    state = {"u_ref": case["initial_reference_frame_velocity"]}
    outputs = []

    for step in case["steps"]:
        apply_motion(simulation, step, state, case["rotation_type"])

        freestream = [
            sub(freestream_at(case["freestream"], point), state["u_ref"])
            for point in simulation.get_freestream_velocity_points()
        ]

        result = simulation.do_step(time=step["time"], time_step=step["time_step"], freestream_velocity=freestream)
        outputs.append(record(result, step["time"]))

    return outputs


def run_complete_sail_model_case(case, output_system):
    model = CompleteSailModel(prepare_setup(case, output_system))
    u_ref = case["initial_reference_frame_velocity"]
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
                freestream = model.freestream_velocity_with_ship_velocity_vector(
                    wind_condition=wind_condition, ship_velocity_vector=u_ref, time=time
                )
                model.apply_controller_based_on_freestream(
                    time=time, time_step=time_step, loading=controller["loading"],
                    freestream_velocity=freestream
                )

            result = model.do_step_with_ship_velocity_vector(
                time=time, time_step=time_step, wind_condition=wind_condition,
                ship_velocity_vector=u_ref
            )

            if controller is not None and controller["source"] == "SimulationResult":
                model.apply_controller_based_on_simulation_result(
                    time=time, time_step=time_step, loading=controller["loading"],
                    simulation_result=result
                )
        elif "SteadyState" in action:
            result = model.simulate_steady_state_condition_with_ship_velocity_vector(
                wind_condition=wind_condition, ship_velocity_vector=u_ref,
                controller_loading=action["SteadyState"]["loading"]
            )
        else:
            result = model.simulate_optimal_steady_state_condition_with_ship_velocity_vector(
                wind_condition=wind_condition, ship_velocity_vector=u_ref,
                max_loading=action["OptimalSteadyState"]["max_loading"]
            )

        outputs.append(record(result, time, model))

    return outputs


def run_case(case):
    run = run_simulation_case if case["kind"] == "Simulation" else run_complete_sail_model_case
    return {
        "case": case["name"],
        "format_version": FORMAT_VERSION,
        "outputs": {system: run(case, system) for system in OUTPUT_SYSTEMS},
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
