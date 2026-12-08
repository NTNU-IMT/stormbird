"""
Generates the case files for the reference harness of the motion rework (see
`plans/motion_rework.md`, step 0 and "Verification").

The case files are the source of truth. This script only documents how they were made, and is not
needed to run the tests. Run it from any directory with a plain Python 3 installation (no external
packages):

    python generate_cases.py

Each case is written to `cases/<name>.json`. The format is described in `README.md`. The motion
is described with the semantics of the *new* motion input (`MotionInput` in the plan), so that the
case files do not have to change when the API changes; the test adapter translates them into calls
to the API of the current code.
"""

import json
import math
from pathlib import Path

CASES_DIR = Path(__file__).parent / "cases"

# ------------------------------------------------------------------------------------------------
# Small vector and rotation helpers
# ------------------------------------------------------------------------------------------------

def add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]

def sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]

def scale(a, s):
    return [a[0] * s, a[1] * s, a[2] * s]

def mat_vec(m, v):
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]

def mat_t_vec(m, v):
    return [sum(m[j][i] * v[j] for j in range(3)) for i in range(3)]

def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

def axis_rotation(axis, angle):
    c = math.cos(angle)
    s = math.sin(angle)
    if axis == "X":
        return [[1, 0, 0], [0, c, -s], [0, s, c]]
    if axis == "Y":
        return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]

AXIS_INDEX = {"X": 0, "Y": 1, "Z": 2}
UNIT = {"X": [1.0, 0.0, 0.0], "Y": [0.0, 1.0, 0.0], "Z": [0.0, 0.0, 1.0]}

def rotation_matrix(angles, rotation_type):
    """Rotation matrix for angles around the x, y and z axes, applied around the fixed axes in the
    order given by the rotation type, e.g., XYZ gives R = Rz Ry Rx (as `RotationType` in stormath)"""
    r = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    for axis in rotation_type:
        r = mat_mul(axis_rotation(axis, angles[AXIS_INDEX[axis]]), r)
    return r

def angular_velocity_world(angles, angle_rates, rotation_type):
    """Angular velocity vector in world axes, from the angles and their time derivatives. With
    R = R_C R_B R_A: omega = a_C' e_C + R_C (a_B' e_B) + R_C R_B (a_A' e_A)"""
    omega = [0.0, 0.0, 0.0]
    outer = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    for axis in reversed(rotation_type):
        rate = angle_rates[AXIS_INDEX[axis]]
        omega = add(omega, scale(mat_vec(outer, UNIT[axis]), rate))
        outer = mat_mul(outer, axis_rotation(axis, angles[AXIS_INDEX[axis]]))
    return omega

# ------------------------------------------------------------------------------------------------
# Motion descriptions
# ------------------------------------------------------------------------------------------------

class Sine:
    """a sin(w t + phase) + offset, with its derivative"""
    def __init__(self, amplitude=0.0, period=1.0, phase=0.0, offset=0.0, rate=0.0):
        self.a = amplitude
        self.w = 2.0 * math.pi / period
        self.phase = phase
        self.offset = offset
        self.rate = rate  # Additional constant rate, i.e., offset + rate t

    def value(self, t):
        return self.a * math.sin(self.w * t + self.phase) + self.offset + self.rate * t

    def derivative(self, t):
        return self.a * self.w * math.cos(self.w * t + self.phase) + self.rate

ZERO = Sine()

class Motion:
    """Analytical motion: translation and angles as functions of time, and the reference frame
    velocity (world axes) as a function of time"""
    def __init__(self, translation=(ZERO, ZERO, ZERO), angles=(ZERO, ZERO, ZERO),
                 reference_frame_velocity=lambda t, angles: [0.0, 0.0, 0.0]):
        self.translation = translation
        self.angles = angles
        self.reference_frame_velocity = reference_frame_velocity

    def pose(self, t):
        return [f.value(t) for f in self.translation], [f.value(t) for f in self.angles]

    def u_ref(self, t):
        return self.reference_frame_velocity(t, [f.value(t) for f in self.angles])

    def total_velocities(self, t, rotation_type, frame):
        """Total velocity of the body origin relative to the ground, and the angular velocity,
        in the given frame ("Body" or "World")"""
        angles = [f.value(t) for f in self.angles]
        rates = [f.derivative(t) for f in self.angles]
        linear_world = add([f.derivative(t) for f in self.translation], self.u_ref(t))
        angular_world = angular_velocity_world(angles, rates, rotation_type)

        if frame == "World":
            return linear_world, angular_world

        r = rotation_matrix(angles, rotation_type)
        return mat_t_vec(r, linear_world), mat_t_vec(r, angular_world)

def motion_steps(motion, rotation_type, times, body_velocity, set_reference_frame_velocity,
                 frame="Body"):
    """Motion input for each time step. `body_velocity` is "Static", "FiniteDifference" or "Given".
    `set_reference_frame_velocity` gives `Some` (the value at that time) in every step if true,
    and `None` otherwise"""
    steps = []
    for t in times:
        translation, angles = motion.pose(t)

        if body_velocity == "Given":
            linear, angular = motion.total_velocities(t, rotation_type, frame)
            velocity = {"Given": {"linear": linear, "angular": angular, "frame": frame}}
        else:
            velocity = body_velocity

        steps.append({
            "translation": translation,
            "rotation": angles,
            "body_velocity": velocity,
            "reference_frame_velocity": motion.u_ref(t) if set_reference_frame_velocity else None,
        })
    return steps

def uniform_times(nr_steps, time_step, start=0.0):
    return [start + i * time_step for i in range(nr_steps)]

def steps_from(times, motions, extra=None):
    """Combines times and motions into steps. The time step of each step is the time since the
    previous step, and the first time step is equal to the second"""
    steps = []
    for i, t in enumerate(times):
        if i == 0:
            time_step = times[1] - times[0]
        else:
            time_step = times[i] - times[i - 1]
        step = {"time": t, "time_step": time_step, "motion": motions[i] if motions else None}
        if extra is not None:
            step.update(extra(i, t))
        steps.append(step)
    return steps

# ------------------------------------------------------------------------------------------------
# Model building blocks (JSON of the builders in the current code; `rotation_type` is set by the
# adapter and must not be given here. The adapter at the tagged commit also set
# `output_coordinate_system`, which was removed in step 6 of the rework)
# ------------------------------------------------------------------------------------------------

def vec(v):
    return {"x": v[0], "y": v[1], "z": v[2]}

FOIL = {"SingleElementFoil": {}}
ROTOR = {"RotatingCylinder": {}}

def wing(points, chords, section_model=FOIL, added_mass=None, gyroscopic_inertia=None):
    w = {
        "section_points": [vec(p) for p in points],
        "chord_vectors": [vec(c) for c in chords],
        "section_model": section_model,
    }
    if added_mass is not None:
        w["added_mass"] = {"normal_coefficient": added_mass[0], "chordwise_coefficient": added_mass[1]}
    if gyroscopic_inertia is not None:
        w["gyroscopic_moment"] = {"moment_of_inertia": gyroscopic_inertia}
    return w

def straight_wing(x, y, z_bottom, height, chord, section_model=FOIL, added_mass=None,
                  gyroscopic_inertia=None):
    return wing(
        [[x, y, z_bottom], [x, y, z_bottom + height]],
        [[chord, 0.0, 0.0]] * 2,
        section_model, added_mass, gyroscopic_inertia
    )

def line_force_model(wings, nr_sections=6, local_wing_angles=None, internal_states=None,
                     translation=None, rotation=None):
    lfm = {"wing_builders": wings, "nr_sections": nr_sections}
    if local_wing_angles is not None:
        lfm["local_wing_angles"] = local_wing_angles
    if internal_states is not None:
        lfm["internal_states"] = internal_states
    if translation is not None:
        lfm["translation"] = vec(translation)
    if rotation is not None:
        lfm["rotation"] = vec(rotation)
    return lfm

# Iterative solvers always run a fixed number of iterations (zero tolerances), so that round-off
# differences can not change the number of iterations, which would give differences far above
# round-off in the comparison.
def iterative_solver(iterations=30, damping=0.1):
    return {
        "Iterative": {
            "max_iterations_per_time_step": iterations,
            "damping_factor": damping,
            "residual_tolerance_absolute": 0.0,
            "strength_difference_tolerance": 0.0,
        }
    }

LINEARIZED = {"Linearized": {}}

def quasi_steady(solver=LINEARIZED, symmetry="NoSymmetry"):
    return {"QuasiSteady": {"solver": solver, "wake": {"symmetry_condition": symmetry}}}

def quasi_steady_iterative(symmetry="NoSymmetry"):
    return {
        "QuasiSteady": {
            "solver": {
                "Iterative": {
                    "max_iterations_per_time_step": 30,
                    "damping_factor": 0.1,
                    "residual_tolerance_absolute": 0.0,
                    "strength_difference_tolerance": 0.0,
                }
            },
            "wake": {"symmetry_condition": symmetry},
        }
    }

def dynamic(solver=None, symmetry="NoSymmetry", nr_panels=25):
    return {
        "Dynamic": {
            "solver": solver if solver is not None else iterative_solver(),
            "wake": {
                "nr_panels_per_line_element": nr_panels,
                "symmetry_condition": symmetry,
                "ratio_of_wake_affected_by_induced_velocities": 0.5,
            },
        }
    }

def at_pose(lfm, motion, t):
    """Sets the initial pose in the builder to the pose of the motion at time t. With t one time
    step before the first step, the finite difference velocities of the first step are the same as
    in the following steps, rather than a spike from the default (identity) builder pose"""
    translation, angles = motion.pose(t)
    lfm["translation"] = vec(translation)
    lfm["rotation"] = vec(angles)
    return lfm

def simulation_setup(lfm, settings):
    return {"line_force_model": lfm, "simulation_settings": settings}

# ------------------------------------------------------------------------------------------------
# Cases
# ------------------------------------------------------------------------------------------------

CASES = []

def add_case(name, description, kind, rotation_type, setup, steps, freestream=None,
             initial_reference_frame_velocity=(0.0, 0.0, 0.0), wind_condition=None,
             expected_changes=None, single_precision_check=True):
    case = {
        "name": name,
        "description": description,
        "kind": kind,
        "rotation_type": rotation_type,
        "initial_reference_frame_velocity": list(initial_reference_frame_velocity),
        "setup": setup,
        "steps": steps,
        "expected_changes": expected_changes or [],
    }
    if freestream is not None:
        case["freestream"] = freestream
    if wind_condition is not None:
        case["wind_condition"] = wind_condition
    if not single_precision_check:
        case["single_precision_check"] = False
    CASES.append(case)

def heading_velocity(speed, heading_index=2):
    """Reference frame velocity for a ship that sails with `speed` in the negative body x-direction
    (the default sailing direction), with the heading given by the angle around the z-axis"""
    def u_ref(t, angles):
        psi = angles[heading_index]
        return [-speed * math.cos(psi), -speed * math.sin(psi), 0.0]
    return u_ref

def constant_velocity(v):
    return lambda t, angles: list(v)

TWO_FOILS = [
    straight_wing(-8.0, 0.0, 2.0, 10.0, 3.0),
    straight_wing(8.0, 0.0, 2.0, 10.0, 3.0),
]

ONE_FOIL = [straight_wing(0.0, 0.0, 2.0, 10.0, 3.0)]

TRUE_WIND = {"Uniform": [1.0, 4.0, 0.0]}

# --- Roll with heading, the three ways of giving the body velocity ------------------------------

roll_heading_motion = Motion(
    translation=(ZERO, ZERO, Sine(0.3, 2.5)),
    angles=(Sine(math.radians(4.0), 2.0), Sine(math.radians(2.0), 3.0, 0.5), Sine(offset=math.radians(30.0))),
    reference_frame_velocity=heading_velocity(6.0),
)

times = uniform_times(25, 0.1)

for body_velocity, frame, suffix, description in [
    ("FiniteDifference", "Body", "finite_difference", "finite difference velocities"),
    ("Given", "World", "given_world", "given velocities in world axes"),
    ("Given", "Body", "given_body", "given velocities in body axes"),
]:
    add_case(
        f"qs_roll_heading_{suffix}",
        f"Quasi-steady, two foils, roll, pitch and heave with a 30 degree heading, ship velocity as "
        f"reference frame velocity (set in every step), {description}.",
        "Simulation", "XYZ",
        simulation_setup(at_pose(line_force_model(TWO_FOILS, local_wing_angles=[0.2, 0.2]), roll_heading_motion, -0.1), quasi_steady()),
        steps_from(times, motion_steps(roll_heading_motion, "XYZ", times, body_velocity, True, frame)),
        freestream=TRUE_WIND,
        initial_reference_frame_velocity=roll_heading_motion.u_ref(0.0),
    )

# --- Ship velocity as reference frame velocity vs as translation --------------------------------

ship_velocity = [-6.0, 0.0, 0.0]
times = uniform_times(30, 0.2)

add_case(
    "dyn_ship_velocity_as_reference_frame",
    "Dynamic wake, one foil, constant ship velocity only through the initial reference frame "
    "velocity, no motion input at all. Same physics as dyn_ship_velocity_as_translation.",
    "Simulation", "XYZ",
    simulation_setup(line_force_model(ONE_FOIL, local_wing_angles=[0.1]), dynamic(LINEARIZED)),
    steps_from(times, None),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=ship_velocity,
)

translation_motion = Motion(translation=(Sine(rate=ship_velocity[0]), ZERO, ZERO))

add_case(
    "dyn_ship_velocity_as_translation",
    "Dynamic wake, one foil, constant ship velocity as a translation with finite difference "
    "velocities, zero reference frame velocity. Same physics as "
    "dyn_ship_velocity_as_reference_frame, with the wake given relative to the ground.",
    "Simulation", "XYZ",
    simulation_setup(at_pose(line_force_model(ONE_FOIL, local_wing_angles=[0.1]), translation_motion, -0.2), dynamic(LINEARIZED)),
    steps_from(times, motion_steps(translation_motion, "XYZ", times, "FiniteDifference", False)),
    freestream=TRUE_WIND,
)

# --- Dynamic wake with rotations, several rotation types ----------------------------------------

times = uniform_times(25, 0.1)

pitch_motion = Motion(
    angles=(ZERO, Sine(math.radians(6.0), 1.5), ZERO),
    reference_frame_velocity=constant_velocity([-5.0, 0.0, 0.0]),
)

add_case(
    "dyn_pitch_yzx_finite_difference",
    "Dynamic wake with the iterative solver, two foils, pitch oscillation, rotation type YZX, "
    "finite difference velocities, constant reference frame velocity set in the first step only.",
    "Simulation", "YZX",
    simulation_setup(at_pose(line_force_model(TWO_FOILS, local_wing_angles=[0.15, 0.1]), pitch_motion, -0.1), dynamic()),
    steps_from(times, [
        dict(m, reference_frame_velocity=(m["reference_frame_velocity"] if i == 0 else None))
        for i, m in enumerate(motion_steps(pitch_motion, "YZX", times, "FiniteDifference", True))
    ]),
    freestream=TRUE_WIND,
)

yaw_rate = 0.2
yaw_motion = Motion(
    angles=(ZERO, ZERO, Sine(rate=yaw_rate)),
    reference_frame_velocity=heading_velocity(5.0),
)

add_case(
    "dyn_yaw_rate_zyx_given_body",
    "Dynamic wake, one foil, constant yaw rate with a ship velocity that follows the heading, i.e., "
    "a time-varying reference frame velocity, rotation type ZYX, given body velocities.",
    "Simulation", "ZYX",
    simulation_setup(at_pose(line_force_model(ONE_FOIL, local_wing_angles=[0.2]), yaw_motion, -0.1), dynamic()),
    steps_from(times, motion_steps(yaw_motion, "ZYX", times, "Given", True, "Body")),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=yaw_motion.u_ref(0.0),
)

combined_motion = Motion(
    translation=(Sine(0.4, 3.0), Sine(0.3, 2.0), Sine(0.2, 2.5, 1.0)),
    angles=(Sine(math.radians(7.0), 2.0), Sine(math.radians(3.0), 1.7, 0.3), Sine(math.radians(4.0), 4.0, offset=math.radians(-20.0))),
    reference_frame_velocity=constant_velocity([-5.0, -1.0, 0.0]),
)

add_case(
    "dyn_combined_symmetry_xzy_finite_difference",
    "Dynamic wake with a symmetry plane at z = 0, two foils 1 m above the plane, combined "
    "translation and rotation, rotation type XZY, finite difference velocities.",
    "Simulation", "XZY",
    simulation_setup(
        at_pose(line_force_model([
            straight_wing(-8.0, 0.0, 1.0, 10.0, 3.0),
            straight_wing(8.0, 0.0, 1.0, 10.0, 3.0),
        ], local_wing_angles=[0.15, 0.1]), combined_motion, -0.1),
        dynamic(symmetry="Z"),
    ),
    steps_from(times, motion_steps(combined_motion, "XZY", times, "FiniteDifference", True)),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=combined_motion.u_ref(0.0),
)

add_case(
    "qs_combined_symmetry_yxz_given_world",
    "Quasi-steady with the iterative solver and a symmetry plane at z = 0, two foils above the "
    "plane, combined translation and rotation, rotation type YXZ, given world velocities.",
    "Simulation", "YXZ",
    simulation_setup(at_pose(line_force_model(TWO_FOILS, local_wing_angles=[0.15, 0.1]), combined_motion, -0.1), quasi_steady_iterative("Z")),
    steps_from(times, motion_steps(combined_motion, "YXZ", times, "Given", True, "World")),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=combined_motion.u_ref(0.0),
)

# --- Added mass and gyroscopic moments ----------------------------------------------------------

rotor_motion = Motion(
    translation=(ZERO, Sine(0.3, 2.0), Sine(0.4, 1.8)),
    angles=(Sine(math.radians(6.0), 2.0), Sine(math.radians(3.0), 1.6, 0.7), Sine(offset=math.radians(10.0))),
    reference_frame_velocity=heading_velocity(4.0),
)

add_case(
    "qs_rotor_added_mass_gyroscopic_zxy",
    "Quasi-steady, two rotor sails with added mass (C_n = C_c = 1) and gyroscopic moments, roll, "
    "pitch, sway and heave with a heading, rotation type ZXY, finite difference velocities.",
    "Simulation", "ZXY",
    simulation_setup(
        at_pose(line_force_model([
            straight_wing(-8.0, 0.0, 2.0, 12.0, 2.0, ROTOR, (1.0, 1.0), 2.0e4),
            straight_wing(8.0, 0.0, 2.0, 12.0, 2.0, ROTOR, (1.0, 1.0), 2.0e4),
        ], internal_states=[2.0, 2.0]), rotor_motion, -0.1),
        quasi_steady(),
    ),
    steps_from(times, motion_steps(rotor_motion, "ZXY", times, "FiniteDifference", True)),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=rotor_motion.u_ref(0.0),
)

surge_heave_motion = Motion(
    translation=(Sine(0.5, 2.0), ZERO, Sine(0.4, 1.5)),
    reference_frame_velocity=constant_velocity([-5.0, 0.0, 0.0]),
)

add_case(
    "dyn_foil_added_mass_changing_wing_angle_given_body",
    "Dynamic wake, one foil with added mass (C_n = 1, C_c = 0.03), surge and heave, a local wing "
    "angle that changes in every step (straight wing, so no motion velocity from it), given body "
    "velocities.",
    "Simulation", "XYZ",
    simulation_setup(at_pose(line_force_model([straight_wing(0.0, 0.0, 2.0, 10.0, 3.0, FOIL, (1.0, 0.03))]), surge_heave_motion, -0.1), dynamic()),
    steps_from(
        times,
        motion_steps(surge_heave_motion, "XYZ", times, "Given", True, "Body"),
        extra=lambda i, t: {"local_wing_angles": [0.1 + 0.05 * math.sin(2.0 * math.pi * t / 1.2)]},
    ),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=[-5.0, 0.0, 0.0],
)

# --- Raked and multi-wing setups with wing angles -----------------------------------------------

raked_wing = wing(
    [[8.0, 0.0, 2.0], [9.5, 1.0, 12.0]],
    [[3.0, 0.0, -0.45]] * 2,
)

add_case(
    "qs_raked_and_straight_wings_roll_finite_difference",
    "Quasi-steady, a straight foil and a raked (straight, but inclined) foil with non-zero wing "
    "angles that change once, roll and heading, finite difference velocities. The default wing "
    "rotation axis must give the same results as today. The builder has the identity pose, so the "
    "first step has a large velocity from the finite difference against the builder pose, as "
    "documented.",
    "Simulation", "XYZ",
    simulation_setup(
        line_force_model([straight_wing(-8.0, 0.0, 2.0, 10.0, 3.0), raked_wing], local_wing_angles=[0.2, 0.15]),
        quasi_steady(),
    ),
    steps_from(
        times,
        motion_steps(roll_heading_motion, "XYZ", times, "FiniteDifference", True),
        extra=lambda i, t: {"local_wing_angles": [0.25, 0.2]} if i == 10 else {},
    ),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=roll_heading_motion.u_ref(0.0),
)

# --- Steps without motion, and Static input -----------------------------------------------------

def static_then_none(i, m):
    if i == 0:
        return dict(m, body_velocity="Static")
    if 5 <= i < 10:
        return None
    return m

add_case(
    "dyn_static_first_step_and_steps_without_motion",
    "Dynamic wake, one foil, initial pose in the builder, a Static first step that moves the wing "
    "into place, finite difference velocities, and steps 5-9 without any motion input (no motion "
    "relative to the reference frame, pose kept).",
    "Simulation", "XYZ",
    simulation_setup(
        line_force_model(ONE_FOIL, local_wing_angles=[0.1], translation=[1.0, 2.0, 0.5], rotation=[0.0, 0.0, 0.3]),
        dynamic(LINEARIZED),
    ),
    steps_from(times, [
        static_then_none(i, m)
        for i, m in enumerate(motion_steps(combined_motion, "XYZ", times, "FiniteDifference", True))
    ]),
    freestream=TRUE_WIND,
)

# --- Cases that are expected to change with a bug fix -------------------------------------------

times = [0.0, 0.1, 0.25, 0.3, 0.4, 0.6, 0.65, 0.8, 1.0, 1.1, 1.15, 1.3, 1.5, 1.6, 1.8, 1.9]

add_case(
    "bug2_added_mass_non_uniform_time_steps",
    "Quasi-steady, rotor sail with added mass, heave and roll with non-uniform time steps.",
    "Simulation", "XYZ",
    simulation_setup(
        at_pose(line_force_model([straight_wing(0.0, 0.0, 2.0, 12.0, 2.0, ROTOR, (1.0, 1.0))], internal_states=[1.5]), rotor_motion, -0.1),
        quasi_steady(),
    ),
    steps_from(times, motion_steps(rotor_motion, "XYZ", times, "Given", True, "Body")),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=rotor_motion.u_ref(0.0),
    expected_changes=[{"bug": 2, "step": 4}],
)

near_pi_motion = Motion(angles=(Sine(rate=-(math.pi - 1.0e-3)), ZERO, ZERO))
times = uniform_times(4, 1.0)

add_case(
    "bug1_rotation_close_to_half_turn",
    "Quasi-steady, rotor sail with gyroscopic moment, rotation around x of almost -pi in each "
    "time step, finite difference velocities.",
    "Simulation", "XYZ",
    simulation_setup(
        at_pose(line_force_model([straight_wing(0.0, 0.0, 2.0, 12.0, 2.0, ROTOR, None, 2.0e4)], internal_states=[1.5]), near_pi_motion, -1.0),
        quasi_steady(),
    ),
    steps_from(times, motion_steps(near_pi_motion, "XYZ", times, "FiniteDifference", False)),
    freestream={"Uniform": [-5.0, 3.0, 0.0]},
    expected_changes=[{"bug": 1, "step": 4}],
    # The angle close to pi is ill-conditioned in single precision (acos close to -1)
    single_precision_check=False,
)

heave_motion = Motion(
    translation=(ZERO, ZERO, Sine(1.0, 1.5)),
    reference_frame_velocity=constant_velocity([-5.0, 0.0, 0.0]),
)
times = uniform_times(25, 0.1)

add_case(
    "bug3_height_varying_wind_heave_dynamic",
    "Dynamic wake, one foil, wind that varies with height (power law), heave with finite "
    "difference velocities.",
    "Simulation", "XYZ",
    simulation_setup(at_pose(line_force_model(ONE_FOIL, local_wing_angles=[0.1]), heave_motion, -0.1), dynamic()),
    steps_from(times, motion_steps(heave_motion, "XYZ", times, "FiniteDifference", True)),
    freestream={"PowerLaw": {"velocity": [1.0, 4.0, 0.0], "reference_height": 10.0, "exponent": 0.11}},
    initial_reference_frame_velocity=[-5.0, 0.0, 0.0],
    expected_changes=[{"bug": 3, "step": 5}],
)

add_case(
    "bug4_added_mass_chord_not_orthogonal_to_span",
    "Quasi-steady, one foil with a chord that has a component along the span, added mass "
    "(C_n = 1, C_c = 0), surge and heave with given body velocities.",
    "Simulation", "XYZ",
    simulation_setup(
        at_pose(line_force_model([wing([[0.0, 0.0, 2.0], [0.0, 0.0, 12.0]], [[3.0, 0.0, 0.8]] * 2, FOIL, (1.0, 0.0))], local_wing_angles=[0.1]), surge_heave_motion, -0.1),
        quasi_steady(),
    ),
    steps_from(times, motion_steps(surge_heave_motion, "XYZ", times, "Given", True, "Body")),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=[-5.0, 0.0, 0.0],
    expected_changes=[{"bug": 4, "step": 5}],
)

kinked_wing = wing(
    [[0.0, 0.0, 2.0], [0.0, 0.0, 7.0], [1.0, 1.5, 12.0]],
    [[3.0, 0.0, 0.0]] * 3,
)

add_case(
    "bug5_kinked_wing_with_wing_angle",
    "Quasi-steady, one kinked foil with a non-zero local wing angle, roll and heading with finite "
    "difference velocities.",
    "Simulation", "XYZ",
    simulation_setup(at_pose(line_force_model([kinked_wing], local_wing_angles=[0.3]), roll_heading_motion, -0.1), quasi_steady()),
    steps_from(times, motion_steps(roll_heading_motion, "XYZ", times, "FiniteDifference", True)),
    freestream=TRUE_WIND,
    initial_reference_frame_velocity=roll_heading_motion.u_ref(0.0),
    expected_changes=[{"bug": 5, "step": 7}],
)

# --- Complete sail model ------------------------------------------------------------------------

def corrections(nr_sections, nr_wings, heights):
    # The values of all wings are stored one after the other, and `wing_indices` gives the range of
    # each wing. The magnitude correction varies linearly with the height.
    n = len(heights)
    def single(magnitude, angle):
        return {
            "height_values": heights * nr_wings,
            "magnitude_corrections": [magnitude * (1.0 + 0.01 * h) for h in heights] * nr_wings,
            "angle_corrections": [angle] * (n * nr_wings),
            "wing_indices": [{"start": i * n, "end": (i + 1) * n} for i in range(nr_wings)],
        }
    return {
        "apparent_wind_directions": [-math.pi, -math.pi / 2, 0.0, math.pi / 2, math.pi],
        "corrections": [single(0.9, 0.0), single(0.8, 0.05), single(1.0, 0.0), single(1.1, -0.04), single(0.9, 0.0)],
    }

def controller(nr_wings, internal_state=False):
    set_points = {
        "apparent_wind_directions_data": [-math.pi, math.pi],
        "angle_of_attack_data": [math.radians(8.0)] * 2,
        "max_local_wing_angle_change_rate": math.radians(20.0),
    }
    if internal_state:
        set_points = {
            "apparent_wind_directions_data": [-math.pi, math.pi],
            "internal_state_data": [-2.0, 2.0],
            "internal_state_set_point_type": "SectionModel",
        }
    return {
        "set_points": [set_points] * nr_wings,
        "time_steps_between_updates": 1,
        "start_time": 0.0,
    }

CSM_HEIGHTS = [2.0, 6.0, 10.0, 14.0]

def complete_sail_model(lfm, settings, inflow_corrections=False, with_controller=True, extra_settings=None):
    nr_wings = len(lfm["wing_builders"])
    model = {
        "lifting_line_simulation": simulation_setup(lfm, settings),
        "wind_environment": {},
    }
    if inflow_corrections:
        model["wind_environment"]["inflow_corrections"] = corrections(lfm["nr_sections"], nr_wings, CSM_HEIGHTS)
    if with_controller:
        model["controller"] = controller(nr_wings)
    if extra_settings is not None:
        model["settings"] = extra_settings
    return model

def do_step(controller_source="SimulationResult", loading=1.0):
    if controller_source is None:
        return {"DoStep": {"controller": None}}
    return {"DoStep": {"controller": {"source": controller_source, "loading": loading}}}

CSM_WIND = {"direction_coming_from": math.radians(70.0), "velocity": 8.0}

times = uniform_times(20, 0.2)

add_case(
    "csm_time_domain_controller_corrections_no_relative_motion",
    "Complete sail model, time domain with a dynamic wake, two foils, controller updated from the "
    "simulation result, inflow corrections, ship velocity as reference frame velocity, identity "
    "pose and no motion relative to the reference frame. Expected to be unchanged by all steps.",
    "CompleteSailModel", "XYZ",
    complete_sail_model(line_force_model(TWO_FOILS), dynamic(LINEARIZED), inflow_corrections=True),
    steps_from(times, None, extra=lambda i, t: {"action": do_step()}),
    initial_reference_frame_velocity=[-6.0, 0.0, 0.0],
    wind_condition=CSM_WIND,
)

times = uniform_times(25, 0.1)

add_case(
    "csm_time_domain_controller_roll_heading",
    "Complete sail model, time domain, quasi-steady, two foils, controller updated from the "
    "simulation result, no inflow corrections, roll and pitch with a heading, ship velocity along "
    "the heading as reference frame velocity, finite difference velocities.",
    "CompleteSailModel", "XYZ",
    complete_sail_model(at_pose(line_force_model(TWO_FOILS), roll_heading_motion, -0.1), quasi_steady()),
    steps_from(times, motion_steps(roll_heading_motion, "XYZ", times, "FiniteDifference", True),
               extra=lambda i, t: {"action": do_step()}),
    initial_reference_frame_velocity=roll_heading_motion.u_ref(0.0),
    wind_condition=CSM_WIND,
)

add_case(
    "bug6_corrections_with_ship_velocity_as_translation",
    "Complete sail model, time domain, quasi-steady, two foils without controller, inflow "
    "corrections, ship velocity given as a translation with finite difference velocities, zero "
    "reference frame velocity.",
    "CompleteSailModel", "XYZ",
    complete_sail_model(at_pose(line_force_model(TWO_FOILS, local_wing_angles=[-0.26, -0.26]), translation_motion, -0.1), quasi_steady(), inflow_corrections=True, with_controller=False),
    steps_from(times, motion_steps(translation_motion, "XYZ", times, "FiniteDifference", False),
               extra=lambda i, t: {"action": do_step(None)}),
    wind_condition=CSM_WIND,
    expected_changes=[{"bug": 6, "step": 8}],
)

add_case(
    "bug11_corrections_with_heading_and_roll",
    "Complete sail model, time domain, quasi-steady, two foils without controller, inflow "
    "corrections, roll and pitch with a heading, ship velocity along the heading as reference "
    "frame velocity, finite difference velocities. The corrections are looked up relative to the "
    "world axes today, and relative to the ship after the rework.",
    "CompleteSailModel", "XYZ",
    complete_sail_model(at_pose(line_force_model(TWO_FOILS, local_wing_angles=[-0.26, -0.26]), roll_heading_motion, -0.1), quasi_steady(), inflow_corrections=True, with_controller=False),
    steps_from(times, motion_steps(roll_heading_motion, "XYZ", times, "FiniteDifference", True),
               extra=lambda i, t: {"action": do_step(None)}),
    initial_reference_frame_velocity=roll_heading_motion.u_ref(0.0),
    wind_condition=CSM_WIND,
    expected_changes=[{"bug": 11, "step": 8}],
)

add_case(
    "bug7_controller_from_freestream_with_motion",
    "Complete sail model, time domain, quasi-steady, two foils, controller updated from the "
    "freestream before each step, ship velocity given as a translation with finite difference "
    "velocities, zero reference frame velocity.",
    "CompleteSailModel", "XYZ",
    complete_sail_model(at_pose(line_force_model(TWO_FOILS), translation_motion, -0.1), quasi_steady()),
    steps_from(times, motion_steps(translation_motion, "XYZ", times, "FiniteDifference", False),
               extra=lambda i, t: {"action": do_step("Freestream")}),
    wind_condition=CSM_WIND,
    expected_changes=[{"bug": 7, "step": 8}],
)

add_case(
    "csm_steady_state_identity_pose",
    "Complete sail model, steady-state calls with a controller, quasi-steady, two foils, inflow "
    "corrections, identity pose, ship velocity as reference frame velocity, three wind conditions "
    "and two loadings (normal and optimal steady-state calls). Expected to be unchanged.",
    "CompleteSailModel", "XYZ",
    complete_sail_model(line_force_model(TWO_FOILS), quasi_steady(), inflow_corrections=True),
    [
        {"time": 0.0, "time_step": 1.0, "motion": None, "action": {"SteadyState": {"loading": 1.0}}},
        {"time": 1.0, "time_step": 1.0, "motion": None, "action": {"SteadyState": {"loading": 0.5}},
         "wind_condition": {"direction_coming_from": math.radians(120.0), "velocity": 10.0}},
        {"time": 2.0, "time_step": 1.0, "motion": None, "action": {"OptimalSteadyState": {"max_loading": 1.0}},
         "wind_condition": {"direction_coming_from": math.radians(-45.0), "velocity": 7.0}},
    ],
    initial_reference_frame_velocity=[-6.0, 0.0, 0.0],
    wind_condition=CSM_WIND,
)

add_case(
    "bug8_optimal_loading_with_rotated_pose",
    "Complete sail model, optimal steady-state calls with two rotor sails and a spin ratio "
    "controller, quasi-steady, pose with a heading of 40 degrees and a roll angle, ship velocity "
    "along the heading as reference frame velocity.",
    "CompleteSailModel", "XYZ",
    dict(
        complete_sail_model(
            line_force_model([
                straight_wing(-8.0, 0.0, 2.0, 12.0, 2.0, ROTOR),
                straight_wing(8.0, 0.0, 2.0, 12.0, 2.0, ROTOR),
            ], translation=[0.0, 0.0, 0.0], rotation=[math.radians(5.0), 0.0, math.radians(40.0)]),
            quasi_steady(),
            with_controller=False,
        ),
        controller=controller(2, internal_state=True),
    ),
    [
        {"time": 0.0, "time_step": 1.0, "motion": None, "action": {"OptimalSteadyState": {"max_loading": 1.0}}},
        {"time": 1.0, "time_step": 1.0, "motion": None, "action": {"OptimalSteadyState": {"max_loading": 1.0}},
         "wind_condition": {"direction_coming_from": math.radians(150.0), "velocity": 9.0}},
    ],
    initial_reference_frame_velocity=heading_velocity(6.0)(0.0, [0.0, 0.0, math.radians(40.0)]),
    wind_condition=CSM_WIND,
    expected_changes=[{"bug": 8, "step": 8}],
)

add_case(
    "bug9_repeated_steady_state_with_added_mass",
    "Complete sail model, repeated steady-state calls without controller, rotor sails with added "
    "mass, quasi-steady, identity pose, three different wind speeds.",
    "CompleteSailModel", "XYZ",
    complete_sail_model(
        line_force_model([
            straight_wing(-8.0, 0.0, 2.0, 12.0, 2.0, ROTOR, (1.0, 1.0)),
            straight_wing(8.0, 0.0, 2.0, 12.0, 2.0, ROTOR, (1.0, 1.0)),
        ], internal_states=[2.0, 2.0]),
        quasi_steady(),
        with_controller=False,
    ),
    [
        {"time": 0.0, "time_step": 1.0, "motion": None, "action": {"SteadyState": {"loading": 1.0}},
         "wind_condition": {"direction_coming_from": math.radians(70.0), "velocity": 4.0}},
        {"time": 1.0, "time_step": 1.0, "motion": None, "action": {"SteadyState": {"loading": 1.0}},
         "wind_condition": {"direction_coming_from": math.radians(70.0), "velocity": 4.0}},
        {"time": 2.0, "time_step": 1.0, "motion": None, "action": {"SteadyState": {"loading": 1.0}},
         "wind_condition": {"direction_coming_from": math.radians(70.0), "velocity": 10.0}},
    ],
    initial_reference_frame_velocity=[-6.0, 0.0, 0.0],
    wind_condition=CSM_WIND,
    expected_changes=[{"bug": 9, "step": 8}],
)


def main():
    CASES_DIR.mkdir(exist_ok=True)

    names = set()
    for case in CASES:
        assert case["name"] not in names, case["name"]
        names.add(case["name"])

        with open(CASES_DIR / f"{case['name']}.json", "w", newline="\n") as f:
            json.dump(case, f, indent=1)
            f.write("\n")

    print(f"Wrote {len(CASES)} cases to {CASES_DIR}")


if __name__ == "__main__":
    main()
