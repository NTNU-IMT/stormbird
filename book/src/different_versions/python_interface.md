# Python interface
The Python interface to Stormbird is made using a Rust library called [PyO3](https://pyo3.rs/). As a general principle, there is a one-to-one relationship between the functionality available in Python and Rust equivalent functionality. That is, names are kept identical in both languages, and the programming constructs are kept as similar as possible (e.g., data structures in Rust become classes in Python, etc.)

Examples of how to use the Python functionality can be found in the [pystormbird examples folder](https://github.com/NTNU-IMT/stormbird/tree/main/interfaces/pystormbird/examples) at the Stormbird github page.

## Installation

To build and install the package, it is necessary to have a Rust compiler installed on your system as well as Python. With this in place, it should be as easy as a normal pip installation.

For instance, you can navigate to the `pystormbird` folder in a terminal and execute

```
pip install .
```

## Modules and classes
The package is split into modules that follow the modules in the Rust library:

| Module | Main classes |
|---|---|
| `pystormbird` | The results: `SimulationResult`, `AppliedMotion`, `SectionalForces`, `SectionalForcesInput`, `IntegratedValues`, `SingleSailResult` |
| `pystormbird.lifting_line` | `SimulationSteady`, `SimulationDynamic`, `CompleteSailModelSteady`, `CompleteSailModelDynamic` |
| `pystormbird.line_force_model` | `LineForceModel` |
| `pystormbird.section_models` | `Foil`, `VaryingFoil`, `ActiveAirFlowFoil`, `RotatingCylinder`, `SectionModel` |
| `pystormbird.wind` | `WindCondition`, `WindEnvironment` |
| `pystormbird.inflow_corrections` | `InflowCorrections` |
| `pystormbird.smoothing` | `GaussianSmoothing` |

The simulations come in one class for each [simulation mode](../lifting_line/simulation_overview.md#the-two-simulation-modes), as the Rust types `Simulation<Steady>` and `Simulation<Dynamic>` can not be used directly from Python. The methods of each class are the same as in Rust, as listed in the [simulation overview](../lifting_line/simulation_overview.md) and the [complete sail model](../lifting_line/complete_sail_model.md) chapters. Some of the most important ones are:

- In the steady mode: `set_pose` and `solve`, with an optional `reference_frame_velocity`.
- In the dynamic mode: `set_motion`, `do_step` and `motion_preview`, with an optional `reference_frame_velocity`, and `restart`. See the [coordinate systems and motion chapter](../lifting_line/coordinate_systems_and_motion.md#motion-in-the-dynamic-mode) for the motion input.
- In both modes: the setters for the local wing angles and the internal state, `induced_velocities`, `set_symmetry_condition` and `symmetry_plane`, see the [wake chapter](../lifting_line/wake.md#symmetry-condition).

The `SimulationResult` is in the body frame, as in Rust, see [results are given in the body frame](../lifting_line/coordinate_systems_and_motion.md#results-are-given-in-the-body-frame). The method `to_world()` returns a copy in the world frame, and the `motion` property gives the motion that was applied in the time step, as an `AppliedMotion`, with the pose, the velocities of the body, the reference frame velocity, the motion consistency residual and the wing angle rates. The `time` property gives the time of the result.

Vectors are given and returned as lists of three floats, and lists of vectors as lists of such lists. The rotation in a pose is a unit quaternion, given as `[w, x, y, z]`. The velocities given to the methods of `LineForceModel`, such as `angles_of_attack` and `circulation_strength`, are in world axes, i.e., they are rotated to body axes with the current pose of the model before they are used.

## Still a lot of JSON input and output
Only a limited set of the Rust library has a direct Python interface. For instance, data structures that primarily contain input, and which are therefore not needed directly in a high-level interface (such as `builder` structures) do not have a direct implementation in `pystormbird`. It is generally seen as unnecessary as the same settings can be passed as JSON strings, which are then deserialized into the right structures on the Rust side. Avoiding a direct Python implementation drastically reduces the development overhead when, for instance, something changes in the core library.

As such, even when using the Python interface to Stormbird, the task is often to create and pass in the right formatted JSON strings to, for instance, initializer methods to create new objects. This is, however, fairly simple as Python has excellent support for converting dictionaries into JSON strings. In addition, the `stormbird_setup` library can ease the creation of JSON strings in most situations.

An example of how this works is shown below, where a multi-element foil model for a Stormbird simulation is created from input data that is set up as Python dictionaries, which are then converted to a JSON string:

```python
import numpy as np
import json
from pystormbird.section_models import VaryingFoil

# Parameters for the model, representing the foil forces at different flap
# angles
flap_angles = np.radians([0, 5, 10, 15])

cl_zero_angle = np.array([0.0, 0.3454, 0.7450, 1.0352])
mean_stall_angle = np.radians([20.0, 19.0 , 17.8, 16.5])

cd_min = np.array([0.0101, 0.0154, 0.0328, 0.0542])
cd_second_order_factor = np.array([0.6, 0.9, 1.2, 1.5])

# Loop over the parameters to create individual foil models
foils_data = []
for i_flap in range(len(flap_angles)):
    foils_data.append(
        {
            "cl_zero_angle": cl_zero_angle[i_flap],
            "cd_min": cd_min[i_flap],
            "cd_second_order_factor": cd_second_order_factor[i_flap],
            "mean_positive_stall_angle": mean_stall_angle[i_flap],
            "mean_negative_stall_angle": mean_stall_angle[i_flap]
        }
    )

# Collect the foil models into a "varying foil" model
foil_dict = {}

foil_dict["internal_state_data"] = flap_angles.tolist()
foil_dict["foils_data"] = foils_data

# Generate a JSON input string
input_str = json.dumps(foil_dict)

# Pass it to the Stormbird library
foil_model = VaryingFoil(input_str)
```
The same example with the `stormbird_setup` library would look like this, here shown together with the equivalent Rust code, where the data structures are used directly:

<div class="code-tabs">

```python
import numpy as np
from pystormbird.section_models import VaryingFoil

# General structures for storing the right variables in a class
from stormbird_setup.section_models import Foil

# Change the name of the VaryingFoil class from stormbird_setup to avoid a
# name clash
from stormbird_setup.section_models import VaryingFoil as VaryingFoilSetup


# Parameters for the model, representing the foil forces at different flap
# angles
flap_angles = np.radians([0, 5, 10, 15])

cl_zero_angle = np.array([0.0, 0.3454, 0.7450, 1.0352])
mean_stall_angle = np.radians([20.0, 19.0 , 17.8, 16.5])

cd_min = np.array([0.0101, 0.0154, 0.0328, 0.0542])
cd_second_order_factor = np.array([0.6, 0.9, 1.2, 1.5])

# Loop over the parameters to create individual foil models
foils_data = []
for i_flap in range(len(flap_angles)):
    foils_data.append(
        Foil(
            cl_zero_angle = cl_zero_angle[i_flap],
            cd_min = cd_min[i_flap],
            cd_second_order_factor = cd_second_order_factor[i_flap],
            mean_positive_stall_angle = mean_stall_angle[i_flap],
            mean_negative_stall_angle = mean_stall_angle[i_flap]
        )
    )

# Collect the foil models into a "varying foil" model
varying_foil_setup = VaryingFoilSetup(
    internal_state_data = flap_angles.tolist(),
    foils_data = foils_data
)

# Pass it to the Stormbird library
foil_model = VaryingFoil(varying_foil_setup.to_json_string())
```

```rust,noplayground
use stormbird::section_models::foil::Foil;
use stormbird::section_models::varying_foil::VaryingFoil;

// Parameters for the model, representing the foil forces at different flap
// angles
let flap_angles: Vec<f64> = [0.0, 5.0, 10.0, 15.0]
    .iter()
    .map(|angle: &f64| angle.to_radians())
    .collect();

let cl_zero_angle = [0.0, 0.3454, 0.7450, 1.0352];
let mean_stall_angle: Vec<f64> = [20.0, 19.0, 17.8, 16.5]
    .iter()
    .map(|angle: &f64| angle.to_radians())
    .collect();

let cd_min = [0.0101, 0.0154, 0.0328, 0.0542];
let cd_second_order_factor = [0.6, 0.9, 1.2, 1.5];

// Create individual foil models, with default values for the other fields
let foils_data: Vec<Foil> = (0..flap_angles.len())
    .map(|i_flap| Foil {
        cl_zero_angle: cl_zero_angle[i_flap],
        cd_min: cd_min[i_flap],
        cd_second_order_factor: cd_second_order_factor[i_flap],
        mean_positive_stall_angle: mean_stall_angle[i_flap],
        mean_negative_stall_angle: mean_stall_angle[i_flap],
        ..Default::default()
    })
    .collect();

// Collect the foil models into a "varying foil" model. The data is checked,
// e.g., that the flap angles are increasing.
let foil_model = VaryingFoil::new(flap_angles, foils_data)?;
```

</div>
