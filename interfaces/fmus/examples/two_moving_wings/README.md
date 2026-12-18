# Two moving wings

This example shows how to model two wing sails on a ship that rolls, using the Stormbird lifting line FMU together with a simple FMU that gives a tabulated motion. The sails have no controller, so the local wing angles are given as input to the FMU. The speed of the ship is given with the body-fixed surge velocity input of the Stormbird FMU, `velocity_surge`, in `OspSystemStructure.xml`. The roll is given by the motion FMU, both as the rotation input and as the angular velocity input, as the Stormbird FMU always uses the velocity input. The motion FMU also gives the heave, which is zero in this example.

## Running the example
1. Build the FMUs by running `cargo fmu-from-struct --release` in the `stormbird_lifting_line_dynamic` folder and in the `utils/tabulated_motion` folder. See the README in the `stormbird_lifting_line_dynamic` folder for more.
2. Run `python run.py`. This writes the parameters file for the Stormbird FMU, `stormbird_parameters.json`, and the motion file, `motion.csv`, and runs the simulation with the OSP command line interface. See the README in the `examples` folder for how to set it up. The parameters file is generated with the [stormbird_setup](https://pypi.org/project/stormbird_setup/) package, which must be installed.
3. The scripts in the `post_process` folder plot the results.

The output `motion_consistency_residual_angular` of the Stormbird FMU checks that the rotation and the angular velocity inputs describe the same motion. It is small, about 0.1 % of the roll rate, except in the second time step, as the outputs of the motion FMU are zero in the first time step, which does not match the roll rate at the start of the table.

Check the `error_code` output of the Stormbird FMU if the forces are zero. See the README in the `stormbird_lifting_line_dynamic` folder for the meaning of each code.
