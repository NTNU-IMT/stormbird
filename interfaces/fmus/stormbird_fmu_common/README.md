# Code shared by the Stormbird lifting line FMUs

A small library crate with the code that is shared by the two lifting line FMUs:

- `stormbird_lifting_line_dynamic`, for time-domain simulations, and
- `stormbird_lifting_line_steady`, for steady state simulations.

It contains the error codes of the `error_code` output and the handling of panics, the sail models
in the parameters file (reading the file, the single model or list of models, and building the
models in the mode of each FMU), the conversion of the inputs that are the same in both FMUs (angles,
wind, local wing angles and internal states), and the outputs of the forces, the input power and
the flow measurements.

The FMI variables are fields of each FMU structure, as the `fmu_from_struct` macro needs them there,
and they differ between the FMUs. The macros of this crate (`write_fmu_outputs`,
`local_wing_angle_inputs` and `section_models_internal_state_inputs`) copy values between the shared
structures and these fields, so that the long lists of fields for each sail are only written once.

The crate is not an FMU, and is not published. Run the tests with `cargo test --release`.
