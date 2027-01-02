# Simulations with Stormbird using FMUs

This folder contains *Functional Mockup Units* (FMUs) that use the Stormbird library as it's base. The *Functional Mockup Interface* (FMI) is generated using the [fmu_from_struct](https://github.com/jarlekramer/fmu_from_struct) macro. Each FMU is built and packaged with the `cargo fmu-from-struct` subcommand, see the README of each FMU.

## Folder structure
- `stormbird_lifting_line_dynamic` is an FMU that runs time-domain lifting line simulations in Stormbird, e.g., for hybrid experiments and seakeeping.
- `stormbird_lifting_line_steady` is an FMU that runs steady state lifting line simulations in Stormbird, e.g., for ship simulators, where each step is an independent steady state simulation.
- `stormbird_fmu_common` is a library crate with the code that is shared by the two lifting line FMUs.
- `utils` contains simple FMUs that are useful when setting up tests and examples, such as FMUs that give prescribed motions.
- `examples` contains examples of how to use the Stormbird FMUs in practical simulations.
