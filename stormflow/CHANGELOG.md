# Change log Stormflow

This file contains an overview of the changes made to Stormflow, the CFD solver specialized for actuator line simulations with Stormbird.

## 0.6.0 - 2027-01-02
### Breaking changes
- Stormflow now depends on version 0.15.0 of Stormbird and version 0.6.0 of Stormath. See the [Stormbird change log](../stormbird/CHANGELOG.md) for details. The most important changes for Stormflow setup files are:
  - `output_coordinate_system` in the line force model, and `inflow_corrections` in the wind environment, give an error (unknown field). The forces that the actuator line projects onto the grid are always in the world frame, as with the old default output.
  - The `shape_damping_factor` of the `Dynamic` wake in the lifting line correction must be between 0.0 and 1.0, and damps the changes in the induced velocities instead of the positions of the wake points.
- `GpuContext::read_from_staging_buffer` takes the submission index as an `Option`, following the update of `wgpu`.

### Bug fixes
- From Stormbird 0.15.0, the results of the actuator line can change:
  - The angle of attack is computed with `atan2`, which is accurate for small angles in single precision, which Stormflow uses. Before, angles below about 1e-4 rad were zero, and angles around 1e-3 rad had errors of a few percent.
  - The rate limits of the controller are applied over the time steps since its last output. This changes the results when the time step changes, as it does with a time step from the Courant number.
  - Wings with line elements of different lengths, and the `Dynamic` wake of the lifting line correction, get a round of fixes, see the Stormbird change log.

### Other changes
- The rotor sail examples no longer set `output_coordinate_system` in the line force model, which is removed in Stormbird 0.15.0. The results of the actuator line are unchanged, see the Stormbird change log.
- Updated the `wgpu` dependency to version 31 and the `console` dependency to version 0.16. The other dependencies are updated to their latest patch and minor versions.

## 0.5.0 - 2026-11-27
### Breaking changes
- Stormflow now depends on version 0.14.0 of Stormbird and version 0.5.1 of Stormath, which change the input to the actuator line model. See the [Stormbird change log](../stormbird/CHANGELOG.md) for details. The most important changes for Stormflow setup files are:
  - The wake specific settings of the lifting line correction are moved into the new `wake` field, e.g., `"wake_length_factor": 100.0` becomes `"wake": {"Straight": {"wake_length_factor": 100.0}}`. Setup files that only use the common settings are unchanged.
  - More input structures reject unknown fields, so setup files with misspelled or extra fields give an error rather than ignoring them.
  - Spin ratio set points for rotor sails in the controller must change sign to give the same results as before, as the conversion to revolutions per second is fixed in Stormbird.

### Features
- The velocity is sampled at the wake points of the lifting line correction in the actuator line model, when the correction uses the new `Dynamic` wake in Stormbird. The cell-centered velocity is interpolated linearly to the points in each time step, before the actuator line model is solved. Points outside the domain are not sampled, so that they keep the previous velocity.
- New `Simulation::correction_wake_as_vtk` and `Simulation::export_correction_wake_as_vtk`, to export the wake of the lifting line correction as a legacy VTK file, for the `StraightPanels` and `Dynamic` wakes.

### Bug fixes
- The trilinear and tricubic interpolation stencils (`Grid::trilinear_stencil_at`, `trilinear_stencil_at_interior`, `tricubic_stencil_at` and `tricubic_stencil_at_interior`) could not reach the last interval of their valid range on each axis. A point in that interval was clamped to the lower sample, which gives a constant value in the interval instead of the interpolated one. The stencils are used for the slip mirror and zero gradient boundary conditions, the wall model and the wall treatment of the turbulence model, on both the CPU and the GPU, as the stencils are built on the CPU. The effect is usually small, as only points close to the end of the grid on an axis are affected, e.g., on the coarse levels of the multigrid pressure solver: in a coarse test with a rotor sail with end disks, one zero gradient stencil was affected, and the forces changed by about 1e-5 relative over 60 time steps, while a test with the SOBC1 superstructure gave identical results.
- From Stormbird 0.14.0: the `weight_limit` in the sampling settings, which selects the cells that interact with the actuator line, is relative to the largest projection weight of each line element, rather than an absolute value of the projection kernel. With the absolute value, the selection depended on the size of the sails.

### Changes
- The GPU velocity solver keeps the buffers for exchanging data at up to two sets of cells, rather than one, so that the cells of the actuator line are not recreated in each time step when the velocity is also sampled at the wake points.
- From Stormbird 0.14.0: `remove_span_velocity` in the sampling settings of the actuator line is true by default, and the angle of attack no longer depends on the velocity along the span. The examples already set it to true, and are unchanged. Models that relied on the old default get a different velocity magnitude and drag direction when the sampled velocity has a component along the span.

## 0.4.1 - 2026-11-20
### Changes
- Stormflow now depends on version 0.13.1 of Stormbird, so that the line force model in the actuator line can use the new `internal_states` setting in the `LineForceModelBuilder`, which sets the initial internal state of each wing. Setup files that are valid for Stormflow 0.4.0 give the same results. See the [Stormbird change log](../stormbird/CHANGELOG.md) for details.

## 0.4.0 - 2026-11-14
### Breaking changes
- Stormflow now depends on version 0.13.0 of Stormbird and version 0.5.0 of Stormath. See the [Stormbird change log](../stormbird/CHANGELOG.md) and the [Stormath change log](../stormath/CHANGELOG.md) for details. Setup files that are valid for Stormflow 0.3.0 give the same results, but invalid settings in the actuator line model, e.g., an inconsistent wing geometry, are now reported as errors instead of causing a panic, or a crash later in the simulation.
- `SimulationBuilder::build` returns a `Result<Simulation, Error>`, rather than panicking when the grid can not be built or when the settings of the actuator line model are not valid. `Simulation::new_from_string` and the command line program report these errors.
- New `StormbirdError` variant in the `Error` enum, for errors from Stormbird. The `Error` type also implements `std::error::Error::source`.

### Other changes
- The test that reads all the example setup files also builds the full actuator line model of each example, which checks all the settings in Stormbird 0.13.0.

## 0.3.0 - 2026-10-31
### Breaking changes
- Stormflow now depends on version 0.12.0 of Stormbird. See the [Stormbird change log](../stormbird/CHANGELOG.md) for details of what that update entails
- The `slip_wall_boundary_override` setting is removed, and replaced by the new `boundary_condition_type` setting, which selects how the boundary conditions are assigned to the faces of the domain. Setup files that contain `slip_wall_boundary_override` can no longer be read. There are two variants:
  - `WindInletOutlet` (default) works exactly as before without the override: the ground is a slip wall, the top is open with a zero pressure, and the remaining faces are inlet/outlet boundaries.
  - `WindTunnel` is new, and is meant for reproducing wind tunnel experiments. The start of the x axis is the inlet, the end of the x axis is an outlet, with a zero gradient condition on the velocity and the turbulence fields, and a zero pressure, and all the faces along the y and z axes are slip walls. The inlet velocity must be along the positive x axis, and the up direction along the y or z axis, which is checked when the simulation is built. The inlet profile is given by the wind condition, as before.
- `VelocityBoundaryConditions::new` takes a `BoundaryConditionType` instead of the slip wall override.
- The default `wind_rotation_axis` in the wind environment is now the negative z axis in Stormbird 0.12.0, so the wind direction is measured clockwise seen from above. Setup files that do not set the `wind_environment`, or its `wind_rotation_axis`, get the wind from the opposite side for wind directions that are not along the x axis. The same applies to the `--wind-direction-deg` option. The SOBC1 examples are updated, from a wind direction of 90 to -90 degrees, so that they have the same inflow as before.

### Other changes
- The dynamic stall model in Stormbird 0.12.0 can be used in the actuator line model, by setting it on the wings in the setup file. The state of the model is updated once per time step.

## 0.2.1 - 2026-10-25
- Updated to stormbird v0.11.1, which is a small change. The main feature is new experimental limits on the lifting line correction (see the stormbird release notes for more)

## 0.2.0 - 2026-10-23
### Breaking changes
- Stormflow now depends on version 0.11.0 of Stormbird and version 0.4.0 of Stormath. The input format for the Stormbird models has changed in Stormbird 0.11.0, so input files may need to be updated. See the [Stormbird change log](../stormbird/CHANGELOG.md) for details. Types from Stormbird and Stormath that are part of the public interface of Stormflow, such as `ActuatorLine` and `SpatialVector`, now come from the new versions.
- The minimum supported Rust version is set to 1.88, through the new `rust-version` field.

### Bug fixes
- The GPU version of the turbulence model computed a wrong eddy viscosity in a small number of cells, up to about 20% off in this test case, as the velocity gradient in the shader was miscompiled on at least some GPU backends (seen on Vulkan with an NVIDIA GPU). The shader built the gradient tensor by writing to the vector components with dynamic indices inside nested loops, and the rotation part of the gradient was partly lost. The tensor, and the strain rate tensor computed from it, are now built with constructors instead, and the GPU version gives the same results as the CPU version within floating point accuracy. This made the tests that compare the GPU and CPU versions of the turbulence solver fail.

### Other changes
- The command line option for the internal state of the wings is renamed from `--section-models-internal-state` to `--wing-internal-states`, as it sets the internal state of each wing, e.g., the revolutions per second of a rotor sail. The short name, `-s`, and the old long name still work. The option now accepts several values after a single flag, e.g., `-s -1.273 -1.273`, and a single value is used for all wings. Giving a number of values that does not match the number of wings, or giving values when the setup has no actuator line model, is now an error, rather than a crash or a silent omission.
- Removed the `revolutions_per_second` field from the rotor sail examples, as the rotational speed is no longer part of the section model in Stormbird, and can not be given in the setup file. The rotational speed is instead set with the `-s` option, as described in the new usage section in the README.
- New usage section in the README, which describes the command line options.
- The smoke tests that use the rotor sail example set the rotational speed of the rotor after the simulation is built, as it is no longer part of the setup file.
- The single wing and SOBC1 examples are updated to the current input format, as they could not be read in version 0.1.0 either. The grid is now given in the `grid` field, with the same domain and cell size as before, the section models use the `SingleElementFoil` variant, and the controller in the SOBC1 example uses the `spanwise_measurement` field to measure the flow conditions over the middle of the wing.
- New test that checks that all the example setup files can be read.

## 0.1.0
The current version. Stormflow was added to the repository together with version 0.9.0 of Stormbird, and was updated substantially together with version 0.10.0 of Stormbird, to make it ready for the first "official" version. Changes up to this version were mainly made to develop the solver and to keep it in sync with the Stormbird Rust library.
