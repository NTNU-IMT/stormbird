# Change log stormbird_setup

This file contains an overview of the changes made to stormbird_setup, the Python library for setting up Stormbird models. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for changes to the underlying models.

## 0.15.0 - unreleased
### Breaking changes
- `output_coordinate_system` and the `CoordinateSystem` enum are removed from the `LineForceModelBuilder`, as in Stormbird 0.15.0, where the results are always in the body frame and are converted to the world frame with `to_world`.

- `InflowCorrections` has the new fields `reference_direction`, `rotation_axis` and `apparent_wind_reference_height`, as in Stormbird 0.15.0, where the corrections are applied in the body frame, relative to the ship. The defaults are fixed (`(1, 0, 0)`, `(0, 0, -1)` and 10 m) and do not follow the wind environment, so setups with inflow corrections and a non-default `zero_direction_vector` or `wind_rotation_axis` must set them.
- `WindEnvironment.linear_velocity_from_ship_velocity` takes a new, required, keyword argument `thrust_direction`. The ship sails along the part of the thrust direction that is normal to the up direction, as in the complete sail model in Stormbird 0.15.0. Before, the ship sailed opposite of the `zero_direction_vector`.
- `InflowCorrectionsSingleDirection.from_simulation_result` works in the body frame of the result (as the results from Stormbird 0.15.0), and gives an error for a result where the body is rotated. It takes the new optional arguments `thrust_direction` (default `(-1, 0, 0)`) and `rotation_axis` (default `(0, 0, -1)`, the opposite of the up direction of the corrections), instead of the directions of the wind environment.
- The force tuning (`InflowCorrectionsForceTuner`) computes the apparent wind direction of each case relative to the ship, as in the inflow corrections, and the tuned corrections get the directions in the settings. `ForceTuningSettings` has the new fields `reference_direction`, `rotation_axis` and `thrust_direction`, with the same defaults as in Stormbird. The tuning uses a steady lifting line simulation (`SimulationSteady.solve` in pystormbird), with the ship velocity as the velocity of the reference frame, and the corrections set with `set_inflow_corrections`, and requires pystormbird 0.15.0 or newer.
- The settings of the lifting line solvers (`Iterative` and `Linearized`) no longer have their own default values: the fields are `None` by default, are not written to the setup, and get the defaults of Stormbird, which is the source of truth for the defaults. Before, `Iterative` wrote its own defaults (20 iterations and a damping factor of 0.1), which differed from Stormbird. Setups that relied on them get the defaults of Stormbird 0.15.0, which depend on the simulation mode. `Iterative` has the new field `use_raw_circulation_during_iterations`. The default sails keep their explicit solver settings.
- The `solver` of `QuasiSteadySettings` and `DynamicSettings` is `None` by default, and is then not written to the setup, so that Stormbird uses the default solver of the simulation mode (the linearized solver in the steady mode, the iterative solver in the dynamic mode). Before, the defaults were `Linearized()` and `Iterative()`. Requires Stormbird 0.15.0 or newer.

### Features
- Dynamic stall models can be used together with `QuasiSteadySettings`, as in Stormbird 0.15.0, where they are used in dynamic simulations, and allowed, but not used, in steady simulations. Before, `SimulationBuilder` rejected the combination. Requires Stormbird 0.15.0 or newer.
- New `InflowCorrections.up_direction` and `InflowCorrections.apparent_wind_direction`, which give the up direction of the corrections and the apparent wind direction that the corrections are looked up with.
- New optional `local_wing_angle_damping_factor` and `wing_internal_state_damping_factor` in `ControllerSetPoints`, larger than zero and at most one, as in Stormbird 0.15.0: only this part of the change towards the set points is used in each controller update, in both simulation modes. `None` by default (the full change), and then not written to the setup. Requires Stormbird 0.15.0 or newer.
- New optional `rotation_axis` in the `WingBuilder`, with the new `WingRotationAxis` class (`point` and `direction`), for the axis that the local wing angle rotates the wing around. The default is the span axis of a straight wing, as before. Requires Stormbird 0.15.0 or newer.

### Bug fixes
- `WindEnvironment.apparent_wind_direction_from_condition_and_linear_velocity` uses the wind at the given height above the water plane. Before, the height was measured from the origin, so a water plane height that is not zero gave the wind at the wrong height (e.g., in the report of the sails-on-ship simulations, which gives the height above the water plane). The function gives the direction relative to the global axes, and is no longer used for the inflow corrections.

### Other changes
- The `force-tuning` extra requires pystormbird 0.15.0 or newer.

## 0.14.0 - 2026-12-07
### Breaking changes
- `VelocityCorrections` and `VelocityCorrectionType` are replaced by `InducedVelocitySettings`, following the new settings in Stormbird 0.14.0. The `velocity_corrections` field in `Linearized` and `Iterative` is replaced by `induced_velocities`. The old corrections are now set as the `total_correction`, with the new `TotalVelocityCorrection` class, e.g., `InducedVelocitySettings(total_correction = TotalVelocityCorrection.new_max_induced_velocity_magnitude(2.0))`. Requires Stormbird 0.14.0 or newer.
- `neglect_self_induced_velocities` is moved from the `DynamicWakeBuilder` to `InducedVelocitySettings`, so that it is set in the solver, and also works for quasi-steady simulations.
- `SolverType.solver` in the default sails takes an `induced_velocities` argument instead of `velocity_corrections`, and `rotor_sail_velocity_corrections` is renamed to `rotor_sail_induced_velocities`. The rotor sails use the same limit as before, now as a `total_correction`.

- `wake_length_factor` and `virtual_extension_factors` in the `LiftingLineCorrectionBuilder` are moved to the new `StraightWakeBuilder`, which is the default value of the new `wake` field, following the new settings in Stormbird 0.14.0. The other settings are unchanged. Requires Stormbird 0.14.0 or newer.

- The default `background_cells_per_chord` in `OpenFoamShipSettings`, used by `SailsOnShip`, is increased from 1 to 2. The resolution around the sails and at the ship is the same as before, as the refinement levels are set relative to the background mesh, but the mesh is less coarse away from them, which gives larger meshes and different results than before. Set it to 1 to get the old mesh.
- The internal state set points of the default rotor sails (`rotor_sail_controller_set_points`) have the opposite sign, -3 for negative and 3 for positive apparent wind directions. Stormbird 0.14.0 fixes the sign of the conversion from a spin ratio set point to revolutions per second in the controller, so that the set point is the spin ratio on the line elements. The default rotor sails give the same results as before. Custom rotor sail set points given as spin ratio must change sign to give the same results. See the Stormbird change log.
- `remove_span_velocity` in the actuator line `SamplingSettings` is True by default, following the new default in Stormbird 0.14.0, where the angle of attack also no longer depends on the velocity along the span. Requires Stormbird 0.14.0 or newer.

### Features
- New `StraightPanelWakeBuilder`, which can be used as the `wake` in the `LiftingLineCorrectionBuilder`, for a straight wake that is split into panels, where the reference core length can grow downstream with the `reference_core_evolution_length_factor`. See the Stormbird change log for more. Requires Stormbird 0.14.0 or newer.
- New `DynamicCorrectionWakeBuilder`, which can be used as the `wake` in the `LiftingLineCorrectionBuilder`, for a free wake where the shape follows the velocity sampled from the CFD flow field. See the Stormbird change log for more. Requires Stormbird 0.14.0 or newer, and a CFD interface that samples the velocity at the wake points.
- New `self_induced_correction` in `InducedVelocitySettings`, with the new `SelfInducedVelocityCorrection` class, to limit the self-induced velocities only.
- The `sail_model` in `LiftingLineFmuParameters` can be a list of `CompleteSailModelBuilder`, for the support for multiple sail models in the lifting line FMU, where the active model is selected with the `sail_model_index` input of the FMU. The consistency checks are applied to all the models, and an empty list gives an error. The new `sail_models` method returns all the models as a list, also for a single model. Requires version 0.14.1 or newer of the FMU.
- New `combine_wind_velocities` option in `sails_on_ship_report` and `read_report_cases`. When it is True, cases that only differ in the true wind velocity are shown as one source in the report, i.e., connected with lines in the overview, with the wind velocity of each case in the hover text. This is useful when each test condition has its own wind velocity. False by default, which gives the same report as before.

### Fixes
- The overview in the sails-on-ship report showed nothing for sources with only one case, e.g., when each test condition has its own true wind velocity, as the simulations are drawn as lines. Such sources are now shown as a short horizontal dash.

### Changes
- The optional `force-tuning` dependency requires pystormbird 0.14.0 or later, as the JSON input written by this version is only valid for Stormbird 0.14.0.
- The warning for an actuator line with a dynamic stall model and damping of the circulation says that the time lag is about `1 / damping_factor` calls to the model, i.e., outer iterations in the CFD solver, rather than time steps.

## 0.13.1 - 2026-11-20
### Features
- New `internal_states` field in the `LineForceModelBuilder`, with one initial internal state for each wing, following the new setting in Stormbird 0.13.1. The default is `None`, which gives the same initial internal state of zero as before, and the field is then not written to the JSON input, so the builder can still be used with older versions of Stormbird. When it is set, the number of values must match the number of wings, and `add_wing_builder` adds an internal state of zero for each new wing. Together with the existing `local_wing_angles`, this makes it possible to run actuator line simulations in OpenFOAM with a fixed angle of attack and internal state, without a controller. Requires Stormbird 0.13.1 or newer when it is set.
- New, experimental, `stormbird_setup.standard_simulations` module, with standardized setups of typical simulations. The first is `sails_on_ship`, with the `SailsOnShip` class for actuator line simulations of sails on a ship in OpenFOAM or Stormflow, using standard settings for the coordinate system, domain, grid resolution and run time, a naming convention for the cases, a standard format for reference data, and an HTML report that compares the results with the reference data. Running the simulations requires OpenFOAM or pystormflow, and the report requires plotly, which is a new optional dependency that can be installed with `pip install stormbird_setup[report]`.
- New, optional, `simulation_builder` field in `ActuatorLineResults`, which is set by the run functions in `standard_simulations`, so that the results contain the setup they come from.
- New default sail `RotorSailTillig2020`, a rotor sail where the lift is fitted to the empirical model in Tillig and Ringsberg (2020), *Design, operation and analysis of wind-assisted cargo ships*. The empirical model is based on CFD corrected to full-scale measurements, and gives considerably higher lift than the other rotor sail models. The drag is fitted as a function of the lift coefficient, with tuned section drag parameters, and a virtual extension of 0.33 diameters at the top of the rotor that models the end disc in the empirical model. A new pystormbird example, `rotor_sails/tillig_empirical_model`, compares the model against the empirical model.

## 0.13.0 - 2026-11-14
### Breaking changes
- The optional `force-tuning` dependency requires pystormbird 0.13.0 or newer.
- Some settings that are invalid in Stormbird 0.13.0 give a validation error already in Python: `time_steps_between_updates` in the `ControllerBuilder`, `write_iterations_full_result` in the `ActuatorLineBuilder`, and `nr_sections` in the `LineForceModelBuilder` and the `WingBuilder` must be at least one.

### Features
- New `stormbird_setup.fmu` module, with the new `LiftingLineFmuParameters` class for the parameters file of the Stormbird lifting line FMU. It has all the settings in the file as fields, with the same default values as the FMU, and the sail model as a `CompleteSailModelBuilder`. It checks the same consistency of the settings as the FMU: that `steady_state_optimize_loading` is only used together with `steady_state`, and that the steady state mode uses quasi-steady settings for the lifting line simulation. Requires version 0.13.0 or newer of the FMU.

- New `allowed_relative_internal_state_error` field in the `CompleteSailModelSettings`, with a default value of 0.001, following the new setting in Stormbird 0.13.0. It sets the allowed relative change in the internal states when the steady state simulations of the complete sail model iterate with a controller.

### Changes
- New `rotation_type` field in the `LineForceModelBuilder`, with the new `RotationType` enum, which sets the order of the rotations of the line force model: `XYZ` (default), `XZY`, `YXZ`, `YZX`, `ZXY` or `ZYX`. Requires Stormbird 0.13.0 or newer for other values than `XYZ`.
- The `controller` field in the `CompleteSailModelBuilder` is optional, following the changes in Stormbird 0.13.0. Without a controller, the sails are operated with the local wing angles and internal states that are set directly on the model. Requires Stormbird 0.13.0 or newer when the controller is not set.

## 0.12.0 - 2026-10-31
### Breaking changes
- `InflowCorrectionsSingleDirection.from_simulation_results_aligned_with_freestream` is replaced by `InflowCorrectionsSingleDirection.from_simulation_result`, which takes the wind environment, the wind condition and the ship velocity as input, rather than a single freestream velocity. The measured velocity at each control point is compared with the undisturbed apparent wind at the same location, so the function also works with inflow conditions that vary with height. The angle correction is computed from the velocity vectors, around the up direction, rather than from the angle of attack, so the sails no longer need to be aligned with the flow.
- Requires Stormbird 0.12.0 or newer for actuator line simulations.
- The `EmpiricalCirculationCorrection` is renamed to `TipLossCorrection`, and the field in the `ActuatorLineBuilder` is renamed from `empirical_circulation_correction` to `tip_loss_correction`, following the changes in Stormbird 0.12.0.
- The `overall_correction` field in the correction is removed, and replaced by the new `maintain_mean_value` field, which is true by default. When it is true, the corrected circulation on each wing is scaled so that the mean value over the span is the same as before the correction. Set it to false to get the same behavior as before.
- The `slip_wall_boundary_override` field of the Stormflow `SimulationBuilder` is removed, and replaced by the new `boundary_condition_type` field, which takes the new `BoundaryConditionType` enum: `WindInletOutlet` (default, as before) or `WindTunnel`, where the x axis goes from the inlet to the outlet, and all the faces along the y and z axes are slip walls. Requires Stormflow 0.3.0 or newer.

### Other changes
- The internal flow model of the `SuctionSailCharrier1985` default sail is retuned, with `cp_no_suction = -0.5`, `cp_suction_gradient = -74.945` and `loss_coefficient = 21.414`. The tuning in the pystormbird example is now bounded, so that the parameters are valid, and the new values are reproduced by the example. The power curve matches the experiments about equally well as before.
- New force tuning of the inflow corrections in the wind environment, with the new `InflowCorrectionsForceTuner` class in `stormbird_setup.wind`, together with `ForceTuningCase`, `ForceTuningSettings`, `ForceTuningCaseResult` and `ForceTuningResult`. The tuner finds one magnitude correction and one angle correction for each sail, so that the forces from a quasi-steady lifting line simulation match measured forces, for instance from CFD simulations with actuator lines or the full geometry of the sails. It requires pystormbird 0.12.0 or newer, which is a new, optional, dependency that can be installed with `pip install stormbird_setup[force-tuning]`. The rest of stormbird_setup does not depend on pystormbird.
- New `WindEnvironment.linear_velocity_from_ship_velocity` and `WindEnvironment.apparent_wind_direction_from_condition_and_linear_velocity` functions, which use the same definitions as Stormbird.
- New, experimental, `DynamicStallModelBuilder` class in `stormbird_setup.section_models`, and a new, optional, `dynamic_stall` field in the `WingBuilder` and the `SailDefinition`, following the new dynamic stall model in Stormbird 0.12.0. The builder has four optional time constants for the stall: `pressure_time_constant`, `separation_time_constant`, and, for the leading edge vortex, `vortex_time_constant` and `vortex_passage_time`, which can only be set for section models that build on the foil model. In addition, it has the experimental `internal_state_time_constant`, which can be used for all section models, and is mostly intended for rotor sails. The model can only be used together with dynamic simulation settings. Both checks are done by the `WingBuilder` and the lifting line `SimulationBuilder`. New `DynamicStallModelBuilder.has_foil_parameters` function. The field is only included in the JSON output when it is set. The new `LineForceModelBuilder.has_dynamic_stall` function returns true if any of the wings have a dynamic stall model.
- The dynamic stall model can also be used in actuator line simulations, following the changes in Stormbird 0.12.0. The `ActuatorLineBuilder` gives a warning if a wing has a dynamic stall model and the `damping_factor` in the `SolverSettings` is below one, as the damping acts as an additional time lag on the circulation.
- New `application` field in the `TipLossCorrection`, which takes the new `TipLossApplication` enum (`Circulation` by default, or `ProjectedForces`), following the changes in Stormbird 0.12.0. With `ProjectedForces`, the correction is only applied to the forces that are projected to the CFD grid. The enum is exported from `stormbird_setup.actuator_line`.
- The OpenFOAM `SimulationBuilder` has the same new `boundary_condition_type` field, using the same `BoundaryConditionType` enum, which is also exported from `stormbird_setup.openfoam`. With `WindTunnel`, the `vertical_sides`, `z_min` and `z_max` patches of the base folder are replaced by the patches `inlet`, `outlet` and `tunnel_walls`, which reuse the conditions of the vertical sides, the top and the bottom, respectively. The apparent wind must be along the positive x axis, which is checked when the builder is created. The default, `WindInletOutlet`, gives the same case as before.

## 0.11.3 - 2026-10-24
### highlights
- New `default_sails` module with default sail models, classified by the `DefaultSail` enum. Each model is either a best guess for a generic sail, or tuned to a specific source in the literature: `GenericSingleElementWingSail`, `GenericTwoElementWingSail`, `RotorSailDeybach2024`, `RotorSailOstman2023` and `SuctionSailCharrier1985`.
- Each default sail gives a `SailDefinition`, which contains the section model, controller set points, solver settings and circulation correction, as well as optional virtual extensions, force corrections and added mass. Models that are tuned to data include the simulation settings from the tuning. For instance, `SuctionSailCharrier1985` uses Gaussian smoothing and a virtual extension at the top, as these settings affect the lift at high suction. The definition is independent of the sail size, and can be scaled to different chord lengths and heights. The maximum revolutions per second of the rotor sails is given as a maximum tip speed, so that it scales with the diameter. The definition is a normal Pydantic model, so custom definitions can be stored as JSON files.
- Each default sail is available for both the linearized and the iterative lifting line solver, selected with the `SolverType` enum, where the linearized solver is the default. The only difference is the stall angles and, for the suction sail, the stall ranges of the foils, which are set so that the maximum lift, and the angle of attack where it occurs, are about the same for both solvers.
- New `CompleteSailModelBuilder.new_from_default_sail` class method, which sets up a complete sail model from a default sail or a custom definition, the sail positions, and the chord length and height. The sails are oriented after the up direction and zero direction vector in the wind environment. Sails with the base on the symmetry plane get a non-zero circulation at the base, which is used by the circulation corrections, while sails above the plane, e.g., on a deck, get zero circulation at both ends.
- Disks are now supported as geometries in OpenFOAM cases, for instance as end disks on rotor sails. They are meshed as solid cylinders, so they must have a thickness larger than zero, and the fillet radius must be zero.
- The `LiftingLineCorrectionBuilder` has the new, experimental, settings `max_correction_ratio` and `virtual_extension_factors`. They require a version of Stormbird newer than 0.11.0, and are only included in the JSON output when they are set, so the output is unchanged for older versions.

### Bug fixes
- OpenFOAM cases failed when stormbird_setup was built on Windows, as the files in the base folder got CRLF line endings, which bash and OpenFOAM do not accept. `write_foam_case` now converts all text files in the case folder to LF line endings, and the repository enforces LF line endings with a `.gitattributes` file.
- The refinement around the actuator lines in OpenFOAM cases was skipped when the refinement zone was small relative to the background cells, as snappyHexMesh only refines the cells with their center inside the zone. The refinement cylinder is now extended by half the diagonal of a background cell, both in radius and at the ends, so that all cells that overlap the zone are refined.
- The controller set points for the suction sail were given as a power coefficient of 0.3, while the section model uses the suction coefficient as the internal state. The set points are now given as suction coefficients, with a maximum of 0.05, which is the highest suction coefficient in the tuned data.

### Breaking changes
- The default models were moved from the `SectionModel` and `ControllerSetPoints` classes to the `default_sails` module. The `SectionModel` class methods `rotor_sail_deybach_2024`, `rotor_sail_ostman_2023`, `default_wing_sail_single_element`, `default_wing_sail_two_element` and `suction_sail_turbosail_charrier_1985`, and the `ControllerSetPoints` class methods `new_default_wing_sail_single_element`, `new_default_wing_sail_two_element`, `new_default_rotor_sail` and `new_default_suction_sail` are removed. Use, e.g., `DefaultSail.RotorSailDeybach2024.section_model()` and `DefaultSail.RotorSailDeybach2024.controller_set_points(diameter)` instead.
- `SimpleSailSetup` and `SingleWingSimulation` are removed from the `simplified_setup` module. Use the `default_sails` module instead.
- The default rotor sails now use the input power from the section model, instead of the polynomial input power model.
- The maximum angle of attack set points of the default wing sails and suction sail are 5 degrees below the angle of attack where the 2D lift of the foils is at its maximum (at the maximum flap angle or suction coefficient), for each solver type. This gives 12.26 degrees for the single element wing sail (was 15), 6.16 degrees for the two-element wing sail (was 12), and 24.78 degrees for the suction sail (was 27), for the linearized solver.
- The angle of attack set points of the default wing sails and suction sail are effective angles of attack (`use_effective_angle_of_attack = True`), so that multiple sails are operated close to the set points, also when they affect each other.
- The `linearized` argument for the Deybach (2024) rotor sail model is removed.
- The default `induced_velocity_correction_method` in the `Linearized` solver is now `NoCorrection` (was `FullCorrection`), as in the Rust library, which avoids a jump in the lift right before stall. The value is always included in the JSON output, so this also changes the results with older versions of Stormbird.

## 0.11.2 - 2026-10-24
### Bug fixes (which failed, see version 0.11.3 instead)
- OpenFOAM cases failed when stormbird_setup was built on Windows, as the files in the base folder got CRLF line endings.Tried first updating just the `.gitattributes` file, but that did not work it seamed...

## 0.11.1 - 2026-10-24
### Highlights
- Added a basic OpenFOAM setup feature for scripting simulations with actuator lines

## 0.11.0 - 2026-10-23
### Highlights
- New `internal_compartment_boundaries` field in the `WingBuilder`, with the same checks as in the Rust library.
- New `SectionModel.suction_sail_turbosail_charrier_1985` model, which is a suction sail model with the `PowerToInternalFlow` conversion, tuned to the TurboSail wind tunnel data from Charrier et al. (1985). The values are generated with the suction sail example in pystormbird.
- Updated to the new data structures for the section models, input power models and controller set points, including the fan model with fan curves. The fan curve data is checked in the same way as in the Rust library. The input power model now matches the variants in the Rust library, and `new_polynomial_rotor_sail_model` gives the power directly, without the `area` argument. The suction sail in the simplified setup now uses the default input power model.
- The `Foil` class was updated with the new and removed fields in the foil model.
- The `RotatingCylinder` class was updated with the new lift parameters. The `rotor_sail_ostman_2023` and `rotor_sail_deybach_2024` models now use parameters fitted to the data in the respective papers.
- New `far_field_ratio` and `initial_relative_wake_length` fields in the `DynamicWakeBuilder`, with the same defaults as in the Rust library.
- The `VaryingFoil` class has the same checks as in the Rust library. The `default_wing_sail_two_element` and `suction_sail_turbosail_charrier_1985` models now give the foil data for positive internal states only, and use the mirroring in the Rust library for negative internal states. The two-element model gives the same result as before. The `suction_sail_turbosail_charrier_1985` model replaces the earlier `default_suction_sail_turbosail` model.
- New `ForceCorrection`, `AddedMass` and `GyroscopicMoment` classes, used in the new `force_correction`, `added_mass` and `gyroscopic_moment` fields in the `WingBuilder`. The `WingBuilder` checks that the gyroscopic moment is only used together with the `RotatingCylinder` section model.

### Breaking changes
- The `cdi_correction_factor`, `added_mass_factor` and `moment_of_inertia_2d` fields were removed from the `Foil` and `RotatingCylinder` classes. Use the new `force_correction`, `added_mass` and `gyroscopic_moment` fields in the `WingBuilder` instead.
- The `write_wake_data_to_file` and `wake_files_folder_path` fields were removed from the `DynamicWakeBuilder`. Use `wake_as_vtk` in pystormbird to export the wake from the script instead.
- The default value of `first_wake_points_direction` in the `DynamicWakeBuilder` is now `Freestream` (was `Chord`), as in the Rust library. Simulations that relied on the old default must set it to `Chord` explicitly.

### Bug fixes
- The input power model and the `RotatingCylinder` model did not match the Rust library, and could produce input that the Rust library would not accept.
- Setting up a rotor sail with the simplified setup failed, due to an unsupported argument to the controller set points.
- Setting up a suction sail with the simplified setup failed, as it used the `default_suction_sail_turbosail` model, which no longer exists. It now uses `suction_sail_turbosail_charrier_1985`.
- Fields that are not set (`None`) are no longer written as `null` in the input for lifting line simulations and complete sail models. Stormbird 0.11.0 does not accept `null` for the new `force_correction`, `added_mass` and `gyroscopic_moment` fields in the `WingBuilder`, so all lifting line simulations set up with stormbird_setup failed. The fields are now left out instead, which gives the default values in Stormbird.

### Other changes
- Added the missing type annotations, so that the package passes the mypy checks set up in `pyproject.toml`. SciPy, which does not include type information, is excluded from the checks.
- The documentation of the `lifting_line_correction` field in the `ActuatorLineBuilder` states that the correction is used by default, and is turned off by setting the field to `None`.

## 0.10.0 - 2026-10-11
Changes up to and including this version were mainly made to keep stormbird_setup in sync with the input format of the Stormbird Rust library. Version 0.9.0 of Stormbird also simplified the imports from stormbird_setup. See the [Stormbird change log](../../stormbird/CHANGELOG.md) for details.
