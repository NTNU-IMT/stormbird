# Lifting line simulations
The basics of the lifting line simulations in Stormbird have a lot in common with the classical approaches made by Lanchester (1907) and Prandtl (1918) more than 100 years ago, and which are also often taught in many introduction courses for fluid dynamics and lifting surfaces (e.g., the text books in the [literature chapters](../literature/simulation_methods.md)). That is, the overall concept and equations are the same. The wing geometry is reduced to vortex lines along the span, the lift and circulation on the line elements are estimated from the local velocity and angle of attack based on a two-dimensional sectional model, and the lift-induced velocities due to the estimated circulation is calculated based on a potential theory wake model.

However, the Stormbird implementation also differs from the classical lifting line approach in at least three broad-stroke ways, explained further in the subsections below.

## Non-linear solver
In the classical lifting line method, the circulation is found by solving a *simplified linearized equation system*. The system is based on the assumptions that the lift-induced velocities are small and that there is a linear relationship between the lift and vertical induced velocities on the wing. As a consequence, only a single equation system must be solved for each free stream condition, which makes the solution fast and simple.

The big problem with this type of solver in the context of wind propulsion devices is that the final solution does not include viscous effects on the lift. Viscous effects are, for instance, important when wing sails or suction sails are operated close to stall. In addition, the assumption about small lift-induced velocities may not be correct for high-lift wind propulsion types, such as rotor- and suction sails.

Stormbird solves for the circulation strength in ways that attempt to capture the viscous effects in physically correct ways. That is, a stalled wing section affects both the forces and the lift-induced velocities from the wing. At the moment, there are two solvers. The first is based on the original linearized equations system, but with a post-solver empirical correction to account for viscous effects on each section. The second is based on an iterative non-linear solver, which is mathematically more correct when the lift-induced velocities becomes large. However, with the right tuning of the model, both solvers can generally find a good solution.

More details are given in the [solver chapter](solver.md).

## Arbitrary shaped wings
The classical methods assume that both the wing and the wake is completely flat, and that the potential theory vortex wake extends indefinitely far downstream of the wing. These are necessary assumptions to develop an analytical equation system. However, they are not necessary when solving the equations numerically.

As already explained in the [line model chapter](./../line_model/line_model_intro.md), simulation models are built up of several discrete line elements. This makes it possible to have arbitrary shaped wings, and have multiple wings together in the same simulations. To make this possible in a lifting line simulation, it is necessary with some way to calculate *induced velocities* from a line element. This is done by assuming that each line element is a *constant strength vortex line*.

Such vortex lines are also often used in panel methods or vortex lattice methods to represent *doublet panels*. The exact formulation for the induced velocity as a function of line geometry and strength are taken from the [VSAERO theory document](../literature/simulation_methods.md#vsaero-theory-document-1987)

## Unsteady simulations and dynamic wakes

The final extension from the classical lifting line approach is the inclusion of dynamic wakes and unsteady modeling. This means that the wings can move during a simulation, and the velocity input can change as a function of time.

Unsteady simulations come in two flavors: 1) **quasi-steady** and 2) **dynamic**. In the quasi-steady case, the wake is as it is in a conventional lifting line simulation: It consists of *horseshoe* vortices that extend far downstream from the span lines of each wing for every time step. However, unsteady behavior is still modeled by changes in the *felt velocity* at the line elements due to the motion of the wings or changes in the freestream input.

In the dynamic case, the wake model is extended to consist of many doublet panels, similar to how it would be in an unsteady panel- or vortex lattice method. Both the strength and the shape of the wake panels will vary as a function of time, which allows for proper dynamic modeling of the lift. That is, the lift-induced velocities depend not only on the current *state* of the line model, but also the history of previous states.

The two flavors are the two wake models. Independent of the wake model, a lifting line simulation is run in one of two simulation modes: the **steady mode**, which solves for a steady-state condition without any time history, and can only use the quasi-steady wake, or the **dynamic mode**, which runs the simulation in time, with either wake model. See the [simulation overview](./simulation_overview.md#the-two-simulation-modes) for more.

For a single conventional wing, the shape of the vortex wake is typically not that important, which is why it is often assumed to be flat in simplified methods. However, we have found that this is not necessarily the case when the lift coefficient becomes very high - such as for rotor sails - or when several sails are placed so close together that the wakes get strongly deformed by other wings. When running dynamic simulations, the shape of the wake can be modified by the induced velocities in the simulation[^note]. This can also be used to simulate steady cases where a detailed wake shape is of interest.

[^note]: This is turned off by default, as calculating the induced velocities at all the wake points increases the computational cost significantly. See the [wake section](./wake.md#shape-of-the-wake) for how to turn it on.

## References
- Lanchester, F. W., 1907. Aerodynamics: Constituting the First Volume of a Complete Work on Aerial Flight
- Prandtl, L., 1918. Tragflügeltheorie. Königliche Gesellschaft der Wissenschaften zu Göttingen.
